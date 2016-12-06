package com.asus.robot.motionservice;

import android.Manifest;
import android.app.Service;
import android.content.BroadcastReceiver;
import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.ServiceConnection;
import android.content.pm.PackageManager;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.BatteryManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.IBinder;
import android.os.Message;
import android.os.RemoteCallbackList;
import android.os.RemoteException;
import android.support.v4.content.ContextCompat;
import android.util.Log;

import com.asus.android.robot.RobotControlCallback;
import com.asus.android.robot.RobotControlManager;
import com.asus.robot.cvservice.aidl.ObstacleLocInterface;
import com.asus.robot.datascience.aidl.IRobotDataScienceServiceCallBack;
import com.asus.robot.datascience.aidl.IRobotDataScienceServiceInterface;
import com.asus.robot.motionservice.aidl.ICallBack;
import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.aidl.MotionInterface;
import com.asus.robot.motionservice.control.Constant.e_AvoidMode;
import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_rtn;
import com.asus.robot.motionservice.control.MotionAPI;
import com.asus.robotvisionmanager.RobotAvoidanceManager;

import java.util.Timer;
import java.util.TimerTask;


/**
 * Input data unit table:
 * Length: m
 * Angle: radian
 * Velocity: mm/s
 * Output data unit table:
 * Time: ms
 * Angle: 0.1deg
 * Velocity: mm/s
 * Angular velocity: 0.1deg/s
 */
public class MotionService extends Service implements SensorEventListener {

    private final static String TAG = "MotionService";
    MotionAPI mMotionAPI = new MotionAPI();
    final RemoteCallbackList<ICallBack> mServerCallBacks = new RemoteCallbackList<ICallBack>();
    public RobotControlManager robotControlManager;
    public SensorManager mSensorManager;
    // Sensors
    Sensor mNeckEncoder;
    Sensor mOdometry;
    public float [] startOdometryData = new float [3];
    public float [] presentOdometryData = new float [3];
    public static final int TYPE_ODOMETRY = 65540;
    public static final int TYPE_NECK_ENCODER = 65541;
    public static final int receivedSensorDataSize = 28;
    public float [] SensorData = new float [receivedSensorDataSize];
    public static float[] JointAngle = {0, 0};   // e_Encoder

    // AC Flag
    public boolean ACFlag = false;

    // Mobile neck remote control
    public static float yawVel = 0, pitchVel = 0;
    public final static int UP = 1, DOWN = 2, LEFT = 3, RIGHT = 4;

    // mRobotAvoidanceManager
    RobotAvoidanceManager mRobotAvoidanceManager;

    // Robot speed level control
    public static float CONST_DEGREE_TO_RADIAN = (float) (Math.PI / 180);
    public float neckCtrlYawSpeedMax = CONST_DEGREE_TO_RADIAN*150, neckCtrlYawSpeedMin = CONST_DEGREE_TO_RADIAN*18,
                 neckCtrlPitchSpeedMax = CONST_DEGREE_TO_RADIAN*140, neckCtrlPitchSpeedMin = CONST_DEGREE_TO_RADIAN*14,    
            baseMoveSpeedMax = 0.5f, baseMoveSpeedMin = 0.1f,
            baseRotateSpeedMax = CONST_DEGREE_TO_RADIAN*270, baseRotateSpeedMin = CONST_DEGREE_TO_RADIAN*54,
            neckCtrlYawLeftMax = CONST_DEGREE_TO_RADIAN*45, neckCtrlYawRightMax = -CONST_DEGREE_TO_RADIAN*45,
            neckCtrlPitchUpMax = CONST_DEGREE_TO_RADIAN*55, neckCtrlPitchDownMax = -CONST_DEGREE_TO_RADIAN*15;
    public int   neckCtrlSpeedLevelNum = 9, baseSpeedLevelNum = 6;

    public float neckCtrlYawSpeedLevelUnit = (neckCtrlYawSpeedMax - neckCtrlYawSpeedMin) / neckCtrlSpeedLevelNum,
            neckCtrlPitchSpeedLevelUnit = (neckCtrlPitchSpeedMax - neckCtrlPitchSpeedMin) / neckCtrlSpeedLevelNum,
            baseMoveSpeedLevelUnit = (baseMoveSpeedMax - baseMoveSpeedMin) / baseSpeedLevelNum,
            baseRotateSpeedLevelUnit = (baseRotateSpeedMax - baseRotateSpeedMin) / baseSpeedLevelNum;

    public float[][] neckSpeedLevelArray = { {neckCtrlYawSpeedMin, neckCtrlPitchSpeedMin},
            {neckCtrlYawSpeedMin + neckCtrlYawSpeedLevelUnit*1, neckCtrlPitchSpeedMin + neckCtrlPitchSpeedLevelUnit*2},
            {neckCtrlYawSpeedMax , neckCtrlPitchSpeedMax}};

    public float[][] baseSpeedLevelArray =  { {baseMoveSpeedMin, baseRotateSpeedMin},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit*1, baseRotateSpeedMin + baseRotateSpeedLevelUnit*1},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit*2, baseRotateSpeedMin + baseRotateSpeedLevelUnit*2},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit*3, baseRotateSpeedMin + baseRotateSpeedLevelUnit*3},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit*4, baseRotateSpeedMin + baseRotateSpeedLevelUnit*4},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit*5, baseRotateSpeedMin + baseRotateSpeedLevelUnit*5},
            {baseMoveSpeedMax, baseRotateSpeedMax}};

    // public enum NeckCtrlSpeedLevel { SLOW, MEDIUM, FAST }
    // public enum BaseMoveSpeedLevel { SLOWEST, VERY_SLOW, SLOW, MEDIUM, FAST, VERY_FAST, FASTEST }

    private final MotionInterface.Stub mbinder;
    {
        mbinder = new MotionInterface.Stub() {

            //Add a CallBack
            public void registerCallback(ICallBack cb) {
                Log.i(TAG, "registerCallback() - service");
                if (cb != null) mServerCallBacks.register(cb);
            }

            //Remove a CallBack
            public void unregisterCallback(ICallBack cb) {
                Log.i(TAG, "unregisterCallback() - service");
                if (cb != null) mServerCallBacks.unregister(cb);
            }

            /**
             * Stop the motor absolutely according to the MotorNo
             *
             * @param motorNo defined in "e_MotorNo"
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int Stop(int motorNo, float stopTime) throws RemoteException {
                return mMotionAPI.StopBridge(motorNo, stopTime);
            }

            /**
             * Control neck joints in yaw and pitch directions
             *
             * @param yawAngle   Head rotation in yaw (radian)
             * @param yawTime    Time interval in yaw (sec)
             * @param pitchAngle Head rotation in pitch (radian)
             * @param pitchTime  Time interval in pitch (sec)
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) {

                if ((yawAngle > neckCtrlYawLeftMax) || (yawAngle < neckCtrlYawRightMax))
                {
                    Log.i(TAG, String.format("ctrlNeckJoint FailOutOfBounds: yawAngle", yawAngle));
                    return e_rtn.FailOutOfBounds;
                }

                if ((pitchAngle > neckCtrlPitchUpMax) || (pitchAngle < neckCtrlPitchDownMax))
                {
                    Log.i(TAG, String.format("ctrlNeckJoint FailOutOfBounds: pitchAngle", pitchAngle));
                    return e_rtn.FailOutOfBounds;
                }

                float[] jointAngle = new float[]{(float) SensorData[e_Sensor.NeckYawEnc], (float) SensorData[e_Sensor.NeckPitchEnc]};
                Log.i(TAG, String.format("ctrlNeckJoint jointAngle[0]  jointAngle[1] :  %3.5f %3.5f  ", jointAngle[0] ,jointAngle[1]));

                float yawAngleRadiansDiff = yawAngle - jointAngle[0] ;
                yawAngleRadiansDiff = Math.abs(yawAngleRadiansDiff);
                float pitchAngleRadiansDiff = pitchAngle - jointAngle[1];
                pitchAngleRadiansDiff =  Math.abs(pitchAngleRadiansDiff);
                float neckCtrlYawSpeedUser = yawAngleRadiansDiff / yawTime,
                        neckCtrlPitchSpeedUser = pitchAngleRadiansDiff / pitchTime;

                Log.i(TAG, String.format("ctrlNeckJoint: neckCtrlYawSpeedUser neckCtrlYawSpeedMax  neckCtrlYawSpeedMin : %3.5f %3.5f %3.5f ",
                        neckCtrlYawSpeedUser, neckCtrlYawSpeedMax, neckCtrlYawSpeedMin));

                Log.i(TAG, String.format("ctrlNeckJoint: neckCtrlPitchSpeedUser neckCtrlPitchSpeedMax  neckCtrlPitchSpeedMin : %3.5f %3.5f %3.5f ",
                        neckCtrlPitchSpeedUser, neckCtrlPitchSpeedMax, neckCtrlPitchSpeedMin));

                if (neckCtrlYawSpeedUser > neckCtrlYawSpeedMax)
                {
                    Log.i(TAG, String.format("ctrlNeckJoint FailOutOfBounds: neckCtrlYawSpeedUser", neckCtrlYawSpeedUser));
                    return e_rtn.FailOutOfBounds;
                }

                if (neckCtrlPitchSpeedUser > neckCtrlPitchSpeedMax)
                {
                    Log.i(TAG, String.format("ctrlNeckJoint FailOutOfBounds: neckCtrlPitchSpeedUser", neckCtrlPitchSpeedUser));
                    return e_rtn.FailOutOfBounds;
                }

                return mMotionAPI.ctrlNeckJointBridge(yawAngle, yawTime, pitchAngle, pitchTime);
            }

            /**
             * Control the neck rotation in yaw and pitch directions
             * @param yawVel
             * @param pitchVel
             * @return
             * @throws RemoteException
             */
            @Override
            public int ctrlNeckVel(float yawVel, float pitchVel) throws RemoteException {
                return mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel);
            }

            /**
             * Drive the base toward a direction in speed control. (Each time the velocity of the base will increase/decrease (vx, wz) = (0.025 m/sec, 0.314 rad/sec))
             * The vx is linear_velocity in (m/s), wz is angular_velocity (rad/s).  The max. velocity is limited by 0.4 m/sec, and the max. rotational speed is limited by 3.14 rad/sec
             *
             * @param dir 0: Stop, 1: Forward, 2: Backward, 3: TurnLeft, 4: TurnRight;
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int remoteCtrlBase(int dir) throws RemoteException {

                Log.i(TAG, String.format("Start -- remoteCtrlBase(int dir) dir: %d ACFlag: %b", dir, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- remoteCtrlBase(int dir) dir: %d ACFlag: %b", dir, ACFlag));
                return mMotionAPI.remoteCtrlBaseBridge(dir);
            }

            /**
             * Drive the base with a relative distance/angle (x, y, theta) in cartesian coordinate
             *
             * @param relX     relative distance (m) in x-axis direction
             * @param relY     relative distance (m) in y-axis direction
             * @param relTheta relative rotational angle (radian) in z-axis direction
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int relMoveTo(float relX, float relY, float relTheta) throws RemoteException {

                Log.i(TAG, String.format("Start -- relMoveTo(float relX, float relY, float relTheta) relX: %3.5f relY: %3.5f relTheta: %3.5f ACFlag: %b ", relX, relY, relTheta, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- relMoveTo(float relX, float relY, float relTheta) relX: %3.5f relY: %3.5f relTheta: %3.5f ACFlag: %b", relX, relY, relTheta, ACFlag));
                return mMotionAPI.relMoveToBridge(relX, relY, relTheta);
            }

            /**
             * Move a relative distance in polar coordinate (requested by Darren)
             *
             * @param relRho   relative distance (m)
             * @param relAlpha relative rotational angle (radian) in z-axis direction
             * @param relBeta  relative heading direction (radian) in z-axis direction
             * @return true/false
             */
            @Override
            public int relMoveToPolar(float relRho, float relAlpha, float relBeta) {

                Log.i(TAG, String.format("Start -- relMoveToPolar(float relRho, float relAlpha, float relBeta) relRho: %3.5f relAlpha: %3.5f relBeta: %3.5f ACFlag: %b", relRho, relAlpha, relBeta, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- relMoveToPolar(float relRho, float relAlpha, float relBeta) relRho: %3.5f relAlpha: %3.5f relBeta: %3.5f ACFlag: %b", relRho, relAlpha, relBeta, ACFlag));
                return mMotionAPI.relMoveToPolarBridge(relRho, relAlpha, relBeta);
            }

            /**
             * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
             *
             * @param ixA     current location of the robot in x-axis direction (m)
             * @param iyA     current location of the robot in y-axis direction (m)
             * @param ithetaA current heading direction of the robot (radian)
             * @param ixB     target position of the robot in x-axis direction (m)
             * @param iyB     target position of the robot in y-axis direction (m)
             * @param ithetaB target heading direction of the robot (radian)
             * @return >0 Pass; <0 FailsendCommand
             */
            @Override
            public int goFromAToB(float ixA,float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {
                firstLaunch();
                Log.i(TAG, String.format("Start -- goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("ixA: %3.5f iyA: %3.5f ithetaA: %3.5f ixB: %3.5f iyB: %3.5f ithetaB: %3.5f ACFlag: %b", ixA , iyA, ithetaA, ixB, iyB, ithetaB, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("ixA: %3.5f iyA: %3.5f ithetaA: %3.5f ixB: %3.5f iyB: %3.5f ithetaB: %3.5f ACFlag: %b", ixA , iyA, ithetaA, ixB, iyB, ithetaB, ACFlag));

                return mMotionAPI.goFromAToBBridge(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
            }

            /**
             * Send a byte-array command given by user to MCU. This command is not used or defined in MotionService.
             *
             * @param CmdID   Command ID defined by MCU
             * @param CmdSize Command size of the transmitted data
             * @param CmdData Command data in byte array (less than 10 bytes) defined in MCU
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int directSend(int CmdID, int CmdSize, byte[] CmdData) throws RemoteException {
                return mMotionAPI.directSendBridge(CmdID, CmdSize, CmdData);
            }

            /**
             * Track the user by rotating head/base without locomotion. The location of the user is calculated by vision system
             *
             * @param cvYawAngle   the angle of the user in yaw direction in the image (radian)
             * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int trackUser(float cvYawAngle, float cvPitchAngle) throws RemoteException {

                Log.i(TAG, String.format("Start -- trackUser(float cvYawAngle, float cvPitchAngle) cvYawAngle: %3.5f cvPitchAngle: %3.5f ACFlag: %b ", cvYawAngle, cvPitchAngle, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- trackUser(float cvYawAngle, float cvPitchAngle) cvYawAngle: %3.5f cvPitchAngle: %3.5f ACFlag: %b", cvYawAngle, cvPitchAngle, ACFlag));
                return mMotionAPI.trackUserBridge(cvYawAngle, cvPitchAngle);
            }

            /**
             * Follow the user by moving the base instead of rotating its head
             *
             * @param cvRadius     the location of the user in Radius direction in image coordinate (m)
             * @param cvYawAngle   the location of the user in Yaw direction in image coordinate (radian)
             * @param cvPitchAngle the location of the user in Pitch direction in image coordinate (radian)
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int followUser(float cvYawAngle, float cvPitchAngle, float cvRadius) throws RemoteException {

                Log.i(TAG, String.format("Start -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius)"));
                Log.i(TAG, String.format("cvYawAngle: %3.5f cvPitchAngle: %3.5f cvRadius: %3.5f ACFlag: %b", cvYawAngle, cvPitchAngle, cvRadius, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius)"));
                Log.i(TAG, String.format("cvYawAngle: %3.5f cvPitchAngle: %3.5f cvRadius: %3.5f ACFlag: %b", cvYawAngle, cvPitchAngle, cvRadius, ACFlag));

                return mMotionAPI.followUserBridge(cvYawAngle, cvPitchAngle, cvRadius);
            }

            /**
             * Perform the specific action for head rotation in yaw and pitch directions
             *
             * @param ItemNo
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int controlNeckSpecificAction(int ItemNo) throws RemoteException {
                return 0;
            }

            /**
             * @param ItemNo
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int controlBaseSpecificAction(int ItemNo) throws RemoteException {
                return 0;
            }

            @Override
            public int controlSpecificActionStop(boolean CanStop) throws RemoteException {
                return mMotionAPI.controlSpecificActionStopBridge(CanStop);
            }

            /**
             * Trajectory planning by 3 order polynomial
             *
             * @param Num
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int TrajectoryPlanning(int Num) throws RemoteException {
                return mMotionAPI.TrajectoryPlanningBridge(Num);
            }

            /**
             * Update the specific parameter from MCU
             *
             * @param CmdID
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int getParameters(int CmdID, int Type) throws RemoteException {
                return mMotionAPI.getParametersBridge(CmdID, Type);
            }

            /**
             * Adjust the gain parameter of the followUser
             *
             * @param CmdID
             * @param CmdData
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setParameters(int CmdID, float[] CmdData) throws RemoteException {
                return  mMotionAPI.setParametersBridge(CmdID, CmdData);
            }

            /**
             * @param PosY
             * @param PosZ
             * @param time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int smoothInTask(float PosY, float PosZ, float time) throws RemoteException {
                return mMotionAPI.smoothInTaskBridge(PosY, PosZ, time);
            }

            /**
             * @param DockingFlag
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int dockingStart(boolean DockingFlag) throws RemoteException {
                return mMotionAPI.dockingStartBridge(DockingFlag);
            }

            @Override
            public int BasePosCtrl(float X, float Y, float Theta, float Time) throws RemoteException {

                Log.i(TAG, String.format("Start -- BasePosCtrl(float X, float Y, float Theta, float Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f ACFlag: %b", X, Y, Theta, Time, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                float thetaABS =  Math.abs(Theta);
                double xDouble = (double) X;
                xDouble  = Math.abs(xDouble);
                double yDouble = (double) Y;
                yDouble  = Math.abs(yDouble);

                float distance = (float)  Math.sqrt (((xDouble*xDouble) + (yDouble*yDouble)));

                float baseMoveSpeedUser = distance / Time,
                        baseRotateSpeedUser = thetaABS / Time;

                if (distance != 0.0f)
                {
                    if (baseMoveSpeedUser > baseMoveSpeedMax)
                        return e_rtn.FailOutOfBounds;
                }
                else
                {
                    if (baseRotateSpeedUser > baseRotateSpeedMax)
                        return e_rtn.FailOutOfBounds;
                }

                Log.i(TAG, String.format("End -- BasePosCtrl(float X, float Y, float Theta, float Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f ACFlag: %b", X, Y, Theta, Time, ACFlag));
                return mMotionAPI.basePosCtrlBridge(X, Y, Theta, Time);
            }

            /**
             * Turn on/off the obstacle-avoidance algorithm
             * @param AvoidanceMode 0x00 : Bypass the obstacle-avoidance algorithm ;
             *                      0x01 : Turn on the obstacle-avoidance algorithm ;
             *                      0x02 : Stop if detect obstacle ;
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setAvoidanceMode(int AvoidanceMode) throws RemoteException {
                Log.i(TAG, String.format("setAvoidanceMode(AvoidanceMode = %d)", AvoidanceMode));
                return mMotionAPI.setAvoidanceModeBridge(AvoidanceMode);
            }


            @Override
            public String getVersionNO() throws RemoteException {
                return mMotionAPI.getVersionNOBridge();
            }

            @Override
            public int resetOdometry(float X, float Y, float Theta) throws RemoteException {
                float [] CmdData = {X, Y, Theta};   // (m, m, rad)
                return mMotionAPI.setOdometryBridge(CmdData);
            }

            @Override
            public int remoteCtrlNeck(int dir) throws RemoteException {
                Log.i(TAG, String.format("remoteCtrlNeck(dir = %d)", dir));
                float stepYawVel = 0.1745f*2, stepPitchVel = 0.1745f*2;
                yawVel = 0;
                pitchVel = 0;
                switch (dir) {
                    case UP:
                        pitchVel = stepPitchVel;
                        break;
                    case DOWN:
                        pitchVel = -stepPitchVel;
                        break;
                    case LEFT:
                        yawVel = stepYawVel;
                        break;
                    case RIGHT:
                        yawVel = -stepYawVel;
                        break;
                    default:
                        break;
                }
                return  mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel);
            }

            @Override
            public int  setBaseVelocity(float velocityMax) throws RemoteException {
                Log.i(TAG, String.format("setBaseVelocity(%3.3f)", velocityMax));
                float [] CmdData = new float [2];
                CmdData[0] = velocityMax;
                CmdData[1] = velocityMax;
                mMotionAPI.setMotorVelocityBridge((short) 2, CmdData);
                return mMotionAPI.setMotorVelocityBridge((short) 3, CmdData);
            }

            /**
             *
             * @param CmdID
             * @param MotorNo
             * @param Type
             * @param CmdData
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */

            @Override
            public int setMotorParameter(int CmdID, int MotorNo, int Type, float[] CmdData)throws RemoteException{
                return mMotionAPI.setMotorParameterBridge(CmdID, (short)MotorNo, (short)Type, CmdData);
            }

            @Override
            public int MultiSegments(float[] TargetPose1DArray) throws RemoteException {

                Log.i(TAG, String.format("Start -- MultiSegments(float[] TargetPose1DArray) ACFlag: %b", ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- MultiSegments(float[] TargetPose1DArray) ACFlag: %b", ACFlag));
                return mMotionAPI.MultiSegmentsBridge(TargetPose1DArray);
            }

            @Override
            public int setMotorVelocityBridge(int MotorNo, float[] CmdData) throws RemoteException{
                return mMotionAPI.setMotorVelocityBridge((short) MotorNo, CmdData);
            }

            @Override
            public int setMotorAccelerationBridge(int MotorNo, float[] CmdData) throws RemoteException{
                return  mMotionAPI.setMotorAccelerationBridge((short) MotorNo, CmdData);
            }

            @Override
            public int ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) throws RemoteException  {

                if ((yawAngleRadians > neckCtrlYawLeftMax) || (yawAngleRadians < neckCtrlYawRightMax))
                {
                    Log.i(TAG, String.format("ctrlNeckJoint FailOutOfBounds: yawAngleRadians", yawAngleRadians));
                    return e_rtn.FailOutOfBounds;
                }

                if ((pitchAngleRadians > neckCtrlPitchUpMax) || (pitchAngleRadians < neckCtrlPitchDownMax))
                {
                    Log.i(TAG, String.format("ctrlNeckJoint FailOutOfBounds: pitchAngleRadians", pitchAngleRadians));
                    return e_rtn.FailOutOfBounds;
                }

                JointAngle = new float[]{(float) SensorData[e_Sensor.NeckYawEnc], (float) SensorData[e_Sensor.NeckPitchEnc]};
                Log.i(TAG, String.format("JointAngle[0]  JointAngle[1]  : %3.5f %3.5f  ", JointAngle[0] ,JointAngle[1]));

                float yawAngleRadiansDiff = yawAngleRadians - JointAngle[0] ;
                yawAngleRadiansDiff = Math.abs(yawAngleRadiansDiff);
                float pitchAngleRadiansDiff = pitchAngleRadians - JointAngle[1];
                pitchAngleRadiansDiff =  Math.abs(pitchAngleRadiansDiff);

                Log.i(TAG, String.format("neckCtrlYawSpeedLevelUnit : %3.5f", neckCtrlYawSpeedLevelUnit ));
                Log.i(TAG, String.format("neckSpeedLevelArray[0][0]  neckSpeedLevelArray[0][1]  : %3.5f %3.5f  ", neckSpeedLevelArray[0][0], neckSpeedLevelArray[0][1] ));
                Log.i(TAG, String.format("neckSpeedLevelArray[1][0]  neckSpeedLevelArray[1][1]  : %3.5f %3.5f  ", neckSpeedLevelArray[1][0], neckSpeedLevelArray[1][1]));
                Log.i(TAG, String.format("neckSpeedLevelArray[2][0]  neckSpeedLevelArray[2][1]  : %3.5f %3.5f  ", neckSpeedLevelArray[2][0], neckSpeedLevelArray[2][1]));
                Log.i(TAG, String.format("yawAngleRadians pitchAngleRadians speedLevel  : %3.5f %3.5f %d ", yawAngleRadians, pitchAngleRadians, speedLevel));
                Log.i(TAG, String.format("yawAngleRadiansDiff pitchAngleRadiansDiff speedLevel  : %3.5f %3.5f %d ", yawAngleRadiansDiff, pitchAngleRadiansDiff,speedLevel));

                float yawTime = 0, pitchTime = 0;
                switch (speedLevel) {
                    case 1:
                        yawTime = yawAngleRadiansDiff / neckSpeedLevelArray[0][0];
                        pitchTime = pitchAngleRadiansDiff / neckSpeedLevelArray[0][1];
                        break;
                    case 2:
                        yawTime = yawAngleRadiansDiff / neckSpeedLevelArray[1][0];
                        pitchTime = pitchAngleRadiansDiff / neckSpeedLevelArray[1][1];
                        break;
                    case 3:
                        yawTime = yawAngleRadiansDiff / neckSpeedLevelArray[2][0];
                        pitchTime = pitchAngleRadiansDiff / neckSpeedLevelArray[2][1];
                        break;
                    default:
                        return e_rtn.FailOutOfBounds;
                }
                return mMotionAPI.ctrlNeckJointBridge(yawAngleRadians, yawTime, pitchAngleRadians, pitchTime);
            }

            @Override
            public int BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) throws RemoteException {

                Log.i(TAG, String.format("Start -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel)"));
                Log.i(TAG, String.format("x: %3.5f y: %3.5f thetaRadians: %3.5f speedLevel: %d ACFlag: %b", x, y, thetaRadians, speedLevel, ACFlag));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                float thetaRadiansABS =  Math.abs(thetaRadians);
                float basePosCtrlTime = 0;
                double xDouble = (double) x;
                xDouble  = Math.abs(xDouble);
                double yDouble = (double) y;
                yDouble  = Math.abs(yDouble);

                float distance = (float)  Math.sqrt (((xDouble*xDouble) + (yDouble*yDouble)));

                Log.i(TAG, String.format("BasePosCtrlSpeedLevel x: %3.5f  y: %3.5f thetaRadians: %3.5f speedLevel: %d ", x, y,thetaRadians, speedLevel));
                Log.i(TAG, String.format("baseMoveSpeedLevelUnit: %3.5f ", baseMoveSpeedLevelUnit));
                Log.i(TAG, String.format("baseSpeedLevelArray[0][0]: %3.5f baseSpeedLevelArray[0][1]: %3.5f", baseSpeedLevelArray[0][0], baseSpeedLevelArray[0][1]));
                Log.i(TAG, String.format("baseSpeedLevelArray[1][0]: %3.5f baseSpeedLevelArray[1][1]: %3.5f", baseSpeedLevelArray[1][0], baseSpeedLevelArray[1][1]));
                Log.i(TAG, String.format("baseSpeedLevelArray[2][0]: %3.5f baseSpeedLevelArray[2][1]: %3.5f", baseSpeedLevelArray[2][0], baseSpeedLevelArray[2][1]));
                Log.i(TAG, String.format("baseSpeedLevelArray[3][0]: %3.5f baseSpeedLevelArray[3][1]: %3.5f", baseSpeedLevelArray[3][0], baseSpeedLevelArray[3][1]));
                Log.i(TAG, String.format("baseSpeedLevelArray[4][0]: %3.5f baseSpeedLevelArray[4][1]: %3.5f", baseSpeedLevelArray[4][0], baseSpeedLevelArray[4][1]));
                Log.i(TAG, String.format("baseSpeedLevelArray[5][0]: %3.5f baseSpeedLevelArray[5][1]: %3.5f", baseSpeedLevelArray[5][0], baseSpeedLevelArray[5][1]));
                Log.i(TAG, String.format("baseSpeedLevelArray[6][0]: %3.5f baseSpeedLevelArray[6][1]: %3.5f", baseSpeedLevelArray[6][0], baseSpeedLevelArray[6][1]));

                switch (speedLevel) {
                    case 1:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[0][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[0][1];
                        break;
                    case 2:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[1][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[1][1];
                        break;
                    case 3:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[2][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[2][1];
                        break;
                    case 4:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[3][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[3][1];
                        break;
                    case 5:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[4][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[4][1];
                        break;
                    case 6:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[5][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[5][1];
                        break;
                    case 7:
                        if (distance != 0.0f) basePosCtrlTime =  distance / baseSpeedLevelArray[6][0];
                        else   basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[6][1];
                        break;
                    default:
                        return e_rtn.FailOutOfBounds;
                }

                Log.i(TAG, String.format("End -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel)"));
                Log.i(TAG, String.format("x: %3.5f y: %3.5f thetaRadians: %3.5f speedLevel: %d basePosCtrlTime: %3.5f ACFlag: %b", x, y, thetaRadians, speedLevel, basePosCtrlTime, ACFlag));
                return mMotionAPI.basePosCtrlBridge(x, y, thetaRadians, basePosCtrlTime);
            }

            @Override
            public int performPredefinedAction(int ItemNo) throws RemoteException {
                Log.i(TAG, String.format("performPredefinedAction(int ItemNo): ItemNo = %d ACFlag = %b", ItemNo, ACFlag));
                return mMotionAPI.controlSpecificActionBridge(ItemNo, ACFlag);
            }

            @Override
            public int adjustLoopPredefinedActionTempo(float tempo) throws RemoteException {
                return mMotionAPI.adjustTempoBridge(tempo);
            }

            @Override
            public int performChargingDockOperation(int Mode) throws RemoteException {
                Log.i(TAG, String.format("performChargingDockOperation(int Mode): Mode = %d", Mode));
                return mMotionAPI.goBackAwayStationBridge(Mode);
            }

            @Override
            public int absMoveTo(float absX, float absY, float absTheta, float Time) throws RemoteException {
                Log.i(TAG, String.format("absMoveTo(float absX, float absY, float absTheta, float Time): %3.5f %3.5f %3.5f %3.5f", absX, absY, absTheta, Time));
                return mMotionAPI.absMoveToBridge(absX, absY, absTheta,Time);
            }

            @Override
            public void enableAntiDropping(byte DropIRNo, boolean mode) throws RemoteException {
                Log.i(TAG, String.format("enableAntiDropping(byte DropIRNo, boolean mode): %d %b", DropIRNo, mode));
                mMotionAPI.enableAntiDropping(DropIRNo, mode);
            }

            /**
             * Drive the base with a relative distance/angle (x, y, theta) in cartesian coordinate
             *
             * @param relX     relative distance (m) in x-axis direction
             * @param relY     relative distance (m) in y-axis direction
             * @param relTheta relative rotational angle (radian) in z-axis direction
             * @param doneOdometryData reported done odometry data and if return e_rtn.Pass, odometry data is assigned as 0 
             * @return >0 Pass; <0 Fail
             */ 
            @Override
            public int relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) throws RemoteException {
               
                Log.i(TAG, String.format("Start -- relMoveToObstacleReturn(float relX, float relY, float relTheta...) relX: %3.5f relY: %3.5f relTheta: %3.5f ACFlag: %b ", relX, relY, relTheta, ACFlag));
                startOdometryData[0] = SensorData[e_Sensor.Odometry_X];
                startOdometryData[1] = SensorData[e_Sensor.Odometry_Y];
                startOdometryData[2] = SensorData[e_Sensor.Odometry_Theta];

                Log.i(TAG, String.format("Start -- relMoveToObstacleReturn Odometry_X: %3.5f Odometry_Y: %3.5f Odometry_Theta: %3.5f ", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));

                if (ACFlag == true)
                {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                    return e_rtn.FailBatteryPluggedAC;
                }

                Log.i(TAG, String.format("End -- relMoveToObstacleReturn(float relX, float relY, float relTheta...) relX: %3.5f relY: %3.5f relTheta: %3.5f ACFlag: %b", relX, relY, relTheta, ACFlag));
                int returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta);
                if (returnValue != e_rtn.Pass)
                {
                    Log.i(TAG, String.format("Present -- relMoveToObstacleReturn Odometry_X: %3.5f Odometry_Y: %3.5f Odometry_Theta: %3.5f ", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));

                    presentOdometryData[0] = SensorData[e_Sensor.Odometry_X];
                    presentOdometryData[1] = SensorData[e_Sensor.Odometry_Y];
                    presentOdometryData[2] = SensorData[e_Sensor.Odometry_Theta];

                    doneOdometryData[0] = presentOdometryData[0] - startOdometryData[0];
                    doneOdometryData[1] = presentOdometryData[1] - startOdometryData[1];
                    doneOdometryData[2] = presentOdometryData[2] - startOdometryData[2];

                    Log.i(TAG, String.format("return != e_rtn.Pass -- relMoveToObstacleReturn doneOdometryData[0]: %3.5f doneOdometryData[1]: %3.5f doneOdometryData[2]: %3.5f ", doneOdometryData[0], doneOdometryData[1], Math.toDegrees(doneOdometryData[2])));

                }
                else {
                  
                    presentOdometryData[0] = 0;
                    presentOdometryData[1] = 0;
                    presentOdometryData[2] = 0;

                    doneOdometryData[0] = 0;
                    doneOdometryData[1] = 0;
                    doneOdometryData[2] = 0;

                    Log.i(TAG, String.format("return e_rtn.Pass -- relMoveToObstacleReturn doneOdometryData[0]: %3.5f doneOdometryData[1]: %3.5f doneOdometryData[2]: %3.5f ", doneOdometryData[0], doneOdometryData[1], Math.toDegrees(doneOdometryData[2])));

                }

                return returnValue;
            }

            /**
             * where the starting pose (ixA, iyA, ithetaA) is located in SubmapA in SessionA, and the target pose (ixB, iyB, ithetaB) is located in SubmapB in SessionB.
             *
             * @param SessionA starting pose is located in SessionA 
             * @param SubmapA starting pose map is located in SubmapA
             * @param ixA starting pose x
             * @param iyA starting pose y
             * @param ithetaA starting pose theta
             * @param SessionB target pose is located in SessionB
             * @param SubmapB target pose is located in SubmapB
             * @param ixB target pose x
             * @param iyB target pose y
             * @param ithetaB target pose theta
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {
                //firstLaunch();
                return mMotionAPI.goFromAToBSubmapBridge(SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB);
            }

            /**
             * Drive the robot at a given translational velocity (vx) and rotational velocity (wz)
             *
             * @param vx translational velocity (0.01 m/sec)
             * @param wz (0.01 rad/sec)
             * @param time interval for speeding up to the target velocities
             * @return
             */
            @Override
            public int ctrlBaseVel(float vx, float wz, float time) throws RemoteException {
                return mMotionAPI.ctrlBaseVelBridge(vx, wz, time);
            }
        };
    }



    private final MotionControl.Stub mControlbinder;
    {
        mControlbinder = new MotionControl.Stub() {

            //Add a CallBack
            public void registerCallback(ICallBack cb) {
                Log.d(TAG, "registerCallback() - service");
                if (cb != null) mServerCallBacks.register(cb);
            }

            //Remove a CallBack
            public void unregisterCallback(ICallBack cb) {
                Log.d(TAG, "unregisterCallback() - service");
                if (cb != null) mServerCallBacks.unregister(cb);
            }



            /**
             *  Basic functions, including remoteCtrlNeck and remoteCtrlBase
             */

            /**
             * Stop the motor absolutely according to the MotorNo
             *
             * @param motorNo defined in "e_MotorNo"
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int Stop(int motorNo, float stopTime) throws RemoteException {
                return mMotionAPI.StopBridge(motorNo, stopTime);
            }

            /**
             * remote-control the velocity of the base. Execute this function more than one time will increase the speed.
             * @param dir : UP = 1, DOWN = 2, LEFT = 3, RIGHT = 4
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int remoteCtrlNeck(int dir) throws RemoteException {
                Log.i(TAG, String.format("remoteCtrlNeck(dir = %d)", dir));
                float stepYawVel = 0.1745f*2, stepPitchVel = 0.1745f*2;
                yawVel = 0;
                pitchVel = 0;
                switch (dir) {
                    case UP:
                        pitchVel = stepPitchVel;
                        break;
                    case DOWN:
                        pitchVel = -stepPitchVel;
                        break;
                    case LEFT:
                        yawVel = stepYawVel;
                        break;
                    case RIGHT:
                        yawVel = -stepYawVel;
                        break;
                    default:
                        break;
                }
                return  mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel);

            }

            /**
             * Drive the base toward a direction in speed control. (Each time the velocity of the base will increase/decrease (vx, wz) = (0.025 m/sec, 0.314 rad/sec))
             * The vx is linear_velocity in (m/s), wz is angular_velocity (rad/s).  The max. velocity is limited by 0.4 m/sec, and the max. rotational speed is limited by 3.14 rad/sec
             * @param dir 0: Stop, 1: Forward, 2: Backward, 3: TurnLeft, 4: TurnRight;
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int remoteCtrlBase(int dir) throws RemoteException {
                return mMotionAPI.remoteCtrlBaseBridge(dir);

            }

            /**
             * Control the neck rotation in yaw and pitch directions
             * @param yawVel
             * @param pitchVel
             * @return
             * @throws RemoteException
             */
            @Override
            public int ctrlNeckVel(float yawVel, float pitchVel) throws RemoteException {
                return mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel);
            }

            /**
             * Drive the robot at a given translational velocity (vx) and rotational velocity (wz)
             *
             * @param vx translational velocity (0.01 m/sec)
             * @param wz (0.01 rad/sec)
             * @param time interval for speeding up to the target velocities
             * @return
             */
            @Override
            public int ctrlBaseVel(float vx, float wz, float time) throws RemoteException {
                return mMotionAPI.ctrlBaseVelBridge(vx, wz, time);
            }


            /**
             * Moderate functions,
             * Neck joint/task space; Base task space
             */

            /**
             * Control neck joints in yaw and pitch directions
             *
             * @param yawAngle   Head rotation in yaw (radian)
             * @param yawTime    Time interval in yaw (sec)
             * @param pitchAngle Head rotation in pitch (radian)
             * @param pitchTime  Time interval in pitch (sec)
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) {
                return mMotionAPI.ctrlNeckJointBridge(yawAngle, yawTime, pitchAngle, pitchTime);
            }

            /**
             * @param PosY
             * @param PosZ
             * @param time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int smoothInTask(float PosY, float PosZ, float time) throws RemoteException {
                return mMotionAPI.smoothInTaskBridge(PosY, PosZ, time);
            }

            /**
             * Drive the base with a relative distance/angle (x, y, theta) in cartesian coordinate
             * @param relX     relative distance (m) in x-axis direction
             * @param relY     relative distance (m) in y-axis direction
             * @param relTheta relative rotational angle (radian) in z-axis direction
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int relMoveTo(float relX, float relY, float relTheta, float time) throws RemoteException {
                int result = e_rtn.Initial;
                if(time == 0){
                    result = mMotionAPI.relMoveToBridge(relX, relY, relTheta);
                }
                else {
                    result = mMotionAPI.basePosCtrlBridge(relX, relY, relTheta, time);
                }
                return result;
            }

            /**
             * Move a relative distance in polar coordinate (requested by Darren)
             *
             * @param relRho   relative distance (m)
             * @param relAlpha relative rotational angle (radian) in z-axis direction
             * @param relBeta  relative heading direction (radian) in z-axis direction
             * @return true/false
             */
            @Override
            public int relMoveToPolar(float relRho, float relAlpha, float relBeta) {
                return mMotionAPI.relMoveToPolarBridge(relRho, relAlpha, relBeta);
            }
			
            @Override
            public int createDummyCoordinate(boolean DummyCoordinate) throws RemoteException {
                return mMotionAPI.createDummyCoordinateBridge(DummyCoordinate);
            }

            /**
             * Move to a certain position according to the coordinate where Zenbo locates for minimizing the accumulated error.
             * @param absX the position (m) in x-axis direction of the Zenbo's coordinate
             * @param absY the position (m) in y-axis direction of the Zenbo's coordinate
             * @param absTheta the rotational angle (rad) in z-axis direction of the Zenbo's coordinate
             * @param Time Move to a certain position during the time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int absMoveTo(float absX, float absY, float absTheta, float Time) throws RemoteException {
                return mMotionAPI.absMoveToBridge2(absX, absY, absTheta,Time);
            }

            /**
             * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
             *
             * @param ixA     current location of the robot in x-axis direction (m)
             * @param iyA     current location of the robot in y-axis direction (m)
             * @param ithetaA current heading direction of the robot (radian)
             * @param ixB     target position of the robot in x-axis direction (m)
             * @param iyB     target position of the robot in y-axis direction (m)
             * @param ithetaB target heading direction of the robot (radian)
             * @return >0 Pass; <0 FailsendCommand
             */
            @Override
            public int goFromAToB(float ixA,float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {
                firstLaunch();
                int result = mMotionAPI.goFromAToBBridge(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
                return result;
            }
			
            @Override
            public int goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
                firstLaunch();
                int result = mMotionAPI.goFromAToBSubmapBridge(SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB, execute);
                return result;
            }

            /**
             * Trajectory planning by 3 order polynomial
             *
             * @param Num
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int TrajectoryPlanning(int Num) throws RemoteException {
                return mMotionAPI.TrajectoryPlanningBridge(Num);
            }

            @Override
            public int MultiSegments(float[] TargetPose1DArray) throws RemoteException {
                return mMotionAPI.MultiSegmentsBridge(TargetPose1DArray);
            }



            /**
             * Advance functions, in which these funcitons integrate both the neck and base movement at the same time
             */

            /**
             * Track the user by rotating head/base without locomotion. The location of the user is calculated by vision system
             *
             * @param cvYawAngle   the angle of the user in yaw direction in the image (radian)
             * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int trackUser(float cvYawAngle, float cvPitchAngle) throws RemoteException {
                return mMotionAPI.trackUserBridge(cvYawAngle, cvPitchAngle);
            }

            /**
             * Follow the user by moving the base instead of rotating its head
             *
             * @param cvRadius     the location of the user in Radius direction in image coordinate (m)
             * @param cvYawAngle   the location of the user in Yaw direction in image coordinate (radian)
             * @param cvPitchAngle the location of the user in Pitch direction in image coordinate (radian)
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int followUser(float cvYawAngle, float cvPitchAngle, float cvRadius) throws RemoteException {
                return mMotionAPI.followUserBridge(cvYawAngle, cvPitchAngle, cvRadius);
            }

            /**
             * Perform the specific action
             * @param ItemNo the number of the action
             * @param chargingStatus if true, base will not actuate
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int controlSpecificAction(int ItemNo, boolean chargingStatus) throws RemoteException {
                return mMotionAPI.controlSpecificActionBridge(ItemNo, chargingStatus);
            }

            /**
             * Stop the specific action
             * @param CanStop if true, stop the specific action
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int controlSpecificActionStop(boolean CanStop) throws RemoteException {
                return mMotionAPI.controlSpecificActionStopBridge(CanStop);
            }

            /**
             *
             * @param Mode Mode_Back = 0x01;  Mode_Away = 0x02;  Mode_Stop = 0x03;
             * @return
             * @throws RemoteException
             */
            @Override
            public int goBackAwayStation(int Mode) throws RemoteException {
                return mMotionAPI.goBackAwayStationBridge(Mode);
            }



            /**
             *   Parameter setting or key-in commands w/o defined APIs
             */

            /**
             * Send a byte-array command given by user to MCU. This command is not used or defined in MotionService.
             *
             * @param CmdID   Command ID defined by MCU
             * @param CmdSize Command size of the transmitted data
             * @param CmdData Command data in byte array (less than 10 bytes) defined in MCU
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int directSend(int CmdID, int CmdSize, byte[] CmdData) throws RemoteException {
                return mMotionAPI.directSendBridge(CmdID, CmdSize, CmdData);
            }

            /**
             * Update the specific parameter from MCU
             *
             * @param CmdID
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int getParameters(int CmdID, int Type) throws RemoteException {
                return mMotionAPI.getParametersBridge(CmdID, Type);
            }

            /**
             * Adjust the gain parameter of the followUser
             *
             * @param CmdID
             * @param CmdData
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setParameters(int CmdID, float[] CmdData) throws RemoteException {
                return  mMotionAPI.setParametersBridge(CmdID, CmdData);
            }

            /**
             * Turn on/off the obstacle-avoidance algorithm
             * @param AvoidanceMode 0x00 : Bypass the obstacle-avoidance algorithm ;
             *                      0x01 : Turn on the obstacle-avoidance algorithm ;
             *                      0x02 : Stop if detect obstacle ;
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setAvoidanceMode(int AvoidanceMode) throws RemoteException {
                return mMotionAPI.setAvoidanceModeBridge(AvoidanceMode);
            }

            /**
             * Reset the odometry of the Zenbo as a given value (X, Y, Theta)
             * @param X The new odometry in x-axis direction
             * @param Y The new odometry in y-axis direction
             * @param Theta The new odometry(rotational angle) in z-axis direction
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int resetOdometry(float X, float Y, float Theta) throws RemoteException {
                float [] CmdData = {X, Y, Theta};   // (m, m, rad)
                return mMotionAPI.setOdometryBridge(CmdData);
            }

            /**
             * Set the upper/lower bound of speed for both wheels
             * @param velocityMax Upper bound of the velocity
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int  setBaseVelocity(float velocityMax) throws RemoteException {
                Log.i(TAG, String.format("setBaseVelocity(%3.3f)", velocityMax));
                float [] CmdData = new float [2];
                CmdData[0] = velocityMax;   // Upper
                CmdData[1] = velocityMax;   // Lower
                mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
                return mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
            }

            @Override
            public int setMotorParameter(int CmdID, int MotorNo, int Type, float[] CmdData)throws RemoteException{
                return mMotionAPI.setMotorParameterBridge(CmdID, (short)MotorNo, (short)Type, CmdData);
            }

            /**
             * Set a specific parameter for a motor's speed
             * @param MotorNo yaw: 0, pitch: 1, left wheel: 2, right wheel: 3
             * @param CmdData the first element is upper bound, the second one is lower bound
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setMotorVelocityBridge(int MotorNo, float[] CmdData) throws RemoteException{
                return mMotionAPI.setMotorVelocityBridge((short) MotorNo, CmdData);
            }

            /**
             * Set a specific parameter for a motor's acceleration
             * @param MotorNo yaw: 0, pitch: 1, left wheel: 2, right wheel: 3
             * @param CmdData the first element is upper bound, the second one is lower bound
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setMotorAccelerationBridge(int MotorNo, float[] CmdData) throws RemoteException{
                return  mMotionAPI.setMotorAccelerationBridge((short) MotorNo, CmdData);
            }

            /**
             * Set Zenbo's velocity in task space
             * @param Vel translational velocity
             * @param Omega rotational velocity
             * @param Time speed up during the time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setTaskSpaceVel(float Vel, float Omega, float Time) throws RemoteException {
                return mMotionAPI.setTaskSpaceVelBridge(Vel, Omega, Time);
            }

            @Override
            public String getVersionNO() throws RemoteException {
                return mMotionAPI.getVersionNOBridge();
            }

            @Override
            public int setBaseTurningCoeff(float size, float velocity, float omega) throws RemoteException {
                return mMotionAPI.setBaseTurningCoeffBridge(size, velocity, omega);
            }

            /**
             * Set the tempo of the specific action
             * @param tempo if tempo smaller than 1, Zenbo will do specific action fast.
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int adjustTempo(float tempo) throws RemoteException {
                if(tempo < 0){
                    return e_rtn.TempoBound;
                }else {
                    return mMotionAPI.adjustTempoBridge(tempo);
                }
            }

        };
    }


    private RobotControlCallback.Stub robotControlCallback = new RobotControlCallback.Stub() {

        @Override
        public void onFeedbackPacket(byte [] buffer) {  // buffer is the original packet including "aa55"
            mMotionAPI.setSensorStatus(mMotionAPI.sensorParser(buffer), mMotionAPI.getFirmwareInfo(buffer));
            mMotionAPI.updateSensorData(mMotionAPI.getSensorStatus(), mMotionAPI.getSensorData(), mMotionAPI.getFirmwareStatus()); // update sensor data in every 20ms
            mSensorHandler.sendMessage(mSensorHandler.obtainMessage(MotionAPI.BUMP_SENSOR)); // send sensor data and show the result in every second
        }

    };

    private Handler mSensorHandler = new Handler() {
        @Override public void handleMessage(Message msg) {
            switch (msg.what) {
//                case tmp:
//                    ParsePackets(Feedback);
//                    break;
//                default:
//                    super.handleMessage(msg);
            }
        }
    };

    private final Handler mHandler = new Handler() {
        @Override public void handleMessage(Message msg) {
            final int N = mServerCallBacks.beginBroadcast();
            switch (msg.what) {
//                case BUMP_MSG:
//                    int value = ++ mValue;
//                    for (int i=0; i<N; i++) {
//                        //Log.i(TAG, "N = " + N);
//                        try {
//                            mServerCallBacks.getBroadcastItem(i).valueChanged(value);
//                        } catch (RemoteException e) {
//                            Log.i(TAG, "RemoteException");
//                        }
//                    }
//                    mServerCallBacks.finishBroadcast();
//                    sendMessageDelayed(obtainMessage(BUMP_MSG), sampleTime);
//                    break;
                case MotionAPI.BUMP_SENSOR:
                    for (int i=0; i<N; i++) {
                        try {
                            String StatusMsg = mMotionAPI.convertStatusMsg(mMotionAPI.getSensorStatus(), mMotionAPI.getSensorData(), mMotionAPI.getFirmwareStatus());
                            mServerCallBacks.getBroadcastItem(i).outSensorStatus(StatusMsg);
                        } catch (RemoteException e) {
                            Log.i(TAG, "RemoteException");
                        }
                    }
                    mServerCallBacks.finishBroadcast();
                    sendMessageDelayed(obtainMessage(MotionAPI.BUMP_SENSOR), MotionAPI.sampleTime);
                    break;
                default:
                    super.handleMessage(msg);
            }
        }
    };

    // hcchou
    public ObstacleLocInterface mObstacleLocInterface = null;
    public boolean isConnObstacleLoc = false;
    Timer timer_cvservice = new Timer(true);

    @Override
    public void onCreate() {
        super.onCreate();
        // firstLaunch();
        Log.i(TAG, "--onCreate()-->");
        mHandler.sendEmptyMessage(MotionAPI.BUMP_SENSOR);
        // noinspection ResourceType
        robotControlManager = (RobotControlManager) getSystemService(Context.ROBOTCONTROL_SERVICE);
        mSensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        this.registerReceiver(this.batteryInfoReceiver, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));

        try {
            robotControlManager.registerFeedbackPacketCallback(robotControlCallback);
            mMotionAPI.setContext(this);
            mMotionAPI.setRobotControlManager(robotControlManager);
            mMotionAPI.setSensorManager(mSensorManager);
            Log.i(TAG, "--onCreate().RegisterFeedbackPacketCB-->");
        } catch(Exception e) {
            e.printStackTrace();
        }
        // Init Sensor Manager
        mMotionAPI.initSensorManager();
        // Init Parameter
        //mMotionAPI.initParameter();
        this.initSensorManager();
        // bind service libObstacleLoc
        bindObstacleLoc();
        // start timer for ObstacleLoc
        timer_cvservice.schedule(new CVTimerTask(), 0, 200);
//        mRobotAvoidanceManager = new RobotAvoidanceManager.Builder().setDebugWindow(true).build(getApplicationContext());
//        mRobotAvoidanceManager.setCallback(new RobotAvoidanceCallback() {
//            @Override
//            public void onError(RobotAvoidanceError error) {
//
//            }
//            @Override
//            public void onVisualObstacleDetect(float [] values, long timestamp) {
//                Log.d("HC_Tag", Float.toString(values[0]));
//            }
//        });
        // bind data science service
        // bindDataScienceService();
        // Register Sensor Manager
        mMotionAPI.sensorManagerRegister();
        this.sensorManagerRegister();
    }

    private BroadcastReceiver batteryInfoReceiver = new BroadcastReceiver(){
        @Override
        public void onReceive(Context ctxt, Intent intent) {

            String acOrUSB = "";
            int plugged = intent.getIntExtra(BatteryManager.EXTRA_PLUGGED,0);
            int voltage = intent.getIntExtra(BatteryManager.EXTRA_VOLTAGE, 0);

            switch (plugged) {
                case BatteryManager.BATTERY_PLUGGED_AC:
                    acOrUSB = "AC";
                    ACFlag = true;
                    break;
                case BatteryManager.BATTERY_PLUGGED_USB:
                    acOrUSB = "USB";
                    ACFlag = false;
                    break;
                default:
                    acOrUSB = "None";
                    ACFlag = false;
                    break;
            }
            Log.i(TAG, String.format("Battery status: %s %b", acOrUSB, ACFlag));
            try {
                mMotionAPI.requestBatteryInfo(ACFlag, voltage);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    @Override
    public void onDestroy() {
        Log.i(TAG, "--onDestroy()-->");
        // Unregiester Sensor Manager
        robotControlManager.unregisterFeedbackPacketCallback(robotControlCallback);
        this.unregisterReceiver(this.batteryInfoReceiver);
        mSensorManager.unregisterListener(mMotionAPI);
        mServerCallBacks.kill();
        mHandler.removeMessages(MotionAPI.BUMP_SENSOR);
        unbindDataScienceService();
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) {
        Log.i(TAG, "--onBind()-->IService | intent.getAction() = " + intent.getAction());
        // Activate the obstacle-avoidance and anti-dropping mechanisms for K.L. test
        mMotionAPI.setAvoidanceModeBridge(e_AvoidMode.Normal);
        mMotionAPI.enableAntiDropping((byte) 5, true);
        if(intent.getAction().equals("android.intent.action.MotionService")){
            return mbinder;
        } else if (intent.getAction().equals("android.intent.action.MotionControl")) {
            return mControlbinder;
        } else {
            return null;
        }
    }

    @Override
    public boolean onUnbind(Intent intent) {
        Log.i(TAG, "--onUnbind()-->");

        return true;
    }

    @Override
    public void onRebind(Intent intent){
        // Register Sensor Manager again
        Log.i(TAG,String.format("--onRebind()-->"));
        mMotionAPI.sensorManagerRegister();
        robotControlManager.registerFeedbackPacketCallback(robotControlCallback);
        this.sensorManagerRegister();
    }

    // The following two functions are used to get data from Sensor Manager
    @Override
    public void onSensorChanged(SensorEvent event) {

        if (event.sensor.getType() == TYPE_NECK_ENCODER) {
            SensorData[e_Sensor.NeckYawEnc] = event.values[0];
            SensorData[e_Sensor.NeckPitchEnc] = event.values[1];
        }

        if (event.sensor.getType() == TYPE_ODOMETRY) {
            SensorData[e_Sensor.Odometry_X] = event.values[0];
            SensorData[e_Sensor.Odometry_Y] = event.values[1];
            SensorData[e_Sensor.Odometry_Theta] = event.values[2];
         
//            Log.i(TAG, String.format("Changed -- onSensorChanged Odometry_X: %3.5f Odometry_Y: %3.5f Odometry_Theta: %3.5f ", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));

        }

    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }

    // Initialize Sensor Manager
    public void initSensorManager() {
        mNeckEncoder = mSensorManager.getDefaultSensor(TYPE_NECK_ENCODER);
        mOdometry = mSensorManager.getDefaultSensor(TYPE_ODOMETRY);
    }

    // Register Sensor Manager
    public void sensorManagerRegister() {
        mSensorManager.registerListener(this, mNeckEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        mSensorManager.registerListener(this, mOdometry, SensorManager.SENSOR_DELAY_FASTEST);
    }

    private Receive mReceive;

    private void firstLaunch() {
        if (ContextCompat.checkSelfPermission(getApplicationContext(),
                Manifest.permission.READ_EXTERNAL_STORAGE) != PackageManager.PERMISSION_GRANTED) {
            Log.d(TAG, "runService: no permission");
            mReceive = new Receive();
            IntentFilter intentFilter = new IntentFilter();
            intentFilter.addAction("com.asus.robot.motionservice.permission");
            getApplicationContext().registerReceiver(mReceive, intentFilter);

            Intent requestActivity = new Intent();
            requestActivity.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
            requestActivity.setClass(getApplicationContext(), GetPermissionGranted.class);
            startActivity(requestActivity);
            return;
        }
    }
    private class Receive extends BroadcastReceiver {
        @Override
        public void onReceive(Context context, Intent intent) {
            Bundle bundle = intent.getExtras();
            String str = bundle.getString("PERMISSION");
            if (str != null && str.equals("pass")) {
                Log.i(TAG,String.format("Get permission from user!"));
            } else {
                Log.i(TAG,String.format("Fail to get permission from user!"));
            }
        }
    }

    float[] outputs_ObstacleLoc = {0.0f, 0.0f, 0.0f};
    public class CVTimerTask extends TimerTask {
        public void run() {
            new Thread(new Runnable() {
                @Override
                public void run() {

                    //mRobotAvoidanceManager.start();
                    //mRobotAvoidanceManager.stop();

                    if(mMotionAPI.cv_request == true) mMotionAPI.cv_request = bindObstacleLoc();
                    if(mMotionAPI.cv_request == true) {
                        try {
                            outputs_ObstacleLoc = mObstacleLocInterface.requestObstacleLoc(SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc]);
                        } catch (RemoteException e) {
                            e.printStackTrace();
                        }
                    } else outputs_ObstacleLoc = new float[] {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
                    mMotionAPI.setObstacle(outputs_ObstacleLoc);
                }
            }).start();
        }
    }

    public boolean bindObstacleLoc() {
        if(isConnObstacleLoc == false) {
            Intent intent = new Intent("android.intent.action.ObstacleLocService");
            intent.setPackage("com.intel.examples.depth");
            bindService(intent, ServerConnlibObstacleLoc, Context.BIND_AUTO_CREATE);
        }
        if(isConnObstacleLoc == false) return false;
        else return true;
    }

    // libObstacleLoc
    private ServiceConnection ServerConnlibObstacleLoc = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            mObstacleLocInterface = ObstacleLocInterface.Stub.asInterface(service);
            isConnObstacleLoc = true;
            Log.i(TAG, "ObstacleLoc Service Connected");
        }
        @Override
        public void onServiceDisconnected(ComponentName name) {
            mObstacleLocInterface = null;
            isConnObstacleLoc = false;
            Log.i(TAG, "ObstacleLoc Service Disconnected");
        }
    };

    private IRobotDataScienceServiceInterface robotDataScienceServiceInterface = null;
    private ServiceConnection mConnection = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            Log.i(TAG,String.format("Data Science Service Connected!"));
            robotDataScienceServiceInterface = IRobotDataScienceServiceInterface.Stub.asInterface(service);
            try {
                robotDataScienceServiceInterface.registerCallback(robotDataScienceServiceCallBack);
                robotDataScienceServiceInterface.main("test");

            } catch (RemoteException e) {
                e.printStackTrace();
            }

        }

        @Override
        public void onServiceDisconnected(ComponentName name) {
            Log.i(TAG,String.format("Data Science Service Disconnected!"));
        }
    };

    private IRobotDataScienceServiceCallBack robotDataScienceServiceCallBack = new IRobotDataScienceServiceCallBack.Stub() {
        @Override
        public void reportDetectionStatus(int detectionStatus) throws RemoteException {
            // Log.d(TAG, "Detection Status: " + detectionStatus);

            switch (detectionStatus) {
                // Trapping
                case 1:
                    Log.i(TAG, String.format("Detection Status: Trapping!"));
                    mMotionAPI.DataScienceDetectionStatus = detectionStatus;
                    break;
                // Bumping
                case 2:
                    Log.i(TAG, String.format("Detection Status: Bumping!"));
                    mMotionAPI.DataScienceDetectionStatus = detectionStatus;
                    break;
                // Nothing
                case 3:
                    // Log.i(TAG, String.format("Detection Status: Nothing!"));
                    break;
                default:
                    break;
            }
        }
    };

    public void bindDataScienceService(){

        // open data science service
        Intent startIntent = new Intent("android.intent.action.RobotDataScienceService");
        startIntent.setPackage("com.asus.robot.datascience");
        startService(startIntent);
        Log.i(TAG,String.format("open data science service"));

        // bind data science service
        Intent bindIntent = new Intent("android.intent.action.RobotDataScienceService");
        bindIntent.setPackage("com.asus.robot.datascience");
        bindService(bindIntent, mConnection, BIND_AUTO_CREATE);
        Log.i(TAG,String.format("bind data science service"));
    }

    public void unbindDataScienceService(){
        Intent stopIntent = new Intent("android.intent.action.RobotDataScienceService");
        stopIntent.setPackage("com.asus.robot.datascience");
        stopService(stopIntent);
        if (robotDataScienceServiceInterface != null) {
            try {
                robotDataScienceServiceInterface.unregisterCallback(robotDataScienceServiceCallBack);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
        unbindService(mConnection);
        Log.i(TAG,String.format("unbind data science service"));
    }

}
