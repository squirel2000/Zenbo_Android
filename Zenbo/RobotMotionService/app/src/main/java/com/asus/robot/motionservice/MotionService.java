package com.asus.robot.motionservice;

import android.Manifest;
import android.app.Service;
import android.content.BroadcastReceiver;
import android.content.ComponentName;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.ServiceConnection;
import android.content.pm.PackageInfo;
import android.content.pm.PackageManager;
import android.database.ContentObserver;
import android.database.Cursor;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.net.Uri;
import android.os.BatteryManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.IBinder;
import android.os.Message;
import android.os.RemoteCallbackList;
import android.os.RemoteException;
import android.provider.Settings;
import android.support.v4.content.ContextCompat;
import android.util.Log;

import com.asus.android.robot.RobotControlCallback;
import com.asus.android.robot.RobotControlManager;
import com.asus.robot.datascience.aidl.IRobotDataScienceServiceCallBack;
import com.asus.robot.datascience.aidl.IRobotDataScienceServiceInterface;
import com.asus.robot.motionservice.aidl.ICallBack;
import com.asus.robot.motionservice.aidl.MotionControl;
import com.asus.robot.motionservice.aidl.MotionInterface;
import com.asus.robot.motionservice.control.Constant.e_AvoidMode;
import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;
import com.asus.robot.motionservice.control.Constant.e_Docking;
import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_Status;
import com.asus.robot.motionservice.control.Constant.e_rtn;
import com.asus.robot.motionservice.control.MotionAPI;
import com.asus.robotvisionmanager.RobotAvoidanceCallback;
import com.asus.robotvisionmanager.RobotAvoidanceManager;
import com.asus.robotvisionmanager.response.RobotAvoidanceError;

import java.io.BufferedReader;
import java.io.FileNotFoundException;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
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
    private final static String TAG_CV = "MotionService_CV";
    private static Uri motionUri;
    // disable/enable DropIR & Bumping-Detection by ContentProvider
    // private static Uri motionContentProviderUri;
    private static final String MOTION_CONTENT_URI = "content://com.asus.robot.motionservice/motionbasewheelstatus";
    // disable/enable DropIR & Bumping-Detection by ContentProvider
    // private static final String MOTION_CONTENT_PROVIDER_URI = "content://com.asus.robot.motionservice.MotionContentProvider/motion";
    private static Context applicationContext;
    private static MotionAPI mMotionAPI = new MotionAPI();
    final RemoteCallbackList<ICallBack> mServerCallBacks = new RemoteCallbackList<ICallBack>();
    public RobotControlManager robotControlManager;
    public SensorManager mSensorManager;
    // Sensors
    Sensor mNeckEncoder;
    Sensor mOdometry;
    public float[] startOdometryData = new float[3];
    public float[] presentOdometryData = new float[3];
    public static final int TYPE_ODOMETRY = 65540;
    public static final int TYPE_NECK_ENCODER = 65541;
    public static final int receivedSensorDataSize = 28;
    public float[] SensorData = new float[receivedSensorDataSize];
    public static float[] JointAngle = {0, 0};   // e_Encoder

    // AC Flag
    public boolean ACFlag = false;

    // Kidnapping Flag
    public boolean KidnappingFlag = false;

    // Flag for specific action
    public boolean predefinedActionUnderGoing = false;

    // Mobile neck remote control
    public static float yawVel = 0, pitchVel = 0;
    public final static int UP = 1, DOWN = 2, LEFT = 3, RIGHT = 4;

    // RobotAvoidanceManager
    private static RobotAvoidanceManager mRobotAvoidanceManager;
    private static Timer timerRobotAvoidanceManager;
    private boolean RobotAvoidanceManagerStart = false;
    private int samplingRateRobotAvoidanceManager = 100;
    private long samplingRateTimer = 50;

    // Robot speed level control
    public static float CONST_DEGREE_TO_RADIAN = (float) (Math.PI / 180);
    public float neckCtrlYawSpeedMax = CONST_DEGREE_TO_RADIAN * 150, neckCtrlYawSpeedMin = CONST_DEGREE_TO_RADIAN * 18,
            neckCtrlPitchSpeedMax = CONST_DEGREE_TO_RADIAN * 140, neckCtrlPitchSpeedMin = CONST_DEGREE_TO_RADIAN * 14,
            baseMoveSpeedMax = 0.5f, baseMoveSpeedMin = 0.1f,
            baseRotateSpeedMax = CONST_DEGREE_TO_RADIAN * 270, baseRotateSpeedMin = CONST_DEGREE_TO_RADIAN * 54,
            neckCtrlYawLeftMax = CONST_DEGREE_TO_RADIAN * 45, neckCtrlYawRightMax = -CONST_DEGREE_TO_RADIAN * 45,
            neckCtrlPitchUpMax = CONST_DEGREE_TO_RADIAN * 55, neckCtrlPitchDownMax = -CONST_DEGREE_TO_RADIAN * 15;
    public int neckCtrlSpeedLevelNum = 9, baseSpeedLevelNum = 6;

    public float neckCtrlYawSpeedLevelUnit = (neckCtrlYawSpeedMax - neckCtrlYawSpeedMin) / neckCtrlSpeedLevelNum,
            neckCtrlPitchSpeedLevelUnit = (neckCtrlPitchSpeedMax - neckCtrlPitchSpeedMin) / neckCtrlSpeedLevelNum,
            baseMoveSpeedLevelUnit = (baseMoveSpeedMax - baseMoveSpeedMin) / baseSpeedLevelNum,
            baseRotateSpeedLevelUnit = (baseRotateSpeedMax - baseRotateSpeedMin) / baseSpeedLevelNum;

    public float[][] neckSpeedLevelArray = {{neckCtrlYawSpeedMin, neckCtrlPitchSpeedMin},
            {neckCtrlYawSpeedMin + neckCtrlYawSpeedLevelUnit * 1, neckCtrlPitchSpeedMin + neckCtrlPitchSpeedLevelUnit * 2},
            {neckCtrlYawSpeedMax, neckCtrlPitchSpeedMax}};

    public float[][] baseSpeedLevelArray = {{baseMoveSpeedMin, baseRotateSpeedMin},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit * 1, baseRotateSpeedMin + baseRotateSpeedLevelUnit * 1},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit * 2, baseRotateSpeedMin + baseRotateSpeedLevelUnit * 2},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit * 3, baseRotateSpeedMin + baseRotateSpeedLevelUnit * 3},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit * 4, baseRotateSpeedMin + baseRotateSpeedLevelUnit * 4},
            {baseMoveSpeedMin + baseMoveSpeedLevelUnit * 5, baseRotateSpeedMin + baseRotateSpeedLevelUnit * 5},
            {baseMoveSpeedMax, baseRotateSpeedMax}};

    // public enum NeckCtrlSpeedLevel { SLOW, MEDIUM, FAST }
    // public enum BaseMoveSpeedLevel { SLOWEST, VERY_SLOW, SLOW, MEDIUM, FAST, VERY_FAST, FASTEST }

    // diable data science detection
    private boolean DataScienceOn = true;
    private final MotionInterface.Stub mbinder;

    {
        mbinder = new MotionInterface.Stub() {

            //Add a CallBack
            public void registerCallback(ICallBack cb) {

                Log.i(TAG, "registerCallback() -- add a callback");
                if (cb != null) mServerCallBacks.register(cb);

            }

            //Remove a CallBack
            public void unregisterCallback(ICallBack cb) {

                Log.i(TAG, "unregisterCallback() -- remove a callback");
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

                Log.i(TAG, String.format("Start -- Stop(int motorNo, float stopTime) motorNo: %d stopTime: %3.5f ACFlag: %b", motorNo, stopTime, ACFlag));

                int returnValue = mMotionAPI.StopBridge(motorNo, stopTime);
                if (motorNo == 4) dbLockBaseWheel();
                if (motorNo == -4) dbUnlockBaseWheel();
                Log.i(TAG, String.format("End -- Stop(int motorNo, float stopTime) motorNo: %d stopTime: %3.5f returnValue: %d ACFlag: %b", motorNo, stopTime, returnValue, ACFlag));

                return returnValue;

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

                Log.i(TAG, String.format("Start -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) yawAngle: %3.5f yawTime: %3.5f pitchAngle: %3.5f pitchTime: %3.5f ACFlag: %b", yawAngle, yawTime, pitchAngle, pitchTime, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if ((yawAngle > neckCtrlYawLeftMax) || (yawAngle < neckCtrlYawRightMax)) {
                    Log.i(TAG, String.format("Return e_rtn.FailOutOfBounds -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) yawAngle: %3.5f", yawAngle));
                    return e_rtn.FailOutOfBounds;
                }

                if ((pitchAngle > neckCtrlPitchUpMax) || (pitchAngle < neckCtrlPitchDownMax)) {
                    Log.i(TAG, String.format("Return e_rtn.FailOutOfBounds -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) pitchAngle: %3.5f", pitchAngle));
                    return e_rtn.FailOutOfBounds;
                }

                float[] jointAngle = new float[]{(float) SensorData[e_Sensor.NeckYawEnc], (float) SensorData[e_Sensor.NeckPitchEnc]};
                // Log.i(TAG, String.format("Check neckjoint -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) NeckYaw: %3.5f NeckPitch: %3.5f", jointAngle[0] ,jointAngle[1]));

                float yawAngleRadiansDiff = yawAngle - jointAngle[0];
                yawAngleRadiansDiff = Math.abs(yawAngleRadiansDiff);
                float pitchAngleRadiansDiff = pitchAngle - jointAngle[1];
                pitchAngleRadiansDiff = Math.abs(pitchAngleRadiansDiff);
                float neckCtrlYawSpeedUser = yawAngleRadiansDiff / yawTime,
                        neckCtrlPitchSpeedUser = pitchAngleRadiansDiff / pitchTime;

                // Log.i(TAG, String.format("ctrlNeckJoint: neckCtrlYawSpeedUser neckCtrlYawSpeedMax  neckCtrlYawSpeedMin : %3.5f %3.5f %3.5f ",
                // neckCtrlYawSpeedUser, neckCtrlYawSpeedMax, neckCtrlYawSpeedMin));

                // Log.i(TAG, String.format("ctrlNeckJoint: neckCtrlPitchSpeedUser neckCtrlPitchSpeedMax  neckCtrlPitchSpeedMin : %3.5f %3.5f %3.5f ",
                // neckCtrlPitchSpeedUser, neckCtrlPitchSpeedMax, neckCtrlPitchSpeedMin));

                if (neckCtrlYawSpeedUser > neckCtrlYawSpeedMax) {
                    Log.i(TAG, String.format("Return e_rtn.FailOutOfBounds -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) neckCtrlYawSpeedUser: %3.5f ", neckCtrlYawSpeedUser));
                    return e_rtn.FailOutOfBounds;
                }

                if (neckCtrlPitchSpeedUser > neckCtrlPitchSpeedMax) {
                    Log.i(TAG, String.format("Return e_rtn.FailOutOfBounds -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) neckCtrlPitchSpeedUser: %3.5f", neckCtrlPitchSpeedUser));
                    return e_rtn.FailOutOfBounds;
                }

                Log.i(TAG, String.format("Invoking -- mMotionAPI.ctrlNeckJointBridge(yawAngle, yawTime, pitchAngle, pitchTime) yawAngle: %3.5f yawTime: %3.5f pitchAngle: %3.5f pitchTime: %3.5f ACFlag: %b", yawAngle, yawTime, pitchAngle, pitchTime, ACFlag));
                int returnValue = mMotionAPI.ctrlNeckJointBridge(yawAngle, yawTime, pitchAngle, pitchTime);
                Log.i(TAG, String.format("End -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) yawAngle: %3.5f yawTime: %3.5f pitchAngle: %3.5f pitchTime: %3.5f returnValue: %d ACFlag: %b", yawAngle, yawTime, pitchAngle, pitchTime, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Control the neck rotation in yaw and pitch directions
             *
             * @param yawVel
             * @param pitchVel
             * @return
             * @throws RemoteException
             */
            @Override
            public int ctrlNeckVel(float yawVel, float pitchVel) throws RemoteException {

                Log.i(TAG, String.format("Start -- ctrlNeckVel(float yawVel, float pitchVel) yawVel:  %3.5f pitchVel: %3.5f ACFlag: %b", yawVel, pitchVel, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- ctrlNeckVel(float yawVel, float pitchVel) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                int returnValue = mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel);
                Log.i(TAG, String.format("End -- ctrlNeckVel(float yawVel, float pitchVel) yawVel:  %3.5f pitchVel: %3.5f returnValue: %d ACFlag: %b", yawVel, pitchVel, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- ctrlNeckVel(float yawVel, float pitchVel) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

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

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- remoteCtrlBase(int dir) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- remoteCtrlBase(int dir) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1); 
                Log.i(TAG, String.format("Check -- remoteCtrlBase(int dir) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));

                int returnValue;  
                if (zmc_obstacle_avoidance == 1) {  
                    returnValue = mMotionAPI.remoteCtrlBaseBridge(dir);
                    Log.i(TAG, String.format("Check -- remoteCtrlBase(int dir) e_AvoidMode.Normal"));             
                } 
                else { 
                    returnValue = mMotionAPI.remoteCtrlBaseBridge(dir, e_AvoidMode.ByPass);
                    Log.i(TAG, String.format("Check -- remoteCtrlBase(int dir) e_AvoidMode.ByPass"));                    
                }  
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- remoteCtrlBase(int dir)");
                Log.i(TAG, String.format("End -- remoteCtrlBase(int dir) dir: %d returnValue: %d ACFlag: %b", dir, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- ctrlNeckVel(float yawVel, float pitchVel) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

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

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- relMoveTo(float relX, float relY, float relTheta) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- relMoveTo(float relX, float relY, float relTheta) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1);
                Log.i(TAG, String.format("Check -- relMoveTo(float relX, float relY, float relTheta) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));
                // block the command that under the tolerance of MCU
                int returnValue = mMotionAPI.blockNonsenseCommand(relX, relY, relTheta);
                if (returnValue == e_rtn.Pass) {
             
                    if (zmc_obstacle_avoidance == 1) {
                        returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, e_AvoidMode.Normal);
                        Log.i(TAG, String.format("Check -- relMoveTo(float relX, float relY, float relTheta) e_AvoidMode.Normal"));
                    }
                    else {
                        returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, e_AvoidMode.ByPass);
                        Log.i(TAG, String.format("Check -- relMoveTo(float relX, float relY, float relTheta) e_AvoidMode.ByPass"));
                    }

                } else if (returnValue == e_rtn.BlockCommand) {
                    returnValue = e_rtn.Pass;
                }
//                int returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, e_AvoidMode.Normal);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- relMoveTo(float relX, float relY, float relTheta)");
                Log.i(TAG, String.format("End -- relMoveTo(float relX, float relY, float relTheta) relX: %3.5f relY: %3.5f relTheta: %3.5f returnValue: %d ACFlag: %b", relX, relY, relTheta, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- relMoveTo(float relX, float relY, float relTheta) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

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

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- relMoveToPolar(float relRho, float relAlpha, float relBeta) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- relMoveToPolar(float relRho, float relAlpha, float relBeta) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.relMoveToPolarBridge(relRho, relAlpha, relBeta);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- relMoveToPolar(float relRho, float relAlpha, float relBeta)");
                Log.i(TAG, String.format("End -- relMoveToPolar(float relRho, float relAlpha, float relBeta) relRho: %3.5f relAlpha: %3.5f relBeta: %3.5f returnValue: %d ACFlag: %b", relRho, relAlpha, relBeta, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- relMoveToPolar(float relRho, float relAlpha, float relBeta) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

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
            public int goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {

                firstLaunch();
                Log.i(TAG, String.format("Start -- goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("Start -- ixA: %3.5f iyA: %3.5f ithetaA: %3.5f ixB: %3.5f iyB: %3.5f ithetaB: %3.5f ACFlag: %b", ixA, iyA, ithetaA, ixB, iyB, ithetaB, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- goFromAToB(float ixA,float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- goFromAToB(float ixA,float iyA, float ithetaA, float ixB, float iyB, float ithetaB) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.goFromAToBBridge(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- goFromAToB(float ixA,float iyA, float ithetaA, float ixB, float iyB, float ithetaB)");
                Log.i(TAG, String.format("End -- goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("End -- ixA: %3.5f iyA: %3.5f ithetaA: %3.5f ixB: %3.5f iyB: %3.5f ithetaB: %3.5f returnValue: %d ACFlag: %b", ixA, iyA, ithetaA, ixB, iyB, ithetaB, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- goFromAToB(float ixA,float iyA, float ithetaA, float ixB, float iyB, float ithetaB) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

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

                Log.i(TAG, String.format("Start --directSend(int CmdID, int CmdSize, byte[] CmdData) CmdID: %d CmdSize: %d ACFlag: %b", CmdID, CmdSize, ACFlag));

                int returnValue = mMotionAPI.directSendBridge(CmdID, CmdSize, CmdData);
                Log.i(TAG, String.format("End -- directSend(int CmdID, int CmdSize, byte[] CmdData) CmdID: %d CmdSize: %d returnValue: %d ACFlag: %b", CmdID, CmdSize, returnValue, ACFlag));

                return returnValue;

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

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- trackUser(float cvYawAngle, float cvPitchAngle) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                //if (ACFlag == true)
                //{
                //   Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC e_rtn.FailBatteryPluggedAC: %d", e_rtn.FailBatteryPluggedAC));
                //   return e_rtn.FailBatteryPluggedAC;
                //}

                int returnValue = mMotionAPI.trackUserBridge(cvYawAngle, cvPitchAngle, ACFlag);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- trackUser(float cvYawAngle, float cvPitchAngle)");
                Log.i(TAG, String.format("End -- trackUser(float cvYawAngle, float cvPitchAngle) cvYawAngle: %3.5f cvPitchAngle: %3.5f returnValue: %d ACFlag: %b", cvYawAngle, cvPitchAngle, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- trackUser(float cvYawAngle, float cvPitchAngle) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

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
            public int followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag) throws RemoteException {

                Log.i(TAG, String.format("Start -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag)"));
                Log.i(TAG, String.format("Start -- cvYawAngle: %3.5f cvPitchAngle: %3.5f cvRadius: %3.5f PersonDetectFlag: %b ACFlag: %b", cvYawAngle, cvPitchAngle, cvRadius, PersonDetectFlag, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.followUserBridge(cvYawAngle, cvPitchAngle, cvRadius, PersonDetectFlag, ACFlag);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag)");
                Log.i(TAG, String.format("End -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag)"));
                Log.i(TAG, String.format("End -- cvYawAngle: %3.5f cvPitchAngle: %3.5f cvRadius: %3.5f PersonDetectFlag: %b returnValue: %d ACFlag: %b", cvYawAngle, cvPitchAngle, cvRadius, PersonDetectFlag, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Perform the specific action for head rotation in yaw and pitch directions
             *
             * @param ItemNo
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int controlNeckSpecificAction(int ItemNo) throws RemoteException {

                Log.i(TAG, String.format("Start -- controlNeckSpecificAction(int ItemNo) ItemNo: %d ACFlag: %b", ItemNo, ACFlag));
                int returnValue = 0;
                Log.i(TAG, String.format("End -- controlNeckSpecificAction(int ItemNo) ItemNo: %d returnValue: %d ACFlag: %b", ItemNo, returnValue, ACFlag));
                return returnValue;

            }

            /**
             * @param ItemNo
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int controlBaseSpecificAction(int ItemNo) throws RemoteException {

                Log.i(TAG, String.format("Start -- controlBaseSpecificAction(int ItemNo) ItemNo: %d ACFlag: %b", ItemNo, ACFlag));
                int returnValue = 0;
                Log.i(TAG, String.format("End -- controlBaseSpecificAction(int ItemNo) ItemNo: %d returnValue: %d ACFlag: %b", ItemNo, returnValue, ACFlag));
                return returnValue;

            }

            @Override
            public int controlSpecificActionStop(boolean CanStop) throws RemoteException {

                Log.i(TAG, String.format("Start -- controlSpecificActionStop(boolean CanStop)  CanStop: %b ACFlag: %b", CanStop, ACFlag));

                int returnValue = mMotionAPI.controlSpecificActionStopBridge(CanStop);
                Log.i(TAG, String.format("End -- controlSpecificActionStop(boolean CanStop) CanStop: %b returnValue: %d ACFlag: %b", CanStop, returnValue, ACFlag));

                return returnValue;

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

                Log.i(TAG, String.format("Start -- TrajectoryPlanning(int Num) Num: %d ACFlag: %b", Num, ACFlag));

                int returnValue = mMotionAPI.TrajectoryPlanningBridge(Num);
                Log.i(TAG, String.format("End -- TrajectoryPlanning(int Num) Num: %d returnValue: %d ACFlag: %b", Num, returnValue, ACFlag));

                return returnValue;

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

                Log.i(TAG, String.format("Start -- getParameters(int CmdID, int Type) CmdID: %d Type: %d ACFlag: %b", CmdID, Type, ACFlag));

                int returnValue = mMotionAPI.getParametersBridge(CmdID, Type);
                Log.i(TAG, String.format("End -- getParameters(int CmdID, int Type) CmdID: %d  Type: %d returnValue: %d ACFlag: %b", CmdID, Type, returnValue, ACFlag));

                return returnValue;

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

                Log.i(TAG, String.format("Start -- setParameters(int CmdID, float[] CmdData) CmdID: %d ACFlag: %b", CmdID, ACFlag));

                int returnValue = mMotionAPI.setParametersBridge(CmdID, CmdData);
                Log.i(TAG, String.format("End -- setParameters(int CmdID, float[] CmdData) CmdID: %d returnValue: %d ACFlag: %b", CmdID, returnValue, ACFlag));

                return returnValue;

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

                Log.i(TAG, String.format("Start -- smoothInTask(float PosY, float PosZ, float time) PosY: %3.5f PosZ: %3.5f time: %3.5f ACFlag: %b", PosY, PosZ, time, ACFlag));

                int returnValue = mMotionAPI.smoothInTaskBridge(PosY, PosZ, time);
                Log.i(TAG, String.format("End -- smoothInTask(float PosY, float PosZ, float time) PosY: %3.5f PosZ: %3.5f time: %3.5f returnValue: %d ACFlag: %b", PosY, PosZ, time, returnValue, ACFlag));

                return returnValue;

            }

            /**
             * @param DockingFlag
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int dockingStart(boolean DockingFlag) throws RemoteException {

                Log.i(TAG, String.format("Start -- dockingStart(boolean DockingFlag) DockingFlag: %b ACFlag: %b", DockingFlag, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- dockingStart(boolean DockingFlag) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                int returnValue = mMotionAPI.dockingStartBridge(DockingFlag);
                Log.i(TAG, String.format("End -- dockingStart(boolean DockingFlag) DockingFlag: %b returnValue: %d ACFlag: %b", DockingFlag, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- dockingStart(boolean DockingFlag) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            @Override
            public int BasePosCtrl(float X, float Y, float Theta, float Time) throws RemoteException {

                Log.i(TAG, String.format("Start -- BasePosCtrl(float X, float Y, float Theta, float Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f ACFlag: %b", X, Y, Theta, Time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- BasePosCtrl(float X, float Y, float Theta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- BasePosCtrl(float X, float Y, float Theta, float Time) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                float thetaABS = Math.abs(Theta);
                double xDouble = (double) X;
                xDouble = Math.abs(xDouble);
                double yDouble = (double) Y;
                yDouble = Math.abs(yDouble);

                float distance = (float) Math.sqrt(((xDouble * xDouble) + (yDouble * yDouble)));

                float baseMoveSpeedUser = distance / Time,
                        baseRotateSpeedUser = thetaABS / Time;

                if (distance != 0.0f) {
                    if (baseMoveSpeedUser > baseMoveSpeedMax)
                        return e_rtn.FailOutOfBounds;
                } else {
                    if (baseRotateSpeedUser > baseRotateSpeedMax)
                        return e_rtn.FailOutOfBounds;
                }


                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1);
                Log.i(TAG, String.format("Check -- BasePosCtrl(float X, float Y, float Theta, float Time) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));

                Log.i(TAG, String.format("Invoking -- mMotionAPI.basePosCtrlBridge(X, Y, Theta, Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f ACFlag: %b", X, Y, Theta, Time, ACFlag));

                int returnValue;
                if (zmc_obstacle_avoidance == 1) {
                    returnValue = mMotionAPI.basePosCtrlBridge(X, Y, Theta, Time);
                    Log.i(TAG, String.format("Check -- BasePosCtrl(float X, float Y, float Theta, float Time) e_AvoidMode.Normal"));
                }
                else {
                    returnValue = mMotionAPI.basePosCtrlBridge(X, Y, Theta, Time, e_AvoidMode.ByPass);
                    Log.i(TAG, String.format("Check -- BasePosCtrl(float X, float Y, float Theta, float Time) e_AvoidMode.ByPass"));
                }

                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- BasePosCtrl(float X, float Y, float Theta, float Time)");
                Log.i(TAG, String.format("End -- BasePosCtrl(float X, float Y, float Theta, float Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f returnValue: %d ACFlag: %b", X, Y, Theta, Time, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- BasePosCtrl(float X, float Y, float Theta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Turn on/off the obstacle-avoidance algorithm
             *
             * @param AvoidanceMode 0x00 : Bypass the obstacle-avoidance algorithm ;
             *                      0x01 : Turn on the obstacle-avoidance algorithm ;
             *                      0x02 : Stop if detect obstacle ;
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setAvoidanceMode(int AvoidanceMode) throws RemoteException {

                Log.i(TAG, String.format("Start -- setAvoidanceMode(int AvoidanceMode) AvoidanceMode: %d ACFlag: %b", AvoidanceMode, ACFlag));

                int returnValue = mMotionAPI.setAvoidanceModeBridge(AvoidanceMode);
                Log.i(TAG, String.format("End -- setAvoidanceMode(int AvoidanceMode) AvoidanceMode: %d returnValue: %d ACFlag: %b", AvoidanceMode, returnValue, ACFlag));

                return returnValue;

            }


            @Override
            public String getVersionNO() throws RemoteException {

                Log.i(TAG, String.format("Start -- getVersionNO() ACFlag: %b", ACFlag));
                String returnValue = mMotionAPI.getVersionNOBridge();
                Log.i(TAG, String.format("End -- getVersionNO() returnValue: %s ACFlag: %b", returnValue, ACFlag));
                return returnValue;

            }

            @Override
            public int resetOdometry(float X, float Y, float Theta) throws RemoteException {

                Log.i(TAG, String.format("Start -- resetOdometry(float X, float Y, float Theta) X: %3.5f Y: %3.5f Theta: %3.5f ACFlag: %b", X, Y, Theta, ACFlag));

                float[] CmdData = {X, Y, Theta};   // (m, m, rad)
                int returnValue = mMotionAPI.setOdometryBridge(CmdData);
                Log.i(TAG, String.format("End -- resetOdometry(float X, float Y, float Theta) X: %3.5f Y: %3.5f Theta: %3.5f returnValue: %d ACFlag: %b", X, Y, Theta, returnValue, ACFlag));

                return returnValue;

            }

            @Override
            public int remoteCtrlNeck(int dir) throws RemoteException {

                Log.i(TAG, String.format("Start -- remoteCtrlNeck(int dir) dir: %d ACFlag: %b", dir, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- remoteCtrlNeck(int dir) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                float stepYawVel = 0.1745f * 2, stepPitchVel = 0.1745f * 2;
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
                Log.i(TAG, String.format("Invoking -- mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel) yawVel: %3.5f pitchVel: %3.5f ACFlag: %b", yawVel, pitchVel, ACFlag));
                int returnValue = mMotionAPI.ctrlNeckVelBridge(yawVel, pitchVel);
                Log.i(TAG, String.format("End -- remoteCtrlNeck(int dir) dir: %d returnValue: %d ACFlag: %b", dir, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- remoteCtrlNeck(int dir) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            @Override
            public int setBaseVelocity(float velocityMax) throws RemoteException {

                Log.i(TAG, String.format("Start -- setBaseVelocity(float velocityMax) velocityMax: %3.5f ACFlag: %b", velocityMax, ACFlag));

                float[] CmdData = new float[2];
                CmdData[0] = velocityMax;
                CmdData[1] = velocityMax;
                mMotionAPI.setMotorVelocityBridge((short) 2, CmdData);
                int returnValue = mMotionAPI.setMotorVelocityBridge((short) 3, CmdData);
                Log.i(TAG, String.format("End -- setBaseVelocity(float velocityMax) velocityMax: %3.5f returnValue: %d ACFlag: %b", velocityMax, returnValue, ACFlag));

                return returnValue;

            }

            /**
             * @param CmdID
             * @param MotorNo
             * @param Type
             * @param CmdData
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */

            @Override
            public int setMotorParameter(int CmdID, int MotorNo, int Type, float[] CmdData) throws RemoteException {

                Log.i(TAG, String.format("Start -- setMotorParameter(int CmdID, int MotorNo, int Type, float[] CmdData) CmdID: %d MotorNo: %d  Type: %d ACFlag: %b", CmdID, MotorNo, Type, ACFlag));

                int returnValue = mMotionAPI.setMotorParameterBridge(CmdID, (short) MotorNo, (short) Type, CmdData);
                Log.i(TAG, String.format("End -- setMotorParameter(int CmdID, int MotorNo, int Type, float[] CmdData) CmdID: %d MotorNo: %d Type: %d returnValue: %d ACFlag: %b", CmdID, MotorNo, Type, returnValue, ACFlag));

                return returnValue;

            }

            @Override
            public int MultiSegments(float[] TargetPose1DArray) throws RemoteException {

                Log.i(TAG, String.format("Start -- MultiSegments(float[] TargetPose1DArray) ACFlag: %b", ACFlag));

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- MultiSegments(float[] TargetPose1DArray) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.MultiSegmentsBridge(TargetPose1DArray);
                Log.i(TAG, String.format("End -- MultiSegments(float[] TargetPose1DArray) returnValue: %d ACFlag: %b", returnValue, ACFlag));

                return returnValue;

            }

            @Override
            public int setMotorVelocityBridge(int MotorNo, float[] CmdData) throws RemoteException {

                Log.i(TAG, String.format("Start -- setMotorVelocityBridge(int MotorNo, float[] CmdData) MotorNo: %d ACFlag: %b", MotorNo, ACFlag));

                int returnValue = mMotionAPI.setMotorVelocityBridge((short) MotorNo, CmdData);
                Log.i(TAG, String.format("End -- setMotorVelocityBridge(int MotorNo, float[] CmdData) MotorNo: %d returnValue: %d ACFlag: %b", MotorNo, returnValue, ACFlag));

                return returnValue;

            }

            @Override
            public int setMotorAccelerationBridge(int MotorNo, float[] CmdData) throws RemoteException {

                Log.i(TAG, String.format("Start -- setMotorAccelerationBridge(int MotorNo, float[] CmdData) MotorNo: %d ACFlag: %b", MotorNo, ACFlag));

                int returnValue = mMotionAPI.setMotorAccelerationBridge((short) MotorNo, CmdData);
                Log.i(TAG, String.format("End -- setMotorAccelerationBridge(int MotorNo, float[] CmdData) MotorNo: %d returnValue: %d ACFlag: %b", MotorNo, returnValue, ACFlag));

                return returnValue;
            }

            @Override
            public int ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) throws RemoteException {

                Log.i(TAG, String.format("Start -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) yawAngleRadians: %3.5f pitchAngleRadians: %3.5f speedLevel: %d ACFlag: %b", yawAngleRadians, pitchAngleRadians, speedLevel, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if ((yawAngleRadians > neckCtrlYawLeftMax) || (yawAngleRadians < neckCtrlYawRightMax)) {
                    Log.i(TAG, String.format("Return e_rtn.FailOutOfBounds -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) yawAngleRadians: %3.5f", yawAngleRadians));
                    return e_rtn.FailOutOfBounds;
                }

                if ((pitchAngleRadians > neckCtrlPitchUpMax) || (pitchAngleRadians < neckCtrlPitchDownMax)) {
                    Log.i(TAG, String.format("Return e_rtn.FailOutOfBounds -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) pitchAngleRadians: %3.5f", pitchAngleRadians));
                    return e_rtn.FailOutOfBounds;
                }

                JointAngle = new float[]{(float) SensorData[e_Sensor.NeckYawEnc], (float) SensorData[e_Sensor.NeckPitchEnc]};
                // Log.i(TAG, String.format("Check neckjoint -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) NeckYaw: %3.5f NeckPitch: %3.5f", JointAngle[0] ,JointAngle[1]));

                float yawAngleRadiansDiff = yawAngleRadians - JointAngle[0];
                yawAngleRadiansDiff = Math.abs(yawAngleRadiansDiff);
                float pitchAngleRadiansDiff = pitchAngleRadians - JointAngle[1];
                pitchAngleRadiansDiff = Math.abs(pitchAngleRadiansDiff);

                // Log.i(TAG, String.format("neckCtrlYawSpeedLevelUnit : %3.5f", neckCtrlYawSpeedLevelUnit ));
                // Log.i(TAG, String.format("yawAngleRadians pitchAngleRadians speedLevel  : %3.5f %3.5f %d ", yawAngleRadians, pitchAngleRadians, speedLevel));
                // Log.i(TAG, String.format("yawAngleRadiansDiff pitchAngleRadiansDiff speedLevel  : %3.5f %3.5f %d ", yawAngleRadiansDiff, pitchAngleRadiansDiff,speedLevel));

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
                Log.i(TAG, String.format("Invoking -- mMotionAPI.ctrlNeckJointBridge(yawAngleRadians, yawTime, pitchAngleRadians, pitchTime) yawAngleRadians: %3.5f yawTime: %3.5f pitchAngleRadians: %3.5f pitchTime: %3.5f ACFlag: %b", yawAngleRadians, yawTime, pitchAngleRadians, pitchTime, ACFlag));
                int returnValue = mMotionAPI.ctrlNeckJointBridge(yawAngleRadians, yawTime, pitchAngleRadians, pitchTime);
                Log.i(TAG, String.format("End -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) yawAngleRadians: %3.5f pitchAngleRadians: %3.5f speedLevel: %d returnValue: %d  ACFlag: %b", yawAngleRadians, pitchAngleRadians, speedLevel, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- ctrlNeckJointSpeedLevel(float yawAngleRadians, float pitchAngleRadians, int speedLevel) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }


                return returnValue;

            }

            @Override
            public int BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) throws RemoteException {

                Log.i(TAG, String.format("Start -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel)"));
                Log.i(TAG, String.format("Start -- x: %3.5f y: %3.5f thetaRadians: %3.5f speedLevel: %d ACFlag: %b", x, y, thetaRadians, speedLevel, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                float thetaRadiansABS = Math.abs(thetaRadians);
                float basePosCtrlTime = 0;
                double xDouble = (double) x;
                xDouble = Math.abs(xDouble);
                double yDouble = (double) y;
                yDouble = Math.abs(yDouble);

                float distance = (float) Math.sqrt(((xDouble * xDouble) + (yDouble * yDouble)));

                // Log.i(TAG, String.format("BasePosCtrlSpeedLevel x: %3.5f  y: %3.5f thetaRadians: %3.5f speedLevel: %d ", x, y,thetaRadians, speedLevel));
                // Log.i(TAG, String.format("baseMoveSpeedLevelUnit: %3.5f ", baseMoveSpeedLevelUnit));

                switch (speedLevel) {
                    case 1:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[0][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[0][1];
                        break;
                    case 2:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[1][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[1][1];
                        break;
                    case 3:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[2][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[2][1];
                        break;
                    case 4:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[3][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[3][1];
                        break;
                    case 5:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[4][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[4][1];
                        break;
                    case 6:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[5][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[5][1];
                        break;
                    case 7:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[6][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[6][1];
                        break;
                    default:
                        return e_rtn.FailOutOfBounds;
                }

                Log.i(TAG, String.format("Invoking -- mMotionAPI.basePosCtrlBridge(x, y, thetaRadians, basePosCtrlTime)"));
                Log.i(TAG, String.format("Invoking -- x: %3.5f y: %3.5f thetaRadians: %3.5f basePosCtrlTime: %3.5f ACFlag: %b", x, y, thetaRadians, basePosCtrlTime, ACFlag));
      
                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1);
                Log.i(TAG, String.format("Check -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));

                int returnValue;
                if (zmc_obstacle_avoidance == 1) {
                     returnValue = mMotionAPI.basePosCtrlBridge(x, y, thetaRadians, basePosCtrlTime);
                     Log.i(TAG, String.format("Check -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) e_AvoidMode.Normal"));
                }
                else {
                     returnValue = mMotionAPI.basePosCtrlBridge(x, y, thetaRadians, basePosCtrlTime, e_AvoidMode.ByPass);
                     Log.i(TAG, String.format("Check -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) e_AvoidMode.ByPass"));
                }

                if (returnValue == e_rtn.ExceedVelBound) {
                    returnValue = e_rtn.Pass;
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.Pass -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel)"));
                }
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel)");
                Log.i(TAG, String.format("End -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel)"));
                Log.i(TAG, String.format("End -- x: %3.5f y: %3.5f thetaRadians: %3.5f speedLevel: %d basePosCtrlTime: %3.5f returnValue: %d ACFlag: %b", x, y, thetaRadians, speedLevel, basePosCtrlTime, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- BasePosCtrlSpeedLevel(float x, float y, float thetaRadians, int speedLevel) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            @Override
            public int performPredefinedAction(int ItemNo) throws RemoteException {

                Log.i(TAG, String.format("Start -- performPredefinedAction(int ItemNo) ItemNo: %d ACFlag: %b", ItemNo, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- performPredefinedAction(int ItemNo) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                predefinedActionUnderGoing = true;

                int returnValue = mMotionAPI.controlSpecificActionBridge(ItemNo, ACFlag);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- performPredefinedAction(int ItemNo)");
                Log.i(TAG, String.format("End -- performPredefinedAction(int ItemNo) ItemNo: %d  returnValue: %d ACFlag: %b", ItemNo, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- performPredefinedAction(int ItemNo) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                predefinedActionUnderGoing = false;

                return returnValue;

            }

            @Override
            public int adjustLoopPredefinedActionTempo(float tempo) throws RemoteException {

                Log.i(TAG, String.format("Start -- adjustLoopPredefinedActionTempo(float tempo) tempo: %3.5f ACFlag: %b", tempo, ACFlag));

                int returnValue = mMotionAPI.adjustTempoBridge(tempo);
                Log.i(TAG, String.format("End -- adjustLoopPredefinedActionTempo(float tempo) tempo: %3.5f returnValue: %d ACFlag: %b", tempo, returnValue, ACFlag));

                return returnValue;

            }

            @Override
            public int performChargingDockOperation(int Mode) throws RemoteException {

                Log.i(TAG, String.format("Start -- performChargingDockOperation(int Mode) Mode: %d ACFlag: %b", Mode, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- performChargingDockOperation(int Mode) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                int returnValue = mMotionAPI.goBackAwayStationBridge(Mode);
                Log.i(TAG, String.format("End -- performChargingDockOperation(int Mode) Mode: %d returnValue: %d ACFlag: %b", Mode, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- performChargingDockOperation(int Mode) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            @Override
            public int absMoveTo(float absX, float absY, float absTheta, float Time) throws RemoteException {

                Log.i(TAG, String.format("Start -- absMoveTo(float absX, float absY, float absTheta, float Time) absX: %3.5f absY: %3.5f absTheta: %3.5f Time: %3.5f ACFlag: %b", absX, absY, absTheta, Time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- absMoveTo(float absX, float absY, float absTheta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC -- absMoveTo(float absX, float absY, float absTheta, float Time) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }
 
                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1);
                Log.i(TAG, String.format("Check -- absMoveTo(float absX, float absY, float absTheta, float Time) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));

                int returnValue;
                if (zmc_obstacle_avoidance == 1) {
                    returnValue = mMotionAPI.absMoveToBridge(absX, absY, absTheta, Time);
                    Log.i(TAG, String.format("Check -- absMoveTo(float absX, float absY, float absTheta, float Time) e_AvoidMode.Normal"));
                }
                else {
                    returnValue = mMotionAPI.absMoveToBridge(absX, absY, absTheta, Time, e_AvoidMode.ByPass);
                    Log.i(TAG, String.format("Check -- absMoveTo(float absX, float absY, float absTheta, float Time) e_AvoidMode.ByPass"));
                }

                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- absMoveTo(float absX, float absY, float absTheta, float Time)");
                Log.i(TAG, String.format("End -- absMoveTo(float absX, float absY, float absTheta, float Time) absX: %3.5f absY: %3.5f absTheta: %3.5f Time: %3.5f returnValue: %d ACFlag: %b", absX, absY, absTheta, Time, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- absMoveTo(float absX, float absY, float absTheta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            @Override
            public void enableAntiDropping(byte DropIRNo, boolean mode) throws RemoteException {

                Log.i(TAG, String.format("Start -- enableAntiDropping(byte DropIRNo, boolean mode) DropIRNo: %d mode: %b ACFlag: %b", DropIRNo, mode, ACFlag));
                mMotionAPI.enableAntiDropping(DropIRNo, mode);
                Log.i(TAG, String.format("End -- enableAntiDropping(byte DropIRNo, boolean mode) DropIRNo: %d mode: %b ACFlag: %b", DropIRNo, mode, ACFlag));

            }

            /**
             * Drive the base with a relative distance/angle (x, y, theta) in cartesian coordinate
             *
             * @param relX             relative distance (m) in x-axis direction
             * @param relY             relative distance (m) in y-axis direction
             * @param relTheta         relative rotational angle (radian) in z-axis direction
             * @param doneOdometryData reported done odometry data and if return e_rtn.Pass, odometry data is assigned as 0
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) throws RemoteException {

                Log.i(TAG, String.format("Start -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) relX: %3.5f relY: %3.5f relTheta: %3.5f ACFlag: %b ", relX, relY, relTheta, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                startOdometryData[0] = SensorData[e_Sensor.Odometry_X];
                startOdometryData[1] = SensorData[e_Sensor.Odometry_Y];
                startOdometryData[2] = SensorData[e_Sensor.Odometry_Theta];

                // Log.i(TAG, String.format("Check odometry sensor data (first) -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) Odometry_X: %3.5f Odometry_Y: %3.5f Odometry_Theta: %3.5f ", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1);
                Log.i(TAG, String.format("Check -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));

                // block the command that under the tolerance of MCU
                int returnValue = mMotionAPI.blockNonsenseCommand(relX, relY, relTheta);
                if (returnValue == e_rtn.Pass) {

                    if (zmc_obstacle_avoidance == 1) {
                        returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, e_AvoidMode.Normal);
                        Log.i(TAG, String.format("Check -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) e_AvoidMode.Normal"));
                    }
                    else {
                        returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, e_AvoidMode.ByPass);
                        Log.i(TAG, String.format("Check -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) e_AvoidMode.ByPass"));
                    }


                } else if (returnValue == e_rtn.BlockCommand) {
                    returnValue = e_rtn.Pass;
                }

                if (returnValue != e_rtn.Pass) {
                    // Log.i(TAG, String.format("Check odometry sensor data (second)  -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) Odometry_X: %3.5f Odometry_Y: %3.5f Odometry_Theta: %3.5f ", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));

                    presentOdometryData[0] = SensorData[e_Sensor.Odometry_X];
                    presentOdometryData[1] = SensorData[e_Sensor.Odometry_Y];
                    presentOdometryData[2] = SensorData[e_Sensor.Odometry_Theta];

                    doneOdometryData[0] = presentOdometryData[0] - startOdometryData[0];
                    doneOdometryData[1] = presentOdometryData[1] - startOdometryData[1];
                    doneOdometryData[2] = presentOdometryData[2] - startOdometryData[2];

                    // Log.i(TAG, String.format("Check odometry sensor data (returnValue != e_rtn.Pass) -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) doneOdometryData[0]: %3.5f doneOdometryData[1]: %3.5f doneOdometryData[2]: %3.5f ", doneOdometryData[0], doneOdometryData[1], Math.toDegrees(doneOdometryData[2])));

                } else {

                    presentOdometryData[0] = 0;
                    presentOdometryData[1] = 0;
                    presentOdometryData[2] = 0;

                    doneOdometryData[0] = 0;
                    doneOdometryData[1] = 0;
                    doneOdometryData[2] = 0;

                    // Log.i(TAG, String.format("Check odometry sensor data (returnValue == e_rtn.Pass) -- relMoveToObstacleReturn doneOdometryData[0]: %3.5f doneOdometryData[1]: %3.5f doneOdometryData[2]: %3.5f ", doneOdometryData[0], doneOdometryData[1], Math.toDegrees(doneOdometryData[2])));

                }

                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData)");
                Log.i(TAG, String.format("End -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData) relX: %3.5f relY: %3.5f relTheta: %3.5f returnValue: %d  ACFlag: %b", relX, relY, relTheta, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- relMoveToObstacleReturn(float relX, float relY, float relTheta, float[] doneOdometryData KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * where the starting pose (ixA, iyA, ithetaA) is located in SubmapA in SessionA, and the target pose (ixB, iyB, ithetaB) is located in SubmapB in SessionB.
             *
             * @param SessionA starting pose is located in SessionA
             * @param SubmapA  starting pose map is located in SubmapA
             * @param ixA      starting pose x
             * @param iyA      starting pose y
             * @param ithetaA  starting pose theta
             * @param SessionB target pose is located in SessionB
             * @param SubmapB  target pose is located in SubmapB
             * @param ixB      target pose x
             * @param iyB      target pose y
             * @param ithetaB  target pose theta
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {

                Log.i(TAG, String.format("Start -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("Start -- SessionA: %d SubmapA: %d ixA: %3.5f iyA: %3.5f ithetaA: %3.5f SessionB: %d SubmapB: %d ixB: %3.5f iyB: %3.5f ithetaB: %3.5f ACFlag: %b", SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                // firstLaunch();
                dbLockBaseWheel();
                //Log.i(TAG,String.format("Before requestMapPermission() -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)"));
                //requestMapPermission();
                //Log.i(TAG,String.format("After requestMapPermission() -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)"));
                int returnValue = mMotionAPI.goFromAToBSubmapBridge(SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB);
                // Log.i(TAG, "After dbLockBaseWheel() -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)");
                Log.i(TAG, String.format("End -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("End -- SessionA: %d SubmapA: %d ixA: %3.5f iyA: %3.5f ithetaA: %3.5f SessionB: %d SubmapB: %d ixB: %3.5f iyB: %3.5f ithetaB: %3.5f ACFlag: %b", SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Drive the robot at a given translational velocity (vx) and rotational velocity (wz)
             *
             * @param vx   translational velocity (0.01 m/sec)
             * @param wz   (0.01 rad/sec)
             * @param time interval for speeding up to the target velocities
             * @return
             */
            @Override
            public int ctrlBaseVel(float vx, float wz, float time) throws RemoteException {

                Log.i(TAG, String.format("Start -- ctrlBaseVel(float vx, float wz, float time) vx: %3.5f wz: %3.5f time: %3.5f ACFlag: %b", vx, wz, time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- ctrlBaseVel(float vx, float wz, float time) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- ctrlBaseVel(float vx, float wz, float time) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int zmc_obstacle_avoidance = Settings.Global.getInt(applicationContext.getContentResolver(), "zmc_obstacle_avoidance", 1);
                Log.i(TAG, String.format("Check -- ctrlBaseVel(float vx, float wz, float time) zmc_obstacle_avoidance: %d", zmc_obstacle_avoidance));

                int returnValue;
                if (zmc_obstacle_avoidance == 1) {
                    returnValue = mMotionAPI.ctrlBaseVelBridge(vx, wz, time);
                    Log.i(TAG, String.format("Check -- ctrlBaseVel(float vx, float wz, float time) e_AvoidMode.Normal"));
                }
                else {
                    returnValue = mMotionAPI.ctrlBaseVelBridge(vx, wz, time, e_AvoidMode.ByPass);
                    Log.i(TAG, String.format("Check -- ctrlBaseVel(float vx, float wz, float time) e_AvoidMode.ByPass"));
                }

                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- ctrlBaseVel(float vx, float wz, float time)");
                Log.i(TAG, String.format("End -- ctrlBaseVel(float vx, float wz, float time) vx: %3.5f wz: %3.5f time: %3.5f returnValue: %d ACFlag: %b", vx, wz, time, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- ctrlBaseVel(float vx, float wz, float time) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Without avoidance, drive the base toward a direction in speed control. (Each time the velocity of the base will increase/decrease (vx, wz) = (0.025 m/sec, 0.314 rad/sec))
             * The vx is linear_velocity in (m/s), wz is angular_velocity (rad/s).  The max. velocity is limited by 0.4 m/sec, and the max. rotational speed is limited by 3.14 rad/sec
             *
             * @param dir 0: Stop, 1: Forward, 2: Backward, 3: TurnLeft, 4: TurnRight;
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int remoteCtrlBaseWithoutAvoidance(int dir) throws RemoteException {

                Log.i(TAG, String.format("Start -- remoteCtrlBaseWithoutAvoidance(int dir) dir: %d ACFlag: %b", dir, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- remoteCtrlBaseWithoutAvoidance(int dir) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- remoteCtrlBaseWithoutAvoidance(int dir) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.remoteCtrlBaseBridge(dir, e_AvoidMode.ByPass);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- remoteCtrlBaseWithoutAvoidance(int dir)");
                Log.i(TAG, String.format("End -- remoteCtrlBaseWithoutAvoidance(int dir) dir: %d returnValue: %d ACFlag: %b", dir, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- remoteCtrlBaseWithoutAvoidance(int dir) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Without avoidance, drive the base with a relative distance/angle (relX, relY, relTheta) in Cartesian coordinate
             *
             * @param relX     relative distance (m) in x-axis direction
             * @param relY     relative distance (m) in y-axis direction
             * @param relTheta relative rotational angle (radian) in z-axis direction
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int relMoveToWithoutAvoidance(float relX, float relY, float relTheta) throws RemoteException {

                Log.i(TAG, String.format("Start -- relMoveToWithoutAvoidance(float relX, float relY, float relTheta) relX: %3.5f relY: %3.5f relTheta: %3.5f ACFlag: %b ", relX, relY, relTheta, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- relMoveToWithoutAvoidance(float relX, float relY, float relTheta) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- relMoveToWithoutAvoidance(float relX, float relY, float relTheta) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                // block the command that under the tolerance of MCU
                int returnValue = mMotionAPI.blockNonsenseCommand(relX, relY, relTheta);
                if (returnValue == e_rtn.Pass) {
                    returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, e_AvoidMode.ByPass);
                } else if (returnValue == e_rtn.BlockCommand) {
                    returnValue = e_rtn.Pass;
                }

                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- relMoveToWithoutAvoidance(float relX, float relY, float relTheta)");
                Log.i(TAG, String.format("End -- relMoveToWithoutAvoidance(float relX, float relY, float relTheta) relX: %3.5f relY: %3.5f relTheta: %3.5f returnValue: %d ACFlag: %b", relX, relY, relTheta, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- relMoveToWithoutAvoidance(float relX, float relY, float relTheta) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Without avoidance, drive the base with a distance/angle/interval (x, y, theta, time) in Cartesian coordinate
             *
             * @param X     distance (m) in x-axis direction
             * @param Y     distance (m) in y-axis direction
             * @param Theta rotational angle (radian) in z-axis direction
             * @param Time  time interval
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time) throws RemoteException {

                Log.i(TAG, String.format("Start -- BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f ACFlag: %b", X, Y, Theta, Time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                float thetaABS = Math.abs(Theta);
                double xDouble = (double) X;
                xDouble = Math.abs(xDouble);
                double yDouble = (double) Y;
                yDouble = Math.abs(yDouble);

                float distance = (float) Math.sqrt(((xDouble * xDouble) + (yDouble * yDouble)));

                float baseMoveSpeedUser = distance / Time,
                        baseRotateSpeedUser = thetaABS / Time;

                if (distance != 0.0f) {
                    if (baseMoveSpeedUser > baseMoveSpeedMax)
                        return e_rtn.FailOutOfBounds;
                } else {
                    if (baseRotateSpeedUser > baseRotateSpeedMax)
                        return e_rtn.FailOutOfBounds;
                }

                Log.i(TAG, String.format("Invoking -- mMotionAPI.basePosCtrlBridge(X, Y, Theta, Time, e_AvoidMode.ByPass) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f ACFlag: %b", X, Y, Theta, Time, ACFlag));
                int returnValue = mMotionAPI.basePosCtrlBridge(X, Y, Theta, Time, e_AvoidMode.ByPass);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time)");
                Log.i(TAG, String.format("End -- BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time) X: %3.5f Y: %3.5f Theta: %3.5f Time: %3.5f returnValue: %d ACFlag: %b", X, Y, Theta, Time, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- BasePosCtrlWithoutAvoidance(float X, float Y, float Theta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Without avoidance, drive the base with a distance/angle/speedLevel (x, y, thetaRadians, speedLevel) in Cartesian coordinate
             *
             * @param x            distance (m) in x-axis direction
             * @param y            distance (m) in y-axis direction
             * @param thetaRadians rotational angle (radian) in z-axis direction
             * @param speedLevel   speed level
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel) throws RemoteException {

                Log.i(TAG, String.format("Start -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel)"));
                Log.i(TAG, String.format("Start -- x: %3.5f y: %3.5f thetaRadians: %3.5f speedLevel: %d ACFlag: %b", x, y, thetaRadians, speedLevel, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("return e_rtn.FailBatteryPluggedAC -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                float thetaRadiansABS = Math.abs(thetaRadians);
                float basePosCtrlTime = 0;
                double xDouble = (double) x;
                xDouble = Math.abs(xDouble);
                double yDouble = (double) y;
                yDouble = Math.abs(yDouble);

                float distance = (float) Math.sqrt(((xDouble * xDouble) + (yDouble * yDouble)));

                // Log.i(TAG, String.format("BasePosCtrlSpeedLevelWithoutAvoidance x: %3.5f  y: %3.5f thetaRadians: %3.5f speedLevel: %d ", x, y,thetaRadians, speedLevel));
                // Log.i(TAG, String.format("baseMoveSpeedLevelUnit: %3.5f ", baseMoveSpeedLevelUnit));

                switch (speedLevel) {
                    case 1:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[0][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[0][1];
                        break;
                    case 2:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[1][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[1][1];
                        break;
                    case 3:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[2][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[2][1];
                        break;
                    case 4:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[3][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[3][1];
                        break;
                    case 5:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[4][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[4][1];
                        break;
                    case 6:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[5][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[5][1];
                        break;
                    case 7:
                        if (distance != 0.0f)
                            basePosCtrlTime = distance / baseSpeedLevelArray[6][0];
                        else basePosCtrlTime = thetaRadiansABS / baseSpeedLevelArray[6][1];
                        break;
                    default:
                        return e_rtn.FailOutOfBounds;
                }

                Log.i(TAG, String.format("Invoking -- mMotionAPI.basePosCtrlBridge(x, y, thetaRadians, basePosCtrlTime, e_AvoidMode.ByPass)"));
                Log.i(TAG, String.format("Invoking -- x: %3.5f y: %3.5f thetaRadians: %3.5f basePosCtrlTime: %3.5f ACFlag: %b", x, y, thetaRadians, basePosCtrlTime, ACFlag));

                int returnValue = mMotionAPI.basePosCtrlBridge(x, y, thetaRadians, basePosCtrlTime, e_AvoidMode.ByPass);
                if (returnValue == e_rtn.ExceedVelBound) {
                    returnValue = e_rtn.Pass;
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.Pass -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel)"));
                }
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel)");
                Log.i(TAG, String.format("End -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel)"));
                Log.i(TAG, String.format("End -- x: %3.5f y: %3.5f thetaRadians: %3.5f speedLevel: %d returnValue: %d ACFlag: %b", x, y, thetaRadians, speedLevel, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- BasePosCtrlSpeedLevelWithoutAvoidance(float x, float y, float thetaRadians, int speedLevel) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Without avoidance, drive the base with a relative distance/angle/doneOdometryData (relX, relY, relTheta, doneOdometryData) in Cartesian coordinate
             *
             * @param relX             relative distance (m) in x-axis direction
             * @param relY             relative distance (m) in y-axis direction
             * @param relTheta         relative rotational angle (radian) in z-axis direction
             * @param doneOdometryData reported done odometry data and if return e_rtn.Pass, odometry data is assigned as 0
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int relMoveToObstacleReturnWithoutAvoidance(float relX, float relY, float relTheta, float[] doneOdometryData) throws RemoteException {

                Log.i(TAG, String.format("relMoveToObstacleReturnWithoutAvoidance -- it is now not implemented"));
                return e_rtn.FailOutOfBounds;

            }

            /**
             * Without avoidance, drive the robot to a given translational velocity (vx) and rotational speed (wz) within an interval (time).
             *
             * @param vx   translational velocity (0.01 m/sec)
             * @param wz   (0.01 rad/sec)
             * @param time interval for speeding up to the target velocities
             * @return
             */
            @Override
            public int ctrlBaseVelWithoutAvoidance(float vx, float wz, float time) throws RemoteException {

                Log.i(TAG, String.format("Start -- ctrlBaseVelWithoutAvoidance(float vx, float wz, float time) vx: %3.5f wz: %3.5f time: %3.5f ACFlag: %b", vx, wz, time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- ctrlBaseVelWithoutAvoidance(float vx, float wz, float time) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- ctrlBaseVelWithoutAvoidance(float vx, float wz, float time) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.ctrlBaseVelBridgeCV(vx, wz, time, e_AvoidMode.ByPass);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- ctrlBaseVelWithoutAvoidance(float vx, float wz, float time)");
                Log.i(TAG, String.format("End -- ctrlBaseVelWithoutAvoidance(float vx, float wz, float time) vx: %3.5f wz: %3.5f time: %3.5f returnValue: %d ACFlag: %b", vx, wz, time, returnValue, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- ctrlBaseVelWithoutAvoidance(float vx, float wz, float time) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Return base wheel lock status.
             *
             * @return If return true, Base Wheel is locked and vice versa.
             */
            @Override
            public boolean getBaseWheelLockStatus() throws RemoteException {

                Log.i(TAG, String.format("Start -- getBaseWheelLockStatus()"));
                int[] sensorStatus = mMotionAPI.mRobotSensorManager.getSensorStatus();

                if ((sensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_R) > 0) {
                    dbUnlockBaseWheel();
                }

                if ((sensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_R) > 0) {
                    dbUnlockBaseWheel();
                }

                Cursor cursor = applicationContext.getContentResolver().query(motionUri, new String[]{"id", "baseWheelStatus"}, null, null, null);
                cursor.moveToPosition(0);
                boolean returnValue = false;

                String baseWheelStatus = cursor.getString(1);
                Log.i(TAG, String.format("Check baseWheelStatus -- getBaseWheelLockStatus() baseWheelStatus: %s", baseWheelStatus));
                if (baseWheelStatus.equals("lock")) {
                    returnValue = true;
                    Log.d(TAG, "It is baseWheelStatus lock -- getBaseWheelLockStatus()");
                } else if (baseWheelStatus.equals("unlock")) {
                    returnValue = false;
                    Log.d(TAG, "It is baseWheelStatus unlock -- getBaseWheelLockStatus()");
                } else {
                    Log.d(TAG, "It is baseWheelStatus nothing --  getBaseWheelLockStatus()");
                }

                cursor.close();
                Log.i(TAG, String.format("End -- getBaseWheelLockStatus()"));
                return returnValue;
            }

            /**
             * Setup absMoveTo API environment.
             * true: Take the current coordinate as the reference coordinate for performing the motion based on this dummy coordinate
             * false: Set the dummy coordinate as (0, 0, 0)
             * Set the current pose as the base coordinate: createDummyCoordinate(true).
             */
            @Override
            public int createDummyCoordinate(boolean DummyCoordinate) throws RemoteException {

                Log.i(TAG, String.format("Start -- createDummyCoordinate(boolean DummyCoordinate) DummyCoordinate: %b ACFlag: %b", DummyCoordinate, ACFlag));

                int returnValue = mMotionAPI.createDummyCoordinateBridge(DummyCoordinate);
                Log.i(TAG, String.format("End -- createDummyCoordinate(boolean DummyCoordinate) DummyCoordinate: %b returnValue: %d ACFlag: %b", DummyCoordinate, returnValue, ACFlag));

                return returnValue;

            }

            /**
             * Without avoidance, move to a certain position according to the coordinate where Zenbo locates for minimizing the accumulated error.
             *
             * @param absX     the position (m) in x-axis direction of the Zenbo's coordinate
             * @param absY     the position (m) in y-axis direction of the Zenbo's coordinate
             * @param absTheta the rotational angle (rad) in z-axis direction of the Zenbo's coordinate
             * @param Time     Move to a certain position during the time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) throws RemoteException {

                Log.i(TAG, String.format("Start -- absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) absX: %3.5f absY: %3.5f absTheta: %3.5f Time: %3.5f ACFlag: %b", absX, absY, absTheta, Time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailDropIR_Lifted -- absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    return e_rtn.FailDropIR_Lifted;

                }

                if (ACFlag == true) {
                    Log.i(TAG, String.format("Return e_rtn.FailBatteryPluggedAC -- absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) ACFlag: %b", ACFlag));
                    return e_rtn.FailBatteryPluggedAC;
                }

                int returnValue = mMotionAPI.absMoveToBridge(absX, absY, absTheta, Time, e_AvoidMode.ByPass);
                dbLockBaseWheel();
                // Log.i(TAG, "After dbLockBaseWheel() -- absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) throws RemoteException");
                Log.i(TAG, String.format("End -- absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) absX: %3.5f absY: %3.5f absTheta: %3.5f Time: %3.5f ACFlag: %b", absX, absY, absTheta, Time, ACFlag));

                if (KidnappingFlag == true) {
                    Log.i(TAG, String.format("Replace returnValue with e_rtn.FailDropIR_Lifted -- absMoveToWithoutAvoidance(float absX, float absY, float absTheta, float Time) KidnappingFlag: %b", KidnappingFlag));
                    returnValue = e_rtn.FailDropIR_Lifted;

                }

                return returnValue;

            }

            /**
             * Initialize / reset the user-following API, in which the SafetyFlag is clear, AvoidMode is set as normal mode, and protection flags are clear.
             *
             * @return
             * @throws RemoteException
             */
            @Override
            public int initFollowUser() throws RemoteException {

                Log.i(TAG, String.format("Start -- initFollowUser() ACFlag: %b", ACFlag));

                int returnValue = mMotionAPI.initFollowUserBridge();
                Log.i(TAG, String.format("End -- initFollowUser() ACFlag: %b", ACFlag));

                return returnValue;

            }

            /**
             * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
             *
             * @param SessionA the floor where start pose is
             * @param SubmapA  the room where start pose is
             * @param ixA      current location of the robot in x-axis direction (m)
             * @param iyA      current location of the robot in y-axis direction (m)
             * @param ithetaA  current heading direction of the robot (radian)
             * @param SessionB the floor where target pose is
             * @param SubmapB  the room where target pose is
             * @param ixB      target position of the robot in x-axis direction (m)
             * @param iyB      target position of the robot in y-axis direction (m)
             * @param ithetaB  target heading direction of the robot (radian)
             * @return path exist return true, else return false
             */
            @Override
            public boolean checkPathExistence(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {

                Log.i(TAG, String.format("Start -- checkPathExistence(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("Start -- SessionA: %d SubmapA: %d ixA: %3.5f iyA: %3.5f ithetaA: %3.5f SessionB: %d SubmapB: %d ixB: %3.5f iyB: %3.5f ithetaB: %3.5f ACFlag: %b", SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB, ACFlag));
                //requestMapPermission();
                boolean returnValue = mMotionAPI.checkPathExistenceBridge(SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB);

                Log.i(TAG, String.format("End -- checkPathExistence(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB)"));
                Log.i(TAG, String.format("End -- SessionA: %d SubmapA: %d ixA: %3.5f iyA: %3.5f ithetaA: %3.5f SessionB: %d SubmapB: %d ixB: %3.5f iyB: %3.5f ithetaB: %3.5f returnValue: %b ACFlag: %b", SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB, returnValue, ACFlag));

                return returnValue;
            }

            /**
             * update all maps when sampling service informs
             *
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int reloadSubmap() throws RemoteException {
                Log.i(TAG, String.format("Start -- reloadSubmap()"));
                mMotionAPI.releaseSubmapBridge();
                requestMapPermission();
                Log.i(TAG, String.format("End -- reloadSubmap()"));
                return mMotionAPI.initSubmapBridge();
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
             *
             * @param dir : UP = 1, DOWN = 2, LEFT = 3, RIGHT = 4
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int remoteCtrlNeck(int dir) throws RemoteException {
                Log.i(TAG, String.format("remoteCtrlNeck(dir = %d)", dir));
                float stepYawVel = 0.1745f * 2, stepPitchVel = 0.1745f * 2;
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
            public int remoteCtrlBase(int dir, int AvoidMode) throws RemoteException {
                int result = mMotionAPI.remoteCtrlBaseBridge(dir, AvoidMode);
                Log.i(TAG, String.format("remoteCtrlBase returnValue = %d", result));
                return result;
            }

            /**
             * Control the neck rotation in yaw and pitch directions
             *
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
             * @param vx   translational velocity (0.01 m/sec)
             * @param wz   (0.01 rad/sec)
             * @param time interval for speeding up to the target velocities
             * @return
             */
            @Override
            public int ctrlBaseVel(float vx, float wz, float time, int AvoidMode) throws RemoteException {
                return mMotionAPI.ctrlBaseVelBridge(vx, wz, time, AvoidMode);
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
             *
             * @param relX     relative distance (m) in x-axis direction
             * @param relY     relative distance (m) in y-axis direction
             * @param relTheta relative rotational angle (radian) in z-axis direction
             * @return >0 Pass; <0 Fail
             */
            @Override
            public int relMoveTo(float relX, float relY, float relTheta, float time, int AvoidMode) throws RemoteException {

                if (time == 0) {

                    // block the command that under the tolerance of MCU
                    int returnValue = mMotionAPI.blockNonsenseCommand(relX, relY, relTheta);
                    if (returnValue == e_rtn.Pass) {
                        returnValue = mMotionAPI.relMoveToBridge(relX, relY, relTheta, AvoidMode);
                    } else if (returnValue == e_rtn.BlockCommand) {
                        returnValue = e_rtn.Pass;
                    }
                    return returnValue;
                } else {
                    return mMotionAPI.basePosCtrlBridge(relX, relY, relTheta, time, AvoidMode);
                }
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
             *
             * @param absX     the position (m) in x-axis direction of the Zenbo's coordinate
             * @param absY     the position (m) in y-axis direction of the Zenbo's coordinate
             * @param absTheta the rotational angle (rad) in z-axis direction of the Zenbo's coordinate
             * @param Time     Move to a certain position during the time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int absMoveTo(float absX, float absY, float absTheta, float Time, int AvoidMode) throws RemoteException {
                return mMotionAPI.absMoveToBridge(absX, absY, absTheta, Time, AvoidMode);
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
            public int goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {
                firstLaunch();
                int result = mMotionAPI.goFromAToBBridge(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
                return result;
            }

            @Override
            public int goFromAToBSubmap(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
//                firstLaunch();
                Log.i(TAG, String.format("goFromAToBSubmap"));
                //requestMapPermission();
                Log.i(TAG, String.format("after requestMapPermission"));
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
                return mMotionAPI.trackUserBridge(cvYawAngle, cvPitchAngle, ACFlag);
            }


            /**
             * Initialize / reset the user-following API, in which the SafetyFlag is clear, AvoidMode is set as normal mode, and protection flags are clear.
             *
             * @return
             * @throws RemoteException
             */
            @Override
            public int initFollowUser() throws RemoteException {
                return mMotionAPI.initFollowUserBridge();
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
            public int followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag) throws RemoteException {
                return mMotionAPI.followUserBridge(cvYawAngle, cvPitchAngle, cvRadius, PersonDetectFlag, ACFlag); // return mMotionAPI.followUserBridge(cvYawAngle_raw, cvPitchAngle_raw, cvRadius_raw, cvYawAngle, cvPitchAngle, cvRadius, ACFlag);
            }

            /**
             * Perform the specific action
             *
             * @param ItemNo         the number of the action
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
             *
             * @param CanStop if true, stop the specific action
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int controlSpecificActionStop(boolean CanStop) throws RemoteException {
                return mMotionAPI.controlSpecificActionStopBridge(CanStop);
            }

            /**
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
                return mMotionAPI.setParametersBridge(CmdID, CmdData);
            }

            /**
             * Turn on/off the obstacle-avoidance algorithm
             *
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
             *
             * @param X     The new odometry in x-axis direction
             * @param Y     The new odometry in y-axis direction
             * @param Theta The new odometry(rotational angle) in z-axis direction
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int resetOdometry(float X, float Y, float Theta) throws RemoteException {
                float[] CmdData = {X, Y, Theta};   // (m, m, rad)
                return mMotionAPI.setOdometryBridge(CmdData);
            }

            /**
             * Set the upper/lower bound of speed for both wheels
             *
             * @param velocityMax Upper bound of the velocity
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setBaseVelocity(float velocityMax) throws RemoteException {
                Log.i(TAG, String.format("setBaseVelocity(%3.3f)", velocityMax));
                float[] CmdData = new float[2];
                CmdData[0] = velocityMax;   // Upper
                CmdData[1] = -velocityMax;   // Lower /* second data is the minimum velocity. it should be negative or smaller maximum velocity */
                mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
                return mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
            }

            @Override
            public int setMotorParameter(int CmdID, int MotorNo, int Type, float[] CmdData) throws RemoteException {
                return mMotionAPI.setMotorParameterBridge(CmdID, (short) MotorNo, (short) Type, CmdData);
            }

            /**
             * Set a specific parameter for a motor's speed
             *
             * @param MotorNo yaw: 0, pitch: 1, left wheel: 2, right wheel: 3
             * @param CmdData the first element is upper bound, the second one is lower bound
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setMotorVelocityBridge(int MotorNo, float[] CmdData) throws RemoteException {
                return mMotionAPI.setMotorVelocityBridge((short) MotorNo, CmdData);
            }

            /**
             * Set a specific parameter for a motor's acceleration
             *
             * @param MotorNo yaw: 0, pitch: 1, left wheel: 2, right wheel: 3
             * @param CmdData the first element is upper bound, the second one is lower bound
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setMotorAccelerationBridge(int MotorNo, float[] CmdData) throws RemoteException {
                return mMotionAPI.setMotorAccelerationBridge((short) MotorNo, CmdData);
            }

            /**
             * Set Zenbo's velocity in task space
             *
             * @param Vel   translational velocity
             * @param Omega rotational velocity
             * @param Time  speed up during the time
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int setTaskSpaceVel(float Vel, float Omega, float Time) throws RemoteException {
                return mMotionAPI.setTaskSpaceVelBridge(Vel, Omega, Time);
            }

            @Override
            public String getVersionNO() throws RemoteException {
                String serviceVerName = "DEFAULT";
                try {
                    PackageInfo mPackageInfo = getPackageManager().getPackageInfo(getPackageName(), 0);
                    serviceVerName = mPackageInfo.versionName;
                    Log.i(TAG, String.format("MotionService version Name: %s", serviceVerName));
                } catch (PackageManager.NameNotFoundException e) {
                    e.printStackTrace();
                }

                return serviceVerName;
            }

            @Override
            public int setBaseTurningCoeff(float cvSF, float cvSFL, float cvSFR, float cvSL, float cvSR) throws RemoteException {
                return mMotionAPI.setBaseTurningCoeffBridge(cvSF, cvSFL, cvSFR, cvSL, cvSR);
            }

            @Override
            public boolean enableDataScienceService(boolean EnableSwitch) throws RemoteException {
                DataScienceOn = EnableSwitch;
                return DataScienceOn;
            }

            /**
             * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
             *
             * @param SessionA the floor where start pose is
             * @param SubmapA  the room where start pose is
             * @param ixA      current location of the robot in x-axis direction (m)
             * @param iyA      current location of the robot in y-axis direction (m)
             * @param ithetaA  current heading direction of the robot (radian)
             * @param SessionB the floor where target pose is
             * @param SubmapB  the room where target pose is
             * @param ixB      target position of the robot in x-axis direction (m)
             * @param iyB      target position of the robot in y-axis direction (m)
             * @param ithetaB  target heading direction of the robot (radian)
             * @return path exist return true, else return false
             */
            @Override
            public boolean checkPathExistence(int SessionA, int SubmapA, float ixA, float iyA, float ithetaA, int SessionB, int SubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {
                //requestMapPermission();
                return mMotionAPI.checkPathExistenceBridge(SessionA, SubmapA, ixA, iyA, ithetaA, SessionB, SubmapB, ixB, iyB, ithetaB);
            }

            /**
             * update all maps when sampling service informs
             *
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int reloadSubmap() throws RemoteException {
                mMotionAPI.releaseSubmapBridge();
                requestMapPermission();

                return mMotionAPI.initSubmapBridge();
            }

            /**
             * Set the tempo of the specific action
             *
             * @param tempo if tempo smaller than 1, Zenbo will do specific action fast.
             * @return >0 Pass; <0 Fail
             * @throws RemoteException
             */
            @Override
            public int adjustTempo(float tempo) throws RemoteException {
                if (tempo < 0) {
                    return e_rtn.TempoBound;
                } else {
                    return mMotionAPI.adjustTempoBridge(tempo);
                }
            }

            /**
             * Set the docking retry times
             *
             * @param retryTimes
             * @throws RemoteException
             */
            @Override
            public void setDockingRetryTime(int retryTimes) throws RemoteException {
                mMotionAPI.setDockingRetryTimeBridge(retryTimes);
            }

        };
    }


    private RobotControlCallback.Stub robotControlCallback = new RobotControlCallback.Stub() {

        @Override
        public void onFeedbackPacket(byte[] buffer) {  // buffer is the original packet including "aa55"
            mMotionAPI.mRobotSensorManager.updateSensorStatus(buffer);
            mSensorHandler.sendMessage(mSensorHandler.obtainMessage(mMotionAPI.mRobotSensorManager.BUMP_SENSOR)); // send sensor data and show the result in every second
        }

    };

    private Handler mSensorHandler = new Handler() {
        @Override
        public void handleMessage(Message msg) {
            switch (msg.what) {
            }
        }
    };

    private final Handler mHandler = new Handler() {
        @Override
        public void handleMessage(Message msg) {
            final int N = mServerCallBacks.beginBroadcast();
            switch (msg.what) {
                case MotionAPI.BUMP_SENSOR:
                    for (int i = 0; i < N; i++) {
                        try {
                            String StatusMsg = mMotionAPI.mRobotSensorManager.convertStatusMsg(mMotionAPI.mRobotSensorManager.getSensorStatus(), mMotionAPI.mRobotSensorManager.getSensorData(), mMotionAPI.mRobotSensorManager.getFirmwareStatus());
                            mServerCallBacks.getBroadcastItem(i).outSensorStatus(StatusMsg);
                        } catch (RemoteException e) {
                            Log.i(TAG, "RemoteException");
                        }
                    }
                    mServerCallBacks.finishBroadcast();
                    sendMessageDelayed(obtainMessage(mMotionAPI.mRobotSensorManager.BUMP_SENSOR), mMotionAPI.mRobotSensorManager.sampleTime);
                    break;
                default:
                    super.handleMessage(msg);
            }
        }
    };

    @Override
    public void onCreate() {
        super.onCreate();
        // Load Hardware ID from the file: hardwareid
        mMotionAPI.setHardwareID(readHardwareID());

        Log.i(TAG, "--onCreate()-->");
        mHandler.sendEmptyMessage(MotionAPI.BUMP_SENSOR);
        // noinspection ResourceType
        robotControlManager = (RobotControlManager) getSystemService(Context.ROBOTCONTROL_SERVICE);
        mSensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        this.registerReceiver(this.batteryInfoReceiver, new IntentFilter(Intent.ACTION_BATTERY_CHANGED));

        IntentFilter intentFilter = new IntentFilter();
        intentFilter.addAction("android.asus.action.KIDNAP_LIFT_DETECTION");
        intentFilter.addAction("android.asus.action.KIDNAP_DETECTION");
        this.registerReceiver(this.kidnappingInfoReceiver, intentFilter);

        motionUri = Uri.parse(MOTION_CONTENT_URI);
        // disable/enable DropIR & Bumping-Detection by ContentProvider
        // motionContentProviderUri = Uri.parse(MOTION_CONTENT_PROVIDER_URI);
        try {
            robotControlManager.registerFeedbackPacketCallback(robotControlCallback);
            mMotionAPI.setContext(this);
            mMotionAPI.mRobotSendCommand.setRobotControlManager(robotControlManager);
            mMotionAPI.mRobotSensorManager.setSensorManager(mSensorManager);
            applicationContext = this.getApplicationContext();
            getContentResolver().registerContentObserver(motionUri, true, motionContentObserver);
            // disable/enable DropIR & Bumping-Detection by ContentProvider
            // getContentResolver().registerContentObserver(motionContentProviderUri, true, motionContentProviderObserver);
            Log.i(TAG, "--onCreate().RegisterFeedbackPacketCB-->");
        } catch (Exception e) {
            e.printStackTrace();
        }
        // Init Sensor Manager
        mMotionAPI.mRobotSensorManager.initSensorManager();
        this.initSensorManager();
        // bind data science service
        bindDataScienceService();
        // Register Sensor Manager
        mMotionAPI.mRobotSensorManager.sensorManagerRegister();
        this.sensorManagerRegister();
        // init robot avoidance manager
        initRobotAvoidanceManager();
        timerRobotAvoidanceManager = new Timer(true);
        timerRobotAvoidanceManager.schedule(new RobotAvoidanceManagerTimerTask(), 0, samplingRateTimer);
    }

    private BroadcastReceiver batteryInfoReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context ctxt, Intent intent) {

            String acOrUSB = "";
            int plugged = intent.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0);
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

            Log.i(TAG, String.format("Battery status: %s %b, voltage: %d", acOrUSB, ACFlag, voltage));

            try {
                mMotionAPI.requestBatteryInfo(ACFlag, voltage);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    };

    private BroadcastReceiver kidnappingInfoReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context ctxt, Intent intent) {

            String KidnappingDetectionServiceAction = intent.getAction();
            Log.i(TAG, String.format("kidnappingInfoReceiver: %s,", KidnappingDetectionServiceAction));

            if (KidnappingDetectionServiceAction.compareTo("android.asus.action.KIDNAP_LIFT_DETECTION") == 0) {
                Log.i(TAG, String.format("kidnappingInfoReceiver: Lift up Zenbo from the floor"));
                KidnappingFlag = true;
                try {

                    if (true == predefinedActionUnderGoing) {
                        mMotionAPI.controlSpecificActionStopBridge(true);
                    } else {

                        if (mMotionAPI.docking_StatusBusy == true) {

                            mMotionAPI.UpdateKidnapping(KidnappingFlag);
                            mMotionAPI.goBackAwayStationBridge(e_Docking.Mode_Stop);

                        } else {

                            mMotionAPI.StopBridge(e_MotorNo.AllNeck, (float) 0.2);
                            mMotionAPI.StopBridge(e_MotorNo.AllWheel, (float) 0.2);
                        }

                    }

                } catch (RemoteException e) {
                    Log.i(TAG, "RemoteException");
                }
                dbLockBaseWheel();
            }

            if (KidnappingDetectionServiceAction.compareTo("android.asus.action.KIDNAP_DETECTION") == 0) {
                Log.i(TAG, String.format("kidnappingInfoReceiver: Put down Zenbo on the floor"));
                KidnappingFlag = false;
            }

        }
    };


    @Override
    public void onDestroy() {
        Log.i(TAG, "--onDestroy()-->");
        // Unregiester Sensor Manager
        robotControlManager.unregisterFeedbackPacketCallback(robotControlCallback);
        this.unregisterReceiver(this.batteryInfoReceiver);
        this.unregisterReceiver(this.kidnappingInfoReceiver);
        mSensorManager.unregisterListener(mMotionAPI.mRobotSensorManager);
        mServerCallBacks.kill();
        mHandler.removeMessages(mMotionAPI.mRobotSensorManager.BUMP_SENSOR);
        getContentResolver().unregisterContentObserver(motionContentObserver);
        // disable/enable DropIR & Bumping-Detection by ContentProvider
        // getContentResolver().unregisterContentObserver(motionContentProviderObserver);
        unbindDataScienceService();
        super.onDestroy();
        // kill timerRobotAvoidanceManager and release mRobotAvoidanceManager
        if (timerRobotAvoidanceManager != null) {
            timerRobotAvoidanceManager.cancel();
            timerRobotAvoidanceManager = null;
        }
        if (mRobotAvoidanceManager != null) {
            mRobotAvoidanceManager.release();
            mRobotAvoidanceManager = null;
        }
    }

    @Override
    public IBinder onBind(Intent intent) {
        Log.i(TAG, "--onBind()-->IService | intent.getAction() = " + intent.getAction());
        // Activate the obstacle-avoidance and anti-dropping mechanisms for K.L. test
        mMotionAPI.setAvoidanceModeBridge(e_AvoidMode.Normal);
        mMotionAPI.enableAntiDropping((byte) 5, true);
        // disable DropIR by Properties
        String propertyValue = getSystemProperties("ro.build.no_cliff_detection", "");
        Log.i(TAG, String.format("propertyValue: %s ", propertyValue));
        if (propertyValue.compareTo("1") == 0) {
            mMotionAPI.enableAntiDropping((byte) 5, false);
            Log.d(TAG, "onBind: disable DropIR by Properties");
        }

        // disable/enable DropIR & Bumping-Detection by ContentProvider
        /*
        Cursor cursor = applicationContext.getContentResolver().query(motionContentProviderUri, new String[]{"id", "workNum", "sonar", "dropir", "bumping"}, null, null, null);
        cursor.moveToPosition(0);
        String dropIRStatus = cursor.getString(3);
        cursor.close();

        if ( dropIRStatus.equals("true") ) {
          mMotionAPI.enableAntiDropping((byte) 5, true);
          Log.d(TAG, "onBind dropIRStatus true");
        }
        else {
          mMotionAPI.enableAntiDropping((byte) 5, false);
          Log.d(TAG, "onBind dropIRStatus false");
        }
        */
        baseWheelStatusChange();

        if (intent.getAction().equals("android.intent.action.MotionService")) {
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
    public void onRebind(Intent intent) {
        // Register Sensor Manager again
        Log.i(TAG, String.format("--onRebind()-->"));
        mMotionAPI.mRobotSensorManager.sensorManagerRegister();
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
                Log.i(TAG, String.format("Get permission from user!"));
            } else {
                Log.i(TAG, String.format("Fail to get permission from user!"));
            }
        }
    }

    private IRobotDataScienceServiceInterface robotDataScienceServiceInterface = null;
    private ServiceConnection mConnection = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            Log.i(TAG, String.format("Data Science Service Connected!"));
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
            Log.i(TAG, String.format("Data Science Service Disconnected!"));
        }
    };

    private IRobotDataScienceServiceCallBack robotDataScienceServiceCallBack = new IRobotDataScienceServiceCallBack.Stub() {
        @Override
        public void reportDetectionStatus(int detectionStatus) throws RemoteException {
            // Log.d(TAG, "Detection Status: " + detectionStatus);
            if (mMotionAPI.mRobotSensorManager.DataScienceDetectionStatus == e_BumpingStatus.Nothing && DataScienceOn) {
//                Log.i(TAG,String.format("DataScience On!"));
                mMotionAPI.mRobotSensorManager.DataScienceDetectionStatus = detectionStatus;
            }
            switch (detectionStatus) {
                case e_BumpingStatus.Trapping:
                    Log.i(TAG, String.format("Detection Status: Trapping!"));
                    break;
                case e_BumpingStatus.Bumping:
                    Log.i(TAG, String.format("Detection Status: Bumping!"));
                    break;
                case e_BumpingStatus.Nothing:
                    // Log.i(TAG, String.format("Detection Status: Nothing!"));
                    break;
                default:
                    break;
            }
        }
    };

    public void bindDataScienceService() {

        // open data science service
        Intent startIntent = new Intent("android.intent.action.RobotDataScienceService");
        startIntent.setPackage("com.asus.robot.datascience");
        startService(startIntent);
        Log.i(TAG, String.format("open data science service"));

        // bind data science service
        Intent bindIntent = new Intent("android.intent.action.RobotDataScienceService");
        bindIntent.setPackage("com.asus.robot.datascience");
        bindService(bindIntent, mConnection, BIND_AUTO_CREATE);
        Log.i(TAG, String.format("bind data science service"));
    }

    public void unbindDataScienceService() {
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
        Log.i(TAG, String.format("unbind data science service"));
    }

    private final ContentObserver motionContentObserver = new ContentObserver(new Handler()) {
        @Override
        public void onChange(boolean selfChange, Uri uri) {

            Log.d(TAG, "motionContentObserver: onChange");
            baseWheelStatusChange();
        }
    };


    // disable/enable DropIR & Bumping-Detection by ContentProvider
    /*
    private final ContentObserver motionContentProviderObserver = new ContentObserver(new Handler()) {
        @Override
        public void onChange(boolean selfChange, Uri uri) {

               Log.d(TAG, "motionContentProviderObserver: onChange");
               sensorsStatusUpdate();

         }
     };

     public void sensorsStatusUpdate(){

               Cursor cursor = applicationContext.getContentResolver().query(motionContentProviderUri, new String[]{"id", "workNum", "sonar", "dropir", "bumping"}, null, null, null);
               cursor.moveToPosition(0);
               String sonarStatus = cursor.getString(2);
               String dropIRStatus = cursor.getString(3);
               String bumpingStatus = cursor.getString(4);
               Log.i(TAG, String.format("sonarStatus: %s dropIRStatus: %s bumpingStatus: %s "   , sonarStatus, dropIRStatus, bumpingStatus ));

               if ( sonarStatus.equals("true")) {
                    Log.d(TAG, "sonarStatus true");

               } else {
                    Log.d(TAG, "sonarStatus false");
               }


               if ( dropIRStatus.equals("true")) {

                    mMotionAPI.enableAntiDropping((byte) 5, true);
                    Log.d(TAG, "dropIRStatus true");

               } else {

                     mMotionAPI.enableAntiDropping((byte) 5, false);
                     Log.d(TAG, "dropIRStatus false");

               }

               if ( bumpingStatus.equals("true")) {
                    Log.d(TAG, "bumpingStatus true");
               } else {
                    Log.d(TAG, "bumpingStatus false");
               }

               cursor.close();

     }

*/

    public void baseWheelStatusChange() {

        Cursor cursor = applicationContext.getContentResolver().query(motionUri, new String[]{"id", "baseWheelStatus"}, null, null, null);
        cursor.moveToPosition(0);

        String baseWheelStatus = cursor.getString(1);
        Log.i(TAG, String.format("baseWheelStatus value: %s", baseWheelStatus));

        // baseWheelStatus status change
        if (baseWheelStatus.equals("lock")) {
            Log.d(TAG, "baseWheelStatus lock");
        } else if (baseWheelStatus.equals("unlock")) {
            Log.d(TAG, "baseWheelStatus unlock");
        } else {
            Log.d(TAG, "baseWheelStatus nothing");
        }

        cursor.close();
    }

    public void dbLockBaseWheel() {

        ContentValues values = new ContentValues();
        values.put("baseWheelStatus", "lock");
        String where = "id=?";
        String[] where_args = {"1"};
        applicationContext.getContentResolver().update(motionUri, values, where, where_args);
        Log.d(TAG, "dbLockBaseWheel()");

    }

    public void dbUnlockBaseWheel() {

        ContentValues values = new ContentValues();
        values.put("baseWheelStatus", "unlock");
        String where = "id=?";
        String[] where_args = {"1"};
        applicationContext.getContentResolver().update(motionUri, values, where, where_args);
        Log.d(TAG, "dbUnlockBaseWheel()");

    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        try {
            Log.i(TAG, "Motion Service onStartCommand");
            if (intent.getAction() != null) {
                Log.i(TAG, "Connect to Sampling");
                switch (intent.getAction()) {
                    case "REPLY_MAP_PERMISSION":
                        getMapPermission(intent);

                    default:
                        Log.i(TAG, "intent.getAction not in options");
                        break;
                }
            } else {
                // send request to access map
                requestMapPermission();
            }
        } catch (Exception e) {
            Log.e(TAG, "onStartCommand throw exception");
        }

        return START_NOT_STICKY;
    }


    private void requestMapPermission() {

        Log.i(TAG, String.format("requestMapPermission !"));
        Intent requestFileIntent = new Intent();
        requestFileIntent.setComponent(new ComponentName("com.asus.robotframework.sampling",
                "com.asus.robotframework.sampling.sampling"));
        requestFileIntent.setAction("REQUEST_MAP");
        Bundle bundle = new Bundle();
        bundle.putString("PACKAGENAME", "com.asus.robot.motionservice");
        bundle.putString("CLASSNAME", "com.asus.robot.motionservice.MotionService");
        bundle.putString("TYPE", "Service");
        requestFileIntent.putExtras(bundle);
        startService(requestFileIntent);
    }

    private void getMapPermission(Intent intent) {
        if (intent.getParcelableArrayListExtra("Maps") != null) {
            ArrayList<Uri> maps = intent.getParcelableArrayListExtra("Maps");
            mMotionAPI.sendMapToAstarPathPlanning(maps);
        }
    }


    private void initRobotAvoidanceManager() {
        mRobotAvoidanceManager = new RobotAvoidanceManager.Builder().setDebugWindow(false).setTimeInterval(samplingRateRobotAvoidanceManager).build(getApplicationContext());
        mRobotAvoidanceManager.setCallback(new RobotAvoidanceCallback() {
            @Override
            public void onError(RobotAvoidanceError robotAvoidanceError) {
                Log.i(TAG_CV, "onError: " + robotAvoidanceError.toString());
            }

            @Override
            public void onVisualObstacleDetect(float[] floats, long timestamp) {
                mMotionAPI.setObstacle(floats);
                // Log.i(TAG_CV, "onVisualObstacleDetect : " + Arrays.toString(floats));
            }
        });
        if (mRobotAvoidanceManager != null) {
            RobotAvoidanceManagerStart = false;
            Log.i(TAG_CV, "Init RobotAvoidanceManager success");
        } else {
            Log.i(TAG_CV, "Init RobotAvoidanceManager failed");
        }
    }

    private class RobotAvoidanceManagerTimerTask extends TimerTask {
        public void run() {
            if (mRobotAvoidanceManager != null) {
                if (mMotionAPI.cvRequest == true) {
                    if (RobotAvoidanceManagerStart == false) {
                        mRobotAvoidanceManager.start();
                        RobotAvoidanceManagerStart = true;
                        Log.i(TAG_CV, "Start RobotAvoidanceManager");
                    }
                } else {
                    if (RobotAvoidanceManagerStart == true) {
                        mRobotAvoidanceManager.stop();
                        RobotAvoidanceManagerStart = false;
                        Log.i(TAG_CV, "Stop RobotAvoidanceManager");
                    }
                }
            } else {
                if (mMotionAPI.cvRequest == true) {
                    initRobotAvoidanceManager();
                    Log.i(TAG_CV, "Attempt to init RobotAvoidanceManager success again");
                }
            }
        }
    }

    private static String getSystemProperties(String key, String def) throws IllegalArgumentException {
        String ret;
        try {
            Class<?> SystemProperties = Class.forName("android.os.SystemProperties");
            @SuppressWarnings("rawtypes")
            Class[] paramTypes = {String.class, String.class};
            java.lang.reflect.Method get = SystemProperties.getMethod("get", paramTypes);
            Object[] params = {key, def};
            ret = (String) get.invoke(SystemProperties, params);
        } catch (IllegalArgumentException iAE) {
            throw iAE;
        } catch (Exception e) {
            ret = def;
        }
        return ret;
    }

    private int readHardwareID() {
        FileReader fr = null;
        int mHardwareID = -1;
        try {
            fr = new FileReader("/sys/devices/platform/asustek_pcbid/asustek_hardwareid");
            BufferedReader br = new BufferedReader(fr);
            String strHardwareID = br.readLine();
            mHardwareID = Integer.parseInt(strHardwareID);
        } catch (FileNotFoundException e) {
        } catch (IOException e) {
        }
        Log.i(TAG, String.format("HardwareID: %d", mHardwareID));
        return mHardwareID;
    }

}
