package com.asus.robot.motionservice.control;


import android.content.Context;
import android.graphics.Bitmap;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Environment;
import android.os.RemoteException;
import android.util.Log;
import android.Manifest;
import android.view.ViewDebug;

import com.asus.android.robot.RobotControlManager;
import com.asus.robot.motionservice.control.Class.Path2D;
import com.asus.robot.motionservice.control.Class.Pose2D;
import com.asus.robot.motionservice.control.Class.SessionID;
import com.asus.robot.motionservice.control.Class.SubmapID;
import com.asus.robot.motionservice.control.Constant.e_AvoidMode;
import com.asus.robot.motionservice.control.Class.Path2D;
import com.asus.robot.motionservice.control.Class.Pose2D;
import com.asus.robot.motionservice.control.Class.SessionID;
import com.asus.robot.motionservice.control.Class.SubmapID;
import com.asus.robot.motionservice.control.Constant.e_Base;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_Docking;
import com.asus.robot.motionservice.control.Constant.e_Encoder;
import com.asus.robot.motionservice.control.Constant.e_MCUIndex;
import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.Constant.e_Neck;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_SensorManager;
import com.asus.robot.motionservice.control.Constant.e_SetPara;
import com.asus.robot.motionservice.control.Constant.e_Sonar;
import com.asus.robot.motionservice.control.Constant.e_SpecificAction;
import com.asus.robot.motionservice.control.Constant.e_Status;
import com.asus.robot.motionservice.control.Constant.e_rtn;
import com.asus.robot.motionservice.control.Constant.e_MCUPara;
import com.asus.robot.motionservice.control.Constant.e_DropIR;
import com.asus.robotmap.RobotMap;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.Timer;
import java.util.TimerTask;
import java.util.concurrent.ThreadFactory;

//import java.io.BufferedReader;
//import java.io.FileInputStream;
//import java.io.InputStreamReader;
/**
 * Created by Ting-Ying on 1/27/16.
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
public class MotionAPI extends Thread implements SensorEventListener {
    private final static String TAG = "MotionAPI";

    static {
        System.loadLibrary("Asusdriver");
        Log.i(TAG, "Finish load Library......");
    }

    // Motion control for the neck joint and the wheel base
    private native int NativeReloadMapFile();                         // Initialization: Load the specific-action file
    private native int[] NativeGoFromAToB(int initPose[], int targetPose[], String FilePath);

    //  ++ Benjamin ++
    public void setContext(Context context) {
        this.mSpecificAction.setContext(context);
        this.mParameterXML.setContext(context);
        this.mAstarPathPlanning.setContext(context);
    }

    public Object syncObject = new Object();
    //  -- Benjamin --

    SpecificAction mSpecificAction = new SpecificAction();
    TrajectoryPlanning mTrajectoryPlanning = new TrajectoryPlanning();
    ParameterXML mParameterXML = new ParameterXML();
    AstarPathPlanning mAstarPathPlanning = new AstarPathPlanning();
    public RobotControlManager motionAPIRobotControlManager;
    public SensorManager motionAPISensorManager;
    private int stopFlag = 0, CanStopFlag = 0;
    private boolean CanStopWait = false;
    private static float[] JointAngle = {0, 0};   // e_Encoder
    private final static String VersionNO = "Version Number:1.1.6.1";
    public final static int BUMP_MSG = 1;
    public final static int BUMP_SENSOR = 2;
    public static final int sampleTime = 100;   // Sampling Time for the sensor updated rate : 20 msec
    File dir_follow = Environment.getExternalStorageDirectory();
    File mapFile = new File(dir_follow, "followUser.txt");
    public BufferedWriter bufw_follow;
    private static final int FailMap = -4452, ResetStartPoint = 123456789, EndPointOutOfMap = 135792468, ResetEndPoint = -123456789, StartPointOutOfMap = -135792468;

    // Sensors
    Sensor mCap, mSonar, mDropIR, mOdometry, mNeckEncoder, mWheelEncoder, mAvoidTarget;

    // Hardware, mechanical parameters matched with those defined in MCU
    private final static float maxYawAngle = (float) Math.toRadians(45), minYawAngle = (float) (-45), maxYawVel = (float) Math.toRadians(120);   // Not confirm yet
    private final static float maxPitchAngle = (float) Math.toRadians(55), minPitchAngle = (float) (-15), maxPitchVel = (float) Math.toRadians(220);
    private final static float WHEELBASEBy2_m = 0.10735f;       // WHEELBASEBy2_m = 0.10735 (m) = 0.2147/2 m
    private static final float WHEELDIAMETER = 0.24417f; // Diameter of the wheel in meter
    private static float Vmax = (float) (4.18f/(2*Math.PI)*Math.PI*WHEELDIAMETER);      // 4 (rad/s) / 360*2*PI*radius : (m/sec)
    private static float Amax = (float) (4.18f/(2*Math.PI)*Math.PI*WHEELDIAMETER);      // 4 (rad/s) / 360*2*PI*radius : (m/sec^2)

    /**
     * Parse data packet recevied from MCU. Note that "aa55"
     * TimeStamp, DropIRFlag, SonarFlag, currentFlag, TempFlag, NeckStatus, BaseStatus, BatteryStatus
     * LeftWheelEnc, RightWheelEnc, NeckYawEnc, NeckPitchEnc,
     */
    private short[] index =         {5,     9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
    private short[] dataLength =    {4,     1,  1,  1,  1,  1,  1,  1,  1,  1,  1};

    // Mobile base remote control
    static float VelYaw = 0, VelPitch = 0, vx = 0, wz = 0;
    public final static int Release = -1, Stop = 0, Forward = 1, Backward = 2, TurnLeft = 3, TurnRight = 4;

    // Request feedback sensor RAW data type
    static final int receivedSensorDataSize = 28;
    public int[] SensorStatus = new int[receivedSensorDataSize];
    public int[] FirmwareInfo = new int[receivedSensorDataSize];
    public int[] mFirmwareInfo = new int[receivedSensorDataSize];
    public float[] SensorData = new float[receivedSensorDataSize];
    public final static int FirmwareNo = 0x11, ControllerLimit = 0x13, ControllerOffset = 0x14, ControllerPID = 0x15;

    // Head task space parameters
    private float p00 = 1644, p10 = 0, p01 = -24.88f, p20 = 0.01181f, p11 = 0, p02 = 0.1341f, p21 = (float) (-8.121 * Math.pow(10, -5)), p12 = 0, p03 = (float) (-2.41 * Math.pow(10, -4));
    public static final float alpha = (float) (-17.5 * (Math.PI) / 180.0);
    public static final float panel_x = 87, panel_z = 71.04f, neck_x = 46, neck_z = 136.43f, PosY_Up = 111.40f, PosY_Down = -111.40f, PosZ_Up = 255.7f, PosZ_Down = 190.05f;

    // Update parameters for the followUser API
    private static float minVelPitch_followUser = 5, maxVelPitch_followUser = 45;  // unit : deg/s
    private static float[] GainOfTrackFollowUser = {0.5f, 0.25f, 0.3f, 0.5f};   // Yaw, Pitch, translational/rotational velocities
    private static float[] ToleranceOfTrackFollowUser = {(float) Math.toRadians(2), (float) Math.toRadians(2), 0.05f, (float) Math.toRadians(3)};  // cvYaw, cvPitch, cvRadius, cvYaw

    private static short gAvoidanceMode = e_AvoidMode.ByPass;
    private final static float gridWidth = 0.05f;          // The width of each grid in the SLAM map (50 mm)
    private final static int time_Sleep = 100;          // Thread.sleep(time_sleep) = 100 msec
    //    private final static int timeout_BaseCtrl = 600;    // cycles  = 200*100 msec = 20 sec
    private static int timeout_BaseCtrl;
    private final static int timeout_BaseCtrlMin = 200;
    private final float MinVelocity = 0.1f;
    private final static int timeout_NeckCtrl = 400;
    private static float AvoidTargetX, AvoidTargetY;
    private float oldVelYaw = 0, oldVelPitch = 0, oldvl = 0, oldvr = 0;

    private static boolean docking_StatusBusy = true;
    private static int LogCount;
    private float TempoGain = 1;
    private float DummyOdometryX = 0, DummyOdometryY = 0, DummyOdometryTheta = 0;

    // DropIR recover
    private final static float BackwardDist = 0.095f, RotateAngle = 10;
    public void initParameter(){
        mParameterXML.getMotionParameter();
    }

    //requestBatteryInfo
    private int preVoltage = 0;
    static final int BatteryThreshold = 100; //100mV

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
    public int  StopBridge(int motorNo, float stopTime) throws RemoteException {
        Log.i(TAG, String.format("StopBridge(%d, %.3f)", motorNo, stopTime));
        return  Stop(motorNo, stopTime);
    }

    private int Stop(int motorNo, float stopTime) throws RemoteException {
        int result = e_rtn.Initial;

        switch (motorNo) {
            case e_MotorNo.ReleaseNeck:
                result = sendCommand(cmdBytesToHex(e_CmdID.Vendor, new short[]{ 9<<8 | 2}));    // Release neck joints : 0x25, 2, 9 (Byte)
                break;
            case e_MotorNo.ReleaseBase:
                result = sendCommand(cmdBytesToHex(e_CmdID.Vendor, new short[]{ 9<<8 | 1}));    // Release base joints : 0x25, 1, 9
                break;
            case e_MotorNo.AllWheel:
                result = sendCommand(cmdBytesToHex(e_CmdID.WheelVelCtrl, new short[]{0, 0, (short) (stopTime * 1000), (short) (stopTime * 1000)} ));
                break;
            case e_MotorNo.AllNeck:
                result = sendCommand(cmdBytesToHex(e_CmdID.NeckVelCtrl, new short[]{0, 0, (short) (stopTime * 1000), (short) (stopTime * 1000)} ));
                VelYaw = 0;
                VelPitch = 0;
                stopFlag = 1;
                try {   // Update the current position for the neck joints
                    Thread.sleep((short) (stopTime * 1000));
                    JointAngle = new float[]{SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc]};
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
                break;
            case e_MotorNo.All:
                break;
            default:
                break;
        }
        return result;
    }


    /**
     * remote-control the velocity of the base. Execute this function more than one time will increase the speed.
     * The vx is linear_velocity in (m/s), wz is angular_velocity (rad/s)
     * max. velocity is limited by 0.40 m/sec, and the max. rotational speed is limited by 3.14 rad/sec
     *
     * @param dir 0: stop, 1: move forward, 2: move backward, 3: turn left, 4: turn right
     * @return true/false
     */
    public int remoteCtrlBaseBridge(int dir) throws RemoteException {
        clearNeckProtectionFlag();
        clearWheelProtectionFlag();
        Log.i(TAG, String.format("remoteCtrlBase(dir = %d)", dir));
        return remoteCtrlBase(dir);
    }

    public int remoteCtrlBase(int dir) {
        float stepVX = 0.025f, stepWZ = 0.314f;
        float maxVX = 0.5f, maxWZ = maxVX/WHEELBASEBy2_m;   // maxWZ = maxVX/WHEELBASEBy2_m = 0.5/0.10735 = 4.65766185
        float accTime = 0.2f;  // add the choice of the time, if want to use default, fill 200.

        switch (dir) {
            case Forward:       // Speed up
                if (vx < maxVX)    // max. velocity = 400 mm/sec
                    vx += stepVX;
                wz = 0;
                break;
            case Backward:     // Slow down
                if (vx > -maxVX)    // For SLAM application, this limitation will be more helpful for their application, but for computex, this limitation is removed for smooth operation.
                    vx -= stepVX;
                wz = 0;
                break;
            case TurnLeft:     // Turn left
                if (wz < maxWZ)   // max. spin speed = 360 deg/sec
                    wz += stepWZ;   //
                break;
            case TurnRight:     // Turn right
                if (wz > -maxWZ)
                    wz -= stepWZ;
                break;
            default:    // Stop
                vx = 0;
                wz = 0;
                break;
        }

        return setTaskSpaceVel(vx, wz, accTime);
    }


    /**
     * Remote-control the velocity of the neck in yaw and pitch. Execute this function more than one time will increase the speed.
     * The vx is linear_velocity in (m/s), wz is angular_velocity (rad/s)
     * max. velocity is limited by 0.40 m/sec, and the max. rotational speed is limited by 3.14 rad/sec
     *
     * @param yawVel Velocity in yaw
     * @param pitchVel Velocity in pitch
     * @return true/false
     */
    public int ctrlNeckVelBridge(float yawVel, float pitchVel) throws RemoteException {
        float AccTime = 0.5f;     // Add the argument of acceleration interval, if want to use default, fill 0.2 sec.
        return sendCommand(ctrlNeckVel(yawVel, AccTime, pitchVel, AccTime));
    }

    private String ctrlNeckVel(float mYawVel, float mYawTime, float mPitchVel, float mPitchTime)  {

        Log.i(TAG, String.format("(VelYaw, VelPitch) = %.3f, %.3f, %.3f, %.3f", VelYaw, VelPitch, SensorData[e_Sensor.NeckPitchEnc], maxPitchAngle));

        // Stop if the angle in yaw or pitch is out of the mechanical limitation.
        if ((SensorData[e_Sensor.NeckYawEnc] >= maxYawAngle && mYawVel > 0) || (SensorData[e_Sensor.NeckYawEnc] <= minYawAngle && mYawVel < 0))
            VelYaw = 0;     // if ( YawAngle>= maxYawAngle ) but mYawVel <0, the neck should be rotated
        else
            VelYaw = Bound(mYawVel, maxYawVel, -maxYawVel);
        if ((SensorData[e_Sensor.NeckPitchEnc] >= maxPitchAngle && VelPitch > 0) || (SensorData[e_Sensor.NeckPitchEnc] <= minPitchAngle && VelPitch < 0))
            VelPitch = 0;
        else
            VelPitch = Bound(mPitchVel, maxPitchVel, -maxPitchVel);


        Log.i(TAG, String.format("(VelYaw, VelPitch) = (%.3f, %.3f); Enc = (%.3f, %.3f), %.3f, %d", VelYaw, VelPitch, SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc], mYawTime, (short) (mYawTime * 1000)));

        // CMD_Yaw_Velocity, CMD_Pitch_Velocity, CMD_Yaw_Time and CMD_Pitch_Time (0.1 deg/sec , msec)
        short[] CmdData = {(short) (Math.toDegrees(VelYaw) * 10), (short) (Math.toDegrees(VelPitch) * 10), (short) (mYawTime * 1000), (short) (mPitchTime * 1000)};
        Log.i(TAG, String.format("(VelYaw, VelPitch, YawTime) = %d, %d, %d (0.1deg/sec, msec)", CmdData[0], CmdData[1], CmdData[2]));
        return cmdBytesToHex(e_CmdID.NeckVelCtrl, CmdData);
    }


    /**
     * Drive the robot at a given translational velocity (vx) and rotational velocity (wz)
     *
     * @param vx translational velocity (0.01 m/sec)
     * @param wz (0.01 rad/sec)
     * @return
     */
    public int ctrlBaseVelBridge(float vx, float wz, float accTime) {
        return ctrlBaseVel(vx, wz, accTime);
    }

    public int ctrlBaseVel(float vx, float wz, float accTime) {      // { m/sec, rad/s }
        float maxVX = 0.5f;   // 0.5 m/sec
        if (Math.abs(vx)>maxVX)                 vx = Math.signum(vx)*maxVX;
        if (Math.abs(wz)>maxVX/WHEELBASEBy2_m)  wz = Math.signum(wz)*maxVX/WHEELBASEBy2_m;

        return setTaskSpaceVel(vx, wz, accTime);
    }



    /**
     * Moderate functions,
     * Neck joint/task space; Base task space
     */
    public int ctrlNeckJointBridge(float yawAngle, float yawTime, float pitchAngle, float pitchTime) {

        Log.i(TAG,String.format("Neck before action(%.3f, %.3f)",Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc])));
        Log.i(TAG, String.format("ctrlNeckJoint(yaw, yawTime, pitch, pitchTime) = (%3.3f, %3.3f, %3.3f, %3.3f)", Math.toDegrees(yawAngle), yawTime, Math.toDegrees(pitchAngle), pitchTime));
        Long startTimeStamp1 = System.currentTimeMillis();

        // clear over current, temperature, and load flag
        clearNeckProtectionFlag();

        sendCommand(ctrlNeckJoint(yawAngle, yawTime, pitchAngle, pitchTime));
        int result = checkNeckStatus();
        Long startTimeStamp2 = System.currentTimeMillis();

        if (result > 0) {
            JointAngle = new float[] {yawAngle, pitchAngle};
        } else {
            JointAngle = new float[] {SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc]};
        }

        Log.i(TAG, String.format("Neck after action(%.3f, %.3f) and Time(%d, %d) and result: %d", Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc]), (System.currentTimeMillis()-startTimeStamp1), (System.currentTimeMillis()-startTimeStamp2), result));
        return result;
    }

    /**
     * Control Neck Position in joint space
     *
     * @param pitchAngle rotational angle in pitch direction (radian)
     * @param pitchTime  time (sec)
     * @param yawAngle   rotational angle in yaw direction (radian)
     * @param yawTime    time (sec)
     * @return e_rtn (1:Pass
     */
    private String ctrlNeckJoint(float yawAngle, float yawTime, float pitchAngle, float pitchTime) {

        short targetPose[] = {(short) (Math.toDegrees(yawAngle) * 10), (short) (Math.toDegrees(pitchAngle) * 10), (short) (yawTime * 1000), (short) (pitchTime * 1000)};  // Convert to 0.1 deg and msec
        String cmdHex = cmdBytesToHex(e_CmdID.NeckJointCtrl, targetPose);
        return (cmdHex);
    }

    private String ctrlNeckJoint(short[] targetPose) {

        String cmdHex = cmdBytesToHex(e_CmdID.NeckJointCtrl, targetPose);
        return (cmdHex);
    }

    /**
     * Drive the base with a relative distance/angle (x, y, theta) in cartesian coordinate
     *
     * @param relX     relative distance (m) in x-axis direction
     * @param relY     relative distance (m) in y-axis direction
     * @param relTheta relative rotational angle (radian) in z-axis direction
     * @return >0 Pass; <0 Fail
     */
    public int relMoveToBridge(float relX, float relY, float relTheta) throws RemoteException {
        int result = e_rtn.Initial;
        short Volume = 1, Index = 0;
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();

        float[] targetPose = {relX, relY, relTheta};
        Log.i(TAG, String.format("relMoveToBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        if (sendCommand(MoveToSize(Volume)) > 0) {
            if (sendCommand(relMoveTo(Volume, Index, targetPose, gAvoidanceMode)) > 0) {
                result = checkLocomotionStatus();
                if (result == e_rtn.FailObstacle) {
                    // Not declare yet
                }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70){
                    result = recoverFromAntiDrop(result);
                }
            } else {
                result = e_rtn.FailSendCmdData;
            }
        } else {
            result = e_rtn.FailSendCmdSize;
        }
        Log.i(TAG, String.format("relMoveToBridge Odometry after action(%.3f, %.3f, %.3f) and result: %d",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]), result));
        return result;
    }

    /**
     * Move a relative distance in cartesian coordinate
     *
     * @param target (iRelX, iRelY, iRelTheta) relative distance (m) in x-axis direction, relative distance (m) in y-axis direction, relative rotational angle (radian) in z-axis direction
     * @return e_rtn (1: Pass)
     */
    private String relMoveTo(short Volume, short Index, float[] target, short AvoidMode) {
        short targetPose[] = {Index, (short) (target[0] * 1000), (short) (target[1] * 1000), (short) (Math.toDegrees(target[2]) * 10), AvoidMode};
        float xSquare = (float) Math.pow(target[0],2);
        float ySquare = (float) Math.pow(target[1],2);
        float Distance = (float) Math.sqrt(xSquare + ySquare);
        timeout_BaseCtrl = Math.round(Distance*10/MinVelocity)*2;
        if(timeout_BaseCtrl < timeout_BaseCtrlMin) timeout_BaseCtrl = timeout_BaseCtrlMin;
        //AvoidTargetX = AvoidTargetY = 0;
        Log.i(TAG, String.format("relMoveTo(Volume, Index, iRelX, iRelY, iRelTheta, Mode) = (%d, %d, %d, %d, %d, %d), TimeOut(s): %.3f", Volume, targetPose[0], targetPose[1], targetPose[2], targetPose[3], targetPose[4], (float)(timeout_BaseCtrl/10)));
        return cmdBytesToHex(e_CmdID.BaseTaskData, targetPose);
    }

    public int relMoveToPolarBridge(float relRho, float relAlpha, float relBeta) {
        return relMoveToPolar(relRho, relAlpha, relBeta);
    }

    /**
     * Move a relative distance in polar coordinate (requested by Darren)
     *
     * @param relRho   relative distance (m)
     * @param relAlpha relative rotational angle (radian) in z-axis direction
     * @param relBeta  relative heading direction (radian) in z-axis direction
     * @return true/false
     */
    private int relMoveToPolar(float relRho, float relAlpha, float relBeta) {
        float relX = (float) (relRho * Math.cos(relAlpha));
        float relY = (float) (relRho * Math.sin(relAlpha));
        float relTheta = relBeta;

        try {
            Log.i(TAG, String.format("MoveTo in polar : (%3.3f(mm), %3.3f(0.1deg), %3.3f(0.1deg))", relRho * 1000, Math.toDegrees(relAlpha) * 10, Math.toDegrees(relBeta) * 10));
            return relMoveToBridge(relX, relY, relTheta);

        } catch (RemoteException e) {
            e.printStackTrace();
            return e_rtn.FailSendCmdData;
        }
    }

    public String MoveToSize(short mVolume) {

        short[] CmdData = {mVolume};
        return (cmdBytesToHex(e_CmdID.BaseTaskSize, CmdData));
    }

    public int basePosCtrlBridge(float X, float Y, float Theta, float Time) throws RemoteException {
        int result = e_rtn.Initial;
        Log.i(TAG, String.format("ctrlBasePosition(%.3f, %.3f, %.3f, %.3f)", X, Y, Theta, Time));
        short[] targetPose = new short[]{(short) (1000 * X), (short) (1000 * Y), (short) (Math.toDegrees(Theta) * 10), (short) (Time * 1000)};
        Log.i(TAG, String.format("ctrlBasePosition Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));

        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();

        if(sendCommand(ctrlBasePosition(targetPose)) > 0){
            result = checkLocomotionStatus();
            if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70){
                result = recoverFromAntiDrop(result);
            }
        }else if(SensorStatus[e_Status.ExceedVelBound] > 0){
            result = e_rtn.ExceedVelBound;
        }
        Log.i(TAG, String.format("ctrlBasePosition Odometry after action(%.3f, %.3f, %.3f) and result: %d",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]), result));
        return result;
    }

    private String ctrlBasePosition(short[] targetPose) {
        float Distance = (float) Math.sqrt( Math.pow(targetPose[0],2) + Math.pow(targetPose[1],2) )* 0.001f;  // convert to m from mm
        timeout_BaseCtrl  = Math.max(Math.round(Distance*10/MinVelocity)*2, timeout_BaseCtrlMin);
        Log.i(TAG, String.format("ctrlBasePosition (X,Y,Theta,Time) = (%d, %d, %d, %d), Timeout(s): %f", targetPose[0], targetPose[1], targetPose[2], targetPose[3], (float)(timeout_BaseCtrl/10)));
        String cmdHex = cmdBytesToHex(e_CmdID.BasePosCtrl, targetPose);
        return cmdHex;
    }


    public int goFromAToBBridge(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {
        Log.i(TAG, String.format("goFromAToBBridge(%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", ixA, iyA, ithetaA, ixB, iyB, ithetaB));
        Log.i(TAG, String.format("goFromAToB Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        return goFromAToB(ixA, iyA, ithetaA, ixB, iyB, ithetaB);
    }

    /**
     * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
     *
     * @param ixA     current location of the robot in x-axis direction (m)
     * @param iyA     current location of the robot in y-axis direction (m)
     * @param ithetaA current heading direction of the robot (radian)
     * @param ixB     target position of the robot in x-axis direction (m)
     *                //             * @param iyB     target position of the robot in y-axis direction (m)
     * @param ithetaB target heading direction of the robot (radian)
     * @return >0 Pass; <0 FailsendCommand
     */
    private int goFromAToB(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {
        int result = e_rtn.Initial;
        float[] initPose = {ixA, iyA, ithetaA}, targetPose = {ixB, iyB, ithetaB};   // (m, m, rad)
        if ((Math.abs(targetPose[0] - initPose[0]) < gridWidth) && (Math.abs(targetPose[1] - initPose[1]) < gridWidth)) {
            result = relMoveToBridge(targetPose[0] - initPose[0], targetPose[1] - initPose[1], ithetaB - ithetaA);
        }
        if(ixA < 0 || iyA < 0) result = e_rtn.StartPointOutOfMap;
        else if(ixB < 0 || iyB < 0) result = e_rtn.EndPointOutOfMap;

        while (result == e_rtn.Initial || result == e_rtn.FailObstacle) {
            Log.i(TAG, String.format("NativeGoFromAToB: A(%.3f, %.3f, %.3f) To B(%.3f, %.3f, %.3f)", initPose[0], initPose[1], initPose[2], targetPose[0], targetPose[1], targetPose[2]));
            float[][] interPose = getAstarPath(initPose, targetPose);    // (mm, mm, 0.1 deg)
            if (interPose != null) {
                if (interPose[0][0] == ResetStartPoint) {
                    result = e_rtn.ResetStartPoint;
                } else if (interPose[0][0] == FailMap) {
                    result = e_rtn.FailLoadMap;
                } else if(interPose[0][0] == EndPointOutOfMap){
                    result = e_rtn.EndPointOutOfMap;
                }else if(interPose[0][0] == ResetEndPoint){
                    result = e_rtn.ResetEndPoint;
                } else if(interPose[0][0] == StartPointOutOfMap){
                    result = e_rtn.StartPointOutOfMap;
                }else{
                    short Volume = (short) interPose.length; // remove the (0, 0)
                    Log.i(TAG, String.format("A* is calculated with volume = %d", Volume));
                    // Check the buffer size and feed the gridPath to the system
                    for (int index = 0; index < Volume; index++) {
                        // interpolate points in unit : (m, m, rad)
                        if (index == 0) {   // Send the data size of the following relMoveTo()
                            result = sendCommand(MoveToSize((short) interPose.length));
                        }
                        float[] mInterPose = {interPose[index][0], interPose[index][1], interPose[index][2]};
                        short AvoidMode = (short) Math.round(interPose[index][3]);      // Note that currently the mode is set as gAvoidMode. However, in the future the value should be calculated by getAstarPath.
                        if ( gAvoidanceMode==e_AvoidMode.ByPass )   AvoidMode = e_AvoidMode.ByPass;

                        if ( sendCommand(relMoveTo(Volume, (short) index, mInterPose, AvoidMode)) > 0 ) {
                            result = checkLocomotionBuffer(e_Status.BaseStatus);
                            Log.i(TAG, String.format("result: %d", result));
                            if (result == e_rtn.FailObstacle) {
                                // Go back to re-calculate the A* path-finding algorithm
                                //initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
                                //initPose[1] = AvoidTargetY + iyA;  //
                                //Log.i(TAG, String.format("(AvoidTargetX,AvoidTargetY):(%3.2f,%3.2f)", AvoidTargetX, AvoidTargetY));
                                break;
                            }
                        } else {
                            result = e_rtn.FailSendCmdData;    //
                        }
                    }

                    // Wait for the robot finishing the least five points
                    if (result == e_rtn.Pass) {
                        result = checkLocomotionStatus();
                        if (result == e_rtn.FailObstacle) {               // Go back to re-calculate the A* path-finding algorithm
                            //initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
                            //initPose[1] = AvoidTargetY + iyA;  //
                        }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70){
                            Log.i(TAG,String.format("There is a cliff in front of me"));
                            result = recoverFromAntiDrop(result);
                        }
                    }
                }
            } else {
                result = e_rtn.NoRoute;
            }
        }
        Log.i(TAG, String.format("goFromAToB result: %d", result));
        Log.i(TAG, String.format("goFromAToB Odometry after action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        return result;
    }

    private float[][] getAstarPath(float[] mInitPose, float[] mTargetPose) {
        // For the A* path-finding, the basic unit used in algorithm is (grid, grid) instead of (mm, mm)
        int[] initPose;
        int[] targetPose;
        if (mInitPose[0] == 0 || mInitPose[1] == 0) {
            initPose = new int[]{ Math.round(mInitPose[0] / gridWidth), Math.round(mInitPose[1] / gridWidth)};     // int initPose[] = {(int) xA, (int) yA, (int) thetaA}; //
        } else {
            initPose = new int[]{Math.round(mInitPose[0] / gridWidth) - 1, Math.round(mInitPose[1] / gridWidth) - 1};     // int initPose[] = {(int) xA, (int) yA, (int) thetaA}; //
        }
        if (mTargetPose[0] == 0 || mTargetPose[1] == 0) {
            targetPose = new int[]{Math.round(mTargetPose[0] / gridWidth), Math.round(mTargetPose[1] / gridWidth)};     // int targetPose[] = {(int) xB, (int) yB, (int) thetaB};
        } else {
            targetPose = new int[]{Math.round(mTargetPose[0] / gridWidth) - 1, Math.round(mTargetPose[1] / gridWidth) - 1};     // int targetPose[] = {(int) xB, (int) yB, (int) thetaB};
        }

        int[] gridPath;
        Log.i(TAG, String.format("getAstarPath From (%d, %d, %.3f deg) to (%d, %d, %.3f deg)", initPose[0], initPose[1], Math.toDegrees(mInitPose[2]), targetPose[0], targetPose[1], Math.toDegrees(mTargetPose[2])));
//        String FilePath = Environment.getExternalStorageDirectory() + File.separator + "submap_" + Integer.toString(1) + "_" + Integer.toString(1) + ".bmp";
        String FilePath = Environment.getExternalStorageDirectory() + File.separator + "map.bmp";
        gridPath = NativeGoFromAToB(initPose, targetPose, FilePath);  // relative path reference to (xA, yA, thetaA) instead of global position
        if (gridPath != null) {
            if (gridPath[0] == ResetStartPoint) {  // start point is obstacle
                float[][] gridPathArray = new float[1][4];
                gridPathArray[0][0] = ResetStartPoint;
                return gridPathArray;
            } else if (gridPath[0] == FailMap) {  // map does not exist
                float[][] gridPathArray = new float[1][4];
                gridPathArray[0][0] = FailMap;
                return gridPathArray;
            }else if (gridPath[0] == EndPointOutOfMap){
                float[][] gridPathArray = new float[1][4];
                gridPathArray[0][0] = EndPointOutOfMap;
                return gridPathArray;
            }else if (gridPath[0] == StartPointOutOfMap){
                float[][] gridPathArray = new float[1][4];
                gridPathArray[0][0] = StartPointOutOfMap;
                return gridPathArray;
            }else if (gridPath[0] == ResetEndPoint){
                float[][] gridPathArray = new float[1][4];
                gridPathArray[0][0] = ResetEndPoint;
                return gridPathArray;
            }else {
                int Volume = (gridPath.length) / 3;
                float[][] gridPathArray = new float[Volume][4];     // (x, y, theta)
                for (int index = 0; index < Volume; index++) {
                    gridPathArray[index][0] = (float) (gridWidth * ( gridPath[index * 3] * Math.cos(mInitPose[2]) + gridPath[index * 3 + 1] * Math.sin(mInitPose[2])));   // gridPath*0.05m
                    gridPathArray[index][1] = (float) (gridWidth * (-gridPath[index * 3] * Math.sin(mInitPose[2]) + gridPath[index * 3 + 1] * Math.cos(mInitPose[2])));
                    gridPathArray[index][2] = mTargetPose[2] - mInitPose[2];    // radian
                    gridPathArray[index][3] = (float) gridPath[index * 3 + 2];
                    Log.i(TAG, String.format("X = %3.3f(mm), Y = %3.3f(mm), Theta = %3.3f(0.1deg), AvoidMode = %d", gridPathArray[index][0] * 1000, gridPathArray[index][1] * 1000, Math.toDegrees(gridPathArray[index][2]) * 10, (short) gridPathArray[index][3]));
                }
                return gridPathArray;
            }
        } else {
            Log.i(TAG, String.format("No route found from (%d, %d, %3.3f) to (%d, %d, %3.3f)!", initPose[0], initPose[1], mInitPose[2], targetPose[0], targetPose[1], mTargetPose[2]));
            return null;
        }
    }

    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {
        boolean execute = true;   // 0: Only calculate the path but bypass the locomotion ; 1: Execute the locomotion
        Log.i(TAG, String.format("goFromAToBSubmapBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        return goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
    }

    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
        Log.i(TAG, String.format("goFromAToBSubmapBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        return goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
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

    private int goFromAToBSubmap(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
        Pose2D PoseA = new Pose2D(ixA, iyA, ithetaA);   // (m, m, rad)
        Pose2D PoseB = new Pose2D(ixB, iyB, ithetaB);
        mAstarPathPlanning.setAstarPathPlanning(new SessionID(iSessionA), new SubmapID(iSubmapA), PoseA, new SessionID(iSessionB), new SubmapID(iSubmapB), PoseB);
        int result = e_rtn.Initial;
        while ( result == e_rtn.Initial || result == e_rtn.FailObstacle ) {
            result = mAstarPathPlanning.calculatePathFromAToB();
            if ( result>e_rtn.Initial ) {
                List<Path2D> RelSegPath = mAstarPathPlanning.getRelSegPath();
                short Volume = (short) RelSegPath.size(); // remove the (0, 0)
                Log.i(TAG, String.format("A* is calculated with volume = %d", Volume));

                if ( execute ) {   // If the flag is false, execute the motion.
                    // Check the buffer size and feed the gridPath to the system
                    for (int index = 0; index < Volume; index++) {      // interpolate points in unit : (m, m, rad)
                        if (index == 0) {                               // Send the data size of the following relMoveTo()
                            result = sendCommand(MoveToSize(Volume));
                        }
                        float[] mInterPose = {RelSegPath.get(index).x, RelSegPath.get(index).y, RelSegPath.get(index).theta};
                        short AvoidMode = (short) Math.round(RelSegPath.get(index).Mode);      // Note that currently the mode is set as gAvoidMode. However, in the future the value should be calculated by getAstarPath.
                        if ( gAvoidanceMode==e_AvoidMode.ByPass )   AvoidMode = e_AvoidMode.ByPass;

                        if ( sendCommand(relMoveTo(Volume, (short) index, mInterPose, AvoidMode)) > 0 ) {
                            result = checkLocomotionBuffer(e_Status.BaseStatus);
                            Log.i(TAG, String.format("result: %d", result));
                            if (result == e_rtn.FailObstacle) {
                                // Go back to re-calculate the A* path-finding algorithm
//                                initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
//                                initPose[1] = AvoidTargetY + iyA;  //
//                                Log.i(TAG, String.format("(AvoidTargetX,AvoidTargetY):(%3.2f,%3.2f)", AvoidTargetX, AvoidTargetY));
                                break;
                            }
                        } else {
                            result = e_rtn.FailSendCmdData;    //
                        }
                    }

                    // Wait for the robot finishing the least five points
                    if (result == e_rtn.Pass) {
                        result = checkLocomotionStatus();
                        if (result == e_rtn.FailObstacle) {               // Go back to re-calculate the A* path-finding algorithm
//                            initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
//                            initPose[1] = AvoidTargetY + iyA;  //
                        }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70){
                            Log.i(TAG,String.format("There is a cliff in front of me"));
                            result = recoverFromAntiDrop(result);
                        }
                    }

                }

            }
        }
        Log.i(TAG, String.format("goFromAToBSubmap result: %d", result));
        Log.i(TAG, String.format("goFromAToBSubmap Odometry after action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        return result;
    }


    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {
        boolean execute = true;   // 0: Only calculate the path but bypass the locomotion ; 1: Execute the locomotion
        Log.i(TAG, String.format("goFromAToBBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToB Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        return goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
    }
    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
        Log.i(TAG, String.format("goFromAToBSubmapBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        return goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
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
    private int goFromAToBSubmap(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
        Pose2D PoseA = new Pose2D(ixA, iyA, ithetaA);   // (m, m, rad)
        Pose2D PoseB = new Pose2D(ixB, iyB, ithetaB);
        mAstarPathPlanning.setAstarPathPlanning(new SessionID(iSessionA), new SubmapID(iSubmapA), PoseA, new SessionID(iSessionB), new SubmapID(iSubmapB), PoseB);
        int result = e_rtn.Initial;
        while ( result == e_rtn.Initial || result == e_rtn.FailObstacle ) {
            result = mAstarPathPlanning.calculatePathFromAToB();
            if ( result>e_rtn.Initial ) {
                List<Path2D> RelSegPath = mAstarPathPlanning.getRelSegPath();
                short Volume = (short) RelSegPath.size(); // remove the (0, 0)
                Log.i(TAG, String.format("A* is calculated with volume = %d", Volume));

                if ( execute ) {   // If the flag is false, execute the motion.
                    // Check the buffer size and feed the gridPath to the system
                    for (int index = 0; index < Volume; index++) {      // interpolate points in unit : (m, m, rad)
                        if (index == 0) {                               // Send the data size of the following relMoveTo()
                            result = sendCommand(MoveToSize(Volume));
                        }
                        float[] mInterPose = {RelSegPath.get(index).x, RelSegPath.get(index).y, RelSegPath.get(index).theta};
                        short AvoidMode = (short) Math.round(RelSegPath.get(index).Mode);      // Note that currently the mode is set as gAvoidMode. However, in the future the value should be calculated by getAstarPath.
                        if ( gAvoidanceMode==e_AvoidMode.ByPass )   AvoidMode = e_AvoidMode.ByPass;

                        if ( sendCommand(relMoveTo(Volume, (short) index, mInterPose, AvoidMode)) > 0 ) {
                            result = checkLocomotionBuffer(e_Status.BaseStatus);
                            Log.i(TAG, String.format("result: %d", result));
                            if (result == e_rtn.FailObstacle) {
                                // Go back to re-calculate the A* path-finding algorithm
//                                initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
//                                initPose[1] = AvoidTargetY + iyA;  //
//                                Log.i(TAG, String.format("(AvoidTargetX,AvoidTargetY):(%3.2f,%3.2f)", AvoidTargetX, AvoidTargetY));
                                break;
                            }
                        } else {
                            result = e_rtn.FailSendCmdData;    //
                        }
                    }

                    // Wait for the robot finishing the least five points
                    if (result == e_rtn.Pass) {
                        result = checkLocomotionStatus();
                        if (result == e_rtn.FailObstacle) {               // Go back to re-calculate the A* path-finding algorithm
//                            initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
//                            initPose[1] = AvoidTargetY + iyA;  //
                        }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70){
                            Log.i(TAG,String.format("There is a cliff in front of me"));
                            result = recoverFromAntiDrop(result);
                        }
                    }

                }

            }
        }


//
//        if ((Math.abs(targetPose[0] - initPose[0]) < gridWidth) && (Math.abs(targetPose[1] - initPose[1]) < gridWidth)) {
//            result = relMoveToBridge(targetPose[0] - initPose[0], targetPose[1] - initPose[1], ithetaB - ithetaA);
//        }
//
//        if(ixA < 0 || iyA < 0) result = e_rtn.StartPointOutOfMap;
//        else if(ixB < 0 || iyB < 0) result = e_rtn.EndPointOutOfMap;
//
//        while (result == e_rtn.Initial || result == e_rtn.FailObstacle) {
//            Log.i(TAG, String.format("NativeGoFromAToB: A(%.3f, %.3f, %.3f) To B(%.3f, %.3f, %.3f)", initPose[0], initPose[1], initPose[2], targetPose[0], targetPose[1], targetPose[2]));
//            if ( iMapIDA==iMapIDB ) {
//                SessionID iSessionID = new SessionID(1);
//                SubmapID iMapID = new SubmapID(1);
//                interPose = getAstarPath(initPose, targetPose, iMapID, iSessionID);    // (mm, mm, 0.1 deg)
//            } else {
//                Pose2D PoseA = new Pose2D(ixA, iyA, ithetaA);
//                Pose2D PoseB = new Pose2D(ixB, iyB, ithetaB);
//                SessionID sessionA = new SessionID(iSessionA);
//                SessionID sessionB = new SessionID(iSessionB);
//                SubmapID submapA = new SubmapID(iMapIDA);
//                SubmapID submapB = new SubmapID(iMapIDB);
//
//                List<Pose2D> relPose = getRelSegPath( shortestPath(sessionA, submapA, PoseA, sessionB, submapB, PoseB) );
//            }
//
//
//            if (interPose != null) {
//                if (interPose[0][0] == ResetStartPoint) {
//                    result = e_rtn.ResetStartPoint;
//                } else if (interPose[0][0] == FailMap) {
//                    result = e_rtn.FailLoadMap;
//                } else if(interPose[0][0] == EndPointOutOfMap){
//                    result = e_rtn.EndPointOutOfMap;
//                }else if(interPose[0][0] == ResetEndPoint){
//                    result = e_rtn.ResetEndPoint;
//                } else if(interPose[0][0] == StartPointOutOfMap){
//                    result = e_rtn.StartPointOutOfMap;
//                }else{
//                    short Volume = (short) interPose.length; // remove the (0, 0)
//                    Log.i(TAG, String.format("A* is calculated with volume = %d", Volume));
//                    // Check the buffer size and feed the gridPath to the system
//                    for (int index = 0; index < Volume; index++) {      // interpolate points in unit : (m, m, rad)
//                        if (index == 0) {                               // Send the data size of the following relMoveTo()
//                            result = sendCommand(MoveToSize((short) interPose.length));
//                        }
//                        float[] mInterPose = {interPose[index][0], interPose[index][1], interPose[index][2]};
//                        short AvoidMode = (short) Math.round(interPose[index][3]);      // Note that currently the mode is set as gAvoidMode. However, in the future the value should be calculated by getAstarPath.
//                        if ( gAvoidanceMode==e_AvoidMode.ByPass )   AvoidMode = e_AvoidMode.ByPass;
//
//                        if ( sendCommand(relMoveTo(Volume, (short) index, mInterPose, AvoidMode)) > 0 ) {
//                            result = checkLocomotionBuffer(e_Status.BaseStatus);
//                            Log.i(TAG, String.format("result: %d", result));
//                            if (result == e_rtn.FailObstacle) {
//                                // Go back to re-calculate the A* path-finding algorithm
////                                initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
////                                initPose[1] = AvoidTargetY + iyA;  //
////                                Log.i(TAG, String.format("(AvoidTargetX,AvoidTargetY):(%3.2f,%3.2f)", AvoidTargetX, AvoidTargetY));
//                                break;
//                            }
//                        } else {
//                            result = e_rtn.FailSendCmdData;    //
//                        }
//                    }
//
//                    // Wait for the robot finishing the least five points
//                    if (result == e_rtn.Pass) {
//                        result = checkLocomotionStatus();
//                        if (result == e_rtn.FailObstacle) {               // Go back to re-calculate the A* path-finding algorithm
////                            initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
////                            initPose[1] = AvoidTargetY + iyA;  //
//                        }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70){
//                            Log.i(TAG,String.format("There is a cliff in front of me"));
//                            result = recoverFromAntiDrop(result);
//                        }
//                    }
//                }
//            } else {
//                result = e_rtn.NoRoute;
//            }
//        }
        Log.i(TAG, String.format("goFromAToBSubmap result: %d", result));
        Log.i(TAG, String.format("goFromAToBSubmap Odometry after action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        return result;
    }
//
//    private List<Section> shortestPath(SessionID sessionA, SubmapID submapA, Pose2D PoseA, SessionID sessionB, SubmapID submapB, Pose2D PoseB) {
//        Log.i(TAG, "shortestPath");
//        List<Section> SectionArr = new ArrayList<>();
//        SectionArr.add(new Section(new SessionID(1), new SubmapID(1), new Pose2D(3.00f, 3.00f, (float) Math.toRadians(90)), new Pose2D(2.55f, 0.35f, (float) Math.toRadians(-45))));
//        SectionArr.add(new Section(new SessionID(1), new SubmapID(2), new Pose2D(0.55f, 2.00f, (float) Math.toRadians(90)), new Pose2D(5.45f, 2.00f, (float) Math.toRadians(90))));
//        SectionArr.add(new Section(new SessionID(1), new SubmapID(3), new Pose2D(3.95f, 2.25f, (float) Math.toRadians(-60)), new Pose2D(2.00f, 2.00f, (float) Math.toRadians(90))));
//        return SectionArr;
//    }

//
//    /**
//     * Plan the shortest route, in case the start and target points are located in different sub-maps, that is, mSection.size()>=2
//     * @param mSection
//     * @return
//     */
//    // List<Section> list = new ArrayList<Section>();
//    private List<Pose2D> getRelSegPath(List<Section> mSection) {
//        float AwayDoorDistance = 0.4f;   //  (m)
//        float AlignedAngle;
//        Pose2D BasePose = new Pose2D(0, 0, 0);
//        Pose2D subStartPosInner = new Pose2D();
//        Pose2D subTargetPosInner = new Pose2D();
//        Pose2D subTargetPosOuter = new Pose2D(0, 0, 0);
//        List<Pose2D> LocalSegPath;
//        List<Pose2D> RelSegPath = new ArrayList<>();
//
//        for (int index=0; index<mSection.size(); index++) {   // Since the first and last section are designed for start and target points respectively
//            // The starting point/pose of each section
//            if ( index == 0 ) {
//                // AlignedAngle = 0;
//                BasePose.setPose2D(0, 0, 0);
//                subStartPosInner.setPose2D( mSection.get(index).start.x, mSection.get(index).start.y, mSection.get(index).start.theta );            // Pose2D subStartPoseInner = mSection.
//            } else {
//                AlignedAngle = alignTwoDoors(mSection.get(index-1).target.theta, mSection.get(index).start.theta);
//                BasePose.setPose2D(RelSegPath.get(RelSegPath.size()-1).x, RelSegPath.get(RelSegPath.size()-1).y, (BasePose.theta + AlignedAngle));
//                subStartPosInner.shiftDoor(mSection.get(index).start, -AwayDoorDistance, -1);    //
//            }
//
//            // The target point/pose of each section
//            if ( index != mSection.size()-1 ) {
//                subTargetPosInner.shiftDoor(mSection.get(index).target, -AwayDoorDistance, 1);
//                subTargetPosOuter.shiftDoor(mSection.get(index).target, AwayDoorDistance,  1);
//                LocalSegPath = getAstarPath2(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);
//                LocalSegPath.add(Pose2D.sub(subTargetPosOuter, subStartPosInner));
//            } else {    // ( index == mSection.size()-1 ) , the last/target point, in which    subTargetPosInner = mSection.get(index).target
//                subTargetPosInner.setPose2D(mSection.get(index).target.x, mSection.get(index).target.y, mSection.get(index).target.theta);
//                LocalSegPath = getAstarPath2(subStartPosInner, subTargetPosInner, mSection.get(index).submap, mSection.get(index).session);
//            }
//
//            Log.i(TAG, String.format("subStartPoseInner (%.3f, %.3f, %.3f)", subStartPosInner.x, subStartPosInner.y, subStartPosInner.theta));
//            Log.i(TAG, String.format("subTargetPoseInner (%.3f, %.3f, %.3f)", subTargetPosInner.x, subTargetPosInner.y, subTargetPosInner.theta));
//            Log.i(TAG, String.format("subTargetPoseOuter (%.3f, %.3f, %.3f)", subTargetPosOuter.x, subTargetPosOuter.y, subTargetPosOuter.theta));
//
//
//            for (int i=0; i<LocalSegPath.size(); i++) {
//                Pose2D temp = transformCoordinate(LocalSegPath.get(i), BasePose);
//                Log.i(TAG, String.format("(%d) LocalSegPath(%.3f, %.3f, %.3f) -> (%.3f, %.3f, %.3f)", index, LocalSegPath.get(i).x, LocalSegPath.get(i).y, LocalSegPath.get(i).theta, temp.x, temp.y, temp.theta));
//                RelSegPath.add(transformCoordinate(LocalSegPath.get(i), BasePose));
//            }
//
//        }
//
//        for (int i=0; i<RelSegPath.size(); i++)
//            Log.i(TAG, String.format("(%d) %.3f, %.3f, %.3f ", i, RelSegPath.get(i).x, RelSegPath.get(i).y, RelSegPath.get(i).theta));
//
//        return RelSegPath;
//    }


//    private Pose2D transformCoordinate(Pose2D OldPose, Pose2D BasePose) {
//        return new Pose2D(  (float) (Math.cos(BasePose.theta)*OldPose.x - Math.sin(BasePose.theta)*OldPose.y + BasePose.x),
//                            (float) (Math.sin(BasePose.theta)*OldPose.x + Math.cos(BasePose.theta)*OldPose.y + BasePose.y),
//                            OldPose.theta + BasePose.theta);
//    }
//
//
//    /**
//     * Align two maps by rotating the direction of door 2 to match the heading direction of door 1, in which the heading direction is defined as towards outside of the door
//     * @param AngleOfDoor1 the heading direction of the door is defined as outside
//     * @param AngleOfDoor2
//     * @return AlignedAngle
//     */
//    private float alignTwoDoors(float AngleOfDoor1, float AngleOfDoor2) {
//        return (float) (AngleOfDoor1 - (AngleOfDoor2-Math.PI)); //
//    }

//    /**
//     * Only create for testing
//     * @param mInitPose
//     * @param mTargetPose
//     * @param mMapID
//     * @param mSessionID
//     * @return
//     */
//    private List<Pose2D> getAstarPath2(Pose2D mInitPose, Pose2D mTargetPose, SubmapID mMapID, SessionID mSessionID) {
//        List<Pose2D> arrPose2D = new ArrayList<>();
//
//        arrPose2D.add(new Pose2D((mTargetPose.x - mInitPose.x)/2, (mTargetPose.y - mInitPose.y)/2 + 0.1f, (mTargetPose.theta - mInitPose.theta)/2));
//        arrPose2D.add(new Pose2D((mTargetPose.x - mInitPose.x), (mTargetPose.y - mInitPose.y), (mTargetPose.theta - mInitPose.theta)) );
//        return arrPose2D;
//    }
//
//    private float[][] getAstarPath(float[] mInitPose, float[] mTargetPose, SubmapID mMapID, SessionID mSessionID) {
//        // For the A* path-finding, the basic unit used in algorithm is (grid, grid) instead of (mm, mm)
//        int[] initPose;
//        int[] targetPose;
//        if (mInitPose[0] == 0 || mInitPose[1] == 0) {
//            initPose = new int[]{ Math.round(mInitPose[0] / gridWidth), Math.round(mInitPose[1] / gridWidth)};     // int initPose[] = {(int) xA, (int) yA, (int) thetaA}; //
//        } else {
//            initPose = new int[]{Math.round(mInitPose[0] / gridWidth) - 1, Math.round(mInitPose[1] / gridWidth) - 1};     // int initPose[] = {(int) xA, (int) yA, (int) thetaA}; //
//        }
//        if (mTargetPose[0] == 0 || mTargetPose[1] == 0) {
//            targetPose = new int[]{Math.round(mTargetPose[0] / gridWidth), Math.round(mTargetPose[1] / gridWidth)};     // int targetPose[] = {(int) xB, (int) yB, (int) thetaB};
//        } else {
//            targetPose = new int[]{Math.round(mTargetPose[0] / gridWidth) - 1, Math.round(mTargetPose[1] / gridWidth) - 1};     // int targetPose[] = {(int) xB, (int) yB, (int) thetaB};
//        }
//
//        int[] gridPath;
//        Log.i(TAG, String.format("getAstarPath From (%d, %d, %.3f deg) to (%d, %d, %.3f deg)", initPose[0], initPose[1], Math.toDegrees(mInitPose[2]), targetPose[0], targetPose[1], Math.toDegrees(mTargetPose[2])));
////        String FilePath = Environment.getExternalStorageDirectory() + File.separator + "submap_" + Integer.toString(1) + "_" + Integer.toString(1) + ".bmp";
//        String FilePath = Environment.getExternalStorageDirectory() + File.separator + "map.bmp";
//        gridPath = NativeGoFromAToB(initPose, targetPose, FilePath);  // relative path reference to (xA, yA, thetaA) instead of global position
//        if (gridPath != null) {
//            if (gridPath[0] == ResetStartPoint) {  // start point is obstacle
//                float[][] gridPathArray = new float[1][4];
//                gridPathArray[0][0] = ResetStartPoint;
//                return gridPathArray;
//            } else if (gridPath[0] == FailMap) {  // map does not exist
//                float[][] gridPathArray = new float[1][4];
//                gridPathArray[0][0] = FailMap;
//                return gridPathArray;
//            }else if (gridPath[0] == EndPointOutOfMap){
//                float[][] gridPathArray = new float[1][4];
//                gridPathArray[0][0] = EndPointOutOfMap;
//                return gridPathArray;
//            }else if (gridPath[0] == StartPointOutOfMap){
//                float[][] gridPathArray = new float[1][4];
//                gridPathArray[0][0] = StartPointOutOfMap;
//                return gridPathArray;
//            }else if (gridPath[0] == ResetEndPoint){
//                float[][] gridPathArray = new float[1][4];
//                gridPathArray[0][0] = ResetEndPoint;
//                return gridPathArray;
//            }else {
//                int Volume = (gridPath.length) / 3;
//                float[][] gridPathArray = new float[Volume][4];     // (x, y, theta)
//                for (int index = 0; index < Volume; index++) {
//                    gridPathArray[index][0] = (float) (gridWidth * ( gridPath[index * 3] * Math.cos(mInitPose[2]) + gridPath[index * 3 + 1] * Math.sin(mInitPose[2])));   // gridPath*0.05m
//                    gridPathArray[index][1] = (float) (gridWidth * (-gridPath[index * 3] * Math.sin(mInitPose[2]) + gridPath[index * 3 + 1] * Math.cos(mInitPose[2])));
//                    gridPathArray[index][2] = mTargetPose[2] - mInitPose[2];    // radian
//                    gridPathArray[index][3] = (float) gridPath[index * 3 + 2];
//                    Log.i(TAG, String.format("X = %3.3f(mm), Y = %3.3f(mm), Theta = %3.3f(0.1deg), AvoidMode = %d", gridPathArray[index][0] * 1000, gridPathArray[index][1] * 1000, Math.toDegrees(gridPathArray[index][2]) * 10, (short) gridPathArray[index][3]));
//                }
//                return gridPathArray;
//            }
//        } else {
//            Log.i(TAG, String.format("No route found from (%d, %d, %3.3f) to (%d, %d, %3.3f)!", initPose[0], initPose[1], mInitPose[2], targetPose[0], targetPose[1], mTargetPose[2]));
//            return null;
//        }
//    }

    public int absMoveToBridge(float absX, float absY, float absTheta, float Time) throws RemoteException{
        return absMoveTo(absX, absY, absTheta, Time);
    }

    private int absMoveTo (float absX, float absY, float absTheta, float Time) throws RemoteException{
        int result = e_rtn.Initial;
        float OdometryX = SensorData[e_Sensor.Odometry_X];
        float OdometryY = SensorData[e_Sensor.Odometry_Y];
        float OdometryTheta = SensorData[e_Sensor.Odometry_Theta];
        float relX = (float) ((absX - OdometryX)*Math.cos(OdometryTheta) + (absY - OdometryY)*Math.sin(OdometryTheta));
        float relY = (float) ((absY - OdometryY)*Math.cos(OdometryTheta) - (absX - OdometryX)*Math.sin(OdometryTheta));
        float relTheta = absTheta - OdometryTheta;
        Log.i(TAG,String.format("OdometryX: %.3f, OdometryY: %.3f, OdometryTheta: %.3f",OdometryX, OdometryY, Math.toDegrees(OdometryTheta)));
        if(Time > 0){
            result = basePosCtrlBridge(relX, relY, relTheta, Time);
        }else{
            result = relMoveToBridge(relX, relY, relTheta);

        }
        return result;
    }

    public int createDummyCoordinateBridge(boolean DummyCoordinate){
        return createDummyCoordinate(DummyCoordinate);
    }
    private int createDummyCoordinate(boolean DummyCoordinate){
        if(DummyCoordinate){
            DummyOdometryX = SensorData[e_Sensor.Odometry_X];
            DummyOdometryY = SensorData[e_Sensor.Odometry_Y];
            DummyOdometryTheta = SensorData[e_Sensor.Odometry_Theta];
            Log.i(TAG,String.format("Dummy Coordinate(%.3f, %.3f, %.3f)",DummyOdometryX, DummyOdometryY, DummyOdometryTheta));
        }else{
            DummyOdometryX = 0;
            DummyOdometryY = 0;
            DummyOdometryTheta = 0;
        }
        return e_rtn.Pass;
    }

    public int absMoveToBridge2(float absX, float absY, float absTheta, float Time) throws RemoteException{
        return absMoveTo2(absX, absY, absTheta, Time);
    }

    private int absMoveTo2 (float absX, float absY, float absTheta, float Time) throws RemoteException{
        int result = e_rtn.Initial;
        float OdometryX = SensorData[e_Sensor.Odometry_X];
        float OdometryY = SensorData[e_Sensor.Odometry_Y];
        float OdometryTheta = SensorData[e_Sensor.Odometry_Theta];
        float tempX = (float) (DummyOdometryX + absX*Math.cos(DummyOdometryTheta) - absY*Math.sin(DummyOdometryTheta));
        float tempY = (float) (DummyOdometryY + absX*Math.sin(DummyOdometryTheta) + absY*Math.cos(DummyOdometryTheta));
        float tempTheta = DummyOdometryTheta + absTheta;
        float relX = (float) ((tempX - OdometryX)*Math.cos(OdometryTheta) + (tempY - OdometryY)*Math.sin(OdometryTheta));
        float relY = (float) ((tempY - OdometryY)*Math.cos(OdometryTheta) - (tempX - OdometryX)*Math.sin(OdometryTheta));
        float relTheta = tempTheta - OdometryTheta;
        Log.i(TAG,String.format("absMoveTo(tempX, tempY, tempTheta, relX, relY, relTheta) = (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)",tempX, tempY, Math.toDegrees(tempTheta), relX, relY, Math.toDegrees(relTheta)));
        Log.i(TAG,String.format("absMoveTo(%3.3f, %3.3f, %3.3f)",tempX, tempY, Math.toDegrees(tempTheta)));
        if(Time > 0){
            result = basePosCtrlBridge(relX, relY, relTheta, Time);
        }else{
            result = relMoveToBridge(relX, relY, relTheta);

        }
        return result;
    }


    /**
     * Trajectory planning by 3 order polynomial
     *
     * @param Num
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    public int TrajectoryPlanningBridge(int Num) throws RemoteException {
        return TrajectoryPlanning(Num);
    }

    private int TrajectoryPlanning(int Num) throws RemoteException {
        short[] targetPose;
        int yawNum = 0, pitchNum = 1, timeNum = 2;
        short yawAngle, pitchAngle, time, durationTime = 100, index, Volume;
        // Load file, SpecificAction.txt, and insert into the array
        int[][] ActionArray = mTrajectoryPlanning.loadFile();
        int result = e_rtn.Initial, bufferStatus = e_rtn.Initial;
        Volume = (short) ActionArray.length;
        if (ActionArray == null) {
            Log.i(TAG, "Fail to open the file, Trajectory.txt!");
            return e_rtn.FailOpenFile;
        } else {
            // reset to (yaw,pitch) = (0,0)
            if (Num == 0) {
                targetPose = new short[]{0, 0, 1000, 1000};
                result = sendCommand(ctrlNeckJoint(targetPose));
                Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", 0, 0, 1000));
            } else if (Num == 1) {
                for (index = 0; index < Volume; index++) {
                    yawAngle = (short) ActionArray[index][yawNum];
                    pitchAngle = (short) ActionArray[index][pitchNum];
                    time = (short) ActionArray[index][timeNum];
                    targetPose = new short[]{(short) (yawAngle * 10), (short) (pitchAngle * 10), time, time};
                    sendCommand(ctrlNeckJoint(targetPose));
                    Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", ActionArray[index][yawNum], ActionArray[index][pitchNum], ActionArray[index][timeNum]));
                    try {
                        Thread.sleep(ActionArray[index][timeNum] + durationTime);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            } else if (Num == 2) {
                stopFlag = 0;
                for (index = 0; index < Volume; index++) {
                    yawAngle = (short) ActionArray[index][yawNum];
                    pitchAngle = (short) ActionArray[index][pitchNum];
                    time = (short) ActionArray[index][timeNum];
                    if (index == 0) {
                        result = sendCommand(NeckTaskSize(Volume));
                    }
                    if (result > 0 && stopFlag == 0) {
                        targetPose = new short[]{(short) (yawAngle * 10), (short) (pitchAngle * 10), time, time, (short) (index + 1)};
                        result = sendCommand(NeckJointSmooth(targetPose));
                        Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", ActionArray[index][yawNum], ActionArray[index][pitchNum], ActionArray[index][timeNum]));
                        if (result > 0) {
                            bufferStatus = checkLocomotionBuffer(e_Status.NeckBufferFlag);
                        }
                        Log.i(TAG, String.format("bufferStatus = %d, index = %d", bufferStatus, index)); // return -8 means wait for MCU call, -1 means pass.

                    } else {
                        result = e_rtn.FailSendCmdData;
                    }
                    try {
                        Thread.sleep(durationTime);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            } else {
                Volume = 1;
                result = sendCommand(NeckTaskSize(Volume));
                if (result > 0) {
                    yawAngle = 20;
                    pitchAngle = 35;
                    time = 500;
                    targetPose = new short[]{(short) (yawAngle * 10), (short) (pitchAngle * 10), time, time, 1};
                    Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", yawAngle, pitchAngle, time));
                    result = sendCommand(NeckJointSmooth(targetPose));
                } else {
                    result = e_rtn.FailSendCmdData;
                }
            }
        }
        return result;
    }

    public int smoothInTaskBridge(float PosY, float PosZ, float time) throws RemoteException {
        return moveSmoothTask(PosY, PosZ, time);
    }

    /**
     * @param PosY absolute position of the center of the head in y-axis direction (m)
     * @param PosZ absolute position of the center of the head in z-axis direction (m)
     * @param time time (sec)
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    private int moveSmoothTask(float PosY, float PosZ, float time) throws RemoteException {

        int result = e_rtn.Initial;
        float PosX = PosConstraint(PosY, PosZ);
        if (PosX > 0) {
            float yawAngle = (float) Math.atan2(PosY, Math.cos(alpha) * PosX - Math.sin(alpha) * PosZ);
            float A = (float) (panel_z * ((Math.cos(alpha) * PosX - Math.sin(alpha) * PosZ - Math.cos(yawAngle) * neck_x)) +
                    panel_x * Math.cos(yawAngle) * (-Math.sin(alpha) * PosX - Math.cos(alpha) * PosZ + neck_z));
            float pitchAngle = (float) Math.asin(A / (Math.cos(yawAngle) * (Math.pow(panel_x, 2) + Math.pow(panel_z, 2))));
            pitchAngle = -pitchAngle - alpha;
            short Volume = 1;
            result = sendCommand(NeckTaskSize(Volume));
            if (result > 0) {
                short[] targetPose = new short[]{(short) (Math.toDegrees(yawAngle) * 10), (short) (Math.toDegrees(pitchAngle) * 10), (short) (time * 1000), (short) (time * 1000), 1};
                Log.i(TAG, String.format("yawAngle = %3.3f ,pitchAngle = %3.3f, time = %3.3f, A = %3.3f", Math.toDegrees(yawAngle), Math.toDegrees(pitchAngle), time, A));
                result = sendCommand(NeckJointSmooth(targetPose));
            }
            return result;
        } else {
            return e_rtn.OutWorkSpace;
        }
    }

    private String NeckJointSmooth(short[] targetPose) {

        String cmdHex = cmdBytesToHex(e_CmdID.NeckJointCtrlSmooth, targetPose);
        return (cmdHex);
    }


    public String NeckTaskSize(short mVolume) {

        short[] CmdData = {mVolume};
        return (cmdBytesToHex(e_CmdID.NeckTaskSize, CmdData));
    }


    /**
     *  Move from current position (xA, yA, thetaA) to an estimated target (xB, yB, thetaB) based on the path-finding algorithm. If the estimated target is not available, then replace it with a possible/reasonable target.
     *
     * @param TargetPose1DArray current location of the robot in x-axis direction (m)
     * @return True/False
     */
    public int MultiSegmentsBridge(float[] TargetPose1DArray) {

        short Volume = (short) ((TargetPose1DArray.length) / 3);
        if (Volume > 0) {
            float[][] TargetPoseArray = new float[Volume][3];

            for (short index = 0; index < Volume; index++) {
                TargetPoseArray[index][0] = TargetPose1DArray[index * 3];
                TargetPoseArray[index][1] = TargetPose1DArray[index * 3 + 1];
                TargetPoseArray[index][2] = TargetPose1DArray[index * 3 + 2];
            }
            Log.i(TAG, String.format("Multi-Segment Volume = %d", Volume));
            return MultiSegments(Volume, TargetPoseArray);
        } else {
            return e_rtn.FailSendCmdData;
        }
    }

    private int MultiSegments(short Volume, float[][] interPose) {
        int result = e_rtn.Initial, bufferStatus;
        short AvoidMode = 0;      // Note that there is no obstacle-avoidance mode in this case

        // Check the buffer size and feed the gridPath to the system
        for (short index = 0; index < Volume; index++) {
            if (index == 0) {   // Send the data size of the following relMoveTo()
                result = sendCommand(MoveToSize((short) interPose.length));
            }

            float[] mInterPose = {interPose[index][0], interPose[index][1], interPose[index][2]};
            if (sendCommand(relMoveTo(Volume, index, mInterPose, AvoidMode)) > 0) {
                Log.i(TAG, String.format("MultiSegments(Volume, index, x, y, theta, Mode) = (%d, %d, %.3f, %.3f, %.3f, %d)", Volume, index, mInterPose[0], mInterPose[1], mInterPose[2], AvoidMode));
                bufferStatus = checkLocomotionBuffer(e_Status.BaseStatus);
                Log.i(TAG, String.format("result = %d bufferStatus = %d", result, bufferStatus));
            } else {
                result = e_rtn.FailSendCmdData;    //
            }
        }

        // Wait for the robot finishing the least five points
        if (result == e_rtn.Pass) {
            result = checkLocomotionStatus();
        }

        return result;
    }


    /**
     * Advance functions, in which these funcitons integrate both the neck and base movement at the same time
     */
    /**
     * The following APIs are defined as Composite APIs instead of the previous BASIC APIs
     * For example, trackUser, followUser, controlNeckSpecificAction, controlBaseSpecificAction, and so on.
     */

    /**
     * Track the user by rotating head/base without locomotion. The location of the user is calculated by vision system
     *
     * @param cvYawAngle   the angle of the user in yaw direction in the image (radian)
     * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
     * @return >0 Pass; <0 Fail
     */
    public int trackUserBridge(float cvYawAngle, float cvPitchAngle) throws RemoteException {

        Log.i(TAG, String.format("trackUser(cvYawAngle, cvPitchAngle) = (%3.3f, %3.3f)", cvYawAngle, cvPitchAngle));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();

        clearNeckProtectionFlag();
        String cmdTrackUser = trackUser(cvYawAngle, cvPitchAngle);
        if ((cmdTrackUser) == null) {
            return e_rtn.Pass;
        } else {
            // JointAngle = new float[] { (float) ((short) SensorData[e_Sensor.NeckYawEnc]), (float) ((short) SensorData[e_Sensor.NeckPitchEnc]) };  // in degree
            return sendCommand(cmdTrackUser);
        }
    }

    /**
     * Track the user by rotating head/base without locomotion. The location of the user is calculated by computer vision team
     *
     * @param cvYawAngle the angle of the user in yaw direction in the image (radian)
     * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
     * @return true/false
     */
    private String trackUser(float cvYawAngle, float cvPitchAngle) {     // Input values (cvYawAngle, cvPitchAngle) calculated by the computer vision team
        float[] gain_trackUser = {1, 1, 0.8f};   // Gain for (yaw, pitch, omega), these values should be finely tuned.
        float minVelYawRad = (float) Math.toRadians(5), minVelPitchRad = (float) Math.toRadians(5); // convert into rad/s.
        float maxVelYawRad = (float) Math.toRadians(45), maxVelPitchRad = (float) Math.toRadians(45);
        float[] minVel_trackUser = {minVelYawRad, minVelPitchRad};
        float[] maxVel_trackUser = {maxVelYawRad, maxVelPitchRad};
        float Threshold = (float) Math.toRadians(5);
        float vl = 0;   // For the user-tracking case, the robot will only spin around (vr = -vl), so only vl is declared.
        String cmdHex = null;


        // Assign the velocity of the neck joints. Note that the speed is limited by minVel_trackUser and maxVel_trackUser
        float velYaw = Donut((cvYawAngle - SensorData[e_Sensor.NeckYawEnc]) * gain_trackUser[0], minVel_trackUser[0], maxVel_trackUser[0]);
        float velPitch = Donut(cvPitchAngle * gain_trackUser[1], minVel_trackUser[1], maxVel_trackUser[1]);

        // Drive the wheel to spin around while the yaw/pitch angle exceed this threshold (degree)
        if (Math.abs(cvYawAngle) > Threshold) {         // yaw angle is larger than 10 degrees
            vl = Bound(-cvYawAngle * gain_trackUser[2] * WHEELBASEBy2_m, 0.5f, -0.5f);      // maxVx = 500, which should be modified
        }

        // Send the velocity command to MCU
        Log.i(TAG, String.format("trackUser(velYaw, velPitch, vl) = (%d, %d, %d); (oldVelYaw, oldVelPitch, oldvl) = (%d, %d, %d)", (short) velYaw, (short) velPitch, (short) vl, (short) oldVelYaw, (short) oldVelPitch, (short) oldvl));
        if (velYaw != oldVelYaw || velPitch != oldVelPitch || vl != oldvl) {
            oldVelYaw = velYaw;
            oldVelPitch = velPitch;
            oldvl = vl;     // vr = -vl, due to spinning around

            Log.i(TAG, String.format("trackUser(ID, velYaw, velPitch, vl) = (%d, %d, %d, %d); oldvl = %d", e_MotorNo.trackUser, (short) velYaw, (short) velPitch, (short) vl, (short) oldvl));
            short[] targetPose = new short[]{(short) e_MotorNo.trackUser, (short) (Math.toDegrees(velYaw) * 10), (short) (Math.toDegrees(velPitch) * 10), (short) (vl * 1000), (short) (-vl * 1000)}; // All motors in velocity control
            cmdHex = cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } // else {cmdHex = null; }
        return cmdHex;
    }

    /**
     * Follow the user by moving the base instead of rotating its head
     *
     * @param cvRadius     the location of the user in Radius direction in image coordinate (m)
     * @param cvYawAngle   the location of the user in Yaw direction in image coordinate (radian)
     * @param cvPitchAngle the location of the user in Pitch direction in image coordinate (radian)
     * @return >0 Pass; <0 Fail
     */
    public int followUserBridge(float cvYawAngle, float cvPitchAngle, float cvRadius) throws RemoteException {

        String cmdFollowUser = followUser(cvYawAngle, cvPitchAngle, cvRadius);
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        clearNeckProtectionFlag();
        if (cmdFollowUser == null) {  // The cmd is the same with the previous time, so just pass it.
            return e_rtn.Pass;
        } else {
            return sendCommand(cmdFollowUser);
        }
    }

    private String followUser(float cvYawAngle, float cvPitchAngle, float cvRadius) {
/*
        try {
//            File dir = Environment.getExternalStorageDirectory();
//            File mapFile = new File(dir, "followUser.txt");
//            BufferedWriter bufw = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mapFile.getAbsolutePath())));
            if(count_follow == 0){
                bufw_follow = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mapFile.getAbsolutePath())));
                bufw_follow.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", cvRadius:" + cvRadius);
                bufw_follow.flush();
                bufw_follow.newLine();
//                bufw.close();
                count_follow = 1;
            }else{
                bufw_follow.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", cvRadius:" + cvRadius);
                bufw_follow.flush();
                bufw_follow.newLine();
//                bufw.close();
            }
//            bufw.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", cvRadius:" + cvRadius);
//            bufw.flush();
//            bufw.append("\n");
//            bufw.newLine();
//            bufw.close();
        } catch (FileNotFoundException e) {
            e.printStackTrace();
        } catch (IOException e) {
            e.printStackTrace();
        }
*/
        // VelYaw, VelPitch, vel, omega
        float[] minVel_followUser = {(float) Math.toRadians(minVelPitch_followUser), (float) Math.toRadians(minVelPitch_followUser), 0.001f, (float) Math.toRadians(3)};   // minVelPitch_followUser = 5 ~ 45 deg/sec
        float[] maxVel_followUser = {(float) Math.toRadians(maxVelPitch_followUser) * 5, (float) Math.toRadians(maxVelPitch_followUser), 0.500f, 0.500f};
        float[] Vel = {0, 0};                          // Vel = {vel, omega} = {m/s, rad/s}
        float velYaw = 0, velPitch = 0;

        float Task_Velmax = 0.85f * Vmax;
        float Task_Omegamax = 1.143f * Vmax; // (rad/sec) Vmax/r

        // Decide the velocities of the joint in pitch and wheels
        // Assign the velocity of the Pitch joint. Note that the speed is limited by minPitch_followUser and maxPitch_followUser
//        float diffYaw = (cvYawAngle-SensorData[e_Sensor.NeckYawEnc]);
        cvYawAngle = Bound(cvYawAngle, (float) Math.toRadians(45), (float) Math.toRadians(-45));
        float diffYaw = (float) (0.735898 * Math.tanh(3 * (cvYawAngle - SensorData[e_Sensor.NeckYawEnc]) / 0.735898));
//        if ( Math.abs(diffYaw) > ToleranceOfTrackFollowUser[0] )        velYaw = Bound( GainOfTrackFollowUser[0]*diffYaw, maxVel_followUser[0], -maxVel_followUser[0] );
        if (Math.abs(diffYaw) > ToleranceOfTrackFollowUser[0])
            velYaw = Bound(GainOfTrackFollowUser[0] * diffYaw, maxVel_followUser[0], -maxVel_followUser[0]);
        if (Math.abs(cvPitchAngle) > ToleranceOfTrackFollowUser[1])
            velPitch = Bound(GainOfTrackFollowUser[1] * cvPitchAngle, maxVel_followUser[1], -maxVel_followUser[1]);
        if (Math.abs(cvRadius) > ToleranceOfTrackFollowUser[2])
            Vel[0] = Bound((float) (GainOfTrackFollowUser[2] * 2 * Task_Velmax * Math.sinh(3 * cvRadius / 3)), Task_Velmax, -Task_Velmax);    // Vel
        if (Math.abs(cvYawAngle) > ToleranceOfTrackFollowUser[3])
            Vel[1] = Bound((float) (GainOfTrackFollowUser[3] * 0.3927 * 0.1 * Math.sinh(4 * cvYawAngle / 0.3927)), Task_Omegamax, -Task_Omegamax);   // 3/180*pi = 0.052 (rad)
//        if ( Math.abs(cvYawAngle) > ToleranceOfTrackFollowUser[3] )     Vel[1] = Bound( GainOfTrackFollowUser[3]*cvYawAngle, Vmax, -Vmax);   // 3/180*pi = 0.052 (rad)

        // Calculate the right and left wheel speed
        float vl = Bound(Bound((Vel[0] - Vel[1] * WHEELBASEBy2_m), Vmax, -Vmax), oldvl + Amax * 0.1f, oldvl - Amax * 0.1f);      // maxVX = 500 mm/s, which should be modified
        float vr = Bound(Bound((Vel[0] + Vel[1] * WHEELBASEBy2_m), Vmax, -Vmax), oldvr + Amax * 0.1f, oldvr - Amax * 0.1f);      //
        // convert to task space
        float TranslationalVelocity = (vr + vl)/2;
        float AngularVelocity = (vr - vl)/(2 * WHEELBASEBy2_m);

        Log.i(TAG, String.format("followUser: %.3f (sec); cv = (%.3f, %.3f, %.3f); vel = (%.3f, %.3f, %.3f, %.3f); task = (%.3f, %.3f); Encoder = (%.3f, %.3f); Gain = (%.3f, %.3f)", SensorStatus[e_Status.TimeStamp] / 1000.0f, cvYawAngle, cvPitchAngle, cvRadius, velYaw, velPitch, vl, vr, Vel[0], Vel[1], SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc], GainOfTrackFollowUser[0], GainOfTrackFollowUser[1]));
        // send the different command to MCU
        if ((velYaw != oldVelYaw) || (velPitch != oldVelPitch) || (vl != oldvl) || (vr != oldvr)) {
            oldVelYaw = velYaw;
            oldVelPitch = velPitch;
            oldvl = vl;
            oldvr = vr;
            byte[] CmdData = new byte[]{6, 12, 0, 2, 1, 0, 0, 0, 0, 0};
            try {
                directSendBridge(0x1A, CmdData.length, CmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
            // e_MotorNo.followUser -> e_MotorNo.trackUser
//            short[] targetPose = new short[]{(short) e_MotorNo.followUser, (short) (Math.toDegrees(velYaw) * 10), (short) (Math.toDegrees(velPitch) * 10), (short) (vl * 1000), (short) (vr * 1000)};   // w/o yaw joint
            short[] targetPose = new short[]{(short) e_MotorNo.followUser, (short) (Math.toDegrees(velYaw) * 10), (short) (Math.toDegrees(velPitch) * 10), (short) (TranslationalVelocity * 1000), (short) (Math.toDegrees(AngularVelocity)*10)};   // w/o yaw joint
            return cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } else {
            return null;
        }

    }


    public int controlSpecificActionBridge(int ItemNo, boolean chargingStatus) throws RemoteException {

        if (ItemNo==23 && Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc])>30)  adjustTempo(1.5f);
        return controlSpecificAction(ItemNo, chargingStatus);
    }

    /**
     * Perform the specific action for head rotation in yaw and pitch directions
     *
     * @param ItemNo
     * @return >0 Pass; <0 Fail
     */
    private int controlSpecificAction(int ItemNo, boolean chargingStatus) throws RemoteException {
        int[] ActionArray_N = mSpecificAction.loadNeckFile(ItemNo);
        int[] ActionArray_B = mSpecificAction.loadBaseFile(ItemNo);
        int index_N = 1, index_B = 1, unit_N = 7, unit_B = 7, loopNo_N = -1, loopNo_B = -1;
        int flag_N = 1, flag_B = 1, stop_N = 0, stop_B = 0;
        short duration_N = 0, duration_B = 0, delay_N = 0, delay_B = 0;
        short[] targetPose_N, targetPose_B;
        float[] CmdData;
        float Config_Yaw, Config_Pitch, Config_Theta;
        long timeStamp0 = 0, timeStamp1 = 0;
        CanStopFlag = 0;
        if ( ActionArray_N==null && ActionArray_B==null) {
            Log.i(TAG, String.format("Item #%d is out of definition.", ItemNo));
            return e_rtn.SpecificAction_OutOfDefinition;
        } else {
            Log.i(TAG,String.format("Robot Configuration(Yaw, Pitch, OdometryTheta): (%.3f, %.3f, %.3f)",Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc]), Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
            Config_Yaw = (float) Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]);
            Config_Pitch = (float) Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc]);
            Config_Theta = (float) Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]);
            Log.i(TAG, String.format("<-------------  Start the Specific Action : %d -------------->", ItemNo));
            if(ActionArray_N.length != 0) loopNo_N = ActionArray_N[index_N - 1];
            if(ActionArray_B.length != 0) loopNo_B = ActionArray_B[index_B - 1];

            while(CanStopFlag == 0){
                // Neck
                if(flag_N == 1 && ActionArray_N.length > 0) {
                    Log.i(TAG, String.format("Neck Yaw: %.3f, Neck Pitch: %.3f", Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc])));
                    flag_N = 0;
                    duration_N = (short) (TempoGain * ActionArray_N[index_N + e_SpecificAction.Duration_Neck]);
                    if(ActionArray_N[index_N + e_SpecificAction.InAbs] == -1){
                        targetPose_N = new short[]{(short) (Math.toDegrees(JointAngle[e_Encoder.Yaw])*10), (short) (Math.toDegrees(JointAngle[e_Encoder.Pitch])*10), duration_N, duration_N};
                        Log.i(TAG,String.format("Dummy Neck action !"));
                    } else if (ActionArray_N[index_N + e_SpecificAction.InAbs] == 1) {
                        targetPose_N = new short[]{(short) (ActionArray_N[index_N + e_SpecificAction.Yaw] * 10), (short) (ActionArray_N[index_N + e_SpecificAction.Pitch] * 10), duration_N, duration_N};

                    } else {
                        targetPose_N = new short[]{(short) ((Math.toDegrees(JointAngle[e_Encoder.Yaw]) + ActionArray_N[index_N + e_SpecificAction.Yaw]) * 10), (short) ((Math.toDegrees(JointAngle[e_Encoder.Pitch]) + ActionArray_N[index_N + e_SpecificAction.Pitch]) * 10), duration_N, duration_N};
                    }
                    if(ActionArray_N[index_N + e_SpecificAction.Acceleration_Yaw] != -1){
                        CmdData = new float[]{(float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Yaw]), (float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Yaw])};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
                        Log.i(TAG,String.format("setMCUPara Neck Yaw Acceleration: %3.3f",CmdData[0]));
                    }/*else{
                        CmdData = new float[]{(float) Math.toRadians(120), (float) Math.toRadians(120)};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
                        Log.i(TAG,String.format("setMCUPara Neck Yaw Acceleration: %3.3f",CmdData[0]));
                }*/
                    if(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch] != -1){
                        CmdData = new float[]{(float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch]), (float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch])};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
                        Log.i(TAG,String.format("setMCUPara Neck Pitch Acceleration: %3.3f",CmdData[0]));
                    }/*else{
                        CmdData = new float[]{(float) Math.toRadians(500), (float) Math.toRadians(500)};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
                        Log.i(TAG,String.format("setMCUPara Neck Pitch Acceleration: %3.3f",CmdData[0]));
                }*/
                    Log.i(TAG, String.format("Neck(%d, %d) in %d (ms) and delay time: %d(ms), index_N: %d, tempo: %.3f", targetPose_N[0] / 10, targetPose_N[1] / 10, targetPose_N[2], delay_N, index_N, TempoGain));
                    sendCommand(ctrlNeckJoint(targetPose_N));
                    JointAngle[e_Encoder.Yaw] = (float) Math.toRadians(targetPose_N[0] / 10);
                    JointAngle[e_Encoder.Pitch] = (float) Math.toRadians(targetPose_N[1] / 10);
                    index_N = index_N + unit_N;
                    delay_N = (short) (TempoGain * ActionArray_N[index_N + e_SpecificAction.Delay_Neck - unit_N]);
                    timeStamp0 = System.currentTimeMillis();
                }
                if(System.currentTimeMillis() - timeStamp0 > delay_N) {
                    if (index_N > ActionArray_N.length - 1) stop_N = 1;
                    else flag_N = 1;
                }

                // Base
                if(flag_B == 1 && ActionArray_B.length > 0){
                    Log.i(TAG,String.format("Base X: %.3f, Base Y: %.3f, Base Theta: %.3f",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
                    flag_B = 0;
                    duration_B = (short) (TempoGain * ActionArray_B[index_B + e_SpecificAction.Duration_Base]);
                    if(ActionArray_B[index_B + e_SpecificAction.InAbs] == -1){
                        targetPose_B = new short[]{0, 0, 0, duration_B};
                        Log.i(TAG,String.format("Dummy Base action !"));
                    }else{
                        targetPose_B = new short[]{(short) ActionArray_B[index_B + e_SpecificAction.X_Base], (short) ActionArray_B[index_B + e_SpecificAction.Y_Base], (short) (ActionArray_B[index_B + e_SpecificAction.Theta_Base]*10), duration_B};
                    }
                    if(ActionArray_B[index_B + e_SpecificAction.Acceleration_Base] != -1){
                        CmdData = new float[]{ActionArray_B[index_B + e_SpecificAction.Acceleration_Base]/1000, ActionArray_B[index_B + e_SpecificAction.Acceleration_Base]/1000};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
                        Log.i(TAG,String.format("setMCUPara Base Acceleration: %3.3f",CmdData[0]));
                    }/*else{
                        CmdData = new float[]{0.5f, 0.5f};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
                        Log.i(TAG,String.format("setMCUPara Base Acceleration: %3.3f",CmdData[0]));
                }*/
                    Log.i(TAG,String.format("Base(%d, %d, %d) in %d (ms) and delay time: %d(ms), index_B: %d, tempo: %.3f", targetPose_B[0], targetPose_B[1], targetPose_B[2]/10, targetPose_B[3], delay_B, index_B, TempoGain));
                    if(!chargingStatus) sendCommand(ctrlBasePosition(targetPose_B));
                    index_B = index_B + unit_B;
                    delay_B = (short) (TempoGain * ActionArray_B[index_B + e_SpecificAction.Delay_Base - unit_B]);
                    timeStamp1 = System.currentTimeMillis();
                }
                if(System.currentTimeMillis() - timeStamp1 > delay_B){
                    if(index_B > ActionArray_B.length-1) stop_B = 1;
                    else flag_B = 1;
                }
                if(loopNo_N != -1 && stop_N == 1){
                    index_N = loopNo_N*7+1;
                    stop_N = 0;
                }
                if(loopNo_B != -1 && stop_B == 1){
                    index_B = loopNo_B*7+1;
                    stop_B = 0;
                }
                if(stop_N == 1 && stop_B == 1) {
                    break;
                }
            }
            if(CanStopFlag == 1){
                // Neck reset to original configuration
                duration_N = 2000;
                targetPose_N = new short[]{(short) (Config_Yaw*10), (short) (Config_Pitch*10), duration_N, duration_N};
                sendCommand(ctrlNeckJoint(targetPose_N));
                // Base reset to original configuration
                duration_B = 2000;
                targetPose_B = new short[]{0, 0, (short) (((Config_Theta - Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]))%360)*10), duration_B};
                Log.i(TAG,String.format("Config_Theta_i: %.3f, Config_Theta_f: %.3f, back to %d", Config_Theta, Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]), targetPose_B[2]));
                sendCommand(ctrlBasePosition(targetPose_B));
                timeStamp0 = System.currentTimeMillis();
                while(System.currentTimeMillis() - timeStamp0 < duration_N){
                    try {
                        Thread.sleep(100);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            }
            // reset acceleration to default
            CmdData = new float[]{(float) Math.toRadians(120), (float) Math.toRadians(120)};
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
            CmdData = new float[]{(float) Math.toRadians(500), (float) Math.toRadians(500)};
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
            Log.i(TAG,String.format("Reset default acceleration of neck"));
            CmdData = new float[]{0.5f, 0.5f};
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
            Log.i(TAG,String.format("Reset default acceleration of Base"));
            TempoGain = 1;
            Log.i(TAG, String.format("<<<<<<<<<<<<<<  Finish the Specific Action : %d >>>>>>>>>>>>>", ItemNo));
            return e_rtn.Pass;
        }

    }

    public int controlSpecificActionStopBridge(boolean CanStop) throws RemoteException {
        return controlSpecificActionStop(CanStop);
    }

    private int controlSpecificActionStop(boolean CanStop) throws RemoteException {

        if (CanStop) {
            CanStopFlag = 1;
        }

        if (CanStopWait == true) {
            try {
                synchronized (syncObject) {
                    syncObject.wait();
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        }

        return 0;
    }

    public int adjustTempoBridge(float tempo){
        return adjustTempo(tempo);
    }

    private int adjustTempo(float tempo){
        TempoGain = tempo;
        Log.i(TAG,String.format("Tempo now is %.3f", TempoGain));
        return e_rtn.Pass;
    }


    /**
     * The following three APIs will be taken off and replaced with  goBackAwayStationBridge
     * @param DockingFlag
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    public int dockingStartBridge(boolean DockingFlag) throws RemoteException {
        return startDocking(DockingFlag);
    }

    private int startDocking(boolean DockingFlag) throws RemoteException {

        short CmdSize = 10;
        byte[] cmdByte;
        if (DockingFlag) {
            docking_StatusBusy = true;
            cmdByte = new byte[]{1, 0, 1, 0, 0, 0, 0, 0, 0, 0};
            sendCommandDirect(e_CmdID.Docking, CmdSize, cmdByte);
        } else {
            docking_StatusBusy = false;
            cmdByte = new byte[]{3, 0, 0, 0, 0, 0, 0, 0, 0, 0};
            sendCommandDirect(e_CmdID.Docking, CmdSize, cmdByte);
            ctrlNeckJointBridge(0, 2, (float) Math.toRadians(40), 2);
        }
        return 0;
    }

    public int goBackToDockingStationBridge(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {
        return goBackToDockingStation();
    }


    /**
     * Let the robot go back to the docking station
     *
     * @return
     */
    public int goBackAwayStationBridge(int Mode) throws RemoteException {
        int result = e_rtn.Initial;
        docking_StatusBusy = true;
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        // Switch to a slow speed 0.2 m/sec in the near-field region : (maxVel, maxAcc)
        setMotorVelocityBridge(e_MotorNo.Wheel_L, new float[]{0.2f, 0.2f});
        setMotorVelocityBridge(e_MotorNo.Wheel_R, new float[]{0.2f, 0.2f});
        switch (Mode) {
            case e_Docking.Mode_Back:
                result = goBackToDockingStation();
                break;
            case e_Docking.Mode_Away:
                result = goAwayDockingStation();
                break;
            case e_Docking.Mode_Stop:
                byte[] cmdByte = new byte[]{3, 0, 0, 0, 0, 0, 0, 0, 0, 0};
                Log.i(TAG, "goBackAwayStationBridge(Stop)" );
                result = sendCommandDirect(e_CmdID.Docking, 10, cmdByte);   // short CmdSize = 10;
                break;
            default:
                Log.i(TAG, "Non-defined mode for goBackAwayStationBridge!");
                break;
        }
        setMotorVelocityBridge(e_MotorNo.Wheel_L, new float[]{0.5f, 0.5f});
        setMotorVelocityBridge(e_MotorNo.Wheel_R, new float[]{0.5f, 0.5f});

        docking_StatusBusy = false;
        return result;
    }

    private int goBackToDockingStation() throws RemoteException {
        short backforth = 0x01;             // 0x01: go back to the charging station; 0x02: move forward; 0x03: stop
        short dir = -1;                   // Searching direction: -1: CW, 1: CCW
        short count = 0;
        float mSonar_Rear, dist, GoOutDist = 1.0f;
        int result = e_rtn.Initial;

        do {    // Near-field searching algorithm in MCU
            if ( count>=3 ) {   //
                result = e_rtn.FailDocking_3Times;
                break;
            } else if ( sendCommand(cmdBytesToHex(e_CmdID.goToAwayDockingStation, new short[]{backforth, dir})) > e_rtn.Initial ) {
                result = checkDockingStatus(backforth);
                if ( result==2 ) {                          // moveForwardSearchAgain = 2
                    dist = 1.0f;                            // Assume the receiving range can be extended to 1.0 meter
                    relMoveToBridge(dist, 0, 0);            // Move forward and search again
                    dir = -1;
                    count++;
                } else if ( result==e_Docking.moveForwardALittleBit ) {     // moveforwardALittleBit = 9 and Abort = 15 ,  || result==e_Docking.Abort
                    mSonar_Rear = SensorData[e_Sensor.Sonar_Rear];
                    dist = GoOutDist - mSonar_Rear;
                    result = relMoveToBridge(dist, 0, 0);            // Move forward a little bit
                    Log.i(TAG, String.format("moveForwardALittleBit with Sonar_Rear = %.3f(m) and move forward dist. = %.3f(m), count = %d, result = %d", mSonar_Rear, dist, count, result));
                    if ( (SensorStatus[e_Status.DockingStatus] & e_Docking.SearchDir)>0 ) {   // Trigger the goBackDockingStation again, but the direction will be changed
                        dir = 1;        // CCW
                    } else {
                        dir = -1;       // CW
                    }
                } else if ( result==e_Docking.Finish ) {
                    ctrlBaseVel(0, 0, 0.5f);   // Make the robot braked to prevent the robot from slipping on the station.
                    Log.i(TAG, "Finish the docking process and stop successfully!");
                    break;
                } else {   // FailDocking_Timeout,
                    break;              // Finish the while-loop process
                }
            } else {
                result = e_rtn.FailSendCmdData;
                break;
            }
        } while (count < 3 && docking_StatusBusy);

        // Switch back to the default speed 0.5 m/sec
        if ( count>= 3) {
            result = e_rtn.FailDocking_3Times;
        } else {
            ctrlNeckJointBridge(0, 2, (float) Math.toRadians(50), 2);
        }

        return result;
    }

    private int goAwayDockingStation() throws RemoteException {
        // short backforth = 0x02;             // 0x01: go back to the charging station; 0x02: move forward; 0x03: stop

        // Theoretically, the position should be (ixB-ixA)*Math.cos(ithetaB)
        ctrlNeckJointBridge(0, 2, 0, 2);
        int result = basePosCtrlBridge(1.0f, 0, 0, 10);  // basePosCtrlBridge(float X, float Y, float Theta, float Time)

        if ( result>e_rtn.Initial) {
            ctrlNeckJointBridge(0, 2, (float) Math.toRadians(50), 2);
        }

        return result;
    }

    /**
     * Generate the string for going back to or away the docking station
     *
     * @param CmdID     0x0D
     * @param backforth 0x00 go back to the station ; 0x01 go away the station
     * @param dir       Searching direction: 0x00 back to the station, 0x01 away the station
     * @return
     */
    private String goToAwayDockingStation(short CmdID, short backforth, short dir) {

        short[] CmdData = {backforth, dir};
        Log.i(TAG, String.format("goToAwayDockingStation: backforth = %d, dir = %d", CmdData[0], CmdData[1]));
        return cmdBytesToHex(CmdID, CmdData);
    }

    /**
     *   Parameter setting or key-in commands w/o defined APIs
     */
    public int directSendBridge(int CmdID, int CmdSize, byte[] CmdData) throws RemoteException {
        String str = "";
        for (int i = 0; i<CmdData.length; i++)  str += String.format("%d, ", CmdData[i]);
        Log.i(TAG, String.format("directSendBridge: (%d, %d), mCmdData(byte): ", CmdID, CmdSize) + str);
        return sendCommandDirect(CmdID, CmdSize, CmdData);
    }

    /**
     * Send a byte-array command given by user to MCU. This command is not used or defined in MotionService.
     *
     * @param CmdID   Command ID defined by MCU
     * @param CmdSize Command size of the transmitted data
     * @param CmdData Command data in byte array (less than 10 bytes) defined in MCU
     * @return >0 Pass; <0 Fail
     */
    public int sendCommandDirect(int CmdID, int CmdSize, byte[] CmdData) throws RemoteException {
        short[] temp_CmdData = new short[CmdSize];
        short[] mCmdData = new short[CmdSize / 2];
        String str = "";

        for (int i = 0; i < CmdSize; i++) {
            temp_CmdData[i] = (short) (CmdData[i] & 0xFF); // In order to be unsigned byte
        }
        for (int i = 0; i < CmdSize / 2; i++) {
            mCmdData[i] = (short) (temp_CmdData[2 * i + 1] << 8 | temp_CmdData[2 * i]);
            str += String.format("%d, ", mCmdData[i]);
        }
//        short[] mCmdData = new short[]{(short) (temp_CmdData[1] << 8 | temp_CmdData[0]), (short) (temp_CmdData[3] << 8 | temp_CmdData[2]), (short) (temp_CmdData[5] << 8 | temp_CmdData[4]), (short) (temp_CmdData[7] << 8 | temp_CmdData[6]), (short) (temp_CmdData[9] << 8 | temp_CmdData[8])};
        Log.i(TAG, String.format("sendCommand = CmdID: %d; CmdSize: %d; mCmdData(short): ", CmdID, CmdSize) + str);
        return sendCommand(sendCommandDirect((short) CmdID, (short) CmdSize / 2, mCmdData));
    }

    /**
     * Send a command given by user to MCU
     *
     * @param CmdID
     * @param CmdSize
     * @param CmdData
     * @return
     */
    public String sendCommandDirect(int CmdID, int CmdSize, short CmdData[]) {
        String cmdHex = cmdBytesToHex((short) CmdID, CmdData);
        return (cmdHex);
    }

    /**
     * @param CmdID
     * @return
     * @throws RemoteException
     */
    public int getParametersBridge(int CmdID, int Type) throws RemoteException {
        return getParameters(CmdID, Type);
    }

    private int getParameters(int CmdID, int Type) throws RemoteException {
        short[] CmdData = {(short) Type};
        Log.i(TAG, String.format("getParameters(CmdID, Type) = (%d, %d)", CmdID, Type));
        return sendCommand(cmdBytesToHex((short) CmdID, CmdData));
    }

    /**
     * adjust the gain parameter of the followUser
     *
     * @param CmdID
     * @param CmdData
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    public int setParametersBridge(int CmdID, float[] CmdData) throws RemoteException {
        return setParameters(CmdID, CmdData);
    }

    private int setParameters(int CmdID, float[] CmdData) throws RemoteException {
        Log.i(TAG, String.format("setParameters(CmdID, CmdData) = (%d, %.3f, %.3f, %.3f)", CmdID, CmdData[0], CmdData[1], CmdData[2]));
        updatePara(CmdID, CmdData);
        return e_rtn.Pass;
    }

    public void updatePara(int CmdID, float[] CmdData) throws RemoteException {
        switch (CmdID) {
            case e_SetPara.followUser:
                minVelPitch_followUser = CmdData[0];
                maxVelPitch_followUser = Bound(CmdData[1], 100.0f, CmdData[0]);
                GainOfTrackFollowUser = new float[]{CmdData[2], CmdData[3], CmdData[4], CmdData[5]};     // private static float [] gain_followUser = {1.0f, 0.3f, 0.8f};      // {gainPitch_followUser, gain_vel, gain_omega} : gain for the translational velocity and rotational omega
                Vmax = CmdData[6];
                Amax = CmdData[7];
                break;
            default:
                break;
        }
    }

    public int setMotorParameterBridge(int CmdID, short MotorNo, short Type, float[] CmdData) throws RemoteException {
        return sendCommand(setMCUPara(CmdID, MotorNo, Type, CmdData));
    }

    public int setMotorVelocityBridge(short MotorNo, float[] CmdData) throws RemoteException {
        int CmdID = e_CmdID.ControllerLimit;
        short Type = e_MCUPara.Velocity;
        return sendCommand(setMCUPara(CmdID, MotorNo, Type, CmdData));
    }

    public int setMotorAccelerationBridge(short MotorNo, float[] CmdData) throws RemoteException {
        int CmdID = e_CmdID.ControllerLimit;
        short Type = e_MCUPara.Acceleration;
        return sendCommand(setMCUPara(CmdID, MotorNo, Type, CmdData));
    }

    public int setOdometryBridge(float[] CmdData) throws RemoteException {
        int CmdID = e_CmdID.SetOdometry;
        int result = sendCommand(setMCUPara(CmdID, (short) 0, (short) 0, CmdData));
        try {
            Thread.sleep(100); // communication time
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        Log.i(TAG, String.format("setOdometry result: %d MobileStatus: %d", result, SensorStatus[e_Status.BaseStatus]));
        return result;
    }

    private String setMCUPara(int CmdID, short MotorNo, short Type, float[] CmdData) {
        short[] targetPose;
        String cmdHex = null;
        switch (CmdID) {
            case e_CmdID.ControllerLimit:
                if (MotorNo < 2) {  // e_MotorNo.NeckYaw = 0, // e_MotorNo.NeckPitch = 1;
                    targetPose = new short[]{(short) (MotorNo << 8 | Type), (short) (Math.toDegrees(CmdData[0]) * 10), (short) (Math.toDegrees(CmdData[1]) * 10)};
                } else {   // e_MotorNo.Wheel_L = 2, e_MotorNo.Wheel_R = 3;
                    targetPose = new short[]{(short) (MotorNo << 8 | Type), (short) (CmdData[0] * 1000), (short) (CmdData[1] * 1000)};
                }
                Log.i(TAG, String.format("ControllerLimit:(motor, type, max, min) = (%d, %d, %d, %d)", MotorNo, Type, targetPose[1], targetPose[2]));
                cmdHex = cmdBytesToHex(e_CmdID.ControllerLimit, targetPose);
                break;
            case e_CmdID.ControllerGain:
                targetPose = new short[]{(short) (MotorNo << 8 | Type), (short) CmdData[0], (short) CmdData[1], (short) CmdData[2]};
                Log.i(TAG, String.format("ControllerGain:(motor, type, P, I, D) = (%d, %d, %d, %d, %d)", MotorNo, Type, targetPose[1], targetPose[2], targetPose[3]));
                cmdHex = cmdBytesToHex(e_CmdID.ControllerGain, targetPose);
                break;
            case e_CmdID.SetOdometry:
                // The X, Y, Theta in MCU is int_32, so we have to desperate the data into low(last 16 bits) and high(first 16 bits) part
                short lowShort_X = (short) (CmdData[0] * 1000);
                short highShort_X = (short) ((short) (CmdData[0] * 1000) >> 16);
                short lowShort_Y = (short) (CmdData[1] * 1000);
                short highShort_Y = (short) ((short) (CmdData[1] * 1000) >> 16);
                short lowShort_Theta = (short) (Math.toDegrees(CmdData[2]) * 10);
                short highShort_Theta = (short) ((short) (Math.toDegrees(CmdData[2]) * 10) >> 16);
                targetPose = new short[]{(short) (MotorNo << 8 | Type), lowShort_X, highShort_X, lowShort_Y, highShort_Y, lowShort_Theta, highShort_Theta};
                Log.i(TAG, String.format("SetOdometry:(X, Y, Theta) = (%.3f(m), %.3f(m), %.3f(deg))", CmdData[0], CmdData[1], Math.toDegrees(CmdData[2])));
                cmdHex = cmdBytesToHex(e_CmdID.SetOdometry, targetPose);
                break;
            default:
                break;
        }
        return cmdHex;
    }

    /**
     * @param AvoidanceMode
     * @return
     */
    public int setAvoidanceModeBridge(int AvoidanceMode) {

        return setAvoidanceMode(AvoidanceMode);
    }

    private int setAvoidanceMode(int AvoidanceMode) {

        gAvoidanceMode = (short) AvoidanceMode;
        short[] CmdData = {01, (short) AvoidanceMode};   // AvoidanceMode = 0x01, 0x02
        //short[] CmdData = { (short) ( AvoidanceMode <<8 | 0x10) };   // AvoidanceMode = 0x01, 0x02
        return sendCommand(cmdBytesToHex(e_CmdID.AvoidanceMode, CmdData));
    }


    public int setTaskSpaceVelBridge(float Vel, float Omega, float time){
        return setTaskSpaceVel(Vel, Omega, time);
    }

    private int setTaskSpaceVel(float Vel, float Omega, float time){
        short CmdID = e_CmdID.TaskSpaceVelCtrl;
        short[] targetPose = new short[]{(short) (Vel*1000), (short) (Math.toDegrees(Omega)*10), (short) (time*1000)};
        Log.i(TAG,String.format("setTaskSpaceVel (Vel, Omega, Time) = (%.3f(m/s), %.3f(deg/s), %.3f(s))",Vel, (Math.toDegrees(Omega)), time));
        return sendCommand(cmdBytesToHex(CmdID, targetPose));
    }


    private int requestPeripheralInfo(short SensorType) {   // 0x01: Drop IR , 0x02: IMU, 0x04: Sonar On, 0x08: Sonar Off

        Log.i(TAG, String.format("requestPeripheralInfo( %d)", SensorType));
        return sendCommand(cmdBytesToHex(e_CmdID.RequestPeripheralInfo, new short[]{SensorType}));
    }

    /**
     * turn on back sonar and turn off the rest sonars
     * @param SonarNo
     * @return
     */
    private int setSonarRollingEnable(short SonarNo) {

        int result = sendCommand(cmdBytesToHex(e_CmdID.Vendor, new short[]{05, 01, SonarNo}));
        Log.i(TAG, String.format("setSonarRollingEnable(05, 01, %d)", SonarNo));
        try {
            Thread.sleep(100);  // The sampling rate for the sonar is 60 msec and 20 msec sensor manager update rate, so sleep 100 msec after sending the command.
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        return result;
    }


    public String getVersionNOBridge() throws RemoteException {
        return getVersionNO();
    }

    private String getVersionNO() throws RemoteException {
        return VersionNO;
    }

    /**
     * Reload the map file, map.txt, if the map is re-built (Theoretically, it will be called by QianHao)
     *
     * @param
     * @return
     */
    private String reloadMapFile() {

        return ("Reload Map : " + Integer.toString(NativeReloadMapFile()));
    }

    public int setBaseTurningCoeffBridge(float velocity, float omega) {
        return setBaseTurningCoeff(velocity, omega);
    }
    private int setBaseTurningCoeff(float velocity, float omega) {
        short CmdID = e_CmdID.BaseTurningCoefficient;
        short[] targetPose = new short[]{(short) (velocity*1000), (short) (omega*1000)};

        return sendCommand(cmdBytesToHex(CmdID, targetPose));
    }


    /**
     * The following APIs are defined as the utilities and basic functions
     * For example, checkLocomotionStatus, checkLocomotionBuffer, checkDockingStatus and so on.
     */

    /**
     * Check status of the base while performing locomotion
     *
     * @return  >0 Pass; <0 Fail
     */
    private int checkLocomotionStatus() {
        int status = e_rtn.Initial, count = 0;

        do {
            try {
                Thread.sleep(time_Sleep);
                if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_Lifted;     // All Drop_B60, Drop_L70 and Drop_R70 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_LR70;     // Both Drop_L70 and Drop_R70 are detected.
<<<<<<< HEAD
//            } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 ) {
//                status = e_rtn.FailDropIR_B60;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 ) {
                    status = e_rtn.FailDropIR_R70;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_L70;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_R) > 0) {
                    status = e_rtn.OverCurrent_Wheel_R;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_L) > 0) {
                    status = e_rtn.OverCurrent_Wheel_L;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_R) > 0){
                    status = e_rtn.OverLoad_Wheel_R;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_L) > 0){
                    status = e_rtn.OverLoad_Wheel_L;
                } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_R) > 0) {
                    status = e_rtn.OverTemperature_Wheel_R;
                } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_L) > 0) {
                    status = e_rtn.OverTemperature_Wheel_L;
                } else{
                    status = e_rtn.Pass;
                }
                // To check if the Drop IR sensor triggered is false alarm.
                if ( status == e_rtn.FailDropIR_Lifted || status== e_rtn.FailDropIR_LR70 || status == e_rtn.FailDropIR_R70 || status == e_rtn.FailDropIR_L70 ) {
                    int OldDropIRFlag = SensorStatus[e_Status.DropIRFlag];
                    Thread.sleep(100);  // Since the update rate of drop IR sensors is 50 msec, so delay 100 msec and retrieve the status again for double confirm
                    Log.i(TAG, String.format("checkLocomotionStatus: status = %d, OldDropIRFlag = %d, NewDropIRFlag (100 msec) = %d", status, OldDropIRFlag, SensorStatus[e_Status.DropIRFlag]));
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
            count++;
        } while ((count < timeout_BaseCtrl) && (SensorStatus[e_Status.BaseStatus] & e_Base.Busy)>0 && status>e_rtn.Initial);

        // Check and analyze the status
        if (count == timeout_BaseCtrl) {
            try {
                Stop(e_MotorNo.AllWheel, 0.1f);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
            Log.i(TAG,String.format("Time out BaseStatus: %d, OverCurrent: %d", SensorStatus[e_Status.BaseStatus], SensorStatus[e_Status.CurrentFlag]));
            status = e_rtn.FailTimeout;
        } else if ((SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0) {
            status = e_rtn.Avoidance;
        } else if ((SensorStatus[e_Status.BaseStatus] & e_Base.AntiDrop) > 0) {
            status = e_rtn.AntiDrop;
        }
        Log.i(TAG, String.format("checkLocoMotionStatus : BaseStatus = %d ; return = %d", SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    public int checkNeckStatus() {
        int status = e_rtn.Initial, count = 0;

        do {
            try {
                Thread.sleep(time_Sleep/2);
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
            if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Neck_Pitch) > 0){
                status = e_rtn.OverCurrent_Neck_Pitch;
            } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Neck_Yaw) > 0){
                status = e_rtn.OverCurrent_Neck_Yaw;
            } else if ((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Neck_Pitch) > 0){
                status = e_rtn.OverLoad_Neck_Pitch;
            } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Neck_Yaw) > 0){
                status = e_rtn.OverLoad_Neck_Yaw;
            } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Neck_Pitch) > 0){
                status = e_rtn.OverTemperature_Neck_Pitch;
            } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Neck_Yaw) > 0){
                status = e_rtn.OverTemperature_Neck_Yaw;
            } else{
                status = e_rtn.Pass;
            }
            count++;
        } while ( ((SensorStatus[e_Status.NeckStatus] & e_Neck.YawBusy) | (SensorStatus[e_Status.NeckStatus] & e_Neck.PitchBusy))>0 && count < timeout_NeckCtrl && status >= 0);

        if(count > timeout_NeckCtrl) {
            Log.i(TAG,String.format("Time out NeckStatus: %d, OverCurrent: %d", SensorStatus[e_Status.NeckStatus], SensorStatus[e_Status.CurrentFlag]));
            status = e_rtn.FailTimeout;
        }

        return status;
    }

    /**
     * Check the buffer size in MCU for sending out the position vector to MCU
     *
     * @param statusID
     * @return
     */
    private int checkLocomotionBuffer(int statusID) {
        int bufIndex, status = e_rtn.Initial;
        int count = 0;
        switch(statusID){
            case e_Status.BaseStatus:
                do {
                    try {
                        Thread.sleep(time_Sleep);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                    bufIndex = SensorStatus[e_Status.BaseStatus]>>5 ;  // The 5th~7th bits indicate the index of the buffer in MCU
                    // Check if any obstacle is detected. Note that check AvoidTarget is relative or absolute position!
                    /*if (SensorData[e_Sensor.AvoidTarget_X] != AvoidTargetX || SensorData[e_Sensor.AvoidTarget_Y] != AvoidTargetY) {
                        status = e_rtn.FailObstacle;
                        AvoidTargetX = SensorData[e_Sensor.AvoidTarget_X];
                        AvoidTargetY = SensorData[e_Sensor.AvoidTarget_Y];
                        Log.i(TAG, String.format("AvoidTarget(x, y) = (%3.3f, %3.3f)", AvoidTargetX, AvoidTargetY));
                        break;  // Stop due to detect an obstacle
                    } else {    // w/o obstacle detected
                        status = e_rtn.Pass;
                    }*/
                    status = e_rtn.Pass;
                    Log.i(TAG, String.format("Loco. Status(count, Status, index) = (%d, %d, %d)", count, SensorStatus[e_Status.BaseStatus], bufIndex));
                    count++;
                } while ( (count < timeout_BaseCtrl) && (bufIndex > 5) && (status >= e_rtn.Initial)) ;
                if (count >= timeout_BaseCtrl) {
                    status = e_rtn.FailTimeout;
                }
                break;
            case e_Status.NeckBufferFlag:
                status = e_rtn.Pass;
                do {
                    try {
                        Thread.sleep(time_Sleep);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                    bufIndex = SensorStatus[e_Status.NeckBufferFlag]>>5 ;  // The 5th~7th bits indicate the index of the buffer in MCU
                    Log.i(TAG, String.format("Loco. Status(count, Status, index) = (%d, %d, %d)", count, SensorStatus[e_Status.NeckBufferFlag], bufIndex));
                    count++;
                    if(count >1) status = e_rtn.Wait;
                } while ( (count < timeout_NeckCtrl) && (bufIndex > 4));

                if (count >= timeout_NeckCtrl) {
                    status = e_rtn.FailTimeout;
                }
                break;
            default:
                break;
        }

        return status;
    }

    /**
     * Check the status while docking to the station
     *
     * @param backforth
     * @return
     */
    private int checkDockingStatus(short backforth) {
        short Status = 0, State, OldStatus = 0;
        int SampleCount = 0;
        int timeout_goBackDocking = (int) (180.0f * 1000.0f / time_Sleep);   // timeout = 60 sec
        docking_StatusBusy = true;

        while (true) {
            SampleCount++;
            try {   // Check the process every 100 msec
                Thread.sleep(time_Sleep);

                Status = (short) SensorStatus[e_Status.DockingStatus];
                State = (short) (Status & 0x0F);      // The lower 4 bits are used to record the state machine of the docking process
                if (Status != OldStatus) {
                    OldStatus = Status;
                    Log.i(TAG, String.format("MCU DockgingStatus (Status, State) = %d (Hex), %d", Status, State));
                }

                // Check if State = finish, error, error_B60, Abort
                if (!docking_StatusBusy) {    // If the docking stop is pressed, the status will become false.
                    Log.i(TAG, "docking_StatusBusy is false!");
                    State = e_rtn.FailDocking_Terminate;  // This error code should be modified.
                    break;
                } else if (SampleCount > timeout_goBackDocking) {
                    State = e_rtn.FailDocking_Timeout;
                    break;
                } else if ( (Status & e_Docking.Busy) == 0 ) {
                    if ( State == e_Docking.moveForwardSearchAgain || State == e_Docking.moveForwardALittleBit ) {
                        break;
                    } else if ( State == e_Docking.Finish ) {
                        State = e_rtn.Pass;
                        break;
                    } else if ( State == e_Docking.Error_Timeout ) {
                        State = e_rtn.FailDocking_Error;
                        break;
                    } else if ( State == e_Docking.Abort ) {
                        State = e_rtn.FailDocking_Abort;
                        break;
                    }
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
                State = e_rtn.FailObstacle;
                break;
            }
        }

        Log.i(TAG, String.format("Android DockgingStatus (Status, State) = %d (Hex), %d", Status, State));
        return State;
    }

    public int checkStatus(int statusID){
        int status = e_rtn.Initial, doneIndex, count = 0;
        switch(statusID){
            case e_Status.NeckStatus:
                status = e_rtn.Pass;
                do {
                    try {
                        Thread.sleep(time_Sleep);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                    doneIndex = SensorStatus[e_Status.NeckStatus] & 0x03;  // The 5th~7th bits indicate the index of the buffer in MCU
                    Log.i(TAG, String.format("The action is doing now (count, doneIndex)= (%d, %d)", count, doneIndex));
                    count++;
                    if(count >1) status = e_rtn.Wait;
                } while ( (count < timeout_NeckCtrl) && (doneIndex > 0));

                if (count >= timeout_NeckCtrl) {
                    status = e_rtn.FailTimeout;
                }
                break;
            default:
                break;
        }
        return status;
    }

    private float PosConstraint(float PosY, float PosZ){ // input unit is mm now, just for test

        if(PosY > PosY_Up || PosY < PosY_Down || PosZ > PosZ_Up || PosZ < PosZ_Down){
            return 0;
        }else{
            int count = 0;
            float PosX = (float) (p00 + p10*PosY + p01*PosZ + p20*Math.pow(PosY,2) + p11*PosY*PosZ + p02*Math.pow(PosZ,2) + p21*Math.pow(PosY,2)*PosZ
                    + p12*PosY*Math.pow(PosZ,2) + p03*Math.pow(PosZ,3));

            double A = Math.cos(alpha)*(PosX - Math.sin(alpha) * neck_z)
                    - Math.sin(alpha)*(PosZ - Math.cos(alpha)*neck_z);
            double B = Math.sqrt(Math.pow(A,2) + Math.pow(PosY,2));

            double C = Math.sin(alpha)*(PosX - Math.sin(alpha)*neck_z)
                    + Math.cos(alpha)*(PosZ - Math.cos(alpha)*neck_z);

            double x = (Math.pow((B-neck_x),2) + Math.pow(C,2));

            double y = (Math.pow(panel_x,2) + Math.pow(panel_z,2));

            double mConstrain = Math.abs((x - y)/y);
            mConstrain = 1.0 - mConstrain*1.0;

            do{
                if(mConstrain > 1){
                    PosX--;
                }else{
                    PosX++;
                }
                A = Math.cos(alpha)*(PosX - Math.sin(alpha) * neck_z)
                        - Math.sin(alpha)*(PosZ - Math.cos(alpha)*neck_z);
                B = Math.sqrt(Math.pow(A,2) + Math.pow(PosY,2));

                C = Math.sin(alpha)*(PosX - Math.sin(alpha)*neck_z)
                        + Math.cos(alpha)*(PosZ - Math.cos(alpha)*neck_z);

                x = (Math.pow((B-neck_x),2) + Math.pow(C,2));

                y = (Math.pow(panel_x, 2) + Math.pow(panel_z,2));

                mConstrain = Math.abs((x - y)/y);
                mConstrain = 1.0 - mConstrain*1.0;
                count++;
            }while(mConstrain > 1.05 || mConstrain < 0.95);
            Log.i(TAG, String.format("Constrain = %3.3f, PosX = %3.2f, PosY = %3.2f, PosZ = %3.2f, count = %d", mConstrain, PosX, PosY, PosZ, count));

            return PosX;
        }
    }

    public void enableAntiDropping(byte DropIRNo, boolean mode){
        byte[] iCmdData;

        if (mode) {
            iCmdData = new byte[]{00, 03, 00, 01, 01, DropIRNo, 00, 00};    // 00: Enable the Anti-Dropping mechanism
        } else {
            iCmdData = new byte[]{00, 03, 00, 01, 01, DropIRNo, 01, 00};    // 01: Disable the Drop IR functions
        }

        try {
            directSendBridge(e_CmdID.Vendor, iCmdData.length, iCmdData);
            Thread.sleep(100);
        } catch (RemoteException e) {
            e.printStackTrace();
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        if (mode) { // Enable the anti-dropping mechanism
            Log.i(TAG, String.format("Enable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.Vendor, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]) );
        } else {
            Log.i(TAG, String.format("Disable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.Vendor, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]) );
        }
    }

    private int recoverFromAntiDrop(int status) throws RemoteException {
        float RotateSpeed = 0.75f, turnDir = 1;
        float[] CmdData = {0.2f, 0.2f};
        short Volume = 1, Index = 0, count = 0, timeout_AntiDrop = 48;   // 3.1415/RotateSpeed = 4.2 sec = 42*100. However, due to the acceleration, the time interval is extended to 4.8 sec
        float[] targetPose = new float[]{-BackwardDist, 0, 0};

        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        if ( status==e_rtn.FailDropIR_L70 || status==e_rtn.FailDropIR_LR70 ) {
            turnDir = -1;   // CW
        }   // else ( status== e_rtn.FailDropIR_R70 ) turnDir = 1;

        try {
            Thread.sleep(2000);
            if (sendCommand(MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                sendCommand(relMoveTo(Volume, Index, targetPose, (short) 0));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
            }
            Thread.sleep(1000);

            // To avoid a situation that robot can't move backward
            if((SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0){
                Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                status = e_rtn.FailDropIR_RecoverFail;
            }else{
                // Rotate the base in opposite of DropIR_L/R70 until L/R45 are not triggered or timeout (about 180 degrees).
                ctrlBaseVel(0, turnDir*RotateSpeed, 1);               //
                while( ((SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 || (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 ) && count<timeout_AntiDrop){
                    count++;
                    Thread.sleep(100);
                }
                Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                if (sendCommand(MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                    sendCommand(relMoveTo(Volume, Index, new float[] {0, 0, (float) (turnDir*Math.toRadians(RotateAngle))}, (short) 0));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
                }
            }

        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        Log.i(TAG,String.format("Recover from FailDropIR: %d", status));

        CmdData = new float[]{0.5f, 0.5f};
        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        return status;
    }

    private void clearNeckProtectionFlag(){
        int CmdSize = 10;
        int CmdID = e_CmdID.Vendor;
        for(int i = 0; i < 3; i++){
            byte[] CmdData = {0, 3, 0, 1, 2, (byte)i, 3, 0, 0, 0};
            try {
                directSendBridge(CmdID, CmdSize, CmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
        Log.i(TAG,String.format("Clear all neck protection flag"));
    }

    private void clearWheelProtectionFlag(){
        int CmdSize = 10;
        int CmdID = e_CmdID.Vendor;
        for(int i = 0; i < 3; i++){
            byte[] CmdData = {0, 3, 0, 1, 2, (byte)i, 12, 0, 0, 0};
            try {
                directSendBridge(CmdID, CmdSize, CmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
        Log.i(TAG,String.format("Clear all wheel protection flag"));
    }

    /**
     * Bound the input value in the upper limit Upper and the lower limit Lower
     *
     * @param x
     * @param Upper
     * @param Lower
     * @return
     */
    private float Bound(float x, float Upper, float Lower) {
        if ( x>Upper) {
            return(Upper);
        } else if ( x<Lower ) {
            return Lower;
        } else {
            return x;
        }
    }

    private float Donut(float x, float Min, float Max) {
        if ( x>Max ) {
            return Max;
        }  else if ( x<Min && x>0) {
            return Min;
        } else if ( x<0 && x>-Min) {
            return -Min;
        }  else if ( x<=-Max ) {
            return -Max;
        } else {    // ( x<=Upper && x>=Lower) || ( x<=-Lower && x>=-Upper) || x==0
            return x;
        }
    }

    private float[] determineNeck(int indexAngle, int yawAngle, float oldYawAngle, int pitchAngle, float oldPitchAngle){
        float [] Angle = new float[] {0,0};
        Angle[0] = oldYawAngle;
        Angle[1] = oldPitchAngle;
        if ((indexAngle & 0x00000001) == 1) {
            Angle[0] = yawAngle;
        } else {
            Angle[0] += yawAngle ;
        }
        if (((indexAngle >> 1) & 0x00000001) == 1) {
            Angle[1] = pitchAngle;
        } else {
            Angle[1] += pitchAngle;
        }
        Log.i(TAG, String.format("AbsOrRel: yawAngle = %3.3f, pitchAngle = %3.3f", Angle[0], Angle[1]));
        return Angle;
    }

    private float[] determineBase(int indexAngle, int BaseX, float oldBaseX, int BaseY, float oldBaseY,int BaseTheta, float oldBaseTheta){
        float [] Angle = new float[] {0,0,0};
        Angle[0] = oldBaseX;
        Angle[1] = oldBaseY;
        Angle[2] = oldBaseTheta;
        if(indexAngle == 1){
            Angle[0] = BaseX-Angle[0];
            Angle[1] = BaseY-Angle[1];
            Angle[2] = BaseTheta-Angle[2];
        }else{
            Angle[0] = BaseX;
            Angle[1] = BaseY;
            Angle[2] = BaseTheta;
        }
        Log.i(TAG, String.format("BaseAbsOrRel: BaseX = %3.3f, BaseY = %3.3f, BaseTheta = %3.3f", Angle[0], Angle[1], Angle[2]));
        return Angle;
    }

    public float [] collectData(float yawAngle, float pitchAngle, float time){
        float [] A = new float[]{0, 0, 0};
        A[0] = yawAngle;
        A[1] = pitchAngle;
        A[2] = time;
        return A;
    }

    final private static char[] hexArray = "0123456789ABCDEF".toCharArray();

    private String cmdBytesToHex(short CmdID, short [] CmdData) {
        byte[] bytes = new byte[1 + 1 + CmdData.length*2];
        bytes[0] = (byte) CmdID;
        bytes[1] = (byte) (CmdData.length*2);
        for (int i = 0; i<CmdData.length; i++) {
            bytes[2 + i*2] = (byte) (CmdData[i]);
            bytes[3 + i*2] = (byte) (CmdData[i]>>8);
        }

        char[] hexChars = new char[bytes.length * 2];   // CmdID, CmdSize, CmdData
        for ( int j = 0; j < bytes.length; j++ ) {
            int v = bytes[j] & 0xFF;
            hexChars[j * 2] = hexArray[v >>> 4];
            hexChars[j * 2 + 1] = hexArray[v & 0x0F];
        }
        return new String(hexChars);
    }

    private String bytesToHex(byte[] bytes) {
        char[] hexChars = new char[bytes.length * 2];
        for ( int j = 0; j < bytes.length; j++ ) {
            int v = bytes[j] & 0xFF;
            hexChars[j * 2] = hexArray[v >>> 4];
            hexChars[j * 2 + 1] = hexArray[v & 0x0F];
        }
        return new String(hexChars);
    }

    private byte[] CheckSum(String CommandPacket) {
        int Value = 0;
        for(int i = 0; i < CommandPacket.length(); i+=2)
            Value ^= hexStringToByteArray(CommandPacket.substring(i, i+2))[0];
        return ByteBuffer.allocate(4).putInt(Value).array();
    }

    private byte[] hexStringToByteArray(String s) {
        int len = s.length();
        byte[] data = new byte[len / 2];
        for (int i = 0; i < len; i += 2) {
            data[i / 2] = (byte) ((Character.digit(s.charAt(i), 16) << 4)
                    + Character.digit(s.charAt(i+1), 16));
        }
        return data;
    }

    /**
     * aa55 + LengthByte + (CmdID + CmdSize + CmdData) + CheckSum, where CheckSum = bytesToHex( XOR(textCommandPacket) ).substring(6, 8)
     *
     * @param CmdPacket
     * @return e_rtn
     */
    private int sendCommand(String CmdPacket) {
        Log.d(TAG, "--sendCommand()--> " + CmdPacket);
        String LengthByte = bytesToHex( (ByteBuffer.allocate(4).putInt(CmdPacket.length()/2).array()) ).substring(6, 8);    // Only take the last two byte, that is, 0xFFFFFFFF -> 0xFF
        String textCommandPacket = LengthByte + CmdPacket;
        String sendCommandPacket = "aa55" + textCommandPacket + bytesToHex( CheckSum(textCommandPacket) ).substring(6, 8);
        try {
            Log.d(TAG, "--sendCommand()--> Success: " + sendCommandPacket);
            motionAPIRobotControlManager.writeCommand(hexStringToByteArray(sendCommandPacket));
            return e_rtn.Pass;
        } catch(Exception e) {
            Log.d(TAG, "--sendCommand()--> failed: " + sendCommandPacket);
            return e_rtn.FailSendCmdData;
        }
    }

    /**
     * The following APIs are about getting data from MCU or SensorManager and display
     * For example, getSensorData, getSensorStatus, getFirmwareStatus, setSensorStatus, updateSensorData and so on.
     */

    public float[] getSensorData() {
        return SensorData;
    }

    public int[] getSensorStatus() {
        return SensorStatus;
    }

    public int[] getFirmwareStatus() {
        return FirmwareInfo;
    }

    public void setSensorStatus(int[] mSensorStatus, int[] mFirmwareInfo) {
        SensorStatus = mSensorStatus;
        FirmwareInfo = mFirmwareInfo;
    }

    public void updateSensorData(int[] mSensorStatus, float[] mSensorData, int[] mfirmwareInfo) {
        SensorStatus = mSensorStatus;
        SensorData = mSensorData;
        FirmwareInfo = mfirmwareInfo;
    }

    public void setRobotControlManager(RobotControlManager robotControlManager) {
        motionAPIRobotControlManager = robotControlManager;
    }

    public void setSensorManager(SensorManager mSensorManager) {
        motionAPISensorManager = mSensorManager;
    }

    @Override
    public void onSensorChanged(SensorEvent event) {

        if (event.sensor.getType() == e_SensorManager.TYPE_CAPACITY) {
//            Log.i(TAG, String.format("Cap touch: %d", (int)event.values[0]));
        } else if (event.sensor.getType() == e_SensorManager.TYPE_DROP_LASER) {
            SensorData[e_Sensor.DropIR_Dist_B60] = event.values[0];    // The original unit is meter.
            SensorData[e_Sensor.DropIR_Dist_R70] = event.values[1];
            SensorData[e_Sensor.DropIR_Dist_R45] = event.values[2];
            SensorData[e_Sensor.DropIR_Dist_L70] = event.values[3];
            SensorData[e_Sensor.DropIR_Dist_L45] = event.values[4];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_SONAR) {
            SensorData[e_Sensor.Sonar_FC] = event.values[5];    // The original unit is meter.
            SensorData[e_Sensor.Sonar_FL] = event.values[4];
            SensorData[e_Sensor.Sonar_FR] = event.values[3];
            SensorData[e_Sensor.Sonar_Rear] = event.values[2];
            SensorData[e_Sensor.Sonar_Left] = event.values[1];
            SensorData[e_Sensor.Sonar_Right] = event.values[0];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_WHEEL_ENCODER) {
            SensorData[e_Sensor.LeftWheelEnc] = event.values[0];
            SensorData[e_Sensor.RightWheelEnc] = event.values[1];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_NECK_ENCODER) {
            SensorData[e_Sensor.NeckYawEnc] = event.values[0];
            SensorData[e_Sensor.NeckPitchEnc] = event.values[1];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_ODOMETRY) {
            SensorData[e_Sensor.Odometry_X] = event.values[0];
            SensorData[e_Sensor.Odometry_Y] = event.values[1];
            SensorData[e_Sensor.Odometry_Theta] = event.values[2];
//            LogCount++;
//            if ( LogCount>=5 ) {
//                LogCount = 0;
//                Log.d(TAG, String.format("Odo(%.3f, %.3f, %.3f)", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], SensorData[e_Sensor.Odometry_Theta]));
//            }
        } else if (event.sensor.getType() == e_SensorManager.TYPE_AVOID_TARGET) {
            SensorData[e_Sensor.AvoidTarget_X] = event.values[0];
            SensorData[e_Sensor.AvoidTarget_Y] = event.values[1];
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }

    // Initialize Sensor Manager
    public void initSensorManager() {

        mCap = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_CAPACITY);
        mDropIR = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_DROP_LASER);
        mSonar = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_SONAR);
        mOdometry = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_ODOMETRY);
        mNeckEncoder = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_NECK_ENCODER);
        mWheelEncoder = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_WHEEL_ENCODER);
        mAvoidTarget = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_AVOID_TARGET);
    }

    // Register Sensor Manager
    public void sensorManagerRegister() {

        motionAPISensorManager.registerListener(this, mCap, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mSonar, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mDropIR, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mOdometry, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mNeckEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mWheelEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mAvoidTarget, SensorManager.SENSOR_DELAY_FASTEST);
    }

    public int[] sensorParser(byte[] mBuffer) {

        byte[] arr;
        int[] mSensorStatus = new int [receivedSensorDataSize];
        for (int i = 0; i<dataLength.length ; i++) {
            if (dataLength[i] == 1) {
                arr = new byte[] {0, 0, 0, mBuffer[index[i]]};
            } else if (dataLength[i] == 2) {
                arr = new byte[] {0, 0, mBuffer[index[i]+1], mBuffer[index[i]]};
            } else if (dataLength[i] == 4) {
                arr = new byte[] {mBuffer[index[i]+3], mBuffer[index[i]+2], mBuffer[index[i]+1], mBuffer[index[i]]};
            } else {
                break;
            }
            ByteBuffer wrapped = ByteBuffer.wrap(arr);
            mSensorStatus[i] = wrapped.getInt();
        }
        return mSensorStatus;
    }

    public int[] getFirmwareInfo(byte[] mBuffer){
        int index = 3, size = 0, count = 0; // first ID
        byte arr[];
        while((index < mBuffer.length-1)){
            switch(mBuffer[index]){
                case FirmwareNo:
                    size = 4;
                    count = 0;
                    arr = new byte[]{mBuffer[index+size-2], mBuffer[index+size-1], mBuffer[index+size], mBuffer[index+size+1]};
                    for(int i = 0; i<arr.length; i++){
                        mFirmwareInfo[count+i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerLimit:
                    size = 6;
                    count = 4;
                    arr = new byte[]{mBuffer[index+size-4], mBuffer[index+size-3], mBuffer[index+size-2], mBuffer[index+size-1], mBuffer[index+size], mBuffer[index+size+1]};
                    for(int i = 0; i<arr.length; i++){
                        mFirmwareInfo[count+i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerOffset:
                    size = 4;
                    count = 10;
                    arr = new byte[]{mBuffer[index+size-2], mBuffer[index+size-1], mBuffer[index+size], mBuffer[index+size+1]};
                    for(int i = 0; i<arr.length; i++){
                        mFirmwareInfo[count+i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerPID:
                    size = 8;
                    count = 14;
                    arr = new byte[]{mBuffer[index+size-6], mBuffer[index+size-5], mBuffer[index+size-4], mBuffer[index+size-3], mBuffer[index+size-2], mBuffer[index+size-1], mBuffer[index+size], mBuffer[index+size+1]};
                    for(int i = 0; i<arr.length; i++){
                        mFirmwareInfo[count+i] = arr[i];
                    }
                    index = index + size + 2;
                    break;
                default:
                    size = (mBuffer[index+1]&0x000000FF);
//                    size = mBuffer[index+1];
                    index = index + size + 2;
                    if(index < 0)
//                        Log.i(TAG,String.format("mBuffer.size: %x",size));
                        index = mBuffer.length;
                    break;
            }
        }
        return mFirmwareInfo;
    }

    public String convertStatusMsg(int[] mSensorStatus, float[] mSensorData, int[] mFirmwareInfo){
        // convert into degree and meter
        return (String.format(" TimeStamp: %.3f(sec)\n" +
                        " OverCurrent: %d, Drop: %d, OverTemp: %d, Neck: %d, Mobile: %d, Power: %d, Docking: %d, Buffer: %d, EVB: %d\n" +
                        " LeftWheel: %3.3f(deg), RightWheel: %3.3f(deg), NeckYaw: %3.3f(deg), NeckPitch: %3.3f(deg)\n" +
                        " Task.x: %3.3f(m), Task.y: %3.3f(m), Task.theta: %3.3f(deg)\n" +
                        " AvoidTarget.x: %3.3f(m), AvoidTarget.y: %3.3f(m)\n" +
                        "Sonar_FL: %3.2f(m), Sonar_FC: %3.2f(m), Sonar_FR: %3.2f(m), Sonar_Left: %3.2f(m), Sonar_Right: %3.2f(m)\n"+
                        "FW.No: %d.%d.%d.%d, Limit: %d.%d.%d.%d.%d.%d, Offset: %d.%d.%d.%d, PID: %d.%d.%d.%d.%d.%d.%d.%d",
                (float) mSensorStatus[e_Status.TimeStamp]/1000,
                mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.BatteryStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.NeckBufferFlag], mSensorStatus[e_Status.ExceedVelBound],
                Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckPitchEnc]),
                mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                mSensorData[e_Sensor.AvoidTarget_X], mSensorData[e_Sensor.AvoidTarget_Y],
                mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right],
                mFirmwareInfo[e_MCUIndex.Firmware0], mFirmwareInfo[e_MCUIndex.Firmware1], mFirmwareInfo[e_MCUIndex.Firmware2], mFirmwareInfo[e_MCUIndex.Firmware3], mFirmwareInfo[e_MCUIndex.Limit0], mFirmwareInfo[e_MCUIndex.Limit1], mFirmwareInfo[e_MCUIndex.Limit2], mFirmwareInfo[e_MCUIndex.Limit3], mFirmwareInfo[e_MCUIndex.Limit4], mFirmwareInfo[e_MCUIndex.Limit5], mFirmwareInfo[e_MCUIndex.Offset0], mFirmwareInfo[e_MCUIndex.Offset1], mFirmwareInfo[e_MCUIndex.Offset2], mFirmwareInfo[e_MCUIndex.Offset3], mFirmwareInfo[e_MCUIndex.PID0], mFirmwareInfo[e_MCUIndex.PID1], mFirmwareInfo[e_MCUIndex.PID2], mFirmwareInfo[e_MCUIndex.PID3],
                mFirmwareInfo[e_MCUIndex.PID4], mFirmwareInfo[e_MCUIndex.PID5], mFirmwareInfo[e_MCUIndex.PID6], mFirmwareInfo[e_MCUIndex.PID7]));
    }

    /**
     * Request Battery Information
     *
     */
    public void requestBatteryInfo(String acOrUSB, boolean ACFlag, int voltage) throws RemoteException {

        boolean isRequestVoltage;

        if (acOrUSB == "AC" && ACFlag == true) voltage = 19000; //adapter

        if(Math.abs(voltage - preVoltage) >= BatteryThreshold){ //Thershold = 100mV
            isRequestVoltage = true;
            preVoltage = voltage;
        }
        else isRequestVoltage = false;

        if(isRequestVoltage)
        {
            Log.i(TAG, String.format("Battery status: %s %b", acOrUSB, ACFlag));
            Log.i(TAG, String.format("Battery voltage = %d mV", voltage));

            byte ac_flag;
            if(ACFlag) ac_flag = 0x01; else ac_flag = 0x00;
            byte type = 0x00;
            int voltageLow = voltage&0xff; //low byte
            int voltageHigh = voltage>>8; //high byte

            byte[] CmdData;
            CmdData = new byte[]{ac_flag, type, (byte)voltageLow, (byte)voltageHigh};
            try {
                directSendBridge(e_CmdID.RequestBatteryInfo, CmdData.length, CmdData);
            } catch (RemoteException e) {
                e.printStackTrace();
            }
        }
    }
}
