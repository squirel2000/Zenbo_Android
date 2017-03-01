package com.asus.robot.motionservice.control;

import android.content.Intent;
import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.net.Uri;
import android.os.Environment;
import android.os.RemoteException;
import android.util.Log;
import android.Manifest;
import android.view.ViewDebug;

import com.asus.android.robot.RobotControlManager;
import com.asus.control.R;
import com.asus.robot.motionservice.control.Class.Path2D;
import com.asus.robot.motionservice.control.Class.Pose2D;
import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Class.RobotStatus;
import com.asus.robot.motionservice.control.Class.SensorInfo;
import com.asus.robot.motionservice.control.Class.SessionID;
import com.asus.robot.motionservice.control.Class.SubmapID;
import com.asus.robot.motionservice.control.Class.cvPose3D;
import com.asus.robot.motionservice.control.Constant.e_AvoidMode;
import com.asus.robot.motionservice.control.Constant.e_Base;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_Docking;
import com.asus.robot.motionservice.control.Constant.e_Encoder;
import com.asus.robot.motionservice.control.Constant.e_MCUIndex;
import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.Constant.e_Neck;
import com.asus.robot.motionservice.control.Constant.e_SafetyManager;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_SensorManager;
import com.asus.robot.motionservice.control.Constant.e_SetPara;
import com.asus.robot.motionservice.control.Constant.e_Sonar;
import com.asus.robot.motionservice.control.Constant.e_SpecificAction;
import com.asus.robot.motionservice.control.Constant.e_Status;
import com.asus.robot.motionservice.control.Constant.e_rtn;
import com.asus.robot.motionservice.control.Constant.e_MCUPara;
import com.asus.robot.motionservice.control.Constant.e_DropIR;
import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Timer;
import java.util.TimerTask;
import java.util.concurrent.ThreadFactory;
import java.util.List;
import java.util.concurrent.locks.ReadWriteLock;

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
    private final static String TAG_CV = "MotionAPI_CV";

    static {
        System.loadLibrary("Asusdriver");
//        System.loadLibrary("jni_zenbocv");
//        System.loadLibrary("zenbocv");
        Log.i(TAG, "Finish load Library......");
    }

    // Motion control for the neck joint and the wheel base
    private native int NativeReloadMapFile();                         // Initialization: Load the specific-action file
    private native int[] NativeGoFromAToB(int initPose[], int targetPose[], String FilePath);

    // for sendBroadcast(intent); 
    private Context context;

    public Context getContext() {
        return this.context;
    }
   
    public void setContext(Context context) {
        this.context = context;
        this.mSpecificAction.setContext(context);
        // this.mParameterXML.setContext(context);
        this.mAstarPathPlanning.setContext(context);
    }

    public Object syncObject = new Object();

    SensorInfo mSensorInfo = new SensorInfo();
    SafetyManager mSafetyManager = new SafetyManager();
    SpecificAction mSpecificAction = new SpecificAction();
    TrajectoryPlanning mTrajectoryPlanning = new TrajectoryPlanning();
    // ParameterXML mParameterXML = new ParameterXML();
    AstarPathPlanning mAstarPathPlanning = new AstarPathPlanning();
    RobotStatus mRobotStatus = new RobotStatus();
    MotionUtil mMotionUtil = new MotionUtil();
    TrackFollowUser mTrackFollowUser = new TrackFollowUser();
    public RobotControlManager motionAPIRobotControlManager;
    public SensorManager motionAPISensorManager;

    //Timer for CtrlBaseVel
    Timer timerCtrlBaseVel = new Timer(true);
    private long samplingRateTimer = 100;

    private int stopFlag = 0, CanStopFlag = 0;
    private boolean CanStopWait = false;
    private static float[] JointAngle = {0, 0};   // e_Encoder
    private final static String VersionNO = "Version Number:1.1.6.1";
    public final static int BUMP_MSG = 1;
    public final static int BUMP_SENSOR = 2;
    public static final int sampleTime = 100;   // Sampling Time for the sensor updated rate : 20 msec

    private static final int FailMap = -4452, ResetStartPoint = 123456789, EndPointOutOfMap = 135792468, ResetEndPoint = -123456789, StartPointOutOfMap = -135792468;


    /**
     * Parse data packet recevied from MCU. Note that "aa55"
     * TimeStamp, DropIRFlag, SonarFlag, currentFlag, TempFlag, NeckStatus, BaseStatus, BatteryStatus
     * LeftWheelEnc, RightWheelEnc, NeckYawEnc, NeckPitchEnc,
     */
    private short[] index =         {5,     9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
    private short[] dataLength =    {4,     1,  1,  1,  1,  1,  1,  1,  1,  1,  1};

    // Mobile base remote control
    public static float VelYaw = 0, VelPitch = 0, vx = 0, wz = 0;
    public final static int Release = -1, Stop = 0, Forward = 1, Backward = 2, TurnLeft = 3, TurnRight = 4;
    private static boolean RemoteControlFrontSafety = true;
    private static boolean RemoteControlRearSafety = true;
    private static boolean RecoverBumpingFinish = true;
    private static int RemoteSpecialCaseResult = e_rtn.Pass;

    // Request feedback sensor RAW data type
    static final int receivedSensorDataSize = 50;
    public int[] SensorStatus = new int[receivedSensorDataSize];
    public int[] FirmwareInfo = new int[receivedSensorDataSize];
    public int[] mFirmwareInfo = new int[receivedSensorDataSize];
    public float[] SensorData = new float[receivedSensorDataSize];
    public final static int FirmwareNo = 0x11, DropIRtype = 0x12, ControllerLimit = 0x13, ControllerOffset = 0x14, ControllerPID = 0x15;

    // Head task space parameters
    private float p00 = 1644, p10 = 0, p01 = -24.88f, p20 = 0.01181f, p11 = 0, p02 = 0.1341f, p21 = (float) (-8.121 * Math.pow(10, -5)), p12 = 0, p03 = (float) (-2.41 * Math.pow(10, -4));
    public static final float alpha = (float) (-17.5 * (Math.PI) / 180.0);
    public static final float panel_x = 87, panel_z = 71.04f, neck_x = 46, neck_z = 136.43f, PosY_Up = 111.40f, PosY_Down = -111.40f, PosZ_Up = 255.7f, PosZ_Down = 190.05f;


	
    // Global value for changing the avoidance mode by int AvoidMode = (gAvoidMode ? e_AvoidMode.Normal : e_AvoidMode.ByPass);        // Turn on the avoidance and anti-dropping mechanisms as default
    private final static int gAvoidMode = (int) e_AvoidMode.Normal;		// Only for remoteCtrlBase, basePosCtrl. For 12/21 demo, this value is set as ByPass as default; For product, this should be Normal.
    private static short gAvoidanceMode = e_AvoidMode.Normal;	// Only for relMoveTo, goFromAToB
    private final static float gridWidth = 0.05f;          		// The width of each grid in the SLAM map (50 mm)
    private final static int time_Sleep = 100;          		// Thread.sleep(time_sleep) = 100 msec
    //    private final static int timeout_BaseCtrl = 600;    // cycles  = 200*100 msec = 20 sec
    private final static int timeout_NeckCtrl = 400;
    private final static int MCU_unit_M = 1000, MCU_unit_Deg = 10;
    private static boolean docking_StatusBusy = true;
    private static int LogCount;
    // Specific Action
    private float TempoGain = 1;
    private float SP_stoptime = 1.0f;
    // absMoveTo
    private float DummyOdometryX = 0, DummyOdometryY = 0, DummyOdometryTheta = 0;

    // DropIR recover
    private final static float BackwardDist = 0.095f, RotateAngle = 10;

    // public void initParameter(){
    //     mParameterXML.getMotionParameter();
    // }

    // Data science
    public int DataScienceDetectionStatus = e_BumpingStatus.Nothing;
	
    //requestBatteryInfo
    private int preVoltage = 0;
    static final int BatteryThreshold = 100; //100mV

    // foFromAToB debug flag
    private boolean LogOdometryOn = false;
    private long timeStamp_Debug = 0;
    public int map_session = 0;
    public int map_submap = 0;
    public int OldExecutedIndex = 0;

    // RobotAvoidanceManager
    public boolean cvRequest = false;
    private float[] cvObstacle = {1.0f, 1.0f, 1.0f, 0.0f, 0.0f};

    /**
     *  Basic functions, including remoteCtrlNeck and remoteCtrlBase
     */

    private final static float RemoteCtrlBaseStopTime = 0.5f;     // The default stop time is set as 0.5 sec. Assume that most of time the speed is less than 0.25 sec while the STOP button is pressed.
    /**
     * Stop the motor absolutely according to the MotorNo
     *
     * @param motorNo defined in "e_MotorNo"
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    public int  StopBridge(int motorNo, float stopTime) throws RemoteException {
        return  Stop(motorNo, stopTime);
    }

    private int Stop(int motorNo, float stopTime) throws RemoteException {
        int result = e_rtn.Initial;
        Log.i(TAG, String.format("Stop(motorNo, stopTime) = (%d, %.3f)", motorNo, stopTime));

        switch (motorNo) {
            case e_MotorNo.ReleaseNeck:
                clearProtection(true, false);
                result = sendCommand(cmdBytesToHex(e_CmdID.Vendor, new short[]{ 9<<8 | 2}));    // Release neck joints : 0x25, 2, 9 (Byte)
                mRobotStatus.setNeckJointSPD(new float[] {0, 0});
                break;
            case e_MotorNo.ReleaseBase:
                vx = wz = 0;
                clearProtection(false, true);
                result = sendCommand(cmdBytesToHex(e_CmdID.Vendor, new short[]{ 9<<8 | 1}));    // Release base joints : 0x25, 1, 9
                mRobotStatus.setBaseJointSPD(new float[] {0, 0});
                break;
            case e_MotorNo.All:     // For simplicity, switch the order of AllNeck and AllWheel, and take off the "break;". By doing this way, AllNeck case will be executed.
                vx = wz = 0;        // The case of e_MotorNo.AllWheel
                result = setTaskSpaceVel(0, 0, stopTime, 1);        // mRobotStatus.setBaseJointSPD(new float[] {0, 0});
            case e_MotorNo.AllNeck:
                clearProtection(true, false);
                result = sendCommand(cmdBytesToHex(e_CmdID.NeckVelCtrl, new short[]{0, 0, (short) (stopTime * 1000), (short) (stopTime * 1000)} ));
                VelYaw = VelPitch = 0;
                stopFlag = 1;
                try {   // Update the current position for the neck joints
                    Thread.sleep((short) (stopTime * 1000));
                    JointAngle = new float[]{SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc]};
                    mRobotStatus.setNeckJointPose(JointAngle);
                    mRobotStatus.setNeckJointSPD(new float[] {0, 0});
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
                break;
            case e_MotorNo.AllWheel:
                vx = wz = 0;
                clearProtection(false, true);
                result = setTaskSpaceVel(0, 0, stopTime, 1);        // mRobotStatus.setBaseJointSPD(new float[] {0, 0});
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
        return remoteCtrlBaseBridge(dir, gAvoidMode);
    }
    public int remoteCtrlBaseBridge(int dir, int AvoidMode) throws RemoteException {
        return remoteCtrlBase(dir, AvoidMode); //SafetyManager
    }

    public int remoteCtrlBase(int dir, int AvoidMode) { //Add SafetyManager for remoteControl
        float stepVX = 0.025f, stepWZ = 0.314f;
        float maxWZ = RobotSpec.Vmax/RobotSpec.WHEELBASEBy2_m;   // maxWZ = maxVX/WHEELBASEBy2_m = 0.5/0.10735 = 4.65766185
        float accTime = 0.2f;  // add the choice of the time, if want to use default, fill 200.

        switch (dir) {
            case Forward:       // Speed up
                if (vx < RobotSpec.Vmax)    // max. velocity = 400 mm/sec
                    vx += stepVX;
                wz = 0;
                break;
            case Backward:     // Slow down
                if (vx > -(0.4*RobotSpec.Vmax))    // The backward speed is limited by -0.2 m/sec because of the safety distance for Drop IR B60.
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

                RemoteControlFrontSafety = true;
                RemoteControlRearSafety = true;
                clearProtection(true, true);    // All motors at neck and base are cleaned.
                break;
        }

        return checkRemoteControlSafety(vx, wz, accTime, dir, AvoidMode);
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

        // Stop if the angle in yaw or pitch is out of the mechanical limitation. Note that due to control accuracy, 0.5 degree is added
        if ((SensorData[e_Sensor.NeckYawEnc] >= (RobotSpec.maxYawAngle-Math.toRadians(0.5f)) && mYawVel > 0) || (SensorData[e_Sensor.NeckYawEnc] <= (RobotSpec.minYawAngle+Math.toRadians(0.5f)) && mYawVel < 0)) {
            VelYaw = 0;     // if ( YawAngle>= RobotSpec.maxYawAngle ) but mYawVel <0, the neck should be rotated
            Log.i(TAG, String.format("Unreasonable: mYawVel(%.3f), VelYaw(%.3f), NeckYawEnc(%.3f), maxYawAngle(%.3f)", mYawVel, VelYaw, SensorData[e_Sensor.NeckYawEnc], RobotSpec.maxYawAngle));
        } else
            VelYaw = mMotionUtil.Bound(mYawVel, -RobotSpec.maxYawVel, RobotSpec.maxYawVel);

        if ((SensorData[e_Sensor.NeckPitchEnc] >= (RobotSpec.maxPitchAngle-Math.toRadians(0.5f)) && mPitchVel > 0) || (SensorData[e_Sensor.NeckPitchEnc] <= (RobotSpec.minPitchAngle+Math.toRadians(0.5f)) && mPitchVel < 0)) {
            VelPitch = 0;
            Log.i(TAG, String.format("Unreasonable: mPitchVel(%.3f), VelPitch(%.3f), NeckPitchEnc(%.3f), maxPitchAngle(%.3f)", mPitchVel, VelPitch, SensorData[e_Sensor.NeckPitchEnc], RobotSpec.maxPitchAngle));
        } else
            VelPitch = mMotionUtil.Bound(mPitchVel, -RobotSpec.maxPitchVel, RobotSpec.maxPitchVel);


        Log.i(TAG, String.format("(mYawVel, mPitchVel) = (%.3f, %.3f) ; (VelYaw, VelPitch) = (%.3f, %.3f); Enc = (%.3f, %.3f), Time = (%.3f, %.3f)", mYawVel, mPitchVel, VelYaw, VelPitch, SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc], mYawTime, mPitchTime));

        // CMD_Yaw_Velocity, CMD_Pitch_Velocity, CMD_Yaw_Time and CMD_Pitch_Time (0.1 deg/sec , msec)
        short[] CmdData = {(short) (Math.toDegrees(VelYaw) * 10), (short) (Math.toDegrees(VelPitch) * 10), (short) (mYawTime * 1000), (short) (mPitchTime * 1000)};
        Log.i(TAG, String.format("(VelYaw, VelPitch, YawTime, PitchTime) = %d, %d, %d, %d (0.1deg/sec, msec)", CmdData[0], CmdData[1], CmdData[2], CmdData[3]));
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
    
        return ctrlBaseVelBridge(vx, wz, accTime, gAvoidMode);
    }
    public int ctrlBaseVelBridge(float vx, float wz, float accTime, int AvoidMode) {

        return ctrlBaseVel(vx, wz, accTime, AvoidMode);
    }


    public int ctrlBaseVel(float vx, float wz, float accTime, int AvoidMode) {      // { m/sec, rad/s }

        if (Math.abs(vx)>RobotSpec.Vmax)                 vx = Math.signum(vx)*RobotSpec.Vmax;
        if (Math.abs(wz)>RobotSpec.Vmax/RobotSpec.WHEELBASEBy2_m)  wz = Math.signum(wz)*RobotSpec.Vmax/RobotSpec.WHEELBASEBy2_m;

        if (vx != 0 || wz != 0) timerCtrlBaseVel.schedule(new CtrlBaseVelTimerTask(), 0, samplingRateTimer); //start to control
        else if (vx == 0 && wz == 0){
            RemoteControlFrontSafety = true;
            RemoteControlRearSafety = true;

            // kill timerCtrlBaseVel
            if (timerCtrlBaseVel != null) {
                timerCtrlBaseVel.cancel();
                timerCtrlBaseVel = null;
            }
        }

        Log.i(TAG, String.format("ctrlBaseVel = (%.3f, %.3f)", vx, wz));

        return checkRemoteControlSafety(vx, wz, accTime, 100, AvoidMode); // dir = 100 for ctrlBaseVel
    }

    //Timer task for CtrlBaseVel to check safety manager
    private class CtrlBaseVelTimerTask extends TimerTask {
        public void run() {
            new Thread(new Runnable() {
                @Override
                public void run() {
                    checkRemoteControlSafety(vx, wz, accTime, 100, AvoidMode); // dir = 100 for ctrlBaseVel
                }
            }).start();
        }
    }


    /**
     * Moderate functions,
     * Neck joint/task space; Base task space
     */
    public int ctrlNeckJointBridge(float yawAngle, float yawTime, float pitchAngle, float pitchTime) {

        Log.i(TAG,String.format("Neck before action(%.3f, %.3f)",Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc])));
        Log.i(TAG, String.format("ctrlNeckJoint(yaw, yawTime, pitch, pitchTime) = (%3.3f, %3.3f, %3.3f, %3.3f)", Math.toDegrees(yawAngle), yawTime, Math.toDegrees(pitchAngle), pitchTime));
        long startTimeStamp1 = System.currentTimeMillis();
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
    public int relMoveToBridge(float relX, float relY, float relTheta, int AvoidMode) throws RemoteException {
        Log.i(TAG, String.format("relMoveToBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        int result = e_rtn.Initial;
        short Volume = 1, Index = 0;
        // RobotAvoidanceManager, enable vision-based obstacle detection
        if(AvoidMode > e_AvoidMode.ByPass)  cvRequest = true;
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        // block the command which is overflow or the command value is in mcu tolerance
        result = blockNonsenseCommand(relX, relY, relTheta);
        if (result > e_rtn.Initial){
            float[] targetPose = {relX, relY, relTheta};

            if (sendCommand(MoveToSize(Volume)) > 0) {
                if (sendCommand(relMoveTo(Volume, Index, targetPose, (short)AvoidMode)) > 0) {
                    result = checkLocomotionStatus();
                    if (result == e_rtn.FailObstacle) {
                        // Not declare yet
                    }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70
                            || result == e_rtn.FailDropIR_L45 || result == e_rtn.FailDropIR_R45 || result == e_rtn.FailDropIR_LR45) {
                        result = recoverFromAntiDrop(result);
                    }else if(result == e_rtn.Bumping){
                        result = recoverFromBumping(result);
                    }
                } else {
                    result = e_rtn.FailSendCmdData;
                }
            } else {
                result = e_rtn.FailSendCmdSize;
            }
            // RobotAvoidanceManager
            cvRequest = false;
            cvObstacle = null;
        } else if (result == e_rtn.FailOverflow){ // to block overflow command
            result = e_rtn.FailOverflow;
        } else {  // command is under mcu tolerance, so return pass without sending to mcu
            result = e_rtn.Pass;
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
        Log.i(TAG, String.format("Send to MCU relMoveTo(Volume, Index, iRelX, iRelY, iRelTheta, Mode) = (%d, %d, %d, %d, %d, %d)", Volume, targetPose[0], targetPose[1], targetPose[2], targetPose[3], targetPose[4]));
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
            return relMoveToBridge(relX, relY, relTheta, gAvoidMode);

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
        int AvoidMode = gAvoidMode;

        return basePosCtrlBridge(X, Y, Theta, Time, AvoidMode);
    }

    public int basePosCtrlBridge(float X, float Y, float Theta, float Time, int AvoidMode) throws RemoteException {
        Log.i(TAG, String.format("basePosCtrlBridge(%.3f, %.3f, %.3f, %.3f, %d) Odometry before action(%.3f, %.3f, %.3f)", X, Y, Theta, Time, AvoidMode, SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        int result = e_rtn.Initial;
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        // block the command which is overflow or the command value is in mcu tolerance
        // BasePosCtrl seem not to appropriate this.
        /*
        result = blockNonsenseCommand(X, Y, Theta);
        if(result > e_rtn.Initial){
            short[] targetPose = new short[]{(short) (1000 * X), (short) (1000 * Y), (short) (Math.toDegrees(Theta) * 10), (short) (Time * 1000), (short) AvoidMode};
            if ( sendCommand(ctrlBasePosition(targetPose)) > 0 ){
                result = checkBasePosCtrlStatus();

                if ( result < e_rtn.Initial ) {
                    if ( result == e_rtn.Bumping )  //
                        result = recoverFromBumping(result);
                } else if ( SensorStatus[e_Status.ExceedVelBound] > 0 ){
                    result = e_rtn.ExceedVelBound;
                }
            }
        } else if (result == e_rtn.NonsenseCommand){ // to block overflow command
            result = e_rtn.NonsenseCommand;
        } else { // command is under mcu tolerance, so return pass without sending to mcu
            result = e_rtn.Pass;
        }
        */
        short[] targetPose = new short[]{(short) (1000 * X), (short) (1000 * Y), (short) (Math.toDegrees(Theta) * 10), (short) (Time * 1000), (short) AvoidMode};
        if ( sendCommand(ctrlBasePosition(targetPose)) > 0 ){
            result = checkBasePosCtrlStatus();

            if ( result < e_rtn.Initial ) {
                if ( result == e_rtn.Bumping )  //
                    result = recoverFromBumping(result);
            } else if ( SensorStatus[e_Status.ExceedVelBound] > 0 ){
                result = e_rtn.ExceedVelBound;
            }
        }
        Log.i(TAG, String.format("basePosCtrlBridge Odometry after action(%.3f, %.3f, %.3f) and result: %d", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]), result));

        return result;
    }

    private String ctrlBasePosition(short[] targetPose) {
        Log.i(TAG, String.format("Send to MCU ctrlBasePosition(X, Y, Theta, Time, Mode) = (%d, %d, %d, %d, %d)", targetPose[0], targetPose[1], targetPose[2], targetPose[3], targetPose[4]));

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
        float[] initPose = {ixA, iyA, ithetaA}, targetPose= {ixB, iyB, ithetaB};   // (m, m, rad)
        if ((Math.abs(targetPose[0] - initPose[0]) < gridWidth) && (Math.abs(targetPose[1] - initPose[1]) < gridWidth)) {
            result = relMoveToBridge(targetPose[0] - initPose[0], targetPose[1] - initPose[1], ithetaB - ithetaA, gAvoidMode);
        }
        // check the input is positive
        if (ixA < 0 || iyA < 0) result = e_rtn.StartPointOutOfMap;
        else if (ixB < 0 || iyB < 0) result = e_rtn.EndPointOutOfMap;

        while (result == e_rtn.Initial || result == e_rtn.FailObstacle) {
            Log.i(TAG, String.format("NativeGoFromAToB: A(%.3f, %.3f, %.3f) To B(%.3f, %.3f, %.3f)", initPose[0], initPose[1], initPose[2], targetPose[0], targetPose[1], targetPose[2]));
            float[][] interPose = getAstarPath(initPose, targetPose);    // (mm, mm, 0.1 deg)
            if (interPose != null) {
                if (interPose[0][0] == ResetStartPoint) {
                    result = e_rtn.ResetStartPoint;
                } else if (interPose[0][0] == FailMap) {
                    result = e_rtn.FailLoadMap;
                } else if (interPose[0][0] == EndPointOutOfMap) {
                    result = e_rtn.EndPointOutOfMap;
                } else if (interPose[0][0] == ResetEndPoint) {
                    result = e_rtn.ResetEndPoint;
                } else if (interPose[0][0] == StartPointOutOfMap) {
                    result = e_rtn.StartPointOutOfMap;
                } else {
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
                            result = checkLocomotionBuffer();
                            Log.i(TAG, String.format("result: %d", result));
                            if (result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70
                                    || result == e_rtn.FailDropIR_L45 || result == e_rtn.FailDropIR_R45 || result == e_rtn.FailDropIR_LR45) {
                                result = recoverFromAntiDrop(result);
                                break;
                            }else if(result == e_rtn.Bumping){
                                result = recoverFromBumping(result);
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
                        }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70
                                || result == e_rtn.FailDropIR_L45 || result == e_rtn.FailDropIR_R45 || result == e_rtn.FailDropIR_LR45) {
                            result = recoverFromAntiDrop(result);
                        }else if(result == e_rtn.Bumping) {
                            result = recoverFromBumping(result);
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


    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {
        boolean execute = true;   // 0: Only calculate the path but bypass the locomotion ; 1: Execute the locomotion
        Log.i(TAG, String.format("goFromAToBSubmapBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        map_session = iSessionA;
        map_submap = iSubmapA;
        return goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
    }

    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
        Log.i(TAG, String.format("goFromAToBSubmapBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        map_session = iSessionA;
        map_submap = iSubmapA;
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
        LogOdometryOn = true;
        // RobotAvoidanceManager, enable vision-based obstacle detection
        cvRequest = true;
        result = mAstarPathPlanning.calculatePathFromAToB();
        if ( result>e_rtn.Initial ) {
            List<Path2D> RelSegPath = mAstarPathPlanning.getRelSegPath();
            // insert initial point
            int rtn_insertInitialPointSubmap = insertInitialPointSubmap(RelSegPath);
            if(rtn_insertInitialPointSubmap == 1) {
                Log.i(TAG, String.format("Insert an initial point = %.3f, %.3f, %.3f", RelSegPath.get(0).x, RelSegPath.get(0).y, Math.toDegrees(RelSegPath.get(0).theta)));
            }else {
                Log.i(TAG,  String.format("Skip insert-point procedure: %d", rtn_insertInitialPointSubmap));
            }
            Log.i(TAG, String.format("After insertInitialPointSubmap volume = %d", RelSegPath.size()));
            // check and remove the command under the mcu tolerance
            for(int i = 0; i < RelSegPath.size(); i++){
                int rtn_blockNonsenseCommand = blockNonsenseCommand(RelSegPath.get(i).x, RelSegPath.get(i).y, RelSegPath.get(i).theta);
                if( rtn_blockNonsenseCommand == e_rtn.BlockCommand){
                    Log.i(TAG,String.format("remove under closing local condition pose(%3.3f, %3.3f, %3.3f)", RelSegPath.get(i).x, RelSegPath.get(i).y, Math.toDegrees(RelSegPath.get(i).theta)));
                    RelSegPath.remove(i);
                    // after removing element of list, system will copy the other elements and move in order.
                    // therefore, the index have to minus 1 to check all the element.
                    i--;
                }
            }
            short Volume = (short) RelSegPath.size(); // remove the (0, 0)
            Log.i(TAG, String.format("After blockNonsenseCommand A* is calculated with volume = %d", Volume));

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
                        Log.i(TAG,String.format("RelSegPath index: %d", index));
                        result = checkLocomotionBuffer();
                        getRobotLocation(RelSegPath, index);
                        if (result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70
                                || result == e_rtn.FailDropIR_L45 || result == e_rtn.FailDropIR_R45 || result == e_rtn.FailDropIR_LR45) {
                            result = recoverFromAntiDrop(result);
                            break;
                        }else if(result == e_rtn.Bumping){
                            result = recoverFromBumping(result);
                            break;
                        }else if(result == e_rtn.FailTimeout){
                            break;
                        }
                    } else {
                        result = e_rtn.FailSendCmdData;    //
                    }
                }

                // Wait for the robot finishing the least five points
                if (result == e_rtn.Pass) {
                    result = checkLocomotionStatus(RelSegPath);
                    if (result == e_rtn.FailObstacle) {          // Go back to re-calculate the A* path-finding algorithm
//                            initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
//                            initPose[1] = AvoidTargetY + iyA;  //

                    }else if(result == e_rtn.FailDropIR_L70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_LR70
                            || result == e_rtn.FailDropIR_L45 || result == e_rtn.FailDropIR_R45 || result == e_rtn.FailDropIR_LR45) {
                        Log.i(TAG,String.format("There is a cliff in front of me"));
                        result = recoverFromAntiDrop(result);
                    }else if(result == e_rtn.Bumping) {
                        result = recoverFromBumping(result);
                    }
                }
            }
        }
        // RobotAvoidanceManager
        cvRequest = false;
        cvObstacle = null;
        Log.i(TAG, String.format("goFromAToBSubmap result: %d", result));
        Log.i(TAG, String.format("goFromAToBSubmap Odometry after action(%.3f, %.3f, %.3f)",SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
        LogOdometryOn = false;
        OldExecutedIndex = 0; // reset OldExecutedIndex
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
            Log.i(TAG,String.format("Dummy Coordinate(%.3f, %.3f, %.3f)", DummyOdometryX, DummyOdometryY, DummyOdometryTheta));
        }else{
            DummyOdometryX = 0;
            DummyOdometryY = 0;
            DummyOdometryTheta = 0;
        }
        return e_rtn.Pass;
    }


    public int absMoveToBridge(float absX, float absY, float absTheta, float Time) throws RemoteException{
        int AvoidMode = 1;  // As default to turn on the obstacle-avoidance
        return absMoveTo(absX, absY, absTheta, Time, AvoidMode);
    }

    public int absMoveToBridge(float absX, float absY, float absTheta, float Time, int AvoidMode) throws RemoteException{
        return absMoveTo(absX, absY, absTheta, Time, AvoidMode);
    }

    private int absMoveTo(float absX, float absY, float absTheta, float Time, int AvoidMode) throws RemoteException{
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
        Log.i(TAG,String.format("absMoveTo(tempX, tempY, tempTheta, relX, relY, relTheta) = (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", tempX, tempY, Math.toDegrees(tempTheta), relX, relY, Math.toDegrees(relTheta)));
        if(Time > 0){
            result = basePosCtrlBridge(relX, relY, relTheta, Time, AvoidMode);
        }else{
            result = relMoveToBridge(relX, relY, relTheta, AvoidMode);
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
//                            bufferStatus = checkLocomotionBuffer(e_Status.NeckBufferFlag);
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
                bufferStatus = checkLocomotionBuffer();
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
    public int trackUserBridge(float cvYawAngle, float cvPitchAngle, boolean ACFlag) throws RemoteException {

        Log.i(TAG, String.format("trackUser(cvYawAngle, cvPitchAngle, ACFlag) = (%.3f, %.3f, %b)", cvYawAngle, cvPitchAngle, ACFlag));
        // clear over current, temperature, and load flag
        clearWheelProtectionFlag();
        clearNeckProtectionFlag();

        String cmdTrackUser = mTrackFollowUser.trackUser(cvYawAngle, cvPitchAngle, ACFlag, mSensorInfo);
        if ((cmdTrackUser) == null) {
            return e_rtn.Pass;
        } else {
            return sendCommand(cmdTrackUser);
        }
    }



    private boolean followUserSafetyFlag = true;  // In case, this flag and safety-checking process should be done in TrackFollowUser.java
    public int initFollowUserBridge() {

        try {
            StopBridge(e_MotorNo.All, 0.1f);
            mTrackFollowUser.initFollowUser(mSensorInfo);
            DataScienceDetectionStatus = e_BumpingStatus.Nothing;
            followUserSafetyFlag = true;
            setAvoidanceMode(e_AvoidMode.Normal);
            clearProtection(true, true);    // Clear protection OCP, OLP and OTP flags of motors at both neck and base.
        } catch (RemoteException e) {
            e.printStackTrace();
            return e_rtn.RemoteException;
        }
        return e_rtn.Pass;
    }

    cvPose3D cvRawPose3D = new cvPose3D(0, 0, 0);

    /**
     * Follow a user by inputting the speed commands for joints at yaw, pitch and both wheels,
     * in which the obstacle-avoidance algorithm based on APF is only relied on five ultrasonic sensors.
     *
     * @param cvRadius     the location of the user in Radius direction in image coordinate (m)
     * @param cvYawAngle   the location of the user in Yaw direction in image coordinate (radian)
     * @param cvPitchAngle the location of the user in Pitch direction in image coordinate (radian)
     * @return >0 Pass; <0 Fail/Warning
     */
    public int followUserBridge(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag) throws RemoteException {
        boolean ACFlag = false;
        cvRawPose3D.setcvPose3D(cvYawAngle, cvPitchAngle, cvRadius);
        return followUser(cvRawPose3D, PersonDetectFlag, ACFlag);
    }

    public int followUserBridge(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag, boolean ACFlag) throws RemoteException {
        Log.i(TAG, String.format("followUserBridge(%.3f, %.3f, %.3f)", cvYawAngle, cvPitchAngle, cvRadius));
        cvRawPose3D.setcvPose3D(cvYawAngle, cvPitchAngle, cvRadius);
        return followUser(cvRawPose3D, PersonDetectFlag, ACFlag);
    }

    private int followUser(cvPose3D cvRawPose3D, boolean PersonDetectFlag, boolean ACFlag) {
        int result;

        // Calculate joint speed at the neck and task-space speed at the base
        try {
            // Only execute while the SafetyFlag is true. If not, the coordinator should do something and execute initFollowUserBridge() first!
            if (followUserSafetyFlag) {

                result = mSafetyManager.checkFollowUserSafety(mSensorInfo);

                if ((result <= e_rtn.OT_Neck_Yaw && result >= e_rtn.OL_Wheel_R) || (result == e_rtn.FailDropIR_Lifted)) {      // If OCP, OLP or OTP is triggered, the process should be terminated and stopped
                    followUserSafetyFlag = false;
                    StopBridge(e_MotorNo.All, 1.0f);
                } else if (result == e_rtn.Trapping || result == e_rtn.Bumping) {      // Try to recover from the bumping state
                    followUserSafetyFlag = false;       // Block the incoming command firstly for finishing the recovery process (if the callback function is not ready.)
                    result = recoverFromBumping(result);
                } else {    // In following case, the robot can move or/and rotate
                    String cmdFollowUser;
                    if (result >= e_rtn.Initial || result == e_rtn.WarnFollowUser_Obstacle)
                        cmdFollowUser = mTrackFollowUser.followUser(cvRawPose3D, PersonDetectFlag, 0x03, ACFlag, mSensorInfo);  // 0x03: both linear and rotational speed allowed
                    else if (result == e_rtn.FailDropIR_B60)      //
                        cmdFollowUser = mTrackFollowUser.followUser(cvRawPose3D, PersonDetectFlag, 0x01, ACFlag, mSensorInfo);  // 0x01: only linear (forward) speed allowed
                    else                                            // ( result <= e_rtn.FailDropIR_R70 && result >= e_rtn.FailDropIR_LR70) {   // The linear speed is strictly limited while drop IR sensors are detected. (TODO: should include LR45)
                        cmdFollowUser = mTrackFollowUser.followUser(cvRawPose3D, PersonDetectFlag, 0x02, ACFlag, mSensorInfo);  // 0x02: only rotational speed allowed

                    // Only send the command which is different from previous one.  If the command is the same with the previous one (==null), then just skip it
                    if (cmdFollowUser != null) sendCommand(cmdFollowUser);
                }
            } else {
                result = e_rtn.FailFollowUser_Safety;
            }
        } catch (RemoteException e) {
            e.printStackTrace();
            result = e_rtn.RemoteException;
        }

        Log.i(TAG, String.format("followUser(%.3f, %.3f, %.3f, %b, %b), result = %d", cvRawPose3D.yaw, cvRawPose3D.pitch, cvRawPose3D.rho, PersonDetectFlag, ACFlag, result));
        return result;
    }


    public int controlSpecificActionBridge(int ItemNo, boolean chargingStatus) throws RemoteException {
        Log.i(TAG, String.format("controlSpecificActionBridge(%d, %b)", ItemNo, chargingStatus));

        CanStopFlag = 0;
        // #23 is a special case, in which its tempo is not fixed but slightly adjusted based on the current pitch angle (>30 deg).
        if (ItemNo == 23 && Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc]) > 30)
            adjustTempo(1.5f);
        return controlSpecificAction(ItemNo, chargingStatus);
    }

    /**
     * Perform the specific action for head rotation in yaw and pitch directions
     *
     * @param ItemNo
     * @return >0 Pass; <0 Fail
     */
    private int controlSpecificAction(int ItemNo, boolean chargingStatus) throws RemoteException {
        int index_N = 1, index_B = 1, unit_N = 7, unit_B = 7, loopNo_N = -1, loopNo_B = -1;
        int flag_N = 1, flag_B = 1, stop_N = 0, stop_B = 0;
        short duration_N = 0, duration_B = 0, delay_N = 0, delay_B = 0;
        short[] targetPose_N, targetPose_B;
        float[] CmdData;
        float Config_Yaw, Config_Pitch, Config_Theta;
        long timeStamp0 = 0, timeStamp1 = 0;
        boolean Acce_Yaw = false, Acce_Pitch = false, Acce_Base = false;
        boolean Log_EVB = true;

        int[] ActionArray_N = mSpecificAction.loadSpecificFile(ItemNo, "Neck");
        int[] ActionArray_B = mSpecificAction.loadSpecificFile(ItemNo, "Base");
        if (ActionArray_N.length == 0 && ActionArray_B.length == 0) {
            Log.i(TAG, String.format("Item #%d is out of definition.", ItemNo));
            return e_rtn.SpecificAction_OutOfDefinition;
        } else {
            Log.i(TAG, String.format("Robot Configuration(Yaw, Pitch, OdometryTheta): (%.3f, %.3f, %.3f)", Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc]), Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
            Config_Yaw = (float) Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]);
            Config_Pitch = (float) Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc]);
            Config_Theta = (float) Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]);
            Log.i(TAG, String.format("<-------------  Start the Specific Action : %d -------------->", ItemNo));
            Log.i(TAG, String.format("SpecificAction = %d, %d", ActionArray_N.length, ActionArray_B.length));
            int test = ActionArray_B.length;
            if (ActionArray_N.length != 0) loopNo_N = ActionArray_N[index_N - 1];
            if (ActionArray_B.length != 0) loopNo_B = ActionArray_B[index_B - 1];

            while (CanStopFlag == 0) {
                // Neck
                if (flag_N == 1 && ActionArray_N.length > 0) {
                    Log.i(TAG, String.format("Neck Yaw: %.3f, Neck Pitch: %.3f", Math.toDegrees(SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(SensorData[e_Sensor.NeckPitchEnc])));
                    flag_N = 0;
                    duration_N = (short) (TempoGain * ActionArray_N[index_N + e_SpecificAction.Duration_Neck]);
                    if (ActionArray_N[index_N + e_SpecificAction.InAbs] == -1) {
                        targetPose_N = new short[]{(short) (Math.toDegrees(JointAngle[e_Encoder.Yaw]) * 10), (short) (Math.toDegrees(JointAngle[e_Encoder.Pitch]) * 10), duration_N, duration_N};
                        Log.i(TAG, String.format("Dummy Neck action !"));
                    } else if (ActionArray_N[index_N + e_SpecificAction.InAbs] == 1) {
                        targetPose_N = new short[]{(short) (ActionArray_N[index_N + e_SpecificAction.Yaw] * 10), (short) (ActionArray_N[index_N + e_SpecificAction.Pitch] * 10), duration_N, duration_N};

                    } else {
                        targetPose_N = new short[]{(short) ((Math.toDegrees(JointAngle[e_Encoder.Yaw]) + ActionArray_N[index_N + e_SpecificAction.Yaw]) * 10), (short) ((Math.toDegrees(JointAngle[e_Encoder.Pitch]) + ActionArray_N[index_N + e_SpecificAction.Pitch]) * 10), duration_N, duration_N};
                    }
                    if (ActionArray_N[index_N + e_SpecificAction.Acceleration_Yaw] != -1) {
                        CmdData = new float[]{(float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Yaw]), (float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Yaw])};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
                        Acce_Yaw = true;
                        Log.i(TAG, String.format("setMCUPara Neck Yaw Acceleration: %3.3f", CmdData[0]));
                    } else if (Acce_Yaw) {
                        CmdData = new float[]{(float) Math.toRadians(250), (float) Math.toRadians(250)};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
                        Acce_Yaw = false;
                        Log.i(TAG, String.format("setMCUPara Neck Yaw Acceleration: %3.3f", CmdData[0]));
                    }
                    if (ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch] != -1) {
                        CmdData = new float[]{(float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch]), (float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch])};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
                        Acce_Pitch = true;
                        Log.i(TAG, String.format("setMCUPara Neck Pitch Acceleration: %3.3f", CmdData[0]));
                    } else if (Acce_Pitch) {
                        CmdData = new float[]{(float) Math.toRadians(280), (float) Math.toRadians(280)};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
                        Acce_Pitch = false;
                        Log.i(TAG, String.format("setMCUPara Neck Pitch Acceleration: %3.3f", CmdData[0]));
                    }
                    Log.i(TAG, String.format("Neck(%d, %d) in %d (ms) and delay time: %d(ms), index_N: %d, tempo: %.3f", targetPose_N[0] / 10, targetPose_N[1] / 10, targetPose_N[2], delay_N, index_N, TempoGain));
                    sendCommand(ctrlNeckJoint(targetPose_N));
                    JointAngle[e_Encoder.Yaw] = (float) Math.toRadians(targetPose_N[0] / 10);
                    JointAngle[e_Encoder.Pitch] = (float) Math.toRadians(targetPose_N[1] / 10);
                    index_N = index_N + unit_N;
                    delay_N = (short) (TempoGain * ActionArray_N[index_N + e_SpecificAction.Delay_Neck - unit_N]);
                    timeStamp0 = System.currentTimeMillis();
                }
                if (System.currentTimeMillis() - timeStamp0 > delay_N) {
                    if (index_N > ActionArray_N.length - 1) stop_N = 1;
                    else flag_N = 1;
                }

                // Base
                if (flag_B == 1 && ActionArray_B.length > 0) {
                    Log.i(TAG, String.format("Base X: %.3f, Base Y: %.3f, Base Theta: %.3f", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
                    flag_B = 0;
                    duration_B = (short) (TempoGain * ActionArray_B[index_B + e_SpecificAction.Duration_Base]);
                    if (ActionArray_B[index_B + e_SpecificAction.InAbs] == -1) {
                        targetPose_B = new short[]{0, 0, 0, duration_B, e_AvoidMode.ByPass};
                        Log.i(TAG, String.format("Dummy Base action !"));
                    } else {
                        targetPose_B = new short[]{(short) ActionArray_B[index_B + e_SpecificAction.X_Base], (short) ActionArray_B[index_B + e_SpecificAction.Y_Base], (short) (ActionArray_B[index_B + e_SpecificAction.Theta_Base] * 10), duration_B, e_AvoidMode.ByPass};
                    }
                    if (ActionArray_B[index_B + e_SpecificAction.Acceleration_Base] != -1) {
                        CmdData = new float[]{ActionArray_B[index_B + e_SpecificAction.Acceleration_Base] / 1000, ActionArray_B[index_B + e_SpecificAction.Acceleration_Base] / 1000};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
                        Acce_Base = true;
                        Log.i(TAG, String.format("setMCUPara Base Acceleration: %3.3f", CmdData[0]));
                    } else if (Acce_Base) {
                        CmdData = new float[]{0.5f, 0.5f};
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
                        sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
                        Acce_Base = false;
                        Log.i(TAG, String.format("setMCUPara Base Acceleration: %3.3f", CmdData[0]));
                    }
                    Log.i(TAG, String.format("Base(%d, %d, %d) in %d (ms) and delay time: %d(ms), index_B: %d, tempo: %.3f", targetPose_B[0], targetPose_B[1], targetPose_B[2] / 10, targetPose_B[3], delay_B, index_B, TempoGain));
                    if (!chargingStatus) sendCommand(ctrlBasePosition(targetPose_B));
                    index_B = index_B + unit_B;
                    delay_B = (short) (TempoGain * ActionArray_B[index_B + e_SpecificAction.Delay_Base - unit_B]);
                    timeStamp1 = System.currentTimeMillis();
                }
                if (System.currentTimeMillis() - timeStamp1 > delay_B) {
                    if (SensorStatus[e_Status.ExceedVelBound] > 0 && Log_EVB) {
                        Log.i(TAG, String.format("Specific Action is over Spec. !"));
                    }
                    if (index_B > ActionArray_B.length - 1) {
                        stop_B = 1;
                        Log_EVB = false;
                    } else flag_B = 1;
                }
                if (loopNo_N != -1 && stop_N == 1) {
                    index_N = loopNo_N * 7 + 1;
                    stop_N = 0;
                }
                if (loopNo_B != -1 && stop_B == 1) {
                    index_B = loopNo_B * 7 + 1;
                    Log_EVB = true;
                    stop_B = 0;
                }
                if (stop_N == 1 && stop_B == 1) {
                    break;
                }
            }
            if (CanStopFlag == 1) {
                // stop current action
                Log.i(TAG, String.format("Stop Specific Action!"));
                StopBridge(e_MotorNo.AllWheel, SP_stoptime);
                timeStamp0 = System.currentTimeMillis();
                while (System.currentTimeMillis() - timeStamp0 < SP_stoptime * 1000) {
                    try {
                        Thread.sleep(100);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
                // Neck reset to original configuration
                duration_N = 2000;
                targetPose_N = new short[]{(short) (Config_Yaw * 10), (short) (Config_Pitch * 10), duration_N, duration_N};
                sendCommand(ctrlNeckJoint(targetPose_N));
                // Base reset to original configuration
                duration_B = 4000;
                targetPose_B = new short[]{0, 0, (short) (((Config_Theta - Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])) % 360) * 10), duration_B, e_AvoidMode.ByPass};
                Log.i(TAG, String.format("Config_Theta_i: %.3f, Config_Theta_f: %.3f, back to %d", Config_Theta, Math.toDegrees(SensorData[e_Sensor.Odometry_Theta]), targetPose_B[2]));
                sendCommand(ctrlBasePosition(targetPose_B));
                timeStamp0 = System.currentTimeMillis();
                while (System.currentTimeMillis() - timeStamp0 < duration_B) {
                    try {
                        Thread.sleep(100);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            }
            // reset acceleration to default
            Log.i(TAG, String.format("Reset default acceleration of neck"));
            CmdData = new float[]{(float) Math.toRadians(250), (float) Math.toRadians(250)};
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
            CmdData = new float[]{(float) Math.toRadians(280), (float) Math.toRadians(280)};
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
            Log.i(TAG, String.format("Reset default acceleration of Base"));
            CmdData = new float[]{0.5f, 0.5f};
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
            sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
            TempoGain = 1;
            Log.i(TAG, String.format("<<<<<<<<<<<<<<  Finish the Specific Action : %d >>>>>>>>>>>>>", ItemNo));
            return e_rtn.Pass;
        }

    }

    public int controlSpecificActionStopBridge(boolean CanStop) throws RemoteException {
        Log.i(TAG, String.format("controlSpecificActionStopBridge(%b)", CanStop));

        return controlSpecificActionStop(CanStop);
    }

    private int controlSpecificActionStop(boolean CanStop) throws RemoteException {

        if (CanStop) CanStopFlag = 1;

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

    public int adjustTempoBridge(float tempo) {
        return adjustTempo(tempo);
    }

    private int adjustTempo(float tempo) {
        TempoGain = tempo;
        Log.i(TAG, String.format("Tempo now is %.3f", TempoGain));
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
        Log.i(TAG, String.format("goBackAwayStationBridge(%d) starts @(%.3f, %.3f, %.3f) ",
                Mode, mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta]) );
        switch (Mode) {
            case e_Docking.Mode_Back:
                result = goBackToDockingStation();
                break;
            case e_Docking.Mode_Away:
                result = goAwayDockingStation(e_AvoidMode.Normal);
                break;
            case e_Docking.Mode_Stop:
                byte[] cmdByte = new byte[]{3, 0, 0, 0, 0, 0, 0, 0, 0, 0};
                result = sendCommandDirect(e_CmdID.Docking, 10, cmdByte);   // short CmdSize = 10;
                try {
                    Thread.sleep(500);
                    Stop(e_MotorNo.AllWheel, 0.5f);
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
                break;
            default:
                Log.i(TAG, "Non-defined mode for goBackAwayStationBridge!");
                break;
        }
        setMotorVelocityBridge(e_MotorNo.Wheel_L, new float[]{0.5f, 0.5f});
        setMotorVelocityBridge(e_MotorNo.Wheel_R, new float[]{0.5f, 0.5f});

        docking_StatusBusy = false;
        Log.i(TAG, String.format("goBackAwayStationBridge(%d) finished with result = %d", Mode, result));
        return result;
    }

    private int goBackToDockingStation() throws RemoteException {
        short backforth = 0x01;             // 0x01: go back to the charging station; 0x02: move forward; 0x03: stop
        short dir = -1;                   // Searching direction: -1: CW, 1: CCW
        short count = 0;
        float mSonar_Rear, dist, GoOutDist = 1.0f;
        int result = e_rtn.Initial;

        do {    // Near-field searching algorithm in MCU
            if ( count >= 1 ) {   //
                result = e_rtn.FailDocking_3Times;
                Log.i(TAG, String.format("Fail docking time result = %d", result));
                break;
            } else if ( sendCommand(cmdBytesToHex(e_CmdID.goToAwayDockingStation, new short[]{backforth, dir})) > e_rtn.Initial ) {
                result = checkDockingStatus();
                if ( result==e_Docking.moveForwardSearchAgain ) {       // moveForwardSearchAgain = 2
                    Log.i(TAG, String.format("moveForwardSearchAgain with count = %d, result = %d @(%.3f, %.3f, %.3f)", count, result, mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta]));
                    dist = 1.0f;                                        // Assume the receiving range can be extended to 1.0 meter
                    result = relMoveToBridge(dist, 0, 0, gAvoidanceMode);        // Move forward and search again
                    if ( result < e_rtn.Initial ) {
                        Log.i(TAG, String.format("Terminate the docking process with result %d", result));
                        break;
                    }
                    dir = -1;
                    count++;
                } else if ( result==e_Docking.moveForwardALittleBit ) {     // moveforwardALittleBit = 9 and Abort = 15 ,  || result==e_Docking.Abort
                    mSonar_Rear = SensorData[e_Sensor.Sonar_Rear];
                    dist = mMotionUtil.Bound(GoOutDist - mSonar_Rear, 0.05f, GoOutDist);    // Prevent from the robot moving backward, in case the sonar reading from Android is smaller than that from MCU.
                    result = relMoveToBridge(dist, 0, 0, gAvoidanceMode);                   // Move forward a little bit
                    if ( result < e_rtn.Initial ) {
                        Log.i(TAG, String.format("Terminate the docking process with result %d", result));
                        break;
                    }
                    Log.i(TAG, String.format("moveForwardALittleBit with Sonar_Rear = %.3f(m) and move forward dist. = %.3f(m), count = %d, result = %d @(%.3f, %.3f, %.3f)",
                            mSonar_Rear, dist, count, result, mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta]));
                    if ( (SensorStatus[e_Status.DockingStatus] & e_Docking.SearchDir)>0 ) {   // Trigger the goBackDockingStation again, but the direction will be changed
                        dir = 1;        // CCW
                    } else {
                        dir = -1;       // CW
                    }
                } else if ( result==e_Docking.Finish ) {
                    ctrlBaseVelBridge(0, 0, 0.5f);   // Make the robot braked to prevent the robot from slipping on the station.
                    Log.i(TAG, "Finish the docking process and stop successfully!");
                    break;
                } else {                // FailDocking_Timeout, Abort, OCP/OTP/OLP, Bumping, Drop
                    ctrlBaseVelBridge(0, 0, 0.5f);   // Make the robot braked to prevent the robot from slipping on the station.
                    Log.i(TAG, String.format("Terminate the docking process with result %d", result));
                    break;              // Finish the while-loop process
                }
            } else {
                result = e_rtn.FailSendCmdData;
                break;
            }
        } while ( docking_StatusBusy );

        return result;
    }

    private int goAwayDockingStation(int AvoidMode) throws RemoteException {
        float SonarThreshold_Charging = 0.35f;
        int result;

        ctrlNeckJointBridge(0, 2, 0, 2);

        // Due to false alarm from sonar sensors, ignore sonar signals while going away the charging station. (Only short-term solution)
        Log.i(TAG, String.format("goBackAwayDockingStation(2) AvoidMode = %d, starts with sonar_FL/FC/FR (%.3f, %.3f, %.3f)",
                AvoidMode, mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR]));
        if (AvoidMode == e_AvoidMode.ByPass ||
                (mSensorInfo.SensorData[e_Sensor.Sonar_FL]>SonarThreshold_Charging && mSensorInfo.SensorData[e_Sensor.Sonar_FC]>SonarThreshold_Charging && mSensorInfo.SensorData[e_Sensor.Sonar_FR]>SonarThreshold_Charging)) {
            result = basePosCtrlBridge(0.3f, 0, 0, 4, e_AvoidMode.ByPass);
        } else    // If Mode = Normal and the obstacle is detected, then stop the forward movement.
            result = e_rtn.Avoidance;

        return result;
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
        Log.i(TAG, String.format("setParametersBridge(CmdID, CmdData) = (%d, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", CmdID, CmdData[0], CmdData[1], CmdData[2], CmdData[3], CmdData[4], CmdData[5], CmdData[6], CmdData[7]));
        return setParameters(CmdID, CmdData);
    }

    public int setParameters(int CmdID, float[] CmdData) throws RemoteException {
        switch (CmdID) {
            case e_SetPara.followUser:
                mTrackFollowUser.setGain(CmdData[0], mMotionUtil.Bound(CmdData[1], CmdData[0], 100.0f), new float[]{CmdData[2], CmdData[3], CmdData[4], CmdData[5]});
                mTrackFollowUser.setVmaxAmax(CmdData[6], CmdData[7]);
                break;
            default:
                break;
        }
        return e_rtn.Pass;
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

        Log.i(TAG, String.format("setOdometry(%.3f, %.3f, %.3f) result: %d MobileStatus: %d", CmdData[0], CmdData[1], CmdData[2], result, SensorStatus[e_Status.BaseStatus]));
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
        Log.i(TAG, String.format("setAvoidanceMode(%d)", AvoidanceMode));
        return sendCommand(cmdBytesToHex(e_CmdID.AvoidanceMode, CmdData));
    }


    public int setTaskSpaceVelBridge(float Vel, float Omega, float time){
        int AvoidMode = e_AvoidMode.Normal;
        return setTaskSpaceVel(Vel, Omega, time, AvoidMode);
    }

    public int setTaskSpaceVelBridge(float Vel, float Omega, float time, int AvoidMode){
        return setTaskSpaceVel(Vel, Omega, time, AvoidMode);
    }

    private int setTaskSpaceVel(float Vel, float Omega, float time, int AvoidMode){
        short CmdID = e_CmdID.TaskSpaceVelCtrl;
        short[] targetPose = new short[]{(short) (Vel*1000), (short) (Math.toDegrees(Omega)*10), (short) (time*1000), (short) AvoidMode};
        Log.i(TAG,String.format("setTaskSpaceVel (Vel, Omega, Time) = (%.3f(m/s), %.3f(deg/s), %.3f(s)), AvoidMode = %d", Vel, (Math.toDegrees(Omega)), time, AvoidMode));
        mRobotStatus.setBaseJointSPD(new float[] {Vel, Omega});
        return sendCommand(cmdBytesToHex(CmdID, targetPose));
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

    public int setBaseTurningCoeffBridge(float cvSF, float cvSFL, float cvSFR, float cvSL, float cvSR) {
        return setBaseTurningCoeff(cvSF, cvSFL, cvSFR, cvSL, cvSR);
    }
    private int setBaseTurningCoeff(float cvSF, float cvSFL, float cvSFR, float cvSL, float cvSR) {
        short CmdID = e_CmdID.BaseTurningCoefficient;
        short[] targetPose = new short[]{(short) (cvSF*1000), (short) (cvSFL*1000), (short) (cvSFR*1000), (short) (cvSL*1000), (short) (cvSR*1000)};

        return sendCommand(cmdBytesToHex(CmdID, targetPose));
    }

    /**
     * Request Battery Information
     *
     */
    public void requestBatteryInfo(boolean ACFlag, int voltage) throws RemoteException {
        byte[] CmdData;
        double TimeStamp = SensorStatus[e_Status.TimeStamp] / 1000.0;

        if (TimeStamp > 0) {
            // BatteryInfo
            if (ACFlag) voltage = 19000; //adapter
            if (Math.abs(voltage - preVoltage) >= BatteryThreshold){ //Thershold = 100mV
                preVoltage = voltage;

                Log.i(TAG, String.format("Battery ACFlag: %b, Battery voltage = %d mV", ACFlag, voltage));

                byte ac_flag;
                if(ACFlag) ac_flag = 0x01; else ac_flag = 0x00;
                byte type = 0x00;
                int voltageLow = voltage&0xff; //low byte
                int voltageHigh = voltage>>8; //high byte

                CmdData = new byte[]{ac_flag, type, (byte)voltageLow, (byte)voltageHigh};
                try {
                    directSendBridge(e_CmdID.RequestBatteryInfo, CmdData.length, CmdData);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }
    }

    /**
     * The following APIs are defined as the utilities and basic functions
     * For example, checkLocomotionStatus, checkLocomotionBuffer, checkDockingStatus and so on.
     */
    // Since
    private int checkBasePosCtrlStatus() {
        int status = e_rtn.Pass;

        try {
            do {
                Thread.sleep(time_Sleep);

                // Check the OTP, OLP or OCP protections
                status = mSafetyManager.checkProtection(mSensorInfo.SensorStatus[e_Status.TempFlag], mSensorInfo.SensorStatus[e_Status.CurrentFlag]);
                if ( status < e_rtn.Initial )   break;

                // Check the Bumping detection
                status = mSafetyManager.checkBumping(mSensorInfo.BumpingStatus);
                if ( status < e_rtn.Initial )   break;
            } while (((SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0) && (status > e_rtn.Initial));

            // Check and analyze the status only after the process is finished for the cases of Avoidance or AntiDrop,
            // because the Busy status should be clear after the predefined time interval.
            if ((SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0) {
                status = e_rtn.Avoidance;
            } else if ((SensorStatus[e_Status.BaseStatus] & e_Base.AntiDrop) > 0) {
                status = mSafetyManager.checkDropIR(mSensorInfo.SensorStatus[e_Status.DropIRFlag], e_SafetyManager.BASE_POS_CTRL);
                if ( status > e_rtn.Initial )   status = e_rtn.AntiDrop;                // For L6180, L/R70 and B60, but for 53L0, L/R 45 may be involved.

                // To check if the Drop IR sensor triggered is false alarm.
                int OldDropIRFlag = SensorStatus[e_Status.DropIRFlag];
                Thread.sleep(100);  // Since the update rate of drop IR sensors is 50 msec, so delay 100 msec and retrieve the status again for double confirm
                Log.i(TAG, String.format("checkBasePosCtrlStatus: status = %d, Old/New DropIRFlag = %d / %d; L45/70: %.3f(%.3f), %.3f(%.3f); R45/70: %.3f(%.3f), %.3f(%.3f); B60: %.3f(%.3f)",
                        status, OldDropIRFlag, SensorStatus[e_Status.DropIRFlag],
                        SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70],
                        SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70],
                        SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
            }
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        Log.i(TAG, String.format("checkBasePosCtrlStatus : BaseStatus = %d ; return = %d", SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    /**
     * Check status of the base while performing locomotion
     *
     * @return  >0 Pass; <0 Fail
     */
    private int checkLocomotionStatus() {
        int status = e_rtn.Initial;

        do {
            try {
                // Only print out the log while the bumping is detected.
                if ( DataScienceDetectionStatus != e_BumpingStatus.Nothing )   Log.i(TAG,String.format("DataScienceDetectionStatus: %d", DataScienceDetectionStatus));

                Thread.sleep(time_Sleep);
                if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_Lifted;     // All Drop_B60, Drop_L70 and Drop_R70 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_LR70;     // Both Drop_L70 and Drop_R70 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 ) {
                    status = e_rtn.FailDropIR_B60;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 ) {
                    status = e_rtn.FailDropIR_R70;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_L70;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0 ) {
                    status = e_rtn.FailDropIR_LR45;     // Both Drop_L45 and Drop_R45 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0 ) {
                    status = e_rtn.FailDropIR_R45;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0) {
                    status = e_rtn.FailDropIR_L45;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_R) > 0) {
                    status = e_rtn.OC_Wheel_R;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_L) > 0) {
                    status = e_rtn.OC_Wheel_L;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_R) > 0){
                    status = e_rtn.OL_Wheel_R;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_L) > 0){
                    status = e_rtn.OL_Wheel_L;
                } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_R) > 0) {
                    status = e_rtn.OT_Wheel_R;
                } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_L) > 0) {
                    status = e_rtn.OT_Wheel_L;
                } else if(DataScienceDetectionStatus == e_BumpingStatus.Trapping){
                    status = e_rtn.Trapping;
                } else if(DataScienceDetectionStatus == e_BumpingStatus.Bumping){
                    status = e_rtn.Bumping;
                }else{
                    status = e_rtn.Pass;
                }
                // RobotAvoidanceManager
                if (cvRequest == true) {
                    if (cvObstacle != null) {
                        setBaseTurningCoeff(cvObstacle[0], cvObstacle[1], cvObstacle[2], cvObstacle[3], cvObstacle[4]);
                        Log.i(TAG_CV, Arrays.toString(cvObstacle) + String.format("; Sonar(%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", SensorData[e_Sensor.Sonar_FL], SensorData[e_Sensor.Sonar_FC], SensorData[e_Sensor.Sonar_FR], SensorData[e_Sensor.Sonar_Left], SensorData[e_Sensor.Sonar_Right], SensorData[e_Sensor.Sonar_Rear]) +
                                String.format("; IR_45 70(Dist/Rate): R: %.3f(%.2f), %.3f(%.2f); L: %.3f(%.2f), %.3f(%.2f); B: %.3f(%.2f)", SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70], SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70], SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
                    }
                }
                // To check if the Drop IR sensor triggered is false alarm.
                if ( (status <= e_rtn.FailDropIR_B60) && (status >= e_rtn.FailDropIR_LR45) ) {
                    int OldDropIRFlag = SensorStatus[e_Status.DropIRFlag];
                    Thread.sleep(100);  // Since the update rate of drop IR sensors is 50 msec, so delay 100 msec and retrieve the status again for double confirm
                    Log.i(TAG, String.format("checkLocomotionStatus: status = %d, Old/New DropIRFlag = %d / %d; L45/70: %.3f(%.3f), %.3f(%.3f); R45/70: %.3f(%.3f), %.3f(%.3f); B60: %.3f(%.3f)",
                            status, OldDropIRFlag, SensorStatus[e_Status.DropIRFlag],
                            SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70],
                            SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70],
                            SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        } while (((SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0) && (status > e_rtn.Initial));

        // Check and analyze the status
        if ((SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0) {
            status = e_rtn.Avoidance;
        } else if ((SensorStatus[e_Status.BaseStatus] & e_Base.AntiDrop) > 0) {     // For L6180, L/R70 and B60
            status = e_rtn.AntiDrop;                                                // For 53L0, L/R 45 may be involved.
        } else if ((SensorStatus[e_Status.PathPlanningStatus] & e_Status.TimeOut) > 0) {
            Log.i(TAG,String.format("Time out BaseStatus: %d, OCP/OLP/OTP: (%d, %d), PathPlanningStatus: %d", SensorStatus[e_Status.BaseStatus], SensorStatus[e_Status.CurrentFlag], SensorStatus[e_Status.TempFlag], SensorStatus[e_Status.PathPlanningStatus]));
            status = e_rtn.FailTimeout;
        }
        Log.i(TAG, String.format("checkLocoMotionStatus : BaseStatus = %d ; return = %d", SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    private int checkLocomotionStatus(List<Path2D> arrayList) {
        int status = e_rtn.Initial;
        do {
            try {
                if ( DataScienceDetectionStatus != e_BumpingStatus.Nothing ) Log.i(TAG,String.format("DataScienceDetectionStatus: %d", DataScienceDetectionStatus));
                Thread.sleep(time_Sleep);
                getRobotLocation(arrayList);
                if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_Lifted;     // All Drop_B60, Drop_L70 and Drop_R70 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_LR70;     // Both Drop_L70 and Drop_R70 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 ) {
                    status = e_rtn.FailDropIR_B60;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 ) {
                    status = e_rtn.FailDropIR_R70;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                    status = e_rtn.FailDropIR_L70;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0 ) {
                    status = e_rtn.FailDropIR_LR45;     // Both Drop_L45 and Drop_R45 are detected.
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0 ) {
                    status = e_rtn.FailDropIR_R45;
                } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0) {
                    status = e_rtn.FailDropIR_L45;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_R) > 0) {
                    status = e_rtn.OC_Wheel_R;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_L) > 0) {
                    status = e_rtn.OC_Wheel_L;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_R) > 0){
                    status = e_rtn.OL_Wheel_R;
                } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_L) > 0){
                    status = e_rtn.OL_Wheel_L;
                } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_R) > 0) {
                    status = e_rtn.OT_Wheel_R;
                } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_L) > 0) {
                    status = e_rtn.OT_Wheel_L;
                } else if(DataScienceDetectionStatus == e_BumpingStatus.Trapping){
                    status = e_rtn.Trapping;
                } else if(DataScienceDetectionStatus == e_BumpingStatus.Bumping){
                    status = e_rtn.Bumping;
                }else{
                    status = e_rtn.Pass;
                }
                // RobotAvoidanceManager
                if (cvRequest == true) {
                    if (cvObstacle != null) {
                        setBaseTurningCoeff(cvObstacle[0], cvObstacle[1], cvObstacle[2], cvObstacle[3], cvObstacle[4]);
                        Log.i(TAG_CV, Arrays.toString(cvObstacle) + String.format("; Sonar(%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", SensorData[e_Sensor.Sonar_FL], SensorData[e_Sensor.Sonar_FC], SensorData[e_Sensor.Sonar_FR], SensorData[e_Sensor.Sonar_Left], SensorData[e_Sensor.Sonar_Right], SensorData[e_Sensor.Sonar_Rear]) +
                                String.format("; IR_45 70(Dist/Rate): R: %.3f(%.2f), %.3f(%.2f); L: %.3f(%.2f), %.3f(%.2f); B: %.3f(%.2f)", SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70], SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70], SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
                    }
                }

                // To check if the Drop IR sensor triggered is false alarm.
                if ( (status <= e_rtn.FailDropIR_B60) && (status >= e_rtn.FailDropIR_LR45) ) {
                    int OldDropIRFlag = SensorStatus[e_Status.DropIRFlag];
                    Thread.sleep(100);  // Since the update rate of drop IR sensors is 50 msec, so delay 100 msec and retrieve the status again for double confirm
                    Log.i(TAG, String.format("checkLocomotionStatus: status = %d, Old/New DropIRFlag = %d / %d; L45/70: %.3f(%.3f), %.3f(%.3f); R45/70: %.3f(%.3f), %.3f(%.3f); B60: %.3f(%.3f)",
                            status, OldDropIRFlag, SensorStatus[e_Status.DropIRFlag],
                            SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70],
                            SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70],
                            SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        } while (((SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0) && (status > e_rtn.Initial));

        // Check and analyze the status
        if ((SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0) {
            status = e_rtn.Avoidance;
        } else if ((SensorStatus[e_Status.BaseStatus] & e_Base.AntiDrop) > 0) {
            status = e_rtn.AntiDrop;
        } else if ((SensorStatus[e_Status.PathPlanningStatus] & e_Status.TimeOut) > 0) {
            Log.i(TAG,String.format("Time out BaseStatus: %d, OCP/OLP/OTP: (%d, %d), PathPlanningStatus: %d", SensorStatus[e_Status.BaseStatus], SensorStatus[e_Status.CurrentFlag], SensorStatus[e_Status.TempFlag], SensorStatus[e_Status.PathPlanningStatus]));
            status = e_rtn.FailTimeout;
        }
        Log.i(TAG, String.format("checkLocoMotionStatus : BaseStatus = %d ; return = %d", SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    // for goFromAToBSubmap to detect which map the robot is in
    private void getRobotLocation(List<Path2D> arrayList, int index){
        int bufIndex = SensorStatus[e_Status.BaseStatus] >> 5; // The 5th~7th bits indicate the index of the buffer in MCU
        int ExecutedIndex = index - bufIndex + 1; // executing command index in MCU, actually ExecutedIndex will be (index +1 - bufIndex)
        Log.i(TAG,String.format("checkLocomotionBuffer ExecutedIndex: %d",ExecutedIndex));
        // for cv and data science(P2)
        if(ExecutedIndex > 0){
            if(arrayList.get(ExecutedIndex - 1).Mode == e_AvoidMode.Door) {
                // To do
                map_session = arrayList.get(ExecutedIndex).sessionID;
                map_submap = arrayList.get(ExecutedIndex).submapID;
                Intent intent = new Intent("com.asus.robot.motionservice.action.SUBMAP_CHANGED");
                intent.putExtra("map_session", map_session);
                intent.putExtra("map_submap", map_submap);
                getContext().sendBroadcast(intent);
                Log.i(TAG,String.format("checkLocomotionBuffer: Robot pass through the door from %d_%d.bmp to %d_%d.bmp", arrayList.get(ExecutedIndex - 1).sessionID ,arrayList.get(ExecutedIndex - 1).submapID, arrayList.get(ExecutedIndex).sessionID, arrayList.get(ExecutedIndex).submapID));
            }
        }
        //for data science(P1)
        if(ExecutedIndex < arrayList.size() - 1 && ExecutedIndex > 0){
            if(arrayList.get(ExecutedIndex).Mode == e_AvoidMode.Door){
                // To do
                map_session = arrayList.get(ExecutedIndex).sessionID;
                map_submap = arrayList.get(ExecutedIndex).submapID;
                Intent intent = new Intent("com.asus.robot.motionservice.action.PREPARE_SUBMAP_CHANGED");
                intent.putExtra("map_session", map_session);
                intent.putExtra("map_submap", map_submap);
                getContext().sendBroadcast(intent); 
                Log.i(TAG,String.format("checkLocomotionBuffer: Robot is going to pass through door"));
            }
        }
    }

    private void getRobotLocation(List<Path2D> arrayList){
        int bufIndex = SensorStatus[e_Status.BaseStatus] >> 5; // The 5th~7th bits indicate the index of the buffer in MCU
        int Volume = arrayList.size();
        int ExecutedIndex = Volume - bufIndex;  //array index is start with 0
        Log.i(TAG,String.format("checkLocomotionStatus ExecutedIndex: %d",ExecutedIndex));
        // for cv and data science(P2)
        if(ExecutedIndex > 0){
            if(arrayList.get(ExecutedIndex - 1).Mode == e_AvoidMode.Door){
                if(map_submap != arrayList.get(ExecutedIndex).submapID) {
                    // To do
					map_session = arrayList.get(ExecutedIndex).sessionID;
					map_submap = arrayList.get(ExecutedIndex).submapID;
					Intent intent = new Intent("com.asus.robot.motionservice.action.SUBMAP_CHANGED");
					intent.putExtra("map_session", map_session);
					intent.putExtra("map_submap", map_submap);
					getContext().sendBroadcast(intent);
					Log.i(TAG,String.format("checkLocomotionStatus: Robot pass through the door from %d_%d.bmp to %d_%d.bmp", arrayList.get(ExecutedIndex - 1).sessionID ,arrayList.get(ExecutedIndex - 1).submapID, arrayList.get(ExecutedIndex).sessionID, arrayList.get(ExecutedIndex).submapID));
                }
            }
        }
        //for data science(P1)
        if(ExecutedIndex < Volume && ExecutedIndex > 0){
            if(arrayList.get(ExecutedIndex).Mode == e_AvoidMode.Door){
                if(OldExecutedIndex != ExecutedIndex){
                    // To do
                    map_session = arrayList.get(ExecutedIndex).sessionID;
                    map_submap = arrayList.get(ExecutedIndex).submapID;
                    OldExecutedIndex = ExecutedIndex;
                    Intent intent = new Intent("com.asus.robot.motionservice.action.PREPARE_SUBMAP_CHANGED");
                    intent.putExtra("map_session", map_session);
                    intent.putExtra("map_submap", map_submap);
                    getContext().sendBroadcast(intent);
                    Log.i(TAG,String.format("checkLocomotionStatus: Robot is going to pass through door"));
                }
            }
        }
    }

    public int[] updateRobotLocation(){
        return new int[]{map_session, map_submap};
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
                status = e_rtn.OC_Neck_Pitch;
            } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Neck_Yaw) > 0){
                status = e_rtn.OC_Neck_Yaw;
            } else if ((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Neck_Pitch) > 0){
                status = e_rtn.OL_Neck_Pitch;
            } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Neck_Yaw) > 0){
                status = e_rtn.OL_Neck_Yaw;
            } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Neck_Pitch) > 0){
                status = e_rtn.OT_Neck_Pitch;
            } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Neck_Yaw) > 0){
                status = e_rtn.OT_Neck_Yaw;
            } else{
                status = e_rtn.Pass;
            }
            count++;
        } while ( ((SensorStatus[e_Status.NeckStatus] & e_Neck.YawBusy) | (SensorStatus[e_Status.NeckStatus] & e_Neck.PitchBusy))>0 && count < timeout_NeckCtrl && status >= 0);

        if(count > timeout_NeckCtrl) {
            Log.i(TAG,String.format("Time out with NeckStatus: %d, OCP/OLP/OTP = (%d, %d)", SensorStatus[e_Status.NeckStatus], SensorStatus[e_Status.CurrentFlag], SensorStatus[e_Status.TempFlag]));
            status = e_rtn.FailTimeout;
        }

        return status;
    }

    /**
     * Check the buffer size in MCU for sending out the position vector to MCU
     *
     * @return >0 Pass; <0 Fail
     */
    private int checkLocomotionBuffer() {
        int bufIndex = 0, status = e_rtn.Initial;
            do {
                try {
                    Thread.sleep(time_Sleep);

                    Log.i(TAG,String.format("SensorStatus[e_Status.BaseStatus]>>5: %d", SensorStatus[e_Status.BaseStatus]>>5));
                    if ( DataScienceDetectionStatus != e_BumpingStatus.Nothing ) Log.i(TAG,String.format("DataScienceDetectionStatus: %d", DataScienceDetectionStatus));

                    bufIndex = SensorStatus[e_Status.BaseStatus]>>5 ;  // The 5th~7th bits indicate the index of the buffer in MCU
                    // Check if any dropIR is triggered
                    if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                        status = e_rtn.FailDropIR_Lifted;     // All Drop_B60, Drop_L70 and Drop_R70 are detected.
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                        status = e_rtn.FailDropIR_LR70;     // Both Drop_L70 and Drop_R70 are detected.
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60)>0 ) {
                        status = e_rtn.FailDropIR_B60;
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R70)>0 ) {
                        status = e_rtn.FailDropIR_R70;
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L70)>0 ) {
                        status = e_rtn.FailDropIR_L70;
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0 ) {
                        status = e_rtn.FailDropIR_LR45;     // Both Drop_L45 and Drop_R45 are detected.
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0 ) {
                        status = e_rtn.FailDropIR_R45;
                    } else if ( (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 && (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_RegionB)>0) {
                        status = e_rtn.FailDropIR_L45;
                    } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_R) > 0) {
                        status = e_rtn.OC_Wheel_R;
                    } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OC_Wheel_L) > 0) {
                        status = e_rtn.OC_Wheel_L;
                    } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_R) > 0){
                        status = e_rtn.OL_Wheel_R;
                    } else if((SensorStatus[e_Status.CurrentFlag] & e_Status.OL_Wheel_L) > 0){
                        status = e_rtn.OL_Wheel_L;
                    } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_R) > 0) {
                        status = e_rtn.OT_Wheel_R;
                    } else if((SensorStatus[e_Status.TempFlag] & e_Status.OT_Wheel_L) > 0) {
                        status = e_rtn.OT_Wheel_L;
                    } else if(DataScienceDetectionStatus == e_BumpingStatus.Trapping){
                        status = e_rtn.Trapping;
                    } else if(DataScienceDetectionStatus == e_BumpingStatus.Bumping){
                        status = e_rtn.Bumping;
                    }else{
                        status = e_rtn.Pass;
                    }
                    // RobotAvoidanceManager
                    if (cvRequest == true) {
                        if (cvObstacle != null) {
                            setBaseTurningCoeff(cvObstacle[0], cvObstacle[1], cvObstacle[2], cvObstacle[3], cvObstacle[4]);
                            Log.i(TAG_CV, Arrays.toString(cvObstacle) + String.format("; Sonar(%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", SensorData[e_Sensor.Sonar_FL], SensorData[e_Sensor.Sonar_FC], SensorData[e_Sensor.Sonar_FR], SensorData[e_Sensor.Sonar_Left], SensorData[e_Sensor.Sonar_Right], SensorData[e_Sensor.Sonar_Rear]) +
                                    String.format("; IR_45 70(Dist/Rate): R: %.3f(%.2f), %.3f(%.2f); L: %.3f(%.2f), %.3f(%.2f); B: %.3f(%.2f)", SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70], SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70], SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
                        }
                    }
                    // To check if the Drop IR sensor triggered is false alarm.
                    if ( (status <= e_rtn.FailDropIR_B60) && (status >= e_rtn.FailDropIR_LR45) ) {
                        int OldDropIRFlag = SensorStatus[e_Status.DropIRFlag];
                        Thread.sleep(100);  // Since the update rate of drop IR sensors is 50 msec, so delay 100 msec and retrieve the status again for double confirm
                        Log.i(TAG, String.format("checkLocomotionStatus: status = %d, Old/New DropIRFlag = %d / %d; L45/70: %.3f(%.3f), %.3f(%.3f); R45/70: %.3f(%.3f), %.3f(%.3f); B60: %.3f(%.3f)",
                                status, OldDropIRFlag, SensorStatus[e_Status.DropIRFlag],
                                SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70],
                                SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70],
                                SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));
                    }
                    Log.i(TAG, String.format("Loco. Status(Status, index) = (%d, %d)", SensorStatus[e_Status.BaseStatus], bufIndex));
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }

            } while ((bufIndex > 5) && (status >= e_rtn.Initial) && (SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0);

        if ((SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0) {
            status = e_rtn.Avoidance;
        } else if ((SensorStatus[e_Status.BaseStatus] & e_Base.AntiDrop) > 0) {
            status = e_rtn.AntiDrop;
        } else if (((SensorStatus[e_Status.PathPlanningStatus] & e_Status.TimeOut) > 0) && ((SensorStatus[e_Status.BaseStatus] & e_Base.Busy) == 0)) {
            Log.i(TAG,String.format("Time out BaseStatus: %d, OCP/OLP/OTP: (%d, %d), PathPlanningStatus: %d", SensorStatus[e_Status.BaseStatus], SensorStatus[e_Status.CurrentFlag], SensorStatus[e_Status.TempFlag], SensorStatus[e_Status.PathPlanningStatus]));
            status = e_rtn.FailTimeout;
        }
        Log.i(TAG, String.format("checkLocoMotionBuffer : BaseStatus = %d ; return = %d", SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    /**
     * Check the status while docking to the station
     *
     * @return
     */
    private int checkDockingStatus() {
        short Status = 0, State, OldStatus = 0;
        int result = e_rtn.Initial;
        int SampleCount = 0;
        int timeout_goBackDocking = (int) (180.0f * 1000.0f / time_Sleep);   // timeout = 180 sec
        docking_StatusBusy = true;

        while (true) {
            SampleCount++;
            try {   // Check the process every 100 msec
                Thread.sleep(time_Sleep);

                Status = (short) SensorStatus[e_Status.DockingStatus];
                State = (short) (Status & 0x0F);      // The lower 4 bits are used to record the state machine of the docking process
                if (Status != OldStatus) {
                    OldStatus = Status;
                    Log.i(TAG, String.format("MCU DockingStatus (Status, State) = %d (Hex), %d; DockIR_L/C/R(%.0f, %.0f, %.0f)", Status, State, SensorData[e_Sensor.DockIR_Left], SensorData[e_Sensor.DockIR_Center], SensorData[e_Sensor.DockIR_Right]));
                }

                // Check state in SafetyManager
                result = mSafetyManager.checkDockingHomeSafety(mSensorInfo);
                if ( (result < e_rtn.Initial)) {      // OCP, OLP or OTP / bumping / drop
                    State = (short) result;
                    Log.i(TAG, String.format("Fail DockingStatus (Status, State, result) = %d (Hex), %d, %d", Status, State, result));
                    break;
                } else if ( !docking_StatusBusy ) {    // If the docking stop is pressed, the status will become false.
                    Log.i(TAG, "docking_StatusBusy is false! (Someone terminated the docking process!)");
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
                State = e_rtn.RemoteException;
                break;
            }
        }

        Log.i(TAG, String.format("Android DockingStatus (Status, State) = %d (Hex), %d; DockIR_L/C/R(%.0f, %.0f, %.0f)", Status, State, SensorData[e_Sensor.DockIR_Left], SensorData[e_Sensor.DockIR_Center], SensorData[e_Sensor.DockIR_Right]));
        return State;
    }

    /**
     * Check the safety status while doing remote control
     *
     * @return
     */
    private int checkRemoteControlSafety(float vx, float wz, float accTime, int dir, int AvoidMode) {

        int result = mSafetyManager.checkRemoteControlSafety(mSensorInfo);
        if (result < 0) RemoteSpecialCaseResult = result;   // For remote control, safety special case
        Log.i(TAG, String.format("dir = %d, vx = %.3f, wz = %.3f, FrontObFlag = %b, RearObFlag = %b, SpecialCase: %d, result = %d; Sonar(FL/FC/FR/Rear): %.3f, %.3f, %.3f, %.3f; DropIR: %d",
                dir, vx, wz, RemoteControlFrontSafety, RemoteControlRearSafety, RemoteSpecialCaseResult, result, mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR], mSensorInfo.SensorData[e_Sensor.Sonar_Rear], mSensorInfo.SensorStatus[e_Status.DropIRFlag]));


        try {
            if (( !RemoteControlFrontSafety && vx > 0 ) || ( !RemoteControlRearSafety && vx < 0 )) { // Avoidance special case
                Log.i(TAG, String.format("Remote control safety special case"));
                Stop(e_MotorNo.AllWheel, RemoteCtrlBaseStopTime);
                return RemoteSpecialCaseResult;
            } else if (( !RemoteControlFrontSafety || !RemoteControlRearSafety) && (wz > 0 || wz < 0)) {
                vx = 0;
            } else if ( (result <= e_rtn.OT_Neck_Yaw && result >= e_rtn.OL_All) || (result == e_rtn.FailDropIR_Lifted)) {      // If OCP, OLP or OTP is triggered, the process should be terminated and stopped
                RemoteControlFrontSafety = false;
                RemoteControlRearSafety = false;
                Stop(e_MotorNo.All, RemoteCtrlBaseStopTime);
                return result;
            } else if ( result == e_rtn.Trapping || result == e_rtn.Bumping) {      // Try to recover from the bumping state
                if (vx > 0) {
                    if (RecoverBumpingFinish) {
                        result = recoverFromBumping(result);
                        if (result != e_rtn.Bumping_RecoverFail)
                            RecoverBumpingFinish = true;
                    }
                    RemoteControlFrontSafety = false;
                }
                else if (vx < 0) {
                    Stop(e_MotorNo.All, RemoteCtrlBaseStopTime);
                    RemoteControlRearSafety = false;
                }
                return result;
            } else if ( result == e_rtn.Avoidance) {
                if (vx > 0) RemoteControlFrontSafety = false;
                else if (vx < 0) RemoteControlRearSafety = false;

                if (vx > 0 || vx < 0) return result;
            } else if ( result < e_rtn.Initial) { // AntiDrop
                if (result == e_rtn.FailDropIR_B60){
                    if ( ((wz > 0 || wz < 0) && vx == 0) || vx < 0 ) {
                        RemoteControlRearSafety = false;
                        return result;
                    }
                }else if (result == e_rtn.FailDropIR_Lifted){ // Lift
                    RemoteControlFrontSafety = false;
                    RemoteControlRearSafety = false;
                    return result;
                }else{ // L/R45, L/R70
                    if (vx > 0){
                        RemoteControlFrontSafety = false;
                        return result;
                    }
                }
            }
            else {  //result = e_rtn.Pass
                if (vx > 0) RemoteControlRearSafety = true;
                else if (vx < 0) RemoteControlFrontSafety = true;
            }
        } catch (RemoteException e) {
            e.printStackTrace();
            return e_rtn.RemoteException;
        }

        Log.i(TAG, String.format("remoteCtrlBase(%d, %d); (vx, wz) = (%.3f, %.3f)", dir, AvoidMode, vx, wz));

        return setTaskSpaceVel(vx, wz, accTime, AvoidMode);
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
        Log.i(TAG,String.format("There is a cliff in front of me"));
        float RotateSpeed = 0.75f, turnDir = 1;
        float[] CmdData = {0.2f, 0.2f};
        short Volume = 1, Index = 0, count = 0, timeout_AntiDrop = 48;   // 3.1415/RotateSpeed = 4.2 sec = 42*100. However, due to the acceleration, the time interval is extended to 4.8 sec
        float[] targetPose = new float[]{-BackwardDist, 0, 0};

        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        if ( status==e_rtn.FailDropIR_L70 || status==e_rtn.FailDropIR_LR70 || status==e_rtn.FailDropIR_L45 || status==e_rtn.FailDropIR_LR45 ) {
            turnDir = -1;   // CW
        }   // else ( status== e_rtn.FailDropIR_R70 ) turnDir = 1;

        try {
            Thread.sleep(2000);
            if (sendCommand(MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                sendCommand(relMoveTo(Volume, Index, targetPose, e_AvoidMode.ByPass));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
            }
            Thread.sleep(1000);

            // To avoid a situation that robot can't move backward
            if((SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0){
                Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                status = e_rtn.FailDropIR_RecoverFail;
            }else{
                // Rotate the base in opposite of DropIR_L/R70 until L/R45 are not triggered or timeout (about 180 degrees).
                ctrlBaseVelBridge(0, turnDir*RotateSpeed, 1);               //
                while( ((SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 || (SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 ) && count<timeout_AntiDrop){
                    count++;
                    Thread.sleep(100);
                }
                Log.i(TAG,String.format("Recover & Stop"));
                Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                if (sendCommand(MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                    sendCommand(relMoveTo(Volume, Index, new float[] {0, 0, (float) (turnDir*Math.toRadians(RotateAngle))}, (short) 0));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
                }
            }

        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        Log.i(TAG,String.format("Recover from FailDropIR: %d; L45/70: %.3f(%.3f), %.3f(%.3f); R45/70: %.3f(%.3f), %.3f(%.3f); B60: %.3f(%.3f)", status,
                SensorData[e_Sensor.DropIR_Dist_L45], SensorData[e_Sensor.DropIR_Rate_L45], SensorData[e_Sensor.DropIR_Dist_L70], SensorData[e_Sensor.DropIR_Rate_L70],
                SensorData[e_Sensor.DropIR_Dist_R45], SensorData[e_Sensor.DropIR_Rate_R45], SensorData[e_Sensor.DropIR_Dist_R70], SensorData[e_Sensor.DropIR_Rate_R70],
                SensorData[e_Sensor.DropIR_Dist_B60], SensorData[e_Sensor.DropIR_Rate_B60]));

        CmdData = new float[]{0.5f, 0.5f};
        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        return status;
    }
	
    private int recoverFromBumping(int status) throws RemoteException {
        RecoverBumpingFinish = false;

        Log.i(TAG, String.format("I hit something!"));
        short Volume = 1, Index = 0;
        float[] CmdData = {0.2f, 0.2f};     // Limit the backward speed as 0.2 m/s
        float[] targetPose = new float[]{-BackwardDist, 0, 0};
        Stop(e_MotorNo.AllWheel, 0.1f);
        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        try {
            Thread.sleep(2000);
            if (sendCommand(MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                sendCommand(relMoveTo(Volume, Index, targetPose, e_AvoidMode.ByPass));   // Disable the obstacle avoidance for preventing from interfering the backward movement.
            }
            Thread.sleep(1000);
            if((SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0){
                Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                status = e_rtn.Bumping_RecoverFail;
            }
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        CmdData = new float[]{0.5f, 0.5f};
        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        DataScienceDetectionStatus = e_BumpingStatus.Nothing;
        return status;
    }

    private void clearNeckProtectionFlag(){
        if((SensorStatus[e_Status.CurrentFlag] & 0x33) > 0){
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
    }

    private void clearWheelProtectionFlag(){
        DataScienceDetectionStatus = e_BumpingStatus.Nothing;

        if((SensorStatus[e_Status.CurrentFlag] & 0xCC) > 0){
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
    }


    private void clearProtection(boolean NeckFlag, boolean BaseFlag) {
        int CmdID = e_CmdID.Vendor;

        try {
            if ( mSensorInfo.SensorStatus[e_Status.CurrentFlag]>0 || mSensorInfo.SensorStatus[e_Status.TempFlag]>0 ) {      // Only execute while any OCP/OLP/OTP flag at neck or base is raised.
                for ( byte type = 0; type < 3; type++) {                                            // type = 0 (OCP), 1 (OLP), 2 (OTP)
                    if (NeckFlag) {
                        byte[] CmdData = {0, 3, 0, 1, 2, type, 3, 0, 0, 0};                         // 0x03 for yaw and pitch bits (0x01 and 0x02)
                        directSendBridge(CmdID, CmdData.length, CmdData);
                    }
                    if (BaseFlag) {
                        byte[] CmdData = {0, 3, 0, 1, 2, type, 12, 0, 0, 0};                        // 0x12 for left- and right-wheel bits (0x04 and 0x08)
                        directSendBridge(CmdID, CmdData.length, CmdData);
                    }
                }
            }
        }catch (RemoteException e) {
            e.printStackTrace();
        }

        // Sleep 20 ms for making sure that the status is updated and clear after the command is sent.
        try {
            Thread.sleep(20);   // TODO: Check if 20 ms is enough or not
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }


    public void sendMapToAstarPathPlanning(ArrayList<Uri> uri){
        mAstarPathPlanning.setUriList(uri);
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

    public String cmdBytesToHex(short CmdID, short[] CmdData) {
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


    /**
     * aa55 + LengthByte + (CmdID + CmdSize + CmdData) + CheckSum, where CheckSum = bytesToHex( XOR(textCommandPacket) ).substring(6, 8)
     *
     * @param CmdPacket
     * @return e_rtn
     */
    private int sendCommand(String CmdPacket) {
        String LengthByte = mMotionUtil.bytesToHex( (ByteBuffer.allocate(4).putInt(CmdPacket.length()/2).array()) ).substring(6, 8);    // Only take the last two byte, that is, 0xFFFFFFFF -> 0xFF
        String textCommandPacket = LengthByte + CmdPacket;
        String sendCommandPacket = "aa55" + textCommandPacket + mMotionUtil.bytesToHex( mMotionUtil.CheckSum(textCommandPacket) ).substring(6, 8);
        try {
            motionAPIRobotControlManager.writeCommand(mMotionUtil.hexStringToByteArray(sendCommandPacket));
            Log.d(TAG, "--sendCommand()--> Success: " + sendCommandPacket);
            return e_rtn.Pass;
        } catch(Exception e) {
            Log.d(TAG, "--sendCommand()--> failed: " + sendCommandPacket);
            return e_rtn.FailSendCmdData;
        }
    }

    /**
     * Insert a initial point to let the robot face to the first target point (for submap function)
     * Conditions that don't insert initial point
     * 1. Distance of target point is shorter than 0.04 m
     * 2. Volume is 1, distance is shorter than 0.09 m, and angle is larger than 90 degree
     */
    private float MOVE_BACKWARD_ANGLE = (float) Math.toRadians(90.0f);
    private float MOVE_BACKWARD_DIST = 0.09f;
    private float STOP_CONDITION_DIST = 0.04f;
    private int insertInitialPointSubmap(List<Path2D> rel_seg_path) {
        if (rel_seg_path.size() > 0) {
            float dist = (float) Math.sqrt(rel_seg_path.get(0).x * rel_seg_path.get(0).x + rel_seg_path.get(0).y * rel_seg_path.get(0).y);
            if (dist >= STOP_CONDITION_DIST) {
                float pt_angle = (float) (Math.atan2(rel_seg_path.get(0).y, rel_seg_path.get(0).x));
                if (dist <= MOVE_BACKWARD_DIST && Math.abs(pt_angle) > MOVE_BACKWARD_ANGLE) {
                    if(rel_seg_path.size() > 1) {
                        rel_seg_path.add(0, new Path2D(0.0f, 0.0f, pt_angle, rel_seg_path.get(0).Mode, rel_seg_path.get(0).sessionID, rel_seg_path.get(0).submapID));
                        return 1;
                    }else {
                        // Condition 2
                        return -2;
                    }
                }else {
                    rel_seg_path.add(0, new Path2D(0.0f, 0.0f, pt_angle, rel_seg_path.get(0).Mode, rel_seg_path.get(0).sessionID, rel_seg_path.get(0).submapID));
                    return 1;
                }
            } else {
                // Condition 1
                return -1;
            }
        }
        return 0;
    }

    private int blockNonsenseCommand(float x, float y, float theta){
        int result = e_rtn.Initial;
        short x_Cmd = (short) (MCU_unit_M*x), y_Cmd = (short) (MCU_unit_M*y), theta_Cmd = (short) (MCU_unit_Deg*theta);
        if(Math.abs(x_Cmd) >= Short.MAX_VALUE-1 || Math.abs(y_Cmd) >= Short.MAX_VALUE-1 || Math.abs(theta_Cmd) >= Short.MAX_VALUE-1) {
            Log.i(TAG,String.format("The input command is overflow!"));
            result = e_rtn.FailOverflow;
        } else {
            float distance_Cmd = (float) Math.sqrt(x * x + y * y);
            if(distance_Cmd <= RobotSpec.distance_min && Math.abs(theta) <= RobotSpec.angle_min) {
                Log.i(TAG,String.format("The input command is too small!"));
                result =  e_rtn.BlockCommand;
            }
            else result = e_rtn.Pass;
        }
        return result;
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
            SensorData[e_Sensor.TimeStamp] = (float) event.timestamp*0.001f;      // The type of event.timestamp is long
            SensorData[e_Sensor.DropIR_Dist_B60] = event.values[0];    // Distance of the drop IR
            SensorData[e_Sensor.DropIR_Dist_R70] = event.values[1];
            SensorData[e_Sensor.DropIR_Dist_R45] = event.values[2];
            SensorData[e_Sensor.DropIR_Dist_L70] = event.values[3];
            SensorData[e_Sensor.DropIR_Dist_L45] = event.values[4];
            SensorData[e_Sensor.DropIR_Rate_B60] = event.values[5];     // Reflection rate of the drop IR (mcps)
            SensorData[e_Sensor.DropIR_Rate_R70] = event.values[6];
            SensorData[e_Sensor.DropIR_Rate_R45] = event.values[7];
            SensorData[e_Sensor.DropIR_Rate_L70] = event.values[8];
            SensorData[e_Sensor.DropIR_Rate_L45] = event.values[9];

            mSensorInfo = mSensorInfo.updateSensorInfo(SensorData, SensorStatus, FirmwareInfo, DataScienceDetectionStatus);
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
        } else if (event.sensor.getType() == e_SensorManager.TYPE_WHEEL_ENCODER) {  // Wheel position in degree
            SensorData[e_Sensor.LeftWheelEnc] = event.values[0];
            SensorData[e_Sensor.RightWheelEnc] = event.values[1];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_NECK_ENCODER) {   // Neck position in degree
            SensorData[e_Sensor.NeckYawEnc] = event.values[0];
            SensorData[e_Sensor.NeckPitchEnc] = event.values[1];
        } else if (event.sensor.getType() == e_SensorManager.TYPE_ODOMETRY) {
            SensorData[e_Sensor.Odometry_X] = event.values[0];
            SensorData[e_Sensor.Odometry_Y] = event.values[1];
            SensorData[e_Sensor.Odometry_Theta] = event.values[2];  // radians
        } else if (event.sensor.getType() == e_SensorManager.TYPE_AVOID_TARGET) {
            SensorData[e_Sensor.AvoidTarget_X] = event.values[0];
            SensorData[e_Sensor.AvoidTarget_Y] = event.values[1];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_BODY_ACCELEROMETER_RAW) {
            SensorData[e_Sensor.AccelBody_X] = event.values[0];                     // Accelerometer in m/s^2
            SensorData[e_Sensor.AccelBody_Y] = event.values[1];
            SensorData[e_Sensor.AccelBody_Z] = event.values[2];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_BODY_GYROSCOPE_RAW) {
            SensorData[e_Sensor.GyroBody_X] = event.values[0];                      // Gyroscope in rad/s
            SensorData[e_Sensor.GyroBody_Y] = event.values[1];
            SensorData[e_Sensor.GyroBody_Z] = event.values[2];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_MOTOR) {
            SensorData[e_Sensor.MotorCurrent_Yaw] = event.values[0];
            SensorData[e_Sensor.MotorCurrent_Pitch] = event.values[1];
            SensorData[e_Sensor.MotorCurrent_LeftWheel] = event.values[2];
            SensorData[e_Sensor.MotorCurrent_RightWheel] = event.values[3];
            SensorData[e_Sensor.MotorPWM_Yaw] = event.values[4];
            SensorData[e_Sensor.MotorPWM_Pitch] = event.values[5];
            SensorData[e_Sensor.MotorPWM_LeftWheel] = event.values[6];
            SensorData[e_Sensor.MotorPWM_RightWheel] = event.values[7];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_DOCK_IR) {
            SensorData[e_Sensor.DockIR_Right] = event.values[0];
            SensorData[e_Sensor.DockIR_Center] = event.values[1];
            SensorData[e_Sensor.DockIR_Left] = event.values[2];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_NECK_TRAJECTORY) {   // Ref. trajectory of yaw and pitch in rad
            SensorData[e_Sensor.RefTraj_Yaw] = event.values[0];
            SensorData[e_Sensor.RefTraj_Pitch] = event.values[1];
        } else if (event.sensor.getType() == Sensor.TYPE_ROBOT_WHEEL_TRAJECTORY) {
            SensorData[e_Sensor.RefSpeed_LeftWheel] = event.values[0];              // Ref. speed of wheels in m/s
            SensorData[e_Sensor.RefSpeed_RightWheel] = event.values[1];
        }
        // Justin debug
        if (LogOdometryOn) {
            if (System.currentTimeMillis() - timeStamp_Debug > 1000) {
                timeStamp_Debug = System.currentTimeMillis();
                Log.i(TAG, String.format("Changed -- onSensorChanged Odometry_X: %3.3f Odometry_Y: %3.3f Odometry_Theta: %3.3f ", SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], Math.toDegrees(SensorData[e_Sensor.Odometry_Theta])));
            }
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }

    // Initialize Sensor Manager
    // Sensors
    Sensor mCap, mSonar, mDropIR, mOdometry, mNeckEncoder, mWheelEncoder, mAvoidTarget;
    Sensor mAccelerometerRaw, mGyroscopeRaw, mMotor, mDockIR, mNeckTrajectory, mWheelTrajectory;
    public void initSensorManager() {

        mCap = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_CAPACITY);
        mDropIR = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_DROP_LASER);
        mSonar = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_SONAR);
        mOdometry = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_ODOMETRY);
        mNeckEncoder = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_NECK_ENCODER);
        mWheelEncoder = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_WHEEL_ENCODER);
        mAvoidTarget = motionAPISensorManager.getDefaultSensor(e_SensorManager.TYPE_AVOID_TARGET);
        mAccelerometerRaw = motionAPISensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_BODY_ACCELEROMETER_RAW);
        mGyroscopeRaw = motionAPISensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_BODY_GYROSCOPE_RAW);
        mMotor = motionAPISensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_MOTOR);
        mDockIR = motionAPISensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_DOCK_IR);
        mNeckTrajectory = motionAPISensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_NECK_TRAJECTORY);
        mWheelTrajectory = motionAPISensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_WHEEL_TRAJECTORY);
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
        motionAPISensorManager.registerListener(this, mAccelerometerRaw, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mGyroscopeRaw, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mMotor, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mDockIR, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mNeckTrajectory, SensorManager.SENSOR_DELAY_FASTEST);
        motionAPISensorManager.registerListener(this, mWheelTrajectory, SensorManager.SENSOR_DELAY_FASTEST);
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
                case DropIRtype:
                    size = 1;
                    count = 45;
                    arr = new byte[]{mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i]|1<<5; // 1<<5: receive checking flag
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
                        "FW.No: %d.%d.%d.%d, Limit: %d.%d.%d.%d.%d.%d, Offset: %d.%d.%d.%d, PID: %d.%d.%d.%d.%d.%d.%d.%d, DropIR.type: %d",
                (float) mSensorStatus[e_Status.TimeStamp]/1000,
                mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.BatteryStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.PathPlanningStatus], mSensorStatus[e_Status.ExceedVelBound],
                Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckPitchEnc]),
                mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                mSensorData[e_Sensor.AvoidTarget_X], mSensorData[e_Sensor.AvoidTarget_Y],
                mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right],
                mFirmwareInfo[e_MCUIndex.Firmware0], mFirmwareInfo[e_MCUIndex.Firmware1], mFirmwareInfo[e_MCUIndex.Firmware2], mFirmwareInfo[e_MCUIndex.Firmware3], mFirmwareInfo[e_MCUIndex.Limit0], mFirmwareInfo[e_MCUIndex.Limit1], mFirmwareInfo[e_MCUIndex.Limit2], mFirmwareInfo[e_MCUIndex.Limit3], mFirmwareInfo[e_MCUIndex.Limit4], mFirmwareInfo[e_MCUIndex.Limit5], mFirmwareInfo[e_MCUIndex.Offset0], mFirmwareInfo[e_MCUIndex.Offset1], mFirmwareInfo[e_MCUIndex.Offset2], mFirmwareInfo[e_MCUIndex.Offset3], mFirmwareInfo[e_MCUIndex.PID0], mFirmwareInfo[e_MCUIndex.PID1], mFirmwareInfo[e_MCUIndex.PID2], mFirmwareInfo[e_MCUIndex.PID3],
                mFirmwareInfo[e_MCUIndex.PID4], mFirmwareInfo[e_MCUIndex.PID5], mFirmwareInfo[e_MCUIndex.PID6], mFirmwareInfo[e_MCUIndex.PID7], mFirmwareInfo[e_MCUIndex.DropIRInfo]));
    }

    // RobotAvoidanceManager
    public void setObstacle(float[] inputs) {
        cvObstacle = inputs;
    }
}
