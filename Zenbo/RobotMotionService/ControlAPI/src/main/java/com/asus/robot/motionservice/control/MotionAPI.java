package com.asus.robot.motionservice.control;

import android.content.Context;
import android.content.Intent;
import android.net.Uri;
import android.os.RemoteException;
import android.util.Log;
import android.widget.TableRow;

import com.asus.robot.motionservice.control.Class.Path2D;
import com.asus.robot.motionservice.control.Class.Pose2D;
import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Class.RobotStatus;
import com.asus.robot.motionservice.control.Class.SessionID;
import com.asus.robot.motionservice.control.Class.SubmapID;
import com.asus.robot.motionservice.control.Class.cvPose3D;
import com.asus.robot.motionservice.control.Constant.e_AvoidMode;
import com.asus.robot.motionservice.control.Constant.e_Base;
import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_Docking;
import com.asus.robot.motionservice.control.Constant.e_Encoder;
import com.asus.robot.motionservice.control.Constant.e_MCUPara;
import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.Constant.e_Neck;
import com.asus.robot.motionservice.control.Constant.e_RemoteControl;
import com.asus.robot.motionservice.control.Constant.e_SafetyManager;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_SetPara;
import com.asus.robot.motionservice.control.Constant.e_SpecificAction;
import com.asus.robot.motionservice.control.Constant.e_Status;
import com.asus.robot.motionservice.control.Constant.e_rtn;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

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
public class MotionAPI {
    private final static String TAG = "MotionAPI";
    private final static String TAG_CV = "MotionAPI_CV";

    // for sendBroadcast(intent);
    private Context context;
    private int HardwareID = -1;

    public Context getContext() {
        return this.context;
    }
    public void setHardwareID(int HardwareID) {
        this.HardwareID = HardwareID;
    }

    public void setContext(Context context) {
        this.context = context;
        this.mSpecificAction.setContext(context);
        // this.mParameterXML.setContext(context);
        this.mAstarPathPlanning.setContext(context);
    }

    public Object syncObject = new Object();

    SafetyManager mSafetyManager = new SafetyManager();
    public RobotSendCommand mRobotSendCommand = new RobotSendCommand();
    public RobotSensorManager mRobotSensorManager = new RobotSensorManager();
    SpecificAction mSpecificAction = new SpecificAction();
    TrajectoryPlanning mTrajectoryPlanning = new TrajectoryPlanning();
    // ParameterXML mParameterXML = new ParameterXML();
    AstarPathPlanning mAstarPathPlanning = new AstarPathPlanning();
    RobotStatus mRobotStatus = new RobotStatus();
    MotionUtil mMotionUtil = new MotionUtil();
    TrackFollowUser mTrackFollowUser = new TrackFollowUser();
    TrackFollowUser15 mTrackFollowUser15 = new TrackFollowUser15();

    private int NeckStopFlag = 0, CanStopFlag = 0;
    private boolean baseStopFlag = false; //Stop flag for base control vel

    private boolean CanStopWait = false;
    private static float[] JointAngle = {0, 0};   // e_Encoder
    private final static String VersionNO = "Version Number:1.1.6.1";
    public final static int BUMP_MSG = 1;
    public final static int BUMP_SENSOR = 2;
    public static final int sampleTime = 100;   // Sampling Time for the sensor updated rate : 20 msec

    /**
     * Parse data packet recevied from MCU. Note that "aa55"
     * TimeStamp, DropIRFlag, SonarFlag, currentFlag, TempFlag, NeckStatus, BaseStatus, BatteryStatus
     * LeftWheelEnc, RightWheelEnc, NeckYawEnc, NeckPitchEnc,
     */
    private short[] index = {5, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
    private short[] dataLength = {4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

    // Mobile base remote control
    public static float VelYaw = 0, VelPitch = 0, vx = 0, wz = 0;
    private static boolean RemoteControlFrontSafety = true;
    private static boolean RemoteControlRearSafety = true;
    private static boolean RecoverBumpingFinish = true;
    private static int previousResult = e_rtn.Pass;

    // Head task space parameters
    private float p00 = 1644, p10 = 0, p01 = -24.88f, p20 = 0.01181f, p11 = 0, p02 = 0.1341f, p21 = (float) (-8.121 * Math.pow(10, -5)), p12 = 0, p03 = (float) (-2.41 * Math.pow(10, -4));
    public static final float alpha = (float) (-17.5 * (Math.PI) / 180.0);
    public static final float panel_x = 87, panel_z = 71.04f, neck_x = 46, neck_z = 136.43f, PosY_Up = 111.40f, PosY_Down = -111.40f, PosZ_Up = 255.7f, PosZ_Down = 190.05f;


    // Global value for changing the avoidance mode by int AvoidMode = (gAvoidMode ? e_AvoidMode.Normal : e_AvoidMode.ByPass);        // Turn on the avoidance and anti-dropping mechanisms as default
    private final static int gAvoidMode = (int) e_AvoidMode.Normal;        // Only for remoteCtrlBase, basePosCtrl. For 12/21 demo, this value is set as ByPass as default; For product, this should be Normal.
    private static short gAvoidanceMode = e_AvoidMode.Normal;    // Only for relMoveTo, goFromAToB
    private final static float gridWidth = 0.05f;                // The width of each grid in the SLAM map (50 mm)
    private final static int time_Sleep = 100;                // Thread.sleep(time_sleep) = 100 msec
    private final static int timeout_map = 100;    // receive map uri from sampling service 40 * 10 = 400(ms)
    private final static int timeout_NeckCtrl = 400;
    private final static int RESPONDING_TIME = 3000; // OLP detect time
    private final static int MCU_UNIT_M = 1000, MCU_UNIT_DEG = 10, MCU_UNIT_MSEC = 1000;
    public static boolean docking_StatusBusy = false;
    private boolean isDockingMoveForwardError = false;
    private boolean isRobotLifted = false;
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

    // Docking retry times
    private int dockingRetryTimes = 2;

    /**
     * Basic functions, including remoteCtrlNeck and remoteCtrlBase
     */

    /**
     * Stop the motor absolutely according to the MotorNo
     *
     * @param motorNo defined in "e_MotorNo"
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    public int StopBridge(int motorNo, float stopTime) throws RemoteException {
        return Stop(motorNo, stopTime);
    }

    private int Stop(int motorNo, float stopTime) throws RemoteException {
        baseStopFlag = true;
        int result = e_rtn.Initial;
        Log.i(TAG, String.format("Stop(motorNo, stopTime) = (%d, %.3f)", motorNo, stopTime));
        clearProtection(true, true);
        enableAntiDroppingForMotion((byte) 5, true); // enable all drop sensors in motion layer

        switch (motorNo) {
            case e_MotorNo.ReleaseNeck:
                result = mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(e_CmdID.Vendor, new short[]{9 << 8 | 2}));    // Release neck joints : 0x25, 2, 9 (Byte)
                mRobotStatus.setNeckJointSPD(new float[]{0, 0});
                break;
            case e_MotorNo.ReleaseBase:
                if (docking_StatusBusy) docking_StatusBusy = false;
                vx = wz = 0;
                result = mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(e_CmdID.Vendor, new short[]{9 << 8 | 1}));    // Release base joints : 0x25, 1, 9
                mRobotStatus.setBaseJointSPD(new float[]{0, 0});
                break;
            case e_MotorNo.All:     // For simplicity, switch the order of AllNeck and AllWheel, and take off the "break;". By doing this way, AllNeck case will be executed.
                if (docking_StatusBusy == true && isDockingMoveForwardError == false) {
                    docking_StatusBusy = false;
                }
                vx = wz = 0;        // The case of e_MotorNo.AllWheel
                result = setTaskSpaceVel(0, 0, stopTime, e_AvoidMode.Normal);        // mRobotStatus.setBaseJointSPD(new float[] {0, 0});
            case e_MotorNo.AllNeck:
                result = mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(e_CmdID.NeckVelCtrl, new short[]{0, 0, (short) (stopTime * MCU_UNIT_MSEC), (short) (stopTime * MCU_UNIT_MSEC)}));
                VelYaw = VelPitch = 0;
                NeckStopFlag = 1;
                long startTimeStamp = System.currentTimeMillis();

                try {   // Update the current position for the neck joints
                    Thread.sleep((short) (stopTime * MCU_UNIT_MSEC));
                    while (((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.NeckStatus]) & (e_Neck.YawBusy | e_Neck.PitchBusy)) > 0 &&
                            (System.currentTimeMillis() - startTimeStamp) < (3000 + stopTime * MCU_UNIT_MSEC)) // In case, OCP/OLP/OTP issue makes the busy flag not cleaned, so timeout mechanism with 3000 msec is added.
                        Thread.sleep(time_Sleep / 2);
                    NeckStopFlag = 0;   // Reset the flag as 0 for the following process.
                    Log.i(TAG, String.format("This stop process takes %d msec.", System.currentTimeMillis() - startTimeStamp));

                    JointAngle = new float[]{mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]};
                    mRobotStatus.setNeckJointPose(JointAngle);
                    mRobotStatus.setNeckJointSPD(new float[]{0, 0});
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
                break;
            case e_MotorNo.AllWheel:
                if (docking_StatusBusy == true) docking_StatusBusy = false;
                vx = wz = 0;
                RemoteControlFrontSafety = true;
                RemoteControlRearSafety = true;
                result = setTaskSpaceVel(0, 0, stopTime, e_AvoidMode.Normal);        // mRobotStatus.setBaseJointSPD(new float[] {0, 0});
                previousResult = e_rtn.Pass; // for checkRemoteControl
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
        return remoteCtrlBase(dir, AvoidMode);
    }

    public int remoteCtrlBase(int dir, int AvoidMode) {
        Log.i(TAG, String.format("remoteCtrlBase(dir, AvoidMode) = (%d, %d)", dir, AvoidMode));
        float stepVX = 0.025f, stepWZ = 0.314f;
        float maxWZ = RobotSpec.Vmax / RobotSpec.WHEELBASEBy2_m;   // maxWZ = maxVX/WHEELBASEBy2_m = 0.5/0.10735 = 4.65766185
        float accTime = 0.2f;  // add the choice of the time, if want to use default, fill 200.

        int result = checkRemoteControlSafety(dir, vx, wz, accTime, AvoidMode);

        if (result > e_rtn.Initial || dir == e_RemoteControl.Stop) {
            switch (dir) {
                case e_RemoteControl.Forward:       // Speed up
                    if (vx < RobotSpec.Vmax)    // max. velocity = 400 mm/sec
                        vx += stepVX;
                    wz = 0;
                    break;
                case e_RemoteControl.Backward:     // Slow down
                    if (vx > -(0.4 * RobotSpec.Vmax))    // The backward speed is limited by -0.2 m/sec because of the safety distance for Drop IR B60.
                        vx -= stepVX;
                    wz = 0;
                    break;
                case e_RemoteControl.TurnLeft:     // Turn left
                    if (wz < maxWZ)   // max. spin speed = 360 deg/sec
                        wz += stepWZ;   //
                    break;
                case e_RemoteControl.TurnRight:     // Turn right
                    if (wz > -maxWZ)
                        wz -= stepWZ;
                    break;
                default:    // Stop
                    vx = 0;
                    wz = 0;

                    RemoteControlFrontSafety = true;
                    RemoteControlRearSafety = true;
                    clearProtection(true, true);    // All motors at neck and base are cleaned.
                    baseStopFlag = true;
                    previousResult = e_rtn.Pass; // for checkRemoteControl
                    break;
            }
        } else return result; // result < e_rtn.Initial

        return setTaskSpaceVel(vx, wz, accTime, AvoidMode);
    }

    /**
     * Check the safety status while doing remote control
     *
     * @return >0 Pass; <0 Fail
     */
    private int checkRemoteControlSafety(int dir, float vx, float wz, float accTime, int AvoidMode) {
//        int result = mSafetyManager.checkRemoteControlSafety(mRobotSensorManager.mSensorInfo);
        int result = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.REMOTE_CTRL_BASE);
        if (AvoidMode == e_AvoidMode.ByPass && result == e_rtn.Avoidance)
            result = e_rtn.Pass; // Filter Normal-avoid mode caused by Stop function called from coordinator
        if (result < e_rtn.Initial) {
            previousResult = result; // Previous error result

            Log.i(TAG, String.format("checkRemoteControlSafety(dir, vx, wz, accTime, AvoidMode) = (%d, %.3f, %.3f, %.3f, %d); (FrontObFlag, RearObFlag, previousResult, result) = (%b, %b, %d, %d)",
                    dir, vx, wz, accTime, AvoidMode, RemoteControlFrontSafety, RemoteControlRearSafety, previousResult, result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
        }

        try { // RemoteControlFrontSafety and RemoteControlRearSafety are used to hang on the error status to prevent network delay
            if (((!RemoteControlFrontSafety && vx > 0) || (!RemoteControlRearSafety && vx < 0))) {
                Log.i(TAG, String.format("Remote control hang on the error status..."));
                setTaskSpaceVel(0, 0, 0.5f, AvoidMode);
                return previousResult;
            } else if ((!RemoteControlFrontSafety || !RemoteControlRearSafety) && (wz > 0 || wz < 0)) {
                vx = 0;
            } else if ((result <= e_rtn.OT_Neck_Yaw && result >= e_rtn.OL_All) || (result == e_rtn.FailDropIR_Lifted)) {      // If OCP, OLP or OTP is triggered, the process should be terminated and stopped
                RemoteControlFrontSafety = false;
                RemoteControlRearSafety = false;
                setTaskSpaceVel(0, 0, 0.5f, AvoidMode);
                return result;
            } else if (result == e_rtn.Trapping || result == e_rtn.Bumping) {      // Try to recover from the bumping state
                if (vx > 0) {
                    if (RecoverBumpingFinish) {
                        result = recoverFromBumping(result);
                        if (result != e_rtn.Bumping_RecoverFail)
                            RecoverBumpingFinish = true;
                    }
                    RemoteControlFrontSafety = false;
                } else if (vx < 0) {
                    setTaskSpaceVel(0, 0, 0.5f, AvoidMode);
                    RemoteControlRearSafety = false;
                }
                return result;
            } else if (result == e_rtn.Avoidance) {
                if (vx > 0) RemoteControlFrontSafety = false;
                else if (vx < 0) RemoteControlRearSafety = false;

                if (vx > 0 || vx < 0) return result;
            } else if (result < e_rtn.Initial) { // AntiDrop
                if (result == e_rtn.FailDropIR_B60) {
                    if (((wz > 0 || wz < 0) && vx == 0) || vx < 0) {
                        RemoteControlRearSafety = false;
                        return result;
                    }
                } else if (result == e_rtn.FailDropIR_Lifted) { // Lift
                    RemoteControlFrontSafety = false;
                    RemoteControlRearSafety = false;
                    return result;
                } else { // L/R45, L/R70
                    if (vx > 0) {
                        RemoteControlFrontSafety = false;
                        return result;
                    }
                }
            } else {  //result = e_rtn.Pass
                if (vx > 0) RemoteControlRearSafety = true;
                else if (vx < 0) RemoteControlFrontSafety = true;
            }
        } catch (RemoteException e) {
            e.printStackTrace();
            return e_rtn.RemoteException;
        }

        return e_rtn.Pass;
    }

    /**
     * Remote-control the velocity of the neck in yaw and pitch. Execute this function more than one time will increase the speed.
     * The vx is linear_velocity in (m/s), wz is angular_velocity (rad/s)
     * max. velocity is limited by 0.40 m/sec, and the max. rotational speed is limited by 3.14 rad/sec
     *
     * @param yawVel   Velocity in yaw
     * @param pitchVel Velocity in pitch
     * @return true/false
     */
    public int ctrlNeckVelBridge(float yawVel, float pitchVel) throws RemoteException {
        float AccTime = 0.5f;     // Add the argument of acceleration interval, if want to use default, fill 0.2 sec.
        return mRobotSendCommand.sendCommand(ctrlNeckVel(yawVel, AccTime, pitchVel, AccTime));
    }

    private String ctrlNeckVel(float mYawVel, float mYawTime, float mPitchVel, float mPitchTime) {

        // Stop if the angle in yaw or pitch is out of the mechanical limitation. Note that due to control accuracy, 0.5 degree is added
        if ((mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc] >= (RobotSpec.maxYawAngle - Math.toRadians(0.5f)) && mYawVel > 0) || (mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc] <= (RobotSpec.minYawAngle + Math.toRadians(0.5f)) && mYawVel < 0)) {
            VelYaw = 0;     // if ( YawAngle>= RobotSpec.maxYawAngle ) but mYawVel <0, the neck should be rotated
            Log.i(TAG, String.format("ctrlNeckVel unreasonable: mYawVel(%.3f), VelYaw(%.3f), NeckYawEnc(%.3f), maxYawAngle(%.3f)", mYawVel, VelYaw, mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc], RobotSpec.maxYawAngle));
        } else
            VelYaw = mMotionUtil.Bound(mYawVel, -RobotSpec.maxYawVel, RobotSpec.maxYawVel);

        if ((mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc] >= (RobotSpec.maxPitchAngle - Math.toRadians(0.5f)) && mPitchVel > 0) || (mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc] <= (RobotSpec.minPitchAngle + Math.toRadians(0.5f)) && mPitchVel < 0)) {
            VelPitch = 0;
            Log.i(TAG, String.format("ctrlNeckVel unreasonable: mPitchVel(%.3f), VelPitch(%.3f), NeckPitchEnc(%.3f), maxPitchAngle(%.3f)", mPitchVel, VelPitch, mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc], RobotSpec.maxPitchAngle));
        } else
            VelPitch = mMotionUtil.Bound(mPitchVel, -RobotSpec.maxPitchVel, RobotSpec.maxPitchVel);


        Log.i(TAG, String.format("ctrlNeckVel (mYawVel, mPitchVel) = (%.3f, %.3f) ; (VelYaw, VelPitch) = (%.3f, %.3f); Enc = (%.3f, %.3f), Time = (%.3f, %.3f)", mYawVel, mPitchVel, VelYaw, VelPitch, mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc], mYawTime, mPitchTime));

        // CMD_Yaw_Velocity, CMD_Pitch_Velocity, CMD_Yaw_Time and CMD_Pitch_Time (0.1 deg/sec , msec)
        short[] CmdData = {(short) (Math.toDegrees(VelYaw) * MCU_UNIT_DEG), (short) (Math.toDegrees(VelPitch) * MCU_UNIT_DEG), (short) (mYawTime * MCU_UNIT_MSEC), (short) (mPitchTime * MCU_UNIT_MSEC)};
        Log.i(TAG, String.format("ctrlNeckVel (VelYaw, VelPitch, YawTime, PitchTime) = %d, %d, %d, %d (0.1deg/sec, msec)", CmdData[0], CmdData[1], CmdData[2], CmdData[3]));

        return mMotionUtil.cmdBytesToHex(e_CmdID.NeckVelCtrl, CmdData);
    }


    /**
     * Drive the robot at a given translational velocity (vx) and rotational velocity (wz)
     *
     * @param vx translational velocity (0.01 m/sec)
     * @param wz (0.01 rad/sec)
     * @return
     */
    public int ctrlBaseVelBridge(float vx, float wz, float accTime) {
        Log.i(TAG, String.format("ctrlBaseVelBridge = (%.3f, %.3f)", vx, wz));
        if (vx == 0 && wz == 0) baseStopFlag = true;
        return ctrlBaseVel(vx, wz, accTime, gAvoidMode, false);
    }

    public int ctrlBaseVelBridge(float vx, float wz, float accTime, int AvoidMode) {
        Log.i(TAG, String.format("ctrlBaseVelBridge = (%.3f, %.3f)", vx, wz));
        if (vx == 0 && wz == 0) baseStopFlag = true;
        return ctrlBaseVel(vx, wz, accTime, AvoidMode, false);
    }

    public int ctrlBaseVelBridgeCV(float vx, float wz, float accTime, int AvoidMode) {
        Log.i(TAG, String.format("ctrlBaseVelBridge = (%.3f, %.3f)", vx, wz));
        if (vx == 0 && wz == 0) baseStopFlag = true;
        return ctrlBaseVel(vx, wz, accTime, AvoidMode, true);
    }

    public int ctrlBaseVel(float vx, float wz, float accTime, int AvoidMode, boolean isCVmode) {      // { m/sec, rad/s }
        int result = e_rtn.Initial, setTaskSpaceVel_result;
        int cycle_count = 0;
        if (Math.abs(vx) > RobotSpec.Vmax) vx = Math.signum(vx) * RobotSpec.Vmax;
        if (Math.abs(wz) > RobotSpec.Vmax / RobotSpec.WHEELBASEBy2_m)
            wz = Math.signum(wz) * RobotSpec.Vmax / RobotSpec.WHEELBASEBy2_m;

        if (vx != 0 || wz != 0) baseStopFlag = false;
        setTaskSpaceVel_result = setTaskSpaceVel(vx, wz, accTime, AvoidMode);

        if (isCVmode) //ctrlBaseVel for CV
        {
            do {
                if (baseStopFlag == true) {
                    Log.i(TAG, String.format("ctrlBaseVel baseStopFlag = true"));
                    RemoteControlFrontSafety = true;
                    RemoteControlRearSafety = true;
                    break;
                }

                try {
                    Thread.sleep(5);
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }

                cycle_count ++;
                if (cycle_count >= 20) {
                    result = checkRemoteControlSafety(e_RemoteControl.CtrlBaseVel, vx, wz, accTime, AvoidMode);
                    Log.i(TAG, String.format("ctrlBaseVel_without_avoidance = (%.3f, %.3f), baseStopFlag = %b, result = %d", vx, wz, baseStopFlag, result));
                    cycle_count = 0;
                    if (result < e_rtn.Initial){
                        setTaskSpaceVel_result = setTaskSpaceVel(0, 0, accTime, AvoidMode);
                        break;
                    }
                }
            }
            while (vx != 0 || wz != 0);
        } else { // App remote & ZMC
            result = checkRemoteControlSafety(e_RemoteControl.CtrlBaseVel, vx, wz, accTime, AvoidMode);
            Log.i(TAG, String.format("ctrlBaseVel_with_avoidance = (%.3f, %.3f), baseStopFlag = %b, result = %d", vx, wz, baseStopFlag, result));
            if (result < e_rtn.Initial) setTaskSpaceVel_result = setTaskSpaceVel(0, 0, accTime, AvoidMode);
        }

        if (setTaskSpaceVel_result < e_rtn.Initial) result = setTaskSpaceVel_result;
        Log.i(TAG, String.format("ctrlBaseVel final result = %d", result));
        return result;
    }


    /**
     * Moderate functions,
     * Neck joint/task space; Base task space
     */
    public int ctrlNeckJointBridge(float yawAngle, float yawTime, float pitchAngle, float pitchTime) {

        Log.i(TAG, String.format("Neck before action(%.3f, %.3f)", Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc])));
        Log.i(TAG, String.format("ctrlNeckJoint(yaw, yawTime, pitch, pitchTime) = (%3.3f, %3.3f, %3.3f, %3.3f)", Math.toDegrees(yawAngle), yawTime, Math.toDegrees(pitchAngle), pitchTime));
        long startTimeStamp1 = System.currentTimeMillis();
        // clear over current, temperature, and load flag
        clearProtection(true, false);
        int executedTime = (int) (Math.max(yawTime, pitchTime) * MCU_UNIT_MSEC);
        int result = mRobotSendCommand.sendCommand(ctrlNeckJoint(yawAngle, yawTime, pitchAngle, pitchTime));
        result = checkNeckStatus(result, executedTime);

        Long startTimeStamp2 = System.currentTimeMillis();

        if (result > e_rtn.Initial) {
            JointAngle = new float[]{yawAngle, pitchAngle};
        } else {
            JointAngle = new float[]{mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]};
        }

        Log.i(TAG, String.format("Neck after action(%.3f, %.3f) and Time(%d, %d) and result: %d", Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]), (System.currentTimeMillis() - startTimeStamp1), (System.currentTimeMillis() - startTimeStamp2), result));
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

        short targetPose[] = {(short) (Math.toDegrees(yawAngle) * MCU_UNIT_DEG), (short) (Math.toDegrees(pitchAngle) * MCU_UNIT_DEG), (short) (yawTime * MCU_UNIT_MSEC), (short) (pitchTime * MCU_UNIT_MSEC)};  // Convert to 0.1 deg and msec
        String cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrl, targetPose);
        return (cmdHex);
    }

    private String ctrlNeckJoint(short[] targetPose) {

        String cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrl, targetPose);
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
        Log.i(TAG, String.format("relMoveToBridge Odometry before action(%.3f, %.3f, %.3f)", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
        int result = e_rtn.Initial;
        short Volume = 1, Index = 0;
        // RobotAvoidanceManager, enable vision-based obstacle detection
        if (AvoidMode > e_AvoidMode.ByPass && ((relX != 0) || (relY != 0))) cvRequest = true;
        // clear over current, temperature, and load flag
        clearProtection(false, true);
        float[] targetPose = {relX, relY, relTheta};

        if (mRobotSendCommand.sendCommand(MoveToSize(Volume)) > e_rtn.Initial) {
            if (mRobotSendCommand.sendCommand(relMoveTo(Volume, Index, targetPose, (short) AvoidMode)) > e_rtn.Initial) {

                result = checkLocomotionStatus();
                if ((result <= e_rtn.OT_Neck_Yaw && result >= e_rtn.OL_All) || (result == e_rtn.FailDropIR_Lifted)) {      // If OCP, OLP or OTP is triggered, the process should be terminated and stopped
                    if (docking_StatusBusy) {
                        isDockingMoveForwardError = true;
                    }
                    Stop(e_MotorNo.All, 0.5f);
                } else if ((result <= e_rtn.FailDropIR_R70 && result >= e_rtn.FailDropIR_LR70) || result == e_rtn.FailDropIR_LR45) {
                    result = recoverFromAntiDrop(result);
                } else if (result == e_rtn.Trapping || result == e_rtn.Bumping) {
                    result = recoverFromBumping(result);
                }
            } else {
                result = e_rtn.FailSendCmdData;
            }
        } else {
            result = e_rtn.FailSendCmdData;
            Log.i(TAG, String.format("relMoveToBridge: Fail send command size"));
        }
        Log.i(TAG, String.format("relMoveToBridge Odometry after action(%.3f, %.3f, %.3f) and result: %d", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta]), result));
        // RobotAvoidanceManager
        cvRequest = false;
        cvObstacle = null;

        return result;
    }

    /**
     * Move a relative distance in cartesian coordinate
     *
     * @param target (iRelX, iRelY, iRelTheta) relative distance (m) in x-axis direction, relative distance (m) in y-axis direction, relative rotational angle (radian) in z-axis direction
     * @return e_rtn (1: Pass)
     */
    private String relMoveTo(short Volume, short Index, float[] target, short AvoidMode) {
        short targetPose[] = {Index, (short) (target[0] * MCU_UNIT_M), (short) (target[1] * MCU_UNIT_M), (short) (Math.toDegrees(target[2]) * MCU_UNIT_DEG), AvoidMode};
        Log.i(TAG, String.format("Send to MCU relMoveTo(Volume, Index, iRelX, iRelY, iRelTheta, Mode) = (%d, %d, %d, %d, %d, %d)", Volume, targetPose[0], targetPose[1], targetPose[2], targetPose[3], targetPose[4]));
        return mMotionUtil.cmdBytesToHex(e_CmdID.BaseTaskData, targetPose);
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
            Log.i(TAG, String.format("relMoveToPolar: (%3.3f(mm), %3.3f(0.1deg), %3.3f(0.1deg))", relRho * MCU_UNIT_M, Math.toDegrees(relAlpha) * MCU_UNIT_DEG, Math.toDegrees(relBeta) * MCU_UNIT_DEG));
            return relMoveToBridge(relX, relY, relTheta, gAvoidMode);

        } catch (RemoteException e) {
            e.printStackTrace();
            return e_rtn.FailSendCmdData;
        }
    }

    public String MoveToSize(short mVolume) {

        short[] CmdData = {mVolume};
        return (mMotionUtil.cmdBytesToHex(e_CmdID.BaseTaskSize, CmdData));
    }

    public int basePosCtrlBridge(float X, float Y, float Theta, float Time) throws RemoteException {
        int AvoidMode = gAvoidMode;

        return basePosCtrlBridge(X, Y, Theta, Time, AvoidMode);
    }

    public int basePosCtrlBridge(float X, float Y, float Theta, float Time, int AvoidMode) throws RemoteException {
        Log.i(TAG, String.format("basePosCtrlBridge(%.3f, %.3f, %.3f, %.3f, %d) Odometry before action(%.3f, %.3f, %.3f)", X, Y, Theta, Time, AvoidMode, mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
        int result = e_rtn.Initial;
        // clear over current, temperature, and load flag
        clearProtection(false, true);

        short[] targetPose = new short[]{(short) (X * MCU_UNIT_M), (short) (Y * MCU_UNIT_M), (short) (Math.toDegrees(Theta) * MCU_UNIT_DEG), (short) (Time * MCU_UNIT_MSEC), (short) AvoidMode};

        if (mRobotSendCommand.sendCommand(ctrlBasePosition(targetPose)) > e_rtn.Initial) {

            result = checkBasePosCtrlStatus();

            if (result < e_rtn.Initial) {
                if (result == e_rtn.Trapping || result == e_rtn.Bumping)  //
                    result = recoverFromBumping(result);
            } else if (mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.ExceedVelBound] > 0) {
                result = e_rtn.ExceedVelBound;
            }
        } else {
            result = e_rtn.FailSendCmdData;
        }
        Log.i(TAG, String.format("basePosCtrlBridge Odometry after action(%.3f, %.3f, %.3f) and result: %d", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta]), result));

        return result;
    }

    private String ctrlBasePosition(short[] targetPose) {
        Log.i(TAG, String.format("Send to MCU ctrlBasePosition(X, Y, Theta, Time, Mode) = (%d, %d, %d, %d, %d)", targetPose[0], targetPose[1], targetPose[2], targetPose[3], targetPose[4]));

        String cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.BasePosCtrl, targetPose);
        return cmdHex;
    }

    public boolean checkPathExistenceBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB) throws RemoteException {
        int result = checkPathExistence(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB);

        return (result == e_rtn.Pass);
    }

    /**
     * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
     *
     * @param iSessionA the floor where start pose is
     * @param iSubmapA  the room where start pose is
     * @param ixA       current location of the robot in x-axis direction (m)
     * @param iyA       current location of the robot in y-axis direction (m)
     * @param ithetaA   current heading direction of the robot (radian)
     * @param iSessionB the floor where target pose is
     * @param iSubmapB  the room where target pose is
     * @param ixB       target position of the robot in x-axis direction (m)
     * @param iyB       target position of the robot in y-axis direction (m)
     * @param ithetaB   target heading direction of the robot (radian)
     * @return
     */
    private int checkPathExistence(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB) {
        Pose2D PoseA = new Pose2D(ixA, iyA, ithetaA);   // (m, m, rad)
        Pose2D PoseB = new Pose2D(ixB, iyB, ithetaB);
        mAstarPathPlanning.setAstarPathPlanning(new SessionID(iSessionA), new SubmapID(iSubmapA), PoseA, new SessionID(iSessionB), new SubmapID(iSubmapB), PoseB);

        return mAstarPathPlanning.calculatePathFromAToB();
    }

    public int initSubmapBridge() {
        int count = 0;
        while (mAstarPathPlanning.isUriListEmpty() && count <= timeout_map) {
            try {
                Thread.sleep(10);
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
            count++;
        }
        Log.i(TAG, String.format("Timeout(over %d ms) for receiving map info from sampling ", count * 10));

        if (count >= timeout_map) return e_rtn.NoSLAMMap;

        return mAstarPathPlanning.initMap();
    }

    public void releaseSubmapBridge(){
        mAstarPathPlanning.release();
    }

    public int goFromAToBBridge(float ixA, float iyA, float ithetaA, float ixB, float iyB, float ithetaB) throws RemoteException {

        return e_rtn.Pass;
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
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearProtection(false, true);
        map_session = iSessionA;
        map_submap = iSubmapA;
        return goFromAToBSubmap(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute);
    }

    public int goFromAToBSubmapBridge(int iSessionA, int iSubmapA, float ixA, float iyA, float ithetaA, int iSessionB, int iSubmapB, float ixB, float iyB, float ithetaB, boolean execute) throws RemoteException {
        Log.i(TAG, String.format("goFromAToBSubmapBridge(%d, %d, %.3f, %.3f, %.3f, %d, %d, %.3f, %.3f, %.3f)", iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB, execute));
        Log.i(TAG, String.format("goFromAToBSubmapBridge Odometry before action(%.3f, %.3f, %.3f)", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
        // clear over current, temperature, and load flag
        clearProtection(false, true);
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
        LogOdometryOn = true;
        // RobotAvoidanceManager, enable vision-based obstacle detection
        if (gAvoidanceMode > e_AvoidMode.ByPass) cvRequest = true;
        int result = checkPathExistence(iSessionA, iSubmapA, ixA, iyA, ithetaA, iSessionB, iSubmapB, ixB, iyB, ithetaB);

        if (result > e_rtn.Initial) {
            List<Path2D> RelSegPath = mAstarPathPlanning.getRelSegPath();
            // insert initial point
            int rtn_insertInitialPointSubmap = insertInitialPointSubmap(RelSegPath);
            if (rtn_insertInitialPointSubmap == 1) {
                Log.i(TAG, String.format("Insert an initial point = %.3f, %.3f, %.3f", RelSegPath.get(0).x, RelSegPath.get(0).y, Math.toDegrees(RelSegPath.get(0).theta)));
            } else {
                Log.i(TAG, String.format("Skip insert-point procedure: %d", rtn_insertInitialPointSubmap));
            }
            Log.i(TAG, String.format("After insertInitialPointSubmap volume = %d", RelSegPath.size()));
            // check and remove the command under the mcu tolerance
            for (int i = 0; i < RelSegPath.size(); i++) {
                int rtn_blockNonsenseCommand = blockNonsenseCommand(RelSegPath.get(i).x, RelSegPath.get(i).y, RelSegPath.get(i).theta);
                if (rtn_blockNonsenseCommand == e_rtn.BlockCommand) {
                    Log.i(TAG, String.format("remove under closing local condition pose(%3.3f, %3.3f, %3.3f)", RelSegPath.get(i).x, RelSegPath.get(i).y, Math.toDegrees(RelSegPath.get(i).theta)));
                    RelSegPath.remove(i);
                    // after removing element of list, system will copy the other elements and move in order.
                    // therefore, the index have to minus 1 to check all the element.
                    i--;
                }
            }
            short Volume = (short) RelSegPath.size(); // remove the (0, 0)
            Log.i(TAG, String.format("After blockNonsenseCommand A* is calculated with volume = %d", Volume));

            if (execute) {   // If the flag is false, execute the motion.
                // Check the buffer size and feed the gridPath to the system
                for (int index = 0; index < Volume; index++) {      // interpolate points in unit : (m, m, rad)
                    if (index == 0) {                               // Send the data size of the following relMoveTo()
                        result = mRobotSendCommand.sendCommand(MoveToSize(Volume));
                    }
                    float[] mInterPose = {RelSegPath.get(index).x, RelSegPath.get(index).y, RelSegPath.get(index).theta};
                    short AvoidMode = (short) Math.round(RelSegPath.get(index).Mode);      // Note that currently the mode is set as gAvoidMode. However, in the future the value should be calculated by getAstarPath.
                    if (gAvoidanceMode == e_AvoidMode.ByPass) AvoidMode = e_AvoidMode.ByPass;

                    if (mRobotSendCommand.sendCommand(relMoveTo(Volume, (short) index, mInterPose, AvoidMode)) > e_rtn.Initial) {
                        Log.i(TAG, String.format("RelSegPath index: %d", index));
                        result = checkLocomotionBuffer();
                        getRobotLocation(RelSegPath, index);
                        if ((result <= e_rtn.FailDropIR_R70 && result >= e_rtn.FailDropIR_LR70) || result == e_rtn.FailDropIR_LR45) {
                            result = recoverFromAntiDrop(result);
                            break;
                        } else if (result == e_rtn.Trapping || result == e_rtn.Bumping) {
                            result = recoverFromBumping(result);
                            break;
                        } else if (result == e_rtn.FailTimeout) {
                            break;
                        }
                    } else {
                        result = e_rtn.FailSendCmdData;
                    }
                }

                // Wait for the robot finishing the least five points
                if (result == e_rtn.Pass) {
                    result = checkLocomotionStatus(RelSegPath);
                    if (result == e_rtn.FailObstacle) {          // Go back to re-calculate the A* path-finding algorithm
//                            initPose[0] = AvoidTargetX + ixA;  // rel. position (mm) to gridPoint
//                            initPose[1] = AvoidTargetY + iyA;  //

                    } else if ((result <= e_rtn.FailDropIR_R70 && result >= e_rtn.FailDropIR_LR70) || result == e_rtn.FailDropIR_LR45) {
                        Log.i(TAG, String.format("goFromAToB: dropIR triggered"));
                        result = recoverFromAntiDrop(result);
                    } else if (result == e_rtn.Trapping || result == e_rtn.Bumping) {
                        result = recoverFromBumping(result);
                    }
                }
            }
        }
        // RobotAvoidanceManager
        cvRequest = false;
        cvObstacle = null;
        Log.i(TAG, String.format("goFromAToBSubmap result: %d", result));
        Log.i(TAG, String.format("goFromAToBSubmap Odometry after action(%.3f, %.3f, %.3f)", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
        LogOdometryOn = false;
        OldExecutedIndex = 0; // reset OldExecutedIndex
        // clean map info
//        mAstarPathPlanning.release();

        return result;
    }


    public int createDummyCoordinateBridge(boolean DummyCoordinate) {
        return createDummyCoordinate(DummyCoordinate);
    }

    private int createDummyCoordinate(boolean DummyCoordinate) {
        if (DummyCoordinate) {
            DummyOdometryX = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X];
            DummyOdometryY = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y];
            DummyOdometryTheta = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta];
            Log.i(TAG, String.format("Dummy Coordinate(%.3f, %.3f, %.3f)", DummyOdometryX, DummyOdometryY, DummyOdometryTheta));
        } else {
            DummyOdometryX = 0;
            DummyOdometryY = 0;
            DummyOdometryTheta = 0;
        }
        return e_rtn.Pass;
    }


    public int absMoveToBridge(float absX, float absY, float absTheta, float Time) throws RemoteException {
        int AvoidMode = 1;  // As default to turn on the obstacle-avoidance
        return absMoveTo(absX, absY, absTheta, Time, AvoidMode);
    }

    public int absMoveToBridge(float absX, float absY, float absTheta, float Time, int AvoidMode) throws RemoteException {
        return absMoveTo(absX, absY, absTheta, Time, AvoidMode);
    }

    private int absMoveTo(float absX, float absY, float absTheta, float Time, int AvoidMode) throws RemoteException {
        int result = e_rtn.Initial;
        float OdometryX = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X];
        float OdometryY = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y];
        float OdometryTheta = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta];
        float tempX = (float) (DummyOdometryX + absX * Math.cos(DummyOdometryTheta) - absY * Math.sin(DummyOdometryTheta));
        float tempY = (float) (DummyOdometryY + absX * Math.sin(DummyOdometryTheta) + absY * Math.cos(DummyOdometryTheta));
        float tempTheta = DummyOdometryTheta + absTheta;
        float relX = (float) ((tempX - OdometryX) * Math.cos(OdometryTheta) + (tempY - OdometryY) * Math.sin(OdometryTheta));
        float relY = (float) ((tempY - OdometryY) * Math.cos(OdometryTheta) - (tempX - OdometryX) * Math.sin(OdometryTheta));
        float relTheta = tempTheta - OdometryTheta;
        Log.i(TAG, String.format("absMoveTo(tempX, tempY, tempTheta, relX, relY, relTheta) = (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", tempX, tempY, Math.toDegrees(tempTheta), relX, relY, Math.toDegrees(relTheta)));
        if (Time > 0) {
            result = basePosCtrlBridge(relX, relY, relTheta, Time, AvoidMode);
        } else {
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
                result = mRobotSendCommand.sendCommand(ctrlNeckJoint(targetPose));
                Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", 0, 0, 1000));
            } else if (Num == 1) {
                for (index = 0; index < Volume; index++) {
                    yawAngle = (short) ActionArray[index][yawNum];
                    pitchAngle = (short) ActionArray[index][pitchNum];
                    time = (short) ActionArray[index][timeNum];
                    targetPose = new short[]{(short) (yawAngle * 10), (short) (pitchAngle * 10), time, time};

                    result = mRobotSendCommand.sendCommand(ctrlNeckJoint(targetPose));
                    Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", ActionArray[index][yawNum], ActionArray[index][pitchNum], ActionArray[index][timeNum]));
                    try {
                        Thread.sleep(ActionArray[index][timeNum] + durationTime);
                    } catch (InterruptedException e) {
                        e.printStackTrace();
                    }
                }
            } else if (Num == 2) {
                NeckStopFlag = 0;
                for (index = 0; index < Volume; index++) {
                    yawAngle = (short) ActionArray[index][yawNum];
                    pitchAngle = (short) ActionArray[index][pitchNum];
                    time = (short) ActionArray[index][timeNum];
                    if (index == 0) {
                        result = mRobotSendCommand.sendCommand(NeckTaskSize(Volume));
                    }
                    if (result > e_rtn.Initial && NeckStopFlag == 0) {
                        targetPose = new short[]{(short) (yawAngle * 10), (short) (pitchAngle * 10), time, time, (short) (index + 1)};
                        result = mRobotSendCommand.sendCommand(NeckJointSmooth(targetPose));
                        Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", ActionArray[index][yawNum], ActionArray[index][pitchNum], ActionArray[index][timeNum]));
                        if (result > e_rtn.Initial) {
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
                if (mRobotSendCommand.sendCommand(NeckTaskSize(Volume)) > e_rtn.Initial) {
                    yawAngle = 20;
                    pitchAngle = 35;
                    time = 500;
                    targetPose = new short[]{(short) (yawAngle * 10), (short) (pitchAngle * 10), time, time, 1};
                    Log.i(TAG, String.format("yawAngle = %d ,pitchAngle = %d, time = %d", yawAngle, pitchAngle, time));
                    result = mRobotSendCommand.sendCommand(NeckJointSmooth(targetPose));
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
            result = mRobotSendCommand.sendCommand(NeckTaskSize(Volume));
            if (result > e_rtn.Initial) {
                short[] targetPose = new short[]{(short) (Math.toDegrees(yawAngle) * MCU_UNIT_DEG), (short) (Math.toDegrees(pitchAngle) * MCU_UNIT_DEG), (short) (time * MCU_UNIT_MSEC), (short) (time * MCU_UNIT_MSEC), 1};
                Log.i(TAG, String.format("moveSmoothTask: yawAngle = %3.3f ,pitchAngle = %3.3f, time = %3.3f, A = %3.3f", Math.toDegrees(yawAngle), Math.toDegrees(pitchAngle), time, A));
                result = mRobotSendCommand.sendCommand(NeckJointSmooth(targetPose));
            }
            return result;
        } else {
            return e_rtn.OutWorkSpace;
        }
    }

    private String NeckJointSmooth(short[] targetPose) {

        String cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrlSmooth, targetPose);
        return (cmdHex);
    }


    public String NeckTaskSize(short mVolume) {

        short[] CmdData = {mVolume};
        return (mMotionUtil.cmdBytesToHex(e_CmdID.NeckTaskSize, CmdData));
    }


    /**
     * Move from current position (xA, yA, thetaA) to an estimated target (xB, yB, thetaB) based on the path-finding algorithm. If the estimated target is not available, then replace it with a possible/reasonable target.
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
                result = mRobotSendCommand.sendCommand(MoveToSize((short) interPose.length));
            }

            float[] mInterPose = {interPose[index][0], interPose[index][1], interPose[index][2]};
            if (mRobotSendCommand.sendCommand(relMoveTo(Volume, index, mInterPose, AvoidMode)) > e_rtn.Initial) {
                bufferStatus = checkLocomotionBuffer();
                Log.i(TAG, String.format("MultiSegments(Volume, index, x, y, theta, Mode) = (%d, %d, %.3f, %.3f, %.3f, %d), result = %d bufferStatus = %d", Volume, index, mInterPose[0], mInterPose[1], mInterPose[2], AvoidMode, result, bufferStatus));
            } else {
                result = e_rtn.FailSendCmdData;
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
        clearProtection(true, true);

        String cmdTrackUser = mTrackFollowUser.trackUser(cvYawAngle, cvPitchAngle, ACFlag, mRobotSensorManager.mSensorInfo);
        if ((cmdTrackUser) == null) {
            return e_rtn.Pass;
        } else {
            return mRobotSendCommand.sendCommand(cmdTrackUser);
        }
    }


    private boolean followUserSafetyFlag = true;  // In case, this flag and safety-checking process should be done in TrackFollowUser.java

    public int initFollowUserBridge() {

        try {
            Stop(e_MotorNo.All, 0.1f);
            if (HardwareID <= 4)
                mTrackFollowUser.initFollowUser(mRobotSensorManager.mSensorInfo);
            else // HardwareID >= 5
                mTrackFollowUser15.initFollowUser(mRobotSensorManager.mSensorInfo);

            mRobotSensorManager.DataScienceDetectionStatus = e_BumpingStatus.Nothing;
            followUserSafetyFlag = true;
            setAvoidanceMode(e_AvoidMode.ByPass);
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

    public int followUserBridge(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean PersonDetectFlag, boolean ACFlag) throws RemoteException {
        // Log.i(TAG, String.format("followUserBridge(%.3f, %.3f, %.3f)", cvYawAngle, cvPitchAngle, cvRadius));     // Take off this log on 2017/7/13 for cleaning the log.
        cvRawPose3D.setcvPose3D(cvYawAngle, cvPitchAngle, cvRadius);
        return followUser(cvRawPose3D, PersonDetectFlag, ACFlag);
    }

    private int followUser(cvPose3D cvRawPose3D, boolean PersonDetectFlag, boolean ACFlag) {
        int result;

        // Calculate joint speed at the neck and task-space speed at the base
        try {
            // Only execute while the SafetyFlag is true. If not, the coordinator should do something and execute initFollowUserBridge() first!
            if (followUserSafetyFlag) {

                result = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.FOLLOW_USER);
                if ((result <= e_rtn.OT_Neck_Yaw && result >= e_rtn.OL_Wheel_R) || (result == e_rtn.FailDropIR_Lifted)) {      // If OCP, OLP or OTP is triggered, the process should be terminated and stopped
                    followUserSafetyFlag = false;
                    setTaskSpaceVel(0, 0, 0.1f, e_AvoidMode.Normal);
                } else if (result == e_rtn.Trapping || result == e_rtn.Bumping) {      // Try to recover from the bumping state
                    followUserSafetyFlag = false;       // Block the incoming command firstly for finishing the recovery process (if the callback function is not ready.)
                    result = recoverFromBumping(result);
                } else {    // In following case, the robot can move or/and rotate
                    String cmdFollowUser;
                    if (result >= e_rtn.Initial || result == e_rtn.WarnFollowUser_Obstacle) {
                        if (HardwareID <= 4)
                            cmdFollowUser = mTrackFollowUser.followUser(cvRawPose3D, PersonDetectFlag, 0x03, ACFlag, mRobotSensorManager.mSensorInfo);  // 0x03: both linear and rotational speed allowed
                        else
                            cmdFollowUser = mTrackFollowUser15.followUser(cvRawPose3D, PersonDetectFlag, 0x03, ACFlag, mRobotSensorManager.mSensorInfo);  // 0x03: both linear and rotational speed allowed

                        if (cmdFollowUser != null && cmdFollowUser.substring(12).equals("00000000"))
                            result = e_rtn.Pass;    // While the robot is close to the user, but stop in front of the user.
                    } else if (result == e_rtn.FailDropIR_B60) {
                        if (HardwareID <= 4)
                            cmdFollowUser = mTrackFollowUser.followUser(cvRawPose3D, PersonDetectFlag, 0x01, ACFlag, mRobotSensorManager.mSensorInfo);  // 0x01: only linear (forward) speed allowed
                        else
                            cmdFollowUser = mTrackFollowUser15.followUser(cvRawPose3D, PersonDetectFlag, 0x01, ACFlag, mRobotSensorManager.mSensorInfo);  // 0x01: only linear (forward) speed allowed
                    } else {                                           // ( result <= e_rtn.FailDropIR_R70 && result >= e_rtn.FailDropIR_LR70) {   // The linear speed is strictly limited while drop IR sensors are detected. (TODO: should include LR45)
                        if (HardwareID <= 4)
                            cmdFollowUser = mTrackFollowUser.followUser(cvRawPose3D, PersonDetectFlag, 0x02, ACFlag, mRobotSensorManager.mSensorInfo);  // 0x02: only rotational speed allowed
                        else
                            cmdFollowUser = mTrackFollowUser15.followUser(cvRawPose3D, PersonDetectFlag, 0x02, ACFlag, mRobotSensorManager.mSensorInfo);  // 0x02: only rotational speed allowed
                    }

                    // Only send the command which is different from previous one.  If the command is the same with the previous one (==null), then just skip it
                    if (cmdFollowUser != null) {
                        if (mRobotSendCommand.sendCommand(cmdFollowUser) < e_rtn.Initial) {
                            result = e_rtn.FailSendCmdData;
                        }
                    }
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
        if (ItemNo == 23 && Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]) > 30)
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
        int result = e_rtn.Initial;
        // Added by Justin for robot navigation bar(work around)
        JointAngle = new float[]{mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]};
        int[] ActionArray_N = mSpecificAction.loadSpecificFile(ItemNo, "Neck");
        int[] ActionArray_B = mSpecificAction.loadSpecificFile(ItemNo, "Base");
        if (ActionArray_N.length == 0 && ActionArray_B.length == 0) {
            Log.i(TAG, String.format("Item #%d is out of definition.", ItemNo));
            return e_rtn.SpecificAction_OutOfDefinition;
        } else {
            Log.i(TAG, String.format("Robot Configuration(Yaw, Pitch, OdometryTheta): (%.3f, %.3f, %.3f)", Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]), Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
            Config_Yaw = (float) Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc]);
            Config_Pitch = (float) Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]);
            Config_Theta = (float) Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta]);
            Log.i(TAG, String.format("<-------------  Start the Specific Action : %d -------------->", ItemNo));
            Log.i(TAG, String.format("SpecificAction = %d, %d", ActionArray_N.length, ActionArray_B.length));
            int test = ActionArray_B.length;
            if (ActionArray_N.length != 0) loopNo_N = ActionArray_N[index_N - 1];
            if (ActionArray_B.length != 0) loopNo_B = ActionArray_B[index_B - 1];

            while (CanStopFlag == 0) {
                // Neck
                if (flag_N == 1 && ActionArray_N.length > 0) {
                    Log.i(TAG, String.format("Neck Yaw: %.3f, Neck Pitch: %.3f", Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.NeckPitchEnc])));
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
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
                        Acce_Yaw = true;
                        Log.i(TAG, String.format("setMCUPara Neck Yaw Acceleration: %3.3f", CmdData[0]));
                    } else if (Acce_Yaw) {
                        CmdData = new float[]{(float) Math.toRadians(250), (float) Math.toRadians(250)};
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
                        Acce_Yaw = false;
                        Log.i(TAG, String.format("setMCUPara Neck Yaw Acceleration: %3.3f", CmdData[0]));
                    }
                    if (ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch] != -1) {
                        CmdData = new float[]{(float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch]), (float) Math.toRadians(ActionArray_N[index_N + e_SpecificAction.Acceleration_Pitch])};
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
                        Acce_Pitch = true;
                        Log.i(TAG, String.format("setMCUPara Neck Pitch Acceleration: %3.3f", CmdData[0]));
                    } else if (Acce_Pitch) {
                        CmdData = new float[]{(float) Math.toRadians(280), (float) Math.toRadians(280)};
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
                        Acce_Pitch = false;
                        Log.i(TAG, String.format("setMCUPara Neck Pitch Acceleration: %3.3f", CmdData[0]));
                    }
                    Log.i(TAG, String.format("Neck(%d, %d) in %d (ms) and delay time: %d(ms), index_N: %d, tempo: %.3f", targetPose_N[0] / 10, targetPose_N[1] / 10, targetPose_N[2], delay_N, index_N, TempoGain));
                    result = mRobotSendCommand.sendCommand(ctrlNeckJoint(targetPose_N));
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
                    Log.i(TAG, String.format("Base X: %.3f, Base Y: %.3f, Base Theta: %.3f", mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_X], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Y], Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])));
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
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
                        Acce_Base = true;
                        Log.i(TAG, String.format("setMCUPara Base Acceleration: %3.3f", CmdData[0]));
                    } else if (Acce_Base) {
                        CmdData = new float[]{0.5f, 0.5f};
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
                        result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
                        Acce_Base = false;
                        Log.i(TAG, String.format("setMCUPara Base Acceleration: %3.3f", CmdData[0]));
                    }
                    Log.i(TAG, String.format("Base(%d, %d, %d) in %d (ms) and delay time: %d(ms), index_B: %d, tempo: %.3f", targetPose_B[0], targetPose_B[1], targetPose_B[2] / 10, targetPose_B[3], delay_B, index_B, TempoGain));
                    if (!chargingStatus)
                        result = mRobotSendCommand.sendCommand(ctrlBasePosition(targetPose_B));
                    index_B = index_B + unit_B;
                    delay_B = (short) (TempoGain * ActionArray_B[index_B + e_SpecificAction.Delay_Base - unit_B]);
                    timeStamp1 = System.currentTimeMillis();
                }
                if (System.currentTimeMillis() - timeStamp1 > delay_B) {
                    if (mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.ExceedVelBound] > 0 && Log_EVB) {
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
                setTaskSpaceVel(0, 0, SP_stoptime, e_AvoidMode.Normal);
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
                result = mRobotSendCommand.sendCommand(ctrlNeckJoint(targetPose_N));
                // Base reset to original configuration
                duration_B = 4000;
                targetPose_B = new short[]{0, 0, (short) (((Config_Theta - Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta])) % 360) * 10), duration_B, e_AvoidMode.ByPass};
                Log.i(TAG, String.format("Config_Theta_i: %.3f, Config_Theta_f: %.3f, back to %d", Config_Theta, Math.toDegrees(mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Odometry_Theta]), targetPose_B[2]));
                result = mRobotSendCommand.sendCommand(ctrlBasePosition(targetPose_B));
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
            result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckYaw, e_MCUPara.Acceleration, CmdData));
            CmdData = new float[]{(float) Math.toRadians(280), (float) Math.toRadians(280)};
            result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, (short) e_MotorNo.NeckPitch, e_MCUPara.Acceleration, CmdData));
            Log.i(TAG, String.format("Reset default acceleration of Base"));
            CmdData = new float[]{0.5f, 0.5f};
            result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_L, e_MCUPara.Acceleration, CmdData));
            result = mRobotSendCommand.sendCommand(setMCUPara(e_CmdID.ControllerLimit, e_MotorNo.Wheel_R, e_MCUPara.Acceleration, CmdData));
            TempoGain = 1;
            Log.i(TAG, String.format("<<<<<<<<<<<<<<  Finish the Specific Action : %d >>>>>>>>>>>>>", ItemNo));
            return result;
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
     *
     * @param DockingFlag
     * @return >0 Pass; <0 Fail
     * @throws RemoteException
     */
    public int dockingStartBridge(boolean DockingFlag) throws RemoteException {
        return startDocking(DockingFlag);
    }

    private int startDocking(boolean DockingFlag) throws RemoteException {
        int result = e_rtn.Initial;
        short CmdSize = 10;
        byte[] cmdByte;
        if (DockingFlag) {
            docking_StatusBusy = true;
            cmdByte = new byte[]{1, 0, 1, 0, 0, 0, 0, 0, 0, 0};
            result = mRobotSendCommand.sendCommandDirect(e_CmdID.Docking, CmdSize, cmdByte);
        } else {
            docking_StatusBusy = false;
            cmdByte = new byte[]{3, 0, 0, 0, 0, 0, 0, 0, 0, 0};
            result = mRobotSendCommand.sendCommandDirect(e_CmdID.Docking, CmdSize, cmdByte);
            result = ctrlNeckJointBridge(0, 2, (float) Math.toRadians(40), 2);
        }
        return result;
    }

    /**
     * Let the robot go back to the docking station
     *
     * @return
     */
    public int goBackAwayStationBridge(int Mode) throws RemoteException {
        int result = e_rtn.Initial;
        docking_StatusBusy = true;

        // enable all drop sensors in motion layer
        enableAntiDroppingForMotion((byte) 5, true);
        // clear over current, temperature, and load flag
        clearProtection(false, true);
        // Switch to a slow speed 0.2 m/sec in the near-field region : (maxVel, maxAcc)
        setBaseVelocityBridge(new float[]{0.2f, 0.2f}); //set velocity for both Wheel_L and Wheel_R
        Log.i(TAG, String.format("goBackAwayStationBridge(%d) ", Mode) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
        switch (Mode) {
            case e_Docking.Mode_Back:
                isRobotLifted = false;
                result = goBackToDockingStation();
                break;
            case e_Docking.Mode_Away:
                isRobotLifted = false;
                result = goAwayDockingStation(e_AvoidMode.Normal);
                break;
            case e_Docking.Mode_Stop:
                byte[] cmdByte = new byte[]{3, 0, 0, 0, 0, 0, 0, 0, 0, 0};
                result = mRobotSendCommand.sendCommandDirect(e_CmdID.Docking, 10, cmdByte);   // short CmdSize = 10;
                try {
                    Thread.sleep(500);
                    setTaskSpaceVel(0, 0, 0.5f, e_AvoidMode.Normal);
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
                break;
            default:
                Log.i(TAG, "Non-defined mode for goBackAwayStationBridge!");
                break;
        }
        setBaseVelocityBridge(new float[]{0.5f, 0.5f}); //set velocity for both Wheel_L and Wheel_R
        enableAntiDroppingForMotion((byte) 5, true); // enable all drop sensors in motion layer
        docking_StatusBusy = false;
        Log.i(TAG, String.format("goBackAwayStationBridge(%d) finished with result = %d", Mode, result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
        return result;
    }

    private int goBackToDockingStation() throws RemoteException {
        short backforth = 0x01;             // 0x01: go back to the charging station; 0x02: move forward; 0x03: stop
        short dir = -1;                   // Searching direction: -1: CW, 1: CCW
        short count = 0;
        float mSonar_Rear, dist, GoOutDist = 1.0f;
        int result = e_rtn.Initial;

        do {    // Near-field searching algorithm in MCU
            if (count >= dockingRetryTimes) {   //default = 1;
                result = e_rtn.FailDocking_3Times;
                Log.i(TAG, String.format("goBackToDocking: Fail docking time result = %d", result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                break;
            } else if (mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(e_CmdID.goToAwayDockingStation, new short[]{backforth, dir})) > e_rtn.Initial) {
                result = checkDockingStatus();
                if (result == e_Docking.moveForwardSearchAgain) {    // moveForwardSearchAgain = 2
                    Log.i(TAG, String.format("goBackToDocking: moveForwardSearchAgain with count = %d, result = %d", count, result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                    dist = 1.0f;                                        // Assume the receiving range can be extended to 1.0 meter
                    result = relMoveToBridge(dist, 0, 0, gAvoidanceMode);        // Move forward and search again
                    if (isRobotLifted) {
                        result = e_rtn.FailDropIR_Lifted;
                        break;
                    }
                    if (!docking_StatusBusy) {    // If the docking stop is pressed, the status will become false.
                        Log.i(TAG, "checkDockingStatus: docking_StatusBusy is false! (Someone terminated the docking process!)");
                        result = e_rtn.FailDocking_Terminate;  // This error code should be modified.
                        break;
                    } else if (result < e_rtn.Initial) {
                        Log.i(TAG, String.format("goBackToDocking: Terminate the docking process with result %d", result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                        break;
                    }
                    dir = -1;
                    count++;
                } else if (result == e_Docking.moveBackwardSearchAgain) {    // moveBackSearchAgain = 2 ///********************
                    Log.i(TAG, String.format("goBackToDocking: moveBackSearchAgain with count = %d, result = %d", count, result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                    dist = -1.0f;                                        // Assume the receiving range can be extended to 1.0 meter
                    result = relMoveToBridge(dist, 0, 0, gAvoidanceMode);        // Move backward and search again
                    if (isRobotLifted) {
                        result = e_rtn.FailDropIR_Lifted;
                        break;
                    }
                    if (!docking_StatusBusy) {    // If the docking stop is pressed, the status will become false.
                        Log.i(TAG, "checkDockingStatus: docking_StatusBusy is false! (Someone terminated the docking process!)");
                        result = e_rtn.FailDocking_Terminate;  // This error code should be modified.
                        break;
                    } else if (result < e_rtn.Initial) {
                        Log.i(TAG, String.format("goBackToDocking: Terminate the docking process with result %d", result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                        break;
                    }
                    dir = -1;
                } else if (result == e_Docking.moveForwardALittleBit) {     // moveforwardALittleBit = 9 and Abort = 15 ,  || result==e_Docking.Abort
                    mSonar_Rear = mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Sonar_Rear];
                    dist = mMotionUtil.Bound(GoOutDist - mSonar_Rear, 0.05f, GoOutDist);    // Prevent from the robot moving backward, in case the sonar reading from Android is smaller than that from MCU.
                    Log.i(TAG, String.format("goBackToDocking: Start moveForwardALittleBit with Sonar_Rear = %.3f(m) and move forward dist. = %.3f(m), count = %d",
                            mSonar_Rear, dist, count) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                    result = relMoveToBridge(dist, 0, 0, gAvoidanceMode);                   // Move forward a little bit
                    if (isRobotLifted) {
                        result = e_rtn.FailDropIR_Lifted;
                        break;
                    }
                    if (!docking_StatusBusy) {    // If the docking stop is pressed, the status will become false.
                        Log.i(TAG, "checkDockingStatus: docking_StatusBusy is false! (Someone terminated the docking process!)");
                        result = e_rtn.FailDocking_Terminate;  // This error code should be modified.
                        break;
                    } else if (result < e_rtn.Initial) {
                        Log.i(TAG, String.format("goBackToDocking: Terminate the docking process with result %d", result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                        break;
                    }
                    Log.i(TAG, String.format("goBackToDocking: Finish moveForwardALittleBit with Sonar_Rear = %.3f(m) and move forward dist. = %.3f(m), count = %d, result = %d",
                            mSonar_Rear, dist, count, result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));

                    // Trigger the goBackDockingStation again, but the direction will be changed
                    if ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DockingStatus] & e_Docking.SearchDir) > 0)
                        dir = 1;        // CCW
                    else dir = -1;      // CW
                    count++;
                } else if (result == e_rtn.Pass) {
                    Log.i(TAG, String.format("goBackToDocking: Finish with DockingStatus = %d and result = %d", mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DockingStatus], result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                    break;
                } else {                // FailDocking_Timeout, Abort, OCP/OTP/OLP, Bumping, Drop
                    Log.i(TAG, String.format("goBackToDocking: Terminate the docking process with result %d", result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                    break;              // Finish the while-loop process
                }
            } else {
                result = e_rtn.FailSendCmdData;
                break;
            }
        } while (docking_StatusBusy);

        try {
            setTaskSpaceVel(0, 0, 0.2f, gAvoidMode);   // Make the robot braked to prevent the robot from slipping on the station.
            Thread.sleep(200);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        return result;
    }

    private int goAwayDockingStation(int AvoidMode) throws RemoteException {
        float SonarThreshold_Charging = 0.35f;
        int result;

        ctrlNeckJointBridge(0, 2, 0, 2);

        // Due to false alarm from sonar sensors, ignore sonar signals while going away the charging station. (Only short-term solution)
        Log.i(TAG, String.format("goBackAwayDockingStation(2) AvoidMode = %d", AvoidMode) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
        if (AvoidMode == e_AvoidMode.ByPass ||
                (mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Sonar_FL] > SonarThreshold_Charging && mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Sonar_FC] > SonarThreshold_Charging && mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.Sonar_FR] > SonarThreshold_Charging)) {
            result = basePosCtrlBridge(0.3f, 0, 0, 4, e_AvoidMode.ByPass);
        } else    // If Mode = Normal and the obstacle is detected, then stop the forward movement.
            result = e_rtn.Avoidance;

        if (isRobotLifted) result = e_rtn.FailDropIR_Lifted;

        return result;
    }

    public int setDockingRetryTimeBridge(int retryTimes) throws RemoteException {
        return setDockingRetryTime(retryTimes);
    }

    public int setDockingRetryTime(int retryTimes) throws RemoteException {
        dockingRetryTimes = retryTimes;
        Log.i(TAG, String.format("dockingRetryTimes = %d", dockingRetryTimes));
        return e_rtn.Pass;
    }

    /**
     * Parameter setting or key-in commands w/o defined APIs
     */
    public int directSendBridge(int CmdID, int CmdSize, byte[] CmdData) throws RemoteException {
        String str = "";
        for (int i = 0; i < CmdData.length; i++) str += String.format("%d, ", CmdData[i]);
        Log.i(TAG, String.format("directSendBridge: (%d, %d), mCmdData(byte): ", CmdID, CmdSize) + str);
        return mRobotSendCommand.sendCommandDirect(CmdID, CmdSize, CmdData);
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
        return mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex((short) CmdID, CmdData));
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
                // setPitch(float _PitchTolerance, float _maxPitchVel, float _gain, float _scale, float _pow)
                if (HardwareID <= 4) {
                    mTrackFollowUser.setPitch(CmdData[0], CmdData[1], CmdData[2], CmdData[3], CmdData[4]);  // mTrackFollowUser.setPitch((float) Math.toRadians(4), (float) Math.toRadians(140), 2.0f, (float) Math.toRadians(30), 0.8f);  // Convenience for Shen to tune the profile of pitch joint.
                    mTrackFollowUser.setVmaxAmax(CmdData[6], CmdData[7]);               // Change the max. Vel. and Accel. settings in Android
                } else {
                    mTrackFollowUser15.setPitch(CmdData[0], CmdData[1], CmdData[2], CmdData[3], CmdData[4]);  // mTrackFollowUser.setPitch((float) Math.toRadians(4), (float) Math.toRadians(140), 2.0f, (float) Math.toRadians(30), 0.8f);  // Convenience for Shen to tune the profile of pitch joint.
                    mTrackFollowUser15.setVmaxAmax(CmdData[6], CmdData[7]);               // Change the max. Vel. and Accel. settings in Android
                }
                setBaseVelocityBridge(new float[]{CmdData[6], CmdData[6]});         // Write the command to MCU
                Log.i(TAG, String.format("TrackFollowUser: setGain: Pitch[1~2]: %.3f, %.3f, Gain[2~5]: %.3f, %.3f, %.3f, %.3f; maxVelAccel[6~7]: %.3f, %.3f", CmdData[0], CmdData[1], CmdData[2], CmdData[3], CmdData[4], CmdData[5], CmdData[6], CmdData[7]));
                break;
            case e_SetPara.followUserGain:
                mTrackFollowUser15.setFollowUserControlGain(CmdData);
                break;
            default:
                break;
        }
        return e_rtn.Pass;
    }

    public int setMotorParameterBridge(int CmdID, short MotorNo, short Type, float[] CmdData) throws RemoteException {
        return mRobotSendCommand.sendCommand(setMCUPara(CmdID, MotorNo, Type, CmdData));
    }

    RobotSpec mRobotSpec = new RobotSpec();
    public int setMotorVelocityBridge(short MotorNo, float[] CmdData) throws RemoteException {
        mRobotSpec.setVmax(CmdData[0]);
        Log.i(TAG, String.format("setMotorVelocityBridge: ", Arrays.toString(CmdData)));
        int CmdID = e_CmdID.ControllerLimit;
        short Type = e_MCUPara.Velocity;
        return mRobotSendCommand.sendCommand(setMCUPara(CmdID, MotorNo, Type, CmdData));
    }

    private void setBaseVelocityBridge(float[] CmdData) throws RemoteException { //set velocity for both Wheel_L and Wheel_R
        setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
    }

    public int setMotorAccelerationBridge(short MotorNo, float[] CmdData) throws RemoteException {
        int CmdID = e_CmdID.ControllerLimit;
        short Type = e_MCUPara.Acceleration;
        return mRobotSendCommand.sendCommand(setMCUPara(CmdID, MotorNo, Type, CmdData));
    }

    private void setBaseAccelerationBridge(float[] CmdData) throws RemoteException { //set Acceleration for both Wheel_L and Wheel_R
        setMotorAccelerationBridge(e_MotorNo.Wheel_L, CmdData);
        setMotorAccelerationBridge(e_MotorNo.Wheel_R, CmdData);
    }

    public int setOdometryBridge(float[] CmdData) throws RemoteException {
        int CmdID = e_CmdID.SetOdometry;
        int result = mRobotSendCommand.sendCommand(setMCUPara(CmdID, (short) 0, (short) 0, CmdData));
        try {
            Thread.sleep(100); // communication time
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        Log.i(TAG, String.format("setOdometry(%.3f, %.3f, %.3f) result: %d MobileStatus: %d", CmdData[0], CmdData[1], CmdData[2], result, mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus]));
        return result;
    }

    private String setMCUPara(int CmdID, short MotorNo, short Type, float[] CmdData) {
        short[] targetPose;
        String cmdHex = null;
        switch (CmdID) {
            case e_CmdID.ControllerLimit:
                if (MotorNo < 2) {  // e_MotorNo.NeckYaw = 0, // e_MotorNo.NeckPitch = 1;
                    targetPose = new short[]{(short) (MotorNo << 8 | Type), (short) (Math.toDegrees(CmdData[0]) * MCU_UNIT_DEG), (short) (Math.toDegrees(CmdData[1]) * MCU_UNIT_DEG)};
                } else {   // e_MotorNo.Wheel_L = 2, e_MotorNo.Wheel_R = 3;
                    targetPose = new short[]{(short) (MotorNo << 8 | Type), (short) (CmdData[0] * MCU_UNIT_M), (short) (CmdData[1] * MCU_UNIT_M)};
                }
                Log.i(TAG, String.format("ControllerLimit:(motor, type, max, min) = (%d, %d, %d, %d)", MotorNo, Type, targetPose[1], targetPose[2]));
                cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.ControllerLimit, targetPose);
                break;
            case e_CmdID.ControllerGain:
                targetPose = new short[]{(short) (MotorNo << 8 | Type), (short) CmdData[0], (short) CmdData[1], (short) CmdData[2]};
                Log.i(TAG, String.format("ControllerGain:(motor, type, P, I, D) = (%d, %d, %d, %d, %d)", MotorNo, Type, targetPose[1], targetPose[2], targetPose[3]));
                cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.ControllerGain, targetPose);
                break;
            case e_CmdID.SetOdometry:
                // The X, Y, Theta in MCU is int_32, so we have to desperate the data into low(last 16 bits) and high(first 16 bits) part
                short lowShort_X = (short) (CmdData[0] * MCU_UNIT_M);
                short highShort_X = (short) ((short) (CmdData[0] * MCU_UNIT_M) >> 16);
                short lowShort_Y = (short) (CmdData[1] * MCU_UNIT_M);
                short highShort_Y = (short) ((short) (CmdData[1] * MCU_UNIT_M) >> 16);
                short lowShort_Theta = (short) (Math.toDegrees(CmdData[2]) * MCU_UNIT_DEG);
                short highShort_Theta = (short) ((short) (Math.toDegrees(CmdData[2]) * MCU_UNIT_DEG) >> 16);
                targetPose = new short[]{(short) (MotorNo << 8 | Type), lowShort_X, highShort_X, lowShort_Y, highShort_Y, lowShort_Theta, highShort_Theta};
                Log.i(TAG, String.format("SetOdometry:(X, Y, Theta) = (%.3f(m), %.3f(m), %.3f(deg))", CmdData[0], CmdData[1], Math.toDegrees(CmdData[2])));
                cmdHex = mMotionUtil.cmdBytesToHex(e_CmdID.SetOdometry, targetPose);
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
        return mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(e_CmdID.AvoidanceMode, CmdData));
    }


    public int setTaskSpaceVelBridge(float Vel, float Omega, float time) {
        int AvoidMode = e_AvoidMode.Normal;
        return setTaskSpaceVelBridge(Vel, Omega, time, AvoidMode);
    }

    public int setTaskSpaceVelBridge(float Vel, float Omega, float time, int AvoidMode) {
        return setTaskSpaceVel(Vel, Omega, time, AvoidMode);
    }

    private int setTaskSpaceVel(float Vel, float Omega, float time, int AvoidMode) {
        short CmdID = e_CmdID.TaskSpaceVelCtrl;
        if (time < 0.005) time = 0.005f;   // If time = 0.0f, the robot may not stop 2017/03/21
        short[] targetPose = new short[]{(short) (Vel * MCU_UNIT_M), (short) (Math.toDegrees(Omega) * MCU_UNIT_DEG), (short) (time * MCU_UNIT_MSEC), (short) AvoidMode};
        Log.i(TAG, String.format("setTaskSpaceVel (Vel, Omega, Time) = (%.3f(m/s), %.3f(deg/s), %.3f(s)), AvoidMode = %d", Vel, (Math.toDegrees(Omega)), time, AvoidMode));

        mRobotStatus.setBaseJointSPD(new float[]{Vel, Omega});
        return mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(CmdID, targetPose));
    }

    public String getVersionNOBridge() throws RemoteException {
        return getVersionNO();
    }

    private String getVersionNO() throws RemoteException {
        return VersionNO;
    }

    public int setBaseTurningCoeffBridge(float cvSF, float cvSFL, float cvSFR, float cvSL, float cvSR) {
        return setBaseTurningCoeff(cvSF, cvSFL, cvSFR, cvSL, cvSR);
    }

    private int setBaseTurningCoeffBridge() { //Used in checkLocomotionStatus and checkLocomotionBuffer
        // RobotAvoidanceManager
        int result = e_rtn.Initial;
        if (cvRequest == true && cvObstacle != null) {
            result = setBaseTurningCoeff(cvObstacle[0], cvObstacle[1], cvObstacle[2], cvObstacle[3], cvObstacle[4]);
//            Log.i(TAG_CV, Arrays.toString(cvObstacle) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
            Log.i(TAG_CV, Arrays.toString(cvObstacle));
        }
//        else {
//            Log.i(TAG_CV, mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
//        }
        return result;
    }

    private int setBaseTurningCoeff(float cvSF, float cvSFL, float cvSFR, float cvSL, float cvSR) {
        short CmdID = e_CmdID.BaseTurningCoefficient;
        short[] targetPose = new short[]{(short) (cvSF * MCU_UNIT_M), (short) (cvSFL * MCU_UNIT_M), (short) (cvSFR * MCU_UNIT_M), (short) (cvSL * MCU_UNIT_M), (short) (cvSR * MCU_UNIT_M)};

        return mRobotSendCommand.sendCommand(mMotionUtil.cmdBytesToHex(CmdID, targetPose));
    }


    public int resetIMUBridge() throws RemoteException {
        return resetIMU();
    }

    public int resetIMU() throws RemoteException {
        byte[] CmdData = new byte[]{0x01};

        return directSendBridge(e_CmdID.IMUreset, CmdData.length, CmdData);
    }

    /**
     * Request Battery Information
     */
    public void requestBatteryInfo(boolean ACFlag, int voltage) throws RemoteException {
        byte[] CmdData;
        double TimeStamp;
        if (mRobotSensorManager.mSensorInfo.SensorStatus == null) {
            Log.i(TAG, String.format("RobotSensorManager mSensorInfo SensorStatus is null"));
            TimeStamp = 0;
        }
        else TimeStamp = mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.TimeStamp] / 1000.0;

        if (TimeStamp > 0) {
            // BatteryInfo
            if (ACFlag) voltage = 19000; //adapter
            if (Math.abs(voltage - preVoltage) >= BatteryThreshold) { //Thershold = 100mV
                preVoltage = voltage;

                Log.i(TAG, String.format("Battery ACFlag: %b, Battery voltage = %d mV", ACFlag, voltage));

                byte ac_flag;
                if (ACFlag) ac_flag = 0x01;
                else ac_flag = 0x00;
                byte type = 0x00;
                int voltageLow = voltage & 0xff; //low byte
                int voltageHigh = voltage >> 8; //high byte

                CmdData = new byte[]{ac_flag, type, (byte) voltageLow, (byte) voltageHigh};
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
    private int checkBasePosCtrlStatus() {
        int status = e_rtn.Pass;
        // due to AP team request, even if alarm is triggered, they hope robot still finish left task or movement.
        // therefore, put the checkObstacleAvoidance and checkAntiDrop in the last.
        try {
            do {
                Thread.sleep(time_Sleep);

//                // Check the OTP, OLP or OCP protections
//                status = mSafetyManager.checkProtection(mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.TempFlag], mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.CurrentFlag], mRobotSensorManager.mSensorInfo);
//                if (status < e_rtn.Initial) break;
//
//                // Check the Bumping detection974412
//                status = mSafetyManager.checkBumping(mRobotSensorManager.mSensorInfo.BumpingStatus);
//                if (status < e_rtn.Initial) break;
                status = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.BASE_POS_CTRL);
                if(status < e_rtn.Initial) break;
            }
            while (((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0) && (status > e_rtn.Initial));

            // Check and analyze the status only after the process is finished for the cases of Avoidance or AntiDrop, because the Busy status should be clear after the predefined time interval.
//            if (status > e_rtn.Initial) {   // (status <= e_rtn.Initial) means OTP/OCP/OLP or bumping is triggered, so skip this if-else case and keep the status.
//                if ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0)
//                    status = e_rtn.Avoidance;
//                else if ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.AntiDrop) > 0) {
//                    status = mSafetyManager.checkDropIR(mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DropIRFlag], e_SafetyManager.BASE_POS_CTRL);
//                    if (status > e_rtn.Initial)
//                        status = e_rtn.AntiDrop;    // Now we can check "MCU message" directly, so no need to check the DropIRFlag after 100 msec. TY 2017/3/1
//                }
//            }

            if(status > e_rtn.Initial)
                status = mSafetyManager.checkObstacleAvoidance(mRobotSensorManager.mSensorInfo, e_SafetyManager.BASE_POS_CTRL);
            if(status > e_rtn.Initial)
                status = mSafetyManager.checkAntiDrop(mRobotSensorManager.mSensorInfo);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }

        Log.i(TAG, String.format("checkBasePosCtrlStatus: status = %d, BaseStatus = %d ; DropIRFlag = %d", status, mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus], mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DropIRFlag]) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
        return status;
    }

    /**
     * Check the Safety status while performing RelMoveTo
     *
     * @return >0 Pass; <0 Fail
     */
    private int checkLocomotionStatus() {
        int status = e_rtn.Initial;

        do {
            try {
                // Only print out the log while the bumping is detected.
                if (mRobotSensorManager.DataScienceDetectionStatus != e_BumpingStatus.Nothing)
                    Log.i(TAG, String.format("checkLocomotionStatus DataScienceDetectionStatus: %d", mRobotSensorManager.DataScienceDetectionStatus));
                Thread.sleep(time_Sleep);
                status = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.REL_MOVE_TO); // Check locomotion safety including drop, bumping and protection
                setBaseTurningCoeffBridge(); // RobotAvoidanceManager
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        }
        while (((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0) && (status > e_rtn.Initial));

        // Check and analyze the base status
//        status = mSafetyManager.checkBaseSafety(status, mRobotSensorManager.mSensorInfo);
        if(status > e_rtn.Initial)
            status = mSafetyManager.checkObstacleAvoidanceTimeout(mRobotSensorManager.mSensorInfo);
        Log.i(TAG, String.format("checkLocoMotionStatus : BaseStatus = %d ; return = %d", mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    private int checkLocomotionStatus(List<Path2D> arrayList) {
        int status = e_rtn.Initial;
        do {
            try {
                if (mRobotSensorManager.DataScienceDetectionStatus != e_BumpingStatus.Nothing)
                    Log.i(TAG, String.format("checkLocomotionStatus DataScienceDetectionStatus: %d", mRobotSensorManager.DataScienceDetectionStatus));
                Thread.sleep(time_Sleep);
                getRobotLocation(arrayList);

                status = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.REL_MOVE_TO); // Check locomotion safety including drop, bumping and protection
                setBaseTurningCoeffBridge(); // RobotAvoidanceManager
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
        }
        while (((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0) && (status > e_rtn.Initial));

        // Check and analyze the base status
//        status = mSafetyManager.checkBaseSafety(status, mRobotSensorManager.mSensorInfo);
        if(status > e_rtn.Initial)
            status = mSafetyManager.checkObstacleAvoidanceTimeout(mRobotSensorManager.mSensorInfo);
        Log.i(TAG, String.format("checkLocoMotionStatus : BaseStatus = %d ; return = %d", mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus], status));
        return status;
    }

    // for goFromAToBSubmap to detect which map the robot is in
    private void getRobotLocation(List<Path2D> arrayList, int index) {
        int bufIndex = mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] >> 5; // The 5th~7th bits indicate the index of the buffer in MCU
        int ExecutedIndex = index - bufIndex + 1; // executing command index in MCU, actually ExecutedIndex will be (index +1 - bufIndex)
        Log.i(TAG, String.format("checkLocomotionBuffer ExecutedIndex: %d", ExecutedIndex));
        // for cv and data science(P2)
        if (ExecutedIndex > 0) {
            if (arrayList.get(ExecutedIndex - 1).Mode == e_AvoidMode.Door) {
                // To do
                map_session = arrayList.get(ExecutedIndex).sessionID;
                map_submap = arrayList.get(ExecutedIndex).submapID;
                Intent intent = new Intent("com.asus.robot.motionservice.action.SUBMAP_CHANGED");
                intent.putExtra("map_session", map_session);
                intent.putExtra("map_submap", map_submap);
                getContext().sendBroadcast(intent);
                Log.i(TAG, String.format("checkLocomotionBuffer: Robot pass through the door from %d_%d.bmp to %d_%d.bmp", arrayList.get(ExecutedIndex - 1).sessionID, arrayList.get(ExecutedIndex - 1).submapID, arrayList.get(ExecutedIndex).sessionID, arrayList.get(ExecutedIndex).submapID));
            }
        }
        //for data science(P1)
        if (ExecutedIndex < arrayList.size() - 1 && ExecutedIndex > 0) {
            if (arrayList.get(ExecutedIndex).Mode == e_AvoidMode.Door) {
                // To do
                map_session = arrayList.get(ExecutedIndex).sessionID;
                map_submap = arrayList.get(ExecutedIndex).submapID;
                Intent intent = new Intent("com.asus.robot.motionservice.action.PREPARE_SUBMAP_CHANGED");
                intent.putExtra("map_session", map_session);
                intent.putExtra("map_submap", map_submap);
                getContext().sendBroadcast(intent);
                Log.i(TAG, String.format("checkLocomotionBuffer: Robot is going to pass through door"));
            }
        }
    }

    private void getRobotLocation(List<Path2D> arrayList) {
        int bufIndex = mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] >> 5; // The 5th~7th bits indicate the index of the buffer in MCU
        int Volume = arrayList.size();
        int ExecutedIndex = Volume - bufIndex;  //array index is start with 0
        Log.i(TAG, String.format("checkLocomotionStatus ExecutedIndex: %d", ExecutedIndex));
        // for cv and data science(P2)
        if (ExecutedIndex > 0) {
            if (arrayList.get(ExecutedIndex - 1).Mode == e_AvoidMode.Door) {
                if (map_submap != arrayList.get(ExecutedIndex).submapID) {
                    // To do
                    map_session = arrayList.get(ExecutedIndex).sessionID;
                    map_submap = arrayList.get(ExecutedIndex).submapID;
                    Intent intent = new Intent("com.asus.robot.motionservice.action.SUBMAP_CHANGED");
                    intent.putExtra("map_session", map_session);
                    intent.putExtra("map_submap", map_submap);
                    getContext().sendBroadcast(intent);
                    Log.i(TAG, String.format("checkLocomotionStatus: Robot pass through the door from %d_%d.bmp to %d_%d.bmp", arrayList.get(ExecutedIndex - 1).sessionID, arrayList.get(ExecutedIndex - 1).submapID, arrayList.get(ExecutedIndex).sessionID, arrayList.get(ExecutedIndex).submapID));
                }
            }
        }
        //for data science(P1)
        if (ExecutedIndex < Volume && ExecutedIndex > 0) {
            if (arrayList.get(ExecutedIndex).Mode == e_AvoidMode.Door) {
                if (OldExecutedIndex != ExecutedIndex) {
                    // To do
                    map_session = arrayList.get(ExecutedIndex).sessionID;
                    map_submap = arrayList.get(ExecutedIndex).submapID;
                    OldExecutedIndex = ExecutedIndex;
                    Intent intent = new Intent("com.asus.robot.motionservice.action.PREPARE_SUBMAP_CHANGED");
                    intent.putExtra("map_session", map_session);
                    intent.putExtra("map_submap", map_submap);
                    getContext().sendBroadcast(intent);
                    Log.i(TAG, String.format("checkLocomotionStatus: Robot is going to pass through door"));
                }
            }
        }
    }

    public int checkNeckStatus(int status, int executedTime) {
        int TimeStamp = time_Sleep / 2;
        int count = 0, CounterOfLowerBound = (int) Math.floor(executedTime / TimeStamp * 0.9f);   // Check the status after 90% of the max. of yawTime or pitchTime
        int CounterOfTimeout = (int) Math.ceil((executedTime + RESPONDING_TIME) / TimeStamp);
        do {
            try {
                Thread.sleep(TimeStamp);
            } catch (InterruptedException e) {
                e.printStackTrace();
            }
            if (status > e_rtn.Initial) {
//                status = mSafetyManager.checkProtection(mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.TempFlag], mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.CurrentFlag], mRobotSensorManager.mSensorInfo);
                status = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.CONTRL_NECK);
                if (count >= CounterOfLowerBound &&
                        ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.NeckStatus] & e_Neck.YawBusy) | (mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.NeckStatus] & e_Neck.PitchBusy)) == 0) {
                    break;    // Finish the neck motion and status
                } else if (!((status <= e_rtn.OT_Neck_Yaw && status > e_rtn.OT_Wheel_L) || (status <= e_rtn.OC_Neck_Yaw && status > e_rtn.OC_Wheel_L) || (status <= e_rtn.OL_Neck_Yaw && status >= e_rtn.OL_Wheel_L))) {
                    status = e_rtn.Pass; //Just return status about neck motors
                }
            }
            count++;
        }
        while (count < CounterOfTimeout && status >= 0 && NeckStopFlag == 0);   // NeckStopFlag added while StopNeck is triggered on 2017/7/13

        if (status > e_rtn.Initial && count >= CounterOfTimeout) {
            Log.i(TAG, String.format("Time out(%d, %d) with NeckStatus: %d, OCP/OLP/OTP = (%d, %d)", count, CounterOfTimeout, mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.NeckStatus], mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.CurrentFlag], mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.TempFlag]));
            status = e_rtn.FailTimeout;
        } else if (NeckStopFlag == 1) {
            Log.i(TAG, String.format("Terminated by stop command: Stop(motorNo = 5 or 6, stopTime = xxx) "));
            NeckStopFlag = 0;   // Reset the flag as 0 for the following process.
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

                Log.i(TAG, String.format("SensorStatus[e_Status.BaseStatus]>>5: %d", mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] >> 5));
                if (mRobotSensorManager.DataScienceDetectionStatus != e_BumpingStatus.Nothing)
                    Log.i(TAG, String.format("DataScienceDetectionStatus: %d", mRobotSensorManager.DataScienceDetectionStatus));

                bufIndex = mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] >> 5;  // The 5th~7th bits indicate the index of the buffer in MCU

                status = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.REL_MOVE_TO); // Check locomotion safety including drop, bumping and protection
                setBaseTurningCoeffBridge(); // RobotAvoidanceManager
                Log.i(TAG, String.format("Loco. Status(Status, index) = (%d, %d)", mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus], mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] >> 5)); // The 5th~7th bits indicate the index of the buffer in MCU
            } catch (InterruptedException e) {
                e.printStackTrace();
            }

        }
        while ((bufIndex > 5) && (status >= e_rtn.Initial) && (mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.Busy) > 0);

        // Check and analyze the base status
//        status = mSafetyManager.checkBaseSafety(status, mRobotSensorManager.mSensorInfo);
        if(status > e_rtn.Initial)
            status = mSafetyManager.checkObstacleAvoidanceTimeout(mRobotSensorManager.mSensorInfo);
        Log.i(TAG, String.format("checkLocoMotionBuffer : BaseStatus = %d ; return = %d", mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.BaseStatus], status));

        return status;
    }

    /**
     * Check the status while docking to the station
     *
     * @return >0 Pass; <0 Fail
     */
    private int checkDockingStatus() {
        int Status = 0, State, OldStatus = 0;
        int result = e_rtn.Initial, SampleCount = 0;
        int timeout_goBackDocking = (int) (180.0f * 1000.0f / time_Sleep);   // timeout = 180 sec
        docking_StatusBusy = true;
        isDockingMoveForwardError = false;

        try {   // Check the process every 100 msec
            while (true) {
                SampleCount++;
                Thread.sleep(time_Sleep);

                Status = mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DockingStatus];
                State = Status & 0x0F;      // The lower 4 bits are used to record the state machine of the docking process
                if (Status != OldStatus) {
                    OldStatus = Status;
                    Log.i(TAG, String.format("checkDockingStatus(Status, State) @ MCU = %d (Hex), %d", Status, State) + mMotionUtil.generateSensorInfoStringForDocking(mRobotSensorManager.mSensorInfo));
                }
//                Log.i(TAG, String.format("checkDockingStatus(Status, State) @ MCU = %d (Hex), %d", Status, State) + mMotionUtil.generateSensorInfoStringForDocking(mRobotSensorManager.mSensorInfo));

                // Check state in SafetyManager
                result = mSafetyManager.checkSafety(mRobotSensorManager.mSensorInfo, e_SafetyManager.DOCKING_HOME);
                if ((result < e_rtn.Initial)) {      // OCP, OLP or OTP / bumping / drop
                    Log.i(TAG, String.format("checkDockingStatus(Status, State, result) = %d (Hex), %d, %d", Status, State, result) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
                    State = result;
                    break;
                } else if (!docking_StatusBusy) {    // If the docking stop is pressed, the status will become false.
                    Log.i(TAG, "checkDockingStatus: docking_StatusBusy is false! (Someone terminated the docking process!)");
                    if (!isRobotLifted) State = e_rtn.FailDocking_Terminate;  // This error code should be modified.
                    else State = e_rtn.FailDropIR_Lifted;
                    break;
                } else if (SampleCount > timeout_goBackDocking) {
                    State = e_rtn.FailDocking_Timeout;
                    break;
                } else if ((Status & e_Docking.Busy) == 0) {
                    // In this case, the robot is stopped successfully/failed.
                    if (State == e_Docking.moveForwardSearchAgain || State == e_Docking.moveForwardALittleBit || State == e_Docking.moveBackwardSearchAgain) {
                        break;
                    } else if (State == e_Docking.Finish) {
                        // In case, the robot moves backward over the contact pin. TY 2017/03/02
                        if ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DockingStatus] & e_Docking.ContactDockingStation) == 0) {
                            try {
                                resetIMUBridge();
                                basePosCtrlBridge(0.3f, 0, 0, 4, e_AvoidMode.ByPass);
                            } catch (RemoteException e) {
                                e.printStackTrace();
                            }

                            State = e_Docking.moveForwardSearchAgain;
                        } else State = e_rtn.Pass;
                        break;
                    } else if (State == e_Docking.Error_Timeout) {
                        State = e_rtn.FailDocking_Error;
                        break;
//                    } else if (State == e_Docking.Abort) {
//                        State = e_rtn.FailDocking_Abort;
//                        break;
                    }   // What's the "else" case?
                }
            }
        } catch (InterruptedException e) {
            e.printStackTrace();
            State = e_rtn.RemoteException;
        }

        try {
            resetIMUBridge();
        } catch (RemoteException e) {
            e.printStackTrace();
        }
        Log.i(TAG, String.format("checkDockingStatus(Status, State) @Android = %d (Hex), %d; DockIR_L/C/R(%.0f, %.0f, %.0f)", Status, State, mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.DockIR_Left], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.DockIR_Center], mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.DockIR_Right]) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));
        return State;
    }

    public void UpdateKidnapping(boolean kidnappingFlag) {
        isRobotLifted = kidnappingFlag;
        Log.i(TAG, String.format("isRobotLifted = %b", isRobotLifted));
    }

    private float PosConstraint(float PosY, float PosZ) { // input unit is mm now, just for test

        if (PosY > PosY_Up || PosY < PosY_Down || PosZ > PosZ_Up || PosZ < PosZ_Down) {
            return 0;
        } else {
            int count = 0;
            float PosX = (float) (p00 + p10 * PosY + p01 * PosZ + p20 * Math.pow(PosY, 2) + p11 * PosY * PosZ + p02 * Math.pow(PosZ, 2) + p21 * Math.pow(PosY, 2) * PosZ
                    + p12 * PosY * Math.pow(PosZ, 2) + p03 * Math.pow(PosZ, 3));

            double A = Math.cos(alpha) * (PosX - Math.sin(alpha) * neck_z)
                    - Math.sin(alpha) * (PosZ - Math.cos(alpha) * neck_z);
            double B = Math.sqrt(Math.pow(A, 2) + Math.pow(PosY, 2));

            double C = Math.sin(alpha) * (PosX - Math.sin(alpha) * neck_z)
                    + Math.cos(alpha) * (PosZ - Math.cos(alpha) * neck_z);

            double x = (Math.pow((B - neck_x), 2) + Math.pow(C, 2));

            double y = (Math.pow(panel_x, 2) + Math.pow(panel_z, 2));

            double mConstrain = Math.abs((x - y) / y);
            mConstrain = 1.0 - mConstrain * 1.0;

            do {
                if (mConstrain > 1) {
                    PosX--;
                } else {
                    PosX++;
                }
                A = Math.cos(alpha) * (PosX - Math.sin(alpha) * neck_z)
                        - Math.sin(alpha) * (PosZ - Math.cos(alpha) * neck_z);
                B = Math.sqrt(Math.pow(A, 2) + Math.pow(PosY, 2));

                C = Math.sin(alpha) * (PosX - Math.sin(alpha) * neck_z)
                        + Math.cos(alpha) * (PosZ - Math.cos(alpha) * neck_z);

                x = (Math.pow((B - neck_x), 2) + Math.pow(C, 2));

                y = (Math.pow(panel_x, 2) + Math.pow(panel_z, 2));

                mConstrain = Math.abs((x - y) / y);
                mConstrain = 1.0 - mConstrain * 1.0;
                count++;
            } while (mConstrain > 1.05 || mConstrain < 0.95);
            Log.i(TAG, String.format("Constrain = %3.3f, PosX = %3.2f, PosY = %3.2f, PosZ = %3.2f, count = %d", mConstrain, PosX, PosY, PosZ, count));

            return PosX;
        }
    }

    public void enableAntiDropping(byte DropIRNo, boolean mode) {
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
            Log.i(TAG, String.format("Enable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.Vendor, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]));
        } else {
            Log.i(TAG, String.format("Disable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.Vendor, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]));
        }
    }

    public void enableAntiDroppingForMotion(byte DropIRNo, boolean mode) {
        byte[] iCmdData;

        if (mode) {
            iCmdData = new byte[]{00, 03, 00, 01, 03, DropIRNo, 00, 00};    // 00: Enable the Anti-Dropping mechanism
        } else {
            iCmdData = new byte[]{00, 03, 00, 01, 03, DropIRNo, 01, 00};    // 01: Disable the Drop IR functions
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
            Log.i(TAG, String.format("Enable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.Vendor, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]));
        } else {
            Log.i(TAG, String.format("Disable Drop IR(%d) %d, %d, %d, %d, %d, %d, %d", e_CmdID.Vendor, iCmdData[0], iCmdData[1], iCmdData[2], iCmdData[3], iCmdData[4], iCmdData[5], iCmdData[6]));
        }
    }

    private int recoverFromAntiDrop(int status) throws RemoteException {
        Log.i(TAG, String.format("There is a cliff in front of me"));
        float RotateSpeed = 0.75f, turnDir = 1;
        short Volume = 1, Index = 0, count = 0, timeout_AntiDrop = 48;   // 3.1415/RotateSpeed = 4.2 sec = 42*100. However, due to the acceleration, the time interval is extended to 4.8 sec
        float[] targetPose = new float[]{-BackwardDist, 0, 0};

        if (status == e_rtn.FailDropIR_L70 || status == e_rtn.FailDropIR_LR70 || status == e_rtn.FailDropIR_L45 || status == e_rtn.FailDropIR_LR45) {
            turnDir = -1;   // CW
        }   // else ( status== e_rtn.FailDropIR_R70 ) turnDir = 1;

        try {
            Thread.sleep(2000);
            if (mRobotSendCommand.sendCommand(MoveToSize(Volume)) > e_rtn.Initial) {                  // Move backward about -0.095 m
                if (mRobotSendCommand.sendCommand(relMoveTo(Volume, Index, targetPose, e_AvoidMode.ByPass)) < e_rtn.Initial)   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
                    status = e_rtn.FailSendCmdData;
            } else {
                status = e_rtn.FailSendCmdData;
                Log.i(TAG, String.format("recoverFromAntiDrop: Fail send command size"));
            }
            Thread.sleep(1000);

            if ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0) { // To avoid a situation that robot can't move backward
                setTaskSpaceVel(0, 0, 0.1f, e_AvoidMode.Normal);
                status = e_rtn.FailDropIR_RecoverFail;
            } else {
                // Rotate the base in opposite of DropIR_L/R70 until L/R45 are not triggered or timeout (about 180 degrees).
                setTaskSpaceVel(0, turnDir * RotateSpeed, 1, gAvoidMode);
                while (((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45) > 0 || (mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45) > 0) && count < timeout_AntiDrop) {
                    count++;
                    Thread.sleep(100);
                }
                Log.i(TAG, String.format("Recover & Stop"));
                setTaskSpaceVel(0, 0, 0.1f, e_AvoidMode.Normal);
                if (mRobotSendCommand.sendCommand(MoveToSize(Volume)) > e_rtn.Initial) {                  // Move backward about -0.095 m
                    if (mRobotSendCommand.sendCommand(relMoveTo(Volume, Index, new float[]{0, 0, (float) (turnDir * Math.toRadians(RotateAngle))}, (short) 0)) < e_rtn.Initial)    // Disable the obstacle avoidance for preventing from interfereing the backward movement.
                        status = e_rtn.FailSendCmdData;
                } else {
                    status = e_rtn.FailSendCmdData;
                    Log.i(TAG, String.format("recoverFromAntiDrop: Fail send command size"));
                }
            }

        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        Log.i(TAG, String.format("Recover from FailDropIR: %d", status) + mMotionUtil.generateSensorInfoString(mRobotSensorManager.mSensorInfo));

        return status;
    }

    private int recoverFromBumping(int status) throws RemoteException {
        RecoverBumpingFinish = false;

        Log.i(TAG, String.format("I hit something!"));
        short Volume = 1, Index = 0;
        float[] targetPose = new float[]{-BackwardDist, 0, 0};
        float LinearVel = (mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel] + mRobotSensorManager.mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel]) / 2;
        float followUser_Stop_Amax = Math.max(LinearVel * LinearVel / (2 * 0.18f), 0.7f);  // From experiments, max. accel = 0.7f, i.e. the braking dist. = 0.18 m at 0.5 m/sec, will not cause nodding behavior;  // Change the max. deceleration for quickly stopping the robot while bumping event is triggered. Requested by Clyde on 2017/8/18

        setBaseAccelerationBridge(new float[]{followUser_Stop_Amax, followUser_Stop_Amax});
        setTaskSpaceVel(0, 0, 0.1f, e_AvoidMode.Normal);    // Terminate the current process first, and then move backward about -0.095 m
        try {
            Thread.sleep(2000);
            setBaseAccelerationBridge(new float[]{RobotSpec.Amax, RobotSpec.Amax});     // Recover to the default max. acceleration = 0.5 m/s^2
            if (mRobotSendCommand.sendCommand(MoveToSize(Volume)) > e_rtn.Initial) {                  // Move backward about -0.095 m
                if (mRobotSendCommand.sendCommand(relMoveTo(Volume, Index, targetPose, e_AvoidMode.ByPass)) < e_rtn.Initial)   // Disable the obstacle avoidance for preventing from interfering the backward movement.
                    status = e_rtn.FailSendCmdData;
            } else {
                status = e_rtn.FailSendCmdData;
                Log.i(TAG, String.format("recoverFromBumping: Fail send command size"));
            }
            Thread.sleep(1000);
            if ((mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0) {
                setTaskSpaceVel(0, 0, 0.1f, e_AvoidMode.Normal);
                status = e_rtn.Bumping_RecoverFail;
            }
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        mRobotSensorManager.DataScienceDetectionStatus = e_BumpingStatus.Nothing;
        return status;
    }

    private void clearProtection(boolean NeckFlag, boolean BaseFlag) {
        int CmdID = e_CmdID.Vendor;

        try {
            mRobotSensorManager.DataScienceDetectionStatus = e_BumpingStatus.Nothing;
            if (mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.CurrentFlag] > 0 || mRobotSensorManager.mSensorInfo.SensorStatus[e_Status.TempFlag] > 0) {      // Only execute while any OCP/OLP/OTP flag at neck or base is raised.
                for (byte type = 0; type < 3; type++) {                                            // type = 0 (OCP), 1 (OLP), 2 (OTP)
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
        } catch (RemoteException e) {
            e.printStackTrace();
        }

        // Sleep 20 ms for making sure that the status is updated and clear after the command is sent.
        try {
            Thread.sleep(20);
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
    }

    public void sendMapToAstarPathPlanning(ArrayList<Uri> uri) {
        mAstarPathPlanning.setUriList(uri);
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
                    if (rel_seg_path.size() > 1) {
                        rel_seg_path.add(0, new Path2D(0.0f, 0.0f, pt_angle, rel_seg_path.get(0).Mode, rel_seg_path.get(0).sessionID, rel_seg_path.get(0).submapID));
                        return 1;
                    } else {
                        // Condition 2
                        return -2;
                    }
                } else {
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

    /**
     * Input safety check for overflow or under control tolerance
     *
     * @param x     moving distance that in robot facing direction
     * @param y     moving distance that in robot side direction
     * @param theta angular distance
     * @return
     */
    public int blockNonsenseCommand(float x, float y, float theta, float time) {
        int result = e_rtn.Initial;
        if (Math.abs(x) >= (Short.MAX_VALUE / MCU_UNIT_M) || Math.abs(y) >= (Short.MAX_VALUE / MCU_UNIT_M)
                || Math.abs(theta) >= (Short.MAX_VALUE / MCU_UNIT_DEG) || Math.abs(time) > (Short.MAX_VALUE / MCU_UNIT_MSEC)
                || time < 0) {
            Log.i(TAG, String.format("The input command is overflow!"));
            result = e_rtn.FailOverflow;
        } else {
            float distance_Cmd = (float) Math.sqrt(x * x + y * y);
            if (distance_Cmd <= RobotSpec.distance_min && Math.abs(theta) <= RobotSpec.angle_min) {
                Log.i(TAG, String.format("The input command is too small!"));
                result = e_rtn.BlockCommand;
            } else result = e_rtn.Pass;
        }

        return result;
    }


    // RobotAvoidanceManager
    public void setObstacle(float[] inputs) {
        cvObstacle = inputs;
    }
}