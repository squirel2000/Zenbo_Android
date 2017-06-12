package com.asus.robot.motionservice.control;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.util.Log;

import com.asus.robot.motionservice.control.Class.SensorInfo;
import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;
import com.asus.robot.motionservice.control.Constant.e_MCUIndex;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_SensorManager;
import com.asus.robot.motionservice.control.Constant.e_Status;

import java.nio.ByteBuffer;

/**
 * Created by Lucas2_Lin on 2017/3/31.
 */

public class RobotSensorManager extends Thread implements SensorEventListener {
    private final String TAG = this.getClass().getSimpleName();

    private Context context;

    public Context getContext() {
        return context;
    }

    public void setContext(Context context) {
        this.context = context;
    }

    SensorInfo mSensorInfo = new SensorInfo();

    public SensorManager robotSensorManager;

    public final static int BUMP_MSG = 1;

    public final static int BUMP_SENSOR = 2;

    public static final int sampleTime = 100;   // Sampling Time for the sensor updated rate : 20 msec

    /**
     * Parse data packet received from MCU. Note that "aa55"
     * TimeStamp, DropIRFlag, SonarFlag, currentFlag, TempFlag, NeckStatus, BaseStatus, BatteryStatus
     * LeftWheelEnc, RightWheelEnc, NeckYawEnc, NeckPitchEnc,
     */
    private short[] index = {5, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};

    private short[] dataLength = {4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};


    // Request feedback sensor RAW data type
    static final int receivedSensorDataSize = 50;

    private int[] SensorStatus = new int[receivedSensorDataSize];

//    public int[] FirmwareInfo = new int[receivedSensorDataSize];

    private int[] mFirmwareInfo = new int[receivedSensorDataSize];

    private float[] SensorData = new float[receivedSensorDataSize];

    private final static int FirmwareNo = 0x11, DropIRtype = 0x12, ControllerLimit = 0x13, ControllerOffset = 0x14, ControllerPID = 0x15;

    /**
     * the ID of status from MCU
     */
    private final static int BASIC_SENSOR = 0x01;

    private final static int FIRMWARE_VERSION = 0x11;

    private final static int DROPIR_TYPE = 0x12;

    private final static int CONTROLLER_LIMIT = 0x13;

    private final static int CONTROLLER_OFFSET = 0x14;

    private final static int CONTROLLER_PID = 0x15;

    // Data science
    public int DataScienceDetectionStatus = e_BumpingStatus.Nothing;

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
        return mFirmwareInfo;
    }

    public void updateSensorStatus(int[] sensorStatus, int[] firmwareInfo) {
        SensorStatus = sensorStatus;
        mFirmwareInfo = firmwareInfo;

        mSensorInfo.SensorStatus = sensorStatus;
        mSensorInfo.FirmwareInfo = firmwareInfo;
        mSensorInfo.BumpingStatus = DataScienceDetectionStatus;

    }


    public void setSensorManager(SensorManager mSensorManager) {
        robotSensorManager = mSensorManager;
    }


    @Override
    public void onSensorChanged(SensorEvent event) {

        if (event.sensor.getType() == e_SensorManager.TYPE_CAPACITY) {
//            Log.i(TAG, String.format("Cap touch: %d", (int)event.values[0]));
        } else if (event.sensor.getType() == e_SensorManager.TYPE_DROP_LASER) {
            SensorData[e_Sensor.TimeStamp] = (float) event.timestamp * 0.001f;      // The type of event.timestamp is long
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

            mSensorInfo = mSensorInfo.updateSensorData(SensorData);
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
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }

    // Initialize Sensor Manager
    // Sensors
    Sensor mCap, mSonar, mDropIR, mOdometry, mNeckEncoder, mWheelEncoder, mAvoidTarget;
    Sensor mAccelerometerRaw, mGyroscopeRaw, mMotor, mDockIR, mNeckTrajectory, mWheelTrajectory;

    public void initSensorManager() {

        mCap = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_CAPACITY);
        mDropIR = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_DROP_LASER);
        mSonar = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_SONAR);
        mOdometry = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_ODOMETRY);
        mNeckEncoder = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_NECK_ENCODER);
        mWheelEncoder = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_WHEEL_ENCODER);
        mAvoidTarget = robotSensorManager.getDefaultSensor(e_SensorManager.TYPE_AVOID_TARGET);
        mAccelerometerRaw = robotSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_BODY_ACCELEROMETER_RAW);
        mGyroscopeRaw = robotSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_BODY_GYROSCOPE_RAW);
        mMotor = robotSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_MOTOR);
        mDockIR = robotSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_DOCK_IR);
        mNeckTrajectory = robotSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_NECK_TRAJECTORY);
        mWheelTrajectory = robotSensorManager.getDefaultSensor(Sensor.TYPE_ROBOT_WHEEL_TRAJECTORY);
    }

    // Register Sensor Manager
    public void sensorManagerRegister() {

        robotSensorManager.registerListener(this, mCap, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mSonar, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mDropIR, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mOdometry, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mNeckEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mWheelEncoder, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mAvoidTarget, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mAccelerometerRaw, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mGyroscopeRaw, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mMotor, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mDockIR, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mNeckTrajectory, SensorManager.SENSOR_DELAY_FASTEST);
        robotSensorManager.registerListener(this, mWheelTrajectory, SensorManager.SENSOR_DELAY_FASTEST);
    }

    /**
     * Decodes the package from MCU and collects them into array as return
     * @param mBuffer
     */
    public void onStatusChanged(byte[] mBuffer){

    }

    public int[] sensorParser(byte[] mBuffer) {

        byte[] arr;
        int[] mSensorStatus = new int[receivedSensorDataSize];
        for (int i = 0; i < dataLength.length; i++) {
            if (dataLength[i] == 1) {
                arr = new byte[]{0, 0, 0, mBuffer[index[i]]};
            } else if (dataLength[i] == 2) {
                arr = new byte[]{0, 0, mBuffer[index[i] + 1], mBuffer[index[i]]};
            } else if (dataLength[i] == 4) {
                arr = new byte[]{mBuffer[index[i] + 3], mBuffer[index[i] + 2], mBuffer[index[i] + 1], mBuffer[index[i]]};
            } else {
                break;
            }
            ByteBuffer wrapped = ByteBuffer.wrap(arr);
            mSensorStatus[i] = wrapped.getInt();
        }
        return mSensorStatus;
    }

    public int[] getFirmwareInfo(byte[] mBuffer) {
        int index = 3, size = 0, count = 0; // first ID
        byte arr[];
        while ((index < mBuffer.length - 1)) {
            switch (mBuffer[index]) {
                case FirmwareNo:
                    size = 4;
                    count = 0;
                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerLimit:
                    size = 6;
                    count = 4;
                    arr = new byte[]{mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerOffset:
                    size = 4;
                    count = 10;
                    arr = new byte[]{mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;

                case ControllerPID:
                    size = 8;
                    count = 14;
                    arr = new byte[]{mBuffer[index + size - 6], mBuffer[index + size - 5], mBuffer[index + size - 4], mBuffer[index + size - 3], mBuffer[index + size - 2], mBuffer[index + size - 1], mBuffer[index + size], mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i];
                    }
                    index = index + size + 2;
                    break;
                case DropIRtype:
                    size = 1;
                    count = 45;
                    arr = new byte[]{mBuffer[index + size + 1]};
                    for (int i = 0; i < arr.length; i++) {
                        mFirmwareInfo[count + i] = arr[i] | 1 << 5; // 1<<5: receive checking flag
                    }
                    index = index + size + 2;
                    break;
                default:
                    size = (mBuffer[index + 1] & 0x000000FF);
//                    size = mBuffer[index+1];
                    index = index + size + 2;
                    if (index < 0)
//                        Log.i(TAG,String.format("mBuffer.size: %x",size));
                        index = mBuffer.length;
                    break;
            }
        }
        return mFirmwareInfo;
    }

    public String convertStatusMsg(int[] mSensorStatus, float[] mSensorData, int[] mFirmwareInfo) {
        // convert into degree and meter
        return (String.format(" TimeStamp: %.3f(sec)\n" +
                        " OverCurrent: %d, Drop: %d, OverTemp: %d, Neck: %d, Mobile: %d, Docking: %d, Buffer: %d, EVB: %d\n" +
                        " LeftWheel: %3.3f(deg), RightWheel: %3.3f(deg), NeckYaw: %3.3f(deg), NeckPitch: %3.3f(deg)\n" +
                        " Task.x: %3.3f(m), Task.y: %3.3f(m), Task.theta: %3.3f(deg)\n" +
                        " AvoidTarget.x: %3.3f(m), AvoidTarget.y: %3.3f(m)\n" +
                        "Sonar_FL: %3.2f(m), Sonar_FC: %3.2f(m), Sonar_FR: %3.2f(m), Sonar_Left: %3.2f(m), Sonar_Right: %3.2f(m)\n" +
                        "FW.No: %d.%d.%d.%d, Limit: %d.%d.%d.%d.%d.%d, Offset: %d.%d.%d.%d, PID: %d.%d.%d.%d.%d.%d.%d.%d, DropIR.type: %d",
                (float) mSensorStatus[e_Status.TimeStamp] / 1000,
                mSensorStatus[e_Status.CurrentFlag], mSensorStatus[e_Status.DropIRFlag], mSensorStatus[e_Status.TempFlag], mSensorStatus[e_Status.NeckStatus], mSensorStatus[e_Status.BaseStatus], mSensorStatus[e_Status.DockingStatus], mSensorStatus[e_Status.PathPlanningStatus], mSensorStatus[e_Status.ExceedVelBound],
                Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckYawEnc]), Math.toDegrees(mSensorData[e_Sensor.NeckPitchEnc]),
                mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], Math.toDegrees(mSensorData[e_Sensor.Odometry_Theta]),
                mSensorData[e_Sensor.AvoidTarget_X], mSensorData[e_Sensor.AvoidTarget_Y],
                mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right],
                mFirmwareInfo[e_MCUIndex.Firmware0], mFirmwareInfo[e_MCUIndex.Firmware1], mFirmwareInfo[e_MCUIndex.Firmware2], mFirmwareInfo[e_MCUIndex.Firmware3], mFirmwareInfo[e_MCUIndex.Limit0], mFirmwareInfo[e_MCUIndex.Limit1], mFirmwareInfo[e_MCUIndex.Limit2], mFirmwareInfo[e_MCUIndex.Limit3], mFirmwareInfo[e_MCUIndex.Limit4], mFirmwareInfo[e_MCUIndex.Limit5], mFirmwareInfo[e_MCUIndex.Offset0], mFirmwareInfo[e_MCUIndex.Offset1], mFirmwareInfo[e_MCUIndex.Offset2], mFirmwareInfo[e_MCUIndex.Offset3], mFirmwareInfo[e_MCUIndex.PID0], mFirmwareInfo[e_MCUIndex.PID1], mFirmwareInfo[e_MCUIndex.PID2], mFirmwareInfo[e_MCUIndex.PID3],
                mFirmwareInfo[e_MCUIndex.PID4], mFirmwareInfo[e_MCUIndex.PID5], mFirmwareInfo[e_MCUIndex.PID6], mFirmwareInfo[e_MCUIndex.PID7], mFirmwareInfo[e_MCUIndex.DropIRInfo]));
    }
}
