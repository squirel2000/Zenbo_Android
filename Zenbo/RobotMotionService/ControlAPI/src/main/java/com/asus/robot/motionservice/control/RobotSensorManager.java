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

    StatusParser mStatusParser = new StatusParser();

    public SensorManager robotSensorManager;

    public final static int BUMP_MSG = 1;

    public final static int BUMP_SENSOR = 2;

    public static final int sampleTime = 100;   // Sampling Time for the sensor updated rate : 20 msec

    // Request feedback sensor RAW data type
    private static final int receivedSensorDataSize = 50;

    private int[] SensorStatus = new int[receivedSensorDataSize];

//    public int[] FirmwareInfo = new int[receivedSensorDataSize];

    private int[] mFirmwareInfo = new int[receivedSensorDataSize];

    public float[] SensorData = new float[receivedSensorDataSize];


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

    public void updateSensorStatus(byte[] mBufferr) {
        mStatusParser.onStatusChanged(mBufferr);
        SensorStatus = mStatusParser.getSensorStatus();
        mFirmwareInfo = mStatusParser.getFirmwareInfo();

        mSensorInfo.SensorStatus = mStatusParser.getSensorStatus();;
        mSensorInfo.FirmwareInfo = mStatusParser.getFirmwareInfo();;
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
     * Created by Justin_Liang on 2017/6/12.
     * This class is to parse mcu status like mobile status, neck status, dropIR flag ... etc
     */
    private class StatusParser {
        StatusParser() {
        }

        private int[] SensorStatus = new int[receivedSensorDataSize];

        private int[] FirmwareInfo = new int[receivedSensorDataSize];

        /**
         * size of each status ID
         */
        private final static int BASIC_SENSOR_SIZE = 14;

        private final static int FIRMWARE_VERSION_SIZE = 4;

        private final static int DROPIR_TYPE_SIZE = 1;

        private final static int CONTROLLER_LIMIT_SIZE = 6;

        private final static int CONTROLLER_OFFSET_SIZE = 4;

        private final static int CONTROLLER_PID_SIZE = 8;

        private final static int CALIBRATION_VALUE_SIZE = 5;

        /**
         * the ID of status from MCU
         */
        private final static int BASIC_SENSOR = 0x01;

        private final static int FIRMWARE_VERSION = 0x11;

        private final static int DROPIR_TYPE = 0x12;

        private final static int CONTROLLER_LIMIT = 0x13;

        private final static int CONTROLLER_OFFSET = 0x14;

        private final static int CONTROLLER_PID = 0x15;

        private final static int CALIBRATION_VALUE = 0x18;

        public void onStatusChanged(byte[] mBuffer) {
            int index = 3; // ID start index
            int segPacketSize, iRawData;
            while (index < mBuffer.length - 1) {
                switch (mBuffer[index]) {
                    case BASIC_SENSOR:
                        iRawData = index + 2;
                        segPacketSize = 4;
                        for(int i = 0; i < (BASIC_SENSOR_SIZE - 3); i++){ // timestamp is 4 bytes
                            SensorStatus[i] = statusParser(mBuffer, segPacketSize, iRawData);
                            iRawData += segPacketSize;
                            segPacketSize = 1;
                        }
                        index = iRawData;
//                    Log.i(TAG,String.format("BASIC_SENSOR DONE..."));
                        break;
//                    case FIRMWARE_VERSION:
//                        iRawData = index + 2;
//                        segPacketSize = 1;
//                        for(int i = 0; i < FIRMWARE_VERSION_SIZE; i++){
//                            FirmwareInfo[e_MCUIndex.Firmware0 + i] = statusParser(mBuffer, segPacketSize, iRawData);
//                            iRawData += segPacketSize;
//                        }
//                        index = iRawData;
////                    Log.i(TAG,String.format("FIRMWARE_VERSION DONE..."));
//                        break;
//                    case DROPIR_TYPE:
//                        iRawData = index + 2;
//                        segPacketSize = 1;
//                        for(int i = 0; i < DROPIR_TYPE_SIZE; i++){
//                            FirmwareInfo[e_MCUIndex.DropIRInfo + i] = statusParser(mBuffer, segPacketSize, iRawData);
//                            iRawData += segPacketSize;
//                        }
//                        index = iRawData;
////                    Log.i(TAG,String.format("DROPIR_TYPE DONE..."));
//                        break;
//                    case CONTROLLER_LIMIT:
//                        iRawData = index + 2;
//                        segPacketSize = 1;
//                        for(int i = 0; i < CONTROLLER_LIMIT_SIZE; i++){
//                            FirmwareInfo[e_MCUIndex.Limit0+ i] = statusParser(mBuffer, segPacketSize, iRawData);
//                            iRawData += segPacketSize;
//                        }
//                        index = iRawData;
////                    Log.i(TAG,String.format("CONTROLLER_LIMIT DONE..."));
//                        break;
//                    case CONTROLLER_OFFSET:
//                        iRawData = index + 2;
//                        segPacketSize = 1;
//                        for(int i = 0; i < CONTROLLER_OFFSET_SIZE; i++){
//                            FirmwareInfo[e_MCUIndex.Offset0 + i] = statusParser(mBuffer, segPacketSize, iRawData);
//                            iRawData += segPacketSize;
//                        }
//                        index = iRawData;
////                    Log.i(TAG,String.format("CONTROLLER_OFFSET DONE..."));
//                        break;
//                    case CONTROLLER_PID:
//                        iRawData = index + 2;
//                        segPacketSize = 1;
//                        for(int i = 0; i < CONTROLLER_PID_SIZE; i++){
//                            FirmwareInfo[e_MCUIndex.PID0 + i] = statusParser(mBuffer, segPacketSize, iRawData);
//                            iRawData += segPacketSize;
//                        }
//                        index = iRawData;
////                    Log.i(TAG,String.format("CONTROLLER_PID DONE..."));
//                        break;
//                    case CALIBRATION_VALUE:
//                        iRawData = index + 2;
//                        segPacketSize = 1;
//                        for(int i = 0; i < (CALIBRATION_VALUE_SIZE - 1); i++){
//                            if(i < 3){
//                                FirmwareInfo[e_MCUIndex.CalibrationType + i] = statusParser(mBuffer, segPacketSize, iRawData);
//                                iRawData += segPacketSize;
//                            }else{
//                                int dataLowPart = statusParser(mBuffer, segPacketSize, iRawData);
//                                int dataHighPart = statusParser(mBuffer, segPacketSize, iRawData + 1);
//                                if(dataLowPart < 0) {
//                                    if (dataHighPart < 0)
//                                        FirmwareInfo[e_MCUIndex.CalibrationType + i] = (dataLowPart + 256) + (dataHighPart + 256) * 256;
//                                    else
//                                        FirmwareInfo[e_MCUIndex.CalibrationType + i] = (dataLowPart + 256) + dataHighPart * 256;
//                                }
//                                else {
//                                    if (dataHighPart < 0)
//                                        FirmwareInfo[e_MCUIndex.CalibrationType + i] = dataLowPart + (dataHighPart + 256) * 256;
//                                    else
//                                        FirmwareInfo[e_MCUIndex.CalibrationType + i] = dataLowPart + dataHighPart * 256;
//                                }
//                                iRawData += segPacketSize * 2;
//                            }
//                        }
//                        index = iRawData;
////                    Log.i(TAG,String.format("CALIBRATION_VALUE DONE..."));
//                        break;
                    default:
                        if(index < mBuffer.length - 1){
                            index = index + mBuffer[index + 1] + 2;
                        }
//                    Log.i(TAG,String.format("default DONE..."));
                        break;
                }
            }
//        Log.i(TAG,String.format("onStatusChanged DONE..."));
        }

        /**
         * Decodes the packet from MCU
         *
         * @param mBuffer       packet from MCU
         * @param segPacketSize segment packet size
         * @param iData         the index which data start
         * @return decoded status
         */
        private int statusParser(byte[] mBuffer, int segPacketSize, int iData) {
            byte[] arr = new byte[]{0, 0, 0, 0};
            if (segPacketSize == 1)
                arr = new byte[]{0, 0, 0, mBuffer[iData]};
            else if (segPacketSize == 2)
                arr = new byte[]{0, 0, mBuffer[iData + 1], mBuffer[iData]};
            else if (segPacketSize == 4)
                arr = new byte[]{mBuffer[iData + 3], mBuffer[iData + 2], mBuffer[iData + 1], mBuffer[iData]};

            ByteBuffer wrapped = ByteBuffer.wrap(arr);

            return (wrapped.getInt());
        }

        public int[] getSensorStatus() {
            return SensorStatus;
        }

        public int[] getFirmwareInfo() {
            return FirmwareInfo;
        }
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
