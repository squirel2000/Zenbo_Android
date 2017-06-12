package com.asus.robot.motionservice.controlclient.Class;

import com.asus.robot.motionservice.controlclient.constant.e_MCUIndex;

import java.nio.ByteBuffer;

/**
 * Created by Justin_Liang on 2017/6/12.
 * This class is to parse mcu status like mobile status, neck status, dropIR flag ... etc
 */

public class StatusParser {
    private static final String TAG = StatusParser.class.getSimpleName();

    public StatusParser(){
    }

    /**
     * Data structure of Basic sensor status
     */
    private final static int BASIC_SENSOR_ID = 3;

    private final static int BASIC_SENSOR_SIZE = 4;

    private short[] index = {5, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};

    private short[] dataLength = {4, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

    private static final int receivedSensorDataSize = 50;

    private static int[] SensorStatus = new int[receivedSensorDataSize];

    /**
     * Data structure of Firmware Info.
     */
    private short[]

    private static float[] FirmwareInfo = new float[receivedSensorDataSize];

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

    public void onStatusChanged(byte[] mBuffer){
        if(mBuffer[BASIC_SENSOR_ID] == BASIC_SENSOR)
            statusParser(mBuffer);
        else if(mBuffer[BASIC_SENSOR_SIZE + 1] == FIRMWARE_VERSION)
    }

    private int[] statusParser(byte[] mBuffer) {

        byte[] arr;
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
            SensorStatus[i] = wrapped.getInt();
        }
        return SensorStatus;
    }
}
