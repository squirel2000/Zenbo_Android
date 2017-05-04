package com.asus.robot.motionservice.control.Class;

import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;

/**
 * Created by TingYing_Wu on 2016/12/5.
 */

public class SensorInfo {
    private final String TAG = "SensorInfo";

    // Request feedback sensor RAW data type
    static final int receivedSensorDataSize = 50;
    public float[] SensorData = new float[receivedSensorDataSize];
    public int[] SensorStatus = new int[receivedSensorDataSize];
    public int[] FirmwareInfo = new int[receivedSensorDataSize];
    public int BumpingStatus = e_BumpingStatus.Nothing;


    public SensorInfo updateSensorData(float[] SensorData) {
        this.SensorData = SensorData;
        return this;
    }

}
