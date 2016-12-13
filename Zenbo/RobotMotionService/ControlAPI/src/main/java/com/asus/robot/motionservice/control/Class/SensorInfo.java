package com.asus.robot.motionservice.control.Class;

/**
 * Created by TingYing_Wu on 2016/12/5.
 */

public class SensorInfo {
    private final String TAG = "SensorInfo";

    public float[] SensorData;
    public int[] SensorStatus;
    public int[] FirmwareInfo;

    public void SensorInfo() {
        this.SensorData = new float[]{0};
        this.SensorStatus = new int[]{0};
        this.FirmwareInfo = new int[]{0};
    }

    public SensorInfo updateSensorInfo(float[] SensorData, int[] SensorStatus, int[] FirmwareInfo) {
        this.SensorData = SensorData;
        this.SensorStatus = SensorStatus;
        this.FirmwareInfo = FirmwareInfo;
        return this;
    }

}
