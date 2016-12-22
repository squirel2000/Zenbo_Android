package com.asus.robot.motionservice.control.Class;

import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;

/**
 * Created by TingYing_Wu on 2016/12/5.
 */

public class SensorInfo {
    private final String TAG = "SensorInfo";

    public float[] SensorData;
    public int[] SensorStatus;
    public int[] FirmwareInfo;
    public int BumpingStatus;

    public void SensorInfo() {
        this.SensorData = new float[]{0};
        this.SensorStatus = new int[]{0};
        this.FirmwareInfo = new int[]{0};
        this.BumpingStatus = e_BumpingStatus.Nothing;
    }

    public SensorInfo updateSensorInfo(float[] SensorData, int[] SensorStatus, int[] FirmwareInfo, int BumpStatus) {
        this.SensorData = SensorData;
        this.SensorStatus = SensorStatus;
        this.FirmwareInfo = FirmwareInfo;
        this.BumpingStatus = BumpStatus;
        return this;
    }

}
