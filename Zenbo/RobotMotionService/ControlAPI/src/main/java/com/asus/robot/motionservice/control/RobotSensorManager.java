package com.asus.robot.motionservice.control;

import android.content.Context;
import android.hardware.SensorManager;

/**
 * Created by Lucas2_Lin on 2017/3/31.
 */

public class RobotSensorManager {
    private final String TAG = this.getClass().getSimpleName();

    private Context context;

    public Context getContext() {
        return context;
    }

    public void setContext(Context context) {
        this.context = context;
    }

    public SensorManager robotSensorManager;

    public void setSensorManager(SensorManager mSensorManager) {
        robotSensorManager = mSensorManager;
    }
}
