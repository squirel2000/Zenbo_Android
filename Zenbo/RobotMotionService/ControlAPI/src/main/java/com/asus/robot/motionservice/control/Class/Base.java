package com.asus.robot.motionservice.control.Class;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class Base {
    public float[] TaskSPD;
    public float[] JointSPD;

    public Base() {
        this.TaskSPD = new float[] {0, 0};
        this.JointSPD = new float[] {0, 0};
    }

}