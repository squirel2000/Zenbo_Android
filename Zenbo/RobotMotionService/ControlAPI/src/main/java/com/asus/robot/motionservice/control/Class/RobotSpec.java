package com.asus.robot.motionservice.control.Class;

/**
 * Created by TingYing_Wu on 2016/11/25.
 */

public class RobotSpec {
    // final static variables
    // Hardware, mechanical parameters matched with those defined in MCU
    public final static float maxYawAngle = (float) Math.toRadians(45), minYawAngle = (float) Math.toRadians(-45), maxYawVel = (float) Math.toRadians(150);   // Not confirm yet
    public final static float maxPitchAngle = (float) Math.toRadians(55), minPitchAngle = (float) Math.toRadians(-15), maxPitchVel = (float) Math.toRadians(140);
    public final static float WHEELBASE_m = 0.2147f;       // WHEELBASE_m = 0.2147 m
    public final static float WHEELBASEBy2_m = 0.10735f;       // WHEELBASEBy2_m = 0.10735 (m) = 0.2147/2 m

    // Modified on 2016/12/15
    public static float Vmax = 0.5f;      // 4 (rad/s) / 360*2*PI*radius : (m/sec)
    public static float Amax = 0.5f;      // 4 (rad/s) / 360*2*PI*radius : (m/sec^2)
    public static float[] maxTaskSPD = {Vmax, Vmax / WHEELBASEBy2_m};                     // in m/sec and rad/sec
    // MCU tolerance range
    public static float distance_min = 0.04f, angle_min = (float) Math.toRadians(2.5f);

    public void setVmax(float Vmax) {
        this.Vmax = Vmax;
        this.maxTaskSPD = new float[]{Vmax, Vmax / WHEELBASEBy2_m};
    }

    public void setAmx(float Amax) {
        this.Amax = Amax;
    }

}
