package com.asus.robot.motionservice.control;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class followUser {
    private final static String TAG = "followUser";

    // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
    private final static float[] UpperBound = {0.50f, 0.50f, 0.50f, 0.25f, 0.25f};
    private final static float[] LowerBound = {0.35f, 0.35f, 0.35f, 0.15f, 0.15f};
    private final static float[] VectorAngle = {0.34906585f, 0, -0.34906585f, 1.3962634f,  -1.3962634f};   // Heading directions of sonars (20, 0, -20, 80, -80) deg = (0.3491, 0, -0.3491, 1.3962634, -1.3962634) rad

    MotionAPI mMotionAPI = new MotionAPI();
    private float[] SensorData;




}
