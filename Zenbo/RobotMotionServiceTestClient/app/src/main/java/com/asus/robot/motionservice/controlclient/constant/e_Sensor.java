package com.asus.robot.motionservice.controlclient.constant;


/**
 * Created by gaujei on 4/14/16.
 */
public class e_Sensor {
    public final static int LeftWheelEnc = 0;
    public final static int RightWheelEnc = 1;
    public final static int NeckYawEnc = 2;
    public final static int NeckPitchEnc = 3;
    public final static int Odometry_X = 4;
    public final static int Odometry_Y = 5;
    public final static int Odometry_Theta = 6;
    public final static int AvoidTarget_X = 7;
    public final static int AvoidTarget_Y = 8;

    // DropIR distance (uint16) : B60, R70, R45, L70, L45
    public final static int DropIR_Dist_B60 = 9;
    public final static int DropIR_Dist_R70 = 10;
    public final static int DropIR_Dist_R45 = 11;
    public final static int DropIR_Dist_L70 = 12;
    public final static int DropIR_Dist_L45 = 13;
    // DropIR rate
//    public final static int DropIR_Rate_B60 = 14;
//    public final static int DropIR_Rate_R70 = 15;
//    public final static int DropIR_Rate_R45 = 16;
//    public final static int DropIR_Rate_L70 = 17;
//    public final static int DropIR_Rate_L45 = 18;

    public final static int Sonar_FL = 14;
    public final static int Sonar_FC = 15;
    public final static int Sonar_FR = 16;
    public final static int Sonar_Left = 17;
    public final static int Sonar_Right = 18;
    public final static int Sonar_Rear = 19;
}
