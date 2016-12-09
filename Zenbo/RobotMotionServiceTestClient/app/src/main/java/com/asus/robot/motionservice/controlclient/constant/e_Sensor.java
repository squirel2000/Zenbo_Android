package com.asus.robot.motionservice.controlclient.constant;


/**
 * Created by gaujei on 4/14/16.
 */
public class e_Sensor {
    public final static int TimeStamp = 0;
    public final static int LeftWheelEnc = 1;
    public final static int RightWheelEnc = 2;
    public final static int NeckYawEnc = 3;
    public final static int NeckPitchEnc = 4;
    public final static int Odometry_X = 5;
    public final static int Odometry_Y = 6;
    public final static int Odometry_Theta = 7;
    public final static int AvoidTarget_X = 8;
    public final static int AvoidTarget_Y = 9;

    // DropIR distance (uint16) : B60, R70, R45, L70, L45
    public final static int DropIR_Dist_B60 = 10;
    public final static int DropIR_Dist_R70 = 11;
    public final static int DropIR_Dist_R45 = 12;
    public final static int DropIR_Dist_L70 = 13;
    public final static int DropIR_Dist_L45 = 14;
    // DropIR rate
    public final static int DropIR_Rate_B60 = 15;
    public final static int DropIR_Rate_R70 = 16;
    public final static int DropIR_Rate_R45 = 17;
    public final static int DropIR_Rate_L70 = 18;
    public final static int DropIR_Rate_L45 = 19;

    public final static int Sonar_FL = 20;
    public final static int Sonar_FC = 21;
    public final static int Sonar_FR = 22;
    public final static int Sonar_Left = 23;
    public final static int Sonar_Right = 24;
    public final static int Sonar_Rear = 25;

    // Accelerometer, Gyro in body
    public final static int AccelBody_X = 26;
    public final static int AccelBody_Y = 27;
    public final static int AccelBody_Z = 28;
    public final static int GyroBody_X = 29;
    public final static int GyroBody_Y = 30;
    public final static int GyroBody_Z = 31;

    // Motors' current and PWM at yaw, pitch, LeftWheel and RightWheel
    public final static int MotorCurrent_Yaw = 32;
    public final static int MotorCurrent_Pitch = 33;
    public final static int MotorCurrent_LeftWheel = 34;
    public final static int MotorCurrent_RightWheel = 35;
    public final static int MotorPWM_Yaw = 36;
    public final static int MotorPWM_Pitch = 37;
    public final static int MotorPWM_LeftWheel = 38;
    public final static int MotorPWM_RightWheel = 39;

    // Signal of the docking IR receivers (The lowest 3 bit values correspond to the signals from right, center and left emitters respectively.)
    public final static int DockIR_Right = 40;
    public final static int DockIR_Center = 41;
    public final static int DockIR_Left = 42;

    // The reference trajectories for neck joints at yaw and pitch
    public final static int RefTraj_Yaw = 43;
    public final static int RefTraj_Pitch = 44;
    // The reference speeds for the left and right wheels
    public final static int RefSpeed_LeftWheel = 45;
    public final static int RefSpeed_RightWheel = 46;

}
