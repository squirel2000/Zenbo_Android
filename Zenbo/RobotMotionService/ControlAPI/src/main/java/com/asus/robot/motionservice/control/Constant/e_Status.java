package com.asus.robot.motionservice.control.Constant;

/**
 * Created by gaujei on 3/9/16.
 */
public class e_Status {
    public final static int TimeStamp = 0;       // 32-bit time stamp
    public final static int DropIRFlagSensorLevel = 1; // the raw data of drop IR flag
    public final static int SonarFlag = 2;
    public final static int CurrentFlag = 3;
    public final static int TempFlag = 4;
    public final static int NeckStatus = 5;
    public final static int BaseStatus = 6;
    public final static int DropIRFlag = 7;
    public final static int DockingStatus = 8;
    public final static int PathPlanningStatus = 9;     // Smooth path buffer flag
    public final static int ExceedVelBound = 10;    // Base position control flag

    // dropIR flag
    public final static int DropIR_Flag_L45 = 0x01;
    public final static int DropIR_Flag_L70 = 0x02;
    public final static int DropIR_Flag_R45 = 0x04;
    public final static int DropIR_Flag_R70 = 0x08;
    public final static int DropIR_Flag_B60 = 0x10;
    public final static int DropIR_Flag_All = 0x20;
    public final static int DropIR_Flag_RegionB = 0x40;
    public final static int DropIR_Flag_RegionD = 0x80;

    // Over Current
    public final static int OC_Neck_Yaw = 0x01;
    public final static int OC_Neck_Pitch = 0x02;
    public final static int OC_Wheel_L = 0x04;
    public final static int OC_Wheel_R = 0x08;

    // Over Load
    public final static int OL_Neck_Yaw = 0x10;
    public final static int OL_Neck_Pitch = 0x20;
    public final static int OL_Wheel_L = 0x40;
    public final static int OL_Wheel_R = 0x80;

    // Over Temperature
    public final static int OT_Neck_Yaw = 0x01;
    public final static int OT_Neck_Pitch = 0x02;
    public final static int OT_Wheel_L = 0x04;
    public final static int OT_Wheel_R = 0x08;

    // PathPlanning Status
    public final static int TimeOut = 0x07; // bit0~bit2 00000111

}
