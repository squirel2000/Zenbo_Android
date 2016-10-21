package com.asus.robot.motionservice.controlclient.constant;

/**
 * Created by Ting-Ying on 7/1/16.
 */
public class e_Status {
    public final static int TimeStamp = 0;       // 32-bit time stamp
    public final static int DropIRFlag = 1;
    public final static int SonarFlag = 2;
    public final static int CurrentFlag = 3;
    public final static int TempFlag = 4;
    public final static int NeckStatus = 5;
    public final static int BaseStatus = 6;
    public final static int BatteryStatus = 7;
    public final static int DockingStatus = 8;
    public final static int NeckBufferFlag = 9;     // Smooth path buffer flag
    public final static int ExceedVelBound = 10;    // Base position control flag

    // dropIR flag
    public final static int DropIR_Flag_L45 = 0x01;
    public final static int DropIR_Flag_L70 = 0x02;
    public final static int DropIR_Flag_R45 = 0x04;
    public final static int DropIR_Flag_R70 = 0x08;
    public final static int DropIR_Flag_B60 = 0x10;


}
