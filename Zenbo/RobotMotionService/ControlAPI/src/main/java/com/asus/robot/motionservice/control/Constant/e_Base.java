package com.asus.robot.motionservice.control.Constant;

/**
 * Created by Ting-Ying on 1/10/16.
 */
public class e_Base {
    public final static int Standby = 0x01;     // velocity command busy
    public final static int Error = 0x02;       // controller error too large for a while
    public final static int Busy = 0x04;
    public final static int AntiDrop = 0x08;
    public final static int Avoidance = 0x10;
    public final static int Index0 = 0x20;
    public final static int Index1 = 0x40;
    public final static int Index2 = 0x80;
    public final static int bitIndex = 5;
}
