package com.asus.robot.motionservice.control.Constant;

/**
 * Created by Motion on 2/5/16.
 */
public class e_MotorNo {
    public static final short ReleaseNeck = -5;
    public static final short ReleaseBase = -4;
    public static final int NeckYaw = 0;
    public static final int NeckPitch = 1;
    public static final short Wheel_L = 2;
    public static final short Wheel_R = 3;
    public static final int AllWheel = 4;
    public static final int AllNeck = 5;
    public static final int All = 6;

    //
    // 13: 0b   0000 1101 (w/o pitch joint)
    public static final int followUser = 0x0F;    // 14: 0b   0000 1110 (w/o yaw joint)
    public static final int trackUser = 0x0F;    // 15: 0b   0000 1111 (all joint)
}
