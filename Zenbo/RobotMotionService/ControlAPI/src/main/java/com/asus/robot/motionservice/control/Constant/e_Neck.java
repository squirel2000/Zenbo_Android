package com.asus.robot.motionservice.control.Constant;

/**
 * Created by Justin on 4/19/16.
 */
public class e_Neck {

    public final static int YawBusy = 0x01;
    public final static int PitchBusy = 0x02;
    public final static int YawError = 0x04;        // Not defined in MCU yet on 2017/6/28
    public final static int PitchError = 0x08;      // Not defined in MCU yet on 2017/6/28
    public final static int YawFWError = 0x10;
    public final static int PitchFWError = 0x20;
    public final static int YawHWError = 0x40;
    public final static int PitchHWError = 0x80;
}

/*
typedef enum
{
    e_NeckStatus_BusyYaw = 0x01,
    e_NeckStatus_BusyPitch = 0x02,

    e_NeckStatus_AbsoluteEncoderYawFWError = 0x10,
    e_NeckStatus_AbsoluteEncoderPitchFWError = 0x20,
    e_NeckStatus_AbsoluteEncoderYawHWError = 0x40,
    e_NeckStatus_AbsoluteEncoderPitchHWError = 0x80,
} e_NeckStatus;
*/