package com.asus.robot.motionservice.control.Constant;

/**
 * Created by Ting-Ying on 1/27/16.
 */
public class e_CmdID {
    public final static short TaskSpaceVelCtrl = 0x01;
    public final static short WheelVelCtrl = 0x02;
    public final static short NeckVelCtrl = 0x03;       //ID:0x03 e_cmdNeckVelCtrl NeckVelocityControl
    public final static short NeckJointCtrl = 0x04;
    public final static short BaseTaskSize = 0x06;
    public final static short BaseTaskData = 0x07;
    public final static short RequestExtraInfo = 0x09;
    public final static short BasePosCtrl = 0x0B;  // for BaseSpecificAction
    public final static short NeckJointCtrlTrk = 0x0C; // only for userTrack and userFollow

    public final static short Docking = 0x0D;
    public final static short goToAwayDockingStation = 0x0D;    // For the second byte, 0x00: go back to the station; 0x01: go away the station

    public final static short NeckTaskSize = 0x0E;
    public final static short NeckJointCtrlSmooth = 0x0F;
    public final static short BaseTurningCoefficient = 0x10;
    public final static short ControllerLimit = 0x11;
    public final static short ControllerGain = 0x13;

    public final static short AvoidanceMode = 0x1A;
    public final static short SetOdometry = 0x1A;

    public final static short RequestPeripheralInfo = 0x20;
    public final static short IMUreset = 0x22;
    public final static short Vendor = 0x25;

    public final static short RequestBatteryInfo = 0x33;

    public final static short DockingChargerCtrl = 0x50;
}
