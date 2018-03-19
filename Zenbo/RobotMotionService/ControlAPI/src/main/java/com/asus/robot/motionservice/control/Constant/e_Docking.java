package com.asus.robot.motionservice.control.Constant;

/**
 * Created by Ting-Ying on 02/26/16.
 */
public class e_Docking {

    public final static short Mode_Back = 0x01;
    public final static short Mode_Away = 0x02;
    public final static short Mode_Stop = 0x03;

    public final static short Busy = 0x10;
    public final static short Success = 0x20;    // Fail after trying more than 3 times
    public final static short stop = 0x40;
    public final static short SearchDir = 0x80;
    public final static short ContactDockingStation = 0x80;


    public final static short Initialize = 0;
    public final static short searchEntranceRegion = 1;                // = 1,
    public final static short moveForwardSearchAgain = 2;                // = 2,
    public final static short searchReceiverEdge = 3;                    // = 3,
    public final static short checkMinDistance = 4;                    // = 4,
    public final static short rotateCertainAngle = 5;                    // = 5,
    public final static short goTowardCenterRegion = 6;                // = 6,
    public final static short moveCenterOfBaseTowardCenterLine = 7;    // = 7,
    public final static short alignCenterOfBaseAlongCenterLine = 8;    // = 8,
    public final static short moveForwardALittleBit = 9;                // = 9,
    public final static short goBackStraight = 10;                        // = 10,
    public final static short searchCenterLineAgain = 11;                // = 11,
    public final static short approachStation = 12;
    public final static short Finish = 13;                                // = 12,
    public final static short Error_Timeout = 14;                        // = 13,
//    public final static short Abort = 15;                                // = 14
    public final static short moveBackwardSearchAgain = 15;                                // = 14

}


//typedef enum
//{
//        e_DockingStatus_State_0 = 0x01,     // 0~3 indicate the status of Docking.
//        e_DockingStatus_State_1 = 0x02,
//        e_DockingStatus_State_2 = 0x04,
//        e_DockingStatus_State_3 = 0x08,
//        e_DockingStatus_Busy = 0x10,
//        e_DockingStatus_Success = 0x20,
//        e_DockingStatus_Stop = 0x40,
//        e_DockingStatus_Calibration = 0x80,
//} e_DockingStatus;