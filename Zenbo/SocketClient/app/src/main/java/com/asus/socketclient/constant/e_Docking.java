package com.asus.socketclient.constant;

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

//    public final static short awayBusy = 0x10;
//    public final static short away3Times = 0x20;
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