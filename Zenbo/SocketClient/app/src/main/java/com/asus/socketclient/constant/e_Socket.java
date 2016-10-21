package com.asus.socketclient.constant;

/**
 * Created by asus on 7/3/16.
 */
public class e_Socket {
    public final static int Update = 0;

    // Basic api (1~10)
    public final static int remoteCtrlNeck = 1;
    public final static int remoteCtrlBase = 2;

    // Moderate APIs (11~20)
    public final static int ctrlNeckJoint = 11;
    public final static int relMoveTo = 12;
    public final static int goFromAToB = 13;

    // Advance APIs (21~31)
    public final static int ctrlSpecificAction = 21;

    public final static int goBackDockingStation = 22;
    public final static int goAwayDockingStation = 23;
    public final static int stopDockingProcess = 24;

}
