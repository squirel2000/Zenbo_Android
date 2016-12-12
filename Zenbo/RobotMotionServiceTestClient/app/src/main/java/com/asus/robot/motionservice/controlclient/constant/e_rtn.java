package com.asus.robot.motionservice.controlclient.constant;

/**
 * Created by gaujei on 1/10/16.
 */
public class e_rtn {
    public static final int Wait = -8;
    public static final int Initial = 0;
    public static final int Pass = 1;

    //  sendCommand
    public static final int FailSendCmdData = -1;

    // relMoveTo
    public static final int FailSendCmdSize = -6;

    // getAstarPath
    public static final int FailOpenFile = -11;

    // goFromAToB
    public static final int FailTimeout = -16;
    public static final int FailObstacle = -17;
    public static final int FailReach = -18;  // can't reach B point because of the unpredictable obstacle
    public static final int ResetEndPoint = -19;
    public static final int ResetStartPoint = -20;
    public static final int FailLoadMap = -21;
    public static final int EndPointOutOfMap = -22;
    public static final int StartPointOutOfMap = -23;
    public static final int NoRoute = -24;
    public static final int NoSLAMMap = -25;
    // Drop IR
    public static final int FailDropIR_B60 = -110;
    public static final int FailDropIR_R70 = -111;
    public static final int FailDropIR_R45 = -112;
    public static final int FailDropIR_L70 = -113;
    public static final int FailDropIR_L45 = -114;
    public static final int FailDropIR_LR70 = -115;
    public static final int FailDropIR_Lifted = -116;    // B60, R70 and L70 are detected at the same time
    public static final int FailDropIR_RecoverFail = -117;
    public static final int FailDropIR_LR45 = -118;

    // ctrlBaseSP
    public static final int ExceedVelBound = -36;  // may cause time longer

    // smoothInTask
    public static final int OutWorkSpace = -41;

    // Avoid-Obstacle
    public static final int Avoidance = -46;

    // set Odometry
    public static final int FailSetOdometry = -51;

    // Speed Level
    public static final int FailOutOfBounds = -56;

    // Specific action
    public static final int TempoBound = -61;
    public static final int SpecificAction_OutOfDefinition = -62;

    // Docking error code
    public static final int FailDocking_3Times = -150;
    public static final int FailDocking_Timeout = -151;
    public static final int FailDocking_Error = -152;
    public static final int FailDocking_BackDrop = -153;
    public static final int FailDocking_Terminate = -154;

    // Android internal error code
    public static final int RemoteException = -900;
    // Battery Plugged AC
    public static final int FailBatteryPluggedAC = -905;

    // Over Current
    public static final int OverCurrent_Wheel_R = -66;
    public static final int OverCurrent_Wheel_L = -67;
    public static final int OverCurrent_Neck_Pitch = -68;
    public static final int OverCurrent_Neck_Yaw = -69;

    // Over Temperature
    public static final int OverTemperature_Wheel_R = -71;
    public static final int OverTemperature_Wheel_L = -72;
    public static final int OverTemperature_Neck_Pitch = -73;
    public static final int OverTemperature_Neck_Yaw = -74;

    // Over Load
    public static final int OverLoad_Wheel_R = -75;
    public static final int OverLoad_Wheel_L = -76;
    public static final int OverLoad_Neck_Pitch = -77;
    public static final int OverLoad_Neck_Yaw = -78;


    // BumpDetection
    public static final int BumpDetect_Kidnap = -500;
    public static final int BumpDetect_OverProtection = -501;
    public static final int BumpDetect_StaticOverPWMNeck = -502;
    public static final int BumpDetect_StaticOverPWMWheel = -503;
    public static final int BumpDetect_DynamicOverPWMNeck = -504;
    public static final int BumpDetect_DynamicOverPWMWheel = -505;
    public static final int BumpDetect_Bump = -506;

}
