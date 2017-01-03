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
    public static final int CheckDoorLabel = -26;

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

    // Avoid-Obstacle / Anti-drop
    public static final int Avoidance = -46;
    public static final int AntiDrop = -47;         // This error will be shown up at "ctrlBasePos" once any drop IR is triggered.

    // set Odometry
    public static final int FailSetOdometry = -51;

    // Speed Level
    public static final int FailOutOfBounds = -56;

    // Specific action
    public static final int TempoBound = -61;
    public static final int SpecificAction_OutOfDefinition = -62;

    /**
     * Safety Manager
     */
    // Over Temperature (OT)
    public static final int OT_Neck_Yaw = -501;
    public static final int OT_Neck_Pitch = -502;   // OT_Neck_Yaw + OT_Neck_Pitch = -503
    public static final int OT_Wheel_L = -504;
    public static final int OT_Wheel_R = -508;
    public static final int OT_All = -515;          // OT_Neck_Yaw + OT_Neck_Pitch + OT_Wheel_L + OT_Wheel_R = -515

    // Over Current (OC)
    public static final int OC_Neck_Yaw = -521;
    public static final int OC_Neck_Pitch = -522;
    public static final int OC_Wheel_L = -524;
    public static final int OC_Wheel_R = -528;
    public static final int OC_All = -535;

    // Over Load (OL)
    public static final int OL_Neck_Yaw = -541;
    public static final int OL_Neck_Pitch = -542;
    public static final int OL_Wheel_L = -544;
    public static final int OL_Wheel_R = -548;
    public static final int OL_All = -555;

    // Bumping
    public static final int Trapping = -81;
    public static final int Bumping = -82;
    public static final int Nothing = -83;  // This is not an error, so -83 should not be defined here.
    public static final int Bumping_RecoverFail = -84;

    // Docking error code
    public static final int FailDocking_3Times = -150;
    public static final int FailDocking_Timeout = -151;
    public static final int FailDocking_Error = -152;
    public static final int FailDocking_BackDrop = -153;
    public static final int FailDocking_Terminate = -154;

    // Follow User
    public static final int WarnFollowUser_Obstacle = -201; // It's only a warning hint instead of a fail case.
    public static final int FailFollowUser_Safety = -202;

    // Android internal error code
    public static final int RemoteException = -900;

    // Battery Plugged AC
    public static final int FailBatteryPluggedAC = -905;


    // BumpDetection
    public static final int BumpDetect_Kidnap = -700;
    public static final int BumpDetect_OverProtection = -701;
    public static final int BumpDetect_StaticOverPWMNeck = -702;
    public static final int BumpDetect_StaticOverPWMWheel = -703;
    public static final int BumpDetect_DynamicOverPWMNeck = -704;
    public static final int BumpDetect_DynamicOverPWMWheel = -705;
    public static final int BumpDetect_Bump = -706;

}
