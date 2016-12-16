package com.asus.robot.motionservice.control;

import android.os.RemoteException;
import android.util.Log;

import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.MotionAPI;
import com.asus.robot.motionservice.control.Class.SensorInfo;
import com.asus.robot.motionservice.control.Constant.e_Base;
import com.asus.robot.motionservice.control.Constant.e_BumpingStatus;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_Status;
import com.asus.robot.motionservice.control.Constant.e_rtn;
import com.asus.robot.motionservice.control.Constant.e_SafetyManager;

/**
 * Created by Lucas2_Lin on 2016/12/14.
 */

public class SafetyManager {
    private final String TAG = this.getClass().getSimpleName();
    MotionAPI mMotionAPI = new MotionAPI();

    private static boolean RemoteControlFrontSafety = true;
    private static boolean RemoteControlRearSafety = true;
    private static boolean RecoverBumpingFinish = true;

    /**
     * check for RemoteCtrl
     * Detect OCP, OLP, bumping, drop IR, obstacle-avoidance status
     * @param dir : remote control direction
     * @param vx : velocity for x axis
     * @param mSensorInfo
     * @return
     */
    public int checkRemoteCtrlSafety(int dir, int vx, SensorInfo mSensorInfo) {

        // Check the OTP, OLP or OCP protections
        int result = checkProtection(mSensorInfo.SensorStatus[e_Status.TempFlag], mSensorInfo.SensorStatus[e_Status.CurrentFlag]);
        if ( result < e_rtn.Initial )   return result;

        // Check the Bumping detection
        result = chcckBumping(mSensorInfo.BumpingStatus, mSensorInfo, e_SafetyManager.FOLLOW_USER);
        if ( result < e_rtn.Initial )   return result;

        // Check the DropIR status
        result = checkDropIR(mSensorInfo.SensorStatus[e_Status.DropIRFlag], mSensorInfo, e_SafetyManager.REMOTE_CTRL_BASE);
        if ( result < e_rtn.Initial )   return result;

        // Check the obstacle-avoidance status. Note this return value is only for warning the coordinator instead of stopping
        result = checkObstacleAvoidance(mSensorInfo, e_SafetyManager.REMOTE_CTRL_BASE);
        if (result < e_rtn.Initial )    return result;

        return result;  // Since the default value of the "result" is "e_rtn.Pass" in
    }


    /**
         * check for FollowUser
         * Detect OCP, OLP, bumping, drop IR, obstacle-avoidance status
         * @param mSensorInfo
         * @return
         */
    public int checkFollowUserSafety(SensorInfo mSensorInfo) {

        // Check the OTP, OLP or OCP protections
        int result = checkProtection(mSensorInfo.SensorStatus[e_Status.TempFlag], mSensorInfo.SensorStatus[e_Status.CurrentFlag]);
        if ( result < e_rtn.Initial )   return result;

        // Check the Bumping detection
        result = chcckBumping(mSensorInfo.BumpingStatus, mSensorInfo, e_SafetyManager.FOLLOW_USER);
        if ( result < e_rtn.Initial )   return result;

        // Check the DropIR status
        result = checkDropIR(mSensorInfo.SensorStatus[e_Status.DropIRFlag], mSensorInfo, e_SafetyManager.FOLLOW_USER);
        if ( result < e_rtn.Initial )   return result;

        // Check the obstacle-avoidance status. Note this return value is only for warning the coordinator instead of stopping
        result = checkObstacleAvoidance(mSensorInfo, e_SafetyManager.FOLLOW_USER);
        if (result < e_rtn.Initial )    return result;

        return result;  // Since the default value of the "result" is "e_rtn.Pass" in
    }


    /**
         * Check if any alarm, OTP, OLP or OCP at neck/base, is triggered.
         * Note that the order of the protection, OTP, OLP and OCP, is exactly proportional to its importance. The former, the most.
         * Both neck and base are considered due to the issue induced by any motor should stop the following process, even if the neck is held at a constant position.
         * @param TempStatus = mSensorInfo.SensorStatus[e_Status.TempFlag]
         */
    public int checkProtection(int TempStatus, int CurrentStatus) { // TempStatus = mSensorInfo.SensorStatus[e_Status.TempFlag];

        if ( TempStatus>0 )                     // OverTemp is the most important.
            return e_rtn.OverTemperature_Neck_Yaw - (TempStatus-1);      // e_rtn.OT_Neck_Yaw is negative
        else {
            if ( CurrentStatus==0 )
                return e_rtn.Pass;
            if ( CurrentStatus>0x0F )           // OverLoad
                return e_rtn.OverLoad_Neck_Yaw - ((CurrentStatus>>>4) - 1);    // The higher four bits (0xF0) are indicated as over load.
            else // ( CurrentStatus>0 )         // OverCurrent
                return e_rtn.OverCurrent_Neck_Yaw - (CurrentStatus - 1);          // The lower four bits (0x0F) are indicated as over current
        }
    }


    /**
         *
         * Note that (Trapping = 1, Bumping = 2, Nothing = 3) are positive values, but the error codes are negative.
         * @param
         * @return
        */
    public int chcckBumping(int BumpingStatus, SensorInfo mSensorInfo, int MotionType) {
        int result = e_rtn.Pass;
        if ( BumpingStatus < e_BumpingStatus.Nothing ) {     // e_Bumpingstatus.Nothing = 3
            result = e_rtn.Trapping - (BumpingStatus - 1);      // e_rt.Trapping < 0, so negative sign is applied here

            if (BumpingStatus == e_BumpingStatus.Bumping) {
                try {
                    if (MotionType == e_SafetyManager.REMOTE_CTRL_BASE) {
                        if (RecoverBumpingFinish) {
                            result = recoverFromBumping(mSensorInfo, result);
                            if (result != e_rtn.Bumping_RecoverFail)
                                RecoverBumpingFinish = true;
                        }
                    }
                    else result = recoverFromBumping(mSensorInfo, result);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
            return result;
        }
        else
            return result;
    }


    /**
     * Detect the drop IR sensors
     * @param DropIRStatus
     * @return
     */
    public int checkDropIR(int DropIRStatus, SensorInfo mSensorInfo, int MotionType) {      // DropIRStatus = mSensorInfo.SensorStatus[e_Status.DropIRFlag]
        int result = e_rtn.Pass;

        if ( (DropIRStatus & (e_Status.DropIR_Flag_B60 | e_Status.DropIR_Flag_R70 | e_Status.DropIR_Flag_L70)) > 0 ) {
            result = e_rtn.FailDropIR_Lifted;           // All Drop_B60, Drop_L70 and Drop_R70 are detected.
        } else if ( (DropIRStatus & (e_Status.DropIR_Flag_R70 | e_Status.DropIR_Flag_L70)) > 0 ) {
            result = e_rtn.FailDropIR_LR70;             // Both Drop_L70 and Drop_R70 are detected.
//            } else if ( (DropIRStatus & e_Status.DropIR_Flag_B60)>0 ) {
//                result = e_rtn.FailDropIR_B60;
        } else if ( (DropIRStatus & e_Status.DropIR_Flag_R70) > 0 ) {
            result = e_rtn.FailDropIR_R70;
        } else if ( (DropIRStatus & e_Status.DropIR_Flag_L70) > 0 ) {
            result = e_rtn.FailDropIR_L70;
        } else if ( (DropIRStatus & e_Status.DropIR_Flag_RegionB) > 0 ) {
            if ( (DropIRStatus & (e_Status.DropIR_Flag_R45 | e_Status.DropIR_Flag_L45)) > 0 )
                result = e_rtn.FailDropIR_LR45;         // Both Drop_L45 and Drop_R45 are detected.
            else if ( (DropIRStatus & e_Status.DropIR_Flag_R45)>0 )
                result = e_rtn.FailDropIR_R45;
            else if ( (DropIRStatus & e_Status.DropIR_Flag_L45)>0 )
                result = e_rtn.FailDropIR_L45;
        }   // else , e_rtn.Pass;

        if (MotionType == e_SafetyManager.REL_MOVE_TO) {
            if (result < 0 && result != e_rtn.FailDropIR_Lifted) {
                try {
                    result = recoverFromAntiDrop(mSensorInfo, result);
                } catch (RemoteException e) {
                    e.printStackTrace();
                }
            }
        }

//        // To check if the Drop IR sensor triggered is false alarm.
//        if ( result == e_rtn.FailDropIR_Lifted || result == e_rtn.FailDropIR_LR70 || result == e_rtn.FailDropIR_R70 || result == e_rtn.FailDropIR_L70 ) {
//            int OldDropIRFlag = DropIRStatus;
//            try {
//                Thread.sleep(100);  // Since the update rate of drop IR sensors is 50 msec, so delay 100 msec and retrieve the status again for double confirm
//            } catch (InterruptedException e) {
//                e.printStackTrace();
//            }
//            Log.i(TAG, String.format("checkLocomotionStatus: status = %d, OldDropIRFlag = %d, NewDropIRFlag (100 msec) = %d", result, OldDropIRFlag, SensorStatus[e_Status.DropIRFlag]));
//        }

        return result;
    }


    // Note that these values should be synchronized with UpperBound in TrackFollowUser.java
    private final static float[] SonarUpperBound = {0.45f, 0.45f, 0.45f, 0.25f, 0.25f};

    /**
     * Check if the robot is in obstacle-avoidance mode and let the coordinator do something, such as starting a counter or checking if the robot is trapped in a region.
     * @param mSensorInfo
     * @return
     */
    public int checkObstacleAvoidance(SensorInfo mSensorInfo, int MotionType) {
        float[] SonarReading = {mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR], mSensorInfo.SensorData[e_Sensor.Sonar_Left], mSensorInfo.SensorData[e_Sensor.Sonar_Right]};

        switch (MotionType){
            case e_SafetyManager.REMOTE_CTRL_BASE:
                if ((mSensorInfo.SensorStatus[e_Status.BaseStatus] & e_Base.Avoidance) > 0)
                    return e_rtn.Avoidance;
                break;
            case e_SafetyManager.FOLLOW_USER:
                for (int i = 0; i < SonarReading.length; i++) {
                    if ( SonarReading[i] < SonarUpperBound[i] )
                        return e_rtn.WarnFollowUser_Obstacle;
                }
                break;
            default:
                break;
        }

        return e_rtn.Pass;
    }


    private int recoverFromAntiDrop(SensorInfo mSensorInfo, int status) throws RemoteException {
        Log.i(TAG,String.format("There is a cliff in front of me"));
        float BackwardDist = 0.095f, RotateAngle = 10;
        float RotateSpeed = 0.75f, turnDir = 1;
        float[] CmdData = {0.2f, 0.2f};
        short Volume = 1, Index = 0, count = 0, timeout_AntiDrop = 48;   // 3.1415/RotateSpeed = 4.2 sec = 42*100. However, due to the acceleration, the time interval is extended to 4.8 sec
        float[] targetPose = new float[]{-BackwardDist, 0, 0};

        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        if ( status==e_rtn.FailDropIR_L70 || status==e_rtn.FailDropIR_LR70 || status==e_rtn.FailDropIR_L45 || status==e_rtn.FailDropIR_LR45 ) {
            turnDir = -1;   // CW
        }   // else ( status== e_rtn.FailDropIR_R70 ) turnDir = 1;

        try {
            Thread.sleep(2000);
            if (mMotionAPI.sendCommand(mMotionAPI.MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                mMotionAPI.sendCommand(mMotionAPI.relMoveTo(Volume, Index, targetPose, (short) 0));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
            }
            Thread.sleep(1000);

            // To avoid a situation that robot can't move backward
            if((mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0){
                mMotionAPI.Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                status = e_rtn.FailDropIR_RecoverFail;
            }else{
                // Rotate the base in opposite of DropIR_L/R70 until L/R45 are not triggered or timeout (about 180 degrees).
                mMotionAPI.ctrlBaseVelBridge(0, turnDir*RotateSpeed, 1);               //
                while( ((mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_L45)>0 || (mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_R45)>0 ) && count<timeout_AntiDrop){
                    count++;
                    Thread.sleep(100);
                }
                Log.i(TAG,String.format("Recover & Stop"));
                mMotionAPI.Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                if (mMotionAPI.sendCommand(mMotionAPI.MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                    mMotionAPI.sendCommand(mMotionAPI.relMoveTo(Volume, Index, new float[] {0, 0, (float) (turnDir*Math.toRadians(RotateAngle))}, (short) 0));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
                }
            }

        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        Log.i(TAG,String.format("Recover from FailDropIR: %d", status));

        CmdData = new float[]{0.5f, 0.5f};
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        return status;
    }


    private int recoverFromBumping(SensorInfo mSensorInfo, int status) throws RemoteException {
        RecoverBumpingFinish = false;
        float BackwardDist = 0.095f;
        Log.i(TAG, String.format("I hit something!"));
        short Volume = 1, Index = 0;
        float[] CmdData = {0.2f, 0.2f};
        float[] targetPose = new float[]{-BackwardDist, 0, 0};
        mMotionAPI.Stop(e_MotorNo.AllWheel, 0.1f);
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        try {
            Thread.sleep(2000);
            if (mMotionAPI.sendCommand(mMotionAPI.MoveToSize(Volume)) > 0) {                  // Move backward about -0.095 m
                mMotionAPI.sendCommand(mMotionAPI.relMoveTo(Volume, Index, targetPose, (short) 0));   // Disable the obstacle avoidance for preventing from interfereing the backward movement.
            }
            Thread.sleep(1000);
            if((mSensorInfo.SensorStatus[e_Status.DropIRFlag] & e_Status.DropIR_Flag_B60) > 0){
                mMotionAPI.Stop(e_MotorNo.AllWheel, 0.1f);     // remoteCtrlBaseBridge(Stop);
                status = e_rtn.Bumping_RecoverFail;
            }
        } catch (InterruptedException e) {
            e.printStackTrace();
        }
        CmdData = new float[]{0.5f, 0.5f};
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_L, CmdData);
        mMotionAPI.setMotorVelocityBridge(e_MotorNo.Wheel_R, CmdData);
        mMotionAPI.DataScienceDetectionStatus = e_BumpingStatus.Nothing;
        return status;
    }
}
