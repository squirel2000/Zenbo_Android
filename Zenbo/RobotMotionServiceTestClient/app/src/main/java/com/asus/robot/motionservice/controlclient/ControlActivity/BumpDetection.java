package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.util.Log;

import com.asus.robot.motionservice.controlclient.constant.e_MotorNo;
import com.asus.robot.motionservice.controlclient.constant.e_Sensor;
import com.asus.robot.motionservice.controlclient.constant.e_Status;
import com.asus.robot.motionservice.controlclient.constant.e_rtn;

/**
 * Created by TingYing_Wu on 2016/10/13.
 */

public class BumpDetection {
    private final static String TAG = "BumpDetection";


    public BumpDetection() {
    }

    public void switchBumpInfo(boolean BumpInfoSwitch) {
        this.BumpInfoSwitch = BumpInfoSwitch;
    }

    private static boolean BumpInfoSwitch = false;
    private String SensorInfo = "";
    public void catlogSensorInformation(int[] mSensorStatus, float[] mSensorData){

        if ( BumpInfoSwitch ) {
            // TimeStamp, OverCurrent, LeftWheel (deg), RightWheel (deg), NeckYaw(deg), NeckPitch(deg)
            // Task.x: %3.3f(m), Task.y: %3.3f(m), Task.theta: %3.1f(deg), AcceX: %.0f(mG), AcceY: %.0f(mG), AcceZ: %.0f(mG), GyroX: %.0f(DPS), GyroY: %.0f(DPS), GyroZ: %.0f(DPS)
            // MotorCurrent_Yaw: %.3f(A), MotorCurrent_Pitch: %.3f(A), MotorCurrent_LeftWheel: %.3f(A), MotorCurrent_RightWheel: %.3f(A)
            // MotorCurrent_Yaw: %3.2f(deg), MotorCurrent_Pitch: %3.2f(deg), RefSpeed_LeftWheel: %1.2f(m/s), RefSpeed_RightWheel: %1.2f(m/s)
            // MotorPWM_Yaw: %4.0f(count), MotorPWM_Pitch: %4.0f(count), MotorPWM_LeftWheel: %4.0f(count), MotorPWM_RightWheel: %4.0f(count)
            SensorInfo = String.format(",%.3f, %d," +           //
                    " %.3f, %.3f, %.1f, %.1f," +                 // Measured distance of left/right wheel (0.1mm) and measured angle of the neck joints (degree)
                    // " %.3f, %.3f, %.3f," +                      // Odometry (x, y, theta)
                    " %.3f, %.3f, %.3f, %.3f, %.3f, %.3f," +    // Accel(m/s^2), Gyro (rad/s)
                    " %.3f, %.3f, %.3f, %.3f," +                // Motor Current (A)
                    " %.3f, %.3f, %.3f, %.3f," +                // Ref. position trajectories for pitch and yaw (rad); Ref. speeds for both wheels (rad/sec)
                    " %.0f, %.0f, %.0f, %.0f" +                 // PWM signals
                    " %.3f, %.3f, %.3f, %.3f, %.3f" +           // Sonar sensors (m)
                    " %.3f, %.3f",                              // (m)
                    mSensorData[e_Sensor.TimeStamp], mSensorStatus[e_Status.CurrentFlag],
                    Math.toDegrees(mSensorData[e_Sensor.LeftWheelEnc]), Math.toDegrees(mSensorData[e_Sensor.RightWheelEnc]), mSensorData[e_Sensor.NeckYawEnc], mSensorData[e_Sensor.NeckPitchEnc],
                    // mSensorData[e_Sensor.Odometry_X], mSensorData[e_Sensor.Odometry_Y], mSensorData[e_Sensor.Odometry_Theta],
                    mSensorData[e_Sensor.AccelBody_X], mSensorData[e_Sensor.AccelBody_Y], mSensorData[e_Sensor.AccelBody_Z], mSensorData[e_Sensor.GyroBody_X], mSensorData[e_Sensor.GyroBody_Y], mSensorData[e_Sensor.GyroBody_Z],
                    mSensorData[e_Sensor.MotorCurrent_Yaw], mSensorData[e_Sensor.MotorCurrent_Pitch], mSensorData[e_Sensor.MotorCurrent_LeftWheel], mSensorData[e_Sensor.MotorCurrent_RightWheel],
                    mSensorData[e_Sensor.RefTraj_Yaw], mSensorData[e_Sensor.RefTraj_Pitch], mSensorData[e_Sensor.RefSpeed_LeftWheel], mSensorData[e_Sensor.RefSpeed_RightWheel],
                    mSensorData[e_Sensor.MotorPWM_Yaw], mSensorData[e_Sensor.MotorPWM_Pitch], mSensorData[e_Sensor.MotorPWM_LeftWheel], mSensorData[e_Sensor.MotorPWM_RightWheel],
                    mSensorData[e_Sensor.Sonar_FC], mSensorData[e_Sensor.Sonar_FL], mSensorData[e_Sensor.Sonar_FR], mSensorData[e_Sensor.Sonar_Left], mSensorData[e_Sensor.Sonar_Right],
                    mSensorData[e_Sensor.DropIR_Dist_L45], mSensorData[e_Sensor.DropIR_Dist_R45]
            );
            Log.i(TAG, SensorInfo);
        }
    }



    private int BumpDisplayCounter = 160;
    private static int BumpStatus = e_rtn.Pass;
    public static int getBumpDetectionResult() {
        return BumpStatus;
    }


    // Declare constants
    private final static int Statics = 0, Dynamics = 1;
    private final static float DropIR_Dist_Kidnap = 0.150f; // 0.15 (m)
    private final float Threshold_MotorPWMSingle = 2300;
    private final float Threshold_MotorPWMBoth = 2100;
    private final float[][] Threshold_MotorPWM = new float[][]{{400, 400, 400, 400}, {1500, 1500, 1900, 1900}};   // [Statics/Dynamics][Yaw/Pitch/Left/Right]
    private final float[] TH_BumpSonar = {0.30f, 0.30f, 0.30f, 0.20f, 0.20f};   // Order: FL / FC / FR / Left / Right (/ Rear)
    private final float TH_BumpVirtualBump = 0.15f;                             // DropIR_Dist_R45, DropIR_Dist_L45

    private int Counter_StaticPWMNeck = 0, Counter_StaticPWMWheel = 0, Counter_DynamicPWMNeck = 0, Counter_DynamicPWMWheel = 0;
    private byte BumpCandidate = 0, SonarCandidate = 0, VirtualBumpCandidate = 0;
    /**
     * Check the following cases, Kidnap, OverProtection,
     * Bumping Detection:
     * @param mSensorStatus
     * @param mSensorData
     * @return
     */
    public int BumpCalculation(int[] mSensorStatus, float[] mSensorData) {
        int Status = e_rtn.Initial;

        // Initialization: shift one bit for the SonarCandidate and VirtualBumpCandidate (Only consider vel==0 ???)
        BumpCandidate = (byte) (BumpCandidate >>> 1);
        SonarCandidate = (byte) (SonarCandidate >>> 1);
        VirtualBumpCandidate = (byte) (VirtualBumpCandidate >>> 1);

        if ( checkKidnap(mSensorData) ) {                   // Kidnap
            Status = e_rtn.BumpDetect_Kidnap;
        } else if ( checkOverProtection(mSensorStatus) ) {  // OverLoad, OverCurrent, OverTemperature
            Status = e_rtn.BumpDetect_OverProtection;
        } else if ( mSensorData[e_Sensor.RefSpeed_LeftWheel]==0 && mSensorData[e_Sensor.RefSpeed_RightWheel]==0 ) {     // Static state
            // Clear dynamic counters
            Counter_DynamicPWMNeck = Counter_DynamicPWMWheel = 0;
            Status = checkStaticPWM(mSensorData);
        } else {    // ( mSensorData[e_Sensor.RefSpeed_LeftWheel]!=0 || mSensorData[e_Sensor.RefSpeed_RightWheel]!=0 ) {     // Dynamics
            // Clear static counters
            Counter_StaticPWMNeck = Counter_StaticPWMWheel = 0;
            Status = analizeNeuralNetwork(mSensorData);
        }


        // Post-processing for displaying the result on the screen
        if ( Status < e_rtn.Initial) {
            BumpStatus = Status;
            BumpDisplayCounter = 0;
        } else if ( BumpDisplayCounter<=150 ) {    // Pass, 150*20 = 3000 msec
            BumpDisplayCounter++;
        } else {
            BumpStatus = e_rtn.Pass;
        }

        // Log.i(TAG, String.format("Counter=%d, Status=%d, BumpStatus = %d", BumpDisplayCounter, Status, BumpStatus));
        return Status;
    }


    /**
     *  Check if all distances of L70/R70/B60 are larger than 150 mm, then kidnap is triggered.
     */
    private boolean checkKidnap(float[] mSensorData) {
        if ( mSensorData[e_Sensor.DropIR_Dist_L70]> DropIR_Dist_Kidnap && mSensorData[e_Sensor.DropIR_Dist_R70]> DropIR_Dist_Kidnap && mSensorData[e_Sensor.DropIR_Dist_B60]> DropIR_Dist_Kidnap )
            return true;
        else
            return false;
    }

    /**
     * Check OCP, OLP, OTP status in mSensorStatus[]; The corresponding OCP/OLP/OTP status are defined in e_Status.java
     * @return
     */
    private boolean checkOverProtection(int[] mSensorStatus) {
        if ( (mSensorStatus[e_Status.CurrentFlag]!=0) || (mSensorStatus[e_Status.TempFlag]!=0))     // OCP / OLP / OTP
            return true;
        else
            return false;
    }



    private int analizeNeuralNetwork(float[] mSensorData) {

        int result = checkDynamicPWM(mSensorData);
        if ( result>e_rtn.Initial && ( checkSonarCase(mSensorData) || checkVirtualBumpCase(mSensorData) ||
                mSensorData[e_Sensor.MotorPWM_LeftWheel]>Threshold_MotorPWM[Dynamics][e_MotorNo.Wheel_L] || mSensorData[e_Sensor.MotorPWM_RightWheel]>Threshold_MotorPWM[Dynamics][e_MotorNo.Wheel_R]) ) {
            if ( ANNEstimation(mSensorData))
                BumpCandidate |= 0x10;
            if ( sumBytes(BumpCandidate) )
                result = e_rtn.BumpDetect_Bump;
        }

        return result;
    }


    private int checkStaticPWM(float[] mSensorData) {
        // 1. Over current for a while -> Warning!
        if ( Math.abs(mSensorData[e_Sensor.MotorPWM_Yaw])>Threshold_MotorPWM[Statics][e_MotorNo.NeckYaw] || Math.abs(mSensorData[e_Sensor.MotorPWM_Pitch])>Threshold_MotorPWM[Statics][e_MotorNo.NeckPitch])
            Counter_StaticPWMNeck++;
        else
            Counter_StaticPWMNeck = 0;
        if ( Math.abs(mSensorData[e_Sensor.MotorPWM_LeftWheel])>Threshold_MotorPWM[Statics][e_MotorNo.Wheel_L] || Math.abs(mSensorData[e_Sensor.MotorPWM_RightWheel])>Threshold_MotorPWM[Statics][e_MotorNo.Wheel_R])
            Counter_StaticPWMWheel++;
        else
            Counter_StaticPWMWheel = 0;

        int result = e_rtn.Pass;
        if ( Counter_StaticPWMWheel>=5 )
            result = e_rtn.BumpDetect_StaticOverPWMWheel;
        else if ( Counter_StaticPWMNeck>=5 ) {
            result = e_rtn.BumpDetect_StaticOverPWMNeck;
        }
        return result;
    }

    // Replace the status with moving average or average (3 mean values)
    private int checkDynamicPWM(float[] mSensorData) {

        // 1. Over current for a while -> Warning!
        if ( Math.abs(mSensorData[e_Sensor.MotorPWM_Yaw])>Threshold_MotorPWM[Dynamics][e_MotorNo.NeckYaw] || Math.abs(mSensorData[e_Sensor.MotorPWM_Pitch])>Threshold_MotorPWM[Dynamics][e_MotorNo.NeckPitch])
            Counter_DynamicPWMNeck++;
        else
            Counter_DynamicPWMNeck = 0;

        if ( (Math.abs(mSensorData[e_Sensor.MotorPWM_LeftWheel])>Threshold_MotorPWMBoth && Math.abs(mSensorData[e_Sensor.MotorPWM_RightWheel])>Threshold_MotorPWMBoth) ||
             (Math.abs(mSensorData[e_Sensor.MotorPWM_LeftWheel])>Threshold_MotorPWMSingle || Math.abs(mSensorData[e_Sensor.MotorPWM_RightWheel])>Threshold_MotorPWMSingle) )
            Counter_DynamicPWMWheel++;
        else
            Counter_DynamicPWMWheel = 0;

        int result = e_rtn.Pass;
        if ( Counter_DynamicPWMWheel>=5 )
            result = e_rtn.BumpDetect_DynamicOverPWMWheel;
        else if ( Counter_DynamicPWMNeck>=5 )
            result = e_rtn.BumpDetect_DynamicOverPWMNeck;

        return result;
    }

    /**
     * 5 bits (sample times) are used to determine the bumping candidate. Note that SonarCandidate is possibly update to 0x10 only when Ref. vel!=0
     * @param mSensorData
     * @return
     */
    private boolean checkSonarCase(float[] mSensorData) {

        for (int i = 0; i<TH_BumpSonar.length; i++) {
            if ( mSensorData[e_Sensor.Sonar_FL+i]<TH_BumpSonar[i] ) {
                SonarCandidate |= 0x10;
                break;
            }
        }

        if ( SonarCandidate != 0 )  return true;
        else return false;
    }

    private boolean checkVirtualBumpCase(float[] mSensorData) {

        if ( mSensorData[e_Sensor.DropIR_Dist_L45]<TH_BumpVirtualBump || mSensorData[e_Sensor.DropIR_Dist_R45]<TH_BumpVirtualBump )
            VirtualBumpCandidate |= 0x10;

        if ( VirtualBumpCandidate != 0 ) return true;
        else                             return false;
    }

    private boolean ANNEstimation(float[] mSensorData) {
        if ( (checkSonarCase(mSensorData) || checkVirtualBumpCase(mSensorData)) &&
                (mSensorData[e_Sensor.MotorPWM_LeftWheel]>Threshold_MotorPWM[Dynamics][e_MotorNo.Wheel_L] || mSensorData[e_Sensor.MotorPWM_RightWheel]>Threshold_MotorPWM[Dynamics][e_MotorNo.Wheel_R]) )
            return true;
        else
            return false;
    }

    private boolean sumBytes(int mBumpCandidate) {
        int size = 5, sum = 0;
        for (int i = 1; i<=size; i++)
            sum += (mBumpCandidate>>i) & 0x01;

        if (sum>=4) return true;
        else return false;
    }
}
