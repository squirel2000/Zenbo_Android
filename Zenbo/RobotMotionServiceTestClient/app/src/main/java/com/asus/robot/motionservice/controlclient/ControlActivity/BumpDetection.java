package com.asus.robot.motionservice.controlclient.ControlActivity;

import android.util.Log;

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
                    "%.1f, %.1f, %.1f, %.1f," +                 // Measured distance of left/right wheel (0.1mm) and measured angle of the neck joints (degree)
                    // " %.3f, %.3f, %.3f," +                      // Odometry (x, y, theta)
                    " %.0f, %.0f, %.0f, %.0f, %.0f, %.0f," +    // Accel, Gyro
                    " %.3f, %.3f, %.3f, %.3f," +                // Motor Current (A)
                    " %.3f, %.3f, %.3f, %.3f," +                // Ref. position trajectories for pitch and yaw (rad); Ref. speeds for both wheels (rad/sec)
                    " %.0f, %.0f, %.0f, %.0f" +                 // PWM signals
                    " %.3f, %.3f, %.3f, %.3f, %.3f" +           // Sonar sensors (m)
                    " %.3f, %.3f",                              // (m)
                    mSensorData[e_Sensor.TimeStamp], mSensorStatus[e_Status.CurrentFlag],
                    mSensorData[e_Sensor.LeftWheelEnc], mSensorData[e_Sensor.RightWheelEnc], mSensorData[e_Sensor.NeckYawEnc], mSensorData[e_Sensor.NeckPitchEnc],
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

    public void Calculation(int[] mSensorStatus, float[] mSensorData) {
        int Status = e_rtn.Initial;

        if ( checkKidnap(mSensorData) ) {       // Kidnap
            Status = e_rtn.BumpDetect_Kidnap;
        } else if (  ) {    // OverLoad, OverCurrent, OverTemperature

        }

    }


    float DropIR_Dist_Kidnap = 150;     // if all distances of L70/R70/B60 are larger than 150 mm, then kidnap
    private boolean checkKidnap(float[] mSensorData) {
        if ( mSensorData[e_Sensor.DropIR_Dist_L70]> DropIR_Dist_Kidnap && mSensorData[e_Sensor.DropIR_Dist_R70]> DropIR_Dist_Kidnap && mSensorData[e_Sensor.DropIR_Dist_B60]> DropIR_Dist_Kidnap )
            return true;
        else
            return false;
    }

}
