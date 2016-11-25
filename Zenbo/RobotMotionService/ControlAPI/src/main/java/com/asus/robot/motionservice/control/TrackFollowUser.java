package com.asus.robot.motionservice.control;

import android.os.RemoteException;
import android.util.Log;

import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Class.RobotStatus;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_MotorNo;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_Status;

import java.util.Arrays;

import static com.asus.robot.motionservice.control.MotionUtil.Bound;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class TrackFollowUser {
    private final String TAG = "TrackFollowUser";

    //
    private float minVelPitch_followUser = 5, maxVelPitch_followUser = 45;  // unit : deg/s
    private float[] GainOfTrackFollowUser = {0.5f, 0.25f, 0.3f, 0.5f};   // Yaw, Pitch, translational/rotational velocities
    private float[] ToleranceOfTrackFollowUser = {(float) Math.toRadians(2), (float) Math.toRadians(2), 0.05f, (float) Math.toRadians(3)};  // cvYaw, cvPitch, cvRadius, cvYaw

    // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
    private final static float[] UpperBound = {0.50f, 0.50f, 0.50f, 0.25f, 0.25f};
    private final static float[] LowerBound = {0.35f, 0.35f, 0.35f, 0.15f, 0.15f};
    private final static float[] VectorAngle = {0.34906585f, 0, -0.34906585f, 1.3962634f,  -1.3962634f};   // Heading directions of sonars (20, 0, -20, 80, -80) deg = (0.3491, 0, -0.3491, 1.3962634, -1.3962634) rad


    RobotSpec mRobotSpec = new RobotSpec();
    RobotStatus mRobotStatus = new RobotStatus();
    MotionUtil mMotionUtil = new MotionUtil();
    MotionAPI mMotionAPI = new MotionAPI();

    // Variables
    private float[] SensorData;
    private float Vmax; // Note that the Vmax / Amax may be changed during the following process, and the parameters are independent of RobotSpec.Vmax/Amax
    private float Amax;


    public TrackFollowUser(float Vmax, float Amax) {
        this.Vmax = Vmax;
        this.Amax = Amax;
        this.SensorData = mMotionAPI.getSensorData();
    }

    public void setGain(float minVelPitch, float maxVelPitch, float[] Gain) {
        this.minVelPitch_followUser = minVelPitch;
        this.maxVelPitch_followUser = maxVelPitch;
        this.GainOfTrackFollowUser = Gain;
    }

    public void setVmaxAmax(float Vmax, float Amax) {
        this.Vmax = Vmax;
        this.Amax = Amax;
    }


    /**
     * Track the user by rotating head/base without locomotion. The location of the user is calculated by computer vision team
     *
     * @param cvYawAngle the angle of the user in yaw direction in the image (radian)
     * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
     * @return true/false
     */
    public String trackUser(float cvYawAngle, float cvPitchAngle, boolean ACFlag) {     // Input values (cvYawAngle, cvPitchAngle) calculated by the computer vision team
        float[] SensorData = mMotionAPI.getSensorData();
        float[] oldBaseJointSPD = mRobotStatus.getBaseJointSPD();
        float[] oldNeckJointSPD = mRobotStatus.getNeckJointSPD();

        float[] gain_trackUser = {1, 1, 0.8f};   // Gain for (yaw, pitch, omega), these values should be finely tuned.
        float minVelYawRad = (float) Math.toRadians(5), minVelPitchRad = (float) Math.toRadians(5); // convert into rad/s.
        float maxVelYawRad = (float) Math.toRadians(45), maxVelPitchRad = (float) Math.toRadians(45);
        float[] minVel_trackUser = {minVelYawRad, minVelPitchRad};
        float[] maxVel_trackUser = {maxVelYawRad, maxVelPitchRad};
        float Threshold = (float) Math.toRadians(5);
        float[] NeckJointSPD = {0, 0}, BaseJointSPD = {0, 0};   // For the user-tracking case, the robot will only spin around (vr = -vl), so only vl is declared.
        String cmdHex = null;


        // Assign the velocity of the neck joints. Note that the speed is limited by minVel_trackUser and maxVel_trackUser
        NeckJointSPD = new float[]{ mMotionUtil.Donut((cvYawAngle - SensorData[e_Sensor.NeckYawEnc]) * gain_trackUser[0], minVel_trackUser[0], maxVel_trackUser[0]),
                                    mMotionUtil.Donut(cvPitchAngle * gain_trackUser[1], minVel_trackUser[1], maxVel_trackUser[1]) };

        // Drive the wheel to spin around while the yaw/pitch angle exceed this threshold (degree)
        if (Math.abs(cvYawAngle) > Threshold && !ACFlag) {         // yaw angle is larger than 10 degrees
            BaseJointSPD[0] = mMotionUtil.Bound(-cvYawAngle * gain_trackUser[2] * RobotSpec.WHEELBASEBy2_m, 0.5f, -0.5f);      // maxVx = 500, which should be modified
            BaseJointSPD[1] = -BaseJointSPD[0];
        }

        // Send the velocity command to MCU
        Log.i(TAG, String.format("trackUser(velYaw, velPitch, vl) = (%.3f, %.3f, %.3f); (oldVelYaw, oldVelPitch, oldvl) = (%.3f, %.3f, %.3f)", NeckJointSPD[0], NeckJointSPD[1], BaseJointSPD[0], oldNeckJointSPD[0], oldNeckJointSPD[1], oldBaseJointSPD[0]));
        if ( !Arrays.equals(oldNeckJointSPD, NeckJointSPD) || !Arrays.equals(BaseJointSPD, oldBaseJointSPD)) {
            mRobotStatus.setNeckJointSPD(NeckJointSPD);
            mRobotStatus.setBaseJointSPD(BaseJointSPD);

            Log.i(TAG, String.format("trackUser(ID, velYaw, velPitch, vl) = (%d, %d, %d, %d); oldvl = %d", e_MotorNo.trackUser, NeckJointSPD[0], NeckJointSPD[1], BaseJointSPD[0], oldBaseJointSPD[0]));
            short[] targetPose = new short[]{(short) e_MotorNo.trackUser, (short) (Math.toDegrees(NeckJointSPD[0]) * 10), (short) (Math.toDegrees(NeckJointSPD[1]) * 10), (short) (BaseJointSPD[0] * 1000), (short) (BaseJointSPD[1]* 1000)}; // All motors in velocity control
            cmdHex = mMotionAPI.cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } // else {cmdHex = null; }
        return cmdHex;
    }


    public String followUser(float cvYawAngle, float cvPitchAngle, float cvRadius, boolean ChargingFlag) {
/*
        try {
//            File dir = Environment.getExternalStorageDirectory();
//            File mapFile = new File(dir, "followUser.txt");
//            BufferedWriter bufw = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mapFile.getAbsolutePath())));
            if(count_follow == 0){
                bufw_follow = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mapFile.getAbsolutePath())));
                bufw_follow.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", cvRadius:" + cvRadius);
                bufw_follow.flush();
                bufw_follow.newLine();
//                bufw.close();
                count_follow = 1;
            }else{
                bufw_follow.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", cvRadius:" + cvRadius);
                bufw_follow.flush();
                bufw_follow.newLine();
//                bufw.close();
            }
//            bufw.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", cvRadius:" + cvRadius);
//            bufw.flush();
//            bufw.append("\n");
//            bufw.newLine();
//            bufw.close();
        } catch (FileNotFoundException e) {
            e.printStackTrace();
        } catch (IOException e) {
            e.printStackTrace();
        }
*/
        float[] SensorData = mMotionAPI.getSensorData();
        int[] SensorStatus = mMotionAPI.getSensorStatus();
        float[] oldBaseJointSPD = mRobotStatus.getBaseJointSPD();
        float[] oldNeckJointSPD = mRobotStatus.getNeckJointSPD();
        float Task_Velmax = 0.85f * Vmax;
        float Task_Omegamax = 1.143f * Vmax; // (rad/sec) Vmax/r


        // VelYaw, VelPitch, vel, omega
        float[] minVel_followUser = {(float) Math.toRadians(minVelPitch_followUser), (float) Math.toRadians(minVelPitch_followUser), 0.001f, (float) Math.toRadians(3)};   // minVelPitch_followUser = 5 ~ 45 deg/sec
        float[] maxVel_followUser = {(float) Math.toRadians(maxVelPitch_followUser) * 5, (float) Math.toRadians(maxVelPitch_followUser), 0.500f, 0.500f};
//        float[] Vel = {0, 0};                          // Vel = {vel, omega} = {m/s, rad/s}
        float[] NeckJointSPD = {0, 0}, BaseJointSPD = {0, 0}, BaseTaskSPD = {0, 0};


        // Decide the velocities of the joint in pitch and wheels
        // Assign the velocity of the Pitch joint. Note that the speed is limited by minPitch_followUser and maxPitch_followUser
//        float diffYaw = (cvYawAngle-SensorData[e_Sensor.NeckYawEnc]);
        cvYawAngle = mMotionUtil.Bound(cvYawAngle, (float) Math.toRadians(45), (float) Math.toRadians(-45));
        float diffYaw = (float) (0.735898 * Math.tanh(3 * (cvYawAngle - SensorData[e_Sensor.NeckYawEnc]) / 0.735898));
        if (Math.abs(diffYaw) > ToleranceOfTrackFollowUser[0])
            NeckJointSPD[0] = Bound(GainOfTrackFollowUser[0] * diffYaw, maxVel_followUser[0], -maxVel_followUser[0]);
        if (Math.abs(cvPitchAngle) > ToleranceOfTrackFollowUser[1])
            NeckJointSPD[1] = Bound(GainOfTrackFollowUser[1] * cvPitchAngle, maxVel_followUser[1], -maxVel_followUser[1]);

        // Calculate the linear and rotational speeds
        if ( !ChargingFlag ) {
            if ( Math.abs(cvRadius) <= ToleranceOfTrackFollowUser[2] ) {
                // Vel[0] = 0; default value
                if ( Math.abs(cvYawAngle) > ToleranceOfTrackFollowUser[3] )
                    BaseTaskSPD[1] = Bound((float) (GainOfTrackFollowUser[3] * 0.3927 * 0.1 * Math.sinh(4 * cvYawAngle / 0.3927)), Task_Omegamax, -Task_Omegamax);   // 3/180*pi = 0.052 (rad)
            } else {
                BaseTaskSPD[0] = Bound((float) (GainOfTrackFollowUser[2] * 2 * Task_Velmax * Math.sinh(3 * cvRadius / 3)), Task_Velmax, -Task_Velmax);    // Vel
                if (Math.abs(cvYawAngle) > ToleranceOfTrackFollowUser[3])
                    BaseTaskSPD[1] = Bound((float) (GainOfTrackFollowUser[3] * 0.3927 * 0.1 * Math.sinh(4 * cvYawAngle / 0.3927)), Task_Omegamax, -Task_Omegamax);   // 3/180*pi = 0.052 (rad)

                boolean NearFieldFlag = false;
                for ( int i = 0; i<5; i++) {
                    if ( SensorData[e_Sensor.Sonar_FL+i]<UpperBound[i] ) {
                        NearFieldFlag = true;
                        break;
                    }
                }
                if ( NearFieldFlag ) {    // Math.abs(cvRadius) > ToleranceOfTrackFollowUser[2].  In case, the distance of sonar less than 60 should be vel=0.
                    BaseTaskSPD = APFObstacleAvoid(BaseTaskSPD, (oldBaseJointSPD[1] + oldBaseJointSPD[0])*0.5f, (oldBaseJointSPD[1] - oldBaseJointSPD[0])/mRobotSpec.WHEELBASE_m); // Math.abs(cvRadius) > ToleranceOfTrackFollowUser[2] && SensorData[e_Sensor.Sonar_XX]<Threshold
                }
            }

            // Calculate the right and left wheel speed
            BaseJointSPD[0] = Bound(Bound((BaseTaskSPD[0] - BaseTaskSPD[1] * mRobotSpec.WHEELBASEBy2_m), Vmax, -Vmax), oldBaseJointSPD[0] + mRobotSpec.Amax * 0.05f, oldBaseJointSPD[0] - mRobotSpec.Amax * 0.05f);      // maxVX = 500 mm/s, which should be modified
            BaseJointSPD[1] = Bound(Bound((BaseTaskSPD[0] + BaseTaskSPD[1] * mRobotSpec.WHEELBASEBy2_m), Vmax, -Vmax), oldBaseJointSPD[1] + mRobotSpec.Amax * 0.05f, oldBaseJointSPD[1] - mRobotSpec.Amax * 0.05f);      //
            // convert to task space
            BaseTaskSPD = mRobotStatus.convertBase_Joint2Task(BaseJointSPD);
        } // else (ChargingFlag)    BaseJointSPD = BaseTaskSPD = {0, 0};


        // Two kinds of logs for collection and debug
        Log.i(TAG, String.format("followUser: %.3f; %.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f, %.3f, %.3f",
                SensorStatus[e_Status.TimeStamp] / 1000.0f, SensorData[e_Sensor.Odometry_X], SensorData[e_Sensor.Odometry_Y], SensorData[e_Sensor.Odometry_Theta],
                cvYawAngle, cvPitchAngle, cvRadius, NeckJointSPD[0], NeckJointSPD[1], BaseTaskSPD[0], BaseTaskSPD[1],
                SensorData[e_Sensor.Sonar_FL], SensorData[e_Sensor.Sonar_FC], SensorData[e_Sensor.Sonar_FR], SensorData[e_Sensor.Sonar_Left], SensorData[e_Sensor.Sonar_Right] ));
        // Log.i(TAG, String.format("followUser: %.3f (sec); cv = (%.3f, %.3f, %.3f); vel = (%.3f, %.3f, %.3f, %.3f); task = (%.3f, %.3f); Encoder = (%.3f, %.3f)", SensorStatus[e_Status.TimeStamp] / 1000.0f, cvYawAngle, cvPitchAngle, cvRadius, velYaw, velPitch, vl, vr, Vel[0], Vel[1], SensorData[e_Sensor.NeckYawEnc], SensorData[e_Sensor.NeckPitchEnc]));

        // Send the different command to MCU
        if ( !Arrays.equals(oldNeckJointSPD, NeckJointSPD) || Arrays.equals(oldNeckJointSPD, NeckJointSPD) ) {
            mRobotStatus.setNeckJointSPD(NeckJointSPD);
            mRobotStatus.setBaseJointSPD(BaseJointSPD);

            // The following 6 lines should be move to the followUserBridge
            byte[] CmdData = new byte[]{6, 12, 0, 2, 1, 0, 0, 0, 0, 0};
            try {
                mMotionAPI.directSendBridge(0x1A, CmdData.length, CmdData);    // User-tracking/following in task space
            } catch (RemoteException e) {
                e.printStackTrace();
            }
            // e_MotorNo.followUser -> e_MotorNo.trackUser
            short[] targetPose = new short[]{(short) e_MotorNo.followUser, (short) (Math.toDegrees(NeckJointSPD[0]) * 10), (short) (Math.toDegrees(NeckJointSPD[1]) * 10), (short) (BaseTaskSPD[0] * 1000), (short) (Math.toDegrees(BaseTaskSPD[1]) * 10)};   // w/o yaw joint
            return mMotionAPI.cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } else {
            return null;
        }

    }


    /**
     *
     * Note that the rotational speed should be slower than the neck response to prevent from the lost of visual image
     * @param mVel
     * @param oldVel
     * @param oldOmega
     * @return
     */
//    private float[] APFObstacleAvoid(float[] mVel, float oldVel, float oldOmega){
//
//        // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
//        float NormalSonar, Vector_X = 0, Vector_Y = 0;  //
//
//        // Normalize the repulsive potential-field force for each sonar distance in x- and y-directions
//        for (int i=0; i<UpperBound.length; i++) {
//            NormalSonar = ( Bound(SensorData[e_Sensor.Sonar_FL+i], UpperBound[i], LowerBound[i]) - UpperBound[i]) / (UpperBound[i] - LowerBound[i]);
//            Vector_X += NormalSonar * Math.cos(VectorAngle[i]);
//            Vector_Y += NormalSonar * Math.sin(VectorAngle[i]);
//        }
//
//        // Add up the attractive and repulsive forces
//        double Mag_X = Bound( ( mVel[0]*Math.cos(mVel[1]) + Vector_X / 1.6812f * Vmax ), 1, 0);     // Here, 2-norm instead of 1/inf-norm is used
//        double Mag_Y = Bound( ( mVel[0]*Math.sin(mVel[1]) + Vector_Y / 1.4743f * Vmax ), 1, 0);     //
//
//
//        // Check if the robot is too close to the obstacle, that is, SensorData[e_Sensor.Sonar_FL+i]<=LowerBound[i]
//        Boolean DangerZone = false;
//        for (int i = 0; i<5; i++) {
//            if ( SensorData[e_Sensor.Sonar_FL+i]<=LowerBound[i] ) {
//                DangerZone = true;
//                break;
//            }
//        }
//        // Estimate the linear and rotational speeds
//        double omega = Math.atan2(Mag_Y, Mag_X);
//        double vel = 0;
//        if ( omega<=(0.5*Math.PI) && omega<=(-0.5*Math.PI) && !DangerZone)   // Only move forward w/o backward
//            vel = Bound( Math.hypot(Mag_X, Mag_Y), 1, 0); // 1 + 2*0.9397 = 2.8794
//
//
//        // Hysteresis curve for
//        vel = Bound( vel, oldVel + Amax * 0.02f, oldVel - Amax * 0.05f);
//        omega = Bound(omega, oldOmega + 4.6577f * 0.025f, oldOmega - 4.6577f * 0.025f);         // (Amax-(-Amax)) / 0.2147 (m) =  4.6577 (rad/s^2) and 0.025 is used to limit the response of the wheels
//
//
//        return new float[]{(float) vel, (float) omega};
//    }
    public float[] APFObstacleAvoid(float[] mVel, float oldVel, float oldOmega){

        // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
        float[] Vel = {0, 0};

        // Check if the robot is too close to the obstacle, that is, SensorData[e_Sensor.Sonar_FL+i]<=LowerBound[i]
        Boolean DangerZone = false;
        for (int i = 0; i<5; i++) {
            if ( SensorData[e_Sensor.Sonar_FL+i]<=LowerBound[i] ) {
                DangerZone = true;
                break;
            }
        }

        if ( DangerZone ) {
            Vel[0] = 0;
            if ( SensorData[e_Sensor.Sonar_FL]<LowerBound[0] || SensorData[e_Sensor.Sonar_Left]<LowerBound[3] )
                Vel[1] = -4.6577f * 0.15f;
            else if ( SensorData[e_Sensor.Sonar_FR]<LowerBound[2] || SensorData[e_Sensor.Sonar_Right]<LowerBound[4] )
                Vel[1] =  4.6577f * 0.15f;
            else
                Vel[1] = -Math.signum(mVel[1])*(4.6577f * 0.3f);  // Opposite to the heading direction
        } else {
            Vel[0] = 0.20f;
            if ( SensorData[e_Sensor.Sonar_Left]<UpperBound[3] || SensorData[e_Sensor.Sonar_Right]<UpperBound[4])
                if ( SensorData[e_Sensor.Sonar_Left]<SensorData[e_Sensor.Sonar_Right] )
                    Vel[1] = -4.6577f * 0.1f;
                else
                    Vel[1] =  4.6577f * 0.1f;
            else if ( SensorData[e_Sensor.Sonar_FL]<UpperBound[0] || SensorData[e_Sensor.Sonar_FR]<UpperBound[2])
                if ( SensorData[e_Sensor.Sonar_FL]<SensorData[e_Sensor.Sonar_FR] )
                    Vel[1] = -4.6577f * 0.05f;
                else
                    Vel[1] =  4.6577f * 0.05f;
            else
                Vel[1] = -Math.signum(mVel[1])*(4.6577f * 0.05f);  // Opposite to the heading direction
        }


        // Hysteresis curve for
        Vel = new float[]{  Bound( Vel[0], oldVel + Amax * 0.02f, oldVel - Amax * 0.05f),
                Bound( Vel[1], oldOmega + 4.6577f * 0.025f, oldOmega - 4.6577f * 0.025f) };         // (Amax-(-Amax)) / 0.2147 (m) =  4.6577 (rad/s^2) and 0.025 is used to limit the response of the wheels

        return Vel;
    }


}
