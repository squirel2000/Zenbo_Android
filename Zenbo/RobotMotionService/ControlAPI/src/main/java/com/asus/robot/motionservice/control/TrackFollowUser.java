package com.asus.robot.motionservice.control;

import android.util.Log;

import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Class.RobotStatus;
import com.asus.robot.motionservice.control.Class.SensorInfo;
import com.asus.robot.motionservice.control.Class.UserPose3D;
import com.asus.robot.motionservice.control.Class.cvPose3D;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_Sensor;
import com.asus.robot.motionservice.control.Constant.e_Status;

import java.util.Arrays;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class TrackFollowUser {
    private final String TAG = this.getClass().getSimpleName();
    //
    RobotStatus mRobotStatus = new RobotStatus();
    MotionUtil mMotionUtil = new MotionUtil();
    private SensorInfo mSensorInfo;

    // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
    public final static float[] SonarUpperBound = {0.45f, 0.45f, 0.45f, 0.30f, 0.30f};
    public final static float[] SonarLowerBound = {0.25f, 0.25f, 0.25f, 0.15f, 0.15f};
    private final static float[] VectorAngle_rad = {0.34906585f, 0, -0.34906585f, 1.75f, -1.75f};   // Heading directions of sonars (20, 0, -20, 100, -100) deg = (0.3491, 0, -0.3491, 1.92, -1.92) rad
    // private final static float[] VectorAngle_rad = {0.34906585f, 0, -0.34906585f, 1.2217f,  -1.2217f};   // Heading directions of sonars (20, 0, -20, 70, -70) deg = (0.3491, 0, -0.3491, 1.2217, -1.2217) rad
    private final static float DIST_DRIVE = 1.0f, DIST_STOP = 0.85f;    // = Dist_Threshold
    private final static int e_Yaw = 0, e_Pitch = 1, e_Wheel_L = 0, e_Wheel_R = 1, e_Task_Vel = 0, e_Task_Omega = 1;

    //
    private float cvSampleTime = 0.05f;     // The sampling time from cv is roughly about 0.05 ms (20Hz). Actually, the average frame rate is about 30 Hz on 2017/7/18.
    private float[] Gain = {0.9f, 1.0f, 0.3f, 0.1f};   // Yaw, Pitch, translational/rotational velocities
    private float[] Tolerance = {(float) Math.toRadians(10), (float) Math.toRadians(3), 0.05f, (float) Math.toRadians(7.5)};  // cvYaw, cvPitch, cvRadius, cvYaw in (rad, rad, m, rad)

    // Variables
    private float maxYawVel = RobotSpec.maxYawVel;
    private float maxPitchVel = RobotSpec.maxPitchVel; // minPitchVel = (float) Math.toRadians(5),
    private float Vmax, Amax; // Note that the Vmax / Amax may be changed during the following process, and the parameters are independent of RobotSpec.Vmax/Amax
    private float[] maxTaskSPD, maxTaskAcc;
    private NeckVelCalculator neckVelMeter;


    public TrackFollowUser() {
        this.Vmax = RobotSpec.Vmax; // Default max. velocity
        this.Amax = RobotSpec.Amax;
        this.maxTaskSPD = new float[]{0.9f * Vmax, Vmax / RobotSpec.WHEELBASEBy2_m * 0.20f};    // Fix the max. rotational speed as 0.5f // To avoid saturation, the linear speed is product with 0.9.   // this.maxTaskSPD = new float[]{0.9f * Vmax, Vmax / RobotSpec.WHEELBASEBy2_m * 0.20f};    // To avoid saturation, the linear speed is product with 0.9.
        this.maxTaskAcc = new float[]{1.0f * Amax, Amax / RobotSpec.WHEELBASEBy2_m * 1.00f};
        neckVelMeter = new NeckVelCalculator();
    }

    private float profile_pitch_gain = 1.0f, profile_pitch_scale = (float) Math.toRadians(30), profile_pitch_pow = 1.0f;
    public void setPitch(float _PitchTolerance, float _maxPitchVel, float _gain, float _scale, float _pow) {
        Tolerance[e_Pitch] = _PitchTolerance;
        maxPitchVel = _maxPitchVel;
        profile_pitch_gain = _gain;
        profile_pitch_scale = _scale;
        profile_pitch_pow = _pow;
    }


    public void setVmaxAmax(float Vmax, float Amax) {
        this.Vmax = Vmax;
        this.Amax = Amax;
        maxYawVel = RobotSpec.maxYawVel * Vmax / RobotSpec.Vmax;
        this.maxTaskSPD = new float[]{0.9f * Vmax, Vmax / RobotSpec.WHEELBASEBy2_m * 0.15f};  // Fix the max. rotational speed based on "RobotSpec.Vmax" instead of Vmax; 0.5f / RobotSpec.WHEELBASEBy2_m * 0.20f = 0.9315
        this.maxTaskAcc = new float[]{1.0f * Amax, Amax / RobotSpec.WHEELBASEBy2_m * 1.00f};
    }


    /**
     * Track the user by rotating head/base without locomotion. The location of the user is calculated by computer vision team
     *
     * @param cvYawAngle   the angle of the user in yaw direction in the image (radian)
     * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
     * @return true/false
     */
    public String trackUser(float cvYawAngle, float cvPitchAngle, boolean ACFlag, SensorInfo mSensorInfo) {     // Input values (cvYawAngle, cvPitchAngle) calculated by the computer vision team
        this.mSensorInfo = mSensorInfo;
        float[] oldBaseTaskSPD = mRobotStatus.getBaseTaskSPD();
        float[] oldNeckJointSPD = mRobotStatus.getNeckJointSPD();
        float[] BaseTaskSPD = {0, 0};   // For the user-tracking case, the robot will only spin around (vr = -vl), so only vl is declared.
        neckVelMeter.updateVelocity();
        // Assign the velocity of the neck joints. Note that the speed is limited by minVel_trackUser and maxVel_trackUser
        float[] NeckJointSPD = calculateNeckJointSPD(new cvPose3D(cvYawAngle, cvPitchAngle, 0), BaseTaskSPD, mRobotStatus.getNeckJointSPD());

        // Drive the wheel to spin around while the yaw angle exceed the threshold (degree)
        if (Math.abs(cvYawAngle) > Tolerance[3] && !ACFlag) {         // yaw angle is larger than 5 degrees
            BaseTaskSPD[e_Task_Omega] = mMotionUtil.Bound(cvYawAngle, -RobotSpec.maxTaskSPD[e_Task_Omega], RobotSpec.maxTaskSPD[e_Task_Omega]);      // maxVx = 500, which should be modified
        }

        // Send the velocity command to MCU : (Log.i -> cvYawAnge, cvPitchAngle; OldVelYaw, OldVelPitch, OldOmega; velYaw, velPitch, velOmega)
        Log.i(TAG, String.format("trackUser(%.3f, %.3f) at (%.3f, %.3f): (velYaw, velPitch, Omega):(%.3f, %.3f, %.3f) -> (%.3f, %.3f, %.3f)",
                cvYawAngle, cvPitchAngle, mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mSensorInfo.SensorData[e_Sensor.NeckPitchEnc],
                oldNeckJointSPD[e_Yaw], oldNeckJointSPD[e_Pitch], oldBaseTaskSPD[e_Task_Omega], NeckJointSPD[e_Yaw], NeckJointSPD[e_Pitch], BaseTaskSPD[e_Task_Omega]));
        String cmdHex = null;
        if (!Arrays.equals(oldNeckJointSPD, NeckJointSPD) || !Arrays.equals(BaseTaskSPD, oldBaseTaskSPD)) {
            mRobotStatus.setNeckJointSPD(NeckJointSPD);
            mRobotStatus.setBaseTaskSPD(BaseTaskSPD);

            short[] targetPose = new short[]{(short) (Math.toDegrees(NeckJointSPD[e_Yaw]) * 10), (short) (Math.toDegrees(NeckJointSPD[e_Pitch]) * 10), 0, (short) (Math.toDegrees(BaseTaskSPD[e_Task_Omega]) * 10)}; // All motors in velocity control
            cmdHex = MotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } // else {cmdHex = null; }
        return cmdHex;
    }


    int stateFollow = 0;    // 0: stop, 1: move
    int gSafetyCount = 0;   // Based on this count, dynamically change the max. velocity and acceleration.
    UserPose3D absUserPose3D = new UserPose3D();
    cvPose3D cvAdjustPose3D = new cvPose3D();

    /**
     * Initialize the follow user function
     * absUserPose3D: the location of the user in the inertial (absolute) coordinate
     */
    public void initFollowUser(SensorInfo mSensorInfo) {
        stateFollow = gSafetyCount = 0;
        this.mSensorInfo = mSensorInfo;
        setVmaxAmax(RobotSpec.Vmax, RobotSpec.Amax);
        Log.i(TAG, String.format("initFollowUser(x, y, z) = (%.3f, %.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta]));
        absUserPose3D.setUserPose3D(mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], 0.0f, mSensorInfo.SensorData[e_Sensor.Odometry_Theta]);
    }

    /**
     * Follow user based on the sonar-based APF algorithm
     *
     * @param cvRawPose3D      (yaw, pitch, rho)
     * @param PersonDetectFlag true if a person is detected
     * @param MoveType         special case while drop IR sensors are detected. 0x01: Move forward; 0x02: Rotation; 0x03: Both
     * @param ChargingFlag
     * @param mSensorInfo
     * @return
     */
    public String followUser(cvPose3D cvRawPose3D, boolean PersonDetectFlag, int MoveType, boolean ChargingFlag, SensorInfo mSensorInfo) {
        this.mSensorInfo = mSensorInfo;
        float[] oldBaseJointSPD = mRobotStatus.getBaseJointSPD();
        float[] oldNeckJointSPD = mRobotStatus.getNeckJointSPD();
        neckVelMeter.updateVelocity();
        // Adjust the input cvRawPose3D(yaw, pitch, rho)
        cvAdjustPose3D = adjustcvPose3D(cvRawPose3D, PersonDetectFlag);

        // Calculate the linear and rotational speeds of the base
        float[] BaseJointSPD = {0, 0}, BaseTaskSPD = {0, 0};
        if (ChargingFlag || MoveType == 0x00) {
            // BaseJointSPD = BaseTaskSPD = {0, 0};
        } else {    // !ChargingFlag && MoveType>0x00
//            MoveType = 0x02;
            BaseTaskSPD = calculateBaseTaskSPD(oldBaseJointSPD, MoveType, PersonDetectFlag);
            // Calculate the right and left wheel speed, since the limitation is defined in joint space
            BaseJointSPD[e_Wheel_L] = BaseTaskSPD[e_Task_Vel] - BaseTaskSPD[e_Task_Omega] * RobotSpec.WHEELBASEBy2_m;      // maxVX = 500 mm/s, which should be modified
            BaseJointSPD[e_Wheel_R] = BaseTaskSPD[e_Task_Vel] + BaseTaskSPD[e_Task_Omega] * RobotSpec.WHEELBASEBy2_m;      //
        }

        // Design the velocity of the Pitch joint. Note that the speed is limited by minPitch_followUser and maxPitch_followUser
        float[] NeckJointSPD = calculateNeckJointSPD(cvRawPose3D, BaseTaskSPD, mRobotStatus.getNeckJointSPD());

        // Log for collection and debug
        Log.i(TAG, String.format("followUser @ TimeStamp: %.3f; %.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f; %s; "
                        + "SPD: %.3f, %.3f; %.3f, %.3f; %.3f, %.3f; " + "U: %.3f, %.3f; %.3f, %.3f; %.3f, %.3f; "
                        + "absUserPose3D(x, y, z, theta) = (%.3f, %.3f, %.3f, %.3f); NeckEnc(Yaw, Pitch) = (%.3f, %.3f); ",
                (float) mSensorInfo.SensorStatus[e_Status.TimeStamp] / 1000f, cvRawPose3D.yaw, cvRawPose3D.pitch, cvRawPose3D.rho, cvAdjustPose3D.yaw, cvAdjustPose3D.pitch, cvAdjustPose3D.rho, Boolean.toString(PersonDetectFlag),
                NeckJointSPD[e_Yaw], NeckJointSPD[e_Pitch], BaseTaskSPD[e_Task_Vel], BaseTaskSPD[e_Task_Omega], Vel[e_Task_Vel], Vel[e_Task_Omega], U_att[0], U_att[1], U_rep[0], U_rep[1], U_res[0], U_res[1],
                absUserPose3D.x, absUserPose3D.y, absUserPose3D.z, absUserPose3D.theta, mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mSensorInfo.SensorData[e_Sensor.NeckPitchEnc]
        ) + mMotionUtil.generateSensorInfoString(mSensorInfo));

        // Only send the different commands to MCU
        if (!Arrays.equals(oldNeckJointSPD, NeckJointSPD) || !Arrays.equals(oldBaseJointSPD, BaseJointSPD)) {
            mRobotStatus.setNeckJointSPD(NeckJointSPD);
            mRobotStatus.setBaseJointSPD(BaseJointSPD);
            short[] targetPose = new short[]{(short) (Math.toDegrees(NeckJointSPD[e_Yaw]) * 10), (short) (Math.toDegrees(NeckJointSPD[e_Pitch]) * 10), (short) (BaseTaskSPD[e_Task_Vel] * 1000), (short) (Math.toDegrees(BaseTaskSPD[e_Task_Omega]) * 10)};   // w/o yaw joint
            Log.i(TAG, String.format("Output: %.3f, %.3f, %.3f, %.3f", Math.toDegrees(NeckJointSPD[e_Yaw]) * 10, Math.toDegrees(NeckJointSPD[e_Pitch]) * 10, BaseTaskSPD[e_Task_Vel] * 1000, Math.toDegrees(BaseTaskSPD[e_Task_Omega]) * 10));
            return MotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } else {
            return null;
        }

    }


    /**
     * Estimate the location of the user, absUserPose3D, in the absolute coordinate
     * Adjust the cvPose3D(yaw, pitch, rho) for the following APF algorithm
     *
     * @param cvRawPose3D
     * @param PersonDetectFlag
     * @return cvAdjustPose3D used for controlling the
     */
    private cvPose3D adjustcvPose3D(cvPose3D cvRawPose3D, boolean PersonDetectFlag) {

        if (PersonDetectFlag) {
            // Update the user location based on the input cvRawPose3D
            float theta = mSensorInfo.SensorData[e_Sensor.Odometry_Theta] + cvRawPose3D.yaw;
            absUserPose3D.setUserPose3D(
                    (float) (mSensorInfo.SensorData[e_Sensor.Odometry_X] + cvRawPose3D.rho * Math.cos(theta)),
                    (float) (mSensorInfo.SensorData[e_Sensor.Odometry_Y] + cvRawPose3D.rho * Math.sin(theta)),
                    (float) (cvRawPose3D.rho * Math.tan(cvRawPose3D.pitch)),
                    theta);
            cvAdjustPose3D.setcvPose3D(cvRawPose3D);
        } else {
            // (!PersonDetectFlag)  Use the last location where the person is detected.
            float deltaX = absUserPose3D.x - mSensorInfo.SensorData[e_Sensor.Odometry_X];
            float deltaY = absUserPose3D.y - mSensorInfo.SensorData[e_Sensor.Odometry_Y];
            float deltaZ = absUserPose3D.z;
            float rho = (float) Math.hypot(deltaX, deltaY);

            cvAdjustPose3D.setcvPose3D(
                    (float) mMotionUtil.normAngle((Math.atan2(deltaY, deltaX) - mSensorInfo.SensorData[e_Sensor.Odometry_Theta]), -Math.PI), // yaw should be limited in (-180, 180]
                    (float) Math.atan2(deltaZ, rho), // pitch
                    rho);
        }

        return cvAdjustPose3D;
    }


    /**
     * Calculate the rotational speeds for the neck joints in which the angles and speeds are limited by (-45, 45), (-15, 55)
     *
     * @param cvPose
     * @return
     */
    private final double NECK_YAW_TOLERENCE_DEGREE_SLOW = Math.toRadians(20.0);
    private final double NECK_YAW_TOLERENCE_DEGREE_STOP = Math.toRadians(3.0);
    private final double NECK_PITCH_TOLERENCE_DEGREE_STOP = Math.toRadians(2);
    private final double MAX_NECK_PITCH_IN_TRACKING = Math.toRadians(40);
    private boolean isProlongPitchDown = false;
    private float LastPitchVel = 0;     // For low-pass filtering the output velocity
    private float[] calculateNeckJointSPD(cvPose3D cvPose, float[] baseMotion, float[] neckSpeed) {
        float[] NeckJointSPD = {0, 0};

        float cur_neck_yaw___pos = mSensorInfo.SensorData[e_Sensor.NeckYawEnc];
        float cur_neck_pitch_pos = mSensorInfo.SensorData[e_Sensor.NeckPitchEnc];
        float cur_neck_yaw___vel = neckSpeed[0];
        float cur_neck_pitch_vel = neckSpeed[1];
        float cur_base_rotate_vel_CMD = baseMotion[e_Task_Omega];
        float cur_base_linear_vel = baseMotion[e_Task_Vel];
        // Design rotational speed of the yaw joint.
        float diffYaw = cvPose.yaw - cur_neck_yaw___pos;   // Note that cvYawAngle is defined w.r.t the base instead of w.r.t the face.
        double inv_neck_vel = 0;

        float cur_base_rotate_vel = (float) getBaseRotationRadians();

        boolean is_Base_Inverse = (cur_base_rotate_vel * (diffYaw - cvPose.yaw * 0.6f) < 0);
        if (is_Base_Inverse) {
//            Log.d(TAG, String.format("FOLLWO-- baseV %4.3f / neckV %4.3f -- poseYaw %4.3f / neckDiff %4.3f"
//                    , cur_base_rotate_vel, cur_neck_yaw___vel, Math.toDegrees(cvPose.yaw), Math.toDegrees(diffYaw)));
            //Set a precondition value if base also rotate
            inv_neck_vel -= cur_base_rotate_vel * 0.8f;
        } else {
            //Set a precondition value if base also rotate
            inv_neck_vel -= cur_base_rotate_vel * 0.1f;
        }

        float overshoot_compensate_vel = 0;
        float total_yaw_speed = cur_base_rotate_vel + neckVelMeter.getYawVelocity();
        if (Math.abs(diffYaw) < Math.abs(total_yaw_speed * 0.65f)) {
            overshoot_compensate_vel = total_yaw_speed * -0.4f;
        }


        if (Math.abs(diffYaw) < NECK_YAW_TOLERENCE_DEGREE_STOP)
            diffYaw = 0;
        else if (Math.abs(diffYaw) < NECK_YAW_TOLERENCE_DEGREE_SLOW) {
            double yaw_target_supress = Math.abs(diffYaw) / NECK_YAW_TOLERENCE_DEGREE_SLOW;
            diffYaw *= Math.pow(yaw_target_supress, 0.7);
        }

        diffYaw *= getLongDistRotationSupressFactor(cvPose.rho);
        NeckJointSPD[e_Yaw] = mMotionUtil.Bound((float) (maxYawVel * 0.36f * Math.tanh(6 * diffYaw) + inv_neck_vel + overshoot_compensate_vel),
                -maxYawVel, maxYawVel); // NeckJointSPD[e_Yaw] = mMotionUtil.Bound((float) (Gain[e_Yaw] * Math.tanh(5 * diffYaw)), -maxYawVel, maxYawVel);  // "3": Tuned in MATLAB

        float cvRefPitch = cvAdjustPose3D.pitch;
        // Note that cvPose.pitch is the relative angle w.r.t the target angle instead of w.r.t the ground.
        if (Math.abs(cvRefPitch) > Tolerance[e_Pitch]) {   // Only if cvPitchAngle > 5 deg, calculate the speed. Otherwise, speed = 0.
            // NeckJointSPD[e_Pitch] = mMotionUtil.Bound(2.0f * Gain[e_Pitch] * diffPitch, -maxPitchVel, maxPitchVel);
            float x = mMotionUtil.Bound(Math.abs(cvRefPitch) / profile_pitch_scale, 0, 1);
            x = (float) (Math.signum(cvRefPitch) * mMotionUtil.Bound(profile_pitch_gain * Math.pow(x, profile_pitch_pow), -maxPitchVel, maxPitchVel));
            NeckJointSPD[e_Pitch] = 0.7f * x + 0.3f * LastPitchVel;     // Low pass filter for the output velocity command
        }


//        if (Math.abs(cvPose.pitch) > Tolerance[e_Pitch])    // Only if cvPitchAngle > 5 deg, calculate the speed. Otherwise, speed = 0.
//            NeckJointSPD[e_Pitch] = mMotionUtil.Bound(Gain[e_Pitch] * cvPose.pitch, -maxPitchVel, maxPitchVel);

//        if (Math.abs(cvPose.pitch) > NECK_PITCH_TOLERENCE_DEGREE_STOP) {    // Only if cvPitchAngle > 5 deg, calculate the speed. Otherwise, speed = 0.
//            if (cvPose.pitch > 0) { // this is head up speed
//                if (cur_neck_pitch_pos < MAX_NECK_PITCH_IN_TRACKING) {
//                    NeckJointSPD[e_Pitch] = mMotionUtil.Bound((2.5f * cvPose.pitch), -maxPitchVel, maxPitchVel);
//                    if (Math.abs(cvPose.pitch) < Math.abs(neckVelMeter.getPitchVelocity() * 0.65f)) {
//                        NeckJointSPD[e_Pitch] -= total_yaw_speed * -0.5f;
//                    }
//                } else //stop neck if already larger than max nex pitch
//                    NeckJointSPD[e_Pitch] = 0;
//            } else { //pitch down as fast as possible
//                isProlongPitchDown = true;
//                NeckJointSPD[e_Pitch] = (float) -maxPitchVel;
//            }
//        } else { //stop move head pitch if less than motor accuracy.
//            if (isProlongPitchDown) {
//                isProlongPitchDown = false;
//                NeckJointSPD[e_Pitch] = (float) -maxPitchVel;
//            } else {
//                NeckJointSPD[e_Pitch] = 0;
//            }
//        }
        Log.d(TAG, String.format("FOLLWO-- neckCMD %4.3f / baseV %4.3f -- NDRaw %4.3f / NDAdj %4.3f -- neckVel %4.2f"
                , Math.toDegrees(NeckJointSPD[0]), Math.toDegrees(cur_base_rotate_vel)
                , Math.toDegrees(cvPose.yaw - cur_neck_yaw___pos), Math.toDegrees(diffYaw), Math.toDegrees(neckVelMeter.getYawVelocity())));

        Log.i(TAG, String.format("NeckJointSPD: %.3f, %.3f, %.3f, %.3f, %.3f, getVel: %.3f", cvPose.pitch, cvRefPitch, Tolerance[e_Pitch], cur_neck_pitch_pos, NeckJointSPD[e_Pitch], neckVelMeter.getPitchVelocity()));

        return NeckJointSPD;
    }


    private float[] calculateBaseTaskSPD(float[] oldBaseJointSPD, int MoveType, boolean PersonDetectFlag) {

        float[] BaseTaskSPD = calculatePotentialField(DriveDistance_rho(cvAdjustPose3D.rho), cvAdjustPose3D.yaw, mRobotStatus.convertBase_Joint2Task(oldBaseJointSPD), PersonDetectFlag);
        if ((MoveType & 0x01) == 0) {       // 0x01: only linear (forward) speed allowed, e.g. B60 is triggered.
            BaseTaskSPD[e_Task_Vel] = 0;
            gSafetyCount = 0;
        }
        if ((MoveType & 0x02) == 0) {       // 0x02: only rotational speed allowed, e.g. L/R70; L/R45
            BaseTaskSPD[e_Task_Omega] = 0;
            gSafetyCount = 0;
        }                                   // 0x03 ( = 0x01 + 0x02): both linear and rotational speeds limited.

        return BaseTaskSPD;
    }


    private float DriveDistance_rho(float rho) {
        float dist = 0;

        switch (stateFollow) {
            case 0: // Stop
                if (rho > DIST_DRIVE) {
                    stateFollow = 1;
                    dist = rho - DIST_STOP;
                } // else , stateFollow = 0; dist = 0;
                break;
            case 1: // Move
                if (rho <= DIST_STOP) {
                    stateFollow = 0;
                    dist = 0;
                } else {    // stateFollow = 1
                    dist = rho - DIST_STOP;
                }
                break;
            default:
                break;
        }

        return dist;
    }


    /**
     * Calculate the potential field (U_res = U_att + U_rep): resultant = attractive + repulsive
     *
     * @param relCVRadius (m): Distance between Zenbo and user w.r.t the target pose (DIST_STOP = 0.7 m)
     * @param cvYawAngle (rad) Rotational angle rel. with respect
     * @return
     */
    private float[] a = {-5.0f, -5.0f, -5.0f, -6.67f, -6.67f};
    private float[] b = {2.25f, 2.25f, 2.25f, 2.0f, 2.0f};
    private float[] U_att = {0, 0}, U_rep = {0, 0}, U_res = {0, 0}, Vel = {0, 0};

    private final static double SMALL_ANG_SUPRESS_ROTATE = Math.toRadians(10.f);
    private final static double MEDIAN_ANG_SUPRESS_ROTATE = Math.toRadians(20.f);
    private final static double LONG_RANGE_SUPRESS_ROTATE = 1.3f;

    private float getLongDistRotationSupressFactor(float curPersonDist) {
        float supressFactor = 1;
        if (curPersonDist + DIST_STOP > LONG_RANGE_SUPRESS_ROTATE) {
            supressFactor = (float) (1 - Math.abs(curPersonDist - LONG_RANGE_SUPRESS_ROTATE) / LONG_RANGE_SUPRESS_ROTATE);
            supressFactor = supressFactor > 0.35f ? supressFactor : 0.35f;
        }
        return supressFactor;
    }

    private float[] calculatePotentialField(float relCVRadius, float cvYawAngle, float[] oldBaseTaskSPD, boolean PersonDetectFlag) {  // cvYawAngle = cvAdjustPose3D.yaw
        float maxDist_m = 1.0f;     // max dist. for normalizing the attractive potential field
        float Ka = 2.0f;            // constant gain for attractive
        float[] Kr = new float[]{0.6944f, 0.6944f, 0.6944f, 0.8999f, 0.8999f};            // constant gain for repulsive : To normalize the gain, Kr = [1/1.44, 1/1.44, 1/1.44, 1/1.1112, 1/1.1112] in MATLAB

        //Avoid fast overshoot
        float overshoot_compensate_vel = 0;
        float cur_base_rotate_vel = (float) getBaseRotationRadians();
        if (Math.abs(cvYawAngle) < Math.abs(cur_base_rotate_vel * 0.55f)) {
            overshoot_compensate_vel = cur_base_rotate_vel * -0.5f;
        }
        // Calculate the attractive potential field
        float NormalFactor = mMotionUtil.Bound(relCVRadius / maxDist_m, 0, 2);
        if (Math.abs(cvYawAngle) < MEDIAN_ANG_SUPRESS_ROTATE) {
            double supressFactor = Math.abs(cvYawAngle) / MEDIAN_ANG_SUPRESS_ROTATE;
            supressFactor = supressFactor > 0.2f ? supressFactor : 0.2f;
            cvYawAngle *= supressFactor;
        }
        cvYawAngle += overshoot_compensate_vel;
        cvYawAngle *= getLongDistRotationSupressFactor(relCVRadius);

        U_att = new float[]{(float) (Ka * NormalFactor * Math.cos(cvYawAngle)),
                (float) (Ka * NormalFactor * Math.sin(cvYawAngle))};

        // Calculate the repulsive potential field
        U_rep = new float[]{0, 0};    // in x- and y-axis
        boolean AvoidFlag = false;
        for (int i = 0; i < SonarUpperBound.length; i++) {

            if (mSensorInfo.SensorData[e_Sensor.Sonar_FL + i] < SonarUpperBound[i]) {
                // float RepulsiveGain = Kr[i] * (1/DiffDist_m - 1)/DiffDist_m;
                AvoidFlag = true;
                float RepulsiveGain = Kr[i] * mMotionUtil.Bound(a[i] * mSensorInfo.SensorData[e_Sensor.Sonar_FL + i] + b[i], 0, 2);

                U_rep[0] -= RepulsiveGain * Math.cos(VectorAngle_rad[i]);
                U_rep[1] -= RepulsiveGain * Math.sin(VectorAngle_rad[i]);
            }
        }

        // Resultant potential force: F = -U_att - U_rep. Here both U_att and U_rep are already negative
        U_res = new float[]{mMotionUtil.Bound(U_att[0] + U_rep[0], 0, 2),
                mMotionUtil.Bound(U_att[1] + U_rep[1], -1, 1)}; // in x and y direction

        // Determine the linear and angular velocities
        float linearVel = maxLinearVelBound(U_res, relCVRadius, oldBaseTaskSPD, PersonDetectFlag);
        float angularVel = maxAngularVelBound(relCVRadius, cvYawAngle, oldBaseTaskSPD, AvoidFlag);

        // Hysteresis curve for braking down quickly but speeding up slowly; limit the max. acceleration/deceleration; limit the max./min. speed
        return new float[]{linearVel, angularVel};

    }

    private final static float PERSON_DIST_TO_SLOW = 2.2f;
    private float LastLinearVel = 0.0f;
    private float maxLinearVelBound(float[] U_res, float relCVRadius, float[] oldBaseTaskSPD, boolean PersonDetectFlag) {
        float[] frontSonar = new float[]{mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR]};
        float[] sideSonar = new float[]{mSensorInfo.SensorData[e_Sensor.Sonar_Left], mSensorInfo.SensorData[e_Sensor.Sonar_Right]};
        float localMaxVel, localMaxAcc, localMaxDec;
        float cur_baseVel = (float) getBaseLinearVelocity();

        float supressDist = (relCVRadius + DIST_STOP) / PERSON_DIST_TO_SLOW;
        supressDist = mMotionUtil.Bound(supressDist, 0.4f, 1.0f);
        float supressFrontSonar = (float) Math.pow(getArrayMinValue(frontSonar), 1.2);
        supressFrontSonar = mMotionUtil.Bound(supressFrontSonar, 0.3f, 1.0f);
        float supressSideSonar = (float) Math.pow(getArrayMinValue(sideSonar), 0.4);
        supressSideSonar = mMotionUtil.Bound(supressSideSonar, 0.3f, 1.0f);
        Vel[e_Task_Vel] = U_res[e_Task_Vel] * (float) Math.pow(supressDist, 0.8) * supressFrontSonar * supressSideSonar;  // 0.5f * maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];
        if (relCVRadius < cur_baseVel * 1.2f) {
            Vel[e_Task_Vel] -= cur_baseVel * 0.9f;
        }
        localMaxVel = maxTaskSPD[e_Task_Vel] * (float) Math.pow(supressDist, 2) * supressFrontSonar * supressSideSonar;
        localMaxAcc = maxTaskAcc[e_Task_Vel] * (cvSampleTime * supressFrontSonar * supressSideSonar);  // localMaxAcc = maxTaskAcc[e_Task_Vel] * (cvSampleTime * (float) Math.pow(supressDist, 1.0) * supressFrontSonar * supressSideSonar);
        localMaxDec = maxTaskAcc[e_Task_Vel] * cvSampleTime;   // max. deceleration

        Log.i(TAG, String.format("maxVelBound(%.3f, %.3f, %.3f): %.3f, %.3f, %.3f, %.3f", Vel[e_Task_Vel], localMaxVel, localMaxAcc, relCVRadius, supressFrontSonar, supressSideSonar, cur_baseVel));

        // First, bounded by max. Acc/Dec ; second, bounded by max. velocity.
        // TODO conflict with previous case 1
        float lowerBound = 0.000f;
        if (relCVRadius >= 0.50f && PersonDetectFlag)     // Force the robot move forward slowly, even if the robot is stuck in obstacles.
            lowerBound = 0.010f;

        float CurLinearVel = mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Vel], lowerBound, localMaxVel), oldBaseTaskSPD[e_Task_Vel] - localMaxDec, oldBaseTaskSPD[e_Task_Vel] + localMaxAcc);  // return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Vel], oldBaseTaskSPD[e_Task_Vel] - localMaxDec, oldBaseTaskSPD[e_Task_Vel] + localMaxAcc), 0.000f, localMaxVel);

        float LowPassGain = 0.7f;
        if (CurLinearVel > LastLinearVel)
            CurLinearVel = LowPassGain * CurLinearVel + (1 - LowPassGain) * LastLinearVel;  // Low pass filter the linear velocity
        LastLinearVel = CurLinearVel;
        return CurLinearVel;
    }

//    private float maxLinearVelBound(float[] U_res, float relCVRadius, float[] oldBaseTaskSPD, boolean PersonDetectFlag) {
//        float[] frontSonar = new float[]{mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR]};
//        float[] sideSonar = new float[]{mSensorInfo.SensorData[e_Sensor.Sonar_Left], mSensorInfo.SensorData[e_Sensor.Sonar_Right]};
//        float localMaxVel, localMaxAcc, localMaxDec;
//
//        // Quick deceleration, slow acceleration
//        if (relCVRadius < 0.5f || getArrayMinValue(frontSonar) < 0.25f || getArrayMinValue(sideSonar) < 0.15f) {                 // Extreme dangerous -> Rotation only
//            Vel[e_Task_Vel] = 0.10f * U_res[e_Task_Vel];  // 0.5f * maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];
//            localMaxVel = 0.25f * maxTaskSPD[e_Task_Vel];
//            localMaxAcc = maxTaskAcc[e_Task_Vel] * (cvSampleTime * 0.40f);
//            localMaxDec = maxTaskAcc[e_Task_Vel] * cvSampleTime;   // max. deceleration
//        } else if (relCVRadius < 1.0f || getArrayMinValue(frontSonar) < 0.45f || getArrayMinValue(sideSonar) < 0.3f) {           // Dangerous
//            Vel[e_Task_Vel] = 0.25f * U_res[e_Task_Vel];  // 0.5f * maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];
//            localMaxVel = 0.5f * maxTaskSPD[e_Task_Vel];
//            localMaxAcc = maxTaskAcc[e_Task_Vel] * (cvSampleTime * 0.7f);
//            localMaxDec = maxTaskAcc[e_Task_Vel] * cvSampleTime;   // max. deceleration
//        } else if (relCVRadius > 2.0f && getArrayMinValue(frontSonar) > 0.9f && getArrayMinValue(sideSonar) > 0.6f) {            // Safe, two times of the extreme dangerous case
//            Vel[e_Task_Vel] = maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];
//            localMaxVel = maxTaskSPD[e_Task_Vel];
//            localMaxAcc = maxTaskAcc[e_Task_Vel] * (cvSampleTime * 1.5f);
//            localMaxDec = maxTaskAcc[e_Task_Vel] * (cvSampleTime * 1.0f);   // localMaxDec should not be max. especially the user and obstacles are far away from Zenbo
//        } else {    //
//            Vel[e_Task_Vel] = maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];                                           // Normal state
//            localMaxVel = 0.8f * maxTaskSPD[e_Task_Vel];
//            localMaxAcc = maxTaskAcc[e_Task_Vel] * (cvSampleTime * 1.0f);
//            localMaxDec = maxTaskAcc[e_Task_Vel] * (cvSampleTime * 0.75f);   // max. deceleration
//        }
//        Log.i(TAG, String.format("maxVelBound(%.3f, %.3f, %.3f): %.3f, %.3f, %.3f", Vel[e_Task_Vel], localMaxVel, localMaxAcc, U_res[e_Task_Vel], maxTaskSPD[e_Task_Vel], maxTaskAcc[e_Task_Vel]));
//
//
//        // First, bounded by max. Acc/Dec ; second, bounded by max. velocity.
//        // TODO conflict with previous case 1
//        float lowerBound = 0.000f;
//        if (relCVRadius >= 0.50f && PersonDetectFlag)     // Force the robot move forward slowly, even if the robot is stuck in obstacles.
//            lowerBound = 0.010f;
//        return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Vel], lowerBound, localMaxVel), oldBaseTaskSPD[e_Task_Vel] - localMaxDec, oldBaseTaskSPD[e_Task_Vel] + localMaxAcc);  // return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Vel], oldBaseTaskSPD[e_Task_Vel] - localMaxDec, oldBaseTaskSPD[e_Task_Vel] + localMaxAcc), 0.000f, localMaxVel);
//    }


    private float maxAngularVelBound(float relCVRadius, float cvYawAngle, float[] oldBaseTaskSPD, boolean AvoidFlag) {  // cvYawAngle = cvAdjustPose3D.yaw

        float NeckPitchEnc_Radians = mSensorInfo.SensorData[e_Sensor.NeckPitchEnc];
        // Determine rotational speed of the base
        if (Math.abs(cvYawAngle) <= NECK_YAW_TOLERENCE_DEGREE_STOP) {          // Stop while the error is less than 5 deg   Tolerance[3]    % if (Math.abs(test) <= (float) Math.toRadians(5))           // Stop while the error is less than 5 deg   Tolerance[3]
            if ((relCVRadius <= 0.25 && NeckPitchEnc_Radians > Math.toRadians(15)) || (relCVRadius <= 0.5 && NeckPitchEnc_Radians <= Math.toRadians(15)))
                Vel[e_Task_Omega] = 0;  // Prevent from activating obstacle-avoidance if Zenbo is close to the user. In case, the user stands, and the tilt angle > 15 deg; (Not reliable for a child, but only an adult needs the fast response.
            else    // if relCVRadius > 0.5, the base will try to avoid the obstacle.
                Vel[e_Task_Omega] = (float) (0.6f * maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));
        } else if (relCVRadius <= 0.5)                          // "relCVRadius <= 0" is a relative distance from the target point.  In case, the robot is too close to the user,
            Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.tanh(3.8 * cvYawAngle) / 0.90);     // Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.sinh(4 * cvYawAngle) / 5);
        else if (AvoidFlag)                                 // relCVRadius > 0, and obstacle-avoidance algorithm is triggered.
            Vel[e_Task_Omega] = (float) (0.6f * maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));
        else    // cvYanAngle > Tolerance[3] && relCVRadius > 0 && AvoidFlag == true
            Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));

        // (Amax-(-Amax)) / 0.2147 (m) =  4.6577 (rad/s^2) and 0.025 is used to limit the response of the wheels
        float localMaxAcc = maxTaskAcc[e_Task_Omega] * cvSampleTime;
        return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Omega], -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]), oldBaseTaskSPD[e_Task_Omega] - localMaxAcc, oldBaseTaskSPD[e_Task_Omega] + localMaxAcc);    // return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Omega], oldBaseTaskSPD[e_Task_Omega] - localMaxAcc, oldBaseTaskSPD[e_Task_Omega] + localMaxAcc), -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]);
    }

//    private float maxAngularVelBound(float relCVRadius, float cvYawAngle, float[] oldBaseTaskSPD, boolean AvoidFlag) {  // cvYawAngle = cvAdjustPose3D.yaw
//
//        // Determine rotational speed of the base
//        if (Math.abs(cvYawAngle) <= Tolerance[3])           // Stop while the error is less than 5 deg
//            if (relCVRadius <= 0.5)
//                Vel[e_Task_Omega] = 0;
//            else    // if relCVRadius > 0.5, the base will try to avoid the obstacle.
//                Vel[e_Task_Omega] = (float) (0.6f * maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));
//        else if (relCVRadius <= 0.5)                          // "relCVRadius <= 0" is a relative distance from the target point.  In case, the robot is too close to the user,
//            Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.tanh(5 * cvYawAngle) / 2);     // Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.sinh(4 * cvYawAngle) / 5);
//        else if (AvoidFlag)                                 // relCVRadius > 0, and obstacle-avoidance algorithm is triggered.
//            Vel[e_Task_Omega] = (float) (0.6f * maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));
//        else    // cvYanAngle > Tolerance[3] && relCVRadius > 0 && AvoidFlag == true
//            Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));
//
//        // (Amax-(-Amax)) / 0.2147 (m) =  4.6577 (rad/s^2) and 0.025 is used to limit the response of the wheels
//        float localMaxAcc = maxTaskAcc[e_Task_Omega] * cvSampleTime;
//        return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Omega], -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]), oldBaseTaskSPD[e_Task_Omega] - localMaxAcc, oldBaseTaskSPD[e_Task_Omega] + localMaxAcc);    // return mMotionUtil.Bound(mMotionUtil.Bound(Vel[e_Task_Omega], oldBaseTaskSPD[e_Task_Omega] - localMaxAcc, oldBaseTaskSPD[e_Task_Omega] + localMaxAcc), -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]);
//    }


    private void recordCmdToFile() {
        /* Created by Justin for debug
        try {
//            File dir = Environment.getExternalStorageDirectory();
//            File mapFile = new File(dir, "followUser.txt");
//            BufferedWriter bufw = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mapFile.getAbsolutePath())));
            if(count_follow == 0){
                bufw_follow = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mapFile.getAbsolutePath())));
                bufw_follow.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", relCVRadius:" + relCVRadius);
                bufw_follow.flush();
                bufw_follow.newLine();
//                bufw.close();
                count_follow = 1;
            }else{
                bufw_follow.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", relCVRadius:" + relCVRadius);
                bufw_follow.flush();
                bufw_follow.newLine();
//                bufw.close();
            }
//            bufw.write("cvYawAngle:" + cvYawAngle + ", cvPitchAngle:" + cvPitchAngle + ", relCVRadius:" + relCVRadius);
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
    }


    // Get the maximum value
    private float getArrayMaxValue(float[] array) {
        float maxValue = array[0];
        for (int i = 1; i < array.length; i++)
            if (array[i] > maxValue)
                maxValue = array[i];

        return maxValue;
    }

    // Get the maximum value of an array - this function should be moved to Util.java
    private float getArrayMinValue(float[] array) {
        float minValue = array[0];
        for (int i = 1; i < array.length; i++)
            if (array[i] < minValue)
                minValue = array[i];

        return minValue;
    }

    private double getBaseRotationRadians() {
        return Math.atan2(mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel] - mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel], RobotSpec.WHEELBASE_m);
    }

    private double getBaseLinearVelocity() {
        return (mSensorInfo.SensorData[e_Sensor.RefSpeed_RightWheel] + mSensorInfo.SensorData[e_Sensor.RefSpeed_LeftWheel]) / 2;
    }


    private double mPerson_last_yaw = 0.0f;
    private final static float MEAN_TIME_TO_GET_OBSERVATION_SEC = 0.05f;

    private class NeckVelCalculator {
        private double mLast_Neck_YawPos = 0;
        private float mLast_Neck_YawVel = 0;
        private double mLast_Neck_PitchPos = 0;
        private float mLast_Neck_PitchVel = 0;
        private long mLast_Frame_TimeMs = 0;

        public NeckVelCalculator() {
            mLast_Frame_TimeMs = System.currentTimeMillis();
        }

        //should only call one time per observation
        public void updateVelocity() {
            long cur_time = System.currentTimeMillis();
            if (cur_time == mLast_Frame_TimeMs)
                return;
            long deltaTime = cur_time - mLast_Frame_TimeMs;
            double cur_yaw_pos = mSensorInfo.SensorData[e_Sensor.NeckYawEnc];
            mLast_Neck_YawVel = (float) (1000 * (cur_yaw_pos - mLast_Neck_YawPos) / deltaTime);
            double cur_pitch_pos = mSensorInfo.SensorData[e_Sensor.NeckPitchEnc];
            mLast_Neck_PitchVel = (float) (1000 * (cur_pitch_pos - mLast_Neck_PitchPos) / deltaTime);

            mLast_Neck_PitchPos = cur_pitch_pos;
            mLast_Neck_YawPos = cur_yaw_pos;
            mLast_Frame_TimeMs = cur_time;
        }

        public float getYawVelocity() {
            return mLast_Neck_YawVel;
        }

        public float getPitchVelocity() {
            return mLast_Neck_PitchVel;
        }
    }
}
