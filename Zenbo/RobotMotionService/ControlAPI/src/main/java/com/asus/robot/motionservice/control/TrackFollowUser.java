package com.asus.robot.motionservice.control;

import android.util.Log;

import com.asus.robot.motionservice.control.Class.RobotSpec;
import com.asus.robot.motionservice.control.Class.RobotStatus;
import com.asus.robot.motionservice.control.Class.SensorInfo;
import com.asus.robot.motionservice.control.Class.UserPose3D;
import com.asus.robot.motionservice.control.Class.cvPose3D;
import com.asus.robot.motionservice.control.Constant.e_CmdID;
import com.asus.robot.motionservice.control.Constant.e_Sensor;

import java.util.Arrays;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class TrackFollowUser {
    private final String TAG = this.getClass().getSimpleName();

    //
    private float cvSampleTime = 0.05f;     // The sampling time from cv is roughly about 0.05 ms (20Hz).
    private float minPitchVel = (float) Math.toRadians(5), maxPitchVel = (float) Math.toRadians(45);  // TODO: Check the unit : deg/s or rad/s ???
    private float[] TrackGain = {0.8f, 0.5f, 0.3f, 1.0f};   // Yaw, Pitch, translational/rotational velocities
    private float[] Gain = {0.8f, 0.5f, 0.3f, 0.1f};   // Yaw, Pitch, translational/rotational velocities
    private float[] Tolerance = {(float) Math.toRadians(5), (float) Math.toRadians(5), 0.05f, (float) Math.toRadians(5)};  // cvYaw, cvPitch, cvRadius, cvYaw in (rad, rad, m, rad)

    // VelYaw, VelPitch, vel, omega
    private float[] maxVel_followUser = {RobotSpec.maxYawVel, maxPitchVel, 0.500f, 0.500f};

    // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
    public final static float[] SonarUpperBound = {0.45f, 0.45f, 0.45f, 0.30f, 0.30f};
    public final static float[] SonarLowerBound = {0.25f, 0.25f, 0.25f, 0.15f, 0.15f};
    private final static float[] VectorAngle_rad = {0.34906585f, 0, -0.34906585f, 1.75f,  -1.75f};   // Heading directions of sonars (20, 0, -20, 100, -100) deg = (0.3491, 0, -0.3491, 1.92, -1.92) rad
    // private final static float[] VectorAngle_rad = {0.34906585f, 0, -0.34906585f, 1.2217f,  -1.2217f};   // Heading directions of sonars (20, 0, -20, 70, -70) deg = (0.3491, 0, -0.3491, 1.2217, -1.2217) rad
    private final static int e_Yaw = 0, e_Pitch = 1, e_Wheel_L = 0, e_Wheel_R = 1, e_Task_Vel = 0, e_Task_Omega = 1;


    //
    RobotStatus mRobotStatus = new RobotStatus();
    MotionUtil mMotionUtil = new MotionUtil();

    // Variables
    private SensorInfo mSensorInfo;
    private float Vmax, Amax; // Note that the Vmax / Amax may be changed during the following process, and the parameters are independent of RobotSpec.Vmax/Amax
    private float[] maxTaskSPD, maxTaskAcc;


    public TrackFollowUser() {
        this.Vmax = RobotSpec.Vmax;
        this.Amax = RobotSpec.Amax;
        this.maxTaskSPD = new float[]{0.9f*Vmax, Vmax/RobotSpec.WHEELBASEBy2_m*0.20f};    // To avoid saturation, the linear speed is product with 0.9.
        this.maxTaskAcc = new float[]{0.9f*Amax, Amax/RobotSpec.WHEELBASEBy2_m*0.50f};
    }

    public void setVmaxAmax(float Vmax, float Amax) {
        this.Vmax = Vmax;
        this.Amax = Amax;
        this.maxTaskSPD = new float[]{0.9f*Vmax, Vmax/RobotSpec.WHEELBASEBy2_m*0.20f};  // Note that the max rotational speed should not larger than yaw speed.
        this.maxTaskAcc = new float[]{0.9f*Vmax, Vmax/RobotSpec.WHEELBASEBy2_m*0.50f};
    }

    public void setGain(float minVelPitch, float maxVelPitch, float[] Gain) {
        this.minPitchVel = (float) Math.toRadians(minVelPitch);
        this.maxPitchVel = (float) Math.toRadians(maxVelPitch);
        this.Gain = Gain;
    }


    /**
     * Track the user by rotating head/base without locomotion. The location of the user is calculated by computer vision team
     *
     * @param cvYawAngle the angle of the user in yaw direction in the image (radian)
     * @param cvPitchAngle the angle of the user in pitch direction in the image (radian)
     * @return true/false
     */
    public String trackUser(float cvYawAngle, float cvPitchAngle, boolean ACFlag, SensorInfo mSensorInfo) {     // Input values (cvYawAngle, cvPitchAngle) calculated by the computer vision team
        this.mSensorInfo = mSensorInfo;
        float[] oldBaseTaskSPD = mRobotStatus.getBaseTaskSPD();
        float[] oldNeckJointSPD = mRobotStatus.getNeckJointSPD();
        float[] BaseTaskSPD = {0, 0};   // For the user-tracking case, the robot will only spin around (vr = -vl), so only vl is declared.


        // Assign the velocity of the neck joints. Note that the speed is limited by minVel_trackUser and maxVel_trackUser
        float[] NeckJointSPD = calculateNeckJointSPD(cvYawAngle, cvPitchAngle);

        // Drive the wheel to spin around while the yaw angle exceed the threshold (degree)
        if (Math.abs(cvYawAngle) > Tolerance[3] && !ACFlag) {         // yaw angle is larger than 5 degrees
            BaseTaskSPD[e_Task_Omega] = mMotionUtil.Bound(TrackGain[3] * cvYawAngle, -RobotSpec.maxTaskSPD[e_Task_Omega], RobotSpec.maxTaskSPD[e_Task_Omega]);      // maxVx = 500, which should be modified
        }

        // Send the velocity command to MCU : (Log.i -> cvYawAnge, cvPitchAngle; OldVelYaw, OldVelPitch, OldOmega; velYaw, velPitch, velOmega)
        Log.i(TAG, String.format("trackUser(%.3f, %.3f) at (%.3f, %.3f): (velYaw, velPitch, Omega):(%.3f, %.3f, %.3f) -> (%.3f, %.3f, %.3f)",
                cvYawAngle, cvPitchAngle, mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mSensorInfo.SensorData[e_Sensor.NeckPitchEnc],
                oldNeckJointSPD[e_Yaw], oldNeckJointSPD[e_Pitch], oldBaseTaskSPD[e_Task_Omega], NeckJointSPD[e_Yaw], NeckJointSPD[e_Pitch], BaseTaskSPD[e_Task_Omega]));
        String cmdHex = null;
        if ( !Arrays.equals(oldNeckJointSPD, NeckJointSPD) || !Arrays.equals(BaseTaskSPD, oldBaseTaskSPD)) {
            mRobotStatus.setNeckJointSPD(NeckJointSPD);
            mRobotStatus.setBaseTaskSPD(BaseTaskSPD);

            short[] targetPose = new short[]{ (short) (Math.toDegrees(NeckJointSPD[e_Yaw]) * 10), (short) (Math.toDegrees(NeckJointSPD[e_Pitch]) * 10), 0, (short) (Math.toDegrees(BaseTaskSPD[e_Task_Omega]) * 10)}; // All motors in velocity control
            cmdHex = MotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } // else {cmdHex = null; }
        return cmdHex;
    }




    UserPose3D absUserPose3D = new UserPose3D();
    cvPose3D cvAdjustPose3D = new cvPose3D();
    /**
     * Initialize the follow user function
     * absUserPose3D: the location of the user in the inertial (absolute) coordinate
     */
    public void initFollowUser(SensorInfo mSensorInfo) {
        this.mSensorInfo = mSensorInfo;
        Log.i(TAG, String.format("initFollowUser(%.3f, %.3f, %.3f, %.3f)", mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], 0.0f, mSensorInfo.SensorData[e_Sensor.Odometry_Theta]));
        absUserPose3D.setUserPose3D(mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], 0.0f, mSensorInfo.SensorData[e_Sensor.Odometry_Theta]);
    }


    /**
     * Follow user based on the sonar-based APF algorithm
     * @param cvRawPose3D (yaw, pitch, rho)
     * @param PersonDetectFlag true if a person is detected
     * @param MoveType special case while drop IR sensors are detected. 0x01: Move forward; 0x02: Rotation; 0x03: Both
     * @param ChargingFlag
     * @param mSensorInfo
     * @return
     */
    public String followUser(cvPose3D cvRawPose3D, boolean PersonDetectFlag, int MoveType, boolean ChargingFlag, SensorInfo mSensorInfo) {
        // recordCmdToFile();   // Created by Justin for debug, but not used currently
        this.mSensorInfo = mSensorInfo;
        float[] oldBaseJointSPD = mRobotStatus.getBaseJointSPD();
        float[] oldNeckJointSPD = mRobotStatus.getNeckJointSPD();


        // Adjust the input cvRawPose3D(yaw, pitch, rho)
        cvAdjustPose3D = adjustcvPose3D(cvRawPose3D, PersonDetectFlag);


        // Design the velocity of the Pitch joint. Note that the speed is limited by minPitch_followUser and maxPitch_followUser
        float[] NeckJointSPD = calculateNeckJointSPD(cvAdjustPose3D.yaw, cvAdjustPose3D.pitch);


        // Calculate the linear and rotational speeds of the base
        float[] BaseJointSPD = {0, 0}, BaseTaskSPD = {0, 0};
        if ( ChargingFlag || MoveType==0x00) {
            // BaseJointSPD = BaseTaskSPD = {0, 0};
        } else {    // !ChargingFlag && MoveType>0x00
            BaseTaskSPD = claculateBaseTaskSPD2(oldBaseJointSPD, MoveType);

            // Calculate the right and left wheel speed, since the limitation is defined in joint space
            BaseJointSPD[e_Wheel_L] = mMotionUtil.Bound(mMotionUtil.Bound((BaseTaskSPD[e_Task_Vel] - BaseTaskSPD[e_Task_Omega] * RobotSpec.WHEELBASEBy2_m), -Vmax, Vmax), oldBaseJointSPD[e_Wheel_L] - Amax * cvSampleTime, oldBaseJointSPD[e_Wheel_L] + Amax * cvSampleTime);      // maxVX = 500 mm/s, which should be modified
            BaseJointSPD[e_Wheel_R] = mMotionUtil.Bound(mMotionUtil.Bound((BaseTaskSPD[e_Task_Vel] + BaseTaskSPD[e_Task_Omega] * RobotSpec.WHEELBASEBy2_m), -Vmax, Vmax), oldBaseJointSPD[e_Wheel_R] - Amax * cvSampleTime, oldBaseJointSPD[e_Wheel_R] + Amax * cvSampleTime);      //
            // convert to task space
            BaseTaskSPD = mRobotStatus.convertBase_Joint2Task(BaseJointSPD);
        }


        // Log for collection and debug
        Log.i(TAG, String.format("followUser: %.3f; " + "%.3f, %.3f, %.3f; %.3f, %.3f, %.3f, %b; " + "%.3f, %.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f, %.3f, %.3f, %.3f; " +
                "%.3f, %.3f, %.3f, %.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f, %.3f, %.3f; " + "%.3f, %.3f, %.3f, %.3f",
                mSensorInfo.SensorData[e_Sensor.TimeStamp], cvRawPose3D.yaw, cvRawPose3D.pitch, cvRawPose3D.rho, cvAdjustPose3D.yaw, cvAdjustPose3D.pitch, cvAdjustPose3D.rho, PersonDetectFlag,
                NeckJointSPD[0], NeckJointSPD[1], BaseTaskSPD[0], BaseTaskSPD[1],
                U_att[0], U_att[1], U_rep[0], U_rep[1], U_res[0], U_res[1],
                mSensorInfo.SensorData[e_Sensor.Sonar_FL], mSensorInfo.SensorData[e_Sensor.Sonar_FC], mSensorInfo.SensorData[e_Sensor.Sonar_FR], mSensorInfo.SensorData[e_Sensor.Sonar_Left], mSensorInfo.SensorData[e_Sensor.Sonar_Right], mSensorInfo.SensorData[e_Sensor.Sonar_Rear],
                mSensorInfo.SensorData[e_Sensor.NeckYawEnc], mSensorInfo.SensorData[e_Sensor.NeckPitchEnc], mSensorInfo.SensorData[e_Sensor.Odometry_X], mSensorInfo.SensorData[e_Sensor.Odometry_Y], mSensorInfo.SensorData[e_Sensor.Odometry_Theta],
                absUserPose3D.x, absUserPose3D.y, absUserPose3D.z, absUserPose3D.theta
                ));

        // Only send the different commands to MCU
        if ( !Arrays.equals(oldNeckJointSPD, NeckJointSPD) || Arrays.equals(oldBaseJointSPD, BaseJointSPD) ) {
            mRobotStatus.setNeckJointSPD(NeckJointSPD);
            mRobotStatus.setBaseJointSPD(BaseJointSPD);

            // Take off the e_MotorNo.followUser and e_MotorNo.trackUser on 2016/12/08
            short[] targetPose = new short[]{(short) (Math.toDegrees(NeckJointSPD[e_Yaw]) * 10), (short) (Math.toDegrees(NeckJointSPD[e_Pitch]) * 10), (short) (BaseTaskSPD[0] * 1000), (short) (Math.toDegrees(BaseTaskSPD[1]) * 10)};   // w/o yaw joint
            return MotionUtil.cmdBytesToHex(e_CmdID.NeckJointCtrlTrk, targetPose);
        } else {
            return null;
        }

    }


    /**
     * Estimate the location of the user, absUserPose3D, in the absolute coordinate
     * Adjust the cvPose3D(yaw, pitch, rho) for the following APF algorithm
     * @param cvRawPose3D
     * @param PersonDetectFlag
     * @return cvAdjustPose3D used for controlling the
     */
    private cvPose3D adjustcvPose3D(cvPose3D cvRawPose3D, boolean PersonDetectFlag) {

        if ( PersonDetectFlag ) {
            // Update the user location based on the input cvRawPose3D
            float theta = mSensorInfo.SensorData[e_Sensor.Odometry_Theta] + cvRawPose3D.yaw;
            absUserPose3D.setUserPose3D(
                    (float) (mSensorInfo.SensorData[e_Sensor.Odometry_X] + cvRawPose3D.rho * Math.cos(theta)),
                    (float) (mSensorInfo.SensorData[e_Sensor.Odometry_Y] + cvRawPose3D.rho * Math.sin(theta)),
                    (float) (cvRawPose3D.rho * Math.tan(cvRawPose3D.pitch)),
                    theta );
            cvAdjustPose3D.setcvPose3D(cvRawPose3D);
        } else {
            // (!PersonDetectFlag)  Use the last location estimated while the person is detected.
            float deltaX = absUserPose3D.x - mSensorInfo.SensorData[e_Sensor.Odometry_X];
            float deltaY = absUserPose3D.y - mSensorInfo.SensorData[e_Sensor.Odometry_Y];
            float deltaZ = absUserPose3D.z;
            float rho = (float) Math.hypot(deltaX, deltaY);

            cvAdjustPose3D.setcvPose3D(
                    (float) mMotionUtil.normAngle((Math.atan2(deltaY, deltaX) - mSensorInfo.SensorData[e_Sensor.Odometry_Theta]), -Math.PI), // yaw should be limited in (-180, 180]
                    (float) Math.atan2(deltaZ, rho), // pitch
                    rho );
        }

        return cvAdjustPose3D;
    }


    /**
     * Calculate the rotational speeds for the neck joints in which the angles and speeds are limited by (-45, 45), (-15, 55)
     * @param cvYawAngle
     * @param cvPitchAngle
     * @return
     */
    private float[] calculateNeckJointSPD(float cvYawAngle, float cvPitchAngle) {
        float[] NeckJointSPD = {0, 0};

        // Design rotational speed of the yaw joint.
        float diffYaw = mMotionUtil.Backlash(cvYawAngle - mSensorInfo.SensorData[e_Sensor.NeckYawEnc], -Tolerance[e_Yaw], Tolerance[e_Yaw]);
        // float diffYaw = cvYawAngle - mSensorInfo.SensorData[e_Sensor.NeckYawEnc];
        NeckJointSPD[e_Yaw] = mMotionUtil.Bound((float) (Gain[e_Yaw] * Math.tanh(3*diffYaw)), -RobotSpec.maxYawVel, RobotSpec.maxYawVel) ;  // 3: Tuned in MATLAB

        if ( Math.abs(cvPitchAngle) > Tolerance[e_Pitch] )
            NeckJointSPD[1] = mMotionUtil.Bound(Gain[e_Pitch] * cvPitchAngle, -maxVel_followUser[e_Pitch], maxVel_followUser[e_Pitch]);

        return NeckJointSPD;
    }


    private float[] claculateBaseTaskSPD(float[] oldBaseJointSPD, int MoveType) {
        float[] BaseTaskSPD = {0, 0};

        if ( Math.abs(cvAdjustPose3D.yaw) > Tolerance[3] && (MoveType&0x02)!=0 )         // Rotate
            BaseTaskSPD[e_Task_Omega] = mMotionUtil.Bound((float) (Gain[3] * Math.sinh(4 * cvAdjustPose3D.yaw)), -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]);   // 3/180*pi = 0.052 (rad)  // BaseTaskSPD[e_Task_Omega] = mMotionUtil.Bound((float) (Gain[3] * 0.3927 * 0.1 * Math.sinh(4 * cvYawAngle / 0.3927)), -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]);   // 3/180*pi = 0.052 (rad)

        if ( (Math.abs(cvAdjustPose3D.rho) > Tolerance[2]) && (MoveType&0x01)!=0 ) {     // Move forward (e.g. DropIR_B60)
            BaseTaskSPD[e_Task_Vel] = mMotionUtil.Bound((float) (Gain[2] * 2 * maxTaskSPD[e_Task_Vel] * Math.sinh(3 * cvAdjustPose3D.rho / 3)), -maxTaskSPD[e_Task_Vel], maxTaskSPD[e_Task_Vel]);    // Vel

            // TODO: Migrate this part to "calculatePotentialField"
            boolean NearFieldFlag = false;
            for ( int i = 0; i<5; i++) {
                if ( mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] < SonarUpperBound[i] ) {
                    NearFieldFlag = true;
                    break;
                }
            }
            if ( NearFieldFlag && MoveType == 0x03) {    // Note that the rotational speed, BaseTaskSPD[1], can't be modified, if MoveType == 0x01 (e.g B60)
                BaseTaskSPD = calcuatePotentialField(cvAdjustPose3D.rho, cvAdjustPose3D.yaw, mRobotStatus.convertBase_Joint2Task(oldBaseJointSPD));
            }
        }

        return BaseTaskSPD;
    }


    private float[] claculateBaseTaskSPD2(float[] oldBaseJointSPD, int MoveType) {

        float[] BaseTaskSPD = calcuatePotentialField(cvAdjustPose3D.rho, cvAdjustPose3D.yaw, mRobotStatus.convertBase_Joint2Task(oldBaseJointSPD));
        if ( (MoveType&0x01)==0 )       // 0x01: only linear (forward) speed allowed
            BaseTaskSPD[e_Task_Vel] = 0;
        if ( (MoveType&0x02)==0 )
            BaseTaskSPD[e_Task_Omega] = 0;

        return BaseTaskSPD;
    }


    /**
     * Calculate the potential field (U_res = U_att + U_rep): resultant = attractive + repulsive
     * @param cvRadius m
     * @param cvYawAngle rad
     * @return
     */
    private float[] a = {-5.0f, -5.0f, -5.0f, -6.67f, -6.67f};
    private float[] b = {2.25f, 2.25f, 2.25f, 2.0f, 2.0f};
    private float[] U_att = {0, 0}, U_rep = {0, 0}, U_res = {0, 0};
    private float[] calcuatePotentialField(float cvRadius, float cvYawAngle, float[] oldBaseTaskSPD) {
        float maxDist_m = 1.0f;     // max dist. for normalizing the attractive potential field
        float Ka = 2.0f;	        // constant gain for attractive
        float[] Kr = new float[]{0.6944f, 0.6944f, 0.6944f, 0.8999f, 0.8999f};	        // constant gain for repulsive : To normalize the gain, Kr = [1/1.44, 1/1.44, 1/1.44, 1/1.1112, 1/1.1112] in MATLAB

        // Calculate the attractive potential field
        float NormalFactor = mMotionUtil.Bound( cvRadius / maxDist_m, 0, 2);
        U_att = new float[]{(float) (Ka * NormalFactor * Math.cos(cvYawAngle)),
                            (float) (Ka * NormalFactor * Math.sin(cvYawAngle)) };


        // Calculate the repulsive potential field
        boolean SelfRotationFlag = false;
        U_rep = new float[]{0, 0};	// in x- and y-axis
        for (int i = 0; i < SonarUpperBound.length; i++) {
            // float FarDist_m = SonarUpperBound[i] - (SonarLowerBound[i] - 0.05f);					        // d_0, -0.05 is used to prevent from infinite value in case DiffDist_m = 0

            if ( mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] < SonarUpperBound[i] ) {
                // float DiffDist_m = mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] / SonarUpperBound[i];	// d
                // float RepulsiveGain = Kr[i] * (1/DiffDist_m - 1)/DiffDist_m;
                float RepulsiveGain = Kr[i] * mMotionUtil.Bound(a[i] * mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] + b[i], 0, 2);

                U_rep[0] -= RepulsiveGain * Math.cos(VectorAngle_rad[i]);
                U_rep[1] -= RepulsiveGain * Math.sin(VectorAngle_rad[i]);
            }
            if ( mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] < SonarLowerBound[i] )
                SelfRotationFlag = true;
        }

        // Resultant potential force: F = -U_att - U_rep. Here both U_att and U_rep are already negative
        U_res = new float[] {   mMotionUtil.Bound(U_att[0] + U_rep[0], 0, 2),
                                mMotionUtil.Bound(U_att[1] + U_rep[1], -1, 1)}; // in x and y direction


        // Determine the linear and rotational speed
        float[] Vel = new float[]{0, 0};
        // if ( SelfRotationFlag || Math.abs(cvAdjustPose3D.rho) <= 1.0 )  Vel[e_Task_Vel] = 0;     // Stop the forward movement: if too close to the obstacle or if this distance is less than 1.0 m
        if ( Math.abs(cvAdjustPose3D.rho) <= 1.0 )  Vel[e_Task_Vel] = 0;     // Stop the forward movement: if too close to the obstacle or if this distance is less than 1.0 m
        else                                                            Vel[e_Task_Vel] = maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];

        if ( Math.abs(cvAdjustPose3D.yaw) <= Tolerance[3] ) Vel[e_Task_Omega] = 0;
        else                                                Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));


        // Hysteresis curve for braking down quickly but speeding up slowly; limit the max. acceleration/deceleration; limit the max./min. speed
        return new float[]{ mMotionUtil.Bound(mMotionUtil.Bound( Vel[e_Task_Vel], oldBaseTaskSPD[e_Task_Vel] - maxTaskAcc[e_Task_Vel] * cvSampleTime, oldBaseTaskSPD[e_Task_Vel] + maxTaskAcc[e_Task_Vel] * (cvSampleTime * 0.25f)), 0.000f, maxTaskSPD[e_Task_Vel]),    // Quick deceleration, slow acceleration
                            mMotionUtil.Bound(mMotionUtil.Bound( Vel[e_Task_Omega], oldBaseTaskSPD[e_Task_Omega] - maxTaskAcc[e_Task_Omega] * cvSampleTime, oldBaseTaskSPD[e_Task_Omega] + maxTaskAcc[e_Task_Omega] * cvSampleTime), -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]) };         // (Amax-(-Amax)) / 0.2147 (m) =  4.6577 (rad/s^2) and 0.025 is used to limit the response of the wheels

    }


//    private float[] calcuatePotentialField(float cvRadius, float cvYawAngle, float[] oldBaseTaskSPD) {
//        float maxDist_m = 1.0f;     // max dist. for normalizing the attractive potential field
//        float Ka = 2.0f;	        // constant gain for attractive
//        float[] Kr = new float[]{0.6944f, 0.6944f, 0.6944f, 0.8999f, 0.8999f};	        // constant gain for repulsive : To normalize the gain, Kr = [1/1.44, 1/1.44, 1/1.44, 1/1.1112, 1/1.1112] in MATLAB
//
//        // Calculate the attractive potential field
//        float NormalFactor = mMotionUtil.Bound( cvRadius / maxDist_m, 0, 2);
//        U_att = new float[]{(float) (Ka * NormalFactor * Math.cos(cvYawAngle)),
//                (float) (Ka * NormalFactor * Math.sin(cvYawAngle)) };
//
//
//        // Calculate the repulsive potential field
//        boolean SelfRotationFlag = false;
//        U_rep = new float[]{0, 0};	// in x- and y-axis
//        for (int i = 0; i < SonarUpperBound.length; i++) {
//            // float FarDist_m = SonarUpperBound[i] - (SonarLowerBound[i] - 0.05f);					        // d_0, -0.05 is used to prevent from infinite value in case DiffDist_m = 0
//
//            if ( mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] < SonarUpperBound[i] ) {
//                float DiffDist_m = mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] / SonarUpperBound[i];	// d
//                float RepulsiveGain = Kr[i] * (1/DiffDist_m - 1)/DiffDist_m;
//
//                U_rep[0] -= RepulsiveGain * Math.cos(VectorAngle_rad[i]);
//                U_rep[1] -= RepulsiveGain * Math.sin(VectorAngle_rad[i]);
//            }
//            if ( mSensorInfo.SensorData[e_Sensor.Sonar_FL+i] < SonarLowerBound[i] )
//                SelfRotationFlag = true;
//        }
//
//        // Resultant potential force: F = -U_att - U_rep. Here both U_att and U_rep are already negative
//        U_res = new float[] {   mMotionUtil.Bound(U_att[0] + U_rep[0], 0, 2),
//                mMotionUtil.Bound(U_att[1] + U_rep[1], -1, 1)}; // in x and y direction
//
//
//        // Determine the linear and rotational speed
//        float[] Vel = new float[]{0, 0};
//        if ( SelfRotationFlag || Math.abs(cvAdjustPose3D.rho) <= 1.0 )  Vel[e_Task_Vel] = 0;     // Stop the forward movement: if too close to the obstacle or if this distance is less than 1.0 m
//        else                                                            Vel[e_Task_Vel] = maxTaskSPD[e_Task_Vel] * U_res[e_Task_Vel];
//
//        if ( Math.abs(cvAdjustPose3D.yaw) <= Tolerance[3] ) Vel[e_Task_Omega] = 0;
//        else                                                Vel[e_Task_Omega] = (float) (maxTaskSPD[e_Task_Omega] * Math.atan2(U_res[1], U_res[0]));
//
//
//        // Hysteresis curve for braking down quickly but speeding up slowly; limit the max. acceleration/deceleration; limit the max./min. speed
//        return new float[]{ mMotionUtil.Bound(mMotionUtil.Bound( Vel[e_Task_Vel], oldBaseTaskSPD[e_Task_Vel] - maxTaskAcc[e_Task_Vel] * cvSampleTime, oldBaseTaskSPD[e_Task_Vel] + maxTaskAcc[e_Task_Vel] * (cvSampleTime * 0.25f)), 0.000f, maxTaskSPD[e_Task_Vel]),    // Quick deceleration, slow acceleration
//                mMotionUtil.Bound(mMotionUtil.Bound( Vel[e_Task_Omega], oldBaseTaskSPD[e_Task_Omega] - maxTaskAcc[e_Task_Omega] * cvSampleTime, oldBaseTaskSPD[e_Task_Omega] + maxTaskAcc[e_Task_Omega] * cvSampleTime), -maxTaskSPD[e_Task_Omega], maxTaskSPD[e_Task_Omega]) };         // (Amax-(-Amax)) / 0.2147 (m) =  4.6577 (rad/s^2) and 0.025 is used to limit the response of the wheels
//
//    }

    private void recordCmdToFile() {
        /* Created by Justin for debug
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
    }

}
