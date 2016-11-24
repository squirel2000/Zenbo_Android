package com.asus.robot.motionservice.control;

import com.asus.robot.motionservice.control.Constant.e_Sensor;

import static com.asus.robot.motionservice.control.MotionAPI.Amax;
import static com.asus.robot.motionservice.control.MotionUtil.Bound;

/**
 * Created by TingYing_Wu on 2016/11/21.
 */

public class TrackFollowUser {
    private final String TAG = "TrackFollowUser";

    private static float minVelPitch_followUser = 5, maxVelPitch_followUser = 45;  // unit : deg/s
    private static float[] GainOfTrackFollowUser = {0.5f, 0.25f, 0.3f, 0.5f};   // Yaw, Pitch, translational/rotational velocities
    private static float[] ToleranceOfTrackFollowUser = {(float) Math.toRadians(2), (float) Math.toRadians(2), 0.05f, (float) Math.toRadians(3)};  // cvYaw, cvPitch, cvRadius, cvYaw

    // public final static int Sonar_FL = 14, Sonar_FC = 15, Sonar_FR = 16, Sonar_Left = 17, Sonar_Right = 18;
    private final static float[] UpperBound = {0.50f, 0.50f, 0.50f, 0.25f, 0.25f};
    private final static float[] LowerBound = {0.35f, 0.35f, 0.35f, 0.15f, 0.15f};
    private final static float[] VectorAngle = {0.34906585f, 0, -0.34906585f, 1.3962634f,  -1.3962634f};   // Heading directions of sonars (20, 0, -20, 80, -80) deg = (0.3491, 0, -0.3491, 1.3962634, -1.3962634) rad

    private float[] SensorData;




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
