package com.asus.robot.motionservice.control.Class;

/**
 * Created by TingYing_Wu on 2016/11/25.
 */

public class RobotStatus {
    RobotSpec mRobotSpec = new RobotSpec();

    // Neck joint positions and speeds
    private float[] NeckJointPose = {0, 0};      // Yaw and pitch joint angles in rad
    private float[] NeckJointSPD = {0, 0};      // Yaw and pitch joint speeds in rad/s

    // Base joint/task speeds
    private float[] BaseTaskSPD = {0, 0};        // Setting speeds for linear and rotational velocity in (m/s) and (rad/s)
    private float[] BaseJointSPD = {0, 0};       // Setting speeds for the left and right wheels in (m/s)



    public void setBaseTaskSPD(float[] mBaseTaskSPD) {
        this.BaseTaskSPD = mBaseTaskSPD;
        this.BaseJointSPD = convertBase_Task2Joint(mBaseTaskSPD);
    }
    public float[] getBaseTaskSPD() {
        return this.BaseTaskSPD;
    }


    public void setBaseJointSPD(float[] mBaseJointSPD) {
        this.BaseJointSPD = mBaseJointSPD;
        this.BaseTaskSPD = convertBase_Joint2Task(mBaseJointSPD);
    }
    public float[] getBaseJointSPD() {
        return this.BaseJointSPD;
    }


    public void setNeckJointPose(float[] NeckJointPose) {
        this.NeckJointPose = NeckJointPose;
    }
    public float[] getNeckJointPose() {
        return NeckJointPose;
    }


    public void setNeckJointSPD(float[] NeckJointSPD) {
        this.NeckJointSPD = NeckJointSPD;
    }
    public float[] getNeckJointSPD() {
        return NeckJointSPD;
    }



    // Private
    public float[] convertBase_Task2Joint(float[] mBaseTaskSPD) {
        return new float[] { mBaseTaskSPD[0] - RobotSpec.WHEELBASEBy2_m * mBaseTaskSPD[1],
                             mBaseTaskSPD[0] + RobotSpec.WHEELBASEBy2_m * mBaseTaskSPD[1] };
    }

    public float[] convertBase_Joint2Task(float[] mBaseJointSPD) {
        return new float[] { (mBaseJointSPD[0] + mBaseJointSPD[1])*0.5f,
                             (mBaseJointSPD[1] - mBaseJointSPD[0])/mRobotSpec.WHEELBASE_m };
    }
}
