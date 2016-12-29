package com.asus.robot.motionservice.control.Class;

/**
 * Created by tingying_wu on 2016/12/25.
 */

public class cvPose3D {
    public float yaw, pitch, rho;

    public cvPose3D() {
        this.yaw = 0;
        this.pitch = 0;
        this.rho = 0;
    }

    public cvPose3D(float yaw, float pitch, float rho) {
        this.yaw = yaw;
        this.pitch = pitch;
        this.rho = rho;
    }

    public void setcvPose3D(float yaw, float pitch, float rho) {
        this.yaw = yaw;
        this.pitch = pitch;
        this.rho = rho;
    }

    public void setcvPose3D(cvPose3D cvPose3D) {
        this.yaw = cvPose3D.yaw;
        this.pitch = cvPose3D.pitch;
        this.rho = cvPose3D.rho;
    }


}
