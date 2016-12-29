package com.asus.robot.motionservice.control.Class;

/**
 * The class is mainly created for the tracking-user and following-user applications.
 * Created by tingying_wu on 2016/12/23.
 */

public class UserPose3D {
    public float x, y, z, theta;


    public UserPose3D() {
        this.x = 0;
        this.y = 0;
        this.z = 0;
        this.theta = 0;
    }

    public UserPose3D(float x, float y, float z, float theta) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.theta = theta;
    }

    public void setUserPose3D(float x, float y, float z, float theta) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.theta = theta;
    }

}
