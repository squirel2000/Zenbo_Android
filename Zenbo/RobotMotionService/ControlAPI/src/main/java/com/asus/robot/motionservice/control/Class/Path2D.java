package com.asus.robot.motionservice.control.Class;

/**
 * Created by Asus on 2016/10/2.
 */

public class Path2D {

    public Pose2D Pose = new Pose2D();
    public float x;
    public float y;
    public float theta;
    public float Mode;  // Avoid Mode
    public int sessionID;
    public int submapID;

    public Path2D() {
    }

    public Path2D(float x, float y, float theta, float Mode, int sessionID, int submapID) {
        this.Pose.x = x;
        this.Pose.y = y;
        this.Pose.theta = theta;
        this.x = x;
        this.y = y;
        this.theta = theta;
        this.Mode = Mode;
        this.sessionID = sessionID;
        this.submapID = submapID;
    }

    public Path2D(Pose2D Pose, float Mode, int sessionID, int submapID) {
        this.Pose = Pose;
        this.x = Pose.x;
        this.y = Pose.y;
        this.theta = Pose.theta;
        this.Mode = Mode;
        this.sessionID = sessionID;
        this.submapID = submapID;
    }

    public void setPath2D(float x, float y, float theta, float Mode, int sessionID, int submapID) {
        this.Pose.x = x;
        this.Pose.y = y;
        this.Pose.theta = theta;
        this.x = x;
        this.y = y;
        this.theta = theta;
        this.Mode = Mode;
        this.sessionID = sessionID;
        this.submapID = submapID;
    }

    public void setPath2D(Pose2D Pose, float Mode, int sessionID, int submapID) {
        this.Pose = Pose;
        this.x = Pose.x;
        this.y = Pose.y;
        this.theta = Pose.theta;
        this.Mode = Mode;
        this.sessionID = sessionID;
        this.submapID = submapID;
    }

}
