package com.asus.robot.motionservice.control.Class;

/**
 * Created by TingYing_Wu on 2016/9/29.
 */

public class Pose2D {
    public float x;
    public float y;
    public float theta;

    public Pose2D() {
        this.x = 0;
        this.y = 0;
        this.theta = 0;
    }

    public Pose2D(float x, float y, float theta) {
        this.x = x;
        this.y = y;
        this.theta = theta;
    }

    public void setPose2D(float x, float y, float theta) {
        this.x = x;
        this.y = y;
        this.theta = theta;
    }


    /**
     *
     * @param Pose
     * @param Distance
     * @param dir = 1 : toward outside ;  -1 toward inside
     * @return
     */
    public void shiftDoor(Pose2D Pose, float Distance, float dir) {
        this.x = (float) (Pose.x + Distance*Math.cos(Pose.theta));
        this.y = (float) (float) (Pose.y + Distance*Math.sin(Pose.theta));
        if (dir>=0)
            this.theta = Pose.theta;
        else    // (dir<0)
            this.theta = (float) (Pose.theta-Math.PI);  // Reverse the direction
    }


    public static Pose2D add(Pose2D a, Pose2D b) {
        return new Pose2D(a.x + b.x, a.y + b.y, a.theta + b.theta);
    }

    public static Pose2D sub(Pose2D a, Pose2D b) {
        return new Pose2D(a.x - b.x, a.y - b.y, a.theta - b.theta);
    }
}
