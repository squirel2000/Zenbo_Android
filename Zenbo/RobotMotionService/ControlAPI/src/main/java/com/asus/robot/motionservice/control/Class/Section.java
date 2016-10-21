package com.asus.robot.motionservice.control.Class;

/**
 * Created by TingYing_Wu on 2016/9/29.
 */

public class Section {
    public SessionID session;
    public SubmapID submap;
    public Pose2D start;
    public Pose2D target;

    public Section() {
    }

    public Section(SessionID session, SubmapID submap, Pose2D start, Pose2D target) {
        this.session = session;
        this.submap = submap;
        this.start = start;
        this.target = target;
    }
}
