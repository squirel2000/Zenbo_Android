// mAidlInterface.aidl
package com.asus.robot.motionservice.aidl;

// Declare any non-default types here with import statements
import com.asus.robot.motionservice.aidl.ResultCallback;
import com.asus.robot.motionservice.aidl.ICallBack;

interface MotionControl {
    /**
     * Demonstrates some basic types declared in AIDLServer that you can use as parameters
     * and return values in AIDLClient.
     */
     void registerCallback(ICallBack cb);
     void unregisterCallback(ICallBack cb);


    /**
     *  Basic functions, including remoteCtrlNeck and remoteCtrlBase
     */
    int Stop(in int motorNo, in float stopTime);
    int remoteCtrlNeck(in int dir);
    int remoteCtrlBase(in int dir, in int AvoidMode);
    int ctrlNeckVel(in float yawVel, in float pitchVel);        // VelYaw, VelPitch in rad/sec
    int ctrlBaseVel(in float vx, in float wz, in float time, in int AvoidMode);   //


    /**
      * Moderate functions,
      * Neck joint/task space; Base task space
      */
    int ctrlNeckJoint(in float yawAngle, in float yawTime, in float pitchAngle, in float pitchTime);
    int smoothInTask(in float PosY, in float PosZ, in float time);
    int relMoveTo(in float relX, in float relY, in float relTheta, in float time, in int AvoidMode);
    int relMoveToPolar(in float relRho, in float relAlpha, in float relBeta);
    int createDummyCoordinate(in boolean DummyCoordinate);
    int absMoveTo(in float absX, in float absY, in float absTheta, in float Time, in int absAvoidMode);
    int goFromAToB(in float ixA, in float iyA, in float ithetaA, in float ixB, in float iyB, in float ithetaB);
    int goFromAToBSubmap(in int SessionA, in int SubmapA, in float ixA, in float iyA, in float ithetaA, in int SessionB, in int SubmapB, in float ixB, in float iyB, in float ithetaB, in boolean execute);
    // This function is created for inputing multi-segments at once. Note that in this case the obstacle-avoidance algorithm is disable. cast 2D array as 1D vector in unit : (m, m, rad)
    int TrajectoryPlanning(in int Num);
    int MultiSegments(in float[] TargetPose1DArray);


    /**
      * Advance functions, in which these funcitons integrate both the neck and base movement at the same time
      */
    int trackUser(in float cvYawAgle, in float cvPitchAngle);
    int initFollowUser();
    // int followUser(in float cvYawAngle, in float cvPitchAngle, in float cvRadius);
    int followUser(in float cvYawAngle, in float cvPitchAngle, in float cvRadius, in boolean PersonDetectFlag);
    int adjustTempo(in float tempo);
    int controlSpecificAction(in int ItemNo, in boolean chargingStatus);
    int controlSpecificActionStop(in boolean CanStop);
    int goBackAwayStation(in int Mode);


    /**
     *   Parameter setting or key-in commands w/o defined APIs
     */
    int directSend(in int CmdID, in int CmdSize, in byte[] CmdData);
    int getParameters(in int CmdID, in int Type);
    int setParameters(in int CmdID, in float[] CmdData);
    int setBaseVelocity (in float velocityMax);
    int setMotorParameter(in int CmdID, in int MotorNo, in int Type, in float[] CmdData);
    int setAvoidanceMode(in int AvoidanceMode);
    int resetOdometry(in float X, in float Y, in float Theta);
    int setMotorVelocityBridge(in int MotorNo, in float[] CmdData);
    int setMotorAccelerationBridge(in int MotorNo, in float[] CmdData);
    int setTaskSpaceVel(in float Vel, in float Omega, in float Time);
    String getVersionNO();
    int setBaseTurningCoeff(in float cvSF, in float cvSFL, in float cvSFR, in float cvSL, in float cvSR);
    boolean enableDataScienceService(in boolean EnableSwitch);
    boolean checkPathExistence(in int SessionA, in int SubmapA, in float ixA, in float iyA, in float ithetaA, in int SessionB, in int SubmapB, in float ixB, in float iyB, in float ithetaB);
    int reloadSubmap();
    void setDockingRetryTime(in int retryTimes);
    int resetIMU();
 }
