// mAidlInterface.aidl
package com.asus.robot.motionservice.aidl;

// Declare any non-default types here with import statements
import com.asus.robot.motionservice.aidl.ResultCallback;
import com.asus.robot.motionservice.aidl.ICallBack;

interface MotionInterface {

    /**
     * Demonstrates some basic types declared in AIDLServer that you can use as parameters
     * and return values in AIDLClient.
     */
     void registerCallback(ICallBack cb);
     void unregisterCallback(ICallBack cb);

     //  String greet(String someone);
     //  String introduce(in Person person, in ResultCallback result);

     int Stop(in int motorNo, in float stopTime);
     int ctrlNeckJoint(in float yawAngle, in float yawTime, in float pitchAngle, in float pitchTime);
     int ctrlNeckVel(in float yawVel, in float pitchVel);   // VelYaw, VelPitch in rad/sec
     int remoteCtrlBase(in int dir);
     int relMoveTo(in float relX, in float relY, in float relTheta);
     int relMoveToPolar(in float relRho, in float relAlpha, in float relBeta);
     int goFromAToB(in float ixA, in float iyA, in float ithetaA, in float ixB, in float iyB, in float ithetaB);
     int directSend(in int CmdID, in int CmdSize, in byte[] CmdData);
     int trackUser(in float cvYawAgle, in float cvPitchAngle);
     int followUser(in float cvYawAngle, in float cvPitchAngle, in float cvRadius, in boolean PersonDetectFlag);
     int controlNeckSpecificAction(in int ItemNo);
     int controlBaseSpecificAction(in int ItemNo);
     int controlSpecificActionStop(in boolean CanStop);
     int TrajectoryPlanning(in int Num);
     int getParameters(in int CmdID, in int Type);
     int setParameters(in int CmdID, in float[] CmdData);
     int smoothInTask(in float PosY, in float PosZ, in float time);
     int dockingStart(in boolean DockingFlag);
     int BasePosCtrl(in float X, in float Y, in float Theta, in float Time);
     int setAvoidanceMode(in int AvoidanceMode);

     /**
      * The following interfaces are only used for internal test, not published.
      */
     String getVersionNO();
     int resetOdometry(in float X, in float Y, in float Theta);

     /**
      *  The following  interfaces are added by Benjamin Tsai
      */
     int remoteCtrlNeck(in int dir);
     int setBaseVelocity (in float velocityMax);
     int setMotorParameter(in int CmdID, in int MotorNo, in int Type, in float[] CmdData);

     /**
      * This function is created for inputing multi-segments at once. Note that in this case the obstacle-avoidance algorithm is disable.
      * cast 2D array as 1D vector in unit : (m, m, rad)
      */
     int MultiSegments(in float[] TargetPose1DArray);
     int setMotorVelocityBridge(in int MotorNo, in float[] CmdData);
     int setMotorAccelerationBridge(in int MotorNo, in float[] CmdData);
     int resetIMU();

     /**
      * Speed Level functions
      */
     int ctrlNeckJointSpeedLevel(in float yawAngleRadians, in float pitchAngleRadians, in int speedLevel);
     int BasePosCtrlSpeedLevel(in float x, in float y, in float thetaRadians, in int speedLevel);

     /** 
      * Can Action functions
      */
     int performPredefinedAction(in int ItemNo);    
     int adjustLoopPredefinedActionTempo(in float tempo); 

     /**
      * Charging Dock Operation functions
      */
     int performChargingDockOperation(in int Mode);

     /**
      * CV team request this function 
      */
     int absMoveTo(in float absX, in float absY, in float absTheta, in float Time);
 
     /** 
      * CV team request this function and it is only for ER DUT 
      */
     void enableAntiDropping(in byte DropIRNo, in boolean mode);

     /**
      * add reported done odometry data in relMoveToObstacleReturn function
      */
     int relMoveToObstacleReturn(in float relX, in float relY, in float relTheta, out float[] doneOdometryData);

     /**
      * where the starting pose (ixA, iyA, ithetaA) is located in SubmapA in SessionA, and the target pose (ixB, iyB, ithetaB) is located in SubmapB in SessionB.
      */
     int goFromAToBSubmap(in int SessionA, in int SubmapA, in float ixA, in float iyA, in float ithetaA, in int SessionB, in int SubmapB, in float ixB, in float iyB, in float ithetaB);

     /**
      *  Drive the robot to a given translational velocity (vx) and rotational speed (wz) within an interval (time)
      */ 
     int ctrlBaseVel(in float vx, in float wz, in float time);

     /**
      *  Without avoidance, drive the base toward a direction in speed control.
      */
     int remoteCtrlBaseWithoutAvoidance(in int dir);

     /**
      *  Without avoidance, drive the base with a relative distance/angle (x, y, theta) in Cartesian coordinate.
      */
     int relMoveToWithoutAvoidance(in float relX, in float relY, in float relTheta);

     /**
      *  Without avoidance, drive the base with a distance/angle/interval (x, y, theta, time) in Cartesian coordinate.
      */
     int BasePosCtrlWithoutAvoidance(in float X, in float Y, in float Theta, in float Time);

     /** 
      *  Without avoidance, drive the base with a distance/angle/speedLevel (x, y, theta, speedLevel) in Cartesian coordinate.
      */ 
     int BasePosCtrlSpeedLevelWithoutAvoidance(in float x, in float y, in float thetaRadians, in int speedLevel);

     /** 
      *  Without avoidance, drive the base with a relative distance/angle (x, y, theta) and report done odometry data in Cartesian coordinate.
      *  If return e_rtn.Pass, done odometry data is reported as 0.
      */
     int relMoveToObstacleReturnWithoutAvoidance(in float relX, in float relY, in float relTheta, out float[] doneOdometryData);

     /** 
      *  Without avoidance, drive the robot to a given translational velocity (vx) and rotational speed (wz) within an interval (time).
      */
     int ctrlBaseVelWithoutAvoidance(in float vx, in float wz, in float time);

     /**
      *  Return base wheel lock status. If return true, Base Wheel is locked and vice versa.
      */
     boolean getBaseWheelLockStatus();

     /**
      *  Setup absMoveTo API environment.
      *  true: Take the current coordinate as the reference coordinate for performing the motion based on this dummy coordinate 
      *  false: Set the dummy coordinate as (0, 0, 0)
      *  Set the current pose as the base coordinate: createDummyCoordinate(true).
      */
     int createDummyCoordinate(in boolean DummyCoordinate);

     /**
      *  Without avoidance, (absX, absY, absTheta) is the target pose with respect to the dummy coordinate created by createDummyCoordinate.
      *  If Time = 0, then the robot moves in relMoveTo mode; if time>0, the robot moves in basePosCtrl mode.
      *  Here AvoidMode is only used for the case of time>0, that is, basePosCtrl mode. 
      *  AvoidMode = 0, the obstacle avoidance is disable; AvoidMode = 1, the obstacle avoidance is activated.
      */
     int absMoveToWithoutAvoidance(in float absX, in float absY, in float absTheta, in float Time);

     int initFollowUser();
 
     /**
      * Move from current position (xA, yA, thetaA) to a target (xB, yB, thetaB) based on the path-finding algorithm.
      * @param SessionA the floor where start pose is
      * @param SubmapA the room where start pose is
      * @param ixA     current location of the robot in x-axis direction (m)
      * @param iyA     current location of the robot in y-axis direction (m)
      * @param ithetaA current heading direction of the robot (radian)
      * @param SessionB the floor where target pose is
      * @param SubmapB the room where target pose is
      * @param ixB     target position of the robot in x-axis direction (m)
      * @param iyB     target position of the robot in y-axis direction (m)
      * @param ithetaB target heading direction of the robot (radian)
      * @return path exist return true, else return false
      */   

     boolean checkPathExistence(in int SessionA, in int SubmapA, in float ixA, in float iyA, in float ithetaA, in int SessionB, in int SubmapB, in float ixB, in float iyB, in float ithetaB);
     int reloadSubmap();
 }

