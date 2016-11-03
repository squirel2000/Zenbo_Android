package com.asus.robot.motionservice.aidl;

// The methods are defined in data-science aidl-clients and can be called by the aidl-service.

interface IRobotDataScienceServiceCallBack {

      void reportDetectionStatus(int detectionStatus);

}
