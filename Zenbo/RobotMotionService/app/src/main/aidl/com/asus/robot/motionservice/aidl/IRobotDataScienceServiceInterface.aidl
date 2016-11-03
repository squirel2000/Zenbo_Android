package com.asus.robot.motionservice.aidl;

import com.asus.robot.motionservice.aidl.IRobotDataScienceServiceCallBack;

interface IRobotDataScienceServiceInterface {

    /**
     * datascience aidl registerCallback and unregisterCallback functions 
     * 
     */
     void registerCallback(IRobotDataScienceServiceCallBack robotDataScienceServiceCallBack);
     void unregisterCallback(IRobotDataScienceServiceCallBack robotDataScienceServiceCallBack);
     
    /**
     * datascience aidl main function
     */
     int main(in String args);

 }
