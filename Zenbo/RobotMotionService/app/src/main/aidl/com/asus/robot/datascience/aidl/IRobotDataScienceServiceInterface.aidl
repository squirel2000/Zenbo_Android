package com.asus.robot.datascience.aidl;

import com.asus.robot.datascience.aidl.IRobotDataScienceServiceCallBack;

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
