package com.asus.robot.motionservice.aidl;

// The methods are defined in AIDLClient and can be called by AIDLService.

interface ICallBack {
//    void showResult(int result);
//    void valueChanged(int value);
    void outSensorStatus(String StatusMsg);
}