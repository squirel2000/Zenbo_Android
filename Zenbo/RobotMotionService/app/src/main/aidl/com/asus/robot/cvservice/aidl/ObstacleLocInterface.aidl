// ObstacleLocInterface.aidl
package com.asus.robot.cvservice.aidl;

interface ObstacleLocInterface {
    float[] requestObstacleLoc(float neckYaw, float neckPitch);
}
