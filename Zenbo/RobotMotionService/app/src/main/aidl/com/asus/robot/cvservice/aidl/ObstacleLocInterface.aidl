// ObstacleLocInterface.aidl
package com.asus.robot.cvservice.aidl;

interface ObstacleLocInterface {
    float[] requestObstacleLoc(int m_sizeMask, float m_prob, float m_dist_upper_bound, float m_dist_lower_bound, float m_limit_height);
}
