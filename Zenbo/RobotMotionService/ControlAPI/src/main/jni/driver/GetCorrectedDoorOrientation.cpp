//
// Created by Justin_Liang on 2016/10/17.
//
#include <iostream>
#include <string.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <iomanip>
#include <queue>
#define _USE_MATH_DEFINES
#include <math.h>
#include <fstream>
#include <sstream>
#include <memory.h>
#include "include/PathFinding.h"
#include "include/Initialization.h"
#include "include/DebugMessage.h"
#include "include/bitmap_image.hpp"
#include "DriverInterface.h"
#define LOG_TAG  "ASUS_Door_Orientation"
//#define dir 8	// number of possible directions to go at any position
extern std::vector< std::vector<int> > map;
extern _ROUTE Route;

// to adjust door orientation to fit algorithm in java layer
int getCorrectedDoorOrientation(int initPose[], int targetPose[]) {
    int xStart = initPose[0], yStart = initPose[1];
    int xFinish = targetPose[0], yFinish = targetPose[1];
    float thetaStart = (float)initPose[2]/1000, thetaFinish = (float)targetPose[2]/1000;
    int result = 0;
    int m = map.size();			// vertical size of the map (y-axis) row number
    int n = map[0].size();		// horizontal size of the map (x-axis) column number
    LOGI("m: %d, n: %d", m,n);
    // calculate A*
    AstarPathFinding(xStart, yStart, xFinish, yFinish);
    LOGI("Route.sizeSeg: %d", Route.sizeSeg);
    // calculate targetPose.theta
    // Route.sizeSeg-2: the last second pose, the last pose is xFinish and yFinish
    int delta_x_target = xFinish - (Route.relPathPt[0][Route.sizeSeg - 2] + xStart);
    int delta_y_target = yFinish - (Route.relPathPt[1][Route.sizeSeg - 2] + yStart);
    float angle_target = atan2(delta_y_target, delta_x_target);
    //if(thetaFinish < 0) thetaFinish = thetaFinish + 2*M_PI;
    LOGI("angle_target: %3.3f, thetaFinish: %3.3f", angle_target, (float)thetaFinish);
    LOGI("abs(angle_target - thetaFinish): %3.3f", (float)(fabs(angle_target - thetaFinish)));
    // there are three cases about line, vertical, horizontal, and normal line, if the condition fit following cases, it should use last third pose and calculate again
    // thetaFinish is float type and cos(thetaFinish) does not equal 0 or 1 accurately
    if (cos(thetaFinish) == 0) {
        if(delta_y_target == 0) {
            delta_x_target = xFinish - (Route.relPathPt[0][Route.sizeSeg - 3] + xStart);
            delta_y_target = yFinish - (Route.relPathPt[1][Route.sizeSeg - 3] + yStart);
        }
    } else if(cos(thetaFinish) == 1 || cos(thetaFinish) == -1) {
        if(delta_x_target == 0) {
            delta_x_target = xFinish - (Route.relPathPt[0][Route.sizeSeg - 3] + xStart);
            delta_y_target = yFinish - (Route.relPathPt[1][Route.sizeSeg - 3] + yStart);
        }
    } else if(fabs(angle_target - thetaFinish) >= 1.1*M_PI_2) {
        delta_x_target = xFinish - (Route.relPathPt[0][Route.sizeSeg - 3] + xStart);
        delta_y_target = yFinish - (Route.relPathPt[1][Route.sizeSeg - 3] + yStart);
    }
    angle_target = atan2(delta_y_target, delta_x_target);
    LOGI("x: %d, y: %d, angle_target: %3.3f", delta_x_target, delta_y_target,angle_target);
    if(fabs(angle_target - thetaFinish) < M_PI_2) result = 1;
    else result = -1;
    return result;
}
