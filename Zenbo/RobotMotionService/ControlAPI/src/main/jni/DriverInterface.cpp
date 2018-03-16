// Created by gaujei on 2015/9/8.
/*
* an interface connect to cpp and java layer
*/
#include <string.h>
#include <jni.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include "DriverInterface.h"
#include <com_asus_robot_motionservice_control_AstarPathPlanning.h>
#include <com_asus_robot_motionservice_control_MotionAPI.h>
#include "include/DebugMessage.h"
#include <vector>
#include "include/Enum.h"
#include "include/Utilities.h"
#include "include/PathFinding.h"
#define LOG_TAG  "DriverInterface.cpp"

using namespace std;

jint Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGetCorrectedDoorOrientation
(JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {

    int result = 0;
    int width = env->GetArrayLength(table);
    jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
    int height = env->GetArrayLength(dim);
    int** map = NEW2D(width, height, int);
    // fill data into map
    for(int i = 0; i < width; i++) {
        jintArray oneDim = (jintArray)env->GetObjectArrayElement(table, i);
        jint* element = env->GetIntArrayElements(oneDim, 0);
        for(int j = 0; j < height; j++) {
            map[i][j]= element[j];
        }
        env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);    // env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);
        env->DeleteLocalRef(oneDim);
    }
    env->DeleteLocalRef(dim);
    jint* initPose = env->GetIntArrayElements(init, 0);
    jint* targetPose = env->GetIntArrayElements(target, 0);
    MotionPathPlan mMotionPathPlan(map, height, width);
    int result_Astar = mMotionPathPlan.Astar(initPose, targetPose);
    LOGI("Astar result: %d", result_Astar);
    if(result_Astar == 1){
        result = mMotionPathPlan.getCorrectedDoorOrientation(mMotionPathPlan.relPathPt);
    }
    LOGI("getCorrectedDoorOrientation result: %d", result);
    // release memory
    env->ReleaseIntArrayElements(init, initPose, JNI_ABORT);
    env->ReleaseIntArrayElements(target, targetPose, JNI_ABORT);
    mMotionPathPlan.release();
    delete[] map;

    return result;
}

jintArray Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGoFromAToB3
(JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {
    int width = env->GetArrayLength(table);
    jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
    int height = env->GetArrayLength(dim);
    int** map = NEW2D(width, height, int);
    // fill data into map
    for(int i = 0; i < width; i++) {
        jintArray oneDim = (jintArray)env->GetObjectArrayElement(table, i);
        jint* element = env->GetIntArrayElements(oneDim, 0);
        for(int j = 0; j < height; j++) {
            map[i][j]= element[j];
        }
        env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);    // env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);
        env->DeleteLocalRef(oneDim);
    }
    env->DeleteLocalRef(dim);
    jint* initPose = env->GetIntArrayElements(init, 0);
    jint* targetPose = env->GetIntArrayElements(target, 0);
    MotionPathPlan mMotionPathPlan(map, height, width);
    int result = mMotionPathPlan.Astar(initPose, targetPose);
    if(result == 1) {
        mMotionPathPlan.getShortcut(mMotionPathPlan.relPathPt);
        mMotionPathPlan.addWaypointForCorridor(mMotionPathPlan.relPathPt);
        // assign relPathPt into Array except start point
        int size = mMotionPathPlan.getRouteSize() - 1;
        jintArray gridPath = (env)->NewIntArray(size * 3);
        int *Array = new int[size * 3];
        for (int i = 0; i < size; i++) {
            Array[3 * i] = mMotionPathPlan.relPathPt[iX][i + 1];    // x-axis
            Array[3 * i + 1] = mMotionPathPlan.relPathPt[iY][i + 1];    // y-axis
            Array[3 * i + 2] = mMotionPathPlan.relPathPt[iMode][i + 1];
        }
        (env)->SetIntArrayRegion(gridPath, 0, size * 3, Array);
        // release memory
        env->ReleaseIntArrayElements(init, initPose, JNI_ABORT);
        env->ReleaseIntArrayElements(target, targetPose, JNI_ABORT);
        mMotionPathPlan.release();
        delete[] map;
        delete[] Array;

        return gridPath;
    } else{
        LOGI("An empty route generated!");
        env->ReleaseIntArrayElements(init, initPose, JNI_ABORT);
        env->ReleaseIntArrayElements(target, targetPose, JNI_ABORT);
        mMotionPathPlan.release();
        delete[] map;

        return NULL;
    }
}