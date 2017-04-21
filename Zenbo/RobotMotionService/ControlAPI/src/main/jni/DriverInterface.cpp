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
#include "include/PathFinding.h"
#define X_index 0
#define Y_index 1
#define Mode_index 2
#define NEW2D(H, W, TYPE) (TYPE **)new2d(H, W, sizeof(TYPE))
#define LOG_TAG  "DriverInterface.cpp"

using namespace std;

jint Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGetCorrectedDoorOrientation
(JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {

    int result = 0;
    int width = env->GetArrayLength(table);
    LOGI("table width: %d", width);
    jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
    int height = env->GetArrayLength(dim);
    LOGI("table height: %d", height);
    LOGI("allocate map start!");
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
    LOGI("allocate localArray end!");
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
    LOGI("table width: %d", width);
    jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
    int height = env->GetArrayLength(dim);
    LOGI("table height: %d", height);
    LOGI("allocate map start!");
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
    LOGI("allocate localArray end!");
    jint* initPose = env->GetIntArrayElements(init, 0);
    jint* targetPose = env->GetIntArrayElements(target, 0);
    MotionPathPlan mMotionPathPlan(map, height, width);
    int result = mMotionPathPlan.Astar(initPose, targetPose);
    if(result == 1) {
        mMotionPathPlan.getShortcut(mMotionPathPlan.relPathPt);
        mMotionPathPlan.addWaypointForCorridor(mMotionPathPlan.relPathPt);
        // assign relPathPt into Array except start point
        int size = mMotionPathPlan.size_RelPathPt - 1;
        jintArray gridPath = (env)->NewIntArray(size * 3);
        int *Array = new int[size * 3];
        for (int i = 0; i < size; i++) {
            Array[3 * i] = mMotionPathPlan.relPathPt[X_index][i + 1];    // x-axis
            Array[3 * i + 1] = mMotionPathPlan.relPathPt[Y_index][i + 1];    // y-axis
            Array[3 * i + 2] = mMotionPathPlan.relPathPt[Mode_index][i + 1];
        }
        (env)->SetIntArrayRegion(gridPath, 0, size * 3, Array);
        LOGI("NativeGoFromAToB: A(%d, %d) and B(%d, %d)", initPose[0], initPose[1], targetPose[0],
             targetPose[1]);
        LOGI("NativeGoFromAToB: Finish");
        // release memory
        env->ReleaseIntArrayElements(init, initPose, JNI_ABORT);
        env->ReleaseIntArrayElements(target, targetPose, JNI_ABORT);
        mMotionPathPlan.release();
        delete[] map;
        delete[] Array;

        return gridPath;
    } else{
        LOGI("An empty route generated!");
        mMotionPathPlan.release();
        delete[] map;

        return NULL;
    }
}