//
// Created by gaujei on 2015/9/8.
//
#include <string.h>
#include <jni.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include "DriverInterface.h"
#include <com_asus_robot_motionservice_control_AstarPathPlanning.h>
#include <com_asus_robot_motionservice_control_MotionAPI.h>
#include "include/DebugMessage.h"

#define LOG_TAG  "DriverInterface.cpp"

#include <vector>
#include "include/Initialization.h"
#include "include/PathFinding.h"
#include "include/EnumDefine.h"

std::vector <std::vector<int> > Table;

jintArray Java_com_asus_robot_motionservice_control_MotionAPI_NativeGoFromAToB
        (JNIEnv *env, jobject thiz, jintArray init, jintArray target, jstring FilePath) {
    static int FailMap = -4452, ResetStartPoint = 123456789, ResetEndPoint = -123456789, StartPointOutOfMap = -135792468, EndPointOutOfMap = 135792468;
// Check if the map (map.txt) is loaded or not
    const char* _FilePath = env->GetStringUTFChars(FilePath, NULL);
    Table = readIn2dData(_FilePath);
    if (sizeof(Table) != 0) {
        if(Table[0][0] == FailMap){
            jintArray gridPath = (env)->NewIntArray(1 * 3);
            int *Array = new int[(1 * 3)];
            Array[0] = FailMap;    // x-axis
            Array[1] = -FailMap;    // y-axis
            (env)->SetIntArrayRegion(gridPath, 0, 1 * 3, Array);
            delete[] Array;
            return gridPath;
        }else{
            // Initial pose (xA, yA, thetaA) and target pose (xB, yB, thetaB)
            jint *initPose = (jint *) env->GetIntArrayElements(init, 0);
            jint *targetPose = (jint *) env->GetIntArrayElements(target, 0);
            _ROUTE Route = pathFind2(initPose, targetPose);
            jintArray gridPath = (env)->NewIntArray(Route.sizeNewSeg * 3);
            if (Route.sizeNewSeg > 0) {
                if (Route.sizeNewSeg == 256) {
                    jintArray gridPath = (env)->NewIntArray(1 * 3);
                    int *Array = new int[(1 * 3)];
                    Array[0] = ResetStartPoint;    // x-axis
                    Array[1] = -ResetStartPoint;    // y-axis
                    (env)->SetIntArrayRegion(gridPath, 0, 1 * 3, Array);
                    delete[] Array;
                    return gridPath;
                }else if(Route.sizeNewSeg == 257){
                    jintArray gridPath = (env)->NewIntArray(1 * 3);
                    int *Array = new int[(1 * 3)];
                    Array[0] = EndPointOutOfMap;    // x-axis
                    Array[1] = -EndPointOutOfMap;    // y-axis
                    (env)->SetIntArrayRegion(gridPath, 0, 1 * 3, Array);
                    delete[] Array;
                    return gridPath;
                }else if(Route.sizeNewSeg == 258){
                    jintArray gridPath = (env)->NewIntArray(1 * 3);
                    int *Array = new int[(1 * 3)];
                    Array[0] = ResetEndPoint;    // x-axis
                    Array[1] = -ResetEndPoint;    // y-axis
                    (env)->SetIntArrayRegion(gridPath, 0, 1 * 3, Array);
                    delete[] Array;
                    return gridPath;
                }else if(Route.sizeNewSeg == 259){
                    jintArray gridPath = (env)->NewIntArray(1 * 3);
                    int *Array = new int[(1 * 3)];
                    Array[0] = StartPointOutOfMap;    // x-axis
                    Array[1] = -StartPointOutOfMap;    // y-axis
                    (env)->SetIntArrayRegion(gridPath, 0, 1 * 3, Array);
                    delete[] Array;
                    return gridPath;
                }
                int *Array = new int[(Route.sizeNewSeg * 3)];
                for (int i = 0; i < Route.sizeNewSeg; i++) {
                    Array[3 * i] = Route.shortCut[0][i + 1];    // x-axis
                    Array[3 * i + 1] = Route.shortCut[1][i + 1];    // y-axis
                    Array[3 * i + 2] = Route.shortCut[2][i + 1];
                }
                (env)->SetIntArrayRegion(gridPath, 0, Route.sizeNewSeg * 3, Array);
                delete[] Array;
                LOGI("NativeGoFromAToB: A(%d, %d) and B(%d, %d)", initPose[0], initPose[1], targetPose[0],
                     targetPose[1]);
                LOGI("NativeGoFromAToB: Finish");
                // release memory
                env->ReleaseIntArrayElements(init, initPose, 0);
                env->ReleaseIntArrayElements(target, targetPose, 0);
                return gridPath;
            } else{
                return NULL;
            }
        }
    }
}

jint Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGetCorrectedDoorOrientation
        (JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {
        int row = env->GetArrayLength(table);
        LOGI("DriverInterface: table row: %d", row);
        jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
        int col = env->GetArrayLength(dim);
        LOGI("DriverInterface: table col: %d", col);
        int **localArray;
        localArray = new int*[row];
        // std::vector <int> temp;

        //std::vector <std::vector<int> > mArr;
        // allocate localArray using row
        for(int i = 0; i < row; i++){
           std::vector <int> temp;
           jintArray oneDim = (jintArray)env->GetObjectArrayElement(table, i);
           jint *element = env->GetIntArrayElements(oneDim, 0);
           //allocate localArray[i] using len2
           localArray[i] = new int[col];
           for(int j=0; j<col; ++j) {
              localArray[i][j]= element[j];
              temp.push_back(localArray[i][j]);
           }
           Table.push_back(temp);
           std::vector<int>().swap(temp);
           env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);    // env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);
           env->DeleteLocalRef(oneDim);
        }
        env->DeleteLocalRef(dim);

        jint *initPose = (jint *) env->GetIntArrayElements(init, 0);
        jint *targetPose = (jint *) env->GetIntArrayElements(target, 0);
        int result = 0;
        result = getCorrectedDoorOrientation(initPose, targetPose);
        LOGI("getCorrectedDoorOrientation result: %d", result);
        //(env)->SetIntArrayRegion(result, 0, 1 * 2, Dir);
        // release memory
        env->ReleaseIntArrayElements(init, initPose, 0);
        env->ReleaseIntArrayElements(target, targetPose, 0);
        for(int i = 0; i < row; i++){
           if(localArray[i] != NULL) delete[] localArray[i];
        }
        delete[] localArray;
        localArray = NULL;
        return result;
}

jintArray Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGoFromAToB3
        (JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {
    // Check if the map (map.txt) is loaded or not
    //const char* _FilePath = env->GetStringUTFChars(FilePath, NULL);
    //Table = readIn2dData(_FilePath);
    int row = env->GetArrayLength(table);
    jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
    int col = env->GetArrayLength(dim);
    int **localArray;
    localArray = new int*[row];

    //std::vector <std::vector<int> > mArr;
    // allocate localArray using row
    for(int i = 0; i < row; i++){
        std::vector <int> temp;
        jintArray oneDim = (jintArray)env->GetObjectArrayElement(table, i);
        jint *element = env->GetIntArrayElements(oneDim, 0);
        //allocate localArray[i] using len2
        localArray[i] = new int[col];
        for(int j = 0; j < col; j++) {
           localArray[i][j]= element[j];
           temp.push_back(localArray[i][j]);
        }
        Table.push_back(temp);
        std::vector<int>().swap(temp);
        env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);    // env->ReleaseIntArrayElements(oneDim, element, JNI_ABORT);
        env->DeleteLocalRef(oneDim);
    }
    //Table = mArr;
    env->DeleteLocalRef(dim);
    // release memory
    for(int i = 0; i < row; i++){
       if(localArray[i] != NULL) delete[] localArray[i];
    }
    delete[] localArray;
    localArray = NULL;

    // Initial pose (xA, yA, thetaA) and target pose (xB, yB, thetaB)
    jint *initPose = (jint *) env->GetIntArrayElements(init, 0);
    jint *targetPose = (jint *) env->GetIntArrayElements(target, 0);
    _ROUTE Route = pathFind(initPose, targetPose);
    int c = sizeof(Route);
    LOGI("Route.TmpSize: %d, %d", Route.TmpSize, c);
    if(Route.sizeNewSeg > 0){
        jintArray gridPath = (env)->NewIntArray(Route.sizeNewSeg * 3);
        int *Array = new int[((Route.sizeNewSeg-1) * 3)];
            for (int i = 0; i < Route.sizeNewSeg; i++) {
                 Array[3 * i] = Route.shortCut[0][i + 1];    // x-axis
                 Array[3 * i + 1] = Route.shortCut[1][i + 1];    // y-axis
                 Array[3 * i + 2] = Route.shortCut[2][i + 1];
             //LOGI("Tmp(%d, %d, %d)", Route.Tmp[0][i], Route.Tmp[1][i], Route.Tmp[2][i]);
             }
             (env)->SetIntArrayRegion(gridPath, 0, Route.sizeNewSeg * 3, Array);
        LOGI("NativeGoFromAToB: A(%d, %d) and B(%d, %d)", initPose[0], initPose[1], targetPose[0],
                          targetPose[1]);
        LOGI("NativeGoFromAToB: Finish");
         // release memory
         env->ReleaseIntArrayElements(init, initPose, 0);
         env->ReleaseIntArrayElements(target, targetPose, 0);
         delete[] Array;
         return gridPath;
    }else{
        return NULL;
    }
}