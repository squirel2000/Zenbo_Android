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
// uint8_t StatusArr[12] = {0};  // refer to 84 (int size = 12;)
//using namespace asusbot;

jint Java_com_asus_control_MotionAPI_NativeReloadMapFile
        (JNIEnv *, jobject) {
/*
    // Load the file, SpecificAction.txt, in which the motions for pitch and yaw directions are pre-defined
    int result = loadSpecificAction( _Specific );
    LOGD("SpecificActionTable[0][2] = %d", SpecificActionTable[0][2]);
 */

/*  In case, the map is not generated, and it can be created or push to /sdcard/map.txt manually
    int m = 100;	// vertical size of the map
    int n = 100;	// horizontal size of the map
    writeTextToFile( _FilePath, m, n );
*/

    // Load the map, map.bmp, in which the map for the environment is declare
    //Table = readIn2dData(_FilePath);

    return e_rtnSuccess;
}

//jintArray Java_com_asus_control_MotionAPI_NativeGoFromAToB
//        (JNIEnv *env, jobject thiz, jintArray init, jintArray target) {
//
//// Check if the map (map.txt) is loaded or not
////    if (sizeof(Table) == 0) {
//    Table = readIn2dData(_FilePath);
////    }
//
//    // Initial pose (xA, yA, thetaA) and target pose (xB, yB, thetaB)
//    jint *initPose = (jint *) env->GetIntArrayElements(init, 0);
//    jint *targetPose = (jint *) env->GetIntArrayElements(target, 0);
//
////    LOGI("NativeGoFromAToB: A(%d, %d, %d) and B(%d, %d, %d)", initPose[0], initPose[1], initPose[2], targetPose[0], targetPose[1], targetPose[2]);
//    LOGI("NativeGoFromAToB: A(%d, %d) and B(%d, %d)", initPose[0], initPose[1], targetPose[0], targetPose[1]);
//    _ROUTE Route = pathFind(initPose, targetPose);
//    LOGI("NativeGoFromAToB: Finish");
//
//    /*
//    int TempPose[][3] = { {20, 20, 0}, {40, 0, 0}, {20, -20, 0}, {0, 0, 0},     // The grid width is 50 mm, so { {1.0, 1.0, 0}, {2.0, 0.0, 0} ...
//                          {40, 40, 0}, {80, 0, 0}, {40, -40, 0}, {0, 0, 0} };
//    Route.sizeSeg = 8;
//    for (int i = 0 ; i < Route.sizeSeg ; i++) {
//        Route.relPathPt[0][i] = TempPose[i][0];
//        Route.relPathPt[1][i] = TempPose[i][1];
//    }
//    */
//
//    jintArray gridPath = (env)->NewIntArray( Route.sizeSeg*2 );
//    int *Array = new int[ (Route.sizeSeg*2) ];
//    if (Route.sizeSeg != 0) {
//        for (int i = 0; i < Route.sizeSeg; i++ ) {
//            Array[2*i]   = Route.relPathPt[0][i] ;    // x-axis
//            Array[2*i+1] = Route.relPathPt[1][i] ;    // y-axis
//        }
//        (env)->SetIntArrayRegion(gridPath, 0, Route.sizeSeg*2, Array);
//        delete[] Array;
//
//        return gridPath;
//    } else
//        return NULL;
//
//}


jintArray Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGoFromAToB2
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
            _ROUTE Route = pathFind(initPose, targetPose);
            jintArray gridPath = (env)->NewIntArray(Route.sizeNewSeg * 3);
            int *Array = new int[(Route.sizeNewSeg * 3)];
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
                return gridPath;
            } else{
                return NULL;
            }
        }

    }
}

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
            _ROUTE Route = pathFind(initPose, targetPose);
            jintArray gridPath = (env)->NewIntArray(Route.sizeNewSeg * 3);
            int *Array = new int[(Route.sizeNewSeg * 3)];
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
                return gridPath;
            } else{
                return NULL;
            }
        }

    }
}

jintArray Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGetCorrectedDoorOrientation
        (JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {
       int row = env->GetArrayLength(table);
       jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
       int col = env->GetArrayLength(dim);
       int **localArray;
       localArray = new int*[row];
       std::vector <std::vector<int> > mArr;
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
           mArr.push_back(temp);
           env->DeleteLocalRef(oneDim);
       }
       Table = mArr;
       env->DeleteLocalRef(dim);

       /*
       for(int i = 0; i < row; i++){
               delete[] (*(localArray + i));
           }
       delete[] localArray;
       */
        // maybe check map here
        jint *initPose = (jint *) env->GetIntArrayElements(init, 0);
        jint *targetPose = (jint *) env->GetIntArrayElements(target, 0);
        jintArray result = (env)->NewIntArray(3);
        int *Dir = new int[(1 * 2)];
        Dir = getCorrectedDoorOrientation(initPose, targetPose);
        LOGI("Dir[0]: %d", Dir[0]);
        (env)->SetIntArrayRegion(result, 0, 1 * 2, Dir);
        return result;
}

jintArray Java_com_asus_robot_motionservice_control_AstarPathPlanning_NativeGoFromAToB3
        (JNIEnv *env, jobject thiz, jintArray init, jintArray target, jobjectArray table) {
    static int FailMap = -4452, ResetStartPoint = 123456789, ResetEndPoint = -123456789, StartPointOutOfMap = -135792468, EndPointOutOfMap = 135792468;
    // Check if the map (map.txt) is loaded or not
    //const char* _FilePath = env->GetStringUTFChars(FilePath, NULL);
    //Table = readIn2dData(_FilePath);
    int row = env->GetArrayLength(table);
    jintArray dim = (jintArray)env->GetObjectArrayElement(table, 0);
    int col = env->GetArrayLength(dim);
    int **localArray;
    localArray = new int*[row];
    std::vector <std::vector<int> > mArr;
    // allocate localArray using row
    for(int i = 0; i < row; i++){
        std::vector <int> temp;
        jintArray oneDim = (jintArray)env->GetObjectArrayElement(table, i);
        jint *element = env->GetIntArrayElements(oneDim, 0);
        //allocate localArray[i] using len2
        localArray[i] = new int[col];
        for(int j=0; j<col; j++) {
           localArray[i][j]= element[j];
           temp.push_back(localArray[i][j]);
        }
        mArr.push_back(temp);
        env->DeleteLocalRef(oneDim);
    }
    Table = mArr;
    env->DeleteLocalRef(dim);
    /*
    for(int i = 0; i < row; i++){
        delete[] (*(localArray + i));
    }
    delete[] localArray;
    */
    // Initial pose (xA, yA, thetaA) and target pose (xB, yB, thetaB)
    jint *initPose = (jint *) env->GetIntArrayElements(init, 0);
    jint *targetPose = (jint *) env->GetIntArrayElements(target, 0);
    _ROUTE Route = pathFind(initPose, targetPose);
    jintArray gridPath = (env)->NewIntArray(Route.sizeNewSeg * 3);
    int *Array = new int[(Route.sizeNewSeg * 3)];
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
        return gridPath;
    } else{
        return NULL;
    }
}

     /*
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
            _ROUTE Route = pathFind(initPose, targetPose);
            jintArray gridPath = (env)->NewIntArray(Route.sizeNewSeg * 3);
            int *Array = new int[(Route.sizeNewSeg * 3)];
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
                return gridPath;
            } else{
                return NULL;
            }
        }
    }
    */