//
// Created by Justin_Liang on 2017/6/5.
//

#ifndef ROBOTMOTIONSERVICE_UTILITIES_H
#define ROBOTMOTIONSERVICE_UTILITIES_H
#define _USE_MATH_DEFINES
#include <math.h>
#define NEW2D(H, W, TYPE) (TYPE **)new2d(H, W, sizeof(TYPE))
#define Sign(x)  ((x>=0)?((x>0)?1:0):-1)
using namespace std;

void* new2d(int height, int width, int data_type);
float normalAngle(float angle);
#endif //ROBOTMOTIONSERVICE_UTILITIES_H
