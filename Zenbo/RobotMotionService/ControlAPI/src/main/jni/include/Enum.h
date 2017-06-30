//
// Created by Justin_Liang on 2017/6/5.
//

#ifndef ROBOTMOTIONSERVICE_ENUM_H
#define ROBOTMOTIONSERVICE_ENUM_H
using namespace std;

typedef enum{
	iX = 0,
	iY,
	iMode
}_DIMENSION;

typedef enum{
	DIR_RIGHT = 0,
	DIR_RIGHT_UP,
	DIR_UP,
	DIR_LEFT_UP,
	DIR_LEFT,
	DIR_LEFT_DOWN,
	DIR_DOWN,
	DIR_RIGHT_DOWN
}_DIRECTION;
#endif //ROBOTMOTIONSERVICE_ENUM_H
