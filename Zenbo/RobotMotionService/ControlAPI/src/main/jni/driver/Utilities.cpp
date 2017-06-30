//
// Created by Justin_Liang on 2017/6/5.
//
#include <stdlib.h>
#include "include/Utilities.h"

using namespace std;

/*
* create 2D dynamic array
* height: the height of the array
* width: the width of the array
* data_type: array type
*/
void* new2d(int height, int width, int data_type)
{
	register int i;
	void **p;

	p = (void**)new char[height * sizeof(void*) + height * width * data_type];
	for (i = 0; i < height; i++){
		p[i] = ((char *)(p + height)) + i * width * data_type;
	}

	return p;
}

/*
*  make input angle is between [0, 2*pi)
*  angle: input angle (rad)
*/
float normalAngle(float angle){
	if (angle > M_PI) angle = angle - 2 * M_PI;
	if (angle < (-1) * M_PI) angle = 2 * M_PI + angle;

	return angle;
}
