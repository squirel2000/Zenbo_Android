//
// Created by Justin_Liang on 2017/6/5.
//
#include <stdlib.h>
#include "include/Line.h"
#include "include/Enum.h"
#include <math.h>
#include "include/Utilities.h"
using namespace std;

/*
* initialize the class members
* xFinal and yFinal: the coordinator of the end point
* xInitial and yInitial: the coordinator of the start point
*/
Line::Line(int xFinal, int yFinal, int xInitial, int yInitial){
	Line::xInitial = xInitial;
	Line::yInitial = yInitial;
	xDelta = xFinal - xInitial;
	yDelta = yFinal - yInitial;
	if (abs(xDelta) > 0){
		slope = ((float)yDelta / xDelta);
		if (fabs(slope) <= 1){
			delta = xDelta;
		}
		else{
			slope = ((float)xDelta / yDelta);
			delta = yDelta;
		}
	}
	else{
		slope = 1;
		delta = yDelta;
	}
}

/*
* calculate the element in line
* type: if type equal 0, then return x, else return y
*/
int Line::getLineElement(int type, int index){
	int x, y = 0;
	if (xDelta == 0){
		x = Line::xInitial;
		y = round(slope * Sign(delta) * index) + Line::yInitial;
	}
	else if (abs(xDelta) >= abs(yDelta)){
		x = Line::xInitial + Sign(delta) * index;
		y = round(slope * Sign(delta) * index) + Line::yInitial;
	}
	else if (abs(xDelta) < abs(yDelta)){
		x = round(slope * Sign(delta) * index) + Line::xInitial;
		y = Line::yInitial + Sign(delta) * index;
	}
	//cout << "Line element x: " << x << " y: " << y << endl;
	if (type == iX) return x;
	else return y;
}

/*
* release memory if it is uesd
*/
void Line::release(){

}