//
// Created by Justin_Liang on 2017/6/5.
//
#include <stdlib.h>
#include "include/Node.h"
#include <math.h>

/*
* this class is to record info. of the candidate grid point
* including the coordinate of grid point(xp, yp), level(d), priority(p)
*/
node::node(int xp, int yp, int d, int p) {
	xPos = xp; yPos = yp; level = d; priority = p;
}

/*
* update the cost (heuristic function) of node
*/
void node::updatePriority(const int & xDest, const int & yDest) {
	priority = level + estimate(xDest, yDest) * 10; //A*
}

/*
* give better priority to going straight instead of diagonally
*/
void node::nextLevel(const int & i) {	// i: direction
	level += (i % 2 == 0 ? 10 : 14);	// level += (i%2==0? 1000:1001);
}


/*
* estimation function for the remaining distance to the goal.
*/
const int & node::estimate(const int & xDest, const int & yDest)
{
	static int xd, yd, d;
	xd = xDest - xPos;
	yd = yDest - yPos;

	// Euclidian Distance
	//d = static_cast<int>(sqrt(float (xd*xd+yd*yd)));

	// Manhattan distance
	d = abs(xd) + abs(yd);
	// Chebyshev distance
	//d=max(abs(xd), abs(yd));

	return(d);
}
