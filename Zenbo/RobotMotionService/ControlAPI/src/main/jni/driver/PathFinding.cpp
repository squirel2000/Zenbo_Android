//
// Created by gaujei on 10/30/15.
//
#include <iostream>
#include <string>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
// Added by Ting-Ying
#include <iomanip>
#include <queue>
#include <vector>
#define _USE_MATH_DEFINES
#include <math.h>
#include <fstream>
#include <sstream>
#include <memory.h>
#include "include/PathFinding.h"
#include "include/DebugMessage.h"
#include "DriverInterface.h"
#define Sign(x)  ((x>=0)?((x>0)?1:0):-1)
#define NEW2D(H, W, TYPE) (TYPE **)new2d(H, W, sizeof(TYPE))
#define dir 8	// number of possible directions to go at any position
#define CorridorPixelLength 12
#define AvoidMode_Normal 1
#define AvoidMode_Corridor 4
#define DistFromCorridor 6 // TODO: Parameter Optimization
#define LOG_TAG  "ASUS_PATH_FINDING"
int dx[dir] = { 1, 1, 0, -1, -1, -1,  0,  1 };
int dy[dir] = { 0, 1, 1,  1,  0, -1, -1, -1 };
_DIMENSION Dimension;
_DIRECTION Direction;
using namespace std;

/*
* this class is to record info. of the candidate grid point 
* including the coordinate of grid point(xp, yp), level(d), priority(p)
*/

// Functions for the path-finding algorithm
node::node(int xp, int yp, int d, int p) {
	xPos = xp; yPos = yp; level = d; priority = p;
}

/*
* update the cost (heuristic function) of node
*/
void node::updatePriority(const int & xDest, const int & yDest) {
    priority = level + estimate(xDest, yDest)*10; //A*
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
    xd = xDest-xPos;
    yd = yDest-yPos;

    // Euclidian Distance
    //d = static_cast<int>(sqrt(float (xd*xd+yd*yd)));

    // Manhattan distance
    d=abs(xd)+abs(yd);
    // Chebyshev distance
    //d=max(abs(xd), abs(yd));

    return(d);
}

// Determine priority (in the priority queue)
bool operator<(const node & a, const node & b) {
    return a.getPriority() > b.getPriority();
}

/*
* initialize the class members
* vector.resize(3) means that includes rel_x, rel_y, and mode
*/
MotionPathPlan::MotionPathPlan(int** gridmap, int height, int width){
	map = gridmap;
	Height = height;
	Width = width;
	relPathPt.resize(3);
	size_RelPathPt = 0;
}

/*
* check input x and y is on the obstacle or not
* if yes return false, else return true
* x and y: the input coordinate
*/
bool MotionPathPlan::isFreeSpace(int x, int y) {
	if (x + xStart < Width && y + yStart < Height
		&& x + xStart > 0 && y + yStart > 0 && map[x + xStart][y + yStart] != 255) return true;
	else return false;
}

/*
* check there is a obstacle between two points.
* if pass through obstacle return true, else return false.
* xFinal and yFinal: the coordinator of the end point
* xInitial and yInitial: the coordinator of the start point
* TODO: parameter optimization
*/
bool MotionPathPlan::isLinePassObstacle(int xFinal, int yFinal, int xInitial, int yInitial){
    int x, y;
	Line mLine(xFinal, yFinal, xInitial, yInitial);
	for (int i = 0; i < abs(mLine.delta); i++) {
		x = mLine.getLineElement(iX, i);
        y = mLine.getLineElement(iY, i);
		if (!isFreeSpace(x, y)){
		    LOGI("Seg-Line pass through the obstacle! (%d, %d) to (%d, %d)", xFinal + xStart, yFinal + yStart, xInitial + xStart, yInitial + yStart);
            return true;
		}
	}
    mLine.release();

	return false;
}

/*
* avoid too closed to obstacle during doing shortcut
* considerate the potential of passing through grid point
* xFinal and yFinal: the coordinator of the end point
* xInitial and yInitial: the coordinator of the start point
*/
bool MotionPathPlan::isClosedToObstacle(int xFinal, int yFinal, int xInitial, int yInitial){
	int x, y;
	Line mLine(xFinal, yFinal, xInitial, yInitial);
	for (int i = 0; i < abs(mLine.delta); i++){
		x = mLine.getLineElement(iX, i);
		y = mLine.getLineElement(iY, i);
		for (int j = 0; j < dir; j++){
			if (map[x + xStart + dx[j]][y + yStart + dy[j]] > 251){ // at least 3 grids from obstacle (255 - 30)
				LOGI("Seg-Line is closed to the obstacle! (%d, %d, %d) to (%d, %d, %d) at (%d, %d, %d)", xFinal + xStart, yFinal + yStart, map[xFinal + xStart][yFinal + yStart], xInitial + xStart, yInitial + yStart,
                    map[xInitial + xStart][yInitial + yStart] ,x + xStart + dx[j], y + yStart + dy[j],  map[x + xStart + dx[j]][y + yStart + dy[j]]);

				return true;
            }
        }
    }
	mLine.release();

	return false;
}

/*
* shift the way-points to the lowest potential grid point
* Route: path after A*
* dist: the distance from obstacle(not use)
*/
void MotionPathPlan::shiftAwayFromObstacle(vector < vector<int> > &Route, int dist){
	int size = Route[iX].size() - 1;
	int index = 1, xShift, yShift;
	while (index < size){
		xShift = getShiftedDistance(iX, Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index]);
		yShift = getShiftedDistance(iY, Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index]);
		Route[iX][index] += xShift;
		Route[iY][index] += yShift;
		// check the line to next and previous point pass through obstacle
		avoidPassingThroughObstacle(Route, index, xShift, yShift);
        index++;
    }
	eliminateUselessWaypoint(Route);
}

/*
* eliminate unnecessary way-points and make path smooth
* Route: path after shiftAwayFromObstacle
*/
void MotionPathPlan::getShortcut(vector < vector<int> > &Route){
	if (Route[iX].size() == 0) LOGI("Do A* first!");
	else{
		shiftAwayFromObstacle(Route, 8);
		const int nextTwo = 2;
		int current = 0, redundant = 0, size = 0;
		vector<int>::iterator xAddressBegin = Route[iX].begin();
		vector<int>::iterator yAddressBegin = Route[iY].begin();
		vector<int>::iterator modeAddressBegin = Route[iMode].begin();
		// avoid to exceed vector size after adding next, so size has to minus 2
		size = Route[iX].size() - nextTwo;

		while (current < size){
			if (isLinePassObstacle(*(xAddressBegin + current + nextTwo), *(yAddressBegin + current + nextTwo),
				*(xAddressBegin + current), *(yAddressBegin + current))){
				// update current to previous point
				current = current + nextTwo - 1;
			}
			else if (isClosedToObstacle(*(xAddressBegin + current + nextTwo), *(yAddressBegin + current + nextTwo),
				*(xAddressBegin + current), *(yAddressBegin + current))){
                // update current to previous point
                current = current + nextTwo - 1;
            }
			else{
				// eliminate redundant element
                redundant = current + nextTwo - 1;
				Route[iX].erase(xAddressBegin + redundant);
				Route[iY].erase(yAddressBegin + redundant);
				Route[iMode].erase(modeAddressBegin + redundant);
			size = Route[iX].size() - nextTwo;
            }
	    }
	}
	size_RelPathPt = Route[iX].size();
	LOGI("Total size of Route after shortcut is %d", size_RelPathPt);
	printRelSegPath("after shortcut", Route);
}

/*
* calculate the distances from obstacle of every element of line
* xFinal and yFinal: the coordinator of the end point
* xInitial and yInitial: the coordinator of the start point
* distArray: distances(horizontal and vertical) from obstacle
*/
void MotionPathPlan::calDistFromObstacle(int xFinal, int yFinal, int xInitial, int yInitial, int** distArray){
	int pixel, x, y;
	Line mLine = Line(xFinal, yFinal, xInitial, yInitial);
	int dist[dir];
	bool isObstacle[dir];

	for (int i = 0; i <= abs(mLine.delta); i++) {
        x = mLine.getLineElement(iX, i);
        y = mLine.getLineElement(iY, i);
        memset(dist, 0, sizeof(dist));
		memset(isObstacle, 0, sizeof(isObstacle));
        pixel = 1;
        while (pixel < 16) {
            for (int j = 0; j < dir; j++){
				if ((isFreeSpace(x + pixel * dx[j], y + pixel * dy[j])) && isObstacle[j] == false)
                    dist[j]++;
				else // stop counting due to encounter the obstacle
					isObstacle[j] = true;
            }
            pixel++;
        }

        for (int k = 0; k < dir; k++) distArray[i][k] = dist[k];
    }
	mLine.release();
}

/*
* move the way-points to lowest potential grid point
* type: if type equal iX, return shift distance in x-direction
* Otherwise, return shift distance in y-direction
* xCurrent and yCurrent: the coordinator of the current point
* xNext and yNext: the coordinator of the next point
*/
int MotionPathPlan::getShiftedDistance(int type, int xNext, int yNext, int xCurrent, int yCurrent){
	int minPotential = map[xCurrent + xStart][yCurrent + yStart];
	int detectRadius = 0, minPotentialRadius = 0, iDirection = 0, shiftDirection;
	// determine the direction to shift
	bool isDirectionFound = false;
	while (iDirection < dir / 2 && !isDirectionFound){
		// the shifting direction will be orthogonal to the direction of pointing to next way-point
		if (dx[iDirection] * Sign(xNext - xCurrent) + dy[iDirection] * Sign(yNext - yCurrent) == 0){
			// the wrong direction will encounter the obstacle first with increasing detectRadius
			while (!isDirectionFound){
				if (!isFreeSpace(xCurrent + detectRadius * dx[iDirection], yCurrent + detectRadius * dy[iDirection])){
					shiftDirection = (iDirection + dir / 2) % dir;
					isDirectionFound = true;
				}
				if (!isFreeSpace(xCurrent + detectRadius * dx[(iDirection + dir / 2) % dir], yCurrent + detectRadius * dy[(iDirection + dir / 2) % dir])){
					shiftDirection = iDirection;
					isDirectionFound = true;
				}
				detectRadius++;
			}
		}
		iDirection++;
	}
	// determine the distance to shift
	detectRadius = 0;
	while (detectRadius < 8){
		detectRadius++;
		if (minPotential > map[xCurrent + detectRadius * dx[shiftDirection] + xStart][yCurrent + detectRadius * dy[shiftDirection] + yStart]){
			minPotential = map[xCurrent + detectRadius * dx[shiftDirection] + xStart][yCurrent + detectRadius * dy[shiftDirection] + yStart];
			minPotentialRadius = detectRadius;
		}
	}
	LOGI("shiftDirection: %d, minPotentialRadius: %d", shiftDirection, minPotentialRadius);

	if (type == iX) return (minPotentialRadius * dx[shiftDirection]);
	else return (minPotentialRadius * dy[shiftDirection]);
}

/*
* shift point back until the line doesn't pass through obstacle
* Route: after shift to lowest potential place
*/
void MotionPathPlan::avoidPassingThroughObstacle(vector < vector<int> > &Route, int index, int xShiftValue, int yShiftValue){
	bool isNextPointSafe = false, isPreviousPointSafe = false;
	int detectDist = 0;
	while (!(isNextPointSafe && isPreviousPointSafe)){
		// check the current and previous point pass through the obstacle or not
		// -1 means that opposite to shift direction
		if (!isLinePassObstacle(Route[iX][index] + detectDist * (-1) * Sign(xShiftValue), Route[iY][index] + detectDist * (-1) * Sign(yShiftValue), Route[iX][index - 1], Route[iY][index - 1])){
			isPreviousPointSafe = true;
		}
		if (!isLinePassObstacle(Route[iX][index + 1], Route[iY][index + 1], Route[iX][index] + detectDist * (-1) * Sign(xShiftValue), Route[iY][index] + detectDist * (-1) * Sign(yShiftValue))){
			isNextPointSafe = true;
		}
		detectDist++;
	}
	detectDist--;
	Route[iX][index] += detectDist * (-1) * Sign(xShiftValue);
	Route[iY][index] += detectDist * (-1) * Sign(yShiftValue);
}

/* 
* delete the point that make route far from target point
* Route: the result after shift away from obstacle according potential map
*/
void MotionPathPlan::eliminateUselessWaypoint(vector < vector<int> > &Route){
	int size = Route[iX].size() - 2;
	int index = 1, distToNextPoint = 0, distToNextButOnePoint = 0;
	while (index < size){
		distToNextPoint = abs(Route[iX][index + 1] - Route[iX][index]) + abs(Route[iY][index + 1] - Route[iY][index]);
		distToNextButOnePoint = abs(Route[iX][index + 2] - Route[iX][index]) + abs(Route[iY][index + 2] - Route[iY][index]);
		if (distToNextButOnePoint <= distToNextPoint){
			if (!isLinePassObstacle(Route[iX][index + 2], Route[iY][index + 2], Route[iX][index], Route[iY][index])){
				Route[iX].erase(Route[iX].begin() + index + 1);
				Route[iY].erase(Route[iY].begin() + index + 1);
				Route[iMode].erase(Route[iMode].begin() + index + 1);
				size = Route[iX].size() - 2;
			}
		}
		index++;
	}
}

/*
* insert a value in specific position of 2D vector
* Route: 2D vector
* iInsert: specific position
* xInsert, yInsert and modeInsert: the value which is inserted
*/
void MotionPathPlan::insertElement(vector < vector<int> > &Route, int iInsert, int xInsert, int yInsert, int modeInsert){
	Route[iX].insert(Route[iX].begin() + iInsert + 1, 1, xInsert);
	Route[iY].insert(Route[iY].begin() + iInsert + 1, 1, yInsert);
	Route[iMode].insert(Route[iMode].begin() + iInsert + 1, 1, modeInsert);
}

/*
* calculate the average of distance of eight direction
* type: if type equal iX, return shift distance in x-direction
* Otherwise, return shift distance in y-direction
* iOrdinalNum: index of distArray
* distArray: distance array
*/
int MotionPathPlan::getAverageShiftDist(int type, int iOrdinalNum, int** distArray){
	int output = 0;
	if (type == iX)
		output = ((distArray[iOrdinalNum][DIR_RIGHT] - distArray[iOrdinalNum][DIR_LEFT]) / 2 + (distArray[iOrdinalNum][DIR_RIGHT_UP] - distArray[iOrdinalNum][DIR_LEFT_DOWN]) / 2 + (distArray[iOrdinalNum][DIR_RIGHT_DOWN] - distArray[iOrdinalNum][DIR_LEFT_UP]) / 2) / 3;
	else
		output = ((distArray[iOrdinalNum][DIR_UP] - distArray[iOrdinalNum][DIR_DOWN]) / 2 + (distArray[iOrdinalNum][DIR_RIGHT_UP] - distArray[iOrdinalNum][DIR_LEFT_DOWN]) / 2 + (distArray[iOrdinalNum][DIR_LEFT_UP] - distArray[iOrdinalNum][DIR_RIGHT_DOWN]) / 2) / 3;

	return output;
}

/*
* to make robot move smoothly, add way-points at entering and leaving corridor
* Route: 2D vector after calDistFromObstacle
*/
void MotionPathPlan::addWaypointForCorridor(vector < vector<int> > &Route){
	int index = 0, iStart, iEnd, numInsert;
	bool isXNarrow, isYNarrow, isStartPointInCorridor, isEndPointInCorridor, isEnterCorridor, isCorridor;
    int size = Route[iX].size() - 1;
	LOGI("size before addWaypointForCorridor: %d", size_RelPathPt);
	while (index < size)
	{
		isEnterCorridor = false, isCorridor = false, isXNarrow = false, isYNarrow = false, isStartPointInCorridor = false, isEndPointInCorridor = false;
		iStart = 0, iEnd = 0, numInsert = 0;
        Line mLine = Line(Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index]);
		int** distanceArray = NEW2D(abs(mLine.delta) + 1, dir, int);
		calDistFromObstacle(Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index], distanceArray);
		for (int i = 0; i <= abs(mLine.delta); i++){
			if (distanceArray[i][DIR_RIGHT] + distanceArray[i][DIR_LEFT] <= CorridorPixelLength) isXNarrow = true;
			if (distanceArray[i][DIR_UP] + distanceArray[i][DIR_DOWN] <= CorridorPixelLength) isYNarrow = true;
			if ((isXNarrow || isYNarrow) && !isEnterCorridor){
                // determine the beginning of the corridor
				iStart = i;
				// add a entering corridor point if iStart is far enough from start point 
				if (iStart <= DistFromCorridor) isStartPointInCorridor = true;
				isEnterCorridor = true;
				isCorridor = true;
            }
			if ((distanceArray[i][DIR_RIGHT] + distanceArray[i][DIR_LEFT] >= CorridorPixelLength
				&& distanceArray[i][DIR_UP] + distanceArray[i][DIR_DOWN] >= CorridorPixelLength) && isCorridor){
                // determine the end of the corridor
				iEnd = i;
                break;
            }
        }
		// add a leaving corridor point if iEnd is far enough(DistFromCorridor) from iStart or target point
		if (iEnd - iStart <= DistFromCorridor || abs(mLine.delta) - iEnd <= DistFromCorridor) isEndPointInCorridor = true;
		if (isCorridor){
		    LOGI("index: %d, isXNarrow: %d, isYNarrow: %d, iStart: %d, iEnd: %d, mLine.delta: %d", index, isXNarrow, isYNarrow, iStart, iEnd, mLine.delta);
			if (isStartPointInCorridor && isEndPointInCorridor) {
				Route[iMode][index + 1] = AvoidMode_Corridor;
			}
			else{
				int xInsertValue = 0, yInsertValue = 0;
				if (!isStartPointInCorridor) {
					if (isXNarrow) xInsertValue = mLine.getLineElement(iX, iStart) + getAverageShiftDist(iX, iStart, distanceArray);
					else xInsertValue = mLine.getLineElement(iX, iStart);
					if (isYNarrow) yInsertValue = mLine.getLineElement(iY, iStart) + getAverageShiftDist(iY, iStart, distanceArray);
					else yInsertValue = mLine.getLineElement(iY, iStart);
					insertElement(Route, index + numInsert, xInsertValue, yInsertValue, AvoidMode_Normal);
					numInsert = numInsert + 1;
					Route[iMode][index + numInsert + 1] = AvoidMode_Corridor;
					LOGI("insert a point at entrance of corridor: direction(%d, %d), Pose:(%d, %d, %d)", isXNarrow, isYNarrow, xInsertValue + xStart, yInsertValue + yStart, AvoidMode_Normal);
				}
				xInsertValue = 0, yInsertValue = 0;
				if (!isEndPointInCorridor) {
					// add way-point in beginning of corridor
					if (isXNarrow) xInsertValue = mLine.getLineElement(iX, iEnd) + getAverageShiftDist(iX, iEnd, distanceArray);
					else xInsertValue = mLine.getLineElement(iX, iEnd);
					if (isYNarrow) yInsertValue = mLine.getLineElement(iY, iEnd) + getAverageShiftDist(iY, iEnd, distanceArray);
					else yInsertValue = mLine.getLineElement(iY, iEnd);
					insertElement(Route, index + numInsert, xInsertValue, yInsertValue, AvoidMode_Corridor);
					numInsert = numInsert + 1;
					Route[iMode][index + numInsert + 1] = AvoidMode_Normal;
					LOGI("insert a point at exit of corridor: direction(%d, %d), Pose:(%d, %d, %d)", isXNarrow, isYNarrow, xInsertValue + xStart, yInsertValue + yStart, AvoidMode_Corridor);
				}
			}
		}
		size = Route[iX].size() - 1;
		mLine.release();
		delete[] distanceArray;
		index = index + numInsert + 1;
	}
    size_RelPathPt = Route[iX].size();
	checkAllPointsSafety(Route);
	LOGI("Total size of Route after addWaypointForCorridor is %d", size_RelPathPt);
	printRelSegPath("after insert way-point", Route);
}

/*
* check all points is in free space and the route will not pass through the obstacle
* Route: 2D vector
*/
void MotionPathPlan::checkAllPointsSafety(vector < vector<int> > &Route){
	int di[3 * dir] = { 1, 1, 0, -1, -1, -1, 0, 1, 2, 2, 2, 1, 0, -1, -2, -2, -2, -2, -2, -1, 0, 1, 2, 2 };
	int dj[3 * dir] = { 0, 1, 1, 1, 0, -1, -1, -1, 0, 1, 2, 2, 2, 2, 2, 1, 0, -1, -2, -2, -2, -2, -2, -1 };
	int xdi = 0, ydj = 0;
	int size = Route[iX].size();
	for (int i = 0; i < size; i++) {
		if (!isFreeSpace(Route[iX][i], Route[iY][i])) {
			for (int k = 0; k < 3 * dir; k++) {
				xdi = Route[iX][i] + di[k];
				ydj = Route[iY][i] + dj[k];
				if (isFreeSpace(xdi, ydj)) {
					Route[iX][i] = xdi;
					Route[iY][i] = ydj;
					break;
				}
			}
		}
	}
}

/*
* print Route for debug
* tag: title for log
* Route: 2D vector
*/
void MotionPathPlan::printRelSegPath(const char* tag, vector < vector<int> > &Route){
    for(int i = 0; i < Route[iX].size(); i++)
        LOGI("%s: (%d, %d, %d)", tag, Route[iX][i] + xStart, Route[iY][i] + yStart, Route[iMode][i]);
}

/*
* release memory for 2D vector
*/
void MotionPathPlan::release2DVector(vector < vector<int> > &vector2D){
	if (vector2D.size() > 0){
        vector2D.clear();
        vector < vector<int> >().swap(vector2D);
    }
}

/*
* release dynamic memory
*/
void MotionPathPlan::release(){
	release2DVector(relPathPt);
}

/*
* generate a path form initPose to targetPose by A* algorithm
* initPose: [xStart yStart thetaStart], targetPose: [xFinish, yFinish, thetaFinish] (unit: pixel)
* if the path exist, return 1, else -1
*/
int MotionPathPlan::Astar(int initPose[], int targetPose[]){
	node* n0;
	node* m0;
	priority_queue<node> pq[2]; // list of open (not-yet-tried) nodes
	int pqi; // pq index
	int i = 0, j = 0, x = 0, y = 0, xdx = 0, ydy = 0;
	char c;
	pqi = 0;
    xStart = initPose[0];
    yStart = initPose[1];
    thetaStart = normalAngle((float)initPose[2] / 1000);
    xFinish = targetPose[0];
    yFinish = targetPose[1];
    thetaFinish = normalAngle((float)targetPose[2] / 1000);
	// Load the map from a grip map file, map.txt, in which the number '1' indicates an obstacle and '0' is free space
	// std::vector< std::vector<int> > table = readIn2dData(_FilePath);
	// Convert the vector table to a 2D array
	int m = Height;			// vertical size of the map (y-axis)
	int n = Width;		// horizontal size of the map (x-axis)
	LOGI("MotionPathPlan height: %d, width: %d", m, n);
	LOGI("Start(%d, %d), Target(%d, %d)", xStart, yStart, xFinish, yFinish);
	// Allocate dynamic 2d map[width][height]
	int ** dir_map = NEW2D(Width, Height, int);  // dir_map[n][m] : map of directions
	int ** open_nodes_map = NEW2D(Width, Height, int);  // open_nodes_map[n][m] : map of open (not-yet-tried) nodes
	int ** closed_nodes_map = NEW2D(Width, Height, int);  // closed_nodes_map[n][m] : map of closed (tried-out) nodes

	for (int y = 0; y < m; ++y) {
		for (int x = 0; x < n; ++x) {
			dir_map[x][y] = 0;
			open_nodes_map[x][y] = 0;
			closed_nodes_map[x][y] = 0;
		}
	}
	// create the start node and push into list of open nodes
	n0 = new node(xStart, yStart, 0, 0);
	n0->updatePriority(xFinish, yFinish);
	pq[pqi].push(*n0);
	open_nodes_map[x][y] = n0->getPriority(); // mark it on the open nodes map

	// A* search
	while (!pq[pqi].empty())
	{
		// Get the current node w/ the highest priority from the list of open nodes
		n0 = new node(pq[pqi].top().getxPos(), pq[pqi].top().getyPos(),
			pq[pqi].top().getLevel(), pq[pqi].top().getPriority());

		x = n0->getxPos();
		y = n0->getyPos();
		pq[pqi].pop(); // remove the node from the open list
		open_nodes_map[x][y] = 0;
		// mark it on the closed nodes map
		closed_nodes_map[x][y] = 1;

		// quit searching when the goal state is reached
		//if((*n0).estimate(xFinish, yFinish) == 0)
		if (x == xFinish && y == yFinish)
		{
		    LOGI("Find the route to target point!");
			// Extract the path from finish to start by following the directions
			std::string path = "";
			vector <int> gridPath;
			while (!(x == xStart && y == yStart))
			{
				j = dir_map[x][y];
				c = '0' + (j + dir / 2) % dir;	// Change forward direction as backward direction
				path = c + path;
				x += dx[j];
				y += dy[j];
				gridPath.push_back((j + dir / 2) % dir); // direction in start point
			}

			// Route.size, Route.relPathPt
			int grid = 1, seg = 0, last_Rel_x = 0, last_Rel_y = 0, last_element;    // How many grid in current segment
			for (int i = gridPath.size() - 2; i >= 0; i--) {
				if (i == 0 || (gridPath[i] != gridPath[i + 1])) {  // ith and (i+1)th have their own directions.
					// relative previous point so it should be plused previous
                    relPathPt[iX].push_back(grid * dx[gridPath[i + 1]] + last_Rel_x);
                    relPathPt[iY].push_back(grid * dy[gridPath[i + 1]] + last_Rel_y);
                    relPathPt[iMode].push_back(AvoidMode_Normal);
                    last_element = relPathPt[iX].size() - 1;
                    last_Rel_x = relPathPt[iX][last_element];
                    last_Rel_y = relPathPt[iY][last_element];
                    grid = 1;
				}
				else {  // ( gridPath[i] == gridPath[i+1]	)
					grid++;
				}
			}
			relPathPt[iX].insert(relPathPt[iX].begin(), 0);
			relPathPt[iY].insert(relPathPt[iY].begin(), 0);
			relPathPt[iMode].insert(relPathPt[iMode].begin(), AvoidMode_Normal);
			relPathPt[iX].insert(relPathPt[iX].end(), xFinish - xStart);
			relPathPt[iY].insert(relPathPt[iY].end(), yFinish - yStart);
			relPathPt[iMode].insert(relPathPt[iMode].end(), AvoidMode_Normal);
			size_RelPathPt = relPathPt[iX].size();
			// garbage collection
			//LOGI("priority_queue size %d, %d", (int) pq[0].size(), (int) pq[1].size()); // added by Justin for debug
			delete n0;
			delete[] dir_map;  // dir_map[n][m] : map of directions
			delete[] open_nodes_map;  // open_nodes_map[n][m] : map of open (not-yet-tried) nodes
			delete[] closed_nodes_map;  // closed_nodes_map[n][m] : map of closed (tried-out) nodes
            dir_map = NULL;
            open_nodes_map = NULL;
            closed_nodes_map = NULL;
            vector<int>().swap(gridPath);
			// empty the leftover nodes
			while (!pq[pqi].empty()) pq[pqi].pop();
            LOGI("Total size of Route after A-star is %d", size_RelPathPt);
            printRelSegPath("Astar", relPathPt);

			return 1; // return (path.c_str());
		}

		//cout << "closed_nodes_map[xFinish][yFinish]: " << closed_nodes_map[xFinish][yFinish] << endl;
		// generate moves (child nodes) in all possible directions
		for (i = 0; i < dir; i++)
		{
			xdx = x + dx[i]; ydy = y + dy[i];
			//cout << "xdx: " << xdx << " ydy: " << ydy << endl;
			if (!(xdx<0 || xdx>n - 1 || ydy<0 || ydy>m - 1 || map[xdx][ydy] == 255
				|| closed_nodes_map[xdx][ydy] == 1))
			{
				//cout << "xdx: " << xdx << " ydy: " << ydy << endl;
				// generate a child node
				m0 = new node(xdx, ydy, n0->getLevel(),
					n0->getPriority());
				m0->nextLevel(i);
				m0->updatePriority(xFinish, yFinish);

				// if it is not in the open list then add into that
				if (open_nodes_map[xdx][ydy] == 0)
				{
					open_nodes_map[xdx][ydy] = m0->getPriority();
					pq[pqi].push(*m0);
					// mark its parent node direction
					dir_map[xdx][ydy] = (i + dir / 2) % dir;
				}
				else if (open_nodes_map[xdx][ydy] > m0->getPriority())
				{
					// update the priority info
					open_nodes_map[xdx][ydy] = m0->getPriority();
					// update the parent direction info
					dir_map[xdx][ydy] = (i + dir / 2) % dir;

					// Replace the node by emptying one pq to the other one
					// except the node to be replaced will be ignored and the new node will be pushed in instead
					while (!(pq[pqi].top().getxPos() == xdx &&
						pq[pqi].top().getyPos() == ydy))
					{
						pq[1 - pqi].push(pq[pqi].top());
						pq[pqi].pop();
					}
					pq[pqi].pop(); // remove the wanted node

					// empty the larger size pq to the smaller one
					if (pq[pqi].size() > pq[1 - pqi].size()) pqi = 1 - pqi;
					while (!pq[pqi].empty())
					{
						pq[1 - pqi].push(pq[pqi].top());
						pq[pqi].pop();
					}
					pqi = 1 - pqi;
					pq[pqi].push(*m0); // add the better node instead
				}
				delete m0; // garbage collection
			}
		}
		delete n0; // garbage collection
	}

	// Garbage collection
    while (!pq[pqi].empty()) pq[pqi].pop();
	delete[] dir_map;  // dir_map[n][m] : map of directions
	delete[] open_nodes_map;  // open_nodes_map[n][m] : map of open (not-yet-tried) nodes
	delete[] closed_nodes_map;  // closed_nodes_map[n][m] : map of closed (tried-out) nodes
    dir_map = NULL;
    open_nodes_map = NULL;
    closed_nodes_map = NULL;
    LOGI("An empty route generated!");

	return -1;
}

/*
* to check the door orientation is pointing to outside or inside
* if return 1, outside, if return -1, inside
*/
int MotionPathPlan::getCorrectedDoorOrientation(vector < vector<int> > &Route) {
    int result = 0;
    // calculate targetPose.theta
    // Route.sizeSeg - 2: the last second pose, the last pose is xFinish and yFinish
    int xDiff = xFinish - (Route[iX][size_RelPathPt - 2] + xStart);
    int yDiff = yFinish - (Route[iY][size_RelPathPt - 2] + yStart);
    float thetaPointingToTarget = atan2(yDiff, xDiff);
    thetaPointingToTarget = normalAngle(thetaPointingToTarget);
    float angleDiff = normalAngle(fabs(thetaPointingToTarget - thetaFinish));
    // there are three cases about line, vertical, horizontal, and normal line, if the condition fit following cases, it should use last third pose and calculate again
    // find the different angle_target
    float thetaPointingToTargetPrevious = thetaPointingToTarget;
    LOGI("angleDiff: %3.3f, size_RelPathPt: %d", angleDiff, size_RelPathPt);
    if(angleDiff >= 0.9 * M_PI_2 && size_RelPathPt > 2) {
        int counter = size_RelPathPt - 3;
        while(counter >= 0 && thetaPointingToTargetPrevious == thetaPointingToTarget) {
            xDiff = xFinish - (Route[iX][counter] + xStart);
            yDiff = yFinish - (Route[iY][counter] + yStart);
            thetaPointingToTarget = atan2(yDiff, xDiff);
            thetaPointingToTarget = normalAngle(thetaPointingToTarget);
            counter--;
        }
        LOGI("angleDiff >= 0.9*M_PI_2");
    }
    angleDiff = normalAngle(fabs(thetaPointingToTarget - thetaFinish));
    LOGI("xDiff: %d, yDiff: %d, thetaPointingToTarget: %3.3f", xDiff, yDiff, thetaPointingToTarget);
    LOGI("thetaPointingToTarget: %3.3f, thetaFinish: %3.3f", thetaPointingToTarget, thetaFinish);
    LOGI("abs(thetaPointingToTarget - thetaFinish): %3.3f", angleDiff);
    if(fabs(angleDiff) < 0.9 * M_PI_2) result = 1;
    else result = -1;

    return result;
}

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
		x = xInitial;
		y = round(slope * Sign(delta) * index) + yInitial;
	}
	else if (abs(xDelta) >= abs(yDelta)){
		x = xInitial + Sign(delta) * index;
		y = round(slope * Sign(delta) * index) + yInitial;
	}
	else if (abs(xDelta) < abs(yDelta)){
		x = round(slope * Sign(delta) * index) + xInitial;
		y = yInitial + Sign(delta) * index;
	}
	//LOGI("Line element(x, y): (%d, %d)", x, y);
	if (type == iX) return x;
	else return y;
}

/*
* release memory if it is uesd
*/
void Line::release(){

}

/*
* create 2D dynamic array
* height: the height of the array
* width: the width of the array
* data_type: array type
*/
void* new2d(int height, int width, int data_type){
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
	if (angle >= 2 * M_PI) angle -= 2 * M_PI;
	if (angle < 0) angle += 2 * M_PI;

	return angle;
}