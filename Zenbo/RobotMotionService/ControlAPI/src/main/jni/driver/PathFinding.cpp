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
#define DistFromCorridor 6
#define LOG_TAG  "ASUS_PATH_FINDING"
int dx[dir] = { 1, 1, 0, -1, -1, -1,  0,  1 };
int dy[dir] = { 0, 1, 1,  1,  0, -1, -1, -1 };
using namespace std;
_DIMENSION Dimension;
_DIRECTION Direction;

// Functions for the path-finding algorithm
node::node(int xp, int yp, int d, int p) {
    xPos=xp;
    yPos=yp;
    level=d;
    priority=p;
}

void node::updatePriority(const int & xDest, const int & yDest) {
    priority = level + estimate(xDest, yDest)*10; //A*
}

// give better priority to going strait instead of diagonally
void node::nextLevel(const int & i) {	// i: direction
	level += (i % 2 == 0 ? 10 : 14);	// level += (i%2==0? 1000:1001);
}


// Estimation function for the remaining distance to the goal.
const int & node::estimate(const int & xDest, const int & yDest) {
    static int xd, yd, d;
    //int xd = 0, yd = 0, d = 0;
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
		&& x + xStart > 0 && y + yStart > 0 && map[x + xStart][y + yStart] == 0) return true;
	else return false;
}

/*
* check there is a obstacle between two points.
* if pass through obstacle return true, else return false.
* x1 and y1: the coordinator of the point1
* x2 and y2: the coordinator of the point2
*/
bool MotionPathPlan::isLinePassObstacle(int xf, int yf, int xi, int yi){
	bool result = false;
    int x, y;
	Line mLine(xf, yf, xi, yi);

	for (int i = 0; i < abs(mLine.delta); i++) {
		x = mLine.getLineElement(iX, i);
        y = mLine.getLineElement(iY, i);
		if (!isFreeSpace(x, y)){
		    LOGI("Seg-Line pass through the obstacle! (%d, %d) to (%d, %d)", xf + xStart, yf + yStart, xi + xStart, yi + yStart);
			result = true;
			break;
		}
	}
    mLine.release();

	return result;
}

/*
* shift the via points from obstacle at least dist.(pixel)
* the shift approach may be improved.
* Route: path after A*
* dist: the distance from obstacle
*/
void MotionPathPlan::shiftAwayFromObstacle(vector < vector<int> > &Route, int dist){
	// compare x-direction with y-direction of via point which is more narrow
    // if the distance from obstacle is less than dist(input), then move via point to middle of the passageway
    // else move the via points dist from obstacle
    // except start and target point
    int size = Route[iX].size() - 1;
    int index = 1, shift_x, shift_y;

    while (index < size){
        shift_x = 0, shift_y = 0;
        Line mLine = Line(Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index]);
        int** distance_array = NEW2D(abs(mLine.delta) + 1, dir, int);
        calDistFromObstacle(Route[iX][index + 1], Route[iY][index + 1],
            Route[iX][index], Route[iY][index], distance_array);
        // determine the shifting direction by comparing the distance of x and y-direction
        if ((distance_array[0][DIR_RIGHT] + distance_array[0][DIR_LEFT]) <= (distance_array[0][DIR_UP] + distance_array[0][DIR_DOWN])){
            shift_x = Sign(getAverageShiftDist(iX, 0, distance_array)) * min(dist, abs(getAverageShiftDist(iX, 0, distance_array)));
        }
        else{
            shift_y = Sign(getAverageShiftDist(iY, 0, distance_array)) * min(dist, abs(getAverageShiftDist(iY, 0, distance_array)));
        }
        //LOGI("shift_x: %d, shift_y: %d", shift_x, shift_y);
        Route[iX][index] += shift_x;
        Route[iY][index] += shift_y;

        // exception handling
        if (isLinePassObstacle(Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index])){
            LOGI("Exception Handling in shiftAwayFromObstacle");
            int shift_min = 0;
            if (shift_x != 0){
                shift_min = findMinOfArray(iX, abs(mLine.delta) + 1, dir, distance_array);
                Route[iX][index] -= shift_x - shift_min;
                if (!isFreeSpace(Route[iX][index], Route[iY][index])){
                    Route[iX][index] -= shift_min;
                }
                Route[iX][index + 1] += shift_min;
            }
            else{
                shift_min = findMinOfArray(iY, abs(mLine.delta) + 1, dir, distance_array);
                Route[iY][index] -= shift_y - shift_min;
                if (!isFreeSpace(Route[iX][index], Route[iY][index])){
                    Route[iY][index] -= shift_min;
                }
                Route[iY][index + 1] += shift_min;
            }
            index++;
        }

        delete[] distance_array;
        mLine.release();
        index++;
    }

	printRelSegPath("after shiftAwayFromObstacle", Route);
}

/*
* eliminate unnecessary via points and make path smooth
* Route: path after shiftAwayFromObstacle
*/
void MotionPathPlan::getShortcut(vector < vector<int> > &Route){
	if (Route[iX].size() == 0) LOGI("Do A* first!");
	else{
		shiftAwayFromObstacle(Route, 8);
		const int nextTwo = 2;
		int current = 0, redundant = 0, size = 0;
		vector<int>::iterator address_begin_x = Route[iX].begin();
		vector<int>::iterator address_begin_y = Route[iY].begin();
		vector<int>::iterator address_begin_mode = Route[iMode].begin();
		// avoid to exceed vector size after adding next, so size has to minus 2
		size = Route[iX].size() - nextTwo;

		while (current < size){
			if (isLinePassObstacle(*(address_begin_x + current + nextTwo), *(address_begin_y + current + nextTwo),
				*(address_begin_x + current), *(address_begin_y + current))){
                // update current to previous point
                current = current + nextTwo - 1;
            }
			else{
				// eliminate redundant element
                redundant = current + nextTwo - 1;
                Route[iX].erase(address_begin_x + redundant);
                Route[iY].erase(address_begin_y + redundant);
                Route[iMode].erase(address_begin_mode + redundant);
			}
			// because size changes every loop, so it has to be calculated every loop
			size = Route[iX].size() - nextTwo;
		}
	}
	size_RelPathPt = Route[iX].size();
	LOGI("Total size of Route after shortcut is %d", size_RelPathPt);
	printRelSegPath("after shortcut", Route);
}

/*
* calculate the distances from obstacle of every segment route
* Route: 2D vector after getShortcut
* distArray: distances(horizontal and vertical) from obstacle
*/
void MotionPathPlan::calDistFromObstacle(int xf, int yf, int xi, int yi, int** distArray){
	int pixel, x, y;
	int dist[dir];
    bool stop[dir];
	Line mLine = Line(xf, yf, xi, yi);

	for (int i = 0; i <= abs(mLine.delta); i++) {
        x = mLine.getLineElement(iX, i);
        y = mLine.getLineElement(iY, i);
        memset(dist, 0, sizeof(dist));
        memset(stop, 1, sizeof(stop));
        pixel = 1;
        while (pixel < 16) {
            for (int j = 0; j < dir; j++){
                if ((isFreeSpace(x + pixel * dx[j], y + pixel * dy[j])) && stop[j] == true)
                    dist[j]++;
                else // stop counting if encounter the obstacle
                    stop[j] = false;
            }
            pixel++;
        }

        for (int k = 0; k < dir; k++) distArray[i][k] = dist[k];
    }
	mLine.release();
}

/*
* to insert a value in specific position of 2D vector
* Route: 2D vector
* index_insert: specific position
* x, y and mode: the value which is inserted
*/
void MotionPathPlan::insertElement(vector < vector<int> > &Route, int index_insert, int x, int y, int mode){
	Route[iX].insert(Route[iX].begin() + index_insert + 1, 1, x);
	Route[iY].insert(Route[iY].begin() + index_insert + 1, 1, y);
	Route[iMode].insert(Route[iMode].begin() + index_insert + 1, 1, mode);
}

/*
* calculate the average of distance of eight direction
* type: shift distance in x or y
* index: index of distArray
* distArray: distance array
*/
int MotionPathPlan::getAverageShiftDist(int type, int index, int** distArray){
	int output = 0;
	if (type == iX)
		output = ((distArray[index][DIR_RIGHT] - distArray[index][DIR_LEFT]) / 2 + (distArray[index][DIR_RIGHT_UP] - distArray[index][DIR_LEFT_DOWN]) / 2 + (distArray[index][DIR_RIGHT_DOWN] - distArray[index][DIR_LEFT_UP]) / 2) / 3;
	else
		output = ((distArray[index][DIR_UP] - distArray[index][DIR_DOWN]) / 2 + (distArray[index][DIR_RIGHT_UP] - distArray[index][DIR_LEFT_DOWN]) / 2 + (distArray[index][DIR_LEFT_UP] - distArray[index][DIR_RIGHT_DOWN]) / 2) / 3;

	return output;
}

/*
* to make robot move smoothly, add way-points entering and leaving corridor
* Route: 2D vector after calDistFromObstacle
*/
void MotionPathPlan::addWaypointForCorridor(vector < vector<int> > &Route){
	int index = 0, i_start, i_end, count_insert = 0;
    bool narrow_x, narrow_y, corridor_start, corridor_end, corridor_flag, corridor_mode;
    int size = Route[iX].size() - 1;

	while (index < size){
		corridor_flag = false, corridor_mode = false, narrow_x = false, narrow_y = false, corridor_start = false, corridor_end = false;
        i_start = 0, i_end = 0, count_insert = 0;
        Line mLine = Line(Route[iX][index + 1], Route[iY][index + 1], Route[iX][index], Route[iY][index]);
		int** distance_array = NEW2D(abs(mLine.delta) + 1, dir, int);
		calDistFromObstacle(Route[iX][index + 1], Route[iY][index + 1],
			Route[iX][index], Route[iY][index], distance_array);

		for (int i = 0; i <= abs(mLine.delta); i++){
			if (distance_array[i][DIR_RIGHT] + distance_array[i][DIR_LEFT] <= CorridorPixelLength) narrow_x = true;
            if (distance_array[i][DIR_UP] + distance_array[i][DIR_DOWN] <= CorridorPixelLength) narrow_y = true;
            if ((narrow_x || narrow_y) && !corridor_flag){
                // determine the beginninng of the corridor
                i_start = i;
                // add a entering corridor point if i_start is far enough from start point
                if (i_start <= DistFromCorridor) corridor_start = true;
                corridor_flag = true;
                corridor_mode = true;
            }
            if ((distance_array[i][DIR_RIGHT] + distance_array[i][DIR_LEFT] >= CorridorPixelLength
                && distance_array[i][DIR_UP] + distance_array[i][DIR_DOWN] >= CorridorPixelLength) && corridor_mode){
                // determine the end of the corridor
                i_end = i;
                break;
            }
        }
        // add a leaving corridor point if i_end is far enough(DistFromCorridor) from i_start or target point
        if (i_end - i_start <= DistFromCorridor || abs(mLine.delta) - i_end <= DistFromCorridor) corridor_end = true;
		if (corridor_mode){
		    LOGI("index: %d, narrow_x: %d, narrow_y: %d, i_start: %d, i_end: %d, mLine.delta: %d", index, narrow_x, narrow_y, i_start, i_end, abs(mLine.delta));
			if (corridor_start && corridor_end) {
				Route[iMode][index + 1] = AvoidMode_Corridor;
			}
			else{
				int value_x = 0, value_y = 0;
				if (!corridor_start) {
				    // add way-point in beginning of corridor
                    if (narrow_x) value_x = mLine.getLineElement(iX, i_start) + getAverageShiftDist(iX, i_start, distance_array);
                    else value_x = mLine.getLineElement(iX, i_start);
                    if (narrow_y) value_y = mLine.getLineElement(iY, i_start) + getAverageShiftDist(iY, i_start, distance_array);
                    else value_y = mLine.getLineElement(iY, i_start);
					insertElement(Route, index + count_insert, value_x, value_y, AvoidMode_Normal);
                    count_insert = count_insert + 1;
					Route[iMode][index + count_insert + 1] = AvoidMode_Corridor;
					LOGI("insert a point at corridor_start: direction(%d, %d), Pose(%d, %d, %d)", narrow_x, narrow_y, value_x + xStart, value_y + yStart, AvoidMode_Normal);
				}
				value_x = 0, value_y = 0;
				if (!corridor_end) {
					// add way-point in beginning of corridor
					if (narrow_x) value_x = mLine.getLineElement(iX, i_end) + getAverageShiftDist(iX, i_end, distance_array);
                    else value_x = mLine.getLineElement(iX, i_end);
                    if (narrow_y) value_y = mLine.getLineElement(iY, i_end) + getAverageShiftDist(iY, i_end, distance_array);
                    else value_y = mLine.getLineElement(iY, i_end);
					insertElement(Route, index + count_insert, value_x, value_y, AvoidMode_Corridor);
                    count_insert = count_insert + 1;
					Route[iMode][index + count_insert + 1] = AvoidMode_Normal;
					LOGI("insert a point at corridor_end: direction(%d, %d), Pose(%d, %d, %d)", narrow_x, narrow_y, value_x + xStart, value_y + yStart, AvoidMode_Corridor);
				}
			}
		}
		size = Route[iX].size() - 1;
		mLine.release();
        delete[] distance_array;
        index = index + count_insert + 1;
	}
    size_RelPathPt = Route[iX].size();
	checkAllPointsSafety(Route);
	LOGI("Total size of Route after addWaypointForCorridor is %d", size_RelPathPt);
	printRelSegPath("after insert way-point", Route);
}

/*
* check all points is in free space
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

			return 1; // return (path.c_str());
		}

		//cout << "closed_nodes_map[xFinish][yFinish]: " << closed_nodes_map[xFinish][yFinish] << endl;
		// generate moves (child nodes) in all possible directions
		for (i = 0; i < dir; i++)
		{
			xdx = x + dx[i]; ydy = y + dy[i];
			//cout << "xdx: " << xdx << " ydy: " << ydy << endl;
			if (!(xdx<0 || xdx>n - 1 || ydy<0 || ydy>m - 1 || map[xdx][ydy] == 1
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
    int delta_x_target = xFinish - (Route[iX][size_RelPathPt - 2] + xStart);
    int delta_y_target = yFinish - (Route[iY][size_RelPathPt - 2] + yStart);
    float angle_target = atan2(delta_y_target, delta_x_target);
    angle_target = normalAngle(angle_target);
    float angle_diff = normalAngle(fabs(angle_target - thetaFinish));
    // there are three cases about line, vertical, horizontal, and normal line, if the condition fit following cases, it should use last third pose and calculate again
    // find the different angle_target
    float angle_target_old = angle_target;
    LOGI("angle_diff: %3.3f, size_RelPathPt: %d", angle_diff, size_RelPathPt);
    if(angle_diff >= 0.9 * M_PI_2 && size_RelPathPt > 2) {
        int counter = size_RelPathPt - 3;
        while(counter >= 0 && angle_target_old == angle_target) {
            delta_x_target = xFinish - (Route[iX][counter] + xStart);
            delta_y_target = yFinish - (Route[iY][counter] + yStart);
            angle_target = atan2(delta_y_target, delta_x_target);
            angle_target = normalAngle(angle_target);
            counter--;
        }
        LOGI("angle_diff >= 0.9*M_PI_2");
    }
    angle_diff = normalAngle(fabs(angle_target - thetaFinish));
    LOGI("x: %d, y: %d, angle_target: %3.3f", delta_x_target, delta_y_target, angle_target);
    LOGI("angle_target: %3.3f, thetaFinish: %3.3f", angle_target, thetaFinish);
    LOGI("abs(angle_target - thetaFinish): %3.3f", angle_diff);
    if(fabs(angle_diff) < 0.9 * M_PI_2) result = 1;
    else result = -1;

    return result;
}

/*
* initialize the class members
* xf and yf: the coordinate of the final point
* xi and yi: the coordinate of the initial point
*/
Line::Line(int xf, int yf, int xi, int yi){
	Line::xi = xi;
	Line::yi = yi;
	delta_x = xf - xi;
	delta_y = yf - yi;
	if (abs(delta_x) > 0){
		slope = ((float)delta_y / delta_x);
		if (fabs(slope) <= 1){
			delta = delta_x;
		}
		else{
			slope = ((float)delta_x / delta_y);
			delta = delta_y;
		}
	}
	else{
		slope = 1;
		delta = delta_y;
	}
}

/*
* calculate the element in line
* type: if type equal 0, then return x, else return y
*/
int Line::getLineElement(int type, int index){
	int x, y = 0;
	if (delta_x == 0){
		x = xi;
		y = round(slope * Sign(delta) * index) + yi;
	}
	else if (abs(delta_x) >= abs(delta_y)){
		x = xi + Sign(delta) * index;
		y = round(slope * Sign(delta) * index) + yi;
	}
	else if (abs(delta_x) < abs(delta_y)){
		x = round(slope * Sign(delta) * index) + xi;
		y = yi + Sign(delta) * index;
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
	if (angle >= 2 * M_PI) angle -= 2 * M_PI;
	if (angle < 0) angle += 2 * M_PI;
	return angle;
}

/*
* calculate the min of the sum of the two elements and return the min of sum
* mode: if mode equal 0, calculate x-directin, else if equal 1, then calculate y-direction
* height: the height of the array
* width: the width of the array
* A: input array(dist from obstacle, eight directions)
*/
int findMinOfArray(int type, int height, int width, int** A){
	int index_dir = DIR_RIGHT_UP, index_min = 0, dir_min = 0;
	if (type == iX) index_dir = DIR_LEFT_UP;
	int min = A[0][index_dir] + A[0][(index_dir + dir / 2) % dir];
	for (int i = 0; i < height; i++){
		for (int j = 0; j < 3; j++){
			if (min > A[i][index_dir + j] + A[i][((index_dir + j) + dir / 2) % dir]){
				min = A[i][index_dir + j] + A[i][((index_dir + j) + dir / 2) % dir];
				index_min = i;
				dir_min = index_dir + j;
			}
		}
	}
	LOGI("findMinOfArray: Type: %d, index_min: %d, 2 * min = %d + %d", type, index_min, A[index_min][dir_min], A[index_min][(dir_min + dir / 2) % dir]);
    if (type == iX) return (-1) * (A[index_min][dir_min] - A[index_min][(dir_min + dir / 2) % dir]) / 2;
	return (A[index_min][dir_min] - A[index_min][(dir_min + dir / 2) % dir]) / 2;
}
