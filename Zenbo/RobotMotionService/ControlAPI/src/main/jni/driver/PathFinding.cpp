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
#define X_index 0
#define Y_index 1
#define Mode_index 2
#define Dist_R 0
#define Dist_L 1
#define Dist_Up 2
#define Dist_Down 3

using namespace std;

#define LOG_TAG  "ASUS_PATH_FINDING"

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

	for (int i = 0; i < abs(mLine.delta_temp); i++) {
		x = mLine.getLineElement(X_index, i);
        y = mLine.getLineElement(Y_index, i);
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
    int size = Route[X_index].size() - 1;
    int index = 1, shift_x, shift_y;

    while (index < size){
        shift_x = 0, shift_y = 0;
        Line mLine = Line(Route[X_index][index + 1], Route[Y_index][index + 1], Route[X_index][index], Route[Y_index][index]);
        int** distance_array = NEW2D(abs(mLine.delta_temp) + 1, 4, int);
        calDistFromObstacle(Route[X_index][index + 1], Route[Y_index][index + 1],
            Route[X_index][index], Route[Y_index][index], distance_array);
        // function?
        if ((distance_array[0][Dist_R] + distance_array[0][Dist_L]) <= (distance_array[0][Dist_Up] + distance_array[0][Dist_Down])){
            shift_x = Sign(distance_array[0][Dist_R] - distance_array[0][Dist_L]) * min(dist, abs((distance_array[0][Dist_R] - distance_array[0][Dist_L]) / 2));
        }
        else if ((distance_array[0][Dist_R] + distance_array[0][Dist_L]) >= (distance_array[0][Dist_Up] + distance_array[0][Dist_Down])){
            shift_y = Sign(distance_array[0][Dist_Up] - distance_array[0][Dist_Down]) * min(dist, abs((distance_array[0][Dist_Up] - distance_array[0][Dist_Down]) / 2));
        }
        LOGI("shift_x: %d, shift_y: %d", shift_x, shift_y);
        Route[X_index][index] += shift_x;
        Route[Y_index][index] += shift_y;

        if (isLinePassObstacle(Route[X_index][index + 1], Route[Y_index][index + 1], Route[X_index][index], Route[Y_index][index])){
            int index_min = 0;
            if (shift_x != 0){
                index_min = findMinOfArray(X_index, abs(mLine.delta_temp) + 1, 4, distance_array);
                Route[X_index][index] -= shift_x - (distance_array[index_min][Dist_R] - distance_array[index_min][Dist_L]) / 2;
                Route[X_index][index + 1] += (distance_array[index_min][Dist_R] - distance_array[index_min][Dist_L]) / 2;
            }
            if (shift_y != 0){
                index_min = findMinOfArray(Y_index, abs(mLine.delta_temp) + 1, 4, distance_array);
                Route[Y_index][index] -= shift_y - (distance_array[index_min][Dist_Up] - distance_array[index_min][Dist_Down]) / 2;
                Route[Y_index][index + 1] += (distance_array[index_min][Dist_Up] - distance_array[index_min][Dist_Down]) / 2;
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
	if (Route[X_index].size() == 0) LOGI("Do A* first!");
	else{
		shiftAwayFromObstacle(Route, 8);
		int nextTwo = 2, current = 0, redundant = 0, size = 0;
		bool stop = false, obstacle = false;
		vector<int>::iterator address_begin_x = Route[X_index].begin();
		vector<int>::iterator address_begin_y = Route[Y_index].begin();
		vector<int>::iterator address_begin_mode = Route[Mode_index].begin();
		// avoid to exceed vector size after adding next, so size has to minus 2
		size = Route[X_index].size() - nextTwo;

		while (current < size){
			if (isLinePassObstacle(*(address_begin_x + current + nextTwo), *(address_begin_y + current + nextTwo),
				*(address_begin_x + current), *(address_begin_y + current))) obstacle = true;
			if (!obstacle){
				// eliminate redundant element
				redundant = current + nextTwo - 1;
				Route[X_index].erase(address_begin_x + redundant);
				Route[Y_index].erase(address_begin_y + redundant);
				Route[Mode_index].erase(address_begin_mode + redundant);
			}
			else{
				// update current to previous point
				current = current + nextTwo - 1;
			}
			// because size changes every loop, so it has to be calculated every loop
			size = Route[X_index].size() - nextTwo;
			obstacle = false;
		}
	}
	size_RelPathPt = Route[X_index].size();
	printRelSegPath("after shortcut", Route);
}

/*
* calculate the distances from obstacle of every segment route
* Route: 2D vector after getShortcut
* distArray: distances(horizontal and vertical) from obstacle
*/
void MotionPathPlan::calDistFromObstacle(int xf, int yf, int xi, int yi, int** distArray){
	int pixel, dist_R, dist_L, dist_Up, dist_Down, x, y;
	bool dist_R_flag, dist_L_flag, dist_Up_flag, dist_Down_flag;
	Line mLine = Line(xf, yf, xi, yi);

	for (int i = 0; i <= abs(mLine.delta_temp); i++) {
        x = mLine.getLineElement(X_index, i);
        y = mLine.getLineElement(Y_index, i);
		dist_R = 0, dist_L = 0, dist_Up = 0, dist_Down = 0;
		dist_R_flag = true, dist_L_flag = true, dist_Up_flag = true, dist_Down_flag = true;
		pixel = 1;
		while (pixel < 20) {
			if (isFreeSpace(x + pixel, y) && dist_R_flag) dist_R++;
			else dist_R_flag = false;
			if (isFreeSpace(x - pixel, y) && dist_L_flag) dist_L++;
			else dist_L_flag = false;
			if (isFreeSpace(x, y + pixel) && dist_Up_flag) dist_Up++;
			else dist_Up_flag = false;
			if (isFreeSpace(x, y - pixel) && dist_Down_flag) dist_Down++;
			else dist_Down_flag = false;
			pixel++;
		}

		distArray[i][Dist_R] = dist_R;
		distArray[i][Dist_L] = dist_L;
		distArray[i][Dist_Up] = dist_Up;
		distArray[i][Dist_Down] = dist_Down;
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
	Route[X_index].insert(Route[X_index].begin() + index_insert + 1, 1, x);
	Route[Y_index].insert(Route[Y_index].begin() + index_insert + 1, 1, y);
	Route[Mode_index].insert(Route[Mode_index].begin() + index_insert + 1, 1, mode);
}

/*
* to make robot move smoothly, add way-points before and after cooridor
* Route: 2D vector after calDistFromObstacle
*/
void MotionPathPlan::addWaypointForCorridor(vector < vector<int> > &Route){
	int index = 0, i_start, i_end, count_insert = 0, delta_x, delta_y;
    bool narrow_x, narrow_y, corridor_start, corridor_end, flag_start, corridor_mode;
    int size = Route[X_index].size() - 1;

	while (index < size){
		flag_start = false, corridor_mode = false, narrow_x = false, narrow_y = false, corridor_start = false, corridor_end = false;
        i_start = 0, i_end = 0, count_insert = 0;
        Line mLine = Line(Route[X_index][index + 1], Route[Y_index][index + 1], Route[X_index][index], Route[Y_index][index]);
		int** distance_array = NEW2D(abs(mLine.delta_temp) + 1, 4, int);
		calDistFromObstacle(Route[X_index][index + 1], Route[Y_index][index + 1],
			Route[X_index][index], Route[Y_index][index], distance_array);

		for (int i = 0; i <= abs(mLine.delta_temp); i++){
			if (distance_array[i][Dist_R] + distance_array[i][Dist_L] <= CorridorPixelLength) narrow_x = true;
            if (distance_array[i][Dist_Up] + distance_array[i][Dist_Down] <= CorridorPixelLength) narrow_y = true;
            if (narrow_x || narrow_y){
                // determine the start and end of the corridor
                if (!flag_start){
                    i_start = i;
                    if (i_start <= DistFromCorridor) corridor_start = true;
                    flag_start = true;
                }
                corridor_mode = true;
            }
            else{
                if (!flag_start) corridor_mode = false;
            }
            if ((distance_array[i][Dist_R] + distance_array[i][Dist_L] <= CorridorPixelLength
                || distance_array[i][Dist_Up] + distance_array[i][Dist_Down] <= CorridorPixelLength) && corridor_mode){
                i_end = i;
            }
            if (i_end + DistFromCorridor >= abs(mLine.delta_temp)) corridor_end = true;
            else corridor_end = false;
        }
		if (corridor_mode){
		    LOGI("index: %d, narrow_x: %d, narrow_y: %d, i_start: %d, i_end: %d", index, narrow_x, narrow_y, i_start, i_end);
			if (corridor_start && corridor_end) {
				Route[Mode_index][index + 1] = AvoidMode_Corridor;
			}
			else{
				int value_x = 0, value_y = 0, value_mode = 0;
                if (narrow_x) value_x = mLine.getLineElement(X_index, i_start) + (distance_array[i_start][Dist_R] - distance_array[i_start][Dist_L]) / 2;
                else value_x = mLine.getLineElement(X_index, i_start);
                if (narrow_y) value_y = mLine.getLineElement(Y_index, i_start) + (distance_array[i_start][Dist_Up] - distance_array[i_start][Dist_Down]) / 2;
                else value_y = mLine.getLineElement(Y_index, i_start);
                value_mode = AvoidMode_Normal;
				if (!corridor_start) {
					// add way-point in beginning of corridor
					insertElement(Route, index + count_insert, value_x, value_y, value_mode);
                    count_insert = count_insert + 1;
					Route[Mode_index][index + count_insert + 1] = AvoidMode_Corridor;
					LOGI("insert a point at corridor_start: direction(%d, %d), Pose(%d, %d, %d)", narrow_x, narrow_y, value_x + xStart, value_y + yStart, value_mode);
				}
				value_x = 0, value_y = 0, value_mode = 0;
				if (narrow_x) value_x = mLine.getLineElement(X_index, i_end) + (distance_array[i_end][Dist_R] - distance_array[i_end][Dist_L]) / 2;
                else value_x = mLine.getLineElement(X_index, i_end);
                if (narrow_y) value_y = mLine.getLineElement(Y_index, i_end) + (distance_array[i_end][Dist_Up] - distance_array[i_end][Dist_Down]) / 2;
                else value_y = mLine.getLineElement(Y_index, i_end);
                value_mode = AvoidMode_Corridor;
				if (!corridor_end) {
					// add way-point in beginning of corridor
					insertElement(Route, index + count_insert, value_x, value_y, value_mode);
                    count_insert = count_insert + 1;
					Route[Mode_index][index + count_insert + 1] = AvoidMode_Normal;
					LOGI("insert a point at corridor_end: direction(%d, %d), Pose(%d, %d, %d)", narrow_x, narrow_y, value_x + xStart, value_y + yStart, value_mode);
				}
			}
		}
		size = Route[X_index].size() - 1;
		mLine.release();
        delete[] distance_array;
        index = index + count_insert + 1;
	}
    size_RelPathPt = Route[X_index].size();
	checkAllPointsSafety(Route);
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
	int size = Route[X_index].size();
	for (int i = 0; i < size; i++) {
		if (!isFreeSpace(Route[X_index][i], Route[Y_index][i])) {
			for (int k = 0; k < 3 * dir; k++) {
				xdi = Route[X_index][i] + di[k];
				ydj = Route[Y_index][i] + dj[k];
				if (isFreeSpace(xdi, ydj)) {
					Route[X_index][i] = xdi;
					Route[Y_index][i] = ydj;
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
    for(int i = 0; i < Route[X_index].size(); i++)
        LOGI("%s: (%d, %d, %d)", tag, Route[X_index][i] + xStart, Route[Y_index][i] + yStart, Route[Mode_index][i]);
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
	int dx[dir] = { 1, 1, 0, -1, -1, -1, 0, 1 };
	int dy[dir] = { 0, 1, 1, 1, 0, -1, -1, -1 };
	priority_queue<node> pq[2]; // list of open (not-yet-tried) nodes
	int pqi; // pq index
	int i = 0, j = 0, x = 0, y = 0, xdx = 0, ydy = 0;
	char c;
	int gridPath[1024], gridPoint = 0;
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
			while (!(x == xStart && y == yStart))
			{
				j = dir_map[x][y];
				c = '0' + (j + dir / 2) % dir;	// Change forward direction as backward direction
				path = c + path;
				x += dx[j];
				y += dy[j];
				gridPath[gridPoint] = (j + dir / 2) % dir;
				gridPoint++;
			}

			// Route.size, Route.relPathPt
			int grid = 1, seg = 0, last_Rel_x, last_Rel_y, last_element;    // How many grid in current segment
			for (int i = (gridPoint - 2); i >= 0; i--) {
				if (i == 0 || (gridPath[i] != gridPath[i + 1])) {  // ith and (i+1)th have their own directions.
					if (seg == 0){
						last_Rel_x = 0;
						last_Rel_y = 0;
					}
					else{
						last_element = relPathPt[X_index].size() - 1;
						last_Rel_x = relPathPt[X_index][last_element];
						last_Rel_y = relPathPt[Y_index][last_element];
					}
					// relative previous point so it should be plused previous
					relPathPt[X_index].push_back(grid * dx[gridPath[i + 1]] + last_Rel_x);
					relPathPt[Y_index].push_back(grid * dy[gridPath[i + 1]] + last_Rel_y);
					relPathPt[Mode_index].push_back(AvoidMode_Normal);
					grid = 1;
					seg++;
				}
				else {  // ( gridPath[i] == gridPath[i+1]	)
					grid++;
				}
			}
			relPathPt[X_index].insert(relPathPt[X_index].begin(), 0);
			relPathPt[Y_index].insert(relPathPt[Y_index].begin(), 0);
			relPathPt[Mode_index].insert(relPathPt[Mode_index].begin(), AvoidMode_Normal);
			relPathPt[X_index].insert(relPathPt[X_index].end(), xFinish - xStart);
			relPathPt[Y_index].insert(relPathPt[Y_index].end(), yFinish - yStart);
			relPathPt[Mode_index].insert(relPathPt[Mode_index].end(), AvoidMode_Normal);
			size_RelPathPt = relPathPt[X_index].size();
			// garbage collection
			//LOGI("priority_queue size %d, %d", (int) pq[0].size(), (int) pq[1].size()); // added by Justin for debug
			delete n0;
			delete[] dir_map;  // dir_map[n][m] : map of directions
			delete[] open_nodes_map;  // open_nodes_map[n][m] : map of open (not-yet-tried) nodes
			delete[] closed_nodes_map;  // closed_nodes_map[n][m] : map of closed (tried-out) nodes
            dir_map = NULL;
            open_nodes_map = NULL;
            closed_nodes_map = NULL;
			// empty the leftover nodes
			while (!pq[pqi].empty()) pq[pqi].pop();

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
    int delta_x_target = xFinish - (Route[X_index][size_RelPathPt - 2] + xStart);
    int delta_y_target = yFinish - (Route[Y_index][size_RelPathPt - 2] + yStart);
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
            delta_x_target = xFinish - (Route[X_index][counter] + xStart);
            delta_y_target = yFinish - (Route[Y_index][counter] + yStart);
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
			delta_temp = delta_x;
		}
		else{
			slope = ((float)delta_x / delta_y);
			delta_temp = delta_y;
		}
	}
	else{
		slope = 1;
		delta_temp = delta_y;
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
		y = round(slope * Sign(delta_temp) * index) + yi;
	}
	else if (abs(delta_x) >= abs(delta_y)){
		x = xi + Sign(delta_temp) * index;
		y = round(slope * Sign(delta_temp) * index) + yi;
	}
	else if (abs(delta_x) < abs(delta_y)){
		x = round(slope * Sign(delta_temp) * index) + xi;
		y = yi + Sign(delta_temp) * index;
	}
	//LOGI("Line element(x, y): (%d, %d)", x, y);
	if (type == X_index) return x;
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
* calculate the min of the sum of the two elements and return the index of min of sum
* mode: if mode equal 0, calculate x-directin, else if equal 1, then calculate y-direction
* height: the height of the array
* width: the width of the array
* A: input array(dist from obstacle)
*/
int findMinOfArray(int mode, int height, int width, int** A){
	int index = 0, index_min = 0;
	if (mode == 1) index = 2;
	int min = A[0][index] + A[0][index + 1];
	for (int i = 0; i < height; i++){
		if (min > (A[i][index] + A[i][index + 1])){
			min = A[i][index] + A[i][index + 1];
			index_min = i;
		}
	}
    LOGI("findMinOfArray: Mode: %d, index_min: %d, min = %d + %d", mode, index_min, A[index_min][index], A[index_min][index + 1]);

	return index_min;
}
