//
// Created by gaujei on 10/30/15.
//

#ifndef ASUSBOT_PATHFINDING_H
#define ASUSBOT_PATHFINDING_H

#include <string>
#include <memory.h>
#include <stdio.h>
#include <vector>

#define NEW2D(H, W, TYPE) (TYPE **)new2d(H, W, sizeof(TYPE))
#define Android
#define DebugMode	// Some necessary information will be recorded in log.txt and path.txt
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

class MotionPathPlan {

	MotionPathPlan(){};

public:
	MotionPathPlan(int** gridmap, int height, int width);
	int Width;
	int Height;
	int size_RelPathPt;
	vector < vector<int> > relPathPt;
	int Astar(int initPose[], int targetPose[]);
	// it should be named PointProcessing including getShortcut and addWayPointForCorridor
	void getShortcut(vector < vector<int> > &Route);
	void addWaypointForCorridor(vector < vector<int> > &Route);
	int getCorrectedDoorOrientation(vector < vector<int> > &Route);
	void release();

private:
	int xStart;
    int yStart;
    float thetaStart;
    int xFinish;
    int yFinish;
    float thetaFinish;
    int** map;
    bool isFreeSpace(int x, int y);
	bool isLinePassObstacle(int xFinal, int yFinal, int xInitial, int yInitial);
	bool isClosedToObstacle(int xFinal, int yFinal, int xInitial, int yInitial);
    void shiftAwayFromObstacle(vector < vector<int> > &Route, int dist);
	void calDistFromObstacle(int xFinal, int yFinal, int xInitial, int yInitial, int** distArray);
	int getShiftedDistance(int type, int xNext, int yNext, int xCurrent, int yCurrent);
	void avoidPassingThroughObstacle(vector < vector<int> > &Route, int index, int xShiftValue, int yShiftValue);
	void eliminateUselessWaypoint(vector < vector<int> > &Route);
	void insertElement(vector < vector<int> > &Route, int iInsert, int xInsert, int yInsert, int modeInsert);
	int getAverageShiftDist(int type, int iOrdinalNum, int** distArray);
    void checkAllPointsSafety(vector < vector<int> > &Route);
    void release2DVector(vector < vector<int> > &vector2D);
    void printRelSegPath(const char* tag, vector < vector<int> > &Route);
};

class Line {
	Line(){};

public:
	Line(int xFinal, int yFinal, int xInitial, int yInitial);
	int delta;
	int xDelta;
	int yDelta;
	float slope;
	int getLineElement(int type, int index);
	void release();

private:
	int xInitial;
	int yInitial;
};

class node {
    // current position
    int xPos;
    int yPos;
    // total distance already travelled to reach the node
    int level;
    // priority=level+remaining distance estimate
    int priority;	// smaller: higher priority
    node() {}		// priviate default constructor

public:
    node(int xp, int yp, int d, int p);	// node(int xp, int yp, int d, int p)	{xPos=xp; yPos=yp; level=d; priority=p;}

    int getxPos() const {return xPos;}
    int getyPos() const {return yPos;}
    int getLevel() const {return level;}
    int getPriority() const {return priority;}

    // A*
    void updatePriority(const int & xDest, const int & yDest);

    // give better priority to going strait instead of diagonally
    void nextLevel(const int & i);

    // Estimation function for the remaining distance to the goal.
    const int & estimate(const int & xDest, const int & yDest);
};

void* new2d(int height, int width, int data_type);
float normalAngle(float angle);
int findMinOfArray(int type, int height, int width, int** A);

#endif //ASUSBOT_PATHFINDING_H
