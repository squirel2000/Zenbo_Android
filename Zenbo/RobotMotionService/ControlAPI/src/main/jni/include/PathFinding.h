//
// Created by gaujei on 10/30/15.
//

#ifndef ASUSBOT_PATHFINDING_H
#define ASUSBOT_PATHFINDING_H

#include <string>
#include <memory.h>
#include <stdio.h>
#include <vector>
#define Android
#define DebugMode	// Some necessary information will be recorded in log.txt and path.txt
using namespace std;

class MotionPathPlan {

	MotionPathPlan(){};

public:
	MotionPathPlan(int** gridmap, int height, int width);
	int getHeight(){ return Height; }
    int getWidth(){ return Width; }
    int getRouteSize(){ return size_RelPathPt; }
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
    int Width;
    int Height;
    int size_RelPathPt;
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

#endif //ASUSBOT_PATHFINDING_H
