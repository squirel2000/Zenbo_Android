//
// Created by Justin_Liang on 2016/10/17.
//
#include <iostream>
#include <string.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <iomanip>
#include <queue>
#define _USE_MATH_DEFINES
#include <math.h>
#include <fstream>
#include <sstream>
#include <memory.h>
#include "include/PathFinding.h"
#include "include/Initialization.h"
#include "include/DebugMessage.h"
#include "include/bitmap_image.hpp"
#include "DriverInterface.h"
#define LOG_TAG  "ASUS_Door_Orientation"
extern std::vector< std::vector<int> > Table;
extern _ROUTE Route;
//node* node;
// Functions for the path-finding algorithm
/*
node::node(int xp, int yp, int d, int p)
{
    xPos=xp; yPos=yp; level=d; priority=p;
}

void node::updatePriority(const int & xDest, const int & yDest) {
    priority = level + estimate(xDest, yDest)*10; //A*
}

// give better priority to going strait instead of diagonally
void node::nextLevel(const int & i) {	// i: direction
    level += (i%2==0? 10:14);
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
*/
// A-star algorithm : The route returned is a string of direction digits.
int* getCorrectedDoorOrientation(int initPose[], int targetPose[]) {
    // if dir==8
#define dir 8	// number of possible directions to go at any position
    int xStart = initPose[0], yStart = initPose[1];
    int xFinish = targetPose[0], yFinish = targetPose[1];
    float thetaStart = (float)initPose[2]/1000, thetaFinish = (float)targetPose[2]/1000;
    int dx[dir] = {1, 1, 0, -1, -1, -1, 0, 1};
    int dy[dir] = {0, 1, 1, 1, 0, -1, -1, -1};
    std::priority_queue<node> pq[2]; // list of open (not-yet-tried) nodes
    int pqi; // pq index
    node* n0;
    node* m0;
    int i = 0, j = 0, x = 0, y = 0, xdx = 0, ydy = 0;
    char c;
    int gridPath[512], gridPoint = 0;
    int ResetStartPoint = -20, EndPointOutOfMap = -22, ResetEndPoint = -19, StartPointOutOfMap = -23;
    static int result[2] = {0, 0};
    pqi = 0;

    std::vector <int> Tmp_x;
	std::vector <int> Tmp_y;
	std::vector <int> Tmp_mode;
	std::vector <int>::iterator it;

    // Load the map from a grip map file, map.txt, in which the number '1' indicates an obstacle and '0' is free space
    // std::vector< std::vector<int> > Table = readIn2dData( _FilePath );
    // Convert the vector table to a 2D array
    int m = Table.size();			// Table width
    int n = Table[0].size();		// Table height
    LOGI("m: %d, n: %d", m,n);
    // Allocate dynamic 2d map[width][height] [x,y]
    std::vector <std::vector<int> > map;
    map = Table;
    //int ** map = new int*[n];
    int ** dir_map = new int*[n];			// dir_map[n][m] : map of directions
    int ** open_nodes_map = new int*[n];	// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
    int ** closed_nodes_map = new int*[n];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
    for (int x = 0; x < n; ++x) {			// n = width
        //map[x] = new int[m];				// m = height
        dir_map[x] = new int[m];
        open_nodes_map[x] = new int[m];
        closed_nodes_map[x] = new int[m];
    }

    // initialize structure elements

    Route.sizeSeg = 0;
    memset(Route.relPathPt, 0, sizeof(Route.relPathPt));
    LOGI("NativeGetCorrectedDoorOrientation: initial");
    // fill in the data from vector::table[height][width]

    for (int y = 0; y < m; ++y) {
        for (int x = 0; x < n; ++x) {
            //map[x][y] = Table[y][x];	// int map[n][m];
            //LOGI("y: %d, x: %d", y, x);
            //map[x][y] = Table[x][y];
            dir_map[x][y] = 0;
            open_nodes_map[x][y] = 0;
            closed_nodes_map[x][y] = 0;
            // cout << closed_nodes_map[x][y] << " ";
        }
        // cout << endl;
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
        //LOGI("NativeGoFromAToB: Check point");
        if( xStart > n || yStart > m || xStart < 0 || yStart < 0){
            result[0] = StartPointOutOfMap;
            return result;
        }else if( xFinish > n || yFinish > m || xFinish < 0 || yFinish < 0){
            result[0] = EndPointOutOfMap;
            return result;
        }else if(map[xStart][yStart] == 1) {
            result[0] = ResetStartPoint;
            return result;
        }else if(map[xFinish][yFinish] == 1){
            result[0] = ResetEndPoint;
            return result;
        }else {
            result[0] = 0;
            result[1] = 0;
            result[2] = 0;
            if (x == xFinish && y == yFinish) {
                // Extract the path from finish to start by following the directions
                std::string path = "";
                while (!(x == xStart && y == yStart)) {
                    j = dir_map[x][y];
                    c = '0' +
                        (j + dir / 2) % dir;    // Change forward direction as backward direction
                    path = c + path;
                    x += dx[j];
                    y += dy[j];
                    gridPath[gridPoint] = (j + dir / 2) % dir;  // direction
                    gridPoint++;
                }
                LOGI("NativeGoFromAToB: start relPath");
                // Route.size, Route.relPathPt
                int grid = 1, seg = 1;    // How many grid in current segment
                int *relPathPt = new int[2 * gridPoint];        // relative path in x- and y-axis (unit: grid point)
                int *shortCut = new int[2 * gridPoint];
                for (int i = (gridPoint - 2); i >= 0; i--) {
                    if (i == 0 || (gridPath[i] != gridPath[i + 1])) {  // ith and (i+1)th have their own directions.
                        if (seg == 1) {
                            Route.relPathPt[0][0] = grid * dx[gridPath[i + 1]];    // direction along x-axis direction
                            Route.relPathPt[1][0] = grid * dy[gridPath[i + 1]];    // direction along y-axis direction
                        }
                        else {
                            Route.relPathPt[0][seg - 1] = grid * dx[gridPath[i + 1]] + Route.relPathPt[0][seg - 2];
                            Route.relPathPt[1][seg - 1] = grid * dy[gridPath[i + 1]] + Route.relPathPt[1][seg - 2];        // direction along x-axis direction
                        }
                        grid = 1;
                        seg++;
                    }
                    else {    // ( gridPath[i] == gridPath[i+1]	)
                        grid++;
                    }
                }
                Route.relPathPt[0][seg - 1] = xFinish - xStart; // distance relative to start point
                Route.relPathPt[1][seg - 1] = yFinish - yStart;
                Route.sizeSeg = seg;
                LOGI("NativeGoFromAToB: seg: %d",seg);
                // calculate startPose.theta
                for(int i = 0; i < seg; i++){
                    LOGI("Route.relPathPtX: %d, Route.relPathPtY: %d", Route.relPathPt[0][i], Route.relPathPt[1][i]);
                }
                /*
                int delta_x_start = (Route.relPathPt[0][0] + xStart) - xStart;
                int delta_y_start = (Route.relPathPt[1][0] + yStart) - yStart;
                float angle_start = atan2(delta_y_start, delta_x_start);
                //if(thetaStart < 0) thetaStart = thetaStart + 2*M_PI;
                LOGI("angle_start: %3.3f, thetaStart: %3.3f", angle_start, (float)thetaStart);
                LOGI("abs(angle_start - thetaStart): %3.3f", (float)(fabs(angle_start - thetaStart)));
                if (cos(thetaStart) == 0){
                    if(delta_y_start == 0){ // slope = 0
                        delta_x_start = (Route.relPathPt[0][1] + xStart) - xStart;
                        delta_y_start = (Route.relPathPt[1][1] + yStart) - yStart;
                    }
                }else if(cos(thetaStart) == 1 || cos(thetaStart) == -1){
                    if(delta_x_start == 0){
                        delta_x_start = (Route.relPathPt[0][1] + xStart) - xStart;
                        delta_y_start = (Route.relPathPt[1][1] + yStart) - yStart;
                    }
                }else if(fabs(angle_start - thetaStart) <= 1.1*M_PI_2){
                    delta_x_start = (Route.relPathPt[0][1] + xStart) - xStart;
                    delta_y_start = (Route.relPathPt[1][1] + yStart) - yStart;
                }
                angle_start = atan2(delta_y_start, delta_x_start);
                //if(angle_start < 0) angle_start = angle_start + 2*M_PI;
                //if(angle_start >= 2*M_PI) angle_start = angle_start - 2*M_PI;
                LOGI("x: %d, y: %d, angle_start: %3.3f", delta_x_start, delta_y_start, angle_start);
                //if(abs(abs(angle_start - thetaStart) - M_PI_2) < 5*M_PI/180) result[1] = 1;
                if(fabs(angle_start - thetaStart) > M_PI_2) result[1] = 1;
                else result[1] = -1;
                */
                // calculate targetPose.theta
                int delta_x_target = xFinish - (Route.relPathPt[0][seg - 2] + xStart);
                int delta_y_target = yFinish - (Route.relPathPt[1][seg - 2] + yStart);
                float angle_target = atan2(delta_y_target, delta_x_target);
                //if(thetaFinish < 0) thetaFinish = thetaFinish + 2*M_PI;
                LOGI("angle_target: %3.3f, thetaFinish: %3.3f", angle_target, (float)thetaFinish);
                LOGI("abs(angle_target - thetaFinish): %3.3f", (float)(fabs(angle_target - thetaFinish)));
                if (cos(thetaFinish) == 0){
                    if(delta_y_target == 0){
                        delta_x_target = xFinish - (Route.relPathPt[0][seg - 3] + xStart);
                        delta_y_target = yFinish - (Route.relPathPt[1][seg - 3] + yStart);
                    }
                }else if(cos(thetaFinish) == 1 || cos(thetaFinish) == -1){
                    if(delta_x_target == 0){
                        delta_x_target = xFinish - (Route.relPathPt[0][seg - 3] + xStart);
                        delta_y_target = yFinish - (Route.relPathPt[1][seg - 3] + yStart);
                    }
                }else if(fabs(angle_target - thetaFinish) >= 1.1*M_PI_2){
                    delta_x_target = xFinish - (Route.relPathPt[0][seg - 3] + xStart);
                    delta_y_target = yFinish - (Route.relPathPt[1][seg - 3] + yStart);
                }
                angle_target = atan2(delta_y_target, delta_x_target);
                //if(angle_target < 0) angle_target = angle_target + 2*M_PI;
                //if(angle_target >= 2*M_PI) angle_target = angle_target - 2*M_PI;
                LOGI("x: %d, y: %d, angle_target: %3.3f", delta_x_target, delta_y_target,angle_target);
                //if(abs(abs(angle_target - thetaFinish) - M_PI_2) < 5*M_PI/180) result[2] = 1;
                if(fabs(angle_target - thetaFinish) < M_PI_2) result[1] = 1;
                else result[1] = -1;
                // garbage collection
                delete n0;
                // empty the leftover nodes
                while (!pq[pqi].empty()) pq[pqi].pop();
#ifdef DebugMode
                std::ofstream LogFile;
                LogFile.open( _LogFile, std::ios::out | std::ios::app); //write and append the data
                if (LogFile.is_open())
                {
                    LogFile << path.data() << "\n";
                    LogFile.close();
                }

                std::ofstream LogPath;
                LogPath.open( _LogPath );
                if (LogPath.is_open())
                {
                    for (int i = 0; i < (Route.sizeSeg); i++) {
                        LogPath << Route.relPathPt[0][i] << " ";
                        LogPath << Route.relPathPt[1][i] << "\n";
                    }
                    LogPath.close();
                }
#endif
                return result; // return (path.c_str());
            }
        }
        // generate moves (child nodes) in all possible directions

        for( i=0; i<dir; i++ ){
        //LOGI("NativeGoFromAToB: for( i=0; i<dir; i++ )");
            xdx = x + dx[i];
            ydy = y + dy[i];
            if(!(xdx<0 || xdx>n-1 || ydy<0 || ydy>m-1 || map[xdx][ydy]==1
                 || closed_nodes_map[xdx][ydy]==1))
            {
                // generate a child node
                m0=new node( xdx, ydy, n0->getLevel(),
                             n0->getPriority());
                m0->nextLevel(i);
                m0->updatePriority(xFinish, yFinish);

                // if it is not in the open list then add into that
                if(open_nodes_map[xdx][ydy]==0)
                {
//                    LOGI("NativeGoFromAToB: pathFind if(open_nodes_map[xdx][ydy]==0)");
                    open_nodes_map[xdx][ydy]=m0->getPriority();
                    pq[pqi].push(*m0);
                    // mark its parent node direction
                    dir_map[xdx][ydy]=(i+dir/2)%dir;
                }
                else if(open_nodes_map[xdx][ydy]>m0->getPriority())
                {
                    // update the priority info
                    open_nodes_map[xdx][ydy]=m0->getPriority();
                    // update the parent direction info
                    dir_map[xdx][ydy]=(i+dir/2)%dir;
                    // replace the node
                    // by emptying one pq to the other one
                    // except the node to be replaced will be ignored
                    // and the new node will be pushed in instead
                    while(!(pq[pqi].top().getxPos()==xdx &&
                            pq[pqi].top().getyPos()==ydy))
                    {
                        pq[1-pqi].push(pq[pqi].top());
                        pq[pqi].pop();
                    }
                    pq[pqi].pop(); // remove the wanted node

                    // empty the larger size pq to the smaller one
                    if(pq[pqi].size()>pq[1-pqi].size()) pqi=1-pqi;
                    while(!pq[pqi].empty())
                    {
                        pq[1-pqi].push(pq[pqi].top());
                        pq[pqi].pop();
                    }
                    pqi=1-pqi;
                    pq[pqi].push(*m0); // add the better node instead
                }
                else delete m0; // garbage collection
            }
        }
        delete n0; // garbage collection
    }
    // Garbage collection
    for (int i = 0; i < n; i++) {
        //delete[] map[i];
        delete[] dir_map[i];			// dir_map[n][m] : map of directions
        delete[] open_nodes_map[i];		// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
        delete[] closed_nodes_map[i];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
    }
    //delete[] map;
    delete[] dir_map;
    delete[] open_nodes_map;
    delete[] closed_nodes_map;

   // std::string path = "No route found!";
    return result;	// return (path.c_str()); // no route found
}
