//
// Created by gaujei on 10/30/15.
//
#include <iostream>
#include <string.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>

// Added by Ting-Ying
#include <iomanip>
#include <queue>
#include <vector>
#include <math.h>
#include <fstream>
#include <sstream>
#include <memory.h>

#include "include/PathFinding.h"
#include "include/Initialization.h"
#include "include/DebugMessage.h"
#include "include/bitmap_image.hpp"
#include "DriverInterface.h"
#define Sign(x)  ((x>=0)?((x>0)?1:0):-1)
#define CorridorPixelLength 12
//#include <android/log.h>
#define LOG_TAG  "ASUS_PATH_FINDING"
extern std::vector< std::vector<int> > Table;
extern _ROUTE Route;

// Functions for the path-finding algorithm
/*
node::node(int xp, int yp, int d, int p) {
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
// Added by Ting-Ying
// A-star algorithm : The route returned is a string of direction digits.
_ROUTE pathFind2(int initPose[], int targetPose[]) {
    // if dir==8
#define dir 8	// number of possible directions to go at any position
    int xStart = initPose[0] - 1, yStart = initPose[1] - 1;
    int xFinish = targetPose[0] - 1, yFinish = targetPose[1] - 1;
    int dx[dir] = {1, 1, 0, -1, -1, -1, 0, 1};
    int dy[dir] = {0, 1, 1, 1, 0, -1, -1, -1};
    int di[2*dir] = { 2, 2 ,2, 1, 0, -1, -2, -2, -2, -2, -2, -1,  0,  1,  2,  2 };
    int dj[2*dir] = { 0, 1, 2, 2, 2,  2,  2,  1,  0, -1, -2, -2, -2, -2, -2, -1 };
//    static std::priority_queue<node> pq[2]; // list of open (not-yet-tried) nodes
//    static int pqi; // pq index
//    static node* n0;
//    static node* m0;
//    static int i = 0, j = 0, x = 0, y = 0, xdx = 0, ydy = 0;
//    static char c;
    std::priority_queue<node> pq[2]; // list of open (not-yet-tried) nodes
    int pqi; // pq index
    node* n0;
    node* m0;
    int i = 0, j = 0, x = 0, y = 0, xdx = 0, ydy = 0;
    char c;
    int gridPath[512], gridPoint = 0;
    int ResetStartPoint = 256, EndPointOutOfMap = 257, ResetEndPoint = 258, StartPointOutOfMap = 259;
    int AvoidMode_Normal = 1, AvoidMode_Corridor = 4;
    pqi = 0;

    std::vector <int> Tmp_x;
	std::vector <int> Tmp_y;
	std::vector <int> Tmp_mode;
	std::vector <int>::iterator it;

    // Load the map from a grip map file, map.txt, in which the number '1' indicates an obstacle and '0' is free space
    // std::vector< std::vector<int> > Table = readIn2dData( _FilePath );
    // Convert the vector table to a 2D array
    int m = Table.size();			// vertical size of the map (y-axis) row number
    int n = Table[0].size();		// horizontal size of the map (x-axis) column number

    // Allocate dynamic 2d map[width][height] [x,y]
    int ** map = new int*[n];
    int ** dir_map = new int*[n];			// dir_map[n][m] : map of directions
    int ** open_nodes_map = new int*[n];	// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
    int ** closed_nodes_map = new int*[n];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
    for (int x = 0; x < n; ++x) {			// n = width
        map[x] = new int[m];				// m = height
        dir_map[x] = new int[m];
        open_nodes_map[x] = new int[m];
        closed_nodes_map[x] = new int[m];
    }

    // initialize structure elements
//    Route = { 0, {0}, 0, {0}, 0, {0}};
    Route.sizeSeg = 0;
    Route.sizeNewSeg = 0;
    Route.TmpSize = 0;
    memset(Route.relPathPt, 0, sizeof(Route.relPathPt));
    memset(Route.shortCut, 0, sizeof(Route.shortCut));
    memset(Route.Tmp, 0, sizeof(Route.Tmp));
    LOGI("NativeGoFromAToB: initial");
    // fill in the data from vector::table[height][width]
    for (int y = 0; y < m; ++y) {
        for (int x = 0; x < n; ++x) {
            map[x][y] = Table[y][x];	// int map[n][m];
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
            Route.sizeNewSeg = StartPointOutOfMap;
            return Route;
        }else if( xFinish > n || yFinish > m || xFinish < 0 || yFinish < 0){
            Route.sizeNewSeg = EndPointOutOfMap;
            return Route;
        }else if(map[xStart][yStart] == 1) {
            Route.sizeNewSeg = ResetStartPoint;
            return Route;
        }else if(map[xFinish][yFinish] == 1){
            Route.sizeNewSeg = ResetEndPoint;
            return Route;
        }else {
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

                    for (int i = 0; i < Route.sizeSeg - 1; i++){
                        Route.relPathPt[2][i] = AvoidMode_Normal;
                    }

                    // Shift the points from the obstacles and determine the mode
                    for (int i = 0; i < seg; i++) {
                        int x_abs = Route.relPathPt[0][i] + xStart;
                        int y_abs = Route.relPathPt[1][i] + yStart;
                        Route.relPathPt[2][seg - 1] = 1;
                        int temp_x = 0, temp_y = 0, unit_pixel = 1;
                        while (unit_pixel < 5 && i < seg - 1){
                            if (x_abs + unit_pixel < n){
                                if (map[x_abs + unit_pixel][y_abs] == 0){
                                    temp_x++;
                                }
                            }
                            if (x_abs - unit_pixel > 0){
                                if (map[x_abs - unit_pixel][y_abs] == 0){
                                    temp_x--;
                                }
                            }
                            if (y_abs + unit_pixel < m){
                                if (map[x_abs][y_abs + unit_pixel] == 0){
                                    temp_y++;
                                }
                            }
                            if (y_abs - unit_pixel > 0){
                                if (map[x_abs][y_abs - unit_pixel] == 0){
                                    temp_y--;
                                }
                            }
                            unit_pixel++;
                        }
                        Route.Tmp[0][i+1] = Route.relPathPt[0][i] + temp_x;
                        Route.Tmp[1][i+1] = Route.relPathPt[1][i] + temp_y;
                        Route.Tmp[2][i+1] = Route.relPathPt[2][i];
                        //Route.Tmp[2][i + 1] = 1;
                        Route.Tmp[3][i+1] = Route.relPathPt[3][i];
                        Tmp_x.push_back(Route.Tmp[0][i + 1]);
                        Tmp_y.push_back(Route.Tmp[1][i + 1]);
                        Tmp_mode.push_back(Route.Tmp[2][i + 1]);
                    }
                    Tmp_x.insert(Tmp_x.begin(), 1, 0);
                    Tmp_y.insert(Tmp_y.begin(), 1, 0);
                    Tmp_mode.insert(Tmp_mode.begin(), 1, 0);
                    Route.TmpSize = seg + 1;

                    // Determine the mode (normal or corridor)
                    int index_Tmp = 0, flag_TmpX, flag_TmpY, flag_Start, k_Start, k_End, flag_EndCor, flag_StartCor;
                    float slope_Tmp;
                    int count_Insert = 0;
                    while (index_Tmp < Route.TmpSize - 1) {
                        int delta_x_Tmp = Route.Tmp[0][index_Tmp + 1] - Route.Tmp[0][index_Tmp];
                        int delta_y_Tmp = Route.Tmp[1][index_Tmp + 1] - Route.Tmp[1][index_Tmp];
                        int x_Tmp = 0, y_Tmp = 0, Mode_Tmp = 0, pixel_Tmp, count_L, count_R, count_Up, count_Down;
                        int count_L_min = 0, count_R_min = 0, count_Up_min = 0, count_Down_min = 0;
                        int flag_TmpL = 0, flag_TmpR = 0, flag_TmpUp = 0, flag_TmpDown = 0;
                        int count_R_flag, count_L_flag, count_Up_flag, count_Down_flag;
                        int delta_temp = 0;
                        k_Start = 0, k_End = 0, flag_Start = 0, flag_EndCor = 0, flag_StartCor = 0, flag_TmpX = 0, flag_TmpY = 0;
                        if (delta_x_Tmp != 0){
                            slope_Tmp = ((float)delta_y_Tmp / delta_x_Tmp);
                            delta_temp = delta_x_Tmp;
                        }
                        else{
                            slope_Tmp = 1;
                            delta_temp = delta_y_Tmp;
                        }
                        for (int k = 0; k < abs(delta_temp) + 1; k++){
                            if (delta_x_Tmp != 0){
                                x_Tmp = Route.Tmp[0][index_Tmp] + Sign(delta_temp)*k;
                            }
                            else{
                                x_Tmp = Route.Tmp[0][index_Tmp];
                            }
                            y_Tmp = Route.Tmp[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k;
                            count_L = 0, count_R = 0, count_Up = 0, count_Down = 0, pixel_Tmp = 1;
                            count_R_flag = 0, count_L_flag = 0, count_Up_flag = 0, count_Down_flag = 0;
                            while (pixel_Tmp < 20) {
                                if (x_Tmp + xStart + pixel_Tmp < n) {
                                    if (map[x_Tmp + xStart + pixel_Tmp][y_Tmp + yStart] == 0 && count_R_flag == 0) {
                                        count_R++;
                                    }
                                    else{
                                        count_R_flag = 1;
                                    }
                                }
                                if (x_Tmp + xStart - pixel_Tmp > 0) {
                                    if (map[x_Tmp + xStart - pixel_Tmp][y_Tmp + yStart] == 0 && count_L_flag == 0) {
                                        count_L++;
                                    }
                                    else{
                                        count_L_flag = 1;
                                    }
                                }
                                if (y_Tmp + yStart + pixel_Tmp < m) {
                                    if (map[x_Tmp + xStart][y_Tmp + yStart + pixel_Tmp] == 0 && count_Up_flag == 0) {
                                        count_Up++;
                                    }
                                    else{
                                        count_Up_flag = 1;
                                    }
                                }
                                if (y_Tmp + yStart - pixel_Tmp > 0) {
                                    if (map[x_Tmp + xStart][y_Tmp + yStart - pixel_Tmp] == 0 && count_Down_flag == 0) {
                                        count_Down++;
                                    }
                                    else{
                                        count_Down_flag = 1;
                                    }
                                }
                                pixel_Tmp++;
                            }
                            if ((((count_L + count_R) <= CorridorPixelLength) || ((count_Up + count_Down) <= CorridorPixelLength))) {
                                if (count_L + count_R <= CorridorPixelLength) flag_TmpX = 1;
                                if (count_Up + count_Down <= CorridorPixelLength) flag_TmpY = 1;
                                if (flag_Start == 0){
                                    k_Start = k;
                                    if (k_Start < 2) flag_StartCor = 1;
                                    flag_Start = 1;
                                    count_L_min = count_L;
                                    count_R_min = count_R;
                                    count_Up_min = count_Up;
                                    count_Down_min = count_Down;
                                }
                                k_End = k;
                                if (k_End >= abs(delta_temp)) flag_EndCor = 1;
                                if (count_L_min > count_L) count_L_min = count_L;
                                if (count_R_min > count_R) count_R_min = count_R;
                                if (count_Up_min > count_Up) count_Up_min = count_Up;
                                if (count_Down_min > count_Down) count_Down_min = count_Down;
                                Mode_Tmp = 1;
                                //break;
                            }
                            else {
                                if (flag_Start == 0) Mode_Tmp = 0;
                            }
                        }
                        if (Mode_Tmp > 0) {
                            if (flag_TmpX == 1) {
                                // If start and target point are in corridor, no way-point! Let mode of next point is corridor
                                if (flag_StartCor == 1 && flag_EndCor == 1){
                                    Tmp_x[index_Tmp + count_Insert] = Route.Tmp[0][index_Tmp + 1] + (count_R_min - count_L_min) / 2;
                                    Tmp_mode[index_Tmp + count_Insert + 1] = AvoidMode_Corridor;
                                }
                                // If the start point is far from corridor less than 10cm, no way-point in front of corridor!
                                else if (flag_StartCor == 1){
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[0][index_Tmp] + (count_R_min - count_L_min) / 2);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_End);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Corridor);
                                    count_Insert = count_Insert + 1;
                                }
                                // If target point is still in corridor, no way-point in corridor
                                else if (flag_EndCor == 1){
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[0][index_Tmp + 1] + (count_R_min - count_L_min) / 2);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_Start);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                                    Tmp_mode[index_Tmp + count_Insert + 2] = AvoidMode_Corridor;
                                    count_Insert = count_Insert + 1;
                                }
                                else{
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[0][index_Tmp] + (count_R_min - count_L_min) / 2);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_Start);
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 2, 1, Route.Tmp[0][index_Tmp + 1] + (count_R_min - count_L_min) / 2);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 2, 1, Route.Tmp[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_End);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 2, AvoidMode_Corridor);
                                    count_Insert = count_Insert + 2;
                                }
                                //Route.Tmp[3][index_Tmp] = 1;
                            }
                            if (flag_TmpY == 1) {
                                // If start and target point are in corridor, no way-point! Let mode of next point is corridor
                                if (flag_StartCor == 1 && flag_EndCor == 1){
                                    Tmp_y[index_Tmp + count_Insert] = Route.Tmp[1][index_Tmp + 1] + (count_Up_min - count_Down_min) / 2;
                                    Tmp_mode[index_Tmp + count_Insert + 1] = AvoidMode_Corridor;
                                }
                                // If the start point is far from corridor less than 10cm, no way-point in front of corridor!
                                else if (flag_StartCor == 1){
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[0][index_Tmp] + Sign(delta_temp)*k_End);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[1][index_Tmp] + (count_Up_min - count_Down_min) / 2);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Corridor);
                                    count_Insert = count_Insert + 1;
                                }
                                // If target point is still in corridor, no way-point in corridor
                                else if (flag_EndCor == 1){
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[0][index_Tmp] + Sign(delta_temp)*k_Start);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[1][index_Tmp + 1] + (count_Up_min - count_Down_min) / 2);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                                    Tmp_mode[index_Tmp + count_Insert + 2] = AvoidMode_Corridor;
                                    count_Insert = count_Insert + 1;
                                }
                                else{
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[0][index_Tmp] + Sign(delta_temp)*k_Start);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.Tmp[1][index_Tmp] + (count_Up_min - count_Down_min) / 2);
                                    Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 2, 1, Route.Tmp[0][index_Tmp] + Sign(delta_temp)*k_End);
                                    Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 2, 1, Route.Tmp[1][index_Tmp + 1] + (count_Up_min - count_Down_min) / 2);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                                    Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 2, AvoidMode_Corridor);
                                    count_Insert = count_Insert + 2;
                                }
                            }
                        }
                        index_Tmp++;
                    }

                    for (int i = 0; i < Tmp_x.size(); i++){
                        Route.Tmp[0][i] = Tmp_x[i];
                        Route.Tmp[1][i] = Tmp_y[i];
                        Route.Tmp[2][i] = Tmp_mode[i];
                    }
                    Route.TmpSize = Tmp_x.size();

                    // Calculate the shortcut
                    int i_shortcut = 1, stop_shortcut = 0, j_shortcut = 0, obstacle_shortcut = 0, temp_shortcut = 0, index_shortcut = 0, flag_shortcut = 0;
                    int x, y, delta_temp_shortcut;
                    float slope_shortcut;
                    while (index_shortcut < Route.TmpSize - 1 && stop_shortcut == 0) {
                        while (stop_shortcut == 0 && flag_shortcut == 0) {
                            int delta_x_shortcut = Route.Tmp[0][index_shortcut + i_shortcut] - Route.shortCut[0][j_shortcut];
                            int delta_y_shortcut = Route.Tmp[1][index_shortcut + i_shortcut] - Route.shortCut[1][j_shortcut];
                            int C_L_shortcut, C_R_shortcut, C_Up_shortcut, C_Down_shortcut, pixel_shortcut;
                            if (delta_x_shortcut != 0){
                                slope_shortcut = (float)delta_y_shortcut / delta_x_shortcut;
                                delta_temp_shortcut = delta_x_shortcut;
                            }
                            else{
                                slope_shortcut = 1;
                                delta_temp_shortcut = delta_y_shortcut;
                            }
                            for (int k = 0; k < abs(delta_temp_shortcut); k++){
                                if (delta_x_shortcut != 0){
                                    x = Route.shortCut[0][j_shortcut] + Sign(delta_temp_shortcut)*k;
                                }
                                else{
                                    x = Route.shortCut[0][j_shortcut];
                                }
                                y = Route.shortCut[1][j_shortcut] + Sign(delta_temp_shortcut)*slope_shortcut*k;
                                if (map[x + xStart][y + yStart] == 1) obstacle_shortcut = 1;
                            }
                            if (obstacle_shortcut == 0) {
                                if (Route.Tmp[2][index_shortcut + i_shortcut] == 1){
                                    if (Route.Tmp[2][index_shortcut + i_shortcut + 1] == AvoidMode_Corridor){
                                        // do not do shortcut
                                        index_shortcut = index_shortcut + i_shortcut;
                                        Route.shortCut[0][j_shortcut + 1] = Route.Tmp[0][index_shortcut];
                                        Route.shortCut[1][j_shortcut + 1] = Route.Tmp[1][index_shortcut];
                                        Route.shortCut[2][j_shortcut + 1] = Route.Tmp[2][index_shortcut];
                                        index_shortcut = index_shortcut + 1;
                                        Route.shortCut[0][j_shortcut + 2] = Route.Tmp[0][index_shortcut];
                                        Route.shortCut[1][j_shortcut + 2] = Route.Tmp[1][index_shortcut];
                                        Route.shortCut[2][j_shortcut + 2] = Route.Tmp[2][index_shortcut];
                                        j_shortcut = j_shortcut + 1;
                                        i_shortcut = 1;
                                        flag_shortcut = 1;
                                    }
                                    else{
                                        i_shortcut++;
                                    }
                                }
                                else{
                                    // because of AvoidMode_Corridor, do not do shortcut
                                    index_shortcut = index_shortcut + i_shortcut;
                                    Route.shortCut[0][j_shortcut + 1] = Route.Tmp[0][index_shortcut];
                                    Route.shortCut[1][j_shortcut + 1] = Route.Tmp[1][index_shortcut];
                                    Route.shortCut[2][j_shortcut + 1] = Route.Tmp[2][index_shortcut];
                                    i_shortcut = 1;
                                    flag_shortcut = 1;
                                }
                                if (index_shortcut + i_shortcut > Route.TmpSize - 1) {
                                    Route.shortCut[0][j_shortcut + 1] = Route.Tmp[0][Route.TmpSize - 1];
                                    Route.shortCut[1][j_shortcut + 1] = Route.Tmp[1][Route.TmpSize - 1];
                                    Route.shortCut[2][j_shortcut + 1] = Route.Tmp[2][Route.TmpSize - 1];
                                    stop_shortcut = 1;
                                }
                            }
                            else {
                                // go back to previous point
                                index_shortcut = index_shortcut + i_shortcut - 1;
                                Route.shortCut[0][j_shortcut + 1] = Route.Tmp[0][index_shortcut];
                                Route.shortCut[1][j_shortcut + 1] = Route.Tmp[1][index_shortcut];
                                Route.shortCut[2][j_shortcut + 1] = Route.Tmp[2][index_shortcut];
                                Route.shortCut[3][j_shortcut + 1] = Route.Tmp[3][index_shortcut];
                                /*if (Route.shortCut[0][j_shortcut + 1] == Route.shortCut[0][j_shortcut] && Route.shortCut[1][j_shortcut + 1] == Route.shortCut[1][j_shortcut]){
                                    j_shortcut = j_shortcut - 1;
                                }*/
                                i_shortcut = 1;
                                flag_shortcut = 1;
                            }
                        }
                        flag_shortcut = 0;
                        obstacle_shortcut = 0;
                        j_shortcut++;
                    }
                    Route.sizeNewSeg = j_shortcut;
                    LOGI("NativeGoFromAToB:  j_shortcut = %d",j_shortcut);
                    // garbage collection
                    delete n0;
                    // Garbage collection
                    for (int i = 0; i < n; i++) {
                        if(map[i] != NULL) delete[] map[i];
                        if(dir_map[i] != NULL) delete[] dir_map[i];			// dir_map[n][m] : map of directions
                        if(open_nodes_map[i] != NULL) delete[] open_nodes_map[i];		// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
                        if(closed_nodes_map[i] != NULL) delete[] closed_nodes_map[i];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
                    }
                    delete[] map;
                    delete[] dir_map;
                    delete[] open_nodes_map;
                    delete[] closed_nodes_map;
                    map = NULL;
                    dir_map = NULL;
                    open_nodes_map = NULL;
                    closed_nodes_map = NULL;
                    std::vector<int>().swap(Tmp_x);
                    std::vector<int>().swap(Tmp_y);
                    std::vector<int>().swap(Tmp_mode);
                    std::vector<std::vector<int> >().swap(Table);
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
                    for (int i = 0; i < (Route.sizeNewSeg); i++) {
                        LogPath << Route.shortCut[0][i] << " ";
                        LogPath << Route.shortCut[1][i] << "\n";
                    }
                    LogPath.close();
                }
    #endif
                return Route; // return (path.c_str());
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
        if(map[i] != NULL) delete[] map[i];
        if(dir_map[i] != NULL) delete[] dir_map[i];			// dir_map[n][m] : map of directions
        if(open_nodes_map[i] != NULL) delete[] open_nodes_map[i];		// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
        if(closed_nodes_map[i] != NULL) delete[] closed_nodes_map[i];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
    }
    delete[] map;
    delete[] dir_map;
    delete[] open_nodes_map;
    delete[] closed_nodes_map;
    map = NULL;
    dir_map = NULL;
    open_nodes_map = NULL;
    closed_nodes_map = NULL;
    std::vector<int>().swap(Tmp_x);
    std::vector<int>().swap(Tmp_y);
    std::vector<int>().swap(Tmp_mode);
   // std::string path = "No route found!";
    return Route;	// return (path.c_str()); // no route found
}
