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
#define dir 8	// number of possible directions to go at any position
#define Sign(x)  ((x>=0)?((x>0)?1:0):-1)
#define CorridorPixelLength 12
#define AvoidMode_Normal 1
#define AvoidMode_Corridor 4
#define _USE_MATH_DEFINES
//#include <android/log.h>
#define LOG_TAG  "ASUS_PATH_FINDING"
extern std::vector< std::vector<int> > map;
_ROUTE Route;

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

// Added by Ting-Ying
// A-star algorithm : The route returned is a string of direction digits.
_ROUTE pathFind(int initPose[], int targetPose[]) {
    Route.sizeNewSeg = 0;
    memset(Route.shortCut, 0, sizeof(Route.shortCut));
    int height = map.size();	    // map height (y-axis)
    int width = map[0].size();		// map width (x-axis)
    int xStart = initPose[0], yStart = initPose[1];
    int xFinish = targetPose[0], yFinish = targetPose[1];
    // to check pixel in 5x5 is free space
    int di[3 * dir] = { 1, 1, 0, -1, -1, -1, 0, 1, 2, 2, 2, 1, 0, -1, -2, -2, -2, -2, -2, -1, 0, 1, 2, 2 };
    int dj[3 * dir] = { 0, 1, 1, 1, 0, -1, -1, -1, 0, 1, 2, 2, 2, 2, 2, 1, 0, -1, -2, -2, -2, -2, -2, -1 };
    AstarPathFinding(xStart, yStart, xFinish, yFinish);
    LOGI("Route.sizeSeg: %d", Route.sizeSeg);
    // to avoid size is less than 2 to make path-planning null route
    if(Route.sizeSeg <= 2) {
        for(int i = 0; i < Route.sizeSeg; i++) {
            Route.shortCut[0][i] = Route.relPathPt[0][i];
            Route.shortCut[1][i] = Route.relPathPt[1][i];
            Route.shortCut[2][i] = Route.relPathPt[2][i];
        }
        Route.sizeNewSeg = Route.sizeSeg;
        return Route;
    }
    
    // keep distance from obstacle
    for (int i = 0; i < Route.sizeSeg; i++) {
        int x_abs = Route.relPathPt[0][i] + xStart;
        int y_abs = Route.relPathPt[1][i] + yStart;
        int temp_x = 0, temp_y = 0, unit_pixel = 1;
        while (unit_pixel < 5 && i < Route.sizeSeg - 1 && i > 0) {
            if (checkFreeSpace(x_abs + unit_pixel, y_abs, width, height)) temp_x++;
            if (checkFreeSpace(x_abs - unit_pixel, y_abs, width, height)) temp_x--;
            if (checkFreeSpace(x_abs, y_abs + unit_pixel, width, height)) temp_y++;
            if (checkFreeSpace(x_abs, y_abs - unit_pixel, width, height)) temp_y--;
            unit_pixel++;
        }
        Route.relPathPt[0][i] = Route.relPathPt[0][i] + temp_x;
        Route.relPathPt[1][i] = Route.relPathPt[1][i] + temp_y;
        /*
        Tmp_x.push_back(Route.relPathPt[0][i]);
        Tmp_y.push_back(Route.relPathPt[1][i]);
        Tmp_mode.push_back(Route.relPathPt[2][i]);
        */
    }
    for(int i = 0; i < Route.sizeSeg; i++) {
        LOGI("after shift relPathPt(%d, %d, %d)", Route.relPathPt[0][i], Route.relPathPt[1][i], Route.relPathPt[2][i]);
    }

    // Calculate the shortcut
    int i_shortcut = 2, j_shortcut = 0, index_shortcut = 0, x, y, delta_temp_shortcut;
    bool stop_shortcut = false, flag_shortcut = false, obstacle_shortcut = false;
    float slope_shortcut;
    while (index_shortcut < Route.sizeSeg - 2 && !stop_shortcut) {
        while (!stop_shortcut && !flag_shortcut) {
            // calculate linear formula between two points
            int delta_x_shortcut = Route.relPathPt[0][index_shortcut + i_shortcut] - Route.shortCut[0][j_shortcut];
            int delta_y_shortcut = Route.relPathPt[1][index_shortcut + i_shortcut] - Route.shortCut[1][j_shortcut];
            int C_L_shortcut, C_R_shortcut, C_Up_shortcut, C_Down_shortcut, pixel_shortcut;
            if (delta_x_shortcut != 0) {
                slope_shortcut = (float)delta_y_shortcut / delta_x_shortcut;
                delta_temp_shortcut = delta_x_shortcut;
            } else {
                slope_shortcut = 1;
                delta_temp_shortcut = delta_y_shortcut;
            }
            for (int k = 0; k < abs(delta_temp_shortcut); k++) {
                if (delta_x_shortcut != 0) {
                    x = Route.shortCut[0][j_shortcut] + Sign(delta_temp_shortcut)*k + xStart;
                } else {
                    x = Route.shortCut[0][j_shortcut] + xStart;
                }
                y = Route.shortCut[1][j_shortcut] + Sign(delta_temp_shortcut)*slope_shortcut*k + yStart;
                // check every point on the line is on the obstacle or not
                if (!checkFreeSpace(x, y, width, height)) obstacle_shortcut = true;
            }
            if (!obstacle_shortcut) {
                i_shortcut++;
                if (index_shortcut + i_shortcut > Route.sizeSeg - 1) {
                    // because out of size, take last relPathPt point as last shortcut point
                    fillDataIntoRouteMember(j_shortcut + 1, Route.sizeSeg - 1);
                    stop_shortcut = true;
                }
            } else {
                // go back to previous point
                index_shortcut = index_shortcut + i_shortcut - 1;
                fillDataIntoRouteMember(j_shortcut + 1, index_shortcut);
                i_shortcut = 2;
                flag_shortcut = true;
            }
        }
        flag_shortcut = false;
        obstacle_shortcut = false;
        j_shortcut++;
    }
    Route.sizeNewSeg = j_shortcut + 1;
    LOGI("after shortCut Route.sizeNewSeg: %d", Route.sizeNewSeg);
    std::vector <int> Tmp_x;
    std::vector <int> Tmp_y;
    std::vector <int> Tmp_mode;
    for (int i = 0; i < Route.sizeNewSeg; i++) {
        Tmp_x.push_back(Route.shortCut[0][i]);
        Tmp_y.push_back(Route.shortCut[1][i]);
        Tmp_mode.push_back(Route.shortCut[2][i]);
        LOGI("shortCut before insert way-point: (%d, %d, %d)", Route.shortCut[0][i] + xStart, Route.shortCut[1][i] + yStart, Route.shortCut[2][i]);
    }

    // Determine the mode (normal or corridor)
    int index_Tmp = 0, k_Start, k_End, count_Insert = 0;
    float slope_Tmp;
    bool narrow_x, narrow_y, corridor_start, corridor_end, flag_start, Mode_Tmp;
    while (index_Tmp < Route.sizeNewSeg - 1) {
        // calculate linear formula between two points
        int delta_x_Tmp = Route.shortCut[0][index_Tmp + 1] - Route.shortCut[0][index_Tmp];
        int delta_y_Tmp = Route.shortCut[1][index_Tmp + 1] - Route.shortCut[1][index_Tmp];
        int x_Tmp = 0, y_Tmp = 0, pixel_Tmp, count_L, count_R, count_Up, count_Down;
        int count_L_min = 0, count_R_min = 0, count_Up_min = 0, count_Down_min = 0;
        int count_L_max = 0, count_R_max = 0, count_Up_max = 0, count_Down_max = 0;
        int delta_temp = 0;
        bool count_R_flag, count_L_flag, count_Up_flag, count_Down_flag;
        k_Start = 0, k_End = 0;
        flag_start = false, corridor_end = false, corridor_start = false, narrow_x = false, narrow_y = false, Mode_Tmp = false;
        if (delta_x_Tmp != 0) {
            slope_Tmp = ((float)delta_y_Tmp / delta_x_Tmp);
            delta_temp = delta_x_Tmp;
        } else {
            slope_Tmp = 1;
            delta_temp = delta_y_Tmp;
        }
        // every k has its distance from obstacle(R, L, Up, Down)
        int **distance_array = new int*[abs(delta_temp)];
        for (int k = 0; k < abs(delta_temp); k++) {
            distance_array[k] = new int[4];
            if (delta_x_Tmp != 0) {
                x_Tmp = Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k + xStart;
            } else {
                x_Tmp = Route.shortCut[0][index_Tmp] + xStart;
            }
            y_Tmp = Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k + yStart;
            count_L = 0, count_R = 0, count_Up = 0, count_Down = 0, pixel_Tmp = 1;
            count_R_flag = true, count_L_flag = true, count_Up_flag = true, count_Down_flag = true;
            // accumulate free space(four direction) to determine the mode
            while (pixel_Tmp < 20) {
                if (checkFreeSpace(x_Tmp + pixel_Tmp, y_Tmp, width, height) && count_R_flag) count_R++;
                else count_R_flag = false;
                if (checkFreeSpace(x_Tmp - pixel_Tmp, y_Tmp, width, height) && count_L_flag) count_L++;
                else count_L_flag = false;
                if (checkFreeSpace(x_Tmp, y_Tmp + pixel_Tmp, width, height) && count_Up_flag) count_Up++;
                else count_Up_flag = false;
                if (checkFreeSpace(x_Tmp, y_Tmp - pixel_Tmp, width, height) && count_Down_flag) count_Down++;
                else count_Down_flag = false;
                pixel_Tmp++;
            }
            distance_array[k][0] = count_R;
            distance_array[k][1] = count_L;
            distance_array[k][2] = count_Up;
            distance_array[k][3] = count_Down;
            // determine the corridor mode by count_L + count_R and count_Up + count_Down
            if ((((count_L + count_R) <= CorridorPixelLength) || ((count_Up + count_Down) <= CorridorPixelLength))) {
                if ((count_L + count_R) <= CorridorPixelLength) narrow_x = true;
                if ((count_Up + count_Down) <= CorridorPixelLength) narrow_y = true;
                if (!flag_start) {
                    // record position way-point which adds before going into corridor
                    k_Start = k;
                    if (k_Start <= 6) corridor_start = true;
                    flag_start = true;
                }
                k_End = k;
                Mode_Tmp = true;
            } else {
                if (!flag_start) Mode_Tmp = false;
            }
            if (k_End <= (abs(delta_temp))) corridor_end = true;
            else corridor_end = false;
        }
        if (Mode_Tmp) {
            if (corridor_start && corridor_end) {
                Tmp_mode[index_Tmp + count_Insert + 1] = AvoidMode_Corridor;
            } else {
                if (!corridor_start) {
                    // add way-point in beginning of corridor
                    if (narrow_x && narrow_y) {
                        Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k_Start + (distance_array[k_Start][0] - distance_array[k_Start][1]) / 2);
                        Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_Start + (distance_array[k_Start][2] - distance_array[k_Start][3]) / 2);
                        Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                        LOGI("insert a point at corridor_start xy -direction: (%d, %d, %d)", Tmp_x[index_Tmp + count_Insert + 1] + xStart, Tmp_y[index_Tmp + count_Insert + 1] + yStart, Tmp_mode[index_Tmp + count_Insert + 1]);
                    } else if (narrow_x) {
                        // adjust x-direction
                        Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k_Start + (distance_array[k_Start][0] - distance_array[k_Start][1]) / 2);
                        Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_Start);
                        Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                        LOGI("insert a point at corridor_start x -direction: (%d, %d, %d)", Tmp_x[index_Tmp + count_Insert + 1] + xStart, Tmp_y[index_Tmp + count_Insert + 1] + yStart, Tmp_mode[index_Tmp + count_Insert + 1]);
                    } else {
                        // adjust y-direction
                        Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k_Start);
                        Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_Start + (distance_array[k_Start][2] - distance_array[k_Start][3]) / 2);
                        Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Normal);
                        LOGI("insert a point at corridor_start y -direction: (%d, %d, %d)", Tmp_x[index_Tmp + count_Insert + 1] + xStart, Tmp_y[index_Tmp + count_Insert + 1] + yStart, Tmp_mode[index_Tmp + count_Insert + 1]);
                    }
                    count_Insert = count_Insert + 1;
                    Tmp_mode[index_Tmp + count_Insert + 1] = AvoidMode_Corridor;
                }
                if (!corridor_end) {
                    // add way-point in end of corridor
                    if (narrow_x && narrow_y) {
                        Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k_End + (distance_array[k_End][0] - distance_array[k_End][1]) / 2);
                        Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_End + (distance_array[k_End][2] - distance_array[k_End][3]) / 2);
                        Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Corridor);
                        LOGI("insert a point at corridor_end xy -direction: (%d, %d, %d)", Tmp_x[index_Tmp + count_Insert + 1] + xStart, Tmp_y[index_Tmp + count_Insert + 1] + yStart, Tmp_mode[index_Tmp + count_Insert + 1]);
                    } else if (narrow_x) {
                        // adjust x-direction
                        Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k_End + (distance_array[k_End][0] - distance_array[k_End][1]) / 2);
                        Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_End);
                        Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Corridor);
                        LOGI("insert a point at corridor_end x -direction: (%d, %d, %d)", Tmp_x[index_Tmp + count_Insert + 1] + xStart, Tmp_y[index_Tmp + count_Insert + 1] + yStart, Tmp_mode[index_Tmp + count_Insert + 1]);

                    } else {
                        // adjust y-direction
                        Tmp_x.insert(Tmp_x.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[0][index_Tmp] + Sign(delta_temp)*k_End);
                        Tmp_y.insert(Tmp_y.begin() + index_Tmp + count_Insert + 1, 1, Route.shortCut[1][index_Tmp] + Sign(delta_temp)*slope_Tmp*k_End + (distance_array[k_End][2] - distance_array[k_End][3]) / 2);
                        Tmp_mode.insert(Tmp_mode.begin() + index_Tmp + count_Insert + 1, AvoidMode_Corridor);
                        LOGI("insert a point at corridor_end y -direction: (%d, %d, %d)", Tmp_x[index_Tmp + count_Insert + 1] + xStart, Tmp_y[index_Tmp + count_Insert + 1] + yStart, Tmp_mode[index_Tmp + count_Insert + 1]);
                    }
                    count_Insert = count_Insert + 1;
                    Tmp_mode[index_Tmp + count_Insert + 1] = AvoidMode_Normal;
                }
            }
        }
        for (int i = 0; i < abs(delta_temp); i++) {
            if (distance_array[i] != NULL) delete[] distance_array[i];			// map[n][m] : map
        }
        delete[] distance_array;
        distance_array = NULL;
        index_Tmp++;
    }

    int xdi = 0, ydj = 0;
    for (int i = 0; i < Tmp_x.size(); i++) {
        if (!checkFreeSpace(Tmp_x[i] + xStart, Tmp_y[i] + yStart, width, height)) {
            for (int k = 0; k < 3 * dir; k++) {
                xdi = Tmp_x[i] + di[k];
                ydj = Tmp_y[i] + dj[k];
                if (checkFreeSpace(xdi + xStart, ydj + yStart, width, height)) {
                    Tmp_x[i] = xdi;
                    Tmp_y[i] = ydj;
                    break;
                }
            }
        }
    }

    for (int i = 0; i < Tmp_x.size(); i++) {
        Route.shortCut[0][i] = Tmp_x[i];
        Route.shortCut[1][i] = Tmp_y[i];
        Route.shortCut[2][i] = Tmp_mode[i];
        LOGI("shortCut after insert way-point: (%d, %d, %d)", Route.shortCut[0][i] + xStart, Route.shortCut[1][i] + yStart, Route.shortCut[2][i]);
    }
    Route.sizeNewSeg = Tmp_x.size();
    // release memory
    release1DVector(Tmp_x);
    release1DVector(Tmp_y);
    release1DVector(Tmp_mode);
    return Route;
}

_ROUTE AstarPathFinding(int xStart, int yStart, int xFinish, int yFinish) {
    int dx[dir] = {1, 1, 0, -1, -1, -1, 0, 1};
    int dy[dir] = {0, 1, 1, 1, 0, -1, -1, -1};
    std::priority_queue<node> pq[2]; // list of open (not-yet-tried) nodes
    int pqi; // pq index
    node* n0;
    node* m0;
    int i = 0, j = 0, x = 0, y = 0, xdx = 0, ydy = 0;
    char c;
    int gridPath[512], gridPoint = 0;
    pqi = 0;
    Route.sizeSeg = 0;
    memset(Route.relPathPt, 0, sizeof(Route.relPathPt));
    // Convert the vector table to a 2D array
    int m = map.size();			// vertical size of the map (y-axis) row number
    int n = map[0].size();		// horizontal size of the map (x-axis) column number
    LOGI("m: %d, n: %d", m,n);
    // Allocate dynamic 2d map[width][height] [x,y]
    LOGI("map[%d][%d]: %d", xStart, yStart, map[xStart][yStart]);
    LOGI("map[%d][%d]: %d", xFinish, yFinish, map[xFinish][yFinish]);
    map[xStart][yStart] = 0;
    map[xFinish][yFinish] = 0;
    //Route.sizeSeg = 0;
    //memset(Route.relPathPt, 0, sizeof(Route.relPathPt));
    int ** dir_map = new int*[n];			// dir_map[n][m] : map of directions
    int ** open_nodes_map = new int*[n];	// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
    int ** closed_nodes_map = new int*[n];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
    for (int x = 0; x < n; ++x) {			// n = width
        dir_map[x] = new int[m];
        open_nodes_map[x] = new int[m];
        closed_nodes_map[x] = new int[m];
    }
    // fill in the data from vector::table[height][width]
    for (int y = 0; y < m; ++y) {
        for (int x = 0; x < n; ++x) {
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
    while (!pq[pqi].empty()) {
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
        if (x == xFinish && y == yFinish) {
            // Extract the path from finish to start by following the directions
            std::string path = "";
            while (!(x == xStart && y == yStart)) {
                j = dir_map[x][y];
                c = '0' + (j + dir / 2) % dir;    // Change forward direction as backward direction
                path = c + path;
                x += dx[j];
                y += dy[j];
                gridPath[gridPoint] = (j + dir / 2) % dir;  // direction
                gridPoint++;
            }
            LOGI("start relPath");
            // Route.size, Route.relPathPt
            int grid = 1, seg = 2;    // How many grid in current segment
            for (int i = (gridPoint - 2); i >= 0; i--) {
                if (i == 0 || (gridPath[i] != gridPath[i + 1])) {  // ith and (i+1)th have their own directions.
                    if (seg == 2) {
                        Route.relPathPt[0][1] = grid * dx[gridPath[i + 1]];    // direction along x-axis direction
                        Route.relPathPt[1][1] = grid * dy[gridPath[i + 1]];    // direction along y-axis direction
                        Route.relPathPt[2][1] = AvoidMode_Normal;
                    } else {
                        Route.relPathPt[0][seg - 1] = grid * dx[gridPath[i + 1]] + Route.relPathPt[0][seg - 2];
                        Route.relPathPt[1][seg - 1] = grid * dy[gridPath[i + 1]] + Route.relPathPt[1][seg - 2];  // direction along x-axis direction
                        Route.relPathPt[2][seg - 1] = AvoidMode_Normal;
                    }
                    grid = 1;
                    seg++;
                } else {  // ( gridPath[i] == gridPath[i+1]	)
                    grid++;
                }
            }
            Route.relPathPt[0][0] = 0;
            Route.relPathPt[1][0] = 0;
            Route.relPathPt[2][0] = AvoidMode_Normal;
            Route.relPathPt[0][seg - 1] = xFinish - xStart;
            Route.relPathPt[1][seg - 1] = yFinish - yStart;
            Route.relPathPt[2][seg - 1] = AvoidMode_Normal;
            Route.sizeSeg = seg;

            for(int i = 0; i < Route.sizeSeg; i++) {
                LOGI("A* relPathPt(%d, %d, %d)", Route.relPathPt[0][i], Route.relPathPt[1][i], Route.relPathPt[2][i]);
            }

            // Garbage collection
            delete n0;
            for (int i = 0; i < n; i++) {
                if(dir_map[i] != NULL) delete[] dir_map[i];			// dir_map[n][m] : map of directions
                if(open_nodes_map[i] != NULL) delete[] open_nodes_map[i];		// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
                if(closed_nodes_map[i] != NULL) delete[] closed_nodes_map[i];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
            }
            delete[] dir_map;
            delete[] open_nodes_map;
            delete[] closed_nodes_map;
            dir_map = NULL;
            open_nodes_map = NULL;
            closed_nodes_map = NULL;
            while (!pq[pqi].empty()) pq[pqi].pop();
            return Route;
        }

        // generate moves (child nodes) in all possible directions
        for( i=0; i<dir; i++ ) {
            xdx = x + dx[i];
            ydy = y + dy[i];
            if(!(xdx<0 || xdx>n-1 || ydy<0 || ydy>m-1 || map[xdx][ydy]==1
                 || closed_nodes_map[xdx][ydy]==1)) {
                // generate a child node
                m0=new node( xdx, ydy, n0->getLevel(),
                             n0->getPriority());
                m0->nextLevel(i);
                m0->updatePriority(xFinish, yFinish);

                // if it is not in the open list then add into that
                if(open_nodes_map[xdx][ydy]==0) {
                    open_nodes_map[xdx][ydy]=m0->getPriority();
                    pq[pqi].push(*m0);
                    // mark its parent node direction
                    dir_map[xdx][ydy]=(i+dir/2)%dir;
                } else if(open_nodes_map[xdx][ydy]>m0->getPriority()) {
                    // update the priority info
                    open_nodes_map[xdx][ydy]=m0->getPriority();
                    // update the parent direction info
                    dir_map[xdx][ydy]=(i+dir/2)%dir;
                    // replace the node
                    // by emptying one pq to the other one
                    // except the node to be replaced will be ignored
                    // and the new node will be pushed in instead
                    while(!(pq[pqi].top().getxPos()==xdx &&
                            pq[pqi].top().getyPos()==ydy)) {
                        pq[1-pqi].push(pq[pqi].top());
                        pq[pqi].pop();
                    }
                    pq[pqi].pop(); // remove the wanted node

                    // empty the larger size pq to the smaller one
                    if(pq[pqi].size()>pq[1-pqi].size()) pqi=1-pqi;
                    while(!pq[pqi].empty()) {
                        pq[1-pqi].push(pq[pqi].top());
                        pq[pqi].pop();
                    }
                    pqi=1-pqi;
                    pq[pqi].push(*m0); // add the better node instead
                } else delete m0; // garbage collection
            }
        }
        delete n0; // garbage collection
    }
    // Garbage collection
    for (int i = 0; i < n; i++) {
        if(dir_map[i] != NULL) delete[] dir_map[i];			// dir_map[n][m] : map of directions
        if(open_nodes_map[i] != NULL) delete[] open_nodes_map[i];		// open_nodes_map[n][m] : map of open (not-yet-tried) nodes
        if(closed_nodes_map[i] != NULL) delete[] closed_nodes_map[i];	// closed_nodes_map[n][m] : map of closed (tried-out) nodes
    }
    delete[] dir_map;
    delete[] open_nodes_map;
    delete[] closed_nodes_map;
    dir_map = NULL;
    open_nodes_map = NULL;
    closed_nodes_map = NULL;
    return Route;
}
// fill data from relPathPt into shortCut
void fillDataIntoRouteMember(int indexA, int indexB) {
    for(int i = 0; i < 3; i++) {
        Route.shortCut[i][indexA] = Route.relPathPt[i][indexB];
    }
}

void release1DVector(std::vector<int> &InVector) {
    InVector.clear();
    std::vector<int>().swap(InVector);
}

void release2DVector(std::vector<std::vector<int> > &InVector) {
    std::vector<std::vector<int> >().swap(InVector);
}

void releaseGlobal2DVector() {
    map.clear();
    std::vector<std::vector<int> >().swap(map);
}

bool checkFreeSpace(int x, int y, int width, int height) {
    if(map[x][y] == 0 && x < width && y < height
        && x > 0 && y > 0) return true;
    else return false;
}

float normalAngle(float angle) {
    if(angle >= 2*M_PI) angle -= 2*M_PI;
    if(angle < 0) angle += 2*M_PI;
    return angle;
}

void eliminateSamePoint() {
    int index_i = 0;
    while(index_i < Route.sizeNewSeg - 1) {
        for(int i = 1; i < Route.sizeNewSeg - 1; i++) {
            if(Route.shortCut[0][index_i] == Route.shortCut[0][index_i + 1]) {
                if(Route.shortCut[1][index_i] == Route.shortCut[1][index_i + 1]) {
                    index_i++;
                    for(int i = index_i; i < Route.sizeNewSeg - 1; i++) {
                        Route.shortCut[0][i] = Route.shortCut[0][i + 1];
                        Route.shortCut[1][i] = Route.shortCut[1][i + 1];
                        Route.shortCut[2][i] = Route.shortCut[2][i + 1];
                    }
                    Route.sizeNewSeg = Route.sizeNewSeg - index_i;
                }
                break;
            }
        }
        index_i++;
    }
}

void eliminateCorridorPoint() {
    int index = 0;
    while(index < Route.sizeNewSeg) {
        for(int i = 1; i < Route.sizeNewSeg - 1; i++) {
            if(Route.shortCut[2][i - 1] == AvoidMode_Corridor) {
                if(Route.shortCut[2][i] == AvoidMode_Corridor) {
                    if(Route.shortCut[2][i + 1] == AvoidMode_Corridor) {
                        for(int j = i; j < Route.sizeNewSeg - 1; j++) {
                            Route.shortCut[0][j] = Route.shortCut[0][j + 1];
                            Route.shortCut[1][j] = Route.shortCut[1][j + 1];
                            Route.shortCut[2][j] = Route.shortCut[2][j + 1];
                        }
                        Route.sizeNewSeg = Route.sizeNewSeg - 1;
                    }
                    break;
                }
            }
        }
        index++;
    }
}