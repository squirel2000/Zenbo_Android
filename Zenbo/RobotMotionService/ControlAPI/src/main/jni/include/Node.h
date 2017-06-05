//
// Created by Justin_Liang on 2017/6/5.
//

#ifndef ROBOTMOTIONSERVICE_NODE_H
#define ROBOTMOTIONSERVICE_NODE_H
using namespace std;

class node {
	// current position
	int xPos;
	int yPos;
	// total distance already travelled to reach the node
	int level;
	// priority = level + remaining distance estimate
	int priority;	// smaller: higher priority
	node() {};		// priviate default constructor

public:
	node(int xp, int yp, int d, int p);	// node(int xp, int yp, int d, int p)	{xPos=xp; yPos=yp; level=d; priority=p;}

	int getxPos() const { return xPos; }
	int getyPos() const { return yPos; }
	int getLevel() const { return level; }
	int getPriority() const { return priority; }

	// A*
	void updatePriority(const int & xDest, const int & yDest);

	// give better priority to going strait instead of diagonally
	void nextLevel(const int & i);

	// Estimation function for the remaining distance to the goal.
	const int & estimate(const int & xDest, const int & yDest);
};
#endif //ROBOTMOTIONSERVICE_NODE_H
