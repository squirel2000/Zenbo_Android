//
// Created by Justin_Liang on 2017/6/5.
//

#ifndef ROBOTMOTIONSERVICE_LINE_H
#define ROBOTMOTIONSERVICE_LINE_H
using namespace std;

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
#endif //ROBOTMOTIONSERVICE_LINE_H
