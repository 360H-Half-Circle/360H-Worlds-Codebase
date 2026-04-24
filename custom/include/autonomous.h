#pragma once

#define NINE_HOOD 0
#define NINE_SPLIT 1
#define NINE_ADAPT 2

void mid_awp();
void low_awp();
void right4();
void mid_descore();
void adaptive9HoodLeft(int state = NINE_ADAPT);
void nineLeftHood();
void nineLeftSplit();
void nineLeftAdapt();
void adaptive9HoodRight(int state = NINE_ADAPT);
void nineRightHood();
void nineRightSplit();
void nineRightAdapt();

void adaptiveSevenRight(int state = NINE_ADAPT);
void adaptiveSevenRightTwoLessBalls(int state = NINE_ADAPT);

void auton();