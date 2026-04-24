#pragma once


extern double intakeSpeed;
extern double hoodSpeed;

extern void scoreLongGoal();
extern void scoreMiddleGoal(int speed = 12);
extern void scoreMiddleGoalDriver();
extern void outtake(int speed = 12, bool lift = true);
extern void outtake_skills();
extern void stopIntake();
extern void storeIntake();
extern void antiJamTask();
extern void colorSortTask();
extern void manualIntake(double speed, double hoodSpd);
extern void matchloadUntilOppositeColor(int max_time = 1000, int min_time = 200);
extern bool scoreUntilFinished(int max_time = 1000, bool stop = true);
extern bool scoreUntilCSOptical(int max_time = 1000);
extern int getSeenBlockColor(vex::optical sensor = color_sort_optical);
extern bool isRed;
extern bool rejectBall;
extern bool colorSortEnabled;
extern int selected_color;