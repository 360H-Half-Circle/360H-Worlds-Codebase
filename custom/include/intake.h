#pragma once


extern double intakeSpeed;
extern double hoodSpeed;

extern void scoreLongGoal();
extern void scoreMiddleGoal();
extern void scoreMiddleGoalDriver();
extern void outtake();
extern void outtake_skills();
extern void stopIntake();
extern void storeIntake();
extern void antiJamTask();
extern void colorSortTask();
extern void manualIntake(double speed, double hoodSpd);
extern bool isRed;
extern bool rejectBall;
extern bool colorSortEnabled;
extern int selected_color;