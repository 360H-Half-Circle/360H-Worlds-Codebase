#pragma once
#include <cmath>

class Pose {
public:
    double x;
    double y;
    double theta; 
    Pose();
    Pose(double x, double y, double theta);
    Pose(double x, double y);
    ~Pose();
    double distance_to(Pose other);
    double angle_to(Pose other, bool radians = false);
    Pose get_pose();


};