#include "pose.h"

Pose::Pose() {
    x = 0;
    y = 0;
    theta = 0;
}

Pose::Pose(double x, double y, double theta) {
    this->x = x;
    this->y = y;
    this->theta = theta;
}

Pose::Pose(double x, double y) {
    this->x = x;
    this->y = y;
    this->theta = 0;
}

Pose::~Pose() {
}

Pose Pose::get_pose() {
    return *this;
}

double Pose::distance_to(Pose other) {
    return sqrt(pow(x - other.x, 2) + pow(y - other.y, 2));
}

double Pose::angle_to(Pose other, bool radians) {
    double angle = atan2(y - other.y, x - other.x);
    if(radians) {
        return angle;
    }
    return angle * 180 / M_PI;
}
