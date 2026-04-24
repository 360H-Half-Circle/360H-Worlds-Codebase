#include <string>
#include <cmath>
#include "../custom/include/logger.h"

// --- Global Variables (snake_case) ---
extern bool is_turning;

extern double x_pos, y_pos;
extern double correct_angle;

// --- Function Declarations (lowerCamelCase) ---
void driveChassis(double left_power, double right_power);
extern Logger logger;
double getInertialHeading(bool normalize = false);
double normalizeTarget(double angle);
void smooth_turn(double p_target, double time, int speed);
void driveDistanceSensor(double target_distance, distance sensor, int max_time, double max_output = 5, int earlyExit = 0, int dir = 1);
void driveToHeading(double distance_in, double targetHeading, double time_limit_msec, bool exit = true, double max_output = 12);
void turnToAngle(double turn_angle, double time_limit_msec, bool exit = true, double max_output = 12);
void driveTo(double distance_in, double time_limit_msec, bool exit = true, double max_output = 12);
void curveCircle(double result_angle_deg, double center_radius, double time_limit_msec, bool exit = true, double max_output = 12);
void swing(double swing_angle, double drive_direction, double time_limit_msec, bool exit = true, double max_output = 12);
void resetAngle(double angle);
void stopChassis(vex::brakeType type = vex::brake);
void resetChassis();
void resetOdom(double _x, double _y);
double getLeftRotationDegree();
double getRightRotationDegree();
void correctHeading();
void trackNoOdomWheel();
void trackXYOdomWheel();
void trackXOdomWheel();
void trackYOdomWheel();
void turnToPoint(double x, double y, int dir, double time_limit_msec);
void moveToPoint(double x, double y, int dir, double time_limit_msec, bool exit = true, double max_output = 12, bool overturn = false, double exitrange = 0, double exittolerance = 1);
void moveToPointChain(double x, double y, int dir, double exit_dist, double time_limit_msec, double max_output = 12, bool overturn = false);
void boomerang(double x, double y, int dir, double a, double dlead, double time_limit_msec, bool exit = true, double max_output = 12, bool overturn = false, double exitrange = 0);
void driveToDist(double distance_mm, int dir, double time_limit_msec, bool exit = true, double max_output = 12);

void reset_odom(double new_x, double new_y, double new_theta);
void reset_odom(double new_x, double new_y);
void resetPositionWithSensor(vex::distance& sensor, double sensor_offset, double sensor_angle_deg, double field_half_size = 72);
void resetPositionFront();
void resetPositionBack();
void resetPositionLeft();
void resetPositionRight();
