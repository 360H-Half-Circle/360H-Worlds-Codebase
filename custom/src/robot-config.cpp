#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain Brain;

// VEXcode device constructors
controller controller_1 = controller(primary);

// IMPORTANT: Remember to modify the example motors according to the guide. 
// Also remember to add respective device declarations to custom/include/robot-config.h
// Format: motor(port, gearSetting, reversed)
// gearSetting is one of the following: ratio36_1(red), ratio18_1(green), ratio6_1(blue)
// all chassis motors should be reversed appropriately so that they spin vertical when given a positive voltage input
// such as driveChassis(12, 12)
motor left_chassis1 = motor(PORT16, ratio6_1, true);
motor left_chassis2 = motor(PORT19, ratio6_1, true);
motor left_chassis3 = motor(PORT20, ratio6_1, true);
motor_group left_chassis = motor_group(left_chassis1, left_chassis2, left_chassis3);
motor right_chassis1 = motor(PORT15, ratio6_1, false);
motor right_chassis2 = motor(PORT14, ratio6_1, false);
motor right_chassis3 = motor(PORT13, ratio6_1, false);
motor_group right_chassis = motor_group(right_chassis1, right_chassis2, right_chassis3);
inertial inertial_sensor = inertial(PORT12);

motor left_intake = motor(PORT18, ratio6_1, true);
motor right_intake = motor(PORT11, ratio6_1, false);
optical color_sort_optical = optical(PORT4);
distance color_sort_distance = distance(PORT1);
optical scoring_optical = optical(PORT8);
optical matchloader_optical = optical(PORT17);

optical matchloaderColorDetection = optical(PORT4);

digital_out wing = digital_out(Brain.ThreeWirePort.A);
digital_out middleGoal = digital_out(Brain.ThreeWirePort.B);
digital_out hood = digital_out(Brain.ThreeWirePort.C);
digital_out matchloader = digital_out(Brain.ThreeWirePort.H);
digital_out intake_lift = digital_out(Brain.ThreeWirePort.G);
digital_out color_sort = digital_out(Brain.ThreeWirePort.F);
digital_out midDescore = digital_out(Brain.ThreeWirePort.E);

rotation vertical_tracker(PORT21);
rotation horizontal_tracker(PORT21);



// Distance reset sensors
// Set these to random ports if you are not using distance resets
distance front_sensor = distance(PORT7);
distance left_sensor = distance(PORT6);
distance right_sensor = distance(PORT3);
distance back_sensor = distance(PORT21);


// ============================================================================
// USER-CONFIGURABLE PARAMETERS (CHANGE BEFORE USING THIS TEMPLATE)
// ============================================================================

// Distance between the middles of the left and right wheels of the drive (in inches)
double distance_between_wheels = 10.375;

// 5.7 for swp?
// motor to wheel gear ratio * wheel diameter (in inches) * pi
double wheel_distance_in = (36.0 / 48.0) * 4 * M_PI;

// PID Constants for movement
// distance_* : Linear PID for straight driving
// turn_*  : PID for turning in place
// heading_correction_* : PID for heading correction during linear movement
double distance_kp = 1.5, distance_ki = 0, distance_kd = 6;
double turn_kp = 0.49, turn_ki = 0.01, turn_kd = 3.1;
double heading_correction_kp = 0.4, heading_correction_ki = 0, heading_correction_kd = 4;

PID lateralPID = PID(distance_kp, distance_ki, distance_kd);
PID turnPID = PID(turn_kp, turn_ki, turn_kd);
PID correctPID = PID(heading_correction_kp, heading_correction_ki, heading_correction_kd);

// Enable or disable the use of tracking wheels
bool using_horizontal_tracker = false; // Set to true if a horizontal tracking wheel is installed and used for odometry
bool using_vertical_tracker = false;  // Set to true if a vertical tracking wheel is installed and used for odometry

// IGNORE THESE IF YOU ARE NOT USING TRACKING WHEELS
// These comments are in the perspective of a top down view of the robot when the robot is facing vertical
// Vertical distance from the center of the bot to the horizontal tracking wheel (in inches, positive is when the wheel is behind the center)
double horizontal_tracker_dist_from_center = 2.71875;
// Horizontal distance from the center of the bot to the vertical tracking wheel (in inches, positive is when the wheel is to the right of the center)
double vertical_tracker_dist_from_center = -0.03125;
double horizontal_tracker_diameter = 1.975; // Diameter of the horizontal tracker wheel (in inches)
double vertical_tracker_diameter = 1.975; // Diameter of the vertical tracker wheel (in inches)

// Distance Reset setup
// Set all of these values to the distance from the respective distance sensor to the robot's center along the axis it faces(in inches)
// The front sensor offset is the distance from the front distance sensor to the robot center along the Y axis
// The back sensor offset is the distance from the back distance sensor to the robot center along the Y axis
// The left sensor offset is the distance from the left distance sensor to the robot center along the X axis
// The right sensor offset is the distance from the right distance sensor to the robot center along the X axis
// All values should be positive numbers
// If you are not using all four distance sensors, just set the unused ones to 0
// If you are not using distance resets these values will be ignored
double front_sensor_offset = 0.1;
double left_sensor_offset = 4;
double right_sensor_offset = 4;
double back_sensor_offset = 3;

// ============================================================================
// ADVANCED TUNING (OPTIONAL)
// ============================================================================

bool heading_correction = true; // Use heading correction when the bot is stationary

// Set to true for more accuracy and smoothness, false for more speed
bool dir_change_start = true;  // Less accel/decel due to expecting direction change at start of movement
bool dir_change_end = false;  // Less accel/decel due to expecting direction change at end of movement

double min_output = 9; // Minimum output voltage to motors while chaining movements

// Maximum allowed change in voltage output per 10 msec during movement
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 10;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 18;

// Prevents too much slipping during boomerang movements
// Decrease if there is too much drifting and inconsistency during boomerang
// Increase for more speed during boomerang
double chase_power = 18;
// ============================================================================
// DO NOT CHANGE ANYTHING BELOW
// ============================================================================

// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void) {
 // nothing to initialize
}