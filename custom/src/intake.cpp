#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "../include/autonomous.h"
#include "motor-control.h"
#include "../custom/include/robot-config.h"

#define BLUE 1
#define RED 2

int selected_color = RED;

double left_intakeSpeed = 0;
double right_intakeSpeed = 0;
bool rejectBall = false;
bool isRed = false;
bool skillsOuttake = false;
bool colorSortEnabled = true;

void manualIntake(double speed, double right_intakeSpd){
    left_intakeSpeed = speed;
    right_intakeSpeed = right_intakeSpd;
    left_intake.spin(forward, speed, voltageUnits::volt);
    right_intake.spin(forward, right_intakeSpd, voltageUnits::volt);
}

bool scoringLongGoal = false;

void stopIntake() {
    scoringLongGoal = false;
    intake_lift.set(false);
    skillsOuttake = false;
    left_intakeSpeed = 0;
    right_intakeSpeed = 0;
    left_intake.spin(forward, 0, voltageUnits::volt);
    right_intake.spin(forward, 0, voltageUnits::volt);
    middleGoal.set(false);
}

void scoreLongGoal(){
    scoringLongGoal = true;
    left_intakeSpeed = 12;
    right_intakeSpeed = 12;
    left_intake.spin(forward, 12, voltageUnits::volt);
    right_intake.spin(forward, 12, voltageUnits::volt);
    middleGoal.set(false);
    hood.set(true);
}

void scoreMiddleGoal(int speed){
    left_intakeSpeed = speed;
    right_intakeSpeed = speed;
    left_intake.spin(forward, speed, voltageUnits::volt);
    right_intake.spin(forward, speed, voltageUnits::volt);
    middleGoal.set(true);
    hood.set(true);
}

void scoreMiddleGoalDriver(){
    left_intakeSpeed = 12;
    right_intakeSpeed = 12;
    left_intake.spin(forward, 12, voltageUnits::volt);
    right_intake.spin(forward, 12, voltageUnits::volt);
    middleGoal.set(true);
    hood.set(true);
}

/**
 * @brief Move the left_intake backwards at maximum speed to eject the ball.
 * This function is typically used to shoot the ball out of the left_intake.
 */
void outtake(int speed, bool lift = true){
    color_sort.set(false);
    intake_lift.set(lift);
    left_intakeSpeed = -speed;
    right_intakeSpeed = -speed;
    left_intake.spin(forward, -speed, voltageUnits::volt);
    right_intake.spin(forward, -speed, voltageUnits::volt);
    middleGoal.set(false);
    // hood.set(true);
}

void outtake_skills(){
    color_sort.set(false);
    intake_lift.set(true);
    skillsOuttake = true;
    left_intakeSpeed = -4;
    right_intakeSpeed = -4;
    left_intake.spin(forward, -4, voltageUnits::volt);
    right_intake.spin(forward, -4, voltageUnits::volt);
    middleGoal.set(false);
    // hood.set(true);
}

void storeIntake(){
    left_intakeSpeed = 12;
    right_intakeSpeed = 12;
    left_intake.spin(forward, 12, voltageUnits::volt);
    right_intake.spin(forward, 12, voltageUnits::volt);
    middleGoal.set(false);
    hood.set(false);
    intake_lift.set(false);
}

int getSeenBlockColor(optical sensor = color_sort_optical) {
    int hue = sensor.hue();
    if (hue > 170 && hue < 300) {
        return BLUE;
    } else if ((hue > 355 && hue < 360) || (hue < 25)) {
        return RED;
    } else {
        return -1; // No valid color detected
    }
}

void matchloadUntilOppositeColor(int max_time, int min_time) {
    storeIntake();
    int startTime = vex::timer::system();

    bool detectedOurColor = false;
    int detectionTime = -1;

    matchloader_optical.objectDetectThreshold(30);

    while (vex::timer::system() - startTime < max_time) {
        vex::wait(5, msec);
        // if (front_sensor.objectDistance(vex::mm) < 370) driveChassis(6, 6);

        int seenColor = getSeenBlockColor(matchloader_optical);

        if (seenColor == selected_color) std::cout << (matchloader_optical.isNearObject() ? "t" : "f") << std::endl;

        if (seenColor == selected_color && matchloader_optical.isNearObject()) {
            detectedOurColor = true;
            if (detectionTime == -1) detectionTime = vex::timer::system();
        }
        if (!detectedOurColor) continue;
        if (detectionTime != -1) {
            if (vex::timer::system() - detectionTime < min_time) continue;
        }
        
        std::cout << (seenColor == BLUE ? "b" : "r") << std::endl;
        if (selected_color == BLUE && seenColor == RED && matchloader_optical.isNearObject()) {
            std::cout << "detected red" << std::endl;
            break;
        }
        if (selected_color == RED && seenColor == BLUE && matchloader_optical.isNearObject()) break;
    }
}

bool scoreUntilFinished(int max_time, bool stop) {
    int startTime = vex::timer::system();
    scoreLongGoal();

    int counter = 0;
    bool scored = false;

    while (vex::timer::system() - startTime < max_time) {
        vex::wait(5, msec);
        bool seen = scoring_optical.isNearObject();

        if (seen) counter = 0;
        else counter += 5;

        if (counter > 250) {
            scored = true;
            break;
        }
    }

    if (stop) stopIntake();
    return scored;
}

float sort_time = 0;

float lastRedTime = 0;
float lastBlueTime = 0;
float seenCounter = 0;
bool lastHoodState = false;
bool instaSort = false;

void colorSortTask() {
    while (true)
    {
        vex::wait(5, msec);

        if (!colorSortEnabled) {
            color_sort.set(false);
            continue;
        }

        bool distanceSeen = color_sort_distance.objectDistance(mm) < 40;

        if (distanceSeen) {
            seenCounter++;
        } else {
            seenCounter = 0;
        }

        if (scoringLongGoal) {
            if (instaSort) {
                vex::wait(300, msec);
                color_sort.set(true);
                instaSort = false;
                std::cout << "aaaaaaaa" << std::endl;
                vex::wait(1500, msec);
            }
        }
        lastHoodState = hood.value();

        if (seenCounter * 5 > 1000) {
            color_sort.set(false);
            if ((selected_color == RED && getSeenBlockColor() == BLUE) || (selected_color == BLUE && getSeenBlockColor() == RED)) {
                instaSort = true;
            }
            continue;
        }

        bool sort = false;
        int opticalMeasure = color_sort_optical.hue();

        if (getSeenBlockColor() == RED && color_sort_optical.isNearObject()) {
            lastRedTime = vex::timer::system();
        } else if (getSeenBlockColor() == BLUE && color_sort_optical.isNearObject()) {
            lastBlueTime = vex::timer::system();
        }

        float timeSinceLastBlue = vex::timer::system() - lastBlueTime;
        float timeSinceLastRed = vex::timer::system() - lastRedTime;

        if (color_sort_optical.isNearObject()) std::cout << (getSeenBlockColor() == RED ? "red" : "blue") << std::endl;

        if (selected_color == BLUE) {
            sort = getSeenBlockColor() == RED && color_sort_optical.isNearObject();
            if (left_intakeSpeed < 0 || right_intakeSpeed < 0) sort = false;

            // std::cout << "Red Time: " << timeSinceLastRed << " Blue Time: " << timeSinceLastBlue << std::endl;
            if (sort) {
                if (timeSinceLastBlue > 100) color_sort.set(true);
            } else if (getSeenBlockColor() == BLUE && color_sort_optical.isNearObject()) {
                if (color_sort.value()) {
                    vex::wait(50, msec);
                }
                color_sort.set(false);
            }
        }

        if (selected_color == RED) {
            sort = getSeenBlockColor() == BLUE && color_sort_optical.isNearObject();
            if (left_intakeSpeed < 0 || right_intakeSpeed < 0) sort = false;

            // std::cout << "Red Time: " << timeSinceLastRed << " Blue Time: " << timeSinceLastBlue << std::endl;
            if (sort) {
                if (timeSinceLastRed > 100) color_sort.set(true);
            } else if (getSeenBlockColor() == RED && color_sort_optical.isNearObject()) {
                if (color_sort.value()) {
                    vex::wait(50, msec);
                }
                color_sort.set(false);
            }
        }
    }
}

void antiJamTask(){
    vex::wait(50, msec);

    if (skillsOuttake) {
        if((left_intakeSpeed != 0 && fabs(left_intake.velocity(vex::velocityUnits::rpm)) < 5 && left_intake.torque(vex::torqueUnits::Nm) > 0.02) && (right_intakeSpeed != 0 && fabs(left_intake.velocity(vex::velocityUnits::rpm)) < 5 && right_intake.torque(vex::torqueUnits::Nm) > 0.02)){
            left_intake.spin(forward, -4, voltageUnits::volt);
            right_intake.spin(forward, -4, voltageUnits::volt);
            vex::wait(100, msec);
            left_intake.spin(forward, -3, voltageUnits::volt);
            left_intake.spin(forward, -3, voltageUnits::volt);
        }
        return;
    }

    if((left_intakeSpeed != 0 && fabs(left_intake.velocity(vex::velocityUnits::rpm)) < 5 && left_intake.torque(vex::torqueUnits::Nm) > 0.02) && (right_intakeSpeed != 0 && fabs(left_intake.velocity(vex::velocityUnits::rpm)) < 5 && right_intake.torque(vex::torqueUnits::Nm) > 0.02)){
        left_intake.spin(forward, -left_intakeSpeed, voltageUnits::volt);
        right_intake.spin(forward, -right_intakeSpeed, voltageUnits::volt);
        vex::wait(100, msec);
        left_intake.spin(forward, left_intakeSpeed, voltageUnits::volt);
        left_intake.spin(forward, right_intakeSpeed, voltageUnits::volt);
    } 
       
}