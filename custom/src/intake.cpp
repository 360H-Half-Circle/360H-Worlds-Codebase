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

int selected_color = BLUE;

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
    hood.set(false);
}

void scoreMiddleGoal(int speed){
    left_intakeSpeed = speed;
    right_intakeSpeed = speed;
    left_intake.spin(forward, speed, voltageUnits::volt);
    right_intake.spin(forward, speed, voltageUnits::volt);
    middleGoal.set(true);
    hood.set(false);
}

void scoreMiddleGoalDriver(){
    left_intakeSpeed = 12;
    right_intakeSpeed = 12;
    left_intake.spin(forward, 12, voltageUnits::volt);
    right_intake.spin(forward, 12, voltageUnits::volt);
    middleGoal.set(true);
    hood.set(false);
}

/**
 * @brief Move the left_intake backwards at maximum speed to eject the ball.
 * This function is typically used to shoot the ball out of the left_intake.
 */
void outtake(int speed){
    color_sort.set(false);
    intake_lift.set(true);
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
    hood.set(true);
}

int getSeenBlockColor(optical sensor = color_sort_optical) {
    int hue = sensor.hue();
    if (hue > 170 && hue < 245) {
        return BLUE;
    } else if ((hue > 355 && hue < 360) || (hue < 25)) {
        return RED;
    } else {
        return -1; // No valid color detected
    }
}

void matchloadUntilOppositeColor(int max_time) {
    storeIntake();
    int startTime = vex::timer::system();

    while (vex::timer::system() - startTime < max_time) {
        vex::wait(5, msec);
        int seenColor = getSeenBlockColor(matchloader_optical);
        
        if (seenColor == BLUE && selected_color == RED && matchloader_optical.isNearObject()) {
            break;
        } else if (seenColor == RED && selected_color == BLUE && matchloader_optical.isNearObject()) {
            break;
        }
    }
}

bool scoreUntilFinished(int max_time) {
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

    stopIntake();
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
                std::cout << "primed" << std::endl;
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