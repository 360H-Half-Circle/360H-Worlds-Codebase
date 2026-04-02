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

void manualIntake(double speed, double right_intakeSpd){
    left_intakeSpeed = speed;
    right_intakeSpeed = right_intakeSpd;
    left_intake.spin(forward, speed, voltageUnits::volt);
    right_intake.spin(forward, right_intakeSpd, voltageUnits::volt);
}
void stopIntake() {
    intake_lift.set(false);
    skillsOuttake = false;
    left_intakeSpeed = 0;
    right_intakeSpeed = 0;
    left_intake.spin(forward, 0, voltageUnits::volt);
    right_intake.spin(forward, 0, voltageUnits::volt);
}

void scoreLongGoal(){
    left_intakeSpeed = 12;
    right_intakeSpeed = 12;
    left_intake.spin(forward, 12, voltageUnits::volt);
    right_intake.spin(forward, 12, voltageUnits::volt);
    middleGoal.set(false);
    hood.set(false);
}

void scoreMiddleGoal(){
    left_intakeSpeed = 12;
    right_intakeSpeed = 12;
    left_intake.spin(forward, 12, voltageUnits::volt);
    right_intake.spin(forward, 12, voltageUnits::volt);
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
void outtake(){
    left_intakeSpeed = -12;
    right_intakeSpeed = -12;
    left_intake.spin(forward, -12, voltageUnits::volt);
    right_intake.spin(forward, -12, voltageUnits::volt);
    middleGoal.set(false);
    // hood.set(true);
}

void outtake_skills(){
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

float sort_time = 0;

void colorSortTask() {
    while (true)
    {
        vex::wait(5, msec);

        bool sort = false;
        int opticalMeasure = color_sort_optical.hue();

        if (selected_color == RED) {
            sort = selected_color == RED && ((opticalMeasure > 170) && (opticalMeasure < 245)) && color_sort_optical.isNearObject();
        }
        if (selected_color == BLUE) {
            sort = selected_color == BLUE && ((opticalMeasure > 355 && opticalMeasure < 360) || (opticalMeasure < 25)) && color_sort_optical.isNearObject();
        }

        if (left_intakeSpeed < 0 || right_intakeSpeed < 0) sort = false;

        if (sort) {
            std::cout << "Sorting color: " << (selected_color == RED ? "Red" : "Blue") << " with hue: " << opticalMeasure << std::endl;
            color_sort.set(true);         
            vex::wait(250, msec);
            color_sort.set(false);
        } 
        // else if (color_sort_optical.isNearObject() && (vex::timer::system() - sort_time) > 300) {
        //     color_sort.set(false);
        //     std::cout << "Not sorting color: " << (selected_color == RED ? "Red" : "Blue") << " with hue: " << opticalMeasure << std::endl;
        // }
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