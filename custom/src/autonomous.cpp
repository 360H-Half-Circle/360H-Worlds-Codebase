#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "../include/autonomous.h"
#include "motor-control.h"
#include "../include/intake.h"

void mid_descore() {
  driveTo(10,1000,true,11);
  midDescore.set(true);
  middleGoal.set(true);
  driveTo(-9,1000,true,4);
}

void adaptiveSevenRight(int state) {
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();
  wing.set(true);
  
  storeIntake();

  moveToPoint(-22, -27.5,1,1000,false,12,false, 8, 1);

  // smooth_turn(230, 800, 12);
  vex::task([]{
    vex::wait(600, msec);
    matchloader.set(true);
    return 0;
  });
  moveToPoint(-60, -49, 1, 2000, false, 12, false, 4);
  moveToPoint(-70, -49.5, 1, 500, true, 5);

  driveChassis(2, 10);
  resetPositionFront();
  resetPositionLeft();

  matchloadUntilOppositeColor(500, 100);

  resetPositionFront();
  resetPositionLeft();

  // GOAL5
  colorSortEnabled = false;
  moveToPoint(-28, -49, -1, 1000, true, 11);

  driveChassis(-6,-6);
  bool scored = scoreUntilFinished(2000, false);
  // vex::wait(1000, msec);
  stopChassis(vex::coast);

  vex::wait(100, msec);
  stopIntake();

  hood.set(false);
  left_chassis.setStopping(vex::brake);
  right_chassis.setStopping(vex::brake);

  if (state != NINE_SPLIT && (state == NINE_HOOD || (state == NINE_ADAPT && scored))) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  } 

  matchloader.set(false);

  stopIntake();
  resetPositionFront();
  resetPositionLeft();

  hood.set(true);

  moveToPoint(-47, -47, 1, 1000, true);
  smooth_turn(270, 500, 12);
  resetPositionFront();
  resetPositionLeft();

  storeIntake();
  
  smooth_turn(235, 500, 12);
  moveToPoint(-22, -26, -1, 1500, true);

  smooth_turn(130, 1000, 8);

  vex::task([] {
    vex::wait(700, msec);
    matchloader.set(true);
    return 0;
  });
  boomerang(-9, -40, 1, 170, 0.2, 1000, true, 8);
  vex::wait(500, msec);
  matchloader.set(false);

  swing(9, -1, 700, true);
  smooth_turn(9, 700, 12);

  resetPositionLeft();
  resetPositionBack();

  // smooth_turn(140, 1000, 12);
  moveToPoint(-22, -22, 1, 1000, true);

  smooth_turn(45, 500, 12);
  boomerang(-3, -7, 1, 45, 0.6, 1400, true, 12, false);

  matchloader.set(true);

  driveChassis(2, 2);
  outtake(5);
  vex::wait(1000,msec);
}

void adaptiveSevenRightTwoLessBalls(int state) {
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();
  wing.set(true);
  
  storeIntake();

  moveToPoint(-22, -27.5,1,1000,false,12,false, 8, 1);

  // smooth_turn(230, 800, 12);
  vex::task([]{
    vex::wait(600, msec);
    matchloader.set(true);
    return 0;
  });
  moveToPoint(-60, -50, 1, 2000, false, 12, false, 4);
  moveToPoint(-70, -50.5, 1, 500, true, 5);

  driveChassis(2, 10);
  resetPositionFront();
  resetPositionLeft();

  matchloadUntilOppositeColor(750, 100);

  resetPositionFront();
  resetPositionLeft();

  // GOAL5
  colorSortEnabled = false;
  moveToPoint(-28, -49, -1, 1000, true, 11);

  driveChassis(-6,-6);
  bool scored = scoreUntilFinished(2000, false);
  // vex::wait(1000, msec);
  stopChassis(vex::coast);

  vex::wait(100, msec);
  stopIntake();

  hood.set(false);
  left_chassis.setStopping(vex::brake);
  right_chassis.setStopping(vex::brake);

  if (state != NINE_SPLIT && (state == NINE_HOOD || (state == NINE_ADAPT && scored))) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  } 

  matchloader.set(false);

  stopIntake();
  resetPositionFront();
  resetPositionLeft();

  moveToPoint(-47, -47, 1, 1000, true);
  smooth_turn(270, 500, 12);
  resetPositionFront();
  resetPositionLeft();

  smooth_turn(45, 700, 12);

  colorSortEnabled = false;
  vex::task outtakeTask([] {
    vex::wait(500, msec);
    bool distanceSeen = false;
    while (true) {
      if (color_sort_optical.isNearObject() && getSeenBlockColor(color_sort_optical) == selected_color) break;
      if (color_sort_distance.isObjectDetected()) distanceSeen = true;
      outtake(distanceSeen ? 6 : 8, false);

      vex::wait(5, msec);
    }
    stopIntake();
    return 0;
  });
  
  boomerang(-12.5, 0, 1, 45, 0.6, 1400, true, 12, false);
  matchloader.set(true);

  outtakeTask.stop();
  driveChassis(2, 2);
  outtake(5);
  vex::wait(1000,msec);

  colorSortEnabled = true;
}

void auton(){
  
}