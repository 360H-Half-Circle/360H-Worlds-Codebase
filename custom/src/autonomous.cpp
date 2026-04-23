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

void auton(){
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();
  wing.set(true);
  
  storeIntake();

  vex::task([]{
    vex::wait(520, msec);
    matchloader.set(true);
    return 0;
  }
  );
  moveToPoint(-26, -23,1,1000,false,12,false, 2);

  // smooth_turn(230, 800, 12);
  boomerang(-55, -48, 1, 270, 0.01, 2500, false, 12);
  smooth_turn(270, 200, 12);

  driveChassis(6,6);
  vex::wait(500, msec);
  resetPositionFront();
  resetPositionLeft();

  matchloadUntilOppositeColor(900, 100);

  resetPositionFront();
  resetPositionLeft();

  // GOAL5
  moveToPoint(-28, -49, -1, 1000, true, 11);
  // boomerang(-28, 49, -1, 275, 0.1, 1000, true, 11);

  driveChassis(-6,-4);
  colorSortEnabled = false;
  bool scored = scoreUntilFinished(2000);
  stopChassis(vex::coast);

  hood.set(false);
  left_chassis.setStopping(vex::brake);
  right_chassis.setStopping(vex::brake);
}