#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "motor-control.h"
#include "../custom/include/autonomous.h"
#include "../custom/include/intake.h"

void nineRightHood() { adaptive9HoodRight(NINE_HOOD); }
void nineRightSplit() { adaptive9HoodRight(NINE_SPLIT); }
void nineRightAdapt() { adaptive9HoodRight(NINE_ADAPT); }

void adaptive9HoodRight(int state) {
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();
  wing.set(true);
  
  storeIntake();

  moveToPoint(-26, -25,1,1000,false,12,false, 2);

  vex::task([]{
    vex::wait(450, msec);
    matchloader.set(true);
    return 0;
  });
  boomerang(-8, -50, 1, 150, 0.5, 1000, true, 12);
  
  driveTo(5, 500, true);
  driveTo(-5, 500, true);
  smooth_turn(270, 500, 12);
  
  resetPositionLeft();
  resetPositionFront();

  x_pos += 8;

  driveToHeading(10, 270, 1000, false);
  resetPositionFront();
  smooth_turn(210, 300, 12);
  moveToPoint(-45, -45, 1, 1200, true, 12, false, 6);
  smooth_turn(270, 300, 12);

  driveChassis(6,6);
  vex::wait(500, msec);
  resetPositionFront();
  resetPositionLeft();

  matchloadUntilOppositeColor(1300);

  resetPositionFront();
  resetPositionLeft();

  // GOAL5
  moveToPoint(-28, -49, -1, 1000, true, 11);
  // boomerang(-28, 49, -1, 275, 0.1, 1000, true, 11);

  driveChassis(-6,-4);
  bool scored = scoreUntilFinished(state == NINE_SPLIT ? 650 : 3000);
  stopChassis(vex::coast);
 
  if (state != NINE_SPLIT && (state == NINE_HOOD || (state == NINE_ADAPT && scored))) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  } 
}