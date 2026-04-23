#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "motor-control.h"
#include "../custom/include/autonomous.h"
#include "../custom/include/intake.h"

void nineLeftHood() { adaptive9HoodLeft(NINE_HOOD); }
void nineLeftSplit() { adaptive9HoodLeft(NINE_SPLIT); }
void nineLeftAdapt() { adaptive9HoodLeft(NINE_ADAPT); }

void adaptive9HoodLeft(int state) {
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  wing.set(true);
  
  storeIntake();

  moveToPoint(-26, 27,1,1000,false,12,false, 2);

  vex::task([]{
    vex::wait(350, msec);
    matchloader.set(true);
    return 0;
  });
  boomerang(-27, 45, 1, 15, 0.5, 1000, true, 12);
  
  driveTo(5, 500, true);
  driveTo(-5, 500, true);
  smooth_turn(270, 500, 12);
  
  resetPositionRight();
  resetPositionFront();

  driveToHeading(15, 270, 1000, false);
  smooth_turn(300, 300, 12);
  moveToPoint(-46, 53, 1, 1200, true, 12, false, 6);
  smooth_turn(270, 300, 12);

  driveChassis(6,6);
  vex::wait(500, msec);
  resetPositionFront();
  resetPositionRight();

  matchloadUntilOppositeColor(1300);

  resetPositionFront();
  resetPositionRight();

  // GOAL5
  vex::task([] {
    matchloader.set(false);
    vex::wait(300, msec);
    outtake(3);
    vex::wait(150, msec);
    storeIntake();
    return 0;
  });
  moveToPoint(-28, 48, -1, 1000, true, 11);
  // boomerang(-28, 49, -1, 275, 0.1, 1000, true, 11);

  driveChassis(-4,-6);
  bool scored = scoreUntilFinished(state == NINE_SPLIT ? 650 : 3000);
  stopChassis(vex::coast);
 
  if (state != NINE_SPLIT && (state == NINE_HOOD || (state == NINE_ADAPT && scored))) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  }

  resetPositionFront();
  resetPositionRight();
  stopIntake();
  vex::task([](){
    vex::wait(250, msec);
    hood.set(false);
    return 0;
  });
  moveToPoint(-40, 47, 1, 1000, true);

  resetPositionFront();
  resetPositionRight();

  smooth_turn(-45, 300, 12);
  storeIntake();
  
  boomerang(-7, 7, -1, -45, 0.6, 1400, true, 9, false);
  scoreMiddleGoal(3.5);
  vex::wait(1500, msec);
  scoreMiddleGoal(5);
  vex::wait(600, msec);

  stopIntake();
  mid_descore();
}