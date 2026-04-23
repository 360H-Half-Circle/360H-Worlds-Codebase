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
  boomerang(-11, -55, 1, 165, 0.5, 1000, true, 12);
  
  driveTo(5, 500, true);
  driveTo(-8, 500, true);
  smooth_turn(270, 500, 12);
  
  resetPositionLeft();
  resetPositionFront();

  x_pos += 8;

  driveToHeading(10, 270, 1000, false);
  resetPositionFront();
  smooth_turn(210, 300, 12);
  moveToPoint(-45, -44, 1, 1200, true, 12, false, 6);
  // boomerang(-45, -45, 1, 210, 0.1, 1200, true, 12, false);
  vex::wait(1000, msec);
  smooth_turn(270, 500, 12);

  driveChassis(6,6);
  vex::wait(500, msec);
  resetPositionFront();
  resetPositionLeft();

  matchloadUntilOppositeColor(900, 100);

  resetPositionFront();
  resetPositionLeft();

  // GOAL5
  vex::task([] {
    matchloader.set(false);
    vex::wait(300, msec);
    outtake(3);
    vex::wait(200, msec);
    storeIntake();
    return 0;
  });
  moveToPoint(-28, -49, -1, 1000, true, 11);
  // boomerang(-28, 49, -1, 275, 0.1, 1000, true, 11);

  driveChassis(-6,-4);
  colorSortEnabled = false;
  bool scored = scoreUntilFinished(state == NINE_SPLIT ? 650 : 3000);
  stopChassis(vex::coast);
 
  if (state != NINE_SPLIT && (state == NINE_HOOD || (state == NINE_ADAPT && scored))) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  } 

  stopIntake();
  resetPositionFront();
  resetPositionLeft();

  smooth_turn(0, 600, 12);

  hood.set(true);

  resetPositionBack();
  resetPositionLeft();
  storeIntake();

  colorSortEnabled = false;
  vex::task outtakeTask([] {
    bool distanceSeen = false;
    while (true) {
      if (color_sort_optical.isNearObject() && getSeenBlockColor(color_sort_optical) == selected_color) break;
      if (color_sort_distance.isObjectDetected()) distanceSeen = true;
      outtake(distanceSeen ? 6 : 12, false);

      vex::wait(5, msec);
    }
    stopIntake();
    return 0;
  });
  
  boomerang(-5, -5, 1, 45, 0.6, 1400, true, 12, false);
  matchloader.set(true);

  outtakeTask.stop();
  driveChassis(2, 2);
  outtake(5);
  vex::wait(4000,msec);

  colorSortEnabled = true;

  driveTo(-5, 1000, true);
}