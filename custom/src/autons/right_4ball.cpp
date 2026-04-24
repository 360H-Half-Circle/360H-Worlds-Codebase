#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "motor-control.h"
#include "../custom/include/autonomous.h"
#include "../custom/include/intake.h"

void right4(){
 inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();

  storeIntake();
  vex::task([]{
    vex::wait(520, msec);
    matchloader.set(true);
    return 0;
  }
  );

  moveToPoint(-26, -25,1,1000,false,12,false, 2);
  min_output = 7;
  moveToPoint(-35.4,-48,-1,800,false,12);
  //   vex::task([]{
  //   vex::wait(450, msec);
  //   scoreLongGoal();
  //   return 0;
  // });
  driveChassis(-12, -1);
  vex::wait(300, msec);
  swing(-90, -1, 600, true, 12);
  driveChassis(-11, -11);
  scoreUntilFinished(1000, false);
  driveChassis(-6,-6);
  vex::wait(550, msec);
  stopIntake();
  smooth_turn(-45, 300, 12);
  driveToHeading(4, -45, 900, false, 12);
  smooth_turn(-88, 200, 12);
  driveToHeading(-32, -90, 2000, true, 8);
  /*
  //driveToHeading(10, -90, 700, true, 10);
  driveToHeading(18, -90, 500, true, 11);
  // resetPositionFront();
  resetPositionLeft();
  driveToHeading(-5.8, -160, 2000, false, 10);
  wing.set(false);
  driveToHeading(-30, -88, 8000, true, 10);
  turnToAngle(-100,500,true,10);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);
  */
  }
