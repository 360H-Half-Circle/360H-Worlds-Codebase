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

void right4(){
 inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();
  // x: 51.3
  // y: 20
  //new y is 29.2
  //new x is 27
  
  storeIntake();
  vex::task([]{
    vex::wait(520, msec);
    matchloader.set(true);
    return 0;
  }
  );

  moveToPoint(-16,-21,1,1000,true,10.5);
  min_output = 7;
  moveToPoint(-26.1,-48,-1,800,false,12);
    vex::task([]{
    vex::wait(450, msec);
    scoreLongGoal();
    return 0;
  });
  driveChassis(-12, -1);
  vex::wait(300, msec);
  swing(-90, -1, 600, true, 12);
  driveChassis(-11, -11);
  vex::wait(300,msec);
  driveChassis(-6,-6);
  vex::wait(550, msec);
  stopIntake();
  
  //driveToHeading(10, -90, 700, true, 10);
  driveToHeading(15, -90, 500, true, 11);
  // resetPositionFront();
  resetPositionRight();
  driveToHeading(-4, -160, 2000, false, 10);
  wing.set(false);
  driveToHeading(-19, -88, 2000, true, 10);
  turnToAngle(-100,500,true,10);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);
  }

void auton(){
  adaptive9HoodLeft(NINE_HOOD);
}