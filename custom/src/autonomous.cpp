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

void adaptive9HoodRight(int state) {
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionRight();
  wing.set(true);
  
  storeIntake();

  moveToPoint(-18,-27,1,1000,true,10.5);

  vex::task([]{
    vex::wait(500, msec);
    matchloader.set(true);
    return 0;
  });
  boomerang(-10, -55, 1, 180, 0.5, 1000, true, 10);
  
  smooth_turn(180, 300, 12);
  matchloader.set(false);

  vex::task([]{
    vex::wait(500, msec);
    matchloader.set(true);
    return 0;
  });

  boomerang(-50,-40,-1, 90, 0.5, 2000, true, 10.5);

  resetPositionBack();
  resetPositionRight();

  moveToPoint(-40,-48.5,-1, 2000,true,10.5);
  smooth_turn(270, 500, 12);

  resetPositionFront();
  resetPositionLeft();

  driveChassis(6,6);
  resetPositionFront();
  resetPositionLeft();

  matchloadUntilOppositeColor(1300);
  vex::task([]{
    stopIntake();
    vex::wait(500, msec);
    storeIntake();
    return 0;
  });

  // driveToHeading(-15, 270, 750);

  resetPositionFront();
  resetPositionLeft();

  // moveToPoint(-30, -40, -1, 2000, true, 10);
  boomerang(-30, -40, -1, 270, 0.5, 2000, true, 10.5);

  colorSortEnabled = false;
  color_sort.set(false);

  matchloader.set(false);
  driveToHeading(-30, 290, 1000, true, 10);
  turnToAngle(270, 400, 12);
  wing.set(false);
  
  driveToHeading(20, -90, 2000, true, 10);
  driveToHeading(12, -200, 2000, false, 10);
  smooth_turn(-90, 400, 12);

  // resetPositionFront();
  resetPositionLeft();

  vex::wait(100, msec);

  moveToPoint(-23, -47.5, -1, 600, true, 9);

  driveChassis(-8,-4);
  bool scored = scoreUntilFinished(3000);
  stopChassis(vex::coast);

  colorSortEnabled = true; 

  std::cout << "Scored: " << scored << std::endl;
  if (scored) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  }

  stopIntake();
  driveChassis(3,3);
  vex::wait(100, msec);
  resetPositionFront();
  resetPositionLeft();

  smooth_turn(0, 600, 12);

  hood.set(false);

  resetPositionBack();
  resetPositionLeft();
  storeIntake();

  vex::task([]{
    vex::wait(500, msec);
    outtake(6);
    return 0;
  });
  boomerang(-3, -7, 1, 45, 0.6, 1000, true, 9, false);
}

void auton(){
  adaptive9HoodLeft(NINE_HOOD);
}