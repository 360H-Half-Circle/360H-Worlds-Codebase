#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "motor-control.h"
#include "../custom/include/autonomous.h"
#include "../custom/include/intake.h"

void mid_awp(){
  double start_time = vex::timer::system();

  inertial_sensor.setRotation(0, deg);

  storeIntake();

  driveTo(6, 1200, true, 10);
  resetPositionLeft();
  resetPositionBack();

  wing.set(true);
  vex::task matchloaderdown([]{
    vex::wait(800, msec);
    matchloader.set(true);
    return 0;
  });

  driveDistanceSensor(24, back_sensor, 1200, 10);
  vex::wait(100, msec);
  
  resetPositionBack();

  smooth_turn(-90, 700, 12);

  driveChassis(5, 5);
  matchloadUntilOppositeColor(2000, 200);
  resetPositionFront();
  resetPositionLeft();

  boomerang(-30, -50, -1, -88, 0.5, 1000, false, 9, false);

  driveChassis(-4,-4);
  scoreUntilFinished(1000);
  matchloader.set(false);
  resetPositionFront();
  resetPositionLeft();

  smooth_turn(0, 600, 12);

  // y_pos = -40;
  x_pos = -26;
  resetPositionBack();
  storeIntake();

  vex::task([]() {
    vex::wait(1000, msec);
    matchloader.set(true);
    return 0;
  });
  moveToPoint(-22, 17, 1, 4000, true, 9, false);

  smooth_turn(315, 300, 12);
  moveToPoint(-40, 34, 1, 2000, true, 10.5, false, 3);

  smooth_turn(-90, 600, 12);
  vex::wait(200, msec);
  resetPositionFront();
  resetPositionRight();

  boomerang(-30, 49, -1, -89, 0.6, 600, false, 9, false);
  driveChassis(-6, -6);
  matchloader.set(true);
  scoreUntilFinished(1000);
  driveChassis(0,0);

  resetPositionFront();
  resetPositionRight();

  driveTo(20, 1000, false, 12);
  driveChassis(4,4);
  matchloadUntilOppositeColor(2000, 200);
  resetPositionFront();
  resetPositionRight();
  
  smooth_turn(-35, 300, 12);
  stopIntake();
  
  vex::task([] {
    vex::wait(300, msec);
    matchloader.set(false);
    vex::wait(300, msec);
    storeIntake();
    return 0;
  });
  boomerang(-17, 11.15, -1, -42, 0.6, 1400, true, 11, false);
  driveChassis(-2,-2);
  vex::wait(200,msec);
  scoreMiddleGoal(2);
  vex::wait(1000,msec);

  double elapsed = vex::timer::system() - start_time;

  std::cout << elapsed << std::endl;

  if (elapsed > 14000) return;

  mid_descore();
}
