#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "../include/autonomous.h"
#include "motor-control.h"
#include "../include/intake.h"

// IMPORTANT: Remember to add respective function declarations to custom/include/autonomous.h
// Call these functions from custom/include/user.cpp
// Format: returnType functionName() { code }
std::vector<std::vector<double>> scaling = {
  {0, 0},
  {2.5, 0.09400453473},
  {7.5, 0.2022555992},
  {12.5, 0.2646745481},
  {17.5, 0.3548182873},
  {22.5, 0.3951412327},
  {27.5, 0.4499251424},
  {42.5, 0.5630226236},
  {57.5, 0.6381967848},
  {72.5, 0.6967510482},
  {87.5, 0.7629670943},
  {102.5, 0.7982267571},
  {117.5, 0.8649159207},
  {132.5, 0.8999937274},
  {147.5, 0.9429511551},
  {162.5, 0.976136005},
  {177.5, 1},
};

double get_scale(double target) {
  // Find a point that is larger than then target
  double initial_error = target - normalizeTarget(getInertialHeading());
  initial_error = fabs(initial_error);
  int i = 0;
  for (auto j : scaling) {
    if (j[0] >= fabs(initial_error)) 
    break;
    i++;
  }

  // If target is equal to or larger than our largest tested point, return 1.0
  if (i == scaling.size())
  return 1.0;
  // If target is equal to or smaller than our smallest tested point, return the smallest conversion
  else if (initial_error == scaling[i][0])
  return scaling[i][1];

  // Draw lines between each point
  double m = (scaling[i][1] - scaling[i - 1][1]) / (scaling[i][0] - scaling[i - 1][0]);// (y2-y1) / (x2-x1)
  double b = scaling[i][1] - (m * scaling[i][0]);// b = y - mx
  double y = (m * initial_error) + b;// y = mx + b

  return y;
}

void smooth_turn(double p_target, double time, int speed) {
  turnPID = PID(turn_kp, turn_ki, turn_kd);
  double conversion = get_scale(p_target);
  turnPID = PID(turn_kp * conversion, turn_ki * conversion, turn_kd * conversion);
  turnToAngle(p_target, time, true, speed);
}

void left_inner_wing_lineup(){
  wing.set(true);
  driveToHeading(15, -90, 600, true, 10);
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-4.2, -28, 2000, false, 10);
  wing.set(false);
  driveToHeading(-25, -92.5, 2000, true, 10);
  turnToAngle(-80,500,true,10);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);

}

void left_inner_wing_lineup_7ball(){
  
  wing.set(true);
  stopIntake();
  driveTo(14.8, 600, true, 10);
  
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-5.6, -31, 2000, false, 10);

  wing.set(false);
  driveToHeading(-26, -90, 2000, true, 7.5);
  turnToAngle(-45,500,true,3);
  matchloader.set(true);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);

}
void left_inner_wing_lineup_split(){
  stopIntake();

  wing.set(true);
  driveTo(14.8, 600, true, 10);
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-5.6, -31, 2000, false, 10);

  wing.set(false);
  driveToHeading(-26, -90, 2000, true, 10);
  turnToAngle(-45,500,true,3);
  matchloader.set(true);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);

}
void left_inner_wing_lineup_4ball(){
  
  wing.set(true);
  stopIntake();

  //matchloader.set(false);
  driveTo(14.8, 600, true, 10);
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-5.4, -27, 2000, false, 10);

  wing.set(false);
  driveToHeading(-26, -90, 2000, true, 10);
  turnToAngle(-45,500,true,3);
  matchloader.set(true);

  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);
}
void left_inner_wing_lineup2(){
  wing.set(true);
  driveToHeading(15, -90, 600, true, 10);
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-4.4, -28, 2000, false, 10);
  wing.set(false);
  driveToHeading(-25, -92.5, 2000, true, 10);
  turnToAngle(-45,500,true,5);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);
  
  }
void left_inner_wing_lineup_other(){
  wing.set(true);
  driveTo(15, 600, true, 10);
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-3.8, -28, 2000, false, 10);
  wing.set(false);
  driveToHeading(-25, -92.5, 2000, true, 10);
  turnToAngle(-80,500,true,10);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);
  
  }
void left_inner_wing_lineup_front(){
  wing.set(true);
  driveTo(14.8, 600, true, 10);
  resetPositionFront();
  resetPositionRight();
  driveToHeading(-5.6, -33, 2000, false, 10);

  wing.set(false);
  driveToHeading(-26, -90, 2000, true, 7.5);
  turnToAngle(-45,500,true,3);
  matchloader.set(true);
  left_chassis.setStopping(brake);
  right_chassis.setStopping(brake);
  
  }

void right_outer_wing_lineup(){
wing.set(true);
driveTo(15, 600, true, 10);
resetPositionFront();
resetPositionLeft();
driveToHeading(-4.2, 165, 2000, false, 10);
wing.set(false);
driveToHeading(-25, 88.5, 2000, true, 10);
turnToAngle(103,500,true,10);
}

void right_inner_wing_lineup(){
wing.set(true);
driveTo(12, 600, true, 10);
curveCircle(-88, 10, 900, false, 10);
wing.set(false);
driveToHeading(-31, -89.3, 2000, true, 10);
}

void regular_awp(){
wing.set(true);
storeIntake();
driveTo(6, 1200, true, 10) ;
resetPositionBack();
resetPositionLeft();
vex::task matchloaderdown([]{
  vex::wait(800, msec);
  matchloader.set(true);
  return 0;
  });
moveToPoint(-48, -41.6, -1, 2000, false, 11, false);

smooth_turn(-90, 700, 12);
driveChassis(5,5);
vex::wait(1000, msec);
resetPositionFront();
resetPositionLeft();
vex::wait(10, msec);
boomerang(-25, -50, -1, -88, 0.5, 1600, false, 10, false);
driveChassis(-4,-4);
scoreLongGoal();
vex::wait(1200, msec);
//turnToAngle(-95, 500, true, 12 );
matchloader.set(false);
driveChassis(3,3);
vex::wait(100, msec);
resetPositionFront();
resetPositionLeft();

smooth_turn(0, 600, 12);
y_pos = -45;
x_pos = -26;
storeIntake();
vex::task matchloaderdown1([]{
vex::wait(400, msec);
matchloader.set(true);
vex::wait(300, msec);
matchloader.set(false);
return 0;
});
moveToPoint(-25, -27, 1, 2000, false, 9, false);

vex::task matchloaderdown2([]{
vex::wait(800, msec);
matchloader.set(true);
return 0;
});
moveToPoint(-25, 19.5, 1, 2000, true, 9, false);
vex::task middleGoalReady([]{
vex::wait(100, msec);
outtake();
vex::wait(100, msec);
stopIntake();
return 0;
});
boomerang(-6, -6, -1, -45, 0.6, 700, false, 10, false);
scoreMiddleGoal();driveChassis(-1, -1);
vex::wait(700, msec);
storeIntake();;
moveToPoint(-40, 28, 1, 2000, false, 10, false);
boomerang(-55, 32, 1, -91, 0.6, 1200, true, 8, false);
driveChassis(5,5);
vex::wait(500,msec);
resetPositionFront();
resetPositionRight();
vex::wait(10,msec);
boomerang(-30, 47, -1, -88, 0.6, 2000, true, 8, false);
driveChassis(-7,-7);
scoreLongGoal();
vex::wait(1000, msec);
left_inner_wing_lineup();
}


void lm7ball(){
wing.set(true);
storeIntake();;
vex::task([]{
vex::wait(600, msec);
matchloader.set(true);
return 0;
});
moveToPoint(38, 10, 1, 2000, true, 10, false);
moveToPoint(17, 24, -1, 2300, false, 10, false);
turnToAngle(-90, 800, true, 10);
driveChassis(5,5);
vex::wait(1100, msec);
resetPositionFront();
resetPositionRight();
vex::wait(10,msec);
boomerang(-25, 50, -1, -88, 0.5, 2000, true, 8, false);
driveChassis(-8,-8);
scoreLongGoal();
vex::wait(1900, msec);
stopIntake();
left_inner_wing_lineup();

}
void lm4fs(){
wing.set(true);
storeIntake();;
vex::task([]{
vex::wait(600, msec);
matchloader.set(true);
return 0;
});
moveToPoint(38, 10, 1, 2000, true, 10, false);
moveToPoint(33, 24, -1, 2300, false, 10, false);
vex::task([]{
vex::wait(600, msec);
scoreLongGoal();
return 0;
});
driveChassis(4, -12);
vex::wait(400, msec);
swing(-90, -1, 900, true, 12);
driveChassis(-7, -7);
vex::wait(900, msec);
stopIntake();
left_inner_wing_lineup();
}

//split long wing
void lmsplitwl(){
wing.set(true);
storeIntake();;
//driveTo(28,9000,true,6);
matchloader.set(true);
moveToPoint(1,16.5,1,2000,false, 11);
boomerang(-17, 20.8, 1, -91, 0.5, 1400, false, 6, false);
driveChassis(5,5);
vex::wait(100, msec);
resetPositionFront();
resetPositionRight();
vex::wait(10,msec);
boomerang(-25, 48, -1, -88, 0.5, 2000, true, 8, false);
driveChassis(-8,-8);
scoreLongGoal();
vex::wait(1000, msec);
stopIntake();
resetPositionFront();
resetPositionRight();
matchloader.set(false);
smooth_turn(180, 600,12);
x_pos = -21;
y_pos = 65;
storeIntake();
vex::task([]{
  vex::wait(300, msec);
  matchloader.set(true);
  return 0;
});
moveToPoint(-18, 56, 1, 2000, false, 5.6, false);
smooth_turn(-49, 550, 12);
driveToHeading(-10, -45, 1200, true, 7);
driveChassis(-3,-3);
matchloader.set(false);
scoreMiddleGoal();
vex::wait(1.2, sec);
stopIntake();
driveToHeading(18.8, -30, 2000, false, 12);

smooth_turn(-90, 400, 12);
wing.set(false);
driveToHeading(-17.9, -90, 2000, true, 7);
smooth_turn(-50, 550, 12);

}
void lmsplitwlm(){
wing.set(true);
storeIntake();;
//driveTo(28,9000,true,6);
matchloader.set(true);
moveToPoint(1,16.8,1,2000,false, 11);
boomerang(-17, 20.8, 1, -91, 0.5, 1400, false, 6, false);
driveChassis(5,5);
vex::wait(100, msec);
resetPositionFront();
resetPositionRight();
vex::wait(10,msec);
boomerang(-25, 48, -1, -88, 0.5, 2000, true, 8, false);
driveChassis(-8,-8);
scoreLongGoal();
vex::wait(1000, msec);
stopIntake();
resetPositionFront();
resetPositionRight();
driveChassis(3,3);
vex::wait(100, msec);
matchloader.set(false);
smooth_turn(180, 600,12);
x_pos = -21;
y_pos = 65;
storeIntake();
vex::task([]{
  vex::wait(300, msec);
  matchloader.set(true);
  return 0;
});
moveToPoint(-19, 56, 1, 2000, false, 5.6, false);
smooth_turn(-49, 550, 12);
driveToHeading(-10, -45, 1200, true, 7);
driveChassis(-3,-3);
matchloader.set(false);
scoreMiddleGoal();
vex::wait(1.3, sec);
stopIntake();
driveToHeading(10,-45,1000,false,11);
smooth_turn(-40, 500, 12);


driveToHeading(-12,-45,1000,true,6);


}


void lmsplitwm(){
  wing.set(true);
  storeIntake();;
  //driveTo(28,9000,true,6);
  matchloader.set(true);
  moveToPoint(1,15,1,2000,false, 8);
  boomerang(-17, 20, 1, -91, 0.5, 1400, false, 6, false);
  driveChassis(5,5);
  vex::wait(100, msec);
  resetPositionFront();
  resetPositionRight();
  vex::wait(10,msec);
  boomerang(-25, 48, -1, -88, 0.5, 2000, true, 8, false);
  matchloader.set(false);

  driveChassis(-11,-11);
  scoreLongGoal();
  vex::wait(1000, msec);
  stopIntake();
  resetPositionFront();
  resetPositionRight();
  //driveChassis(3,3);
  vex::wait(100, msec);
  matchloader.set(false);
  //smooth_turn(180, 1000,12);
  //driveChassis(0,0);
  smooth_turn(180,700,12);
  vex::wait(200, msec);
  //resetPositionBack();
  resetPositionRight();
  storeIntake();;
  moveToPoint(-22 , 54, 1, 2000, true, 4, false);
  matchloader.set(true);
  driveTo(-1,500,true,4);
  matchloader.set(false);
  smooth_turn(-45, 700, 12);

  //boomerang(-26,38.5,-1,-45,0.1,3000,true,9);

  vex::task([]{
    outtake();
    vex::wait(100, msec);
    stopIntake();
    return 0;
  });
  driveTo(-12, 2000, true, 4);
  
  scoreMiddleGoal();

  /*
  vex::task([]{
    outtake();
    vex::wait(100, msec);
    stopIntake();
    return 0;
  });
  driveToHeading(-9, -40, 1200, true, 3);
  driveChassis(-3,-3);
  matchloader.set(false);
  scoreMiddleGoal();
  vex::wait(0.8, sec);
  stopIntake();
  driveTo(9, 2000, true, 8);
  
  vex::wait(50, msec);
  driveTo(-12, 2000, true, 4);*/
   
  
  
  }
void rm4ball(){

wing.set(true);
storeIntake();;
vex::task([]{
vex::wait(600, msec);
matchloader.set(true);
return 0;
});
moveToPoint(-23, 0, 1, 2000, true, 10, false);
moveToPoint(-10, 19, -1, 2000, false, 10, false);


vex::task([]{
vex::wait(700, msec);
scoreLongGoal();
return 0;
});

driveChassis(-12, 4);
vex::wait(200, msec);
swing(90, -1, 900, true, 12);
driveChassis(-9, -9);
vex::wait(800, msec);
stopIntake();

right_outer_wing_lineup();


}
void rm7ball(){
wing.set(true);
storeIntake();;
vex::task([]{
vex::wait(600, msec);
matchloader.set(true);
return 0;
});
moveToPoint(-24, 0, 1, 2000, true, 10, false);
moveToPoint(5.5, 20, -1, 2300, false, 10, false);
smooth_turn(90,700,12);
driveChassis(5,5);
vex::wait(800, msec);
driveChassis(0,0);

resetPositionFront();
resetPositionLeft();

//driveToHeading(-33, -88, 2000, true, 10);

vex::wait(10,msec);
vex::task([]{
outtake();
vex::wait(100, msec);
stopIntake();
matchloader.set(true);
return 0;
});
moveToPoint(30, 50, -1, 1900, true, 10, false);
matchloader.set(false);
driveChassis(-8,-8);
vex::wait(200,msec);
scoreLongGoal();
vex::wait(1900, msec);
stopIntake();
right_outer_wing_lineup();

}

void rmsplit(){
  wing.set(true);
storeIntake();;
//driveTo(28,9000,true,6);
matchloader.set(true);
moveToPoint(-1,17,1,2000,false, 8);
boomerang(20, 32, 1, 91, 0.5, 1400, false, 6, false);
driveChassis(5,5);
vex::wait(300, msec);
resetPositionFront();
resetPositionLeft();
vex::wait(10,msec);
boomerang(28, 48, -1, -88, 0.5, 2000, true, 8, false);
driveChassis(-8,-8);
scoreLongGoal();
vex::wait(1000, msec);
stopIntake();
resetPositionFront();
resetPositionLeft();
driveChassis(3,3);
vex::wait(100, msec);
matchloader.set(false);
smooth_turn(180, 1000,12);
resetPositionBack();
resetPositionLeft();
moveToPoint(25, 27, 1, 2000, false, 6);
smooth_turn(-135, 700, 8);
driveToHeading(12.2, -135, 2000, true, 7);
outtake();
vex::wait(800, msec);
stopIntake();
driveToHeading(-17, -145, 2000, false, 7);
smooth_turn(-90, 700, 12);
}

void rlonglm(){
  wing.set(true);
storeIntake();;
//driveTo(28,9000,true,6);
matchloader.set(true);
moveToPoint(-1,19,1,2000,false, 8);
boomerang(20, 35, 1, 91, 0.5, 1400, false, 6, false);
driveChassis(5,5);
vex::wait(600, msec);
resetPositionFront();
resetPositionLeft();
vex::wait(10,msec);
vex::task([]{
  outtake();
  vex::wait(150, msec);
  stopIntake();
  return 0;
}); 
moveToPoint(34, 50, -1, 2000, true, 10, false);
driveToHeading(-10, 90, 600, false, 10);
driveChassis(-3,-3);
scoreLongGoal();
vex::wait(1000, msec);
stopIntake();
storeIntake();

resetPositionFront();
resetPositionLeft();
driveChassis(3,3);
vex::wait(100, msec);
matchloader.set(false);
smooth_turn(180, 1000,12);
resetPositionBack();
resetPositionLeft();
moveToPoint(25, 27, 1, 2000, false, 6);
smooth_turn(-135, 700, 8);
driveToHeading(13.2, -135, 2000, true, 7);
outtake();
vex::wait(800, msec);
stopIntake();
storeIntake();
driveToHeading(-15, -145, 2000, false, 7);
smooth_turn(180, 400, 12);
vex::task([]{
  vex::wait(1000, msec);
  matchloader.set(true);
  return 0;
  });
moveToPoint(22.5, -20, 1, 2000, false, 8);
driveTo(-1,500,8);
smooth_turn(142, 500, 12);
matchloader.set(false);
driveTo(-21, 2000, true, 6);
driveChassis(-2,-2);
scoreMiddleGoal();

}
void left4front(){
  inertial_sensor.setRotation(getInertialHeading() + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  // x: 51.3
  // y: 20
  //new y is 29.2
  //new x is 27
  
  storeIntake();
  vex::task([]{
    vex::wait(600, msec);
    matchloader.set(true);
    return 0;
  }
  );
  moveToPoint(-16.8, 28.8, 1, 900, false, 10.5);
  moveToPoint(-21.5, 48.5, -1, 600, false, 12);
  vex::task([]{
    vex::wait(780, msec);
    scoreLongGoal();
    return 0;
  });
  swing(-90, -1, 900, true, 12);
  driveChassis(-11, -11);
  vex::wait(200,msec);
  driveChassis(-6,-6);
  vex::wait(750, msec);
  stopIntake();
  
  left_inner_wing_lineup_4ball();
}

void left7front(){
    wing.set(true);
  inertial_sensor.setRotation(getInertialHeading() + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  storeIntake();
  vex::task([]{
    vex::wait(600, msec);
    matchloader.set(true);
    return 0;
  }
  );
  moveToPoint(-20.5, 26.8, 1, 800, false, 10.5);
  smooth_turn(-40,150,12);
  //moveToPoint(-57, 39, 1, 1800, false, 11);
  boomerang(-57,40.2,1,-90,0.1,1700,false,10);
  //boomerang(-55, 43, 1, -90, 0.4, 900, false, 7);
  //boomerang(-55, 43, 1, -90, 0.4, 900, false, 7);
  smooth_turn(180+90, 400, 8);
  driveChassis(5, 5);
  vex::wait(1000, msec);
  //resetAngle(getInertialHeading() + 90);
  resetPositionFront();
  resetPositionRight();
  logger.info("%.2f, %.2f", x_pos, y_pos);
 
  moveToPoint(-35, 48, -1, 600, false, 11, false);
  vex::task([]{
    outtake();
    vex::wait(150, msec);
    stopIntake();
    vex::wait(350, msec);
    scoreLongGoal();
    return 0;
  });
  driveToHeading(-5, -91, 500, false, 7);
  driveChassis(-10,-10);
  vex::wait(200, msec);
  driveChassis(-4, -4);
  scoreLongGoal();
  vex::wait(1400, msec);
  stopIntake();
  left_inner_wing_lineup_7ball();

}

void leftsplit43(){
  inertial_sensor.setRotation(getInertialHeading() + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  storeIntake();
  vex::task([]{
    vex::wait(600, msec);
    matchloader.set(true);
    return 0;
  }
  );
  moveToPoint(-17.5, 27.8, 1, 800, false, 10.5);
  boomerang(-12,11,-1,-45,0.2,600,false,6);
  //driveTo(-2,1000,false,8);
  driveChassis(-7, -7);
  vex::wait(200, msec);
  driveChassis(-1, -1);
  scoreMiddleGoal();
  vex::wait(800, msec);
  //resetAngle(getInertialHeading() + 90);
  storeIntake();
  reset_odom(-10, 10);
  //moveToPoint(-52.5, 48, 1, 1200, true, 10);
  boomerang(-42.5,41,1,-90,0.1,1200,true,10);
  //smooth_turn(-90, 300, 9);
  driveChassis(5, 5);
  vex::wait(1000, msec);
  smooth_turn(-90,300,8);
  resetPositionFront();
  resetPositionRight();
  logger.info("%.2f, %.2f", x_pos, y_pos);
  vex::task([]{
    vex::wait(450,msec);
    outtake();
    vex::wait(80, msec);
    stopIntake();
    return 0;
  });
  moveToPoint(-40, 48, -1, 600, false, 11, false);
  driveToHeading(-12, -90, 500, false, 7);
  driveChassis(-6, -6);
  scoreLongGoal();
  vex::wait(1000, msec);
  left_inner_wing_lineup_split();
}

void matchloaderleftsplitendWing(){
resetPositionFront();
resetPositionLeft();
  wing.set(true);
storeIntake();;
//driveTo(28,9000,true,6);
matchloader.set(true);
moveToPoint(-48,7,1,2000,false, 11);
boomerang(-62, 11.4, 1, -91, 0.5, 1400, false, 6, false);
driveChassis(5,5);
vex::wait(100, msec);
resetPositionFront();
resetPositionRight();
vex::wait(10,msec);
boomerang(-25, 48, -1, -88, 0.5, 2000, true, 8, false);
driveChassis(-8,-8);
scoreLongGoal();
vex::wait(1000, msec);
stopIntake();
resetPositionFront();
resetPositionRight();
driveChassis(3,3);
vex::wait(100, msec);
matchloader.set(false);
smooth_turn(180, 600,12);
x_pos = -21;
y_pos = 65;
storeIntake();
vex::task([]{
  vex::wait(300, msec);
  matchloader.set(true);
  return 0;
});
moveToPoint(-19, 56, 1, 2000, false, 5.6, false);
smooth_turn(-49, 550, 12);
driveToHeading(-10, -45, 1200, true, 7);
driveChassis(-3,-3);
matchloader.set(false);
scoreMiddleGoal();
vex::wait(1.3, sec);
stopIntake();

driveToHeading(18.5, -30, 2000, false, 12);

smooth_turn(-90, 400, 12);
wing.set(false);
driveToHeading(-11.6, -90, 2000, true, 7);
smooth_turn(-40, 550, 6);
}

void descoreLongAuto(){
  wing.set(true);
  inertial_sensor.setRotation(getInertialHeading() + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  storeIntake();
  vex::task([]{
    vex::wait(590, msec);
    matchloader.set(true);
    return 0;
  }
  );
  moveToPoint(-20.5, 26.8, 1, 800, false, 10.5);
  smooth_turn(-40,200,12);
  moveToPoint(-57, 39.4, 1, 1800, false, 11);
  //boomerang(-55, 43, 1, -90, 0.4, 900, false, 7);
  smooth_turn(180+90, 700, 8);
  driveChassis(5, 5);
  vex::wait(1000, msec);
  //resetAngle(getInertialHeading() + 90);
  resetPositionFront();
  resetPositionRight();
  smooth_turn(-35, 300, 12);
vex::task outtake3([]{
  vex::wait(850,msec);
  outtake();
  vex::wait(150, msec);
  stopIntake();
  vex::wait(110,msec);
  scoreMiddleGoal();
  return 0;
  });
boomerang(-19.2, 10, -1, -42, 0.6, 1400, true, 9, false);
driveChassis(-1,-1);
vex::wait(500,msec);
//driveChassis(0,0);
matchloader.set(false);
vex::wait(300,msec);
storeIntake();
smooth_turn(-20,1000,6);

moveToPoint(-21,41.4,1,2000,false,6);
smooth_turn(0,1000,6);
driveTo(5,1000,false,5);

vex::wait(20,msec);
driveTo(-1,1000,false,6);
//smooth_turn(-90,1000,6);
turnToAngle(-90,1000,true,6);
stopIntake();
vex::task wing3([]{
  vex::wait(40, msec);
  wing.set(false);
  return 0;
});
driveTo(3.5,1000,false,6);

driveTo(31,3000,true,10);
vex::wait(400,msec);
resetPositionFront();
resetPositionRight();
smooth_turn(-150,1000,6);
vex::task outake([]{
  outtake();
  vex::wait(30, msec);
  stopIntake();
  return 0;
});
boomerang(-26, 46.5,-1,-90,0.1,1000,false,8);
driveChassis(-5,-5);
scoreLongGoal();
wing.set(true);
wait(1000,msec);
driveTo(8.5,1000,false,12);
smooth_turn(-44,1000,12);

driveTo(-25,1000,false,12);

driveTo(-9,1000,true,12);
driveTo(-5,25,false,8);

}

void adaptive4ball(){
  inertial_sensor.setRotation(getInertialHeading() + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  // x: 51.3
  // y: 20
  //new y is 29.2
  //new x is 27
  
  storeIntake();
  vex::task([]{
    vex::wait(600, msec);
    matchloader.set(true);
    return 0;
  }
  );
  moveToPoint(-16.8, 28.8, 1, 900, false, 10.5);
  moveToPoint(-23, 48.5, -1, 600, false, 12);
  vex::task([]{
    vex::wait(780, msec);
    scoreLongGoal();
    return 0;
  });
  swing(-90, -1, 900, true, 12);
  driveChassis(-11, -11);
  vex::wait(300,msec);
  driveChassis(-6,-6);
  vex::wait(750, msec);
  stopIntake();
  


  if(back_sensor.value()>1143){

    left_inner_wing_lineup_4ball();
  } else {
    resetPositionRight();
    resetPositionFront();
    storeIntake();
    moveToPoint(-57, 46.4, 1, 1800, false, 11);
    //boomerang(-55, 43, 1, -90, 0.4, 900, false, 7);
    smooth_turn(180+90, 700, 8);
   driveChassis(6, 6);
   vex::wait(1000, msec);
   //resetAngle(getInertialHeading() + 90);
    resetPositionFront();
  resetPositionRight();
  smooth_turn(-35, 300, 12);
vex::task outtake3([]{
  vex::wait(850,msec);
  outtake();
  vex::wait(150, msec);
  stopIntake();
  vex::wait(110,msec);
  scoreMiddleGoal();
  return 0;
  });
boomerang(-18.2, 13, -1, -42, 0.6, 1400, true, 9, false);
driveChassis(-1,-1);
vex::wait(500,msec);
driveTo(12,1000,true,6);

driveTo(-12,1000,false,6);
  }
  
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

void mid_awp(){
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

  driveDistanceSensor(26, back_sensor, 1200, 10);
  vex::wait(100, msec);
  
  resetPositionBack();

  smooth_turn(-90, 700, 12);

  driveChassis(5, 5);
  // driveDistanceSensor(13.5, front_sensor, 1000, 7, 1, -1);
  matchloadUntilOppositeColor(2000, 1000);
  resetPositionFront();
  resetPositionLeft();
  vex::task([] {
    stopIntake();
    vex::wait(250, msec);
    storeIntake();
    return 0;
  });

  boomerang(-25, -50.5, -1, -88, 0.5, 1500, false, 9, false);

  driveChassis(-4,-4);
  scoreUntilFinished(1000);
  matchloader.set(false);
  driveChassis(3,3);
  vex::wait(100, msec);
  resetPositionFront();
  resetPositionLeft();

  smooth_turn(0, 600, 12);

  // y_pos = -40;
  // x_pos = -26;
  resetPositionBack();
  resetPositionLeft();
  storeIntake();

  vex::task([]() {
    vex::wait(1000, msec);
    matchloader.set(true);
    return 0;
  });
  moveToPoint(-22, 17, 1, 4000, true, 9, false);

  smooth_turn(315, 300, 12);
  moveToPoint(-40, 38, 1, 2000, true, 10.5, false, 3);
  // boomerang(-45, 37, 1, -90, 0.2, 2000, false, 12, false);

  smooth_turn(-90, 600, 12);
  resetPositionFront();
  resetPositionRight();

  boomerang(-22, 49, -1, -89, 0.6, 600, false, 9, false);
  driveChassis(-6, -6);
  matchloader.set(true);
  scoreUntilFinished(1000);
  driveChassis(0,0);

  resetPositionFront();
  resetPositionRight();

  driveTo(20, 1000, false, 12);
  driveChassis(5,5);
  matchloadUntilOppositeColor(2000, 1000);
  resetPositionFront();
  resetPositionRight();

    // moveToPoint(-50, 48, 1,500, false, 10, false);
  
  smooth_turn(-35, 300, 12);
  
  boomerang(-19, 11.15, -1, -42, 0.6, 1400, true, 11, false);
  driveChassis(-2,-2);
  vex::wait(200,msec);
  scoreMiddleGoal(2);
  vex::wait(1000,msec);
  driveTo(10,1000,true,11);
  midDescore.set(true);
  middleGoal.set(true);
  driveTo(-9,1000,true,4);
}

void lm4ball(){
    wing.set(true);
    storeIntake();;
    //driveTo(28,9000,true,6);
    matchloader.set(true);
    moveToPoint(1,15,1,2000,false, 9);
    boomerang(-17, 20, 1, -91, 0.5, 1400, false, 6, false);
    driveChassis(5,5);
    vex::wait(100, msec);
    resetPositionFront();
    resetPositionRight();
    vex::wait(10,msec);
    boomerang(-25, 48, -1, -88, 0.5, 2000, true, 8, false);
    driveChassis(-4,-4);
    scoreLongGoal();
    vex::wait(1000, msec);
    matchloader.set(false);
    stopIntake();
    wing.set(true);
    driveToHeading(15, -90, 600, true, 10);
    resetPositionFront();
    resetPositionRight();
    driveToHeading(-4.6, -28, 2000, false, 10);
    wing.set(false);
    driveToHeading(-28.5, -92.5, 2000, true, 10);
    turnToAngle(-80,500,true,10);
    left_chassis.setStopping(brake);
    right_chassis.setStopping(brake);
    //driveToHeading(-20, -90, 2000, true, 10);
}

void adaptive9HoodRight() {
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

void adaptive9HoodLeft() {
  inertial_sensor.setRotation(getInertialHeading()  + 90, deg);
  resetPositionBack();
  resetPositionLeft();
  wing.set(true);

  x_pos += 8;
  
  storeIntake();

  moveToPoint(-18, 27,1,1000,true,10.5);

  vex::task([]{
    vex::wait(500, msec);
    matchloader.set(true);
    return 0;
  });
  boomerang(-12, 45, 1, 0, 0.5, 1000, true, 10);
  
  smooth_turn(0, 300, 12);
  matchloader.set(false);

  vex::task([]{
    vex::wait(500, msec);
    matchloader.set(true);
    return 0;
  });

  boomerang(-40,40,-1, 90, 0.5, 2000, true, 10.5);

  resetPositionBack();
  resetPositionLeft();

  moveToPoint(-25,40.5,-1, 2000,true,10.5);
  smooth_turn(270, 500, 12);

  resetPositionFront();
  resetPositionRight();

  driveChassis(6,6);
  resetPositionFront();
  resetPositionRight();

  matchloadUntilOppositeColor(1300);
  vex::task([]{
    stopIntake();
    vex::wait(500, msec);
    storeIntake();
    return 0;
  });

  // driveToHeading(-15, 270, 750);

  resetPositionFront();
  resetPositionRight();

  // moveToPoint(-30, -40, -1, 2000, true, 10);
  boomerang(-30, 57.25, -1, 270, 0.5, 2000, true, 10.5);

  colorSortEnabled = false;
  color_sort.set(false);

  matchloader.set(false);
  driveToHeading(-30, 280, 1000, true, 10);
  turnToAngle(270, 400, 12);
  wing.set(false);
  
  resetPositionRight();

  driveToHeading(20, -90, 2000, true, 10);
  driveToHeading(14, -200, 2000, false, 10);
  smooth_turn(-90, 400, 12);

  resetPositionFront();
  resetPositionRight();

  // GOAL
  moveToPoint(-25, 51, -1, 800, true, 7);
  // driveToHeading(-10, 270, 800, true);

  driveChassis(-8,-4);
  bool scored = scoreUntilFinished(3000);
  stopChassis(vex::coast);

  colorSortEnabled = true; 

  scored = true;
  std::cout << "Scored: " << scored << std::endl;
  if (scored) {
    hood.set(false);
    left_chassis.setStopping(vex::brake);
    right_chassis.setStopping(vex::brake);
    return;
  }

  return;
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
  
  boomerang(-7, 7, -1, -45, 0.6, 1400, true, 9, false);
  driveChassis(-2,-2);
  vex::wait(200,msec);
  scoreMiddleGoal(6);
}

void auton(){
  // matchloader.set(true);
  // storeIntake();
  // vex::wait(500, msec);
  // driveTo(20, 1000, false, 12);
  // driveChassis(5,5);
  // matchloadUntilOppositeColor(2000);
  // resetPositionFront();
  // resetPositionRight();

  

  // driveChassis(-5, -5);
  // vex::wait(500, msec);
  // driveChassis(0, 0);
  // return;
  // matchloadUntilOppositeColor(2000);
  // driveChassis(-5, -5);
  // vex::wait(500, msec);
  // driveChassis(0, 0);
  // return;
  // wing.set(true);
  // vex::wait(5000, msec);
  // wing.set(false);
  // color_sort.set(true);
  // vex::wait(5000, msec);
  // color_sort.set(false);
  // middleGoal.set(true);
  // vex::wait(5000, msec);
  // middleGoal.set(false);
  // midDescore.set(true);
  // vex::wait(5000, msec);
  // midDescore.set(false);
  // matchloader.set(true);
  // vex::wait(5000, msec);
  // matchloader.set(false);
  // intake_lift.set(true);
  // vex::wait(5000, msec);
  // intake_lift.set(false);
  // hood.set(false);
  // vex::wait(5000, msec);
  // hood.set(true);
  // vex::wait(500000, msec);
  // right4();
  mid_awp();
  // adaptive9HoodRight();
}

//lmsplitwlm(); matchloader 4+3 with mid descore ending 

 
/*

Funcitons

turnToAngle(angle, timeout, arpitexplainthis, speed (10/12));

smooth_turn(angle, timeout, speed (10/12));





*/