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
  adaptive9HoodLeft(NINE_HOOD);
}