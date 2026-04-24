#include "vex.h"
#include "motor-control.h"
#include "../custom/include/autonomous.h"
#include "../custom/include/intake.h"
#include "../custom/include/logger.h"
#include "../custom/include/robot-config.h"
#include "../custom/include/button.hpp"
#include "../custom/include/image.h"
// Modify autonomous, driver, or pre-auton code below

#define SKILLS false
#define BLUE 1
#define RED 2

std::string autonNames[] = {
  "Red SWP", // 0
  "Blue SWP", // 1
  "RL 9Split", // 2
  "BL 9Split", // 3
  "RL 9Adapt", // 4
  "BL 9Adapt", // 5
  "RL 9Hood", // 6
  "BL 9Hood", // 7
  "RR 9Split", // 8
  "BR 9Split", // 9
  "RR 9Adapt", // 10
  "BR 9Adapt", // 11
  "RR 9Hood", // 12
  "BR 9Hood", // 13
  "Red LSWP", // 14
  "Blue LSWP", // 15
  "Blue 4Right", // 16
  "Red 4Right", // 17
  "Blue 7Hood", // 18
  "Red 7Hood" // 19
};

int selected_auton = 4;
int selectedPage = 0;
std::vector<std::vector<Button>> pages = {};
std::vector<Button> buttons = {};

void userInterfaceTask() {
  for (Button& b : pages[selectedPage]) b.draw();
  
  while (true) {
    for (Button& b : pages[selectedPage]) {
      if (b.isPressed()) {
        b.pressed();
      }
    }

    Brain.Screen.setFillColor(vex::color::black);
    Brain.Screen.setPenColor(vex::color::black);
    Brain.Screen.drawRectangle(360, 190, 120, 50);
    Brain.Screen.setPenColor(selected_color == BLUE ? vex::color::blue : vex::color::red); 
    Brain.Screen.printAt(360, 210, (selected_color == BLUE ? "Color: Blue" : "Color: Red"));
    Brain.Screen.setPenColor(vex::color::white); 
    Brain.Screen.printAt(400, 230, autonNames[selected_auton].c_str());

    vex::wait(20, msec); // Don't hog the CPU
  }
}

// Modify autonomous, driver, or pre-auton code below
int auton_selected = 5;
int color_selected = 1;
bool auto_started = false;
vex::thread* odom = nullptr;
vex::thread* antijam = nullptr;
vex::thread* colorsort = nullptr;
vex::thread* buttonPress = nullptr;
void taskHandler(bool driver){
  if (!antijam) antijam = new vex::thread(antiJamTask);
  if (!colorsort) colorsort = new vex::thread(colorSortTask);
  if (!odom) odom = new vex::thread(trackNoOdomWheel);
  if (!buttonPress) buttonPress = new vex::thread(userInterfaceTask);
  if(!driver && odom == nullptr) { 
  } else if (driver && odom != nullptr) {
    odom->interrupt();
    delete odom;
    odom = nullptr; 
  }
}

void activeOpticals() {
  matchloader_optical.setLightPower(100, pct);
  wait(100, msec);
  matchloader_optical.integrationTime(5);

  scoring_optical.setLightPower(100, pct);
  wait(100, msec);
  scoring_optical.integrationTime(5);

  color_sort_optical.setLightPower(100, pct);
  wait(100, msec);
  color_sort_optical.integrationTime(5);
}

void selectPage(int page) {
  selectedPage = page;
  Brain.Screen.clearScreen();
  for (Button b : pages[selectedPage]) {
    b.draw();
  }
}

void selectAuton(int auton) {
  selected_auton = auton;
}

Button home(10, 150, 100, 40, "Home", vex::color::black, [] {
  selectPage(0);
});

void redRightAutos() {
  Button r9split(10, 20, 100, 50, "RR 9Split", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(8);
  });

  Button r9adapt(10 + 120, 20, 100, 50, "RR 9Adapt", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(10);
  });

  Button r9hood(10 + 120*2, 20, 100, 50, "RR 9Hood", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(12);
  });

  Button fourWing(10 + 120*3, 20, 100, 50, "R 4Wing", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(17);
  });

  Button sevenHood(10, 20 + 70, 100, 50, "R 7Hood", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(19);
  });

  pages.push_back({home, r9split, r9adapt, r9hood, fourWing, sevenHood});
}

void blueRightAutos() {
  Button b9split(10, 20, 100, 50, "BR 9Split", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(9);
  });

  Button b9adapt(10 + 120, 20, 100, 50, "BR 9Adapt", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(11);
  });

  Button b9hood(10 + 120*2, 20, 100, 50, "BR 9Hood", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(13);
  });

  Button fourWing(10 + 120*3, 20, 100, 50, "B 4Wing", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(16);
  });

  Button sevenHood(10, 20 + 70, 100, 50, "B 7Hood", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(18);
  });


  pages.push_back({home, b9split, b9adapt, b9hood, fourWing, sevenHood});
}

void redLeftAutos() {
  Button r9split(10, 20, 100, 50, "RL 9Split", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(2);
  });

  Button r9adapt(10 + 120, 20, 100, 50, "RL 9Adapt", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(4);
  });

  Button r9hood(10 + 120*2, 20, 100, 50, "RL 9Hood", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(6);
  });

  pages.push_back({home, r9split, r9adapt, r9hood});
}

void blueLeftAutos() {
  Button b9split(10, 20, 100, 50, "BL 9Split", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(3);
  });

  Button b9adapt(10 + 120, 20, 100, 50, "BL 9Adapt", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(5);
  });

  Button b9hood(10 + 120*2, 20, 100, 50, "BL 9Hood", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(7);
  });

  pages.push_back({home, b9split, b9adapt, b9hood});
}

void autoSelector() {
  Button color(10, 20 + 70, 100, 50, "Color", vex::color(0, 0, 0), [] {
    if (selected_color == RED) selected_color = BLUE;
    else if (selected_color == BLUE) selected_color = RED;
  });

  Button redLeft(10, 20, 100, 50, "R Left", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectPage(1);
  });

  Button redRight(10 + 120, 20, 100, 50, "R Right", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectPage(2);
  });

  Button blueLeft(10 + 120*2, 20, 100, 50, "B Left", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectPage(3);
  });

  Button blueRight(10 + 120*3, 20, 100, 50, "B Right", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectPage(4);
  });

  Button redSWP(10 + 120, 20 + 70, 100, 50, "R SWP", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(0);
  });

  Button blueSWP(10 + 120*2, 20 + 70, 100, 50, "B SWP", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(1);
  });

  Button redLowSWP(10 + 120, 20 + 70 * 2, 100, 50, "R LSWP", vex::color(255, 0, 0), [] {
    selected_color = RED;
    selectAuton(14);
  });

  Button blueLowSWP(10 + 120*2, 20 + 70 * 2, 100, 50, "B LSWP", vex::color(0, 0, 255), [] {
    selected_color = BLUE;
    selectAuton(15);
  });

  pages.push_back({redLeft, redRight  , blueLeft, blueRight, redSWP, blueSWP, redLowSWP, blueLowSWP, color});
  redLeftAutos();
  redRightAutos();
  blueLeftAutos();
  blueRightAutos();
}

void runAutonomous() {
  std::cout << "AUTON: " << vex::timer::system() << std::endl;
  buttonPress->interrupt();

  vex::task([] {
    activeOpticals();
    return 0;
  });
  auto_started = true;

  selected_color = BLUE;
  adaptiveSevenRightTwoLessBalls(NINE_ADAPT);
  return;
  
  switch (selected_auton) {
    // RED SWP
    case 0:
      mid_awp();
      break;
    // BLUE SWP
    case 1:
      mid_awp();
      break;
    // RL 9SPLIT
    case 2:
      nineLeftSplit();
      break;
    // BL 9SPLIT
    case 3:
      nineLeftSplit();
      break;
    // RL 9ADAPT
    case 4:
      nineLeftAdapt();
      break;
    // BL 9ADAPT
    case 5:
      nineLeftAdapt();
      break;
    // RL 9HOOD
    case 6:
      nineLeftHood();
      break;
    // BL 9HOOD
    case 7:
      nineLeftHood();
      break;
    // RR 9SPLIT
    case 8:
      nineRightSplit();
      break;
    // BR 9SPLIT
    case 9:
      nineRightSplit();
      break;
    // RR 9ADAPT
    case 10:
      nineRightAdapt();
      break;
    // BR 9ADAPT
    case 11:
      nineRightAdapt();
      break;
    // RR 9HOOD
    case 12:
      nineRightHood();
      break;
    // BR 9HOOD
    case 13:
      nineRightHood();
      break;
    // RED LOW SWP
    case 14:
      low_awp();
      break;
    // BLUE LOW SWP
    case 15:
      low_awp();
      break;
    // BLUE 4RIGHT
    case 16:
      right4();
      break;
    // RED 4RIGHT
    case 17:
      right4();
      break;
    // BLUE 7HOOD
    case 18:
      adaptiveSevenRight(NINE_HOOD);
      break;
    // RED 7HOOD
    case 19:
      adaptiveSevenRight(NINE_HOOD);
      break;
  }
}

// controller_1 input variables (snake_case)
int ch1, ch2, ch3, ch4;
bool l1, l2, r1, r2;
bool button_a, button_b, button_x, button_y;
bool button_up_arrow, button_down_arrow, button_left_arrow, button_right_arrow;
int chassis_flag = 0;

float curveGain = 1.019;
float deadband = 3;
float minOutput = 10;

int sgn(float x) {
    if (x > 0) return 1;
    if (x < 0) return -1;
    return 0;
}

float curve(float input) {
    // return 0 if input is within deadzone
    if (fabs(input) <= deadband) return 0;
    // g is the output of g(x) as defined in the Desmos graph
    const float g = fabs(input) - deadband;
    // g127 is the output of g(127) as defined in the Desmos graph
    const float g127 = 127 - deadband;
    // i is the output of i(x) as defined in the Desmos graph
    const float i = pow(curveGain, g - 127) * g * sgn(input);
    // i127 is the output of i(127) as defined in the Desmos graph
    const float i127 = pow(curveGain, g127 - 127) * g127;
    return (127.0 - minOutput) / (127) * i * 127 / i127 + minOutput * sgn(input);
}

float lastLongGoalTime = 0;

void runDriver() {
  stopChassis(coast);
  heading_correction = false;
  bool downPressed;
  bool bPressed;
  bool upPressed = false;
  // taskHandler(false);
  matchloader.set(false);
  auto_started = false;
  color_sort.set(false);

  activeOpticals();

  while (true) {
    // [-100, 100] for controller stick axis values
    ch1 = controller_1.Axis1.value();
    ch2 = controller_1.Axis2.value();
    ch3 = controller_1.Axis3.value();
    ch4 = controller_1.Axis4.value();

    // true/false for controller button presses
    l1 = controller_1.ButtonL1.pressing();
    l2 = controller_1.ButtonL2.pressing();
    r1 = controller_1.ButtonR1.pressing();
    r2 = controller_1.ButtonR2.pressing();
    button_a = controller_1.ButtonA.pressing();
    button_b = controller_1.ButtonB.pressing();
    button_x = controller_1.ButtonX.pressing();
    button_y = controller_1.ButtonY.pressing();
    button_up_arrow = controller_1.ButtonUp.pressing();
    button_down_arrow = controller_1.ButtonDown.pressing();
    button_left_arrow = controller_1.ButtonLeft.pressing();
    button_right_arrow = controller_1.ButtonRight.pressing();
    
    ch2 = curve(ch2);
    ch3 = curve(ch3);

    // default tank drive or replace it with your preferred driver code here: 
    driveChassis(ch3 * (12/127.0), ch2 * (12/127.0));
    //intake
    if(r1){
      storeIntake();
      //midDescore.set(false);
  } else if(l1){
      scoreLongGoal();
      lastLongGoalTime = vex::timer::system();
      //midDescore.set(false);
  } else if(l2){
      scoreMiddleGoalDriver();
  } else if(button_down_arrow){
      if(SKILLS){
          outtake_skills();
      } else{
          outtake(7);
      }
  } else{
      stopIntake();
  }

  if (vex::timer::system() - lastLongGoalTime > 200) {
      hood.set(false);
  }

  if(r2){
      wing.set(false);
  } else{
      wing.set(true);
  }

  if (button_y) {
    midDescore.set(true);
  } else {
    midDescore.set(false);
  }

  if (button_b) {
    matchloader.set(true);
  } else {
    matchloader.set(false);
  }

  if (controller_1.ButtonX.PRESSED) {
    colorSortEnabled = !colorSortEnabled;
  }

  if (controller_1.ButtonLeft.PRESSED) {
    if (selected_color == BLUE) selected_color = RED;
    else if (selected_color == RED) selected_color = BLUE;
  }
  
  if(controller_1.ButtonUp.PRESSED){
      std::vector<vex::motor*> drivetrainMotors = {
          &left_chassis1, &left_chassis2, &left_chassis3,
          &right_chassis1, &right_chassis2, &right_chassis3
      };
      
      double temperatureSum = 0.0;
      double hotspot = 0.0;
      vex::motor* hotspotMotor = nullptr;
      
      for (vex::motor* m : drivetrainMotors) {
          double currentTemp = m->temperature(vex::temperatureUnits::celsius);
          temperatureSum += currentTemp;
          
          if (hotspot < currentTemp) {
              hotspot = currentTemp;
              hotspotMotor = m;
          }
      }
      
      double averageTemperature = temperatureSum / drivetrainMotors.size();
      temperatureSum = 0.0;
      
      std::string color = selected_color == BLUE ? "B" : "R";
      std::string enabled = colorSortEnabled ? "Y" : "N";

      char buf[32];
      snprintf(buf, sizeof(buf), "L%.0f R%.0f D:%.0f C:%s S:%s",
          left_intake.temperature(vex::temperatureUnits::celsius),
          right_intake.temperature(vex::temperatureUnits::celsius),
          averageTemperature,
          color.c_str(), enabled.c_str());
      
      controller_1.Screen.clearLine(1);
      controller_1.Screen.setCursor(1, 1);
      controller_1.Screen.print(buf);
  }

    wait(15, msec);
  }
}

void runPreAutonomous() {  
  inertial_sensor.calibrate();
  while (inertial_sensor.isCalibrating()) {
    wait(10, msec);
  }

  activeOpticals();
  autoSelector();

  odom = nullptr;
  resetChassis();
  taskHandler(false);

  controller_1.rumble("..--");
}