#include "vex.h"

using namespace vex;
competition Competition;

//JAR-Template Config

Drive chassis(
//Drive Setup:
ZERO_TRACKER_ODOM,
//Left Motors:
motor_group(LeftFront, LeftBackBottom, LeftBackTop),
//Right Motors:
motor_group(RightFront, RightBackBottom, RightBackTop),
//Inertial Sensor Port
PORT3,
//Wheel Diameter:
3.25,
//Gear Ratio:
0.667,
//Gyro Scale:
360,

//The rest of the drive constructor for POSITION TRACKING.
//For ZERO_TRACKER_ODOM, ONLY adjust the FORWARD TRACKER CENTER DISTANCE.

//FOR HOLONOMIC DRIVES ONLY: 
//LF:      //RF:    
PORT1,     -PORT2,
//LB:      //RB: 
PORT3,     -PORT4,
//Forward Tracker Port
3,
//Forward Tracker Diameter:
2.75,
//Input Forward Tracker center distance (a positive distance corresponds to a tracker on the right side of the robot, negative is left.)
//For a zero tracker tank drive with odom, put the positive distance from the center of the robot to the right side of the drive.
//This distance is in inches:
6.25,
//Sideways Tracker Port
1,
//Sideways Tracker Diameter:
-2.75,
//Sideways Tracker Center Distance
5.5
);

int current_auton_selection = 0;
bool auto_started = false;

void pre_auton() {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  default_constants();
  
  while(!auto_started){
    //Print battery values, etc. here
    task::sleep(10);
  }
}

void autonomous(void) {
  auto_started = true;
  //turn test:
  turn_to_angle_pid(45);
  wait(2,sec);
  turn_to_angle_pid(135);
  wait(2,sec);
  turn_to_angle_pid(180);
  wait(2,sec);
//   // turn_to_angle_pid(0);
//   // wait(2,sec);
 }

void usercontrol(void) {
  // User control code here, inside the loop
  while (1) {
    Controller.ButtonLeft.pressed(intake_block_in);
    Controller.ButtonLeft.released(intake_stop);
    Controller.ButtonRight.pressed(score_in_middle);
    Controller.ButtonRight.released(intake_stop);
    Controller.ButtonDown.pressed(score_in_low);
    Controller.ButtonDown.released(intake_stop);
    Controller.ButtonUp.pressed(score_in_high);
    Controller.ButtonUp.released(intake_stop);
    Controller.ButtonA.pressed(unloader_down);
    Controller.ButtonB.pressed(unloader_up);
    chassis.control_tank();
    wait(20, msec); 
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  pre_auton();
  while (true) {
    wait(100, msec);
  }
}
