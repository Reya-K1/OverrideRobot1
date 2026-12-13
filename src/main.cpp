#include "vex.h"
#include <chrono>

using namespace vex;
competition Competition;

ai::jetson  jetson_comms;
//JAR-Template Config

Drive chassis(
//Drive Setup:
ZERO_TRACKER_ODOM,
//Left Motors:
motor_group(LeftFront, LeftBackBottom, LeftBackTop),
//Right Motors:
motor_group(RightFront, RightBackBottom, RightBackTop),
//Inertial Sensor Port
PORT18,
//Wheel Diameter:
3.22,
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

int firstAutoFlag = 0;

void auto_Isolation(void) {
  cascade_to_height(5);
  Brain.Screen.clearScreen();
  Brain.Screen.print("Cascade to height 5");
  wait(5,sec);
  cascade_to_height(0);
  Brain.Screen.clearScreen();
  Brain.Screen.print("Cascade down");
}

void auto_Interaction(void) {
  
}

void autonomous(void) {
  firstAutoFlag++;
  if(firstAutoFlag == 1)
    auto_Isolation();
  else 
    auto_Interaction();
}

void usercontrol(void) {
  // Controller.ButtonL1.pressed(intake_in);
  // Controller.ButtonL1.released(intake_stop);
  // Controller.ButtonL2.pressed(cascade_to_ground_pickup);
  // Controller.ButtonL2.released(cascade_to_intake_pickup);
  // Controller.ButtonR1.pressed(claw_rightside_up);
  // Controller.ButtonR2.pressed(claw_upside_down);
  // Controller.ButtonLeft.pressed(claw_in);
  // Controller.ButtonRight.pressed(claw_out);
  // Controller.ButtonUp.pressed(claw_arm_up);
  // Controller.ButtonUp.released(claw_arm_stop);
  // Controller.ButtonDown.pressed(claw_arm_down);
  // Controller.ButtonDown.released(claw_arm_stop);

  // // // Drive: left stick = left side, right stick = right side
  // while (true) {
  //   chassis.control_arcade();
  //   wait(20, msec);
  // }
}

/*----------------------------------------------------------------------------*/
// Create a robot_link on PORT1 using the unique name robot_32456_1
// The unique name should probably incorporate the team number
// and be at least 12 characters so as to generate a good hash
//
// The Demo is symetrical, we send the same data and display the same status on both
// manager and worker robots
// Comment out the following definition to build for the worker robot

#define  MANAGER_ROBOT    1

#if defined(MANAGER_ROBOT)
#pragma message("building for the manager")
ai::robot_link       link( PORT14, "robot_32456_1", linkType::manager );
#else
#pragma message("building for the worker")
ai::robot_link       link( PORT6, "robot_32456_1", linkType::worker );
#endif


int main() {
  // local storage for latest data from the Jetson Nano
  static AI_RECORD local_map;

  // Run at about 15Hz
  int32_t loop_time = 33;

  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  
  
  this_thread::sleep_for(loop_time);

  // set default constants here
  vexcodeInit();
  default_constants();
  cascade_setup_start_of_game();   // the cascade's height right now becomes 0; every cascade_to_height() is measured from here
  chassis.set_coordinates(-48, 0, -90);

  // Keeps the field map up to date from the camera (field_map_live_test and go_see_goal need it)
  thread fieldMapThread(field_map_task);

 while(1) {
      //get last map data
      //jetson_comms.get_data(&local_map);
      // set our location to be sent to partner robot
      link.set_remote_location(local_map.pos.x, local_map.pos.y, local_map.pos.az, local_map.pos.status );
      //fprintf(fp, "%.2f %.2f %.2f\n", local_map.pos.x, local_map.pos.y, local_map.pos.az);

      // request new data    
      // NOTE: This request should only happen in a single task.    
      jetson_comms.request_map();

      // Camera tests from test.cpp: uncomment one (not both, they share the screen)
      //seen_objects_test();
      //pin_map_live_test();
      //field_map_live_test();

      // Allow other tasks to run
      this_thread::sleep_for(loop_time);
  }
}