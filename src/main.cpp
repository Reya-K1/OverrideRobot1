#include "vex.h"
#include <chrono>

using namespace vex;
competition Competition;

// What runs at startup, alongside the normal competition code:
//   0 = no tests (use this for matches)
//   1 = pin map test with made-up camera frames (no camera needed)
//   2 = test 1, then the live pin map test with the real camera, repeating
#define PIN_TEST_MODE 2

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
PORT16,
//Wheel Diameter:
3.24,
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
  thread clawThread(close_claw);
  Controller.ButtonL1.pressed(intake_in);
  Controller.ButtonL1.released(intake_stop);
  Controller.ButtonL2.pressed(cascade_to_ground_pickup);
  Controller.ButtonL2.released(cascade_to_intake_pickup);
  Controller.ButtonR1.pressed(claw_rightside_up);
  Controller.ButtonR2.pressed(claw_upside_down);
  Controller.ButtonLeft.pressed(claw_in);
  Controller.ButtonRight.pressed(claw_out);
  Controller.ButtonUp.pressed(claw_arm_up);
  Controller.ButtonUp.released(claw_arm_stop);
  Controller.ButtonDown.pressed(claw_arm_down);
  Controller.ButtonDown.released(claw_arm_stop);
  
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
ai::robot_link       link( PORT19, "robot_32456_1", linkType::manager );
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

  // Pin map tests (see PIN_TEST_MODE at the top of this file). Results go to the terminal and Brain screen.
#if PIN_TEST_MODE >= 1
  pin_map_test();                       // made-up frames, finishes right away
#endif
#if PIN_TEST_MODE >= 2
  wait(3, sec);                         // time to read the results before the live test clears the screen
  thread pinTest(pin_map_live_test);    // own thread so the loop below keeps requesting camera frames
#endif

 while(1) {
      // get last map data
      //jetson_comms.get_data( &local_map );
      // set our location to be sent to partner robot
      link.set_remote_location(local_map.pos.x, local_map.pos.y, local_map.pos.az, local_map.pos.status );

      //fprintf(fp, "%.2f %.2f %.2f\n", local_map.pos.x, local_map.pos.y, local_map.pos.az);

      // request new data    
      // NOTE: This request should only happen in a single task.    
      jetson_comms.request_map();

      // Allow other tasks to run
      this_thread::sleep_for(loop_time);
  }
}
