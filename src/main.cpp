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
PORT3,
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
  // User control code here, inside the loop
  chassis.set_coordinates(24,24,45);
  get_nearest_block();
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
ai::robot_link       link( PORT15, "robot_32456_1", linkType::manager );
#else
#pragma message("building for the worker")
ai::robot_link       link( PORT10, "robot_32456_1", linkType::worker );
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

 while(1) {
    jetson_comms.get_data( &local_map );
    Brain.Screen.printAt(5, 60, "Robot X (m): %.2f", local_map.pos.x);

    // 3. Send this updated record BACK to the Jetson 
    // In some versions of this API, this happens via the request_map call 
    // which syncs the local_map object with the Coprocessor.
    jetson_comms.request_map();
    
    // 2. Prepare the position data in METERS for the Jetson
    // Note: local_map.pos is the standard structure for robot location
    local_map.pos.x = chassis.get_X_position() * 0.0254; // Inches to Meters
    local_map.pos.y = chassis.get_Y_position() * 0.0254; // Inches to Meters
    local_map.pos.az = chassis.get_absolute_heading();   // Degrees
    local_map.pos.status = 1; // Mark as "Good/Active"

    // 4. Update your partner robot link as well
    link.set_remote_location(local_map.pos.x, local_map.pos.y, local_map.pos.az, local_map.pos.status);

    this_thread::sleep_for(loop_time);
  }
}