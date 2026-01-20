#include "vex.h"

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
//   unloader_up();
//   chassis.drive_distance(-60);
//   wait(15,sec);
//   for(int i = 0; i<10; i++){
//     move_in_square();
//   }
//   vex::task colorSort1 = vex::task(color_sort_red_high);
//   color_sorter_piston_up();
  //unload_from_loader(true);
  isolation_red();


}

void auto_Interaction(void) {
  step_1();
  step_2();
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
  //red_left_interaction();
  while (1) {
  set_robot_dist_pos();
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
  Controller.ButtonX.pressed(color_sorter_piston_down);
  Controller.ButtonY.pressed(color_sorter_piston_up);
  wait(20, msec); 
  }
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
      // get last map data
      //jetson_comms.get_data( &local_map );
      // Brain.Screen.clearScreen();
      wait(1,sec);
      // set our location to be sent to partner robot
      link.set_remote_location( local_map.pos.x, local_map.pos.y, local_map.pos.az, local_map.pos.status );
 
      //fprintf(fp, "%.2f %.2f %.2f\n", local_map.pos.x, local_map.pos.y, local_map.pos.az);

      // request new data    
      // NOTE: This request should only happen in a single task.    
      jetson_comms.request_map();

      // Allow other tasks to run
      this_thread::sleep_for(loop_time);
  }
}