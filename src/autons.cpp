#include "vex.h"
#include "ai_functions.h"

void default_constants(){
  // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(10, 1.5, 0, 10, 0);
  chassis.set_heading_constants(6, .4, 0.002, 1, 15);
  chassis.set_turn_constants(10, .29, 0.025, 2.5, 15); //ki was .025
  chassis.set_swing_constants(12, .3, .001, 2, 15);

  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  chassis.set_drive_exit_conditions(1.5, 300, 5000);
  chassis.set_turn_exit_conditions(1, 200, 3000);
  chassis.set_swing_exit_conditions(1, 300, 3000);
}

int wait_unloader_down(){
  wait(0.5,seconds);
  unloader_down();
  return 0;
}

void other_side_interaction_red(){

}

void other_side_interaction_blue(){
  
}

void score_unloader_interaction_red(){
  color_sorter_piston_up();
  intake_stop();
  chassis.drive_distance(-10);
  score_in_low(100);
  unloader_up();
  wait(0.5,seconds);
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  wait(0.5,seconds);
  //check if isolation ended well, if not go to mid goal
  if(!(robot_in_range(-14,14, 5))) {
    go_to_red_mid_goal();
  }
  else{
    chassis.set_coordinates(-14,14,135);
  }
  intake_stop();
  score_in_low(100);
  wait(0.2,seconds);
  intake_stop();
  score_in_middle(100);
  wait(3,seconds);
  intake_stop();

  //go_to_side blocks
  vex::task colorSort2 = vex::task(color_sort_red_high);
  chassis.drive_distance(-50);
  go_to_pos(-48,48);
  wait(0.5,seconds);

  chassis.turn_to_angle(-45);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  chassis.turn_to_angle(0);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  
  chassis.turn_to_angle(0);
  wait(0.5,sec);
  set_robot_dist_pos(35,4,4);
  wait(0.5,sec);
  go_to_red_mid_goal_interaction();
  colorSort2.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(20, seconds);
  //go to loader
  vex::task colorSort3 = vex::task(color_sort_red_high);
  chassis.drive_distance(-10);
  chassis.set_coordinates(-21,21,chassis.get_absolute_heading());
  vex::task unloader_down_task = vex::task(wait_unloader_down);
  go_to_RR_loader_interaction();
  unload_from_loader_slow();
  unloader_down_task.stop();
  wait(0.1,seconds);
  chassis.set_coordinates(-48,-48,chassis.get_absolute_heading());
  set_robot_dist_pos(30,3,3);
  wait(0.1,seconds);
  go_to_red_mid_goal_interaction();
  colorSort3.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(25, seconds);
}

void score_unloader_interaction_blue(){
  color_sorter_piston_up();
  wait(2,seconds);
  intake_stop();
  chassis.drive_distance(-20);
  unloader_up();
  wait(0.5,seconds);
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  if(chassis.get_absolute_heading() < 318 && chassis.get_absolute_heading() > 312){
    chassis.set_heading(315);
  }
  wait(0.5,seconds);
  chassis.turn_to_angle(180);
  chassis.drive_distance(-2);
  chassis.drive_stop(brake);
  wait(1,sec);
  set_robot_dist_pos(45,7,7);
  wait(25,sec);
  // chassis.drive_distance(-6);
  // go_to_blue_mid_goal_interaction();
  // score_in_middle();
  // wait(4,sec);
  // intake_stop();
  // chassis.drive_distance(-20);
  unloader_up();
  // //go_to_side blocks
  vex::task colorSort2 = vex::task(color_sort_blue_high);
  // chassis.drive_distance(-50);
  go_to_pos(48,-48);
  wait(0.5,seconds);
  //
  //replace following block with blockfinding code
  chassis.turn_to_angle(135);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  chassis.turn_to_angle(180);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  
  chassis.turn_to_angle(180);
  wait(0.5,sec);
  set_robot_dist_pos(35,7,7);
  wait(0.5,sec);
  go_to_blue_mid_goal_interaction();
  colorSort2.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(20, seconds);
  //go to loader
  vex::task colorSort3 = vex::task(color_sort_blue_high);
  chassis.drive_distance(-10);
  chassis.set_coordinates(21,-21,chassis.get_absolute_heading());
  vex::task unloader_down_task = vex::task(wait_unloader_down);
  go_to_BR_loader();
  unload_from_loader_slow();
  unloader_down_task.stop();
  wait(0.1,seconds);
  chassis.set_coordinates(48,48,chassis.get_absolute_heading());
  set_robot_dist_pos(30,3,3);
  wait(0.1,seconds);
  go_to_blue_mid_goal_interaction();
  colorSort3.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(25, seconds);
}

void score_unloader_aisle_red(){
  
}

void score_unloader_aisle_blue(){

}

void unload_from_loader_slow() {
  unloader_down();
  //drive into the loader
  chassis.drive_distance(20,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(8,8);
  wait(1.5,seconds);
  chassis.drive_distance(-2, chassis.get_absolute_heading(), 50);
  chassis.drive_distance(4, chassis.get_absolute_heading(), 50); //goes forward more so that the ramp is angled
  wait(1.5,seconds);
  chassis.drive_distance(-2, chassis.get_absolute_heading(), 50);
  chassis.drive_distance(4, chassis.get_absolute_heading(), 50); //goes forward more so that the ramp is angled
  wait(1.5,seconds);
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}

//changed for field red side
void go_to_red_mid_goal_interaction(){
  odom_constants();
  chassis.turn_to_point(-24,24,135);
  unloader_down();
  go_to_pos(-24,24,135);
  drive_until_bump(135);
}

void go_to_blue_mid_goal_interaction(){
  odom_constants();
  chassis.turn_to_point(24,-24,315);
  unloader_down();
  go_to_pos(24,-24,315);
  drive_until_bump(315);
}


void drive_until_bump(float angle) {
  chassis.drive_with_voltage(3,3);
  
  // Allow time for motors to spin up so we don't trigger false positives
  wait(200, msec);

  bool bumping = false;
  
  while (!bumping) {
    if (LeftFront.current(amp) >= 1 || RightFront.current(amp) >= 1) {
      chassis.drive_stop(brake);
      chassis.drive_distance(-5);
      chassis.turn_to_angle(angle);
      chassis.drive_distance(3.5);
      bumping = true;
    }
    wait(20, msec);
  }
}

void red_left_interaction_get_blocks() {
  color_sorter_piston_up();
  intake_stop();
  chassis.drive_distance(-10);
  score_in_low(100);
  unloader_up();
  wait(0.5,seconds);
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  wait(0.5,seconds);
  //check if isolation ended well, if not go to mid goal
  if(!(robot_in_range(-14,14, 5))) {
    go_to_red_mid_goal();
  }
  else{
    chassis.set_coordinates(-14,14,135);
  }
  intake_stop();
  score_in_low(100);
  wait(0.2,seconds);
  intake_stop();
  score_in_middle(100);
  wait(3,seconds);
  intake_stop();

  //go_to_side blocks
  vex::task colorSort2 = vex::task(color_sort_red_high);
  chassis.drive_distance(-50);
  go_to_pos(-48,48);
  wait(0.5,seconds);

  chassis.turn_to_angle(-45);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  chassis.turn_to_angle(0);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  
  chassis.turn_to_angle(0);
  wait(0.5,sec);
  set_robot_dist_pos(35,4,4);
  wait(0.5,sec);
  go_to_red_mid_goal_interaction();
  colorSort2.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(20, seconds);
  //go to loader
  vex::task colorSort3 = vex::task(color_sort_red_high);
  chassis.drive_distance(-10);
  chassis.set_coordinates(-21,21,chassis.get_absolute_heading());
  vex::task unloader_down_task = vex::task(wait_unloader_down);
  go_to_RR_loader_interaction();
  unload_from_loader_slow();
  unloader_down_task.stop();
  wait(0.1,seconds);
  chassis.set_coordinates(-48,-48,chassis.get_absolute_heading());
  set_robot_dist_pos(30,3,3);
  wait(0.1,seconds);
  go_to_red_mid_goal_interaction();
  colorSort3.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(25, seconds);
}

void go_to_BR_loader_interaction(){
  odom_constants();
  go_to_pos(get_MAP_LOADER_X_ABS(),get_MAP_LOADER_Y_ABS()+1.5,90);
}

void go_to_RR_loader_interaction(){
  odom_constants();
  go_to_pos(-get_MAP_LOADER_X_ABS(),-(get_MAP_LOADER_Y_ABS()+1.5),270);
}

void red_left_interaction_get_blocks_from_high() {
  color_sorter_piston_up();
  intake_stop();
  chassis.drive_distance(-20);
  unloader_up();
  wait(0.5,seconds);
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  if(chassis.get_absolute_heading() < 93 && chassis.get_absolute_heading() > 87){
    chassis.set_heading(90);
  }
  wait(0.5,seconds);
  chassis.turn_to_angle(0);
  chassis.drive_distance(-4);
  chassis.drive_stop(brake);
  wait(0.1,sec);
  set_robot_dist_pos(35,7,7);
  wait(20,sec);
  chassis.drive_distance(4);
  go_to_red_mid_goal_interaction();
  score_in_middle();
  wait(4,sec);
  intake_stop();
  chassis.drive_distance(-20);
  unloader_up();
  // //go_to_side blocks
  vex::task colorSort2 = vex::task(color_sort_red_high);
  // chassis.drive_distance(-50);
  go_to_pos(-48,48);
  wait(0.5,seconds);

  chassis.turn_to_angle(-45);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  chassis.turn_to_angle(0);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6);
  wait(0.5, seconds);
  chassis.drive_distance(-20,chassis.get_absolute_heading(),6,6);
  
  chassis.turn_to_angle(0);
  wait(0.5,sec);
  set_robot_dist_pos(35,7,7);
  wait(0.5,sec);
  go_to_red_mid_goal_interaction();
  colorSort2.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(20, seconds);
  //go to loader
  vex::task colorSort3 = vex::task(color_sort_red_high);
  chassis.drive_distance(-10);
  chassis.set_coordinates(-21,21,chassis.get_absolute_heading());
  vex::task unloader_down_task = vex::task(wait_unloader_down);
  go_to_RR_loader();
  unload_from_loader_slow();
  unloader_down_task.stop();
  wait(0.1,seconds);
  chassis.set_coordinates(-48,-48,chassis.get_absolute_heading());
  set_robot_dist_pos(30,3,3);
  wait(0.1,seconds);
  go_to_red_mid_goal_interaction();
  colorSort3.stop();
  intake_stop();
  RollerFrontBottom.spin(reverse,100,percent);
  wait(1,seconds);
  intake_stop();
  score_in_middle(100);
  wait(25, seconds);
}

void blue_left_interaction_() {
  
}

bool get_nearest_block(){
  //Make no-go zones in the format (minX, maxX, minY, maxY)
  float noGoZones[9][4] = {
    {-20, 20, -20, 20},   // [0] midGoals
    {-27, 27, 44, 52},    // [1] topLongGoal
    {-27, 27, -52, 44},   // [2] botLongGoal
    {50, 72, -12, 12},    // [3] blueParkZone
    {-72, -50, -12, 12},  // [4] redParkZone
    {-72, -66, 45, 51},   // [5] RLLoader
    {-72, -66, -51, -45}, // [6] RRLoader
    {66, 72, -51, -45},   // [7] BLLoader
    {66, 72, 45, 51}      // [8] BRLoader
  };
  while(true) {
    DETECTION_OBJECT nearestBlock = findTarget(OBJECT::BallBlue);
    
    float blockAngleOffset = atan2(nearestBlock.mapLocation.x, nearestBlock.mapLocation.y);
    float blockDist_inches = nearestBlock.depth * 39.3701;
    float blockX_inches = chassis.get_X_position() + (blockDist_inches) * (sin((chassis.get_absolute_heading() + blockAngleOffset) * (M_PI / 180)));
    float blockY_inches = chassis.get_Y_position() + (blockDist_inches) * (cos((chassis.get_absolute_heading() + blockAngleOffset) * (M_PI / 180)));

    bool blockIsReachable = true;
    for(int i = 0; i < 9; i++){
      if(blockX_inches > noGoZones[i][1]
      && blockX_inches < noGoZones[i][2]
      && blockY_inches > noGoZones[i][3]
      && blockY_inches < noGoZones[i][4]){
      blockIsReachable = false;
      }
    }

    if (blockDist_inches == 0.0) {
      blockIsReachable = false;
    }

    if (blockIsReachable){
      Controller.rumble("-");
      Brain.Screen.clearScreen();
      Brain.Screen.printAt(5, 20, "Block X (m): %.2f", blockX_inches);
      Brain.Screen.printAt(5, 40, "Block Y (m): %.2f", blockY_inches);
      Brain.Screen.printAt(5, 60, "Block Dist (m): %.2f", blockDist_inches);
      go_to_pos(blockX_inches, blockY_inches);
      wait(0.1,seconds);
      return true;
    }
    wait(0.1,seconds);
  }
  return false;
}

void keep_scanning_for_blocks() {
  while(true) {
    get_nearest_block();
  }
}

void blue_left_interaction() {
  chassis.set_heading(0);
  RollerFrontTop.spin(reverse);
  wait(3,seconds);
  chassis.drive_distance(-9);
  unloader_up();
  vex::task cs = vex::task(color_sort_blue_mid);
  wait(0.5,sec);
  chassis.turn_to_angle(45);
  chassis.drive_distance(12,chassis.get_absolute_heading(),6,6);
  wait(0.5,sec);
  chassis.drive_distance(-12);
  chassis.turn_to_angle(-45);
  chassis.drive_distance(6,chassis.get_absolute_heading(),6,6);
  wait(0.5,sec);
  chassis.drive_distance(-6);
  wait(3,sec);
  chassis.turn_to_angle(0);
  chassis.drive_distance(8.5);
  score_in_low(100);
  wait(0.2,seconds);
  intake_stop();
  score_in_middle(100);
  wait(10,sec);
  chassis.drive_distance(-0.5);
}


  
