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

int wait_unloader_down() {
  wait(0.5,seconds);
  unloader_down();
  return 0;
}

int lookOnBlueSideForRed() {
  get_red_blocks(0,75,-75,75);
  return 0;
}

int lookOnRedSideForblue() {
  get_red_blocks(-75,0,-75,75);
  return 0;
}

void other_side_interaction_red(){
  chassis.drive_stop(hold);
  color_sorter_piston_up();
  wait(0.5, seconds);
  intake_stop();
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  // if(chassis.get_absolute_heading() < 130 && chassis.get_absolute_heading() > 140){
  //   chassis.set_heading(135);
  // }
  //if ended at the right place
  if(chassis.get_Y_position() < 25.5 && chassis.get_Y_position() > 5.5 && chassis.get_X_position() < -5.5 && chassis.get_X_position() > -25.5){
    chassis.set_coordinates(-15.5,15.5,chassis.get_absolute_heading());
  }
  else{
    go_to_red_mid_goal_interaction_unloader_up();
  }
  
  vex::task cs = vex::task(color_sort_red_mid);
  wait(0.1,sec);
  chassis.drive_distance(-30);
  unloader_up();
  go_to_pos(40,16,180);
  chassis.drive_distance(48);
  set_robot_dist_pos(45,4,4);
  wait(0.1,sec);
  chassis.drive_distance(-48);
  chassis.drive_distance(48);
  set_robot_dist_pos(45,4,4);
  wait(0.1,sec);
  chassis.drive_distance(-30);
  cs.stop();

  //round 1 of block hunting
  vex::task lookForRed1 = vex::task(lookForRedOnBlueSide);
  wait(25,seconds);
  lookForRed1.stop();

  chassis.drive_stop(coast);
  vex::task cs2 = vex::task(color_sort_red_high);
  //go to set pos
  //go_to_pos_unless_bump(-36, 24,chassis.get_absolute_heading());
  go_to_pos(36,0);
  go_to_pos(36, -24, 180);
  wait(0.1,sec);
  set_robot_dist_pos(52,12,12);
  wait(0.1,sec);
  //checkCoordinatesWithGPS();
  //go to goal
  cs2.stop();
  intake_stop();
  go_to_blue_mid_goal_interaction_offset();
  score_in_middle(100);
  wait(5,seconds);

  //round 2 of block hunting
  intake_stop();
  unloader_up();
  chassis.drive_distance(-20);
  vex::task lookForRed2 = vex::task(lookForRedOnBlueSide);
  wait(25,seconds);
  lookForRed2.stop();

  chassis.drive_stop(coast);
  //go to set pos
  go_to_pos(36, -24, 180);
  wait(0.1,sec);
  set_robot_dist_pos(52,12,12);
  wait(0.1,sec);
  //checkCoordinatesWithGPS();
  //go to goal
  //cs3.stop();
  intake_stop();
  go_to_blue_mid_goal_interaction_offset();
  score_in_middle(100);
  wait(10,seconds);
}

void other_side_interaction_blue(){
  chassis.drive_stop(hold);
  color_sorter_piston_up();
  wait(0.5, seconds);
  intake_stop();
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  // if(chassis.get_absolute_heading() < 310 && chassis.get_absolute_heading() > 320){
  //   chassis.set_heading(315);
  // }
  //if ended at the right place
  if(chassis.get_Y_position() > -25.5 && chassis.get_Y_position() < -5.5 && chassis.get_X_position() > 5.5 && chassis.get_X_position() < 25.5){
    chassis.set_coordinates(15.5,-15.5,chassis.get_absolute_heading());
  }
  else{
    go_to_blue_mid_goal_interaction_unloader_up();
  }
  
  vex::task cs = vex::task(color_sort_blue_mid);
  wait(0.1,sec);
  chassis.drive_distance(-30);
  unloader_up();
  go_to_pos(-40,-16,0);
  chassis.drive_distance(48);
  set_robot_dist_pos(45,4,4);
  wait(0.1,sec);
  chassis.drive_distance(-48);
  chassis.drive_distance(48);
  set_robot_dist_pos(45,4,4);
  wait(0.1,sec);
  chassis.drive_distance(-30);
  cs.stop();

  //round 1 of block hunting
  vex::task lookForBlue1 = vex::task(lookForBlueOnRedSide);
  wait(25,seconds);
  lookForBlue1.stop();
  //vex::task::stop(cs);

  chassis.drive_stop(coast);
  vex::task cs2 = vex::task(color_sort_blue_high);
  //go to set pos
  //go_to_pos_unless_bump(-36, 24,chassis.get_absolute_heading());
  go_to_pos(-36,0);
  go_to_pos(-36, 24, 0);
  wait(0.1,sec);
  set_robot_dist_pos(52,12,12);
  wait(0.1,sec);
  //checkCoordinatesWithGPS();
  //go to goal
  cs2.stop();
  intake_stop();
  go_to_red_mid_goal_interaction_offset();
  score_in_middle(100);
  wait(5,seconds);

  //round 2 of block hunting
  intake_stop();
  unloader_up();
  chassis.drive_distance(-20);
  vex::task lookForBlue2 = vex::task(lookForBlueOnRedSide);
  wait(25,seconds);
  lookForBlue2.stop();
  //vex::task::stop(cs);

  chassis.drive_stop(coast);
  //vex::task cs3 = vex::task(color_sort_blue_high);
  //go to set pos
  //go_to_pos_unless_bump(-36, 24, chassis.get_absolute_heading());
  go_to_pos(-36, 24, 0);
  wait(0.1,sec);
  set_robot_dist_pos(52,12,12);
  wait(0.1,sec);
  //checkCoordinatesWithGPS();
  //go to goal
  //cs3.stop();
  intake_stop();
  go_to_red_mid_goal_interaction_offset();
  score_in_middle(100);
  wait(10,seconds);
}

void checkCoordinatesWithGPS() { 
  if(chassis.get_X_position() > GPSSensor.xPosition() - 10 && chassis.get_X_position() < GPSSensor.xPosition() + 10){
    chassis.set_coordinates(GPSSensor.xPosition(), chassis.get_Y_position(), chassis.get_absolute_heading());
  }
  if(chassis.get_Y_position() > GPSSensor.yPosition() - 10 && chassis.get_Y_position() < GPSSensor.yPosition() + 10){
    chassis.set_coordinates(chassis.get_X_position(), GPSSensor.yPosition(), chassis.get_absolute_heading());
  }
}

void go_to_blue_mid_goal_interaction_unloader_up(){
  vex::task cs = vex::task(color_sort_blue_high);
  odom_constants();
  go_to_pos(19,-19,315);
  cs.stop();
  drive_until_bump(315);
  chassis.drive_stop(hold);
}

void go_to_red_mid_goal_interaction_unloader_up(){
  vex::task cs = vex::task(color_sort_red_high);
  odom_constants();
  go_to_pos(-19,19,135);
  cs.stop();
  drive_until_bump(135);
  chassis.drive_stop(hold);
}

void go_to_blue_low_goal_interaction(){
  vex::task cs = vex::task(color_sort_blue_high);
  odom_constants();
  //chassis.turn_to_point(24,-24,315);
  //go_to_pos_unless_bump(26,-26,315);
  go_to_pos(16,15,225);
  cs.stop();
  chassis.drive_distance(7);
  chassis.drive_stop(hold);
}

void go_to_red_low_goal_interaction(){
  vex::task cs = vex::task(color_sort_red_high);
  odom_constants();
  //chassis.turn_to_point(24,-24,315);
  //go_to_pos_unless_bump(26,-26,315);
  go_to_pos(-16,-15,45);
  cs.stop();
  chassis.drive_distance(7);
  chassis.drive_stop(hold);
}
//stop color sort b4 calling this
void score_low_goal_only_low_interaction_red(){
  go_to_red_low_goal_interaction();
  intake_stop();
  score_in_low(100);
  wait(4,sec);
  // score_in_middle(100);
  // chassis.drive_distance(-1);
  // wait(3,sec);
  // unloader_up();
  intake_stop();
  intake_block_in();
  chassis.drive_distance(-20);
}
//stop color sort b4 calling this
void score_low_goal_only_low_interaction_blue(){
  go_to_blue_low_goal_interaction();
  intake_stop();
  score_in_low(100);
  wait(4,sec);
  // score_in_middle(100);
  // chassis.drive_distance(-1);
  // wait(3,sec);
  // unloader_up();
  intake_stop();
  intake_block_in();
  chassis.drive_distance(-20);
}

//stop color sort b4 calling this
void score_low_goal_interaction_blue(){
  go_to_blue_low_goal_interaction();
  intake_stop();
  score_in_low(100);
  wait(4,sec);
  score_in_middle(100);
  chassis.drive_distance(-1);
  wait(3,sec);
  unloader_up();
  chassis.drive_distance(-20);
  intake_stop();
}

//stop color sort b4 calling this
void score_low_goal_interaction_red(){
  go_to_red_low_goal_interaction();
  intake_stop();
  score_in_low(100);
  wait(4,sec);
  score_in_middle(100);
  chassis.drive_distance(-1);
  wait(3,sec);
  unloader_up();
  chassis.drive_distance(-20);
  intake_stop();
}

int lookForRedOnBlueSide() {
  get_red_blocks(3,75,-75,75);
  return 0;
}

int lookForBlueOnRedSide() {
  get_blue_blocks(-75,-3,-75,75);
  return 0;
}

int lookOnBlueSide() {
  get_blue_blocks(3,75,-75,75);
  return 0;
}


int lookOnRedSide() {
  get_red_blocks(-75,-3,-75,75);
  return 0;
}

void go_to_pos_unless_bump(float x, float y, float h){
  chassis.turn_to_point(x,y);
  chassis.drive_with_voltage(6,6);
  wait(0.2,seconds);
  while((chassis.get_X_position() > x+0.5 || chassis.get_X_position() < x-0.5) &&
            (chassis.get_Y_position() > y+0.5 || chassis.get_Y_position() < y-0.5)){
              chassis.drive_with_voltage(5.5,5.5);
              wait(10, msec);
              if(LeftFront.current(amp) >= 2.5 && RightFront.current(amp) >= 2.5){
                chassis.drive_distance(-6);
                return;
              }
  }
  chassis.drive_stop(coast);
  wait(0.3,sec);
  chassis.turn_to_angle(h);
}

void score_unloader_interaction_blue(){
  //same side blue interaction
  go_to_guard_goal_blue();
  wait(8,sec);
  set_robot_dist_pos(45,10,10);
  unloader_up();
  wait(0.1,seconds);
  chassis.set_coordinates(31,48,chassis.get_absolute_heading()); //was 31.5
  chassis.drive_distance(10);
  chassis.turn_to_angle(90);
  wait(0.5,sec);
  set_robot_dist_pos(40,7,7);
  wait(0.1,sec);

  //go to loader
  vex::task colorSort3 = vex::task(color_sort_blue_high);
  vex::task unloader_down_task = vex::task(wait_unloader_down);

  //go to loader pos
  go_to_pos(45, 48, 90);
  unload_from_loader_slow();
  unloader_down_task.stop();
  wait(0.1,seconds);
  chassis.turn_to_angle(90);
  wait(0.3,sec);
  chassis.set_coordinates(48,48,chassis.get_absolute_heading());
  wait(0.1,seconds);
  set_robot_dist_pos(30,6,6);
  wait(0.1,seconds);
  //wait(10,seconds);
  unloader_up();
  colorSort3.stop();
  //go to low goal and only push
  score_low_goal_only_low_interaction_blue();
  intake_stop();
  go_to_blue_mid_goal_interaction_offset();
  //cs.stop();
  wait(0.1,sec);
  intake_stop();
  wait(1,sec);
  score_in_middle(100);
  wait(7,seconds);
  chassis.drive_distance(-20);
  unloader_up();
  //done with goign==
  //score_low_goal_interaction_blue();
  go_to_pos(36,0);

  //scored from loader in first mid goal
  vex::task hunt = vex::task (lookOnBlueSide);
  wait(25,sec);
  hunt.stop();
  //intake_stop();
  chassis.drive_stop(coast);
  checkCoordinatesWithGPS();
  go_to_pos(48,-30,180);
  wait(0.5,sec);
  set_robot_dist_pos(45,15,15);
  wait(0.1,sec);
  //wait(10,seconds);
  go_to_blue_mid_goal_interaction_offset();
  //cs.stop();
  wait(0.1,sec);
  intake_stop();
  wait(1,sec);
  score_in_middle(100);
  wait(5,seconds);
  vex::task::stopAll();
  intake_stop();
  wait(1,sec);
  score_in_middle(100);
}

void score_unloader_interaction_red(){
  //same side red interaction
  go_to_guard_goal_red();
  wait(8,sec);
  set_robot_dist_pos(45,10,10);
  unloader_up();
  wait(0.1,seconds);
  chassis.set_coordinates(-31,-48,chassis.get_absolute_heading()); //was 31.5
  chassis.drive_distance(10);
  chassis.turn_to_angle(-90);
  wait(0.5,sec);
  set_robot_dist_pos(40,7,7);
  wait(0.1,sec);

  //go to loader
  vex::task colorSort3 = vex::task(color_sort_red_high);
  vex::task unloader_down_task = vex::task(wait_unloader_down);

  //go to loader pos
  go_to_pos(-45, -48, -90);
  unload_from_loader_slow();
  unloader_down_task.stop();
  wait(0.1,seconds);
  chassis.turn_to_angle(-90);
  wait(0.3,sec);
  chassis.set_coordinates(-48,-48,chassis.get_absolute_heading());
  wait(0.1,seconds);
  set_robot_dist_pos(30,6,6);
  wait(0.1,seconds);
  //wait(10,seconds);
  unloader_up();
  colorSort3.stop();
  //score_low_goal_interaction_red();

  score_low_goal_only_low_interaction_red();
  intake_stop();

  //insert going to mid goal
  go_to_red_mid_goal_interaction_offset();
  //cs.stop();
  wait(0.1,sec);
  intake_stop();
  wait(1,sec);
  score_in_middle(100);
  wait(7,seconds);
  chassis.drive_distance(-20);
  unloader_up();
  //finished insert
  go_to_pos(-36,0);

  //scored from loader in first mid goal
  vex::task hunt = vex::task (lookOnRedSide);
  wait(25,sec);
  hunt.stop();
  //intake_stop();
  chassis.drive_stop(coast);
  checkCoordinatesWithGPS();
  go_to_pos(-48,30,0);
  wait(0.5,sec);
  set_robot_dist_pos(45,15,15);
  wait(0.1,sec);
  //wait(10,seconds);
  go_to_red_mid_goal_interaction_offset();
  //cs.stop();
  wait(0.1,sec);
  intake_stop();
  wait(1,sec);
  score_in_middle(100);
  vex::task::stopAll();
  intake_stop();
  wait(1,sec);
  score_in_middle(100);
}

void go_to_guard_goal_red(){
  chassis.drive_stop(hold);
  color_sorter_piston_up();
  wait(2.5, seconds);
  intake_stop();
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  // if(chassis.get_absolute_heading() < 140 && chassis.get_absolute_heading() > 130){
  //   chassis.set_heading(135);
  // }
  //if ended at the right place
  if(chassis.get_Y_position() < 25.5 && chassis.get_Y_position() > 5.5 && chassis.get_X_position() < -5.5 && chassis.get_X_position() > -25.5){
    chassis.set_coordinates(-15.5,15.5,chassis.get_absolute_heading());
  }
  else{
    go_to_red_mid_goal_interaction_unloader_up();
  }
  wait(1,sec);
  unloader_up();

  //block opponent unloading
  chassis.drive_distance(-10);
  chassis.turn_to_angle(-90);
  chassis.drive_distance(-2);
  wait(1,sec);
  set_robot_dist_pos(50,6,6);
  wait(0.1,sec);
  go_to_pos(-46, -48, -90);
  //wait(0.5,seconds);
  chassis.drive_distance(-15.5);
  chassis.drive_stop(hold);
}

void go_to_guard_goal_blue(){
  chassis.drive_stop(hold);
  color_sorter_piston_up();
  wait(2.5, seconds);
  intake_stop();
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  // if(chassis.get_absolute_heading() < 322 && chassis.get_absolute_heading() > 308){
  //   chassis.set_heading(315);
  // }
  //if ended at the right place
  if(chassis.get_Y_position() < -5.5 && chassis.get_Y_position() > -25.5 && chassis.get_X_position() < 25.5 && chassis.get_X_position() > 5.5){
    chassis.set_coordinates(15.5,-15.5,chassis.get_absolute_heading());
  }
  else{
    go_to_blue_mid_goal_interaction_unloader_up();
  }
  wait(1,sec);
  unloader_up();

  //block opponent unloading
  chassis.drive_distance(-10);
  chassis.turn_to_angle(90);
  chassis.drive_distance(-2);
  wait(1,sec);
  set_robot_dist_pos(50,6,6);
  wait(0.1,sec);
  go_to_pos(46, 48, 90);
  //wait(0.5,seconds);
  chassis.drive_distance(-15.5);
  chassis.drive_stop(hold);
}

void only_guard_goal_blue() {
  go_to_guard_goal_blue();
  wait(91,seconds);
  chassis.drive_stop(coast);
  chassis.drive_distance(3);
  wait(2,seconds);
}

void only_guard_goal_red() {
  go_to_guard_goal_red();
  wait(91,seconds);
  chassis.drive_stop(coast);
  chassis.drive_distance(3);
  wait(2,seconds);
}

void unload_guard_goal_blue() {
  go_to_guard_goal_blue();
  wait(45,seconds);
  //unload
  vex::task colorSort = vex::task(color_sort_blue_high);
  unloader_down();
  chassis.drive_distance(4);
  chassis.turn_to_angle(90);
  wait(0.5, seconds);
  set_robot_dist_pos(40,10,10);
  go_to_pos(45, 48, 90);
  unload_from_loader_slow();
  wait(0.1,seconds);
  chassis.turn_to_angle(90);
  chassis.set_coordinates(48,48,chassis.get_absolute_heading());
  set_robot_dist_pos(30,4,10);
  wait(0.1,seconds);
  colorSort.stop();
  intake_stop();
  //go_to_goal
  go_to_blue_mid_goal_interaction_offset();
  score_in_middle(100);
  wait(5,sec);
  chassis.drive_distance(-20);
  unloader_up();
  go_to_pos(48,48,90);
  chassis.drive_distance(-20);
  chassis.drive_with_voltage(-3,-3);
  chassis.drive_stop(hold);
}

void unload_guard_goal_red() {
  go_to_guard_goal_red();
  wait(45,seconds);
  //unload
  vex::task colorSort = vex::task(color_sort_red_high);
  unloader_down();
  chassis.drive_distance(4);
  chassis.turn_to_angle(-90);
  wait(0.5,seconds);
  set_robot_dist_pos(40,10,10);
  wait(0.1,seconds);
  go_to_pos(-45, -48, -90);
  unload_from_loader_slow();
  wait(0.1,seconds);
  chassis.turn_to_angle(-90);
  wait(0.5,seconds);
  chassis.set_coordinates(-48,-48,chassis.get_absolute_heading());
  wait(0.1,seconds);
  set_robot_dist_pos(30,6,10);
  wait(0.1,seconds);
  colorSort.stop();
  intake_stop();
  //go_to_goal
  go_to_red_mid_goal_interaction_offset();
  score_in_middle(100);
  wait(5,sec);
  chassis.drive_distance(-20);
  unloader_up();
  go_to_pos(-48,-48,-90);
  chassis.drive_distance(-20);
  chassis.drive_with_voltage(-3,-3);
  chassis.drive_stop(hold);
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
  vex::task cs = vex::task(color_sort_red_high);
  odom_constants();
  chassis.turn_to_point(-24,24,315);
  unloader_down();
  go_to_pos(-24,24,135);
  cs.stop();
  intake_stop();
  drive_until_bump(135);
}

void go_to_blue_mid_goal_interaction_offset(){
  //no color sort
  odom_constants();
  chassis.turn_to_angle(315);
  unloader_down();
  // used to be 18,-22
  go_to_pos(20,-22,315);
  drive_until_bump(315);
  chassis.drive_stop(hold);
}

void go_to_red_mid_goal_interaction_offset(){
  //no color sort
  odom_constants();
  chassis.turn_to_angle(135);
  unloader_down();
  //used to be -18,22
  go_to_pos(-20,22,135);
  drive_until_bump(135);
  chassis.drive_stop(hold);
}


void drive_until_bump(float angle) { 
  chassis.drive_with_voltage(3,3);
  
  // Allow time for motors to spin up so we don't trigger false positives
  wait(200, msec);

  bool bumping = false;
  
  while (!bumping) {
    if (LeftFront.current(amp) >= 1 || RightFront.current(amp) >= 1) {
      chassis.drive_stop(brake);
      RollerFrontBottom.spin(reverse);
      chassis.drive_distance(-5);
      //chassis.turn_to_angle(angle);
      chassis.drive_distance(3.5);
      RollerFrontBottom.stop();
      bumping = true;
    }
    wait(20, msec);
  }
}


void go_to_BR_loader_interaction(){
  odom_constants();
  go_to_pos(get_MAP_LOADER_X_ABS(),get_MAP_LOADER_Y_ABS()+1.5,90);
}

void go_to_RR_loader_interaction(){
  odom_constants();
  go_to_pos(-get_MAP_LOADER_X_ABS(),-(get_MAP_LOADER_Y_ABS()+1.5),270);
}

void slow_turn(){
  chassis.DriveL.spin(reverse,5,percent);
  chassis.DriveR.spin(forward,5,percent);
}

int get_red_blocks(int xMin, int xMax, int yMin, int yMax){
  int noBlockCounter = 0;
  vex::task cs = vex::task(color_sort_red_high);
  while(true){
    chassis.turn_to_angle(chassis.get_absolute_heading() + 45);
    wait(0.1, sec);
    
    DETECTION_OBJECT nearestBlock = findTarget(BallRed);
    Brain.Screen.printAt(5, 20, "d: %.2f", nearestBlock.depth);
    
    float blockAngleOffset = atan2(nearestBlock.mapLocation.x + 0.127, nearestBlock.mapLocation.y);
    blockAngleOffset = blockAngleOffset * (180.0 / M_PI);
    float blockDist_inches = nearestBlock.depth * 39.3701;
    float blockX_inches = chassis.get_X_position() + (blockDist_inches) * (sin((chassis.get_absolute_heading() + blockAngleOffset) * (M_PI / 180)));
    float blockY_inches = chassis.get_Y_position() + (blockDist_inches) * (cos((chassis.get_absolute_heading() + blockAngleOffset) * (M_PI / 180)));
    
    if(isBlockReachable(blockX_inches, blockY_inches, xMin, xMax, yMin, yMax) && nearestBlock.mapLocation.z < -0.15){
      chassis.turn_to_point(blockX_inches, blockY_inches);
      bool bumped = false;
      
      // Calculate initial straight line distance to target
      float distanceToTarget = sqrt(pow(blockX_inches - chassis.get_X_position(), 2) + pow(blockY_inches - chassis.get_Y_position(), 2));
      
      // Drive based on absolute distance to prevent missing a coordinate box and driving forever
      while(distanceToTarget > 1.8) { 
        chassis.drive_with_voltage(6,6);
        
        wait(100, msec); 
        if(LeftFront.current(amp) >= 2.35 || RightFront.current(amp) >= 2.35){
          bumped = true;
          chassis.drive_distance(-6); 
          wait(0.5,seconds);
          vex::task::suspend(cs);
          intake_stop();
          RollerFrontBottom.spin(reverse, 100, percent);
          wait(1, sec);
          vex::task::resume(cs);
          checkCoordinatesWithGPS();
          wait(0.1, sec);
          break; 
        }
        
        // Update distance calculations for the loop check
        distanceToTarget = sqrt(pow(blockX_inches - chassis.get_X_position(), 2) + pow(blockY_inches - chassis.get_Y_position(), 2));
      }
      
      // Extra intake period if we made it to the block cleanly
      if(!bumped){
        for(int i = 0; i < 20; i++){
          chassis.drive_with_voltage(6,6);
          wait(20, msec); // FIXED: Keep monitoring smooth and fast
          if(LeftFront.current(amp) >= 2.35 || RightFront.current(amp) >= 2.35){
            bumped = true;
            chassis.drive_distance(-6); 
            wait(0.5,seconds);
            vex::task::suspend(cs);
            intake_stop();
            RollerFrontBottom.spin(reverse, 100, percent);
            wait(1, sec);
            vex::task::resume(cs);
            checkCoordinatesWithGPS();
            wait(0.1, sec);
            break; 
          }
        }
        if(!bumped){
          chassis.drive_distance(-10);
        }
      }
      noBlockCounter = 0; // Reset counter since we interacted with a block
    }
    else{
        noBlockCounter++;
    }
    
    if(noBlockCounter >= 8){
        if(chassis.get_X_position() > 0){
          go_to_pos(36,0);
        }
        else{
          go_to_pos(-36,0);
        }
        noBlockCounter = 0;
    }
    wait(0.05, sec);
    set_robot_dist_pos(60, 6, 6);
    wait(0.05, sec);
  }
  return 0;
}

int get_blue_blocks(int xMin, int xMax, int yMin, int yMax) {
  int noBlockCounter = 0;
  vex::task cs = vex::task(color_sort_blue_high);
  while(true){
    chassis.turn_to_angle(chassis.get_absolute_heading() + 45);
    wait(0.1, sec);
    
    DETECTION_OBJECT nearestBlock = findTarget(BallBlue);
    Brain.Screen.printAt(5, 20, "d: %.2f", nearestBlock.depth);
    
    float blockAngleOffset = atan2(nearestBlock.mapLocation.x + 0.127, nearestBlock.mapLocation.y);
    blockAngleOffset = blockAngleOffset * (180.0 / M_PI);
    float blockDist_inches = nearestBlock.depth * 39.3701;
    float blockX_inches = chassis.get_X_position() + (blockDist_inches) * (sin((chassis.get_absolute_heading() + blockAngleOffset) * (M_PI / 180)));
    float blockY_inches = chassis.get_Y_position() + (blockDist_inches) * (cos((chassis.get_absolute_heading() + blockAngleOffset) * (M_PI / 180)));
    
    if(isBlockReachable(blockX_inches, blockY_inches, xMin, xMax, yMin, yMax) && nearestBlock.mapLocation.z < -0.15){
      chassis.turn_to_point(blockX_inches, blockY_inches);
      bool bumped = false;
      
      // Calculate initial straight line distance to target
      float distanceToTarget = sqrt(pow(blockX_inches - chassis.get_X_position(), 2) + pow(blockY_inches - chassis.get_Y_position(), 2));
      
      // Drive based on absolute distance to prevent missing a coordinate box and driving forever
      while(distanceToTarget > 1.8) { 
        chassis.drive_with_voltage(6,6);
        
        wait(100, msec); 
        if(LeftFront.current(amp) >= 2.35 || RightFront.current(amp) >= 2.35){
          bumped = true;
          chassis.drive_distance(-6); 
          wait(0.5,seconds);
          vex::task::suspend(cs);
          intake_stop();
          RollerFrontBottom.spin(reverse, 100, percent);
          wait(1, sec);
          vex::task::resume(cs);
          checkCoordinatesWithGPS();
          wait(0.1, sec);
          break; 
        }
        
        // Update distance calculations for the loop check
        distanceToTarget = sqrt(pow(blockX_inches - chassis.get_X_position(), 2) + pow(blockY_inches - chassis.get_Y_position(), 2));
      }
      
      // Extra intake period if we made it to the block cleanly
      if(!bumped){
        for(int i = 0; i < 20; i++){
          chassis.drive_with_voltage(6,6);
          wait(20, msec); // FIXED: Keep monitoring smooth and fast
          if(LeftFront.current(amp) >= 2.35 || RightFront.current(amp) >= 2.35){
            bumped = true;
            chassis.drive_distance(-6); 
            wait(0.5,seconds);
            vex::task::suspend(cs);
            intake_stop();
            RollerFrontBottom.spin(reverse, 100, percent);
            wait(1, sec);
            vex::task::resume(cs);
            checkCoordinatesWithGPS();
            wait(0.1, sec);
            break; 
          }
        }
        if(!bumped){
          chassis.drive_distance(-10);
        }
      }
      noBlockCounter = 0; // Reset counter since we interacted with a block
    }
    else{
        noBlockCounter++;
    }
    
    if(noBlockCounter >= 8){
        if(chassis.get_X_position() > 0){
          go_to_pos(36,0);
        }
        else{
          go_to_pos(-36,0);
        }
        noBlockCounter = 0;
    }
    wait(0.05, sec);
    set_robot_dist_pos(60, 6, 6);
    wait(0.05, sec);
  }
  return 0;
}

bool isBlockReachable(float blockX, float blockY, int minX, int maxX, int minY, int maxY){
  //Make no-go zones in the format (minX, maxX, minY, maxY)
  float noGoZones[9][4] = {
    {-19, 19, -19, 19},   // [0] midGoals
    {-30, 30, 44, 75},    // [1] topLongGoal
    {-30, 30, -75, -44},   // [2] botLongGoal
    {48, 75, -13, 13},    // [3] blueParkZone
    {-75, -48, -13, 13},  // [4] redParkZone
    {-75, -66, 45, 51},   // [5] RLLoader
    {-75, -66, -51, -45}, // [6] RRLoader
    {66, 75, -51, -45},   // [7] BLLoader
    {66, 75, 45, 51}      // [8] BRLoader
  };
    
    for(int i = 0; i < 9; i++){
      if(blockX > noGoZones[i][0]
      && blockX < noGoZones[i][1]
      && blockY > noGoZones[i][2]
      && blockY < noGoZones[i][3]){
      Brain.Screen.printAt(5,80,"Unreachable, zone: %.2f", i);
      //Controller.rumble("-");
      return false;
      }
    }

    if (blockX < maxX && blockX > minX && blockY < maxY && blockY > minY){
      return true;
    }

  return false;
}

int color_sort_blue_hunt(){
LowOpticalSensor.setLightPower(100,percent);
int counter =0;
while(true){
   if ((LowOpticalSensor.isNearObject() && LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240)){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
    else if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 340 || LowOpticalSensor.hue() < 10))){
      RollerBackTop.spin(reverse,15,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
  else{ //if a blue object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(forward,30,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
  }
  wait(5,msec);
  counter++;
  //every 5 sec, check that unloader sin't stuck
  if(counter > 1000){
    intake_stop();
    RollerFrontBottom.spin(reverse);
    wait(0.5,sec);
    counter = 0;
  }
}
return 1;
}