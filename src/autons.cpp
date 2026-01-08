#include "vex.h"
#include "ai_functions.h"

void default_constants(){
  // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(10, 1.5, 0, 10, 0);
  chassis.set_heading_constants(6, .4, 0.002, 1, 15);
  chassis.set_turn_constants(10, .3, .025, 3.2, 15);
  chassis.set_swing_constants(12, .3, .001, 2, 15);

  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  chassis.set_drive_exit_conditions(1.5, 300, 5000);
  chassis.set_turn_exit_conditions(1, 300, 3000);
  chassis.set_swing_exit_conditions(1, 300, 3000);
}

//Prints gps coordinates and odom coordinates to compare them
void distance_test(){
  while(1){
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5,20, "Odom x: %f", chassis.get_X_position());
    Brain.Screen.printAt(5,40, "Odom y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5,60, "Odom Heading: %f", chassis.get_absolute_heading());
    task::sleep(20);
  }
}

void move_in_square(){
  chassis.drive_distance(48);
  chassis.turn_to_angle(90);
  chassis.drive_distance(48);
  chassis.turn_to_angle(180);
  chassis.drive_distance(48);
  chassis.turn_to_angle(270);
  chassis.drive_distance(48);
  chassis.turn_to_angle(0);
}

void red_left_interaction() {
  int blockCounter = 0;
  vex::task colorSort = vex::task(color_sort_red_mid);
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  //check if isolation ended well, if not go to mid goal
  if(!(robot_in_range(-18,18, 4))) {
    go_to_red_mid_goal();
  }
  wait(2,sec);
  chassis.drive_distance(-4);
  chassis.turn_to_angle(190,11);
  chassis.drive_distance(36,chassis.get_absolute_heading(),11,6);
  go_to_pos(-18,-18,-45);
  while(true) {
    chassis.drive_distance(35,45,11,6);
    DETECTION_OBJECT nearestblock = findTarget(OBJECT::BallRed);
      if (nearestblock.depth < 5){
        go_to_pos(nearestblock.mapLocation.x, nearestblock.mapLocation.y);
        wait(1,seconds);
        chassis.drive_distance(-1*nearestblock.depth);
        blockCounter++;
    chassis.drive_distance(-35,-45,11,6);
    DETECTION_OBJECT nearestblock = findTarget(OBJECT::BallRed);
      if (nearestblock.depth < 5){
        go_to_pos(nearestblock.mapLocation.x, nearestblock.mapLocation.y);
        wait(1,seconds);
        chassis.drive_distance(-1*nearestblock.depth);
        blockCounter++;
      }
    }
    if(blockCounter > 0){
      go_to_red_mid_goal();
      colorSort.stop();
      intake_stop();
      score_in_middle();
      wait(2,sec);
      intake_stop();
      colorSort.resume();
      chassis.drive_distance(-4);
      go_to_pos(-18,-18,-45);
      blockCounter = 0;
    }
  }
}

bool get_nearest_block(){
  DETECTION_OBJECT nearestblock = findTarget(OBJECT::BallRed);
      if (nearestblock.depth < 5 && abs(nearestblock.mapLocation.x) > 15 && abs(nearestblock.mapLocation.y) > 15){
        go_to_pos(nearestblock.mapLocation.x, nearestblock.mapLocation.y);
        wait(1,seconds);
        chassis.drive_distance(-1*nearestblock.depth);
        return true;
      }
      return false;
}

void blue_left_interaction() {
  int blockCounter = 0;
  chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
  //check if isolation ended well, if not go to mid goal
  if(!(robot_in_range(13,-13, 4))) {
    go_to_blue_mid_goal();
  }
  score_in_middle();
  wait(2,sec);
  intake_stop();
  vex::task colorSort = vex::task(color_sort_blue_mid);
  chassis.drive_distance(-4);
  chassis.turn_to_angle(10,11);
  chassis.drive_distance(36,chassis.get_absolute_heading(),11,6);
  while(true) {
    
    // if(get_nearest_block) {
    //   blockCounter++;
    // }
    go_to_blue_low_goal();
    chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
    wait(0.5,sec);
    chassis.drive_distance(-4);
    // if(get_nearest_block) {
    //   blockCounter++;
    // }
    go_to_blue_mid_goal();
    chassis.set_coordinates(GPSSensor.xPosition(inches), GPSSensor.yPosition(inches), GPSSensor.heading());
    wait(0.5,sec);
    chassis.drive_distance(-4);
    // if(blockCounter > 0){
    //   go_to_blue_mid_goal();
    //   colorSort.stop();
    //   intake_stop();
    //   score_in_middle();
    //   wait(2,sec);
    //   intake_stop();
    //   colorSort.resume();
    //   chassis.drive_distance(-4);
    //   go_to_pos(18,18,135);
    //   blockCounter = 0;
    // }
  }
}


  

