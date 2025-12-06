#include "vex.h"

//--------------------------------------------------------------------------------------------------
//Drive and turn functions:
//--------------------------------------------------------------------------------------------------

void turn_to_angle_pid(float angle){
  //if turning more than 90 degrees, turn slower and more precise
  if(abs(angle - chassis.get_absolute_heading()) > 90 && angle <= 180){
    chassis.turn_to_angle(angle,9,1,300,3000,.38, .03, 3.3, 15); 
    //4th value is kp, 5th value ki, 6th value kd
  }
  //from 0-90 degrees, turn faster and less precise
  else{
    chassis.turn_to_angle(angle,11,0.8,270,2500,.37, .03, 3.4, 15);
  }
}

//--------------------------------------------------------------------------------------------------
//Scoring functions:
//--------------------------------------------------------------------------------------------------

void default_constants(){
  // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(10, 1.5, 0, 10, 0);
  chassis.set_heading_constants(6, .4, 0.002, 1, 0);
  chassis.set_turn_constants(12, .38, .03, 3.2, 15);
  chassis.set_swing_constants(12, .3, .001, 2, 15);

  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  chassis.set_drive_exit_conditions(1.5, 300, 5000);
  chassis.set_turn_exit_conditions(1, 300, 3000);
  chassis.set_swing_exit_conditions(1, 300, 3000);
}


//Prints gps coordinates and odom coordinates to compare them
void kalman_test(){
  while(1){
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5,20, "Odom x: %f", chassis.get_X_position());
    Brain.Screen.printAt(5,40, "Odom y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5,60, "Odom Heading: %f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5,80, "GPS x: %f", GPSSensor.xPosition(inches));
    Brain.Screen.printAt(5,100, "GPS y: %f", GPSSensor.yPosition(inches));
    Brain.Screen.printAt(5,120, "GPS Heading: %f", GPSSensor.heading());
    task::sleep(20);
  }
}

//function for accuracy checking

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

//--------------------------------------------------------------------------------------------------
//Skills functions:
//--------------------------------------------------------------------------------------------------

void step_1(){
  chassis.drive_distance(-25);
  chassis.turn_to_angle(90);
  chassis.drive_distance(60);
  chassis.turn_to_angle(180);
  chassis.drive_distance(76);
  chassis.turn_to_angle(270);
  chassis.drive_distance(14);
  chassis.turn_to_angle(180);
  unloader_down();
  chassis.drive_distance(16);
  chassis.drive_distance(8,chassis.get_absolute_heading(),5,5);
  intake_block_in();
  //now in front of the loader
  wait(5,sec);
  chassis.drive_distance(-15);
  unloader_up();
  chassis.turn_to_angle(270);
  chassis.drive_distance(96);
  chassis.turn_to_angle(180); 
  unloader_down();
  chassis.drive_distance(16);
  chassis.drive_distance(11.5,chassis.get_absolute_heading(),5,5);
  //now in front of the loader
  wait(5,sec); }

void step_2(){
  //turn off color sorting task here
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-15);
  unloader_up();
  chassis.turn_to_angle(45);
  chassis.drive_distance(45);
  //in front of middle goal
  score_in_middle();
  wait(5,seconds);
  intake_stop();
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-20);
  chassis.turn_to_angle(90);
  chassis.drive_distance(50);
  chassis.turn_to_angle(0);
  chassis.drive_distance(72);
  chassis.turn_to_angle(90);
  chassis.drive_distance(28);
  chassis.turn_to_angle(180);
  chassis.drive_distance(17);
  //in front of high goal
  score_in_high();
  wait(3,seconds);
  intake_stop();
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-10);
  chassis.turn_to_angle(0);
  unloader_down();
  chassis.drive_distance(12);
}

void step_3(){
  //start color sorting task here
  wait(5,sec);
  chassis.drive_distance(-10);
  unloader_up();
  chassis.turn_to_angle(45);
  chassis.drive_distance(-60);
  chassis.turn_to_angle(135);
  chassis.drive_distance(8);
  //in front of middle goal, stop color sorting task here
  score_in_middle();
  wait(5,seconds);
  chassis.drive_distance(-60);
  chassis.turn_to_angle(0);
  unloader_down();
  chassis.drive_distance(10);
  //start color sorting task here
  wait(5,sec);
  chassis.drive_distance(-10);
  unloader_up();
  chassis.turn_to_angle(180);
  chassis.drive_distance(30);
  //stop color sorting task here
  score_in_high();
  wait(3,seconds);
  chassis.drive_distance(-30);
  chassis.turn_to_angle(200);
  chassis.drive_distance(30);
  chassis.turn_to_angle(160);
  chassis.drive_distance(60);
  chassis.turn_to_angle(270);
  chassis.drive_distance(-30);
}


  void auton_1(){
    //start at corner right side
    intake_block_in();
    chassis.drive_distance(50);
    chassis.drive_distance(-15);
    chassis.turn_to_angle(-90);
    chassis.drive_distance(4,chassis.get_absolute_heading(),5,5);
    unload_from_loader();
    wait(4,sec);
    chassis.drive_distance(-10);
    chassis.turn_to_angle(180);
    score_in_high();
  }
