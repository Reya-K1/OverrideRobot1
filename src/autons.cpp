#include "vex.h"

void default_constants(){
  // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(10, 1.5, 0, 10, 0);
  chassis.set_heading_constants(6, .4, 0.002, 1, 15);
  chassis.set_turn_constants(12, .36, .025, 3.2, 15);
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



  

