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

void checkCoordinatesWithGPS() { 
  if(chassis.get_X_position() > GPSSensor.xPosition() - 10 && chassis.get_X_position() < GPSSensor.xPosition() + 10){
    chassis.set_coordinates(GPSSensor.xPosition(), chassis.get_Y_position(), chassis.get_absolute_heading());
  }
  if(chassis.get_Y_position() > GPSSensor.yPosition() - 10 && chassis.get_Y_position() < GPSSensor.yPosition() + 10){
    chassis.set_coordinates(chassis.get_X_position(), GPSSensor.yPosition(), chassis.get_absolute_heading());
  }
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


void drive_until_bump(float angle) { 
  chassis.drive_with_voltage(3,3);
  
  // Allow time for motors to spin up so we don't trigger false positives
  wait(200, msec);

  bool bumping = false;
  
  while (!bumping) {
    if (LeftFront.current(amp) >= 1 || RightFront.current(amp) >= 1) {
      chassis.drive_stop(brake);
      //RollerFrontBottom.spin(reverse);
      chassis.drive_distance(-5);
      //chassis.turn_to_angle(angle);
      chassis.drive_distance(3.5);
      //RollerFrontBottom.stop();
      bumping = true;
    }
    wait(20, msec);
  }
}