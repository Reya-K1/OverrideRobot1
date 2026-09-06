#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

void grab_and_score_test(){
  chassis.drive_distance(36);
  chassis.turn_to_angle(90);
  intake_in();
  wait(5,sec);
  chassis.turn_to_angle(90);
  chassis.drive_distance(12);
  
}
