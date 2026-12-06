#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

void upper_blue_iso(){
    chassis.set_coordinates(0, 72, 270);
    go_to_pos_iso(-24, 48, 225);
    go_to_pos_iso(-12, 36, 315);
    claw_arm_to_score();
    claw_out();
    go_to_pos_iso(-14, 24, 255);
    claw_in();
    go_to_pos_iso(-12, 36, 85);
    go_to_pos_iso(-24, 48, 135);
    cascade_to_height(6);
    claw_arm_to_score();
    claw_out();
   /* go_to_pos_iso(-24, 28, 225);
    claw_arm_to_score();
    claw_in();
    go_to_pos_iso(-10, 36, 0);
    go_to_pos_iso() */

}


