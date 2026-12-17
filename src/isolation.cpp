#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

void blue_goal_iso(){
    // Start at (61, 0), zipties touching wall, claw with preload, facing 90
    
    chassis.set_coordinates(61, 0, 90);
    //spins toggle to blue
    chassis.drive_distance(-7);
    chassis.drive_distance(9,270,12,12); 
    chassis.drive_distance(-7);
    chassis.drive_distance(8,270,12,12); 
    chassis.drive_distance(-7, 270,12,12);

    set_robot_dist_pos(56, 0, 90);
    chassis.set_coordinates(56, 0, 90);
    go_to_pos_iso(54, 10, 130); //go to blue goal

    //score preload + set up for next pickup
    claw_arm_to_score();
    chassis.drive_distance(-5); //drive into goal
    claw_out(); //scored
    claw_arm_to_ground_pickup();

    //need to add pos check here

    //pick up pin near midfield
    go_to_pos_iso(28,0,90);
    chassis.drive_distance(-3);
    claw_in();

    //score
    go_to_pos_iso(54, 10, 225); //go to blue goal
    cascade_to_height(3);
    claw_arm_to_score();
    chassis.drive_distance(-5); //drive into goal
    claw_out(); //scored
    chassis.drive_distance(13); //midfield
}


