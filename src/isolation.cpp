#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

void blue_goal_iso(){
    // Start at (61, 0), zipties touching wall, claw with preload, facing 90
    
    chassis.set_coordinates(61, 0, 90);
    //spins toggle to red
    chassis.drive_distance(-2);
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2,90); //accurate up to here
    wait(0.2, seconds);
    //spins to blue
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2);

    chassis.set_coordinates(60, 0, 75);
    set_robot_dist_pos(6, 6, 6);
    wait(0.1, seconds);
    go_to_pos_iso(50, 9, 165); //go to blue goal

    //score preload + set up for next pickup
    arm_to_angle(90);
    chassis.drive_distance(-5); //drive into goal
    arm_to_angle(70); //places pin
    claw_out(); //scored

    chassis.set_coordinates(48, 15, 165);
    set_robot_dist_pos(56, 6, 6);
    chassis.drive_distance(5);
    claw_arm_to_score();
    //pick up pin near midfield
    go_to_pos_iso(33,0,90);
    chassis.drive_distance(-3);
    claw_in();

    //score
    go_to_pos_iso(37, 18, 225); //go to blue goal
    cascade_to_height(3);
    claw_arm_to_score();
    chassis.drive_distance(-7); //drive into goal
    claw_out(); //scored
    chassis.drive_distance(13); //midfield
}


