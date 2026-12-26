#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

int cascade_up_6(){
  cascade_to_height(6.5);
  return 0;
}

int claw_arm_90(){
  arm_to_angle(90);
  return 0;
}

void blue_goal_iso(){
    // Start at (61, 0), zipties touching wall, claw with preload, facing 90
    
    //action: spin toggle
    chassis.set_coordinates(60.5, 0, 90);
    //spins toggle to red
    chassis.drive_distance(-2);
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2,90);
    wait(0.2, seconds);
    //spins to blue
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2);
    chassis.set_coordinates(59, 0, 77); //checked
    set_robot_dist_pos(75, 6, 6);
    wait(0.1, seconds);
    vex::task claw_task(claw_arm_90); //moves claw arm up while driving
    go_to_pos_iso(55, 13, 168); //go to blue goal

    //score preload + set up for next pickup
    claw_task.stop();
    //chassis.drive_distance(-7,169,12,12); //drive into goal
    arm_to_angle(70); //places pin
    claw_out(); //scored
    chassis.set_coordinates(48, 14, 168);
    set_robot_dist_pos(53, 4, 4);    
    wait(0.1, seconds);
    //chassis.drive_distance(7,169,12,12);
    arm_to_angle(78);

    //pick up pin near midfield
    go_to_pos_iso(37,-2,90);
    chassis.drive_distance(-4.8);
    claw_in();
    vex::task cascade_task(cascade_up_6); //moves cascade up while driving
    //score
    go_to_pos_iso(36, 12, 220); //go to blue goal
    cascade_task.stop();
    chassis.drive_distance(-7,220,12,12); //drive into goal
    claw_out(); //scored
}


void safe_blue_goal_iso(){
  // Start at (61, 0), zipties touching wall, claw with preload, facing 90
    
    chassis.set_coordinates(61, 0, 90);
    //spins toggle to red
    chassis.drive_distance(-2);
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2,90);
    wait(0.2, seconds);
    //spins to blue
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2);

    chassis.set_coordinates(60, 0, 75);
    set_robot_dist_pos(6, 6, 6);
    wait(0.1, seconds);
    go_to_pos_iso(50, 9, 168); //go to blue goal

    //score preload + set up for next pickup
    arm_to_angle(90);
    chassis.drive_distance(-6); //drive into goal
    arm_to_angle(70); //places pin
    claw_out(); //scored

    chassis.set_coordinates(48, 15, 168);
    set_robot_dist_pos(53, 4, 4);
    wait(0.1, seconds);
    chassis.drive_distance(5,168,12,12);

    //go midfield
    go_to_pos_iso(24,12);
}