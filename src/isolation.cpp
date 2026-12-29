#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

int cascade_up_6(){
  //wait(0.5, seconds);
  arm_to_angle(92,70);
  cascade_to_height(9);
  return 0;
}

int claw_arm_90(){
  arm_to_angle(90,70);
  return 0;
}

void blue_goal_iso(){
  // Start at (61, 0), zipties touching wall, claw with preload, facing 90
    
  //action: spin toggle
    chassis.set_coordinates(60.5, 0, 90);
    //spins toggle to red
    chassis.drive_distance(-1.5);
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2,90);
    wait(0.2, seconds);
    //spins to blue
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2);
    chassis.set_coordinates(61, 0, 80); //checked
    set_robot_dist_pos(75, 6, 6);
    wait(0.1, seconds);
    vex::task claw_task(claw_arm_90); //moves claw arm up while driving
    go_to_pos_backwards(55, 14, 145); //go to blue goal with claw facing
    chassis.drive_distance(-4.5); //drive into goal

  //score preload + set up for next pickup
    claw_task.stop();
    arm_to_angle(70,70); //places pin
    claw_out(); //scored
    
    chassis.set_coordinates(53.5, 16, 145); //val diff from actual
    set_robot_dist_pos(53, 6, 6);    
    wait(0.1, seconds);
    chassis.drive_distance(4,145,12,12); //to keep pin scored

  //pick up pin near midfield
    arm_to_angle(74,70); //pick up angle
    go_to_pos_backwards(39,-1,90);
    chassis.drive_distance(-5);
    claw_in(); //pin picked
    cascade_to_height(2); //get pin off field so its straight
    vex::task cascade_task(cascade_up_6); //moves cascade up while driving
  //score
    go_to_pos_backwards(46, 20.5, 209); //go to blue goal
    cascade_task.stop();
    //chassis.drive_distance(-3,216,12,12);
    claw_out(); //scored
}


void safe_blue_goal_iso(){
    // Start at (60.5, 0), zipties touching wall, claw with preload, facing 90
    chassis.set_coordinates(60.5, 0, 90);
    vex::task claw_task2(claw_arm_90); //moves claw arm up while driving
    go_to_pos_backwards(55, 14, 145); //go to blue goal with claw facing
    chassis.drive_distance(-4.5);

    //score preload + set up for next pickup
    claw_task2.stop();
    arm_to_angle(70,70); //places pin
    claw_out(); //scored
    
    chassis.set_coordinates(53, 15, 145); //val diff from actual
    //set_robot_dist_pos(53, 6, 6);    
    wait(0.1, seconds);
    chassis.drive_distance(4,145,12,12); //to keep pin scored

    //pick up pin near midfield
    arm_to_angle(76,70); //pick up angle
    go_to_pos_backwards(35,-2,90);
    chassis.drive_distance(-4);
    claw_in(); //pin picked
    vex::task cascade_task2(cascade_up_6); //moves cascade up while driving
    //score
    go_to_pos_backwards(44, 14, 208); //go to blue goal
    cascade_task2.stop();
    //chassis.drive_distance(-1.5);
    claw_out(); //scored

    //go midfield
    go_to_pos_iso(24,12);
}