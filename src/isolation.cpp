#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

int cascade_up_6(){
  arm_to_angle(92,70);
  cascade_to_height(9);
  return 0;
}

int claw_arm_90(){
  arm_to_angle(100,70);
  return 0;
}

void blue_goal_iso(){
  // Start at (60.5, 0), zipties touching wall, claw with preload, facing 90
    
  //action: spin toggle
    chassis.set_coordinates(60.5, 0, 90);
    //spins toggle to red
    chassis.drive_distance(-1.5);
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2,90);
    //spins to blue
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2);
    chassis.set_coordinates(60.5, 0, 81); //checked
    //set_robot_dist_pos(75, 6, 6);
    wait(0.1, seconds);
    vex::task claw_task(claw_arm_90); //moves claw arm up while driving
    go_to_pos_backwards(51, 18, 152); //go to blue goal with claw facing

  //score preload + set up for next pickup
    claw_task.stop();
    arm_to_angle(70,70); //places pin
    claw_out(); //scored
    print_robot_pos();
    wait(5,seconds);
    chassis.set_coordinates(51, 18, 152); //val diff from actual
    wait(0.1, seconds);
    chassis.drive_distance(4,151,12,12); //to keep pin scored

  //pick up pin near midfield
    arm_to_angle(80,70); //pick up angle
    go_to_pos_backwards(36,-1,90);
    chassis.drive_distance(-5);
    claw_in(); //pin picked
    set_robot_dist_pos(75,4,4);
    wait(0.1,seconds);
    cascade_to_height(2); //get pin off field so its straight
    vex::task cascade_task(cascade_up_6); //moves cascade up while driving
  //score
    go_to_pos_backwards(46, 20, 215); //go to blue goal fix this after pin pick consistent around 7-8 in away from goal
    cascade_task.stop();
    claw_out(); //scored
}

void safe_blue_goal_iso(){
    //does not spin toggle, scores 2 pins and goes to midfield

    chassis.set_coordinates(60.5, 0, 90); //starting pos
    vex::task claw_90_task(claw_arm_90); //moves claw arm up while driving
    go_to_pos_backwards(52, 18, 151); //go to blue goal with claw facing

  //score preload + set up for next pickup
    claw_90_task.stop();
    arm_to_angle(70,70); //places pin
    claw_out(); //scored
    chassis.set_coordinates(52, 17, 151); //val diff from actual
    wait(0.1, seconds);
    chassis.drive_distance(5,151,12,12); //to keep pin scored

  //pick up pin near midfield
    arm_to_angle(74,70); //pick up angle
    go_to_pos_backwards(37,0,90);
    chassis.drive_distance(-5,90,8,8);
    claw_in(); //pin picked
    cascade_to_height(2); //get pin off field so its straight
    vex::task casc_task(cascade_up_6); //moves cascade up while driving
  //score
    go_to_pos_backwards(46, 20, 215); //go to blue goal
    casc_task.stop();
    claw_out(); //scored

    //go midfield
    go_to_pos_iso(24,12);
}

void red_goal_iso(){
  // Start at (-61, 0), zipties touching wall, claw with preload, facing 90
    
  //action: spin toggle
    chassis.set_coordinates(-60.5, 0, 270);
    //spins toggle to red
    chassis.drive_distance(-1.5);
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2,270);
    //spins to blue
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2);
    chassis.set_coordinates(61, 0, 260); //checked
    set_robot_dist_pos(75, 6, 6);
    wait(0.1, seconds);
    vex::task red_claw_task(claw_arm_90); //moves claw arm up while driving
    go_to_pos_backwards(-51.5, -15, 332); //go to blue goal with claw facing
    chassis.drive_distance(-1); //drive into goal

  //score preload + set up for next pickup
    red_claw_task.stop();
    arm_to_angle(70,70); //places pin
    claw_out(); //scored
    chassis.set_coordinates(-51.5, -15, 151); //val diff from actual
    wait(0.1, seconds);
    chassis.drive_distance(5,151,12,12); //to keep pin scored

  //pick up pin near midfield
    arm_to_angle(74,70); //pick up angle
    go_to_pos_backwards(-37,0,270);
    chassis.drive_distance(-5);
    claw_in(); //pin picked
    cascade_to_height(2); //get pin off field so its straight
    vex::task red_cascade_task(cascade_up_6); //moves cascade up while driving
  //score
    go_to_pos_backwards(-46, -20, 35); //go to blue goal NEEDS TO BE REFINED
    red_cascade_task.stop();
    claw_out(); //scored
}

void safe_red_goal_iso(){

}