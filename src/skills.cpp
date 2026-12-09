#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;


void skills_robot1() {
    // Start at (58, 0), zipties touching wall, claw with preload, facing 270
    
    chassis.set_coordinates(-56, 0, 270);
    //spins toggle to red
    chassis.drive_distance(-2);
    chassis.drive_distance(4,270,12,12); 
    chassis.drive_distance(-4);
    chassis.drive_distance(5,270,12,12); 
    chassis.drive_distance(-7); 

    set_robot_dist_pos(-54, 0, 270);
    chassis.set_coordinates(-54, 0, 270);
    go_to_pos_iso(-50, -10, 340); //go to red goal

    //score preload + set up for next pickup
    claw_arm_to_score();
    cascade_to_height(2);
    chassis.drive_distance(-6); //drive into goal
    claw_out(); //scored
    cascade_down(); //bring down
    claw_arm_to_ground_pickup();

    //go to wall pin + pick up
    chassis.drive_distance(3); //back away from goal
    chassis.turn_to_angle(245); //face wall pin
    chassis.drive_distance(-5);
    go_to_pos_iso(-60, -25, 90); //go to wall pin
    claw_in(); //pin picked
    chassis.drive_distance(5); //back away from wall pin

    //score + set up
    go_to_pos_iso(-23, 48, 270); //go to next goal
    claw_arm_to_score(); //maybe comment this out
    cascade_to_height(8);
    chassis.drive_distance(-3); //drive into goal
    //add cascade_to_height(4) if needs to go lower to not drop pin
    claw_out(); //scored
    cascade_to_ground_pickup(); //bring down
    claw_arm_to_ground_pickup();
    claw_out();

    //go to left loader
    go_to_pos_iso(60,60,90);
    chassis.drive_distance(-4);
    claw_in();

    //score
    go_to_pos_iso(23, 48, 90); //at goal
    claw_arm_to_score();
    cascade_to_height(12);
    claw_out(); 
    //might need to angle claw back down to avoid hitting pins here?? test
    cascade_to_ground_pickup();
    claw_arm_to_ground_pickup();
    claw_out();
}

void skills_robot2(){
    chassis.set_coordinates(0, -58, 180);

    //spins toggle to red
    chassis.drive_distance(-2);
    chassis.drive_distance(3,180,12,12); 
    chassis.drive_distance(-4);
    chassis.drive_distance(5,180,12,12); 
    chassis.drive_distance(-7); 

    set_robot_dist_pos(0, -53, 180);
    chassis.set_coordinates(0, -53, 180);
    go_to_pos_iso(-12, -48, 90);
    claw_out();
    claw_arm_to_ground_pickup();
    chassis.drive_distance(3);
    claw_in();
    

    set_robot_dist_pos(-15, -48 , 270);
    cascade_to_height(2);
    chassis.drive_distance(9);
    go_to_pos(-39, -33, 315);
    cascade_to_height(8);
    chassis.drive_distance(3);
    claw_out();






}