#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

void skills_robot1() {
    // Start at (58, 0), zipties touching wall, claw with preload, facing 180
    
    chassis.set_coordinates(58, 0, 180);
    //spins toggle to red
    chassis.drive_distance(4); 
    chassis.drive_distance(-4); //back away
    chassis.set_coordinates(58, 0, 180);
    go_to_pos(-50, -20, 255); //go to red goal

    //score preload + set up for next pickup
    claw_arm_to_score();
    cascade_to_height(5);
    claw_out();
    cascade_to_ground_pickup();
    claw_arm_to_ground_pickup();
    claw_out();

    //go to red loader + score on red goal
    go_to_pos(-60, -60, 180);
    chassis.drive_distance(-5);
    claw_in(); //pin picked
    chassis.drive_distance(5);

    go_to_pos(-48, -28, 180); //at red goal
    claw_arm_to_score();
    cascade_to_height(9);
    claw_out(); //might need to angle claw back down to avoid hitting pins?? test and see
    cascade_to_ground_pickup();
    claw_arm_to_ground_pickup();
    claw_out();
}