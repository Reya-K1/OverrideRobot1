#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

void go_to_pos_skills(float x, float y) {
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
}

void go_to_pos_skills(float x, float y, float heading){
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}

void skills_robot1() {
    // Start at (58, 0), zipties touching wall, claw with preload, facing 270
    
    chassis.set_coordinates(58, 0, 270);
    //spins toggle to red
    chassis.drive_distance(4); 
    chassis.drive_distance(-4); //back away
    set_robot_dist_pos(58, 0, 270); //verify robot position
    chassis.set_coordinates(58, 0, 270);
    go_to_pos_skills(-50, -20, 255); //go to red goal

    //score preload + set up for next pickup
    claw_arm_to_score();
    cascade_to_height(5);
    chassis.drive_distance(-2); //drive into goal
    claw_out(); //scored
    cascade_to_ground_pickup(); //bring down
    claw_arm_to_ground_pickup();
    claw_out();

    //go to wall pin + pick up
    chassis.drive_distance(3); //back away from goal
    chassis.turn_to_angle(245); //face wall pin
    chassis.drive_distance(-5);
    go_to_pos_skills(-72, -25, 90); //go to wall pin
    claw_in(); //pin picked
    chassis.drive_distance(5); //back away from wall pin

    go_to_pos_skills(-52, -24, 0); //go to red goal
    claw_arm_to_score();
    cascade_to_height(8);
    chassis.drive_distance(-2); //drive into goal
    claw_out(); //scored
    cascade_to_ground_pickup(); //bring down
    claw_arm_to_ground_pickup();
    claw_out();

    //go to red loader + score on red goal
    go_to_pos_skills(-60, -60, 270);
    chassis.drive_distance(-5);
    claw_in(); //pin picked
    chassis.drive_distance(5);

    go_to_pos_skills(-48, -28, 0); //at red goal
    claw_arm_to_score();
    cascade_to_height(9);
    claw_out(); //might need to angle claw back down to avoid hitting pins?? test and see
    cascade_to_ground_pickup();
    claw_arm_to_ground_pickup();
    claw_out();
}