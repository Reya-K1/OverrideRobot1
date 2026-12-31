#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

int cascade_up_task(){
  //wait(0.6, seconds);
  cascade_to_height(6);
  arm_to_angle(90,70);
  return 0;
}

int claw_arm_task(){
  arm_to_angle(74,70);
  return 0;
}

int claw_90_task(){
  arm_to_angle(95,70);
  return 0;
}

void skills_robot1() {
    // Start at (61, 0), zipties touching wall, claw with preload, facing 270
    
    //action: spin toggle
    chassis.set_coordinates(-60.5,0,270);
    spin_toggle_until_color(left_toggle_point,OverrideColor::Red);

    chassis.set_coordinates(-61, 0, 260);
    set_robot_dist_pos(75, 6, 6);
    wait(0.1, seconds);
    vex::task claw_task(claw_90_task); //arm while moving

    //score preload + set up for next pickup
    go_to_goal(neutral_red_goal_point,0);
    arm_to_angle(70,70); //places pin
    claw_out(); //scored

    print_robot_pos();
    wait(5,seconds);

    chassis.set_coordinates(-52,-17,chassis.get_absolute_heading()); //chang ehere
    //set_robot_dist_pos(53,4,4);
    chassis.drive_distance(4); //back away from goal

    //pick up yellow pin on the field
    claw_arm_to_ground_pickup();
    go_to_pos_backwards(-45, 15); //go to yellow pin with claw facing (location: (-48,24))
    wait(0.1, seconds);
    chassis.drive_distance(-3); //drive into pin - originally (-3, 8 ,8)
    claw_in(); //pin gets picked
    chassis.set_coordinates(-48,18,0);
    set_robot_dist_pos(60,6,6);

    print_robot_pos();
    wait(5, seconds);
    
    vex::task cascade_task(cascade_up_task); //moves cascade up while driving to the short black goal

    //score on short black goal (coordinates of goal: (-24,48))
    go_to_pos_iso(-32,40,45); //alternative function: score_on_goal() (cascade height: 2)
    cascade_task.stop();
    chassis.drive_distance(2);
    claw_out(); //scored
    // don't include: chassis.set_coordinates(-24,48,45) <- should it not be set to the exact coordinates of the goal?
    wait(2, seconds);

    match_load_loop(neutral_blue_goal_point, top_left_loader_point, 11, 3);

    //go to left loader
    // chassis.drive_distance(-4);
    // chassis.turn_to_angle(295);
    // get_from_loader(top_left_loader_point);
    // wait(1, seconds);
    // go_to_pos_iso(-32,40,90);
    // cascade_to_height(12); //lift the cup/pin above the goal so it doesn't run into it
    // chassis.drive_distance(3);
    // claw_out(); //scored

    //create a loop for the "score on short black goal" and "go to left loader" chunks of code

    
    //wait(0.5, seconds);

    //go to left loader
    //go_to_pos_iso(-44,63,90); //originally was (-58,60,90)
    //chassis.drive_distance(-5);
    //claw_in();
    //chassis.drive_distance(4);
    //set_robot_dist_pos(-60, 60, 270);
    //chassis.set_coordinates(-60, 0, 270);

    //score + set up
    // go_to_pos_iso(-28, 48, 90); //go to next goal
    // claw_arm_to_score();
    // Controller.rumble("...");
    // cascade_to_height(5);
    // chassis.turn_to_angle(270); //claw facing goal
    // chassis.drive_distance(-3); //drive into goal
    // //add cascade_to_height(4) if needs to go lower to not drop pin
    // claw_out(); //scored
    // cascade_down(); //bring down
    // claw_arm_to_ground_pickup();

    //go to left loader
    //go_to_pos_iso(-60,60,90);
    //chassis.drive_distance(-4);
    //claw_in();
    //chassis.drive_distance(4);

    // //score 2nd time
    // claw_arm_to_score();
    // cascade_to_height(8); //change this value depending
    // claw_out(); 
    // //might need to angle claw back down to avoid hitting pins here?? test
    // cascade_to_ground_pickup();
    // claw_arm_to_ground_pickup();
    // claw_out();
}

void skills_robot2(){
    chassis.set_coordinates(0, -58, 180);

    //spins toggle to red
    chassis.drive_distance(-2);
    chassis.drive_distance(5,180,12,12); 
    chassis.drive_distance(-4);
    chassis.drive_distance(3,180,12,12); 
    chassis.drive_distance(-17); 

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