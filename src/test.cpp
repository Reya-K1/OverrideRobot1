#include "vex.h"
#include "gg_utils.h"

//Drivetrain Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

void test_go_to_center_goal(){
  //this is current drive position, so place robot at -24,-24 with a heading of 0
  chassis.set_coordinates(-24,-24,0);
  go_to_pos(center_goal_point.x, center_goal_point.y, 0);
}

//all start at same position and heading
void test_go_to_blue_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(blue_goal_point.x, blue_goal_point.y, 0);
}

void test_go_to_red_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(red_goal_point.x, red_goal_point.y, 0);
}

void test_go_to_neutral_blue_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(neutral_blue_goal_point.x, neutral_blue_goal_point.y, 0);
}

void test_go_to_neutral_red_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(neutral_red_goal_point.x, neutral_red_goal_point.y, 0);
}

void square_test() {
    for (int i = 0; i < 4; i++) {
        chassis.drive_distance(10);
        chassis.turn_to_angle(90*(i+1)); //repeats 4 times to make square
    }
}

void turn_test(){
    //one circle clockwise (4 x 90 degrees)
    for (int i = 1; i <= 4; i++) {
        chassis.turn_to_angle(i * 90);
        wait(0.1, sec);
    }
    //pause between directions
    wait(0.1, sec);
    //one circle counter-clockwise
    for (int i = 3; i >= 0; i--) {
        chassis.turn_to_angle(i * 90);
        wait(0.1, sec);
    }
}

//Intake and Claw Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

void intake_and_score_test(){
  intake_spin(true,100);
  wait(5,sec); //pick up pin and cup
  cascade_to_height(10);
  cascade_stop();
  claw_arm_up();
  claw_out(); //scored

}

//Matchload Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

void matchload_test(){
  //place robot in front of matchloader ~2 in gap
  intake_in();
  chassis.drive_distance(4); //drive into the matchloader. the intake shd lift up
  chassis.drive_distance(-8); //back away to make pin flat
  chassis.drive_distance(7); //pick up pin
}