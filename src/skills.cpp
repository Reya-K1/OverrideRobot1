#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//Come out of park zone, unload first loader and knock stack into bullseye
void step_1() {
  float startAngle = 270;
  chassis.set_heading(startAngle);
  chassis.drive_distance(-30); //out of park
  chassis.turn_to_angle(startAngle);
  chassis.set_coordinates(-36,0,chassis.get_absolute_heading());
  set_robot_dist_pos();
  chassis.drive_distance(8);
  chassis.turn_to_angle(startAngle-90);
  chassis.drive_distance(35);
  score_in_low(); //knock blocks away
  chassis.drive_distance(8,chassis.get_absolute_heading(), 6,6);
  chassis.drive_distance(-10);
  set_robot_dist_pos();
  go_to_RR_loader();   //in front of the first loader
  //vex::task colorSort1 = vex::task(color_sort_red_high);
  intake_block_in();
  unload_from_loader();
  wait(0.5,seconds);
  chassis.drive_distance(6);
  //finished unloading from first loader
  set_robot_dist_pos_loader();
  chassis.drive_distance(-10);
  chassis.turn_to_angle(startAngle+90);
  chassis.drive_distance(82, chassis.get_absolute_heading(), 9, 9);
  wait(0.1,sec);
  intake_stop();
  chassis.drive_distance(17);
  chassis.drive_distance(-17);
  set_robot_dist_pos();
  go_to_RL_loader(); //in front of the second loader
  intake_block_in();
  unload_from_loader(); //finished unloading from second loader
  wait(0.5,seconds);
  chassis.drive_distance(6);
  intake_stop();
  wait(0.1,seconds);
  chassis.turn_to_angle(270);
  wait(0.1,seconds);
  set_robot_dist_pos_loader(); //shd be at (-48, 48)
  wait(0.1,seconds);
}

void step_2() {
  float startAngle = 270; //same as step 1
  go_to_mid_goal_stack();
  wait(0.5, seconds);
  vex::task colorsorts2 = vex::task(color_sort_blue_high);
  chassis.drive_distance(12);
  colorsorts2.stop();
  wait(1, sec);
  intake_stop();
  //score_in_middle_slow();
  chassis.drive_distance(10, 135);
  score_in_middle();
  wait(3, sec);
  intake_stop();
  chassis.drive_distance(-15);
  chassis.turn_to_angle(90);
  colorsorts2.resume(); //will pick blocks on way to low goal
  chassis.drive_distance(52);
  chassis.turn_to_angle(90);
  set_robot_dist_pos_goal(); //gets new distance after scoring on middle
  go_to_blue_low_goal(); //edit values based on field
  colorsorts2.stop();
  intake_stop();
  score_in_low();
  wait(1, sec);
  chassis.drive_distance(-18);
  score_in_low(); //bullseye if extra blocks
  chassis.drive_distance(-2);
  manual_park();
}

void go_to_mid_goal_stack(){
  go_to_pos(-30, 32, 135); //(32,32) would have been symmetric, but we r landing little right instead of center. 30 make it line with the goal
}

void manual_park(){
  chassis.turn_to_angle(180);
  chassis.drive_distance(28); //was 30 bc (24,24) for the low goal x-value was changed + middle goal changed.
  chassis.turn_to_angle(270);
  chassis.drive_with_voltage(-12,-12);
}