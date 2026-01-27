#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//Come out of park zone, unload first loader and knock stack into bullseye
void step_1() {
  float startAngle = 270;
  chassis.set_heading(startAngle);
  chassis.drive_distance(-25); //out of park
  chassis.turn_to_angle(startAngle);
  chassis.set_coordinates(-41,0,chassis.get_absolute_heading());
  set_robot_dist_pos(75,3,3);
  chassis.drive_distance(3);
  chassis.turn_to_angle(180);
  chassis.drive_distance(35);
  score_in_low(); //knock blocks away
  chassis.drive_distance(6,chassis.get_absolute_heading(), 6,6);
  chassis.drive_distance(-6);
  set_robot_dist_pos(50,3,3);\
  go_to_RR_loader(); //in front of the first loader
  vex::task colorsorts1 = vex::task(color_sort_blue_high);
  color_sorter_piston_down();
  unload_from_loader();
  chassis.drive_distance(5);
  //finished unloading from first loader
  colorsorts1.stop();
  color_sorter_piston_up(); //color sort done
  chassis.set_coordinates(-47,-48,chassis.get_absolute_heading());
  set_robot_dist_pos(50,6,3);
  chassis.drive_distance(-10);
  chassis.turn_to_angle(startAngle+90);
  chassis.drive_distance(82, chassis.get_absolute_heading(), 9, 9);
  wait(0.1,sec);
  intake_stop();
  chassis.drive_distance(17);  //knock blocks away
  chassis.drive_distance(-14);
  set_robot_dist_pos(50,3,3);
  vex::task colorsorts2 = vex::task(color_sort_blue_high);
  color_sorter_piston_down();
  unloader_down();//down earlier bc of short distance to loader
  go_to_RL_loader(); //in front of the second loader
  unload_from_loader(); //finished unloading from second loader
  colorsorts2.stop();
  color_sorter_piston_up(); //color sort done
  chassis.drive_distance(5);
  intake_stop();
  chassis.turn_to_angle(270);
  wait(0.1,seconds);
  chassis.set_coordinates(-47,48,chassis.get_absolute_heading());
  set_robot_dist_pos(50,6,3);
  wait(0.1,seconds);
}

void step_2() {
  float startAngle = 270; //same as step 1
  go_to_mid_goal_stack();
  color_sorter_piston_up();
  wait(0.1, seconds);
  //vex::task colorsorts2 = vex::task(color_sort_blue_high); //jamming so removing for now
  chassis.drive_distance(12);
  //colorsorts2.stop();
  //wait(1, sec);
  intake_stop();
  score_in_middle(10);
  chassis.drive_distance(14, 135);
  score_in_middle(100);
  wait(5.5, sec);
  intake_stop();
  chassis.drive_distance(-19);
  chassis.turn_to_angle(90);
  intake_block_in();
  //colorsorts2.resume(); //will pick blocks on way to low goal
  chassis.drive_distance(60);
  chassis.turn_to_angle(90);
  set_robot_dist_pos(50,4,3); //gets new distance after scoring on middle
  chassis.drive_distance(-2);
  chassis.turn_to_angle(225);
  go_to_blue_low_goal(); //edit values based on field
  chassis.drive_distance(5);
  //colorsorts2.stop();
  intake_stop();
  score_in_low();
  wait(5, sec);
  chassis.drive_distance(-22.5);
  chassis.turn_to_angle(180);
  chassis.drive_distance(28.5);
  chassis.turn_to_angle(270);
  chassis.drive_with_voltage(-12,-12);
}

void go_to_mid_goal_stack(){
  go_to_pos(-30, 32, 135); //(32,32) would have been symmetric, but we r landing little right instead of center. 30 makes it line w/ the goal
}