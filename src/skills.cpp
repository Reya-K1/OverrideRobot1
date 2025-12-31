#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//Come out of park zone, unload first loader and knock stack into bullseye
void step_1() {
  float startAngle = 270;
  chassis.set_heading(startAngle);
  chassis.drive_distance(-22); //out of park
  chassis.turn_to_angle(startAngle);
  chassis.set_coordinates(-44,0,startAngle);
  set_robot_dist_pos();
  wait(0.1,seconds);
  chassis.turn_to_angle(startAngle-90);
  chassis.drive_distance(38);
  chassis.drive_distance(-3);
  score_in_low(); //knock blocks away
  chassis.drive_distance(8,chassis.get_absolute_heading(), 6,6);
  chassis.drive_distance(-3);
  go_to_RR_loader();   //in front of the first loader
  //vex::task colorSort1 = vex::task(color_sort_red_high);
  intake_block_in();
  unload_from_loader();
  //finished unloading from first loader
  chassis.drive_distance(-4);
  unloader_up();
  chassis.turn_to_angle(startAngle+90);
  // chassis.set_coordinates(72-FrontDistance.objectDistance(inches), 72-LeftDistance.objectDistance(inches), 270);
  //wait(0.1, seconds);
  chassis.drive_distance(82, chassis.get_absolute_heading(), 9, 9);
  score_in_low(); //knock off single block stack
  //set_robot_dist_pos();
  wait(0.1,sec);
  chassis.drive_distance(20);
  chassis.drive_distance(-5);
  go_to_RL_loader(); //in front of the second loader
  unload_from_loader(); //finished unloading from second loader
  chassis.drive_distance(-2);
  set_robot_dist_pos();
  go_to_pos(-48,48,270);
}

void step_2() {
  chassis.set_coordinates(-48,48,270);
  float startAngle = 270; //same as step 1
  unloader_up();
  vex::task colorsorts2 = vex::task(color_sort_blue_high);
  go_to_red_mid_goal();
  colorsorts2.stop();
  intake_stop();
  score_in_middle();
  wait(4, sec);
  intake_stop();
  chassis.drive_distance(-10);
  chassis.turn_to_angle(90);
  colorsorts2.resume();
  chassis.drive_distance(50);
  set_robot_dist_pos(); //gets new distance
  chassis.drive_distance(-10);
  go_to_blue_low_goal();
  colorsorts2.stop();
  intake_stop();
  score_in_low();
  wait(5, sec);
  chassis.drive_distance(-20);
  score_in_low(); //bullseye
  park_in_blue();
  // chassis.set_coordinates(72-FrontDistance.objectDistance(inches), -72+LeftDistance.objectDistance(inches), 270);
  //wait(0.1, seconds);
}

void step_3() {
  chassis.turn_to_angle(-45);
  chassis.drive_distance(60);
  //in front of the low goal
  score_in_low();
  wait(3, sec);
  chassis.drive_distance(-15);
  chassis.turn_to_angle(270);
  chassis.drive_distance(75);
  chassis.turn_to_angle(0);
  chassis.drive_distance(5);
  score_in_high;
  //scores in high goal
  wait (1, sec);
  chassis.drive_distance(-10);
  chassis.turn_to_angle(90);
  chassis.drive_distance(48);
//   chassis.turn_to_angle(30); 
//   unloader_down();
//   chassis.drive_distance(10);
//   //now in front of the loader
//   wait(5,sec);
//   chassis.drive_distance(-20);
//   unloader_up();
//   chassis.turn_to_angle(90);
//   chassis.drive_distance(-72);
//   chassis.turn_to_angle(180);
//   unloader_down();
//   chassis.drive_distance(24);
//   wait(5,sec);
//   //done unloading both
}
