#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//Come out of park zone, unload first loader and knock stack into bullseye
void step_1() {
  float startAngle = 270;
  chassis.set_heading(startAngle);
  chassis.drive_distance(-22);
  chassis.turn_to_angle(startAngle);
  chassis.set_coordinates(-44,0,startAngle);
  set_robot_dist_pos();
  wait(0.1,seconds);
  chassis.turn_to_angle(startAngle-90);
  chassis.drive_distance(35);
  chassis.drive_distance(8,chassis.get_absolute_heading(), 6,6);
  chassis.drive_distance(-3);
  go_to_RR_loader();
  //vex::task colorSort1 = vex::task(color_sort_red_high);
  intake_block_in();
  unload_from_loader();
  //in front of the first loader
  //wait(3, sec);
  //finished unloading from first loader
  chassis.drive_distance(-6);
  unloader_up();
  chassis.turn_to_angle(startAngle+135);
  chassis.drive_distance(10);
  chassis.drive_distance(10,chassis.get_absolute_heading(),5,6);
  chassis.drive_distance(-25);
  chassis.turn_to_angle(startAngle+90);
  set_robot_dist_pos();
  wait(0.1,sec);
  // chassis.set_coordinates(72-FrontDistance.objectDistance(inches), 72-LeftDistance.objectDistance(inches), 270);
  //wait(0.1, seconds);
  chassis.drive_distance(80);
  go_to_RL_loader();
  unload_from_loader();
  //colorSort1.stop();
  //in front of the second loader
  //wait(3, sec);
    //finished unloading from second loader
}

void step_2() {
  float startAngle = 270; //same as step 1
  chassis.drive_distance(-10);
  unloader_up();
  chassis.turn_to_angle(startAngle + 90);
  // chassis.set_coordinates(72-FrontDistance.objectDistance(inches), -72+LeftDistance.objectDistance(inches), 270);
  //wait(0.1, seconds);
  chassis.drive_distance(12);
  chassis.turn_to_angle(startAngle -180);
  chassis.drive_distance(84);
  wait(40,sec);
  chassis.turn_to_angle(startAngle);
  chassis.drive_distance(12);
  chassis.turn_to_angle(90);
  chassis.drive_distance(10);
  // unload_from_loader();
  // in front of the third loader
  // wait(3, sec);
  // done unloading third loader
  // chassis.drive_distance(-18);
  // unloader_up();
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
  chassis.turn_to_angle(0);
  chassis.drive_distance(-30);
}







//FIRST SKILLS PATH
// void step_1(){
//   chassis.drive_distance(-54);
//   chassis.turn_to_angle(90);
//   chassis.drive_distance(60);
//   chassis.turn_to_angle(360);
//   unloader_down();
//   chassis.drive_distance(15);
//   //now in front of the loader
//   wait(3,sec);
//   chassis.drive_distance(-15);
//   unloader_up();
//   chassis.turn_to_angle(270);
//   chassis.drive_distance(120);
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
// }

// void step_2(){
//   //turn off color sorting task here
//   FlexWheelAdjuster.spin(forward);
//   chassis.drive_distance(-20);
//   unloader_up();
//   chassis.turn_to_angle(45);
//   chassis.drive_distance(40);
//   //in front of middle goal
//   score_in_middle();
//   wait(5,seconds);
//   intake_stop();
//   FlexWheelAdjuster.spin(forward);
//   chassis.drive_distance(-20);
//   chassis.turn_to_angle(90);
//   chassis.drive_distance(40);
//   chassis.turn_to_angle(30);
//   chassis.drive_distance(72);
//   chassis.turn_to_angle(180);
//   chassis.drive_distance(5);
//   //in front of high goal
//   score_in_high();
//   wait(3,seconds);
//   intake_stop();
//   FlexWheelAdjuster.spin(forward);
//   chassis.drive_distance(-10);
//   chassis.turn_to_angle(0);
//   unloader_down();
//   chassis.drive_distance(25);
// }

// void step_3(){
//   //start color sorting task here
//   wait(5,sec);
//   chassis.drive_distance(-10);
//   unloader_up();
//   chassis.turn_to_angle(45);
//   chassis.drive_distance(-60);
//   chassis.turn_to_angle(135);
//   chassis.drive_distance(8);
//   //in front of middle goal, stop color sorting task here
//   score_in_middle();
//   wait(5,seconds);
//   chassis.drive_distance(-60);
//   chassis.turn_to_angle(0);
//   unloader_down();
//   chassis.drive_distance(10);
//   //start color sorting task here
//   wait(5,sec);
//   chassis.drive_distance(-10);
//   unloader_up();
//   chassis.turn_to_angle(180);
//   chassis.drive_distance(30);
//   //stop color sorting task here
//   score_in_high();
//   wait(3,seconds);
//   chassis.drive_distance(-30);
//   chassis.turn_to_angle(200);
//   chassis.drive_distance(30);
//   chassis.turn_to_angle(160);
//   chassis.drive_distance(60);
//   chassis.turn_to_angle(270);
//   chassis.drive_distance(-30);
// }
