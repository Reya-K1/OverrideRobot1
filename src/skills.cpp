#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

void step_1(){
  chassis.drive_distance(-54);
  chassis.turn_to_angle(90);
  chassis.drive_distance(60);
  chassis.turn_to_angle(360);
  unloader_down();
  chassis.drive_distance(15);
  //now in front of the loader
  wait(3,sec);
  chassis.drive_distance(-15);
  unloader_up();
  chassis.turn_to_angle(270);
  chassis.drive_distance(120);
  chassis.turn_to_angle(30); 
  unloader_down();
  chassis.drive_distance(10);
  //now in front of the loader
  wait(5,sec);
  chassis.drive_distance(-20);
  unloader_up();
  chassis.turn_to_angle(90);
  chassis.drive_distance(-72);
  chassis.turn_to_angle(180);
  unloader_down();
  chassis.drive_distance(24);
  wait(5,sec);
  //done unloading both
}

void step_2(){
  //turn off color sorting task here
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-20);
  unloader_up();
  chassis.turn_to_angle(45);
  chassis.drive_distance(40);
  //in front of middle goal
  score_in_middle();
  wait(5,seconds);
  intake_stop();
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-20);
  chassis.turn_to_angle(90);
  chassis.drive_distance(40);
  chassis.turn_to_angle(30);
  chassis.drive_distance(72);
  chassis.turn_to_angle(180);
  chassis.drive_distance(5);
  //in front of high goal
  score_in_high();
  wait(3,seconds);
  intake_stop();
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-10);
  chassis.turn_to_angle(0);
  unloader_down();
  chassis.drive_distance(25);
}

void step_3(){
  //start color sorting task here
  wait(5,sec);
  chassis.drive_distance(-10);
  unloader_up();
  chassis.turn_to_angle(45);
  chassis.drive_distance(-60);
  chassis.turn_to_angle(135);
  chassis.drive_distance(8);
  //in front of middle goal, stop color sorting task here
  score_in_middle();
  wait(5,seconds);
  chassis.drive_distance(-60);
  chassis.turn_to_angle(0);
  unloader_down();
  chassis.drive_distance(10);
  //start color sorting task here
  wait(5,sec);
  chassis.drive_distance(-10);
  unloader_up();
  chassis.turn_to_angle(180);
  chassis.drive_distance(30);
  //stop color sorting task here
  score_in_high();
  wait(3,seconds);
  chassis.drive_distance(-30);
  chassis.turn_to_angle(200);
  chassis.drive_distance(30);
  chassis.turn_to_angle(160);
  chassis.drive_distance(60);
  chassis.turn_to_angle(270);
  chassis.drive_distance(-30);
}
