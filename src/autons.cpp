#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//--------------------------------------------------------------------------------------------------
//Scoring functions:
//--------------------------------------------------------------------------------------------------

void default_constants(){
  // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(10, 1.5, 2, 10, 0);
  chassis.set_heading_constants(6, .4, 0.03, 1, 0);
  chassis.set_turn_constants(12, .4, .03, 3.95, 15);
  chassis.set_swing_constants(12, .3, .001, 2, 15);

  // Each exit condition set is in the form of (settle_error, settle_time, timeout).
  chassis.set_drive_exit_conditions(1.5, 300, 5000);
  chassis.set_turn_exit_conditions(1, 300, 3000);
  chassis.set_swing_exit_conditions(1, 300, 3000);
}

//Sets constants to be more effective for odom movements.
void odom_constants(){
  default_constants();
  chassis.heading_max_voltage = 10;
  chassis.drive_max_voltage = 8;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .5;
  chassis.drive_min_voltage = 0;
}

//Prints gps coordinates and odom coordinates to compare them
void kalman_test(){
  while(1){
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5,20, "Odom x: %f", chassis.get_X_position());
    Brain.Screen.printAt(5,40, "Odom y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5,60, "Odom Heading: %f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5,80, "GPS x: %f", GPSSensor.xPosition(inches));
    Brain.Screen.printAt(5,100, "GPS y: %f", GPSSensor.yPosition(inches));
    Brain.Screen.printAt(5,120, "GPS Heading: %f", GPSSensor.heading());
    task::sleep(20);
  }
}

void intake_block_in(){
  RollerBackTop.setVelocity(100,percent);
  RollerFrontBottom.spin(forward);
  RollerBackTop.spin(forward);
  FlexWheelAdjuster.spin(reverse);
}

void intake_block_in(int color){
  //1 = blue, 0 = red
  if(color == 1){
    if ((VisionSensor.isNearObject() && VisionSensor.hue() > 200 && VisionSensor.hue() < 240)){
      RollerBackTop.setVelocity(100,percent);
      RollerFrontBottom.spin(forward);
      RollerBackTop.spin(forward);
      FlexWheelAdjuster.spin(reverse);
      wait(1,seconds);
    }
    else if ((VisionSensor.isNearObject() && VisionSensor.hue() > 350 && VisionSensor.hue() < 20)){
      eject_block();
    }
    else{
      RollerBackTop.setVelocity(20,percent);
      RollerBackTop.spin(reverse);
      FlexWheelAdjuster.spin(forward);
      RollerFrontTop.spin(forward);
      RollerFrontBottom.spin(forward);
    }

  }
  if(color == 0){
    if ((VisionSensor.isNearObject() && VisionSensor.hue() > 350 && VisionSensor.hue() < 20)){
      RollerBackTop.setVelocity(100,percent);
      RollerFrontBottom.spin(forward);
      RollerBackTop.spin(forward);
      FlexWheelAdjuster.spin(reverse);
      wait(1,seconds);
    }
    else if ((VisionSensor.isNearObject() && VisionSensor.hue() >200 && VisionSensor.hue() < 240)){
      eject_block();
    }
    else{
      RollerBackTop.setVelocity(20,percent);
      RollerBackTop.spin(reverse);
      FlexWheelAdjuster.spin(forward);
      RollerFrontTop.spin(reverse);
      RollerFrontBottom.spin(forward);
    }
  }
}

//--------------------------------------------------------------------------------------------------
//Task functions:
//--------------------------------------------------------------------------------------------------

int color_sort_red(){
while(true){
  intake_block_in(0);
  wait(10,msec);
}
return 0;
}

int color_sort_blue(){
while(true){
  intake_block_in(1);
  wait(10,msec);
}
return 1;
}

//--------------------------------------------------------------------------------------------------
//Scoring functions:
//--------------------------------------------------------------------------------------------------

void score_in_middle(){
  RollerFrontTop.spin(reverse);
  RollerFrontBottom.spin(forward);
  RollerBackTop.spin(reverse);
  FlexWheelAdjuster.spin(forward);
}

void score_in_low(){
  RollerFrontBottom.spin(reverse);
  RollerBackTop.spin(reverse);
  RollerFrontTop.spin(reverse);
  FlexWheelAdjuster.spin(forward);
}

void score_in_high(){
  RollerBackTop.spin(reverse);
  RollerFrontBottom.spin(forward);
  RollerFrontTop.spin(forward,100,percent);
  FlexWheelAdjuster.spin(forward);
} 

void intake_stop(){
  RollerBackTop.stop();
  RollerFrontBottom.stop();
  RollerFrontTop.stop();
  FlexWheelAdjuster.stop();
}

void eject_block(){
  RollerBackTop.setVelocity(50,percent);
  RollerBackTop.spin(forward);
  RollerFrontTop.spin(forward);
  RollerFrontBottom.spin(forward);
}

//Go to location functions 
void park_in_red(){

}

void park_in_blue(){

}

void go_to_BL_loader(){
  
}

void go_to_RR_loader(){
  
}

void go_to_RL_loader(){
  
}

void go_to_BR_loader(){
 
  
}

void go_to_BR_high_goal(){


}

void go_to_BL_high_goal(){
  
}

void go_to_RR_high_goal(){
  
}

void go_to_RL_high_goal(){
  
}
void go_to_red_mid_goal(){
  odom_constants();
//chassis.set_coordinates(chassis.get_X_position(), chassis.get_Y_position(), chassis.get_absolute_heading());
  // chassis.turn_to_point(24, 24);
  chassis.drive_to_point(-18,-24);
  chassis.turn_to_angle(45);
  chassis.drive_distance(14); 
}

void go_to_blue_mid_goal(){
  odom_constants();
//chassis.set_coordinates(chassis.get_X_position(), chassis.get_Y_position(), chassis.get_absolute_heading());
  chassis.drive_to_point(18,24);
  chassis.turn_to_angle(225);
  chassis.drive_distance(14);
}

void go_to_red_low_goal(){
  odom_constants();
//chassis.set_coordinates(chassis.get_X_position(), chassis.get_Y_position(), chassis.get_absolute_heading());
  chassis.drive_to_point(-24, 24);//values to tune for kalman
  chassis.turn_to_angle(135); //+180 GPS Heading
  chassis.drive_distance(12); //tested one
}
void go_to_blue_low_goal(){
  odom_constants();
// chassis.set_coordinates(chassis.get_X_position(), chassis.get_Y_position(), chassis.get_absolute_heading());
  chassis.drive_to_point(24,-24);//values to tune for kalman
  chassis.turn_to_angle(315);//+180 GPS Heading
  chassis.drive_distance(12); //tested
}

void unloader_down(){
  UnloadPiston.set(true);
}

void unloader_up(){
  UnloadPiston.set(false);
}

void step_1(){
  chassis.drive_distance(-24);
  chassis.turn_to_angle(90);
  chassis.drive_distance(60);
  chassis.turn_to_angle(180);
  chassis.drive_distance(60);
  chassis.turn_to_angle(195);
  chassis.drive_distance(30);
  chassis.turn_to_angle(180);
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
  scoreInMiddle();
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
  scoreInHigh();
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
  scoreInMiddle();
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
  scoreInHigh();
  wait(3,seconds);
  chassis.drive_distance(-30);
  chassis.turn_to_angle(200);
  chassis.drive_distance(30);
  chassis.turn_to_angle(160);
  chassis.drive_distance(60);
  chassis.turn_to_angle(270);
  chassis.drive_distance(-30);
}