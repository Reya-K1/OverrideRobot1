#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//--------------------------------------------------------------------------------------------------
//Drive and turn functions:
//--------------------------------------------------------------------------------------------------

void turn_to_angle_pid(float angle){
  //if turning more than 90 degrees, turn slower and more precise
  if(abs(angle - chassis.get_absolute_heading()) > 90 && angle <= 180){
    chassis.turn_to_angle(angle,9,1,300,3000,.38, .03, 3.3, 15); 
    //4th value is kp, 5th value ki, 6th value kd
  }
  //from 0-90 degrees, turn faster and less precise
  else{
    chassis.turn_to_angle(angle,11,0.8,270,2500,.37, .03, 3.4, 15);
  }
}

//--------------------------------------------------------------------------------------------------
//Scoring functions:
//--------------------------------------------------------------------------------------------------

void default_constants(){
  // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
  chassis.set_drive_constants(10, 1.5, 0, 10, 0);
  chassis.set_heading_constants(6, .4, 0.002, 1, 0);
  chassis.set_turn_constants(12, .38, .03, 3.2, 15);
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

void intake_block_in(int color){ //if vision sensor is near an object and is blue object
  //1 = blue, 0 = red
  if(color == 1){
    if ((VisionSensor.isNearObject() && VisionSensor.hue() > 200 && VisionSensor.hue() < 240)){
      RollerBackTop.setVelocity(100,percent);
      RollerFrontBottom.spin(forward);
      RollerBackTop.spin(forward);
      FlexWheelAdjuster.spin(reverse);
      wait(1,seconds);
      RollerFrontBottom.stop(coast);
      RollerBackTop.stop(coast);
      FlexWheelAdjuster.stop(coast);
    }
    else{ //if a blue object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      FlexWheelAdjuster.spin(forward);
      RollerFrontTop.spin(reverse);
      RollerFrontBottom.spin(forward);
    }
  }

  if(color == 0){ //if vision sensor is near an object and is red object
    if ((VisionSensor.isNearObject() && (VisionSensor.hue() > 350 || VisionSensor.hue() < 20))){
      //intake into basket for 1 sec, then stop
      RollerBackTop.setVelocity(100,percent);
      RollerFrontBottom.spin(forward);
      RollerBackTop.spin(forward);
      FlexWheelAdjuster.spin(reverse);
      wait(1,seconds);
      RollerFrontBottom.stop(coast);
      RollerBackTop.stop(coast);
      FlexWheelAdjuster.stop(coast);
    }
    else{ //if a red object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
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
  wait(100,msec);
  Brain.Screen.clearScreen();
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
  RollerBackTop.spin(reverse);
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
  chassis.drive_to_point(-18,-24);
  chassis.turn_to_angle(45);
  chassis.drive_distance(14); 
}

void go_to_blue_mid_goal(){
  odom_constants();
  chassis.drive_to_point(18,24);
  chassis.turn_to_angle(225);
  chassis.drive_distance(14);
}

void go_to_red_low_goal(){
  odom_constants();
  chassis.drive_to_point(-24, 24);
  chassis.turn_to_angle(135);
  chassis.drive_distance(12); 
}
void go_to_blue_low_goal(){
  odom_constants();
  chassis.drive_to_point(24,-24);
  chassis.turn_to_angle(315);
  chassis.drive_distance(12); 
}

void unloader_down(){
  UnloadPiston.set(true);
}

void unloader_up(){
  UnloadPiston.set(false);
}

//--------------------------------------------------------------------------------------------------
//utility functions:
//--------------------------------------------------------------------------------------------------

/**
 * Unload a block from a loader and move away from it.
 * This function assumes that the robot is currently in front of the loader  1 tile away.
 * It first lowers the unloader, then drives forward to the distance of the block,
 * then turns to face the loader, intakes the block, waits for 5 seconds, and finally
 * drives backwards to get away from the loader and raises the unloader.
 */
void unload_from_loader() {
  unloader_down();
  intake_block_in();
  chassis.drive_distance(16);
  chassis.drive_distance(6,chassis.get_absolute_heading(),6,6); //reduce delay timer to 0 to move on  //now in front of the loader
  wait(5,sec);
  chassis.drive_distance(-15);
  unloader_up();
}
void score_on_long_goal(){
}
void score_on_central_top_goal(){
}
void score_on_central_bottom_goal(){
}

//function for accuracy checking

void move_in_square(){
  chassis.drive_distance(48);
  chassis.turn_to_angle(90);
  chassis.drive_distance(48);
  chassis.turn_to_angle(180);
  chassis.drive_distance(48);
  chassis.turn_to_angle(270);
  chassis.drive_distance(48);
  chassis.turn_to_angle(0);
}

//--------------------------------------------------------------------------------------------------
//Skills functions:
//--------------------------------------------------------------------------------------------------

void step_1(){
  chassis.drive_distance(-25);
  chassis.turn_to_angle(90);
  chassis.drive_distance(60);
  chassis.turn_to_angle(180);
  chassis.drive_distance(76);
  chassis.turn_to_angle(270);
  chassis.drive_distance(14);
  chassis.turn_to_angle(180);
  unloader_down();
  chassis.drive_distance(16);
  chassis.drive_distance(8,chassis.get_absolute_heading(),5,5);
  intake_block_in();
  //now in front of the loader
  wait(5,sec);
  chassis.drive_distance(-15);
  unloader_up();
  chassis.turn_to_angle(270);
  chassis.drive_distance(96);
  chassis.turn_to_angle(180); 
  unloader_down();
  chassis.drive_distance(16);
  chassis.drive_distance(11.5,chassis.get_absolute_heading(),5,5);
  //now in front of the loader
  wait(5,sec); }

void step_2(){
  //turn off color sorting task here
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-15);
  unloader_up();
  chassis.turn_to_angle(45);
  chassis.drive_distance(45);
  //in front of middle goal
  score_in_middle();
  wait(5,seconds);
  intake_stop();
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-20);
  chassis.turn_to_angle(90);
  chassis.drive_distance(50);
  chassis.turn_to_angle(0);
  chassis.drive_distance(72);
  chassis.turn_to_angle(90);
  chassis.drive_distance(28);
  chassis.turn_to_angle(180);
  chassis.drive_distance(17);
  //in front of high goal
  score_in_high();
  wait(3,seconds);
  intake_stop();
  FlexWheelAdjuster.spin(forward);
  chassis.drive_distance(-10);
  chassis.turn_to_angle(0);
  unloader_down();
  chassis.drive_distance(12);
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

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------

void isolation(int color){
  //start with wheel touching corner of parking zone

  grab_from_stack(color);
  
  // TODO: Add code to go to loader 1

}

  void grab_from_stack(int color) {
    vex:: task color_sort_task = task(color_sort_red);
  // chassis.drive_distance(48,chassis.get_absolute_heading(),5,5);
  //  color_sort_task.stop();
    


  }
  void auton_1(){
    //start at corner right side
    intake_block_in();
    chassis.drive_distance(50);
    chassis.drive_distance(-15);
    chassis.turn_to_angle(-90);
    chassis.drive_distance(4,chassis.get_absolute_heading(),5,5);
    unload_from_loader();
    wait(4,sec);
    chassis.drive_distance(-10);
    chassis.turn_to_angle(180);
    score_in_high();
  }
