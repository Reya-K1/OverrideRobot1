#include "vex.h"

//Sets constants to be more effective for odom movements.
void odom_constants(){
  default_constants();
  chassis.heading_max_voltage = 10;
  chassis.drive_max_voltage = 8;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .5;
  chassis.drive_min_voltage = 0;
}

void turn_to_angle_pid(float angle){
  //if angle > 
  if(abs(angle - chassis.get_absolute_heading()) > 90 && abs(angle - chassis.get_absolute_heading()) <= 180){
    chassis.turn_to_angle(angle,9,1,300,3000,.38, .03, 3, 15);
  }
  else{
    intake_block_in();
    chassis.turn_to_angle(angle,10,1,250,2500, 0.35, 0.03, 3, 12.5);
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

int color_sort_red_mid(){
while(true){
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
  wait(10,msec);
  Brain.Screen.clearScreen();
}
return 0;
}

int color_sort_blue_mid(){
while(true){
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
  wait(10,msec);
}
return 1;
}

int color_sort_red_high(){
while(true){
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
      RollerFrontTop.spin(forward);
      RollerFrontBottom.spin(forward);
    }
  wait(10,msec);
  Brain.Screen.clearScreen();
}
return 0;
}

int color_sort_blue_high(){
while(true){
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
      RollerFrontTop.spin(forward);
      RollerFrontBottom.spin(forward);
  }
  wait(10,msec);
}
return 1;
}

  void grab_from_stack(int color) {
    vex:: task color_sort_task = task(color_sort_red);
  // chassis.drive_distance(48,chassis.get_absolute_heading(),5,5);
  //  color_sort_task.stop();
    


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

void start_color_sort_red(){
  vex::task colorSort = vex::task(color_sort_red);
}

void start_color_sort_blue(){
  vex::task colorSort = vex::task(color_sort_blue);
}

//--------------------------------------------------------------------------------------------------
//utility functions:
//--------------------------------------------------------------------------------------------------

/**
 * Unload a block from a loader and move away from it.
 * This function assumes that the robot is currently in front of the loader 10 inches away.
 * It first lowers the unloader, then drives forward to the distance of the block,
 * then turns to face the loader, intakes the block, waits for 5 seconds, and finally
 * drives backwards to get away from the loader and raises the unloader.
 */
void unload_from_loader() {
  unloader_down();
  intake_block_in();
  //drive into the loader
  //chassis.drive_distance(10,chassis.get_absolute_heading(),4,4,chassis.drive_settle_error,chassis.drive_settle_time,2);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6,chassis.drive_settle_error, chassis.drive_settle_time, 1000);
   //reduce delay timer to 0 to move on  //now in front of the loader
  //shake the blocks so that they all get intaked
  for (int i = 0; i < 3; i++) {
    chassis.drive_distance(-2, chassis.get_absolute_heading(), 50);
    chassis.drive_distance(2, chassis.get_absolute_heading(), 50);
    wait(0.75, seconds);
  }
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}
void score_on_long_goal(){
}
void score_on_central_top_goal(){
}
void score_on_central_bottom_goal(){
}
