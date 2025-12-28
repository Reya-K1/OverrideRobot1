#include "vex.h"
const float MAP_LOADER_Y_ABS = 48;
const float MAP_HG_Y_ABS = 48;
const float MAP_LOADER_x_ABS = 43;
const float MAP_HG_X_ABS = 36;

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
    if ((LowOpticalSensor.isNearObject() && LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240)){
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
    if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 350 || LowOpticalSensor.hue() < 20))){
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
   if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 350 || LowOpticalSensor.hue() < 20))){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,50,percent);
    }
    else{ //if a red object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(reverse,1,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,100,percent);
    }
  wait(1,msec);
  Brain.Screen.clearScreen();
}
return 0;
}

int color_sort_blue_mid(){
while(true){
  if ((LowOpticalSensor.isNearObject() && LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240)){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,50,percent);
    }
  else{ //if a blue object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(reverse,1,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,100,percent);
  }
  wait(1,msec);
}
return 1;
}

int color_sort_red_high(){
while(true){
   if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 350 || LowOpticalSensor.hue() < 20))){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,50,percent);

    }
    else{ //if a red object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(reverse,1,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,100,percent);
    }
  wait(1,msec);
  Brain.Screen.clearScreen();
}
return 0;
}

int color_sort_blue_high(){
while(true){
   if ((LowOpticalSensor.isNearObject() && LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240)){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,50,percent);
    }
  else{ //if a blue object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(reverse,1,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,100,percent);
  }
  wait(1,msec);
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
void go_to_pos(float x, float y, float heading){
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}

void park_in_red(){
  odom_constants();
  go_to_pos(-40,0,90);
  chassis.drive_distance(-30);
}

void park_in_blue(){
  odom_constants();
  go_to_pos(40,0,90);
  chassis.drive_distance(-30);
}

//subtract 1 from abs val because loaders are closer to the center than they should be
void go_to_BL_loader(){
  odom_constants();
  go_to_pos(MAP_LOADER_x_ABS,-(MAP_LOADER_Y_ABS-1),90);
}

void go_to_RR_loader(){
  odom_constants();
  go_to_pos(-MAP_LOADER_x_ABS,-(MAP_LOADER_Y_ABS-0.5),270);
}

void go_to_RL_loader(){
  odom_constants();
  go_to_pos(-MAP_LOADER_x_ABS, MAP_LOADER_Y_ABS-0.5,270);
}

void go_to_BR_loader(){
  odom_constants();
  go_to_pos(MAP_LOADER_x_ABS,MAP_LOADER_Y_ABS-1,90);
}

void go_to_BR_high_goal(){
  odom_constants();
  go_to_pos(MAP_HG_X_ABS,MAP_HG_Y_ABS,270);
  chassis.drive_distance(2);
}

void go_to_BL_high_goal(){
  odom_constants();
  go_to_pos(MAP_HG_X_ABS,-MAP_HG_Y_ABS,270);
  chassis.drive_distance(2);
}

void go_to_RR_high_goal(){
  odom_constants();
  go_to_pos(-MAP_HG_X_ABS,-MAP_HG_Y_ABS,270);
  chassis.drive_distance(2);
}

void go_to_RL_high_goal(){
  odom_constants();
  go_to_pos(-MAP_HG_X_ABS,MAP_HG_Y_ABS,270);
  chassis.drive_distance(2);
}

void go_to_red_mid_goal(){
  odom_constants();
  go_to_pos(-24,24,135);
  chassis.drive_distance(13);
}

void go_to_blue_mid_goal(){
  odom_constants();
  go_to_pos(24,-24,315);
  chassis.drive_distance(13);
}

void go_to_red_low_goal(){
  odom_constants();
  go_to_pos(-24,-24,45);
  chassis.drive_distance(13); //tested 
}

void go_to_blue_low_goal(){
  odom_constants();
  go_to_pos(24,24,225);
  chassis.drive_distance(13);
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
 * This function assumes that the robot is currently in front of the loader 10 inches away.
 * It first lowers the unloader, then drives forward to the distance of the block,
 * then turns to face the loader, intakes the block, waits for 5 seconds, and finally
 * drives backwards to get away from the loader and raises the unloader.
 */
void unload_from_loader() {
  unloader_down();
  //intake_block_in();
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

void unload_from_loader_skills() {
  unloader_down();
  //intake_block_in();
  //drive into the loader
  //chassis.drive_distance(10,chassis.get_absolute_heading(),4,4,chassis.drive_settle_error,chassis.drive_settle_time,2);
  chassis.drive_distance(25,chassis.get_absolute_heading(),6,6,chassis.drive_settle_error, chassis.drive_settle_time, 1000);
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

