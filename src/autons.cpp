#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;
// AI Vision Color Descriptions
// AI Vision Declaration and Variables
bool blueRingDetected = false;
int noBlueRingTimes = 0;
int blueRingTimes = 0;
int blockCertaintyLevel = 0;

/**
 * Resets the constants for auton movement.
 * Modify these to change the default behavior of functions like
 * drive_distance(). For explanations of the difference between
 * drive, heading, turning, and swinging, as well as the PID and
 * exit conditions, check the docs.
 */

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

/**
 * Sets constants to be more effective for odom movements.
 * For functions like drive_to_point(), it's often better to have
 * a slower max_voltage and greater settle_error than you would otherwise.
 */

void odom_constants(){
  default_constants();
  chassis.heading_max_voltage = 10;
  chassis.drive_max_voltage = 8;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .5;
  chassis.drive_min_voltage = 0;
}

// Tests for basic functions

// The expected behavior is to return to the start position.
void drive_test(){
  chassis.drive_distance(6);
  chassis.drive_distance(12);
  chassis.drive_distance(18);
  chassis.drive_distance(-36);
}

 // The expected behavior is to return to the start angle, after making a complete turn.
void turn_test(){
  chassis.turn_to_angle(5);
  chassis.turn_to_angle(30);
  chassis.turn_to_angle(90);
  chassis.turn_to_angle(225);
  chassis.turn_to_angle(0);
}

//Should swing in a fun S shape.
void swing_test(){
  chassis.left_swing_to_angle(90);
  chassis.right_swing_to_angle(0);
}

 //A little of this, a little of that; it should end roughly where it started.
void full_test(){
  chassis.drive_distance(24);
  chassis.turn_to_angle(-45);
  chassis.drive_distance(-36);
  chassis.right_swing_to_angle(-90);
  chassis.drive_distance(24);
  chassis.turn_to_angle(0);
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

 //Should end in the same place it began, but the second movement will be curved while the first is straight.
void tank_odom_test(){
  odom_constants();
  chassis.set_coordinates(0, 0, 0);
  chassis.turn_to_point(24, 24);
  chassis.drive_to_point(24,24);
  chassis.drive_to_point(0,0);
  chassis.turn_to_angle(0);
}

//AI Driving 

int look_for_blue_blocks() {
  while (true) {
    // Get a snapshot of all Blue Color objects.
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print(AISensor.objectCount);
    // Check to make sure an object was detected in the snapshot before starting intake.
    if (AISensor.objectCount > 0) {
      blueRingDetected = true;
      intake_block_in(1);
    }
    else
    {
      blueRingDetected = false;
      wait(2,seconds);
      intake_stop();
    }
    wait(5, msec);
  }
    return(0);
}

void AITest(){
  //Start a loop that is constantly looking for blue blocks
  while (true) {
    // Get a snapshot of all Blue Color objects.
    // Check to make sure an object was detected before changing a class-wide field and starting the intake to pick it up.
    if (AISensor.objectCount > 0) {
      blueRingDetected = true;
      intake_block_in(1);
    }
    //If no object is detected, set the boolean to false 
    else
    {
      blueRingDetected = false;
    }
    //Give the brain and sensors a break, give the boolean time to update
    wait(5, msec);

    //If an object is NOT detected, increment a counter used to make sure there is no block, keep turning to keep scanning
    if(blueRingDetected == false){
      noBlueRingTimes += 1;
      chassis.turn_right();
      //Make it clear that we are NOT SURE if we see a block
      blockCertaintyLevel = 0;
      //If we haven't seen a block for a while, go to another location and reset the no block certainty counter to 0
      if(noBlueRingTimes > 500){
      intake_stop();
      chassis.drive_with_voltage(6,6);
      wait(0.8,seconds);
      chassis.drive_stop(coast);
      noBlueRingTimes = 0;
    }
    }
    //If an object IS detected, increment a counter used to make sure there is a block
    if(blueRingDetected == true){
      blueRingTimes += 1;
      blockCertaintyLevel += 1;
      //If we see a block for a while but can't get it, let it go.
      if(blueRingTimes > 300){
      chassis.drive_with_voltage(-8,-1);
      wait(0.6,seconds);
      chassis.drive_stop(coast);
      blueRingTimes = 0;
      }
      //THEN, if we are CERTAIN that there is a block, go for it with the intake
      if (blockCertaintyLevel > 22){
        intake_block_in(1);
        chassis.drive_with_voltage(6,6);
        wait(0.5,seconds);
        chassis.drive_stop(coast);
        //Once the block is picked up, set the certaintly level back to 0
        blockCertaintyLevel = 0;
      }
    }
    wait(5, msec);
  }
}
//Drive functions

void drive_forward(){
  chassis.drive_distance(24);
  wait(0.5,seconds);
  chassis.drive_stop(coast);
}

//Intake and scoring functions

void intakeBlockIn(){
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
      RollerFrontTop.spin(reverse);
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


void scoreInMiddle(){
  RollerFrontTop.spin(reverse);
  RollerFrontBottom.spin(forward);
  RollerBackTop.spin(reverse);
  FlexWheelAdjuster.spin(forward);
}

void scoreInLow(){
  RollerFrontBottom.spin(reverse);
  RollerBackTop.spin(reverse);
  RollerFrontTop.spin(reverse);
  FlexWheelAdjuster.spin(forward);

}

void scoreInHigh(){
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
  RollerFrontTop.spin(reverse);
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