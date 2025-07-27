#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;
// AI Vision Color Descriptions
aivision::colordesc AISensor__BLUE(1, 31, 159, 192, 19, 0.42);
aivision::colordesc AISensor__RED(2, 238, 46, 43, 10, 0.15);
aivision::colordesc AISensor__YELLOW(3, 241, 186, 54, 10, 0.19);
// AI Vision Declaration and Variables
vex::aivision AISensor(PORT14, AISensor__BLUE, AISensor__RED, AISensor__YELLOW);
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
    AISensor.takeSnapshot(AISensor__BLUE);
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print(AISensor.objectCount);
    // Check to make sure an object was detected in the snapshot before starting intake.
    if (AISensor.objectCount > 0) {
      blueRingDetected = true;
      intake_block_in();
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
    AISensor.takeSnapshot(AISensor__BLUE);
    // Check to make sure an object was detected before changing a class-wide field and starting the intake to pick it up.
    if (AISensor.objectCount > 0) {
      blueRingDetected = true;
      intake_block_in();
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
        intake_block_in();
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


//Intake and scoring functions

void intake_block_in(){
  Chain.setVelocity(90, percent);
  Chain.spin(reverse);
  BoxIntake.setVelocity(90, percent);
  BoxIntake.spin(forward);
  HighRoller.setVelocity(90, percent);
  HighRoller.spin(reverse);
}

void scoreInMiddle(){
  Chain.setVelocity(100, percent);
  Chain.spin(reverse);
  BoxIntake.setVelocity(50, percent);
  BoxIntake.spin(reverse);
  HighRoller.setVelocity(90, percent);
  HighRoller.spin(forward);
}

void scoreInLow(){
  Chain.setVelocity(90, percent);
  Chain.spin(forward);
  BoxIntake.setVelocity(90, percent);
  BoxIntake.spin(reverse);
}

void scoreInHigh(){
  Chain.setVelocity(100, percent);
  Chain.spin(reverse);
  BoxIntake.setVelocity(50, percent);
  BoxIntake.spin(reverse);
  HighRoller.setVelocity(90, percent);
  HighRoller.spin(reverse);
}

void intake_stop(){
  Chain.stop();
  BoxIntake.stop();
  HighRoller.stop();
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