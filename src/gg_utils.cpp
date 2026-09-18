#include "vex.h"
//Field location constants
const float FRONT_SENSOR_OFFSET = 7.5; 
const float LEFT_SENSOR_OFFSET  = 7.5;
const float RIGHT_SENSOR_OFFSET = 6.8;
const double FIELD_WIDTH = 144;
const double WALL_TO_CENTER = FIELD_WIDTH / 2.0;

//Local methods
void odom_constants(){
  default_constants();
  chassis.heading_max_voltage = 10;
  chassis.drive_max_voltage = 8;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .5;
  chassis.drive_min_voltage = 0;
}
double toRadians(double degrees) {
  return degrees * (M_PI / 180.0);
}

// Helper to normalize angles to [0, 360)
double normalizeAngle(double angle) {
    while (angle < 0) angle += 360;
    while (angle >= 360) angle -= 360;
    return angle;
}


//--------------------------------------------------------------------------------------------------
// Accessor Functions
//--------------------------------------------------------------------------------------------------

//--------------------------------------------------------------------------------------------------
// Intake and Scoring Functions
//--------------------------------------------------------------------------------------------------

void intake_stop(){
  Intake.stop();
  Claw.stop();
}

void intake_in(){
  Intake.spin(forward);
  claw_in();
}

void cascade_up(){
  LeftCascade.spin(forward);
  RightCascade.spin(forward);
}

void cascade_stop(){
  LeftCascade.stop();
  RightCascade.stop();
}

void cascade_down(){
  while(CascadeRotation.position(degrees) > 5){
  LeftCascade.spin(reverse);
  RightCascade.spin(reverse);
  wait(0.01,sec);
  }
}

void cascade_to_height(float height){
  const float SPOOL_CIRCUM = 0.75 * M_PI;
  float spool_degrees = (height/SPOOL_CIRCUM) * 360;
  float current_pos = -1*CascadeRotation.position(rotationUnits::deg);
  float target_pos = current_pos + spool_degrees;
  //Brain.Screen.clearScreen();
  Brain.Screen.printAt(5,20, "spool_deg: %f", spool_degrees);
  Brain.Screen.printAt(5,40, "current_pos: %f", current_pos);
  Brain.Screen.printAt(5,60, "target_pos: %f", target_pos);
  while (abs(current_pos - target_pos) > 10)
  {
    Brain.Screen.printAt(5,20, "spool_deg: %f", spool_degrees);
    Brain.Screen.printAt(5,40, "current_pos: %f", current_pos);
    Brain.Screen.printAt(5,60, "target_pos: %f", target_pos);
    current_pos = -1*CascadeRotation.position(rotationUnits::deg);
    cascade_up();
    wait(0.01, sec);
  }
  cascade_up();
  wait(0.2, seconds);
  cascade_stop();
  Brain.Screen.printAt(5,20, "Done!");
  
}

void claw_arm_up(){
  ClawArm.spin(forward);
}
void claw_arm_down(){
  ClawArm.spinToPosition(0,degrees);
}
void claw_in(){
  Claw.spin(forward);
}
void claw_out(){
  Claw.spin(reverse);
}

//--------------------------------------------------------------------------------------------------
// Color Sort Functions
//--------------------------------------------------------------------------------------------------

//--------------------------------------------------------------------------------------------------
// Other Util Functions
//--------------------------------------------------------------------------------------------------

//--------------------------------------------------------------------------------------------------
//utility functions:
//--------------------------------------------------------------------------------------------------


bool robot_in_range(float x, float y, float dist){
  if(chassis.get_X_position() > x - dist && chassis.get_X_position() < x + dist && chassis.get_Y_position() > y - dist && chassis.get_Y_position() < y + dist) {
    return true;
  }
  return false;
}

/**
 * Sets the odometry position based on distance sensors.
 * This function assumes that the odometry position is already fairly accurate (within range), 
 * and that the robot is < your set max distance away from 2 walls with no obstacles in between.
 * @param maxDist = the maximum distance you are allowing the sensors to detect
 * @param xRange = how much error you are willing to accept from odom on the x-axis
 * @param YRange = how much error you are willing to accept from odom on the y-axis
 */
void set_robot_dist_pos(float maxDist, float xRange, float yRange) {
    const double FIELD_RADIUS = 72.0;    // Distance from center to any wall 
    const double MAX_DIST = maxDist;        // Ignore readings beyond this 
    
    double sumX = 0, sumY = 0;
    int countX = 0, countY = 0;

    //Get Robot Heading
    double robotHeading = chassis.get_absolute_heading(); // 0-360 degrees

    struct Sensor {
        double rawDist;
        double mountAngle;
        double offsetDist;
    };

    Sensor sensors[] = {
        {FrontDistance.objectDistance(inches),   0.0, FRONT_SENSOR_OFFSET}, // Front
        {LeftDistance.objectDistance(inches),  -90.0, LEFT_SENSOR_OFFSET},  // Left points -90 relative to front
        {RightDistance.objectDistance(inches),  90.0, RIGHT_SENSOR_OFFSET}  // Right points +90 relative to front
    };
    
    //Process Each Sensor
    int cardinal;
    for (Sensor s : sensors) {
        // Skip invalid readings
        if (s.rawDist <= 0 || s.rawDist > MAX_DIST) continue;

        double globalAngle = normalizeAngle(robotHeading + s.mountAngle);

        //Find which direction (0, 90, 180, 270) this sensor is closest to
        cardinal = (int)(round(globalAngle / 90.0) * 90) % 360;

        //Calculate error for accurate distance
        //The difference between the actual angle and the perfect wall angle
        double tiltDeg = globalAngle - cardinal; 
        double tiltRad = toRadians(tiltDeg);

        //Calculate perpendicular dist to the wall
        double perpDist = s.rawDist * cos(tiltRad);
        double totalDistFromCenter = perpDist + s.offsetDist;

        //Update X or Y based on which wall we are hitting
        switch (cardinal) {
            case 0: // Facing 0 deg wall
                // We are below the wall
                sumY += (FIELD_RADIUS - totalDistFromCenter);
                countY++;
                break;

            case 90: // Facing 90 deg wall
                // We are to the left of the wall
                sumX += (FIELD_RADIUS - totalDistFromCenter);
                countX++;
                break;

            case 180: // Facing 180 deg wall
                // We are above the wall
                sumY += (-FIELD_RADIUS + totalDistFromCenter);
                countY++;
                break;

            case 270: // Facing 270 deg wall
                // We are to the right of the wall
                sumX += (-FIELD_RADIUS + totalDistFromCenter);
                countX++;
                break;
        }
    }

    // Only update if we got valid readings for that axis
    if(countX > 0 && sumX / countX > chassis.get_X_position()-xRange && sumX / countX < chassis.get_X_position()+xRange) {
      chassis.set_coordinates(sumX / countX, chassis.get_Y_position(), chassis.get_absolute_heading());
    }
    else {
      Controller.rumble("-");
    }

    if(countY > 0 && sumY / countY > chassis.get_Y_position()-yRange && sumY / countY < chassis.get_Y_position()+yRange) {
      chassis.set_coordinates(chassis.get_X_position(), sumY / countY, chassis.get_absolute_heading());
    }
    else {
      Controller.rumble("-");
    }

    Brain.Screen.printAt(5,20, "Odom x: %f", chassis.get_X_position());
    Brain.Screen.printAt(5,40, "Odom y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5,60, "Odom Heading: %f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5,80, "new x: %f", sumX / countX);
    Brain.Screen.printAt(5,100, "new y: %f", sumY / countY);
    Brain.Screen.printAt(5,120, "front dist %f", FrontDistance.objectDistance(inches));
    Brain.Screen.printAt(5,140, "left dist: %f", LeftDistance.objectDistance(inches));
    Brain.Screen.printAt(5,160, "right dist: %f", RightDistance.objectDistance(inches));
    wait(0.1,sec);
}

//--------------------------------------------------------------------------------------------------
// Go To Position Functions
//--------------------------------------------------------------------------------------------------

void go_to_pos(float x, float y, float heading){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}
void go_to_pos_slow(float x, float y, float heading){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}
void go_to_pos(float x, float y) {
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
}
void go_to_pos_fast(float x, float y, float heading){
  go_to_pos_fast(x,y);
  chassis.turn_to_angle(heading);
}
void go_to_pos_fast(float x, float y) {
  odom_constants();
  chassis.drive_to_pose(x,y,reduce_negative_180_to_180(to_deg(atan2(x-chassis.get_X_position(),y-chassis.get_Y_position())) - chassis.get_absolute_heading()));
}

//testing functions
void square_test() {
    for (int i = 0; i < 4; i++) {
        chassis.drive_distance(10);
        chassis.turn_to_angle(90); //repeats 4 times to make square
    }
}

void intake_and_score_test(){
  intake_in();
  wait(5,sec); //pick up pin and cup
  cascade_to_height(10);
  cascade_stop();
  claw_arm_up();
  claw_out(); //scored

}

void turn_test(){
    //one circle clockwise (4 x 90 degrees)
    for (int i = 1; i <= 4; i++) {
        chassis.turn_to_angle(i * 90);
        wait(0.1, sec);
    }
    
    //pause between directions
    wait(0.1, sec);

    //one circle counter-clockwise
    for (int i = 3; i >= 0; i--) {
        chassis.turn_to_angle(i * 90);
        wait(0.1, sec);
    }
}

void matchload_test(){
  //place robot in front of matchloader ~2 in gap
  intake_in();
  chassis.drive_distance(4); //drive into the matchloader. the intake shd lift up
  chassis.drive_distance(-8); //back away to make pin flat
  chassis.drive_distance(7); //pick up pin
}

//For go_to_object functions, go as if the robot is about to score / unload / etc. from these places
void go_to_red_mid_goal(){
  odom_constants();
  //go_to_pos(-24,24,135);
  chassis.turn_to_point(-25,23); //supposed to be -24,24
  wait(0.2,seconds);
  chassis.drive_distance(hypot(-25-chassis.get_kalman_x_pos(),23-chassis.get_kalman_y_pos())); //supposed to be -24,24
  chassis.turn_to_angle(135);
  wait(0.2,seconds);
  chassis.drive_distance(11.3);
}
void go_to_red_low_goal(){
  odom_constants();
  go_to_pos(-24,-24,45);
  chassis.drive_distance(13); 
}
void go_to_blue_mid_goal(){
  odom_constants();
  go_to_pos(24,-24,315);
  chassis.drive_distance(11); 
}
void go_to_blue_low_goal(){
  odom_constants();
  go_to_pos(20.5,20,225); //(24,24) is symmetric
  chassis.drive_distance(13); 
}