#include "vex.h"
//Field location constants
const float MAP_LOADER_Y_ABS = 48;
const float MAP_HG_Y_ABS = 50; //supposed to be 48 but changing it to 50
const float MAP_LOADER_x_ABS = 45;
const float MAP_HG_X_ABS = 35.5; //supposed to be 36 but changing it to 35.5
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

float get_MAP_LOADER_Y_ABS(){
  return MAP_LOADER_Y_ABS;
}

float get_MAP_LOADER_X_ABS(){
  return MAP_LOADER_x_ABS;
}

float get_MAP_HG_Y_ABS(){
  return MAP_HG_Y_ABS;
}

float get_MAP_HG_X_ABS(){
  return MAP_HG_X_ABS;
}

//--------------------------------------------------------------------------------------------------
// Intake and Scoring Functions
//--------------------------------------------------------------------------------------------------

void intake_stop(){
  RollerBackTop.stop();
  RollerFrontBottom.stop();
  RollerFrontTop.stop();
  FlexWheelAdjuster.stop();
}

void intake_block_in(){
  RollerBackTop.setVelocity(100,percent);
  RollerFrontBottom.spin(forward);
  RollerBackTop.spin(forward);
  FlexWheelAdjuster.spin(reverse);
}

void score_in_low(float p = 100){
  RollerFrontBottom.spin(reverse,p*0.60,percent);
  RollerBackTop.spin(reverse,p,percent);
  RollerFrontTop.spin(reverse);
  FlexWheelAdjuster.spin(forward,p,percent);
}

void score_in_high(float p = 100){
  RollerBackTop.spin(reverse, p, percent);
  RollerFrontBottom.spin(forward), p, percent;
  RollerFrontTop.spin(forward, p ,percent);
  FlexWheelAdjuster.spin(forward, p, percent);
} 

void score_in_middle(float p = 100){
  RollerFrontTop.spin(reverse, p, percent);
  RollerFrontBottom.spin(forward, p, percent);
  RollerBackTop.spin(reverse, p, percent);
  FlexWheelAdjuster.spin(forward, p, percent);
}

void score_in_low(){
  float p=100;
  RollerFrontBottom.spin(reverse,p*0.60,percent);
  RollerBackTop.spin(reverse,p*0.90,percent);
  RollerFrontTop.spin(reverse,p*0.90,percent);
  FlexWheelAdjuster.spin(forward,p*0.80,percent);
}

void score_in_high(){
  float p=100;
  RollerBackTop.spin(reverse, p, percent);
  RollerFrontBottom.spin(forward), p, percent;
  RollerFrontTop.spin(forward, p ,percent);
  FlexWheelAdjuster.spin(forward, p, percent);
} 

void score_in_middle(){
  float p=100;
  RollerFrontTop.spin(reverse, p, percent);
  RollerFrontBottom.spin(forward, p, percent);
  RollerBackTop.spin(reverse, p, percent);
  FlexWheelAdjuster.spin(forward, p, percent);
}

//--------------------------------------------------------------------------------------------------
// Color Sort Functions
//--------------------------------------------------------------------------------------------------

int color_sort_red_mid(){
LowOpticalSensor.setLightPower(100,percent);
while(true){
    //if red detected
   if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 340 || LowOpticalSensor.hue() < 10))){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
    //if blue detected
    else if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240))){
      RollerBackTop.spin(reverse,15,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
    else{ //if an object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(forward,30,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
  }
  wait(5,msec);
}
return 1;
}

int color_sort_blue_mid(){
LowOpticalSensor.setLightPower(100,percent);
while(true){
    if ((LowOpticalSensor.isNearObject() && LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240)){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
    //if red detected
    else if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 340 || LowOpticalSensor.hue() < 10))){
      RollerBackTop.spin(reverse,15,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
  else{ //if a blue object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(forward,30,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(reverse,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
  }
  wait(5,msec);
}
return 1;
}

int color_sort_red_high(){
LowOpticalSensor.setLightPower(100,percent);
while(true){
   if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 340 || LowOpticalSensor.hue() < 10))){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);

    }
    else if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240))){
      RollerBackTop.spin(reverse,15,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
    else{ //if a red object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(forward,30,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
  wait(5,msec);
}
return 0;
}

int color_sort_blue_high(){
LowOpticalSensor.setLightPower(100,percent);
while(true){
   if ((LowOpticalSensor.isNearObject() && LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240)){
      RollerBackTop.spin(forward,100,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
    else if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 340 || LowOpticalSensor.hue() < 10))){
      RollerBackTop.spin(reverse,15,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
    }
  else{ //if a blue object is not detected, then spin so whatever is in basket stays, and new blocks leave bot
      RollerBackTop.spin(forward,30,percent);
      FlexWheelAdjuster.spin(forward,100,percent);
      RollerFrontTop.spin(forward,100,percent);
      RollerFrontBottom.spin(forward,90,percent);
  }
  wait(5,msec);
}
return 1;
}


//--------------------------------------------------------------------------------------------------
// Other Util Functions
//--------------------------------------------------------------------------------------------------

void unloader_down(){
  UnloadPiston.set(true);
}

void unloader_up(){
  UnloadPiston.set(false);
}

void color_sorter_piston_down(){
  ColorSorterPiston.set(true);
}

void color_sorter_piston_up(){
  ColorSorterPiston.set(false);
}

//--------------------------------------------------------------------------------------------------
//utility functions:
//--------------------------------------------------------------------------------------------------

/**
 * Unload a block from a loader and move away from it.
 * This function assumes that the robot is currently in front of the loader 20 inches away, with the intake / color sort on.
 * It first lowers the unloader, then drives forward to the distance of the loader,
 * then turns to face the loader, waits for 3 seconds, and finally
 * drives backwards to get away from the loader and raises the unloader.
 */
void unload_from_loader() {
  unloader_down();
  //drive into the loader
  chassis.drive_distance(20,chassis.get_absolute_heading(),10,10,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(4,4);
  wait(3,seconds);
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}

void unload_from_loader_with_mesh() {
  unloader_down();
  //drive into the loader
  chassis.drive_distance(20,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(8,8);
  wait(0.7,seconds);
  chassis.drive_distance(-2, chassis.get_absolute_heading(), 50);
  chassis.drive_distance(4, chassis.get_absolute_heading(), 50); //goes forward more so that the ramp is angled
  wait(0.7,seconds);
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}

void unload_from_first_loader_with_mesh() {
  unloader_down();
  //drive into the loader 
  chassis.drive_distance(20,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(8,8);
  wait(0.3,seconds);
  chassis.set_heading(270);
  wait(0.4,seconds);
  chassis.drive_distance(-2, chassis.get_absolute_heading(), 50);
  chassis.drive_distance(4, chassis.get_absolute_heading(), 50); //goes forward more so that the ramp is angled
  wait(0.7,seconds);
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}

bool robot_in_range(float x, float y, float dist){
  if(chassis.get_X_position() > x - dist && chassis.get_X_position() < x + dist && chassis.get_Y_position() > y - dist && chassis.get_Y_position() < y + dist) {
    return true;
  }
  return false;
}
void unload_from_loader(bool c) {
  unloader_down();
  color_sorter_piston_down();
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(6,6);
  chassis.drive_distance(2, chassis.get_absolute_heading(), 50);
  wait(1.5,sec);
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}


/**
 * Sets the odometry position based on distance sensors.
 * This function assumes that the odometry position is already fairly accurate (within your range), 
 * and that the robot is < your set max distance away from 2 walls with no obstacles in between.
 * @param maxDist = the maximum distance you are allowing the sensors to detect
 * @param xRange = how much error you are willing to accept from initial odometry position on the x-axis
 * @param YRange = how much error you are willing to accept from initial odometry position on the y-axis
 */
void set_robot_dist_pos(float maxDist, float xRange, float yRange) {
    // --- CONSTANTS ---
    const double FIELD_RADIUS = 72.0;    // Distance from center to any wall (inches)
    const double MAX_DIST = maxDist;        // Ignore readings beyond this (inches)
    
    // --- VARIABLES FOR AVERAGING ---
    double sumX = 0, sumY = 0;
    int countX = 0, countY = 0;

    // 1. Get Robot Heading
    double robotHeading = chassis.get_absolute_heading(); // 0-360 degrees

    // 2. Define Sensors in a structure to loop through them easily
    // {Raw Distance, Relative Angle (deg), Distance from Center to Sensor}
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
    
    // 3. Process Each Sensor
    int cardinal;
    for (Sensor s : sensors) {
        // Skip invalid readings
        if (s.rawDist <= 0 || s.rawDist > MAX_DIST) continue;

        // A. Calculate Global Angle of this specific sensor
        double globalAngle = normalizeAngle(robotHeading + s.mountAngle);

        // B. Find which cardinal direction (0, 90, 180, 270) this sensor is closest to
        // 0=North, 90=East, 180=South, 270=West
        cardinal = (int)(round(globalAngle / 90.0) * 90) % 360;

        // C. Calculate Tilt (Error) for accurate distance
        // The difference between the actual angle and the perfect wall angle
        double tiltDeg = globalAngle - cardinal; 
        double tiltRad = toRadians(tiltDeg);

        // D. Calculate Perpendicular Distance to the wall
        double perpDist = s.rawDist * cos(tiltRad);
        double totalDistFromCenter = perpDist + s.offsetDist;

        // E. Update X or Y based on which wall we are hitting
        switch (cardinal) {
            case 0: // Facing NORTH Wall (+Y)
                // We are below the wall, so subtract distance from wall's Y
                sumY += (FIELD_RADIUS - totalDistFromCenter);
                countY++;
                break;

            case 90: // Facing EAST Wall (+X)
                // We are to the left of the wall
                sumX += (FIELD_RADIUS - totalDistFromCenter);
                countX++;
                break;

            case 180: // Facing SOUTH Wall (-Y)
                // We are above the wall, so add distance to wall's Y
                sumY += (-FIELD_RADIUS + totalDistFromCenter);
                countY++;
                break;

            case 270: // Facing WEST Wall (-X)
                // We are to the right of the wall
                sumX += (-FIELD_RADIUS + totalDistFromCenter);
                countX++;
                break;
        }
    }

    // 4. Apply Updates
    // Only update if we got valid readings for that axis
    //if (countX > 0) chassis.odom.X_position = sumX / countX;
    //if (countY > 0) chassis.odom.Y_position = sumY / countY;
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

//For go_to_object functions, go as if the robot is about to score / unload / etc. from these places
void go_to_red_mid_goal(){
  odom_constants();
  //go_to_pos(-24,24,135);
  chassis.turn_to_point(-25,23); //supposed to be -24,24
  wait(0.2,seconds);
  chassis.drive_distance(hypot(-25-chassis.get_kalman_x_pos(),23-chassis.get_kalman_y_pos())); //supposed to be -24,24
  chassis.turn_to_angle(135);
  wait(0.2,seconds);
  chassis.drive_distance(12);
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

//subtract 0.5 from abs val because loaders are closer to the center than they should be
void go_to_BL_loader(){
  odom_constants();
  go_to_pos(MAP_LOADER_x_ABS,-(MAP_LOADER_Y_ABS-0.5),90);
}
void go_to_RR_loader(){
  odom_constants();
  go_to_pos(-MAP_LOADER_x_ABS,-(MAP_LOADER_Y_ABS),270); 
}
void go_to_RL_loader(){
  odom_constants();
  go_to_pos(-MAP_LOADER_x_ABS-0.5, MAP_LOADER_Y_ABS-0.5,270);
}
void go_to_BR_loader(){
  odom_constants();
  go_to_pos(MAP_LOADER_x_ABS,MAP_LOADER_Y_ABS-0.5,90);
}

//if the absolute position is changed, these will change too
void go_to_BR_high_goal(){
  odom_constants();
  go_to_pos(MAP_HG_X_ABS, MAP_HG_Y_ABS-4, 270);
  chassis.drive_distance(2);
}
void go_to_BL_high_goal(){
  odom_constants();
  go_to_pos(MAP_HG_X_ABS,-MAP_HG_Y_ABS-2,270);
  chassis.drive_distance(2);
}
void go_to_RR_high_goal(){
  odom_constants();
  go_to_pos(-MAP_HG_X_ABS,MAP_HG_Y_ABS+3.5);
  chassis.drive_distance(2);
}
void go_to_RL_high_goal(){
  odom_constants();
  go_to_pos(-MAP_HG_X_ABS,MAP_HG_Y_ABS,90);
  chassis.drive_distance(2);
}



