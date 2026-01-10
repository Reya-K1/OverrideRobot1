#include "vex.h"
const float MAP_LOADER_Y_ABS = 48;
const float MAP_HG_Y_ABS = 48;
const float MAP_LOADER_x_ABS = 45;
const float MAP_HG_X_ABS = 36;
const float FRONT_SENSOR_OFFSET = 7.5; 
const float LEFT_SENSOR_OFFSET  = 7;
const float RIGHT_SENSOR_OFFSET = 6;
const double FIELD_WIDTH = 144;
const double WALL_TO_CENTER = FIELD_WIDTH / 2.0;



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

void score_in_middle_slow(){
  RollerFrontTop.spin(reverse,50,percent);
  RollerFrontBottom.spin(forward, 50,percent);
  RollerBackTop.spin(reverse, 50,percent);
  FlexWheelAdjuster.spin(forward, 50,percent);
}

void score_in_low(){
  RollerFrontBottom.spin(reverse,40,percent);
  RollerBackTop.spin(reverse,70,percent);
  RollerFrontTop.spin(reverse);
  FlexWheelAdjuster.spin(forward, 80,percent);
}

void score_in_high(){
  RollerBackTop.spin(reverse);
  RollerFrontBottom.spin(forward);
  RollerFrontTop.spin(forward,100,percent);
  FlexWheelAdjuster.spin(forward);
} 

void score_in_high_slow(){
  RollerBackTop.spin(reverse, 30, percent);
  RollerFrontBottom.spin(forward, 30, percent);
  RollerFrontTop.spin(forward,30,percent);
  FlexWheelAdjuster.spin(forward, 30, percent);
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

bool robot_in_range(float x, float y, float dist){
  if(chassis.get_X_position() > x - dist && chassis.get_X_position() < x + dist && chassis.get_Y_position() > y - dist && chassis.get_Y_position() < y + dist) {
    return true;
  }
  return false;
}

//Go to location functions 
void go_to_pos(float x, float y, float heading){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}

void go_to_pos(float x, float y) {
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
}

void park_in_red(){
  odom_constants();
  go_to_pos(-40,0,90);
  chassis.drive_distance(-30);
}

void park_in_blue(){
  odom_constants();
  go_to_pos(32,0,270);
  chassis.drive_with_voltage(-12,-12);
}

//subtract 1 from abs val because loaders are closer to the center than they should be
void go_to_BL_loader(){
  odom_constants();
  go_to_pos(MAP_LOADER_x_ABS,-(MAP_LOADER_Y_ABS-0.5),90);
}

void go_to_RR_loader(){
  odom_constants();
  go_to_pos(-MAP_LOADER_x_ABS,-(MAP_LOADER_Y_ABS-0.5),270);
}

void go_to_RL_loader(){
  odom_constants();
  go_to_pos(-MAP_LOADER_x_ABS, MAP_LOADER_Y_ABS-0.5,270);
}

void go_to_RL_loader_iso(){
  odom_constants();
  //
  chassis.turn_to_point(-MAP_LOADER_x_ABS,MAP_LOADER_Y_ABS-0.5);
  chassis.drive_distance(hypot(-MAP_LOADER_x_ABS-chassis.get_kalman_x_pos(),MAP_LOADER_Y_ABS-0.5-chassis.get_kalman_y_pos()));
  chassis.drive_distance(4,chassis.get_absolute_heading(),6,6);
  chassis.drive_distance(-4);
  chassis.turn_to_angle(270);
}

void go_to_BR_loader(){
  odom_constants();
  go_to_pos(MAP_LOADER_x_ABS,MAP_LOADER_Y_ABS-0.5,90);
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
  go_to_pos(-MAP_HG_X_ABS,-MAP_HG_Y_ABS,90);
  chassis.drive_distance(2);
}

void go_to_RL_high_goal(){
  odom_constants();
  go_to_pos(-MAP_HG_X_ABS,MAP_HG_Y_ABS,90);
  chassis.drive_distance(2);
}


//made absolute value +2 bigger for y
void go_to_RL_high_goal_iso(){
  odom_constants();
  go_to_pos(-MAP_HG_X_ABS,MAP_HG_Y_ABS+2,90);
  chassis.drive_distance(2);
}

void go_to_red_mid_goal(){
  odom_constants();
  go_to_pos(-24,24,135);
  chassis.drive_distance(10);
}

void go_to_red_mid_goal_iso(){
  odom_constants();
  vex::task cs = vex::task(color_sort_red_mid);
  go_to_pos(-24,24,135);
  wait(0.2,sec);
  cs.stop();
  chassis.drive_distance(12);
}

void go_to_red_mid_goal_iso_blue(){
  odom_constants();
  vex::task cs = vex::task(color_sort_red_mid);
  go_to_pos(-24,24,135);
  wait(0.2,sec);
  cs.stop();
  chassis.drive_distance(12);
}

void go_to_red_mid_goal_no_turn(){
  odom_constants();
  chassis.turn_to_point(-15,15);
  chassis.drive_distance(hypot(-15-chassis.get_kalman_x_pos(),15-chassis.get_kalman_y_pos()));
}

void go_to_blue_mid_goal(){
  odom_constants();
  go_to_pos(24,-24,315);
  chassis.drive_distance(11); //used to be 13, tweaked this 
}

void go_to_blue_mid_goal_no_turn(){
  odom_constants();
  chassis.turn_to_point(15,-15);
  chassis.drive_distance(hypot(15-chassis.get_kalman_x_pos(),-15-chassis.get_kalman_y_pos()));
}

void go_to_red_low_goal(){
  odom_constants();
  go_to_pos(-24,-24,45);
  chassis.drive_distance(14); //tested 
}

void go_to_red_low_goal_no_turn(){
  odom_constants();
  chassis.turn_to_point(-15,-15);
  chassis.drive_distance(hypot(-15-chassis.get_kalman_x_pos(),-15-chassis.get_kalman_y_pos()));
}

void go_to_blue_low_goal(){
  odom_constants();
  go_to_pos(23,24,225); //used to be (24,24), but it was going too right, sometimes it was too left, shd check on field
  chassis.drive_distance(14); // used to be 13
}

void go_to_blue_low_goal_no_turn(){
  odom_constants();
  chassis.turn_to_point(15,15);
  chassis.drive_distance(hypot(15-chassis.get_kalman_x_pos(),15-chassis.get_kalman_y_pos()));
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
  chassis.drive_distance(20,chassis.get_absolute_heading(),10,10,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(8,8);
  wait(3,seconds);
  //move back from the loader
  chassis.drive_distance(-10);
  unloader_up();
}

void unload_from_loader_modified() {
  unloader_down();
  //intake_block_in();
  //drive into the loader
  //chassis.drive_distance(10,chassis.get_absolute_heading(),4,4,chassis.drive_settle_error,chassis.drive_settle_time,2);
  chassis.drive_distance(20,chassis.get_absolute_heading(),6,6,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
  chassis.drive_with_voltage(6,6);

    for (int i = 0; i < 3; i++) {
    chassis.drive_distance(-2, chassis.get_absolute_heading(), 50);
    chassis.drive_distance(2, chassis.get_absolute_heading(), 50);
    wait(0.75, seconds);
 
  }
  //wait(3,seconds);
  //move back from the loader
  chassis.drive_distance(-10);
  //unloader_up();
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

void set_robot_dist_pos() {
    // --- CONSTANTS ---
    const double FIELD_RADIUS = 72.0;    // Distance from center to any wall (inches)
    const double MAX_DIST = 75.0;        // Ignore readings beyond this (inches)
    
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
    if(countX > 0 && sumX / countX > chassis.get_X_position()-3 && sumX / countX < chassis.get_X_position()+3) {
      chassis.set_coordinates(sumX / countX, chassis.get_Y_position(), chassis.get_absolute_heading());
    }
    if(countY > 0 && sumY / countY > chassis.get_Y_position()-3 && sumY / countY < chassis.get_Y_position()+3) {
      chassis.set_coordinates(chassis.get_X_position(), sumY / countY, chassis.get_absolute_heading());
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

void set_robot_dist_pos_loader() {
    // --- CONSTANTS ---
    const double FIELD_RADIUS = 72.0;    // Distance from center to any wall (inches)
    const double MAX_DIST = 75.0;        // Ignore readings beyond this (inches)
    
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
    if(countX > 0 && sumX / countX > chassis.get_X_position()-10 && sumX / countX < chassis.get_X_position()+10) {
      chassis.set_coordinates(sumX / countX, chassis.get_Y_position(), chassis.get_absolute_heading());
    }
    if(countY > 0 && sumY / countY > chassis.get_Y_position()-5 && sumY / countY < chassis.get_Y_position()+5) {
      chassis.set_coordinates(chassis.get_X_position(), sumY / countY, chassis.get_absolute_heading());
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

void set_robot_dist_pos_goal() {
    // --- CONSTANTS ---
    const double FIELD_RADIUS = 72.0;    // Distance from center to any wall (inches)
    const double MAX_DIST = 68.0;        // Ignore readings beyond this (inches)
    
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
    if(countX > 0 && sumX / countX > chassis.get_X_position()-5 && sumX / countX < chassis.get_X_position()+5) {
      chassis.set_coordinates(sumX / countX, chassis.get_Y_position(), chassis.get_absolute_heading());
    }
    if(countY > 0 && sumY / countY > chassis.get_Y_position()-5 && sumY / countY < chassis.get_Y_position()+5) {
      chassis.set_coordinates(chassis.get_X_position(), sumY / countY, chassis.get_absolute_heading());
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

void set_robot_dist_pos_low_range() {
    // --- CONSTANTS ---
    const double FIELD_RADIUS = 72.0;    // Distance from center to any wall (inches)
    const double MAX_DIST = 30.0;        // Ignore readings beyond this (inches)
    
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
    if(countX > 0 && sumX / countX > chassis.get_X_position()-3 && sumX / countX < chassis.get_X_position()+3) {
      chassis.set_coordinates(sumX / countX, chassis.get_Y_position(), chassis.get_absolute_heading());
    }
    if(countY > 0 && sumY / countY > chassis.get_Y_position()-3 && sumY / countY < chassis.get_Y_position()+3) {
      chassis.set_coordinates(chassis.get_X_position(), sumY / countY, chassis.get_absolute_heading());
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

void score_on_long_goal(){
}
void score_on_central_top_goal(){
}
void score_on_central_bottom_goal(){
}

