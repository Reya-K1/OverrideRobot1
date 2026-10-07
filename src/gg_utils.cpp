#include "vex.h"
#include <cmath>
#include <vector>

//Field location constants
const float FRONT_SENSOR_OFFSET = 7.5; 
const float LEFT_SENSOR_OFFSET  = 7.5;
const float RIGHT_SENSOR_OFFSET = 6.8;
const double FIELD_WIDTH = 144;
const double WALL_TO_CENTER = FIELD_WIDTH / 2.0;

// Off-field sentinel meaning "nothing found / unknown"
static const Point NO_POINT(-300, -300);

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
/**
 * @brief Returns the pins currently stacked on every goal.
 * @return Map from goal location to its pin colors, ordered bottom to top.
 *         A goal with no pins maps to an empty vector.
 */
PinMap getPinsPerGoal(){
  PinMap pins;
  for (int i = 0; i < 9; i++) {
    pins[goal_points[i]] = std::vector<OverrideColor>();  // empty goal
  }
  return pins;  // TODO: fill from real sensing
}

/**
 * @brief Returns the current color of every toggle on the field.
 * @return Map from toggle location to its color.
 */
ToggleMap getAllToggleColors(){
  ToggleMap toggles;
  for (int i = 0; i < 4; i++) {
    toggles[toggle_points[i]] = OverrideColor::Yellow;  // default until sensed
  }
  return toggles;
}

/**
 * @brief Reads the color of the toggle in front of the robot's color sensor.
 * @pre The robot is positioned so the sensor faces a toggle.
 * @return The detected toggle color.
 */
OverrideColor getToggleColor(){
  return OverrideColor::Yellow;  // TODO: read color sensor
}

// /**
//  * @brief Returns the positions of all four robots.
//  * @return Array indexed by RobotIndex: [SELF, PARTNER, OPPONENT_1, OPPONENT_2].
//  */
// RobotPositions getAllRobotPositions(){
//   RobotPositions positions;
//   positions[SELF]       = Point(chassis.get_X_position(), chassis.get_Y_position());
//   positions[PARTNER]    = NO_POINT;  // TODO: fill in if partner data is available
//   positions[OPPONENT_1] = NO_POINT;
//   positions[OPPONENT_2] = NO_POINT;
//   return positions;
// }

/**
 * @brief Reports what the robot is currently holding.
 * @return A RobotLoad with the cup state and the held pin's color, if any.
 */
RobotLoad getCurrentLoad(){
  return RobotLoad();  // TODO: no cup, no pin until sensed
}

// ---------------------------------------------------------------------------
// Nearest-object queries (distances measured from this robot's position)
// ---------------------------------------------------------------------------

/**
 * @brief Finds the pin closest to this robot.
 * @return Location of the nearest pin, or NO_POINT if unknown.
 */
Point getNearestPinLocation(){
  return NO_POINT;  // TODO: implement
}

/**
 * @brief Finds the goal closest to this robot.
 * @return Location of the nearest goal.
 */
Point calculateNearestGoalLocation(){
    Point nearestPoint = Point(-300,-300); //random off-field point -> can't be chosen
    double nearestDistance = 300; //random large value -> good lowest dist
    for(int i = 0; i < 9; i++) {
        double distance = std::hypot((goal_points[i].x - chassis.get_X_position()), (goal_points[i].y - chassis.get_Y_position()));
        if(distance < nearestDistance){
            nearestDistance = distance;
            nearestPoint = goal_points[i];
        }
    }
    return nearestPoint;
}

/**
 * @brief Finds the toggle closest to this robot.
 * @return Location of the nearest toggle.
 */
Point calculateNearestToggleLocation(){
    Point nearestPoint = Point(-300,-300); //random off-field point -> can't be chosen
    double nearestDistance = 300; //random large value -> good lowest dist
    for(int i = 0; i < 4; i++) {
        double distance = std::hypot((toggle_points[i].x - chassis.get_X_position()), (toggle_points[i].y - chassis.get_Y_position()));
        if(distance < nearestDistance){
            nearestDistance = distance;
            nearestPoint = toggle_points[i];
        }
    }
    return nearestPoint;
}  

/**
 * @brief Finds the other robot (partner or opponent) closest to this robot.
 * @note This robot's own position is excluded.
 * @return Position of the nearest other robot, or NO_POINT if none are known.
 */
Point getNearestRobotPosition(){
  RobotPositions positions = getAllRobotPositions();
  Point nearest = NO_POINT;
  double nearestDistance = 300;
  for (int i = PARTNER; i <= OPPONENT_2; i++) {  // skip SELF
    if (positions[i] == NO_POINT) continue;      // unknown robot
    double d = std::hypot(positions[i].x - chassis.get_X_position(),
                          positions[i].y - chassis.get_Y_position());
    if (d < nearestDistance) {
      nearestDistance = d;
      nearest = positions[i];
    }
  }
  return nearest;
}


//--------------------------------------------------------------------------------------------------
// Intake and Scoring Functions
//--------------------------------------------------------------------------------------------------

void intake_stop(){
  Intake.stop();
  Roller.stop();
  Claw.stop();
}

void intake_in(){
  Intake.spin(forward, 90, percent);
  Claw.spin(forward);
  Roller.spin(forward);
}

void intake_spin(bool direction, double velocity){
  if(direction == true){
    Intake.spin(forward, velocity, percent);
    Roller.spin(forward, velocity, percent);
  }
  else{
    Intake.spin(reverse, velocity, percent);
    Roller.spin(reverse, velocity, percent);

  }
}

void claw_spin(bool direction, double velocity){
  if(direction == true){
    Claw.spin(forward, velocity, percent);
  }
  else{
    Claw.spin(reverse, velocity, percent);
  }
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
  while (std::abs(current_pos - target_pos) > 10)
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

    // Guard against divide-by-zero (nan) when an axis had no valid readings
    double newX = (countX > 0) ? sumX / countX : chassis.get_X_position();
    double newY = (countY > 0) ? sumY / countY : chassis.get_Y_position();

    Brain.Screen.printAt(5,20, "Odom x: %f", chassis.get_X_position());
    Brain.Screen.printAt(5,40, "Odom y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5,60, "Odom Heading: %f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5,80, "new x: %f", newX);
    Brain.Screen.printAt(5,100, "new y: %f", newY);
    Brain.Screen.printAt(5,120, "front dist %f", FrontDistance.objectDistance(inches));
    Brain.Screen.printAt(5,140, "left dist: %f", LeftDistance.objectDistance(inches));
    Brain.Screen.printAt(5,160, "right dist: %f", RightDistance.objectDistance(inches));
    wait(0.1,sec);
}

//--------------------------------------------------------------------------------------------------
// Position Functions
//--------------------------------------------------------------------------------------------------

//Note: a positive buffer = more conservative estimate, meaning the no-go zones are bigger and the robot is careful not to bump into stuff. 
//A negative buffer means the robot will take more risks and the no-go zones are smaller
bool point_out_of_range(float x, float y, float buffer){
  if(x>72-buffer || x<-72+buffer || y>72-buffer || y<-72+buffer){
    return true;
  }
  // A point is blocked when it falls inside a zone grown by the buffer
  for(int i = 0; i < 4; i++){
    if(x < loader_zones[i].maxX + buffer && x > loader_zones[i].minX - buffer &&
       y < loader_zones[i].maxY + buffer && y > loader_zones[i].minY - buffer){
      return true;
    }
  }
  for(int i = 0; i < 9; i++){
    if(x < goal_zones[i].maxX + buffer && x > goal_zones[i].minX - buffer &&
       y < goal_zones[i].maxY + buffer && y > goal_zones[i].minY - buffer){
      return true;
    }
  }
  // will have to add real-time robot positions if we use lidar
  return false;
}

//Drivetrain Functions
void go_to_pos(float x, float y, float heading, float velocity, float xBuffer, float yBuffer){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}


void go_to_pos(float x, float y, float heading){
  go_to_pos(x,y,heading, 0, 0, chassis.get_absolute_heading());
}


//testing functions
void square_test() {
    for (int i = 0; i < 4; i++) {
        chassis.drive_distance(10);
        chassis.turn_to_angle(90*(i+1)); //repeats 4 times to make square
    }
}

void intake_and_score_test(){
  intake_spin(true,100);
  wait(5,sec); //pick up pin and cup
  cascade_to_height(10);
  cascade_stop();
  claw_arm_up();
  claw_spin(false,100); //scored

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