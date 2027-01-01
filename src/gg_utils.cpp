#include "vex.h"
#include "ai_functions.h"
#include <cmath>
#include <vector>
#include <map>
#include <algorithm>

//Navigation constants
const float LEFT_SENSOR_OFFSET  = 4.5;
const float RIGHT_SENSOR_OFFSET = 4.5;
const float BACK_SENSOR_OFFSET  = 6.5;

const double FIELD_WIDTH = 144;
const double WALL_TO_CENTER = FIELD_WIDTH / 2.0;
const double ROBOT_RADIUS   = 9;  //Both our drivetrains are the same size
const double CLEARANCE      = 0;   // extra safety margin
const double GOAL_RADIUS    = 2.5;  
const double OPPONENT_RADIUS = 10;   // assuming 18 inch drivetrains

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
// Maps a camera class ID to the two colors of that pin. Returns false for non-pins (cups, etc).
// NOTE: assumes the OBJECT enum order matches the class IDs the Jetson model was trained with.
static bool pinColors(int classID, OverrideColor& a, OverrideColor& b) {
  switch (classID) {
    case OBJECT::RedBluePin:    a = OverrideColor::Red;    b = OverrideColor::Blue;   return true;
    case OBJECT::RedYellowPin:  a = OverrideColor::Red;    b = OverrideColor::Yellow; return true;
    case OBJECT::BlueYellowPin: a = OverrideColor::Blue;   b = OverrideColor::Yellow; return true;
    case OBJECT::YellowPin:     a = OverrideColor::Yellow; b = OverrideColor::Yellow; return true; // not in game, but helps votes
    default: return false;   // cups, etc.
  }
}

struct PinObs { double z; int classID; };

/**
 * @brief Returns the pins currently stacked on every goal the camera can see.
 * @return Map from goal location to its pin colors, ordered bottom to top.
 *         A goal in view with no pins maps to an empty vector. A goal that was
 *         out of view is left out of the map, so check with find()/count().
 * @note Blocks for about 0.5 s while it collects frames; call it while stopped.
 */
PinMap getPinsPerGoal() {
  const int FRAMES     = 15;     // distinct camera frames to collect
  const int TIMEOUT_MS = 1500;   // give up if the Jetson stops sending new frames

  static AI_RECORD frames[FRAMES];
  static AI_RECORD latest;
  int lastPacket = -1;
  int count = 0;
  int waited = 0;
  while (count < FRAMES && waited < TIMEOUT_MS) {
    // Use the brain's packet counter to spot new frames; the Jetson's framecnt doesn't always change
    int packet = jetson_comms.get_packets();
    if (packet == lastPacket) {   // no new packet yet; don't count the same frame twice
      this_thread::sleep_for(10);
      waited += 10;
      continue;
    }
    lastPacket = packet;
    jetson_comms.get_data(&latest);
    frames[count++] = latest;
    this_thread::sleep_for(33);
    waited += 33;
  }
  // No GPS, so the robot's field position comes from odometry
  return pinsFromFrames(frames, count, chassis.get_X_position(), chassis.get_Y_position(),
                        chassis.get_absolute_heading());
}

Point cameraToField(const MAP_DETECTION& loc, double robotX, double robotY, double robotHeading) {
  // Without GPS the Jetson's locations are relative to the camera, in meters:
  // x = camera's right, y = straight out of the camera.
  // The camera is at the robot's center facing backwards, so rotate by (robot heading + 180)
  // and add the robot's position. Heading: 0 = +y, clockwise.
  double right   = loc.x * 39.37;
  double forward = loc.y * 39.37;
  double camRad  = (robotHeading + 180.0) * M_PI / 180.0;
  double x = robotX + right * cos(camRad) + forward * sin(camRad);
  double y = robotY - right * sin(camRad) + forward * cos(camRad);
  return Point(x, y);
}

PinMap pinsFromFrames(const AI_RECORD frames[], int count, double robotX, double robotY, double robotHeading) {
  const double PIN_LOCATION_ERROR = 4.0;   // inches of camera/odometry error to allow
  const double PIN_SEARCH_RADIUS = 4.0 + PIN_LOCATION_ERROR;  // inches from goal center: half the 8x8 goal zone, plus error
  const double PIN_HEIGHT        = 0.05;   // meters per stacked pin. TODO: measure
  const int    MIN_SEEN          = 4;      // ignore one-off blips
  const double CONSISTENT        = 0.85;   // same type 85%+ of the time = both halves visible
  const double MIN_PROBABILITY   = 0.5;    // skip low-confidence detections
  const double CAMERA_HALF_FOV   = 40.0;   // degrees either side of where the camera points
  const double CAMERA_MAX_RANGE  = 100.0;  // inches; past this, depth readings are too noisy to trust
  const double MIN_PIN_Z         = 4.0;    // inches; anything lower is the goal itself being mistaken for a pin

  std::vector<PinObs> obs[5];
  bool goalSeen[5] = {false};

  // The camera is at the center of the robot, facing backwards (heading: 0 = +y, clockwise)
  double camX = robotX;
  double camY = robotY;
  double camHeading = fmod(robotHeading + 180.0, 360.0);

  // Mark which goals are inside the camera's view (robot assumed still while frames were taken)
  for (int i = 0; i < 5; i++) {
    double dx = goal_points[i].x - camX, dy = goal_points[i].y - camY;
    double bearing = atan2(dx, dy) * 180.0 / M_PI;   // same heading convention as odometry
    double offset = fmod(bearing - camHeading + 540.0, 360.0) - 180.0;
    if (fabs(offset) <= CAMERA_HALF_FOV && sqrt(dx*dx + dy*dy) <= CAMERA_MAX_RANGE) goalSeen[i] = true;
  }

  // 1. Collect pin guesses near each goal across the frames
  for (int f = 0; f < count; f++) {
    const AI_RECORD& local_map = frames[f];

    for (int j = 0; j < local_map.detectionCount; j++) {
      const DETECTION_OBJECT& d = local_map.detections[j];
      OverrideColor a, b;
      if (d.probability < MIN_PROBABILITY || !pinColors(d.classID, a, b)) continue;
      if (d.mapLocation.z * 39.37 <= MIN_PIN_Z) continue;   // too low to be a pin on a goal

      Point p = cameraToField(d.mapLocation, robotX, robotY, robotHeading);
      double x = p.x, y = p.y;
      for (int i = 0; i < 5; i++) {
        double dx = x - goal_points[i].x, dy = y - goal_points[i].y;
        if (dx*dx + dy*dy <= PIN_SEARCH_RADIUS*PIN_SEARCH_RADIUS) {
          obs[i].push_back({d.mapLocation.z, d.classID});
          goalSeen[i] = true;
          break;
        }
      }
    }
  }

  PinMap result;
  for (int i = 0; i < 5; i++) {
    if (!goalSeen[i]) continue;   // out of view = unknown, so leave it out instead of reporting empty
    std::vector<OverrideColor>& chain = result[goal_points[i]];
    if (obs[i].empty()) continue;

    // 2. Bucket guesses into stack levels by height above the bottom pin.
    //    Fixed-size buckets keep depth noise from chaining two pins into one.
    //    The bottom pin's height is the average of guesses within half a pin of
    //    the lowest one, so a single low reading doesn't shift every level.
    double zMin = obs[i][0].z;
    for (const PinObs& o : obs[i]) zMin = std::min(zMin, o.z);
    double zSum = 0;
    int zCount = 0;
    for (const PinObs& o : obs[i]) {
      if (o.z < zMin + PIN_HEIGHT / 2) { zSum += o.z; zCount++; }
    }
    double zBottom = zSum / zCount;

    std::map<int, std::vector<int>> levels;   // level -> class IDs seen there (map keeps it bottom to top)
    for (const PinObs& o : obs[i]) {
      levels[(int) std::lround((o.z - zBottom) / PIN_HEIGHT)].push_back(o.classID);
    }

    for (auto& level : levels) {
      const std::vector<int>& ids = level.second;
      int n = ids.size();
      if (n >= MIN_SEEN) {
        std::map<int, int>  classVotes;   // pin type -> count
        std::map<char, int> colorHits;    // color -> guesses containing it
        for (int id : ids) {
          OverrideColor a, b;
          pinColors(id, a, b);
          classVotes[id]++;
          colorHits[(char)a]++;
          if (b != a) colorHits[(char)b]++;
        }

        auto top = std::max_element(classVotes.begin(), classVotes.end(),
                     [](const std::pair<const int, int>& p, const std::pair<const int, int>& q) { return p.second < q.second; });

        // 3a. Steady guess = both halves visible
        if (top->second >= CONSISTENT * n) {
          OverrideColor a, b;
          pinColors(top->first, a, b);
          chain.push_back(a);   // TODO: real orientation unknown
          chain.push_back(b);
        }
        // 3b. Flip-flopping = one half visible; the shared color wins
        else {
          auto best = std::max_element(colorHits.begin(), colorHits.end(),
                        [](const std::pair<const char, int>& p, const std::pair<const char, int>& q) { return p.second < q.second; });
          chain.push_back((OverrideColor)best->first);
        }
      }
    }
  }
  return result;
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
    for(int i = 0; i < 5; i++) {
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
}

void intake_in(){
  Intake.spin(forward, 90, percent);
  Roller.spin(forward, 90, percent);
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

void claw_out(){
  Claw.set(true);
}

void claw_in(){
  Claw.set(false);
}

void claw_rightside_up(){
  ClawSpinner.set(true);
}

void claw_upside_down(){
  ClawSpinner.set(false);
}

void claw_arm_up(){
  ClawArm.spin(forward);
}

void claw_arm_down(){
  ClawArm.spin(reverse);
}

void claw_arm_stop(){
  ClawArm.stop(hold);
}

void claw_arm_up_angle(){
  ClawArm.spin(forward);
}

//DO NOT USE UNLESS YOU MEAN TO RESET ROTATION
void cascade_setup_start_of_game(){
  CascadeRotation.resetPosition();
}

//DO NOT USE UNLESS YOU MEAN TO RESET ROTATION
void claw_arm_setup_start_of_game(){
  ArmRotation.resetPosition();
}

int cascade_to_ground_pickup(){
  cascade_to_height(0);
  return 0;
}

int cascade_to_intake_pickup(){
  cascade_to_height(1.5);
  return 0;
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
  cascade_to_height(0);
}

void cascade_to_height(float height){
  const float SPOOL_CIRCUM = 0.43 * M_PI;
  float spool_degrees = (height/(SPOOL_CIRCUM*2)) * 360; //Because 2 stages 
  float current_pos = -1*CascadeRotation.position(rotationUnits::deg);
  float target_pos = spool_degrees; //absolute height
  bool going_up = target_pos > current_pos;
  int elapsed_ms = 0;
  float start_pos = current_pos;
  bool wrong_way = false;

  while ((going_up ? target_pos - current_pos : current_pos - target_pos) > 10 && elapsed_ms < 3000)
  {
    //If the sensor counts away from the target, its direction is wrong, so stop instead of running away
    if ((going_up ? start_pos - current_pos : current_pos - start_pos) > 90) {
      wrong_way = true;
      break;
    }
    if (going_up) {
      cascade_up();
    } else {
      LeftCascade.spin(reverse);
      RightCascade.spin(reverse);
    }
    wait(10, msec);
    elapsed_ms += 10;
    current_pos = -1*CascadeRotation.position(rotationUnits::deg);
    Brain.Screen.printAt(5,40, "current_pos: %f   ", current_pos);
    Brain.Screen.printAt(5,60, "target_pos: %f   ", target_pos);
  }
  LeftCascade.stop(hold);
  RightCascade.stop(hold);
  Brain.Screen.printAt(5,20, wrong_way ? "WRONG WAY!" : elapsed_ms < 3000 ? "Done!     " : "TIMEOUT!  ");

}


void arm_to_angle(float target_angle) {
  float current_pos = ArmRotation.position(rotationUnits::deg);
  int i = 0;
  
  // Loop until the arm is within 4 degrees of the target (with a 500-iteration timeout safety)
  while (std::abs(current_pos - target_angle) > 4.0 && i < 500) {
    current_pos = ArmRotation.position(rotationUnits::deg);
    
    if (current_pos < target_angle) {
      ClawArm.spin(forward);   
    } else {
      ClawArm.spin(reverse); 
    }
    i++;
    wait(0.01, sec);
  }
  ClawArm.stop(hold); 
}

void arm_to_angle(float target_angle, float percent_velocity) {
  float current_pos = ArmRotation.position(rotationUnits::deg);
  int i = 0;
  
  // Loop until the arm is within 4 degrees of the target (with a 500-iteration timeout safety)
  while (std::abs(current_pos - target_angle) > 4.0 && i < 500) {
    current_pos = ArmRotation.position(rotationUnits::deg);
    if (current_pos < target_angle) {
      ClawArm.spin(forward,percent_velocity,percent);  
    } else {
      ClawArm.spin(reverse,percent_velocity, percent); 
    }
    i++;
    wait(0.01, sec);
  }
  ClawArm.stop(hold); 
}

int claw_arm_to_score(){
  arm_to_angle(85);
  return 0;
}

int claw_arm_to_intake_pickup(){
  arm_to_angle(0);
  return 0;
}

int claw_arm_to_ground_pickup(){
  arm_to_angle(78);
  return 0;
}


//--------------------------------------------------------------------------------------------------
// Color Sort Functions
//--------------------------------------------------------------------------------------------------

//--------------------------------------------------------------------------------------------------
// Other Util Functions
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
        {BackDistance.objectDistance(inches),   180.0, BACK_SENSOR_OFFSET}, // Back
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
    Brain.Screen.printAt(5,120, "back dist %f", BackDistance.objectDistance(inches));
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
  for(int i = 0; i < 5; i++){
    if(x < goal_zones[i].maxX + buffer && x > goal_zones[i].minX - buffer &&
       y < goal_zones[i].maxY + buffer && y > goal_zones[i].minY - buffer){
      return true;
    }
  }
  // will have to add real-time robot positions if we use lidar
  return false;
}

/**
 * @brief Returns the positions of all four robots.
 * @note Placeholder: only this robot is tracked. Every other robot is reported
 *       as NO_POINT ("unknown"), which navBuildObstacles() and
 *       getNearestRobotPosition() already skip.
 * @return Array indexed by RobotIndex: [SELF, PARTNER, OPPONENT_1, OPPONENT_2].
 */
RobotPositions getAllRobotPositions(){
  return {{ Point(chassis.get_X_position(), chassis.get_Y_position()),  // SELF
            NO_POINT,                                                   // PARTNER
            NO_POINT,                                                   // OPPONENT_1
            NO_POINT }};                                                // OPPONENT_2
}

//Drivetrain Functions

const double NAV_DETOUR_SCALE   = 1.5;   // detour waypoint offset = radius * scale
const unsigned long NAV_TIMEOUT_MS = 6000;  //it shouldn't take >6 sec to find a path
const int NAV_MAX_STATIC  = 5;                    // # of goals to avoid  
const int NAV_MAX_DYNAMIC = 3;                    // partner + 2 opponents
const int NAV_MAX_OBS     = NAV_MAX_STATIC + NAV_MAX_DYNAMIC;
const int NAV_MAX_WP      = 8;                    // start + detours + goal
 
struct NavCircle { double x, y, r; };  // r includes robot radius + clearance
 
struct NavPath {
  double x[NAV_MAX_WP];
  double y[NAV_MAX_WP];
  int n;     // points including start and goal
  bool ok;   // false => no collision-free path found
};
 
double navSq(double v) { return v * v; }
 
double navLen(double ax, double ay, double bx, double by) {
  return std::hypot(bx - ax, by - ay);
}
 
// Squared distance from P to segment AB; t in [0,1] is the closest parameter.
double navDistSqPointSeg(double px, double py, double ax, double ay,
                         double bx, double by, double& t) {
  const double dx = bx - ax, dy = by - ay;
  const double len2 = dx * dx + dy * dy;
  t = (len2 > 1e-6) ? ((px - ax) * dx + (py - ay) * dy) / len2 : 0.0;
  if (t < 0.0) t = 0.0;
  if (t > 1.0) t = 1.0;
  return navSq(px - (ax + t * dx)) + navSq(py - (ay + t * dy));
}
 
// Finds the first obstacle along AB that the segment passes through.
// Obstacles that contain A or B are skipped so we can start beside a goal
// and dock at one (e.g. go_to_pos to a goal's coordinates).
bool navFirstBlocker(double ax, double ay, double bx, double by,
                     const NavCircle* obs, int n, int& idx) {
  double bestT = 2.0;
  idx = -1;
  for (int i = 0; i < n; i++) {
    const double r2 = navSq(obs[i].r);
    if (navSq(ax - obs[i].x) + navSq(ay - obs[i].y) < r2) continue;
    if (navSq(bx - obs[i].x) + navSq(by - obs[i].y) < r2) continue;
    double t;
    const double d2 = navDistSqPointSeg(obs[i].x, obs[i].y, ax, ay, bx, by, t);
    if (d2 < r2 && t < bestT) { bestT = t; idx = i; }
  }
  return idx >= 0;
}
 
// A detour waypoint must be on the field, clear of loaders/goals (reusing your
// point_out_of_range) and outside every keep-out circle (incl. other robots).
bool navWaypointValid(double x, double y, const NavCircle* obs, int n) {
  if (point_out_of_range(x, y, ROBOT_RADIUS)) return false;
  for (int i = 0; i < n; i++) {
    if (navSq(x - obs[i].x) + navSq(y - obs[i].y) < navSq(obs[i].r)) return false;
  }
  return true;
}
 
// Builds a path from (sx,sy) to (gx,gy), injecting detours until every segment
// is clear. Plan-time only (not run inside a control loop).
NavPath navPlan(double sx, double sy, double gx, double gy,
                const NavCircle* obs, int nobs) {
  // Start with the simplest path: a straight line from start to goal
  NavPath p;
  p.x[0] = sx; p.y[0] = sy;   // point 0 = start
  p.x[1] = gx; p.y[1] = gy;   // point 1 = goal
  p.n = 2;                    // number of points currently in the path
  p.ok = true;                // assume success until not

  // Each pass fixes one blocked segment until u reach 8 blocks
  for (int i = 0; i < NAV_MAX_WP * 2; i++) {
    // Scan the path for the first segment that runs through an obstacle
    int seg = -1, oi = -1;    // seg = blocked segment index, oi = which obstacle
    for (int i = 0; i < p.n - 1; i++) {
      if (navFirstBlocker(p.x[i], p.y[i], p.x[i + 1], p.y[i + 1], obs, nobs, oi)) {
        seg = i;
        break;                // fix one segment at a time, then rescan
      }
    }
    if (seg < 0) return p;                         // all segments clear -> done
    if (p.n >= NAV_MAX_WP) { p.ok = false; return p; }  // no room for more waypoints

    // Name the blocked segment's endpoints A -> B
    const double ax = p.x[seg],     ay = p.y[seg];
    const double bx = p.x[seg + 1], by = p.y[seg + 1];
    const double len = navLen(ax, ay, bx, by);     // > 0 because a blocked segment has A != B

    // Unit vector perpendicular to the segment (points "sideways" off the path)
    const double nx = -(by - ay) / len;
    const double ny =  (bx - ax) / len;

    // Try a detour waypoint on each side of the obstacle and keep the better one
    const double off = obs[oi].r * NAV_DETOUR_SCALE;   // how far sideways from obstacle center
    double bestScore = 1e9, wx = 0, wy = 0;            // best (shortest) candidate so far
    for (int s = -1; s <= 1; s += 2) {                 // s = -1 is one side, s = +1 the other
      // Candidate waypoint: obstacle center pushed sideways by `off`
      const double cx = obs[oi].x + s * nx * off;
      const double cy = obs[oi].y + s * ny * off;

      // Score = total length of the detour A -> candidate -> B (shorter is better)
      double score = navLen(ax, ay, cx, cy) + navLen(cx, cy, bx, by);

      // Penalize candidates that are off-field or inside another obstacle
      if (!navWaypointValid(cx, cy, obs, nobs)) score += 1e6;

      if (score < bestScore) { bestScore = score; wx = cx; wy = cy; }
    }
    if (bestScore >= 1e6) { p.ok = false; return p; }   // both sides unusable -> give up

    // Make room in the arrays and insert the waypoint between A and B
    for (int i = p.n; i > seg + 1; i--) { p.x[i] = p.x[i - 1]; p.y[i] = p.y[i - 1]; }
    p.x[seg + 1] = wx;
    p.y[seg + 1] = wy;
    p.n++;                    // loop again to check the two new segments
  }
  p.ok = false;  // iteration cap hit without finding a clear path
  return p;
}
 
// Goals from goal_points[] plus every known OTHER robot (not SELF, not NO_POINT).
int navBuildObstacles(NavCircle* out) {
  int n = 0;
  for (int i = 0; i < NAV_MAX_STATIC; i++) {
    out[n].x = goal_points[i].x;
    out[n].y = goal_points[i].y;
    out[n].r = GOAL_RADIUS + ROBOT_RADIUS + CLEARANCE;
    n++;
  }
  RobotPositions positions = getAllRobotPositions();
  for (int i = PARTNER; i <= OPPONENT_2; i++) {
    if (positions[i] == NO_POINT) continue;        // unknown robot
    out[n].x = positions[i].x;
    out[n].y = positions[i].y;
    out[n].r = OPPONENT_RADIUS + ROBOT_RADIUS + CLEARANCE;
    n++;
  }
  return n;
}

namespace {
 
const double NAV_FIELD_HALF = 72.0;   // same wall distance point_out_of_range uses
const double NAV_EPS        = 0.05;   // nudge so a point lands just OUTSIDE a zone
 
// Everything the candidate search needs, bundled to keep the helpers short.
struct NavTarget {
  double x, y;                 // original requested endpoint
  const NavCircle* robots;     // keep-out circles for other robots
  int nRobots;
  double bestD, bestX, bestY;  // best valid candidate so far (bestD = squared distance)
};
 
// A point is a valid endpoint if it is on the field, clear of loaders/goals
// (same rules as point_out_of_range) and outside every other-robot circle.
bool navEndpointValid(double x, double y, const NavCircle* robots, int nRobots) {
  if (point_out_of_range(x, y, ROBOT_RADIUS)) return false;
  for (int i = 0; i < nRobots; i++) {
    if (navSq(x - robots[i].x) + navSq(y - robots[i].y) < navSq(robots[i].r)) return false;
  }
  return true;
}
 
// Clamps a candidate to the field, and keeps it if it is valid and closer to
// the original endpoint than the best candidate found so far.
void navTryCandidate(NavTarget& t, double cx, double cy) {
  const double lim = NAV_FIELD_HALF - ROBOT_RADIUS - NAV_EPS;
  if (cx >  lim) cx =  lim;
  if (cx < -lim) cx = -lim;
  if (cy >  lim) cy =  lim;
  if (cy < -lim) cy = -lim;
  if (!navEndpointValid(cx, cy, t.robots, t.nRobots)) return;
 
  const double d = navSq(cx - t.x) + navSq(cy - t.y);
  if (d < t.bestD) { t.bestD = d; t.bestX = cx; t.bestY = cy; }
}
 
// Candidates for escaping a rectangular zone: slide out through each of its 4 sides.
void navTryZoneSides(NavTarget& t, const GameObjectZone& z) {
  const double pad = ROBOT_RADIUS + NAV_EPS;   // zone is grown by the robot radius
  navTryCandidate(t, z.minX - pad, t.y);   // out the left side
  navTryCandidate(t, z.maxX + pad, t.y);   // out the right side
  navTryCandidate(t, t.x, z.minY - pad);   // out the bottom
  navTryCandidate(t, t.x, z.maxY + pad);   // out the top
}
 
}  // namespace
 
/**
 * @brief Moves (x, y) to the nearest point that is safe to drive to.
 *
 * "Safe" means on the field, outside the robot-radius-buffered loader and goal
 * zones (same rules as point_out_of_range), and outside other robots' keep-out
 * circles. If (x, y) is already safe it is left unchanged.
 *
 * Method: build candidate points by pushing the target out of each zone (and
 * onto the field), discard invalid ones, and keep the one closest to the
 * original target. Fixed-size, no heap.
 *
 * @param x,y  In: requested endpoint. Out: the closest safe endpoint.
 * @return true if (x, y) is now safe (unchanged or adjusted); false if no safe
 *         point was found, in which case x and y are left untouched.
 */
bool closest_safe_point(float& x, float& y) {
  NavCircle obs[NAV_MAX_OBS];
  const int nobs = navBuildObstacles(obs);   // goals first, then other robots
 
  NavTarget t;
  t.x = x;  t.y = y;
  t.robots  = obs + NAV_MAX_STATIC;          // skip the goal entries
  t.nRobots = nobs - NAV_MAX_STATIC;
  t.bestD = 1e18;  t.bestX = x;  t.bestY = y;
 
  // Already safe: nothing to do.
  if (navEndpointValid(t.x, t.y, t.robots, t.nRobots)) return true;
 
  navTryCandidate(t, t.x, t.y);                        // just clamp onto the field
  for (int i = 0; i < 4; i++) navTryZoneSides(t, loader_zones[i]);
  for (int i = 0; i < 5; i++) navTryZoneSides(t, goal_zones[i]);
 
  // Other robots: push straight away from each robot's center.
  for (int i = 0; i < t.nRobots; i++) {
    double dx = t.x - t.robots[i].x;
    double dy = t.y - t.robots[i].y;
    double dist = std::hypot(dx, dy);
    if (dist < 1e-6) { dx = 1.0; dy = 0.0; dist = 1.0; }   // exactly on top: pick +x
    const double push = t.robots[i].r + NAV_EPS;
    navTryCandidate(t, t.robots[i].x + dx / dist * push,
                       t.robots[i].y + dy / dist * push);
  }
 
  if (t.bestD >= 1e18) return false;   // boxed in: no valid candidate
  x = (float)t.bestX;
  y = (float)t.bestY;
  return true;
}

 // namespace
 
void go_to_pos_iso(float x, float y) {
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
}

void go_to_pos_iso(float x, float y, float heading){
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()));
  chassis.turn_to_angle(heading);
}

void go_to_pos_iso(float x, float y, float heading, float voltage){
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()), heading, voltage, 10);
  chassis.turn_to_angle(heading);
}

//Drivetrain Functions
/**
 * @brief Drives to (x, y) then turns to `heading`, routing around goals and
 *        other robots. Replans from the real pose after every leg so moving
 *        robots and odometry drift are re-sampled.
 * @note velocity, xBuffer and yBuffer are currently unused (as before).
 * @return true if the target was reached; false if no safe path exists or the
 *         deadline passed. On failure the robot stops where it is and the
 *         controller rumbles.
 */
bool go_to_pos(float x, float y, float heading, float velocity, float xBuffer, float yBuffer){
  odom_constants();
  //check if the point is in a no-go zone. If it is, go to the closest avilable point
  if (!closest_safe_point(x, y)) { Controller.rumble("-"); return false; }
  //start the clock so we can stop if it takes too long to find a path
  const unsigned long startMs = vex::timer::system();
  NavCircle obs[NAV_MAX_OBS];
  for (int i = 0; i < NAV_MAX_WP * 2; i++) { // if we haven't reaches the max detours
    // stop if the 6 seconddeadline has passed
    if (vex::timer::system() - startMs > NAV_TIMEOUT_MS) break;
    // Give the robot the list of obstacles
    const int nobs = navBuildObstacles(obs);
    //Get the robot's current position to plan a path to the target
    const double cx = chassis.get_kalman_x_pos();
    const double cy = chassis.get_kalman_y_pos();
    //Plan a path to the target
    const NavPath p = navPlan(cx, cy, x, y, obs, nobs);
    //Check the path
    if (!p.ok) {
      wait(5,sec);
      Controller.rumble("-");   // no safe route: don't move, let the caller decide
      return false;
    }
 
    // Drive only to the next point.
    const double tx = p.x[1], ty = p.y[1];
    chassis.turn_to_point(tx, ty);
    chassis.drive_distance(std::hypot(tx - cx, ty - cy),chassis.get_absolute_heading(), velocity*12/100, velocity*12/100);
 
    if (p.n == 2) {             // if that was the final part of the path
      chassis.turn_to_angle(heading);
      return true;
    }
  }
  Controller.rumble("-");
  return false;
}
 
bool go_to_pos(float x, float y, float heading){
  return go_to_pos(x, y, heading, 0, 0, 0);
}


void close_claw(){
  const int   POLL_MS      = 10;    // how often to check the roller current
  const float TRIGGER_AMPS = 0.2;   // spike above baseline that counts as a piece
  const float CLEAR_AMPS   = 0.08;  // back within this of baseline = piece has cleared
  const int   TRIGGER_HITS = 2;     // consecutive samples over trigger, filters out noise

  while (fabs(Roller.velocity(rpm)) < 10) wait(POLL_MS, msec); //waits for roller to start moving
  wait(300, msec);
  // average a few samples while the roller is empty
  float baseline = 0;
  for (int i = 0; i < 20; i++) { baseline += Roller.current(amp); wait(POLL_MS, msec); }
  baseline /= 20;
  Brain.Screen.clearScreen();

  int hits = 0;
  while (true){
    while (fabs(Roller.velocity(rpm)) < 10) wait(POLL_MS, msec);
    float cur = Roller.current(amp);
    Brain.Screen.printAt(5,20, "baseline: %f   ", baseline);
    Brain.Screen.printAt(5,40, "current: %f   ", cur);

    if (cur > baseline + TRIGGER_AMPS) hits++;
    else hits = 0;

    if (hits >= TRIGGER_HITS) {
      hits = 0;
      wait(0.25, seconds);
      claw_in();
      // wait for the piece to fully clear (back near baseline, not just under the threshold)
      while (Roller.current(amp) > baseline + CLEAR_AMPS) wait(POLL_MS, msec);
      wait(300, msec);
    } else if (cur < baseline + CLEAR_AMPS) {
      // only let the baseline drift when clearly idle (handles motor warm-up)
      baseline = 0.99f * baseline + 0.01f * cur;
    }
    wait(POLL_MS, msec);
  }
}

 
//--------------------------------------------------------------------------------------------------
// Live Field Map
//--------------------------------------------------------------------------------------------------
namespace {

// What we last saw on each goal, indexed like goal_points[]
struct GoalState {
  std::vector<OverrideColor> pins;   // bottom to top
  unsigned long lastSeenMs = 0;      // brain time of the last sighting
  bool known = false;                // false = never seen, or wiped because it went stale
};

GoalState goalStates[5];
vex::mutex fieldMapLock;   // field_map_task writes while other threads read

// Smallest difference between two headings, in degrees [0, 180]
double headingDiff(double a, double b) {
  return fabs(fmod(a - b + 540.0, 360.0) - 180.0);
}

// Forgets any goal that hasn't been seen in FIELD_MAP_STALE_MS. Call with fieldMapLock held.
void expireStaleGoals(unsigned long now) {
  for (int i = 0; i < 5; i++) {
    if (goalStates[i].known && now - goalStates[i].lastSeenMs > FIELD_MAP_STALE_MS) {
      goalStates[i].known = false;
      goalStates[i].pins.clear();
    }
  }
}

}  // namespace

void field_map_task() {
  const int    BATCH_FRAMES = 10;    // frames per pinsFromFrames() call (~0.7 s at 15 Hz)
  const double MAX_MOVE_IN  = 1.5;   // inches; more movement than this mid-batch restarts the batch
  const double MAX_TURN_DEG = 4.0;   // degrees; same idea for turning

  static AI_RECORD frames[BATCH_FRAMES];
  int count = 0;
  int lastPacket = -1;
  double x0 = 0, y0 = 0, h0 = 0;   // robot pose when the batch started

  while (true) {
    fieldMapLock.lock();
    expireStaleGoals(vex::timer::system());
    fieldMapLock.unlock();

    // Use the brain's packet counter to spot new frames; the Jetson's framecnt doesn't always change
    int packet = jetson_comms.get_packets();
    if (packet == lastPacket) { this_thread::sleep_for(10); continue; }
    lastPacket = packet;

    // pinsFromFrames() assumes one robot pose for the whole batch, so start over if we moved
    double x = chassis.get_X_position(), y = chassis.get_Y_position();
    double h = chassis.get_absolute_heading();
    if (count > 0 && (std::hypot(x - x0, y - y0) > MAX_MOVE_IN || headingDiff(h, h0) > MAX_TURN_DEG)) count = 0;
    if (count == 0) { x0 = x; y0 = y; h0 = h; }

    jetson_comms.get_data(&frames[count++]);
    if (count < BATCH_FRAMES) continue;

    PinMap seen = pinsFromFrames(frames, count, x0, y0, h0);
    count = 0;

    // Goals in the result were in view this batch (possibly with no pins); refresh only those
    unsigned long now = vex::timer::system();
    fieldMapLock.lock();
    for (int i = 0; i < 5; i++) {
      auto it = seen.find(goal_points[i]);
      if (it == seen.end()) continue;
      goalStates[i].pins = it->second;
      goalStates[i].lastSeenMs = now;
      goalStates[i].known = true;
    }
    fieldMapLock.unlock();
  }
}

PinMap getFieldMap() {
  PinMap result;
  fieldMapLock.lock();
  expireStaleGoals(vex::timer::system());
  for (int i = 0; i < 5; i++) {
    if (goalStates[i].known) result[goal_points[i]] = goalStates[i].pins;
  }
  fieldMapLock.unlock();
  return result;
}

bool goalIsFresh(int goalIndex) {
  fieldMapLock.lock();
  expireStaleGoals(vex::timer::system());
  bool known = goalStates[goalIndex].known;
  fieldMapLock.unlock();
  return known;
}

int goalAgeMs(int goalIndex) {
  fieldMapLock.lock();
  expireStaleGoals(vex::timer::system());
  int age = goalStates[goalIndex].known ? (int)(vex::timer::system() - goalStates[goalIndex].lastSeenMs) : -1;
  fieldMapLock.unlock();
  return age;
}



ViewPose goal_view_pose(int goalIndex) {
  // Distances to try, best first: close enough for good depth readings, far enough to fit the stack in view
  const double VIEW_DISTANCES[] = {36, 30, 48, 24, 60};
  const int    ANGLE_STEPS      = 24;   // try every 15 degrees around the goal

  NavCircle obs[NAV_MAX_OBS];
  const int nobs = navBuildObstacles(obs);   // goals first (same order as goal_points), then other robots
  const double gx = goal_points[goalIndex].x, gy = goal_points[goalIndex].y;
  const double rx = chassis.get_X_position(), ry = chassis.get_Y_position();

  ViewPose best = {0, 0, 0, false};
  for (double dist : VIEW_DISTANCES) {
    double bestD = 1e18;
    for (int k = 0; k < ANGLE_STEPS; k++) {
      // Candidate on a circle around the goal (heading convention: 0 = +y, clockwise)
      double a  = toRadians(k * 360.0 / ANGLE_STEPS);
      double px = gx + dist * sin(a);
      double py = gy + dist * cos(a);

      // Must be on the field, out of goal/loader zones and clear of other robots
      if (!navEndpointValid(px, py, obs + NAV_MAX_STATIC, nobs - NAV_MAX_STATIC)) continue;

      // Camera's line of sight to the goal can't pass through another goal or robot.
      // obs[j].r includes our robot's radius, which doesn't matter for sight, so take it back off.
      bool blocked = false;
      for (int j = 0; j < nobs && !blocked; j++) {
        if (j == goalIndex) continue;
        double t;
        double sightR = obs[j].r - ROBOT_RADIUS;
        if (navDistSqPointSeg(obs[j].x, obs[j].y, px, py, gx, gy, t) < navSq(sightR)) blocked = true;
      }
      if (blocked) continue;

      // Prefer the spot closest to where the robot is now
      double d = navSq(px - rx) + navSq(py - ry);
      if (d < bestD) {
        bestD = d;
        // The camera faces backwards, so point the robot's front away from the goal
        double heading = atan2(px - gx, py - gy) * 180.0 / M_PI;
        best = {(float)px, (float)py, (float)normalizeAngle(heading), true};
      }
    }
    if (best.ok) return best;   // found one at this distance; don't fall back to a worse distance
  }
  return best;
}

bool go_see_goal(int goalIndex) {
  const int WAIT_FOR_VIEW_MS = 1500;   // time for field_map_task to collect a batch once we stop

  if (goalIsFresh(goalIndex)) return true;
  ViewPose vp = goal_view_pose(goalIndex);
  if (!vp.ok) return false;
  if (!go_to_pos(vp.x, vp.y, vp.heading, 50, 0, 0)) return false;

  unsigned long start = vex::timer::system();
  while (vex::timer::system() - start < WAIT_FOR_VIEW_MS) {
    int age = goalAgeMs(goalIndex);
    if (age >= 0 && age < (int)(vex::timer::system() - start)) return true;   // seen since we arrived
    wait(20, msec);
  }
  return false;
}

int toggleSnapshot(const aivision::colordesc& desc, Point expected) {
  AIVision.takeSnapshot(desc);
  int best = 0;
  for (int i = 0; i < AIVision.objectCount; i++) {
    int width  = AIVision.objects[i].width;
    int height = AIVision.objects[i].height;
    bool xMatches = std::fabs(AIVision.objects[i].centerX - expected.x) <= width / 2.0 + 40; //40 is bc we want some leeway for detection
    bool yMatches = std::fabs(AIVision.objects[i].centerY - expected.y) <= height / 2.0 + 40;
    if (xMatches && yMatches && width * height > best) {
      best = width * height;
    }
  }
  Brain.Screen.printAt(5,20, "Toggle snapshot best: %d", best);
  return best;
}

bool toggleIsColor(Point toggle, OverrideColor color) {
  // Where the camera is on the field. Heading: 0 = +y, clockwise
  double heading = chassis.get_absolute_heading();
  double h = heading * M_PI / 180.0;
  double camX = chassis.get_X_position() + 5 * cos(h) + 0.5 * sin(h);
  double camY = chassis.get_Y_position() - 5 * sin(h) + 0.5 * cos(h);

  // Angle of the toggle relative to where the camera points, from -180 to 180
  double dx = toggle.x - camX;
  double dy = toggle.y - camY;
  double distance = std::hypot(dx, dy);
  double bearing = atan2(dx, dy) * 180.0 / M_PI;
  double relative = std::remainder(bearing - (heading), 360.0);
  if (distance > 40 || std::fabs(relative) > 32) { //40 inches and 32 degrees threshold
    return false;
  }

  // Image is 320 x 240 with a focal length of about 212 px. Screen y increases downward
  double forward = distance * cos(relative * M_PI / 180.0);
  double elevation = atan2(-1.5, forward);
  double expectedX = 160.0 + 212.0 * tan(relative * M_PI / 180.0);
  double expectedY = 120.0 - 212.0 * tan(elevation);

  int matches = 0;
  for (int check = 0; check < 5; check++) {
    int red    = toggleSnapshot(AIVision_Red, Point(expectedX, expectedY));
    int blue   = toggleSnapshot(AIVision_Blue, Point(expectedX, expectedY));
    int yellow = toggleSnapshot(AIVision_Yellow, Point(expectedX, expectedY));

    int wanted = color == OverrideColor::Red  ? red
               : color == OverrideColor::Blue ? blue
                                              : yellow;

    if (wanted >= 300 && wanted >= red && wanted >= blue && wanted >= yellow) { //300 is the minimum area threshold
      matches++;
    }
    wait(50, msec);  // give the sensor time to get a new frame
  }
  Brain.Screen.printAt(5,20, "Toggle matches: %d", matches);
  return matches >= 3; //if 3 out of 5 checks pass, consider it a match
}

//assumes the robot is right in front of the toggle, facing it directly
void spin_toggle_until_color(Point toggle, OverrideColor color){
  float straight_angle = chassis.get_absolute_heading();
  chassis.drive_distance(-2);
  while(!toggleIsColor(toggle, color)){
    chassis.drive_with_voltage(0, 12);
    wait(0.2, seconds);
    chassis.drive_distance(-2, straight_angle);
    wait(0.2, seconds);
  }
}


void print_robot_pos() {
  Brain.Screen.printAt(5,20, "Odom x: %f", chassis.get_X_position());
  Brain.Screen.printAt(5,40, "Odom y: %f", chassis.get_Y_position());
  Brain.Screen.printAt(5,60, "Odom Heading: %f", chassis.get_absolute_heading());
  Brain.Screen.printAt(5,120, "back dist %f", BackDistance.objectDistance(inches));
  Brain.Screen.printAt(5,140, "left dist: %f", LeftDistance.objectDistance(inches));
  Brain.Screen.printAt(5,160, "right dist: %f", RightDistance.objectDistance(inches));
  wait(0.1,sec);
}

void match_load_loop(Point goal, Point loader, float height, float time){
  while(time > 0) {
    get_from_loader(loader);
    score_on_goal(goal, height);
    time -= 10;
    height += 6.75;
  }
}

void get_from_loader(Point loader){
  float x = loader.x;
  float y = loader.y;
  Controller.rumble(".");
  if(x>0){
    vex::task cascade_task(cascade_to_ground_pickup);
    claw_arm_to_ground_pickup();
    claw_rightside_up();
    claw_out();
    go_to_pos_iso(x-11.5, y, 270);
    chassis.drive_distance(-4);
    cascade_task.stop();
    wait(0.2, seconds);
    claw_in();
    wait(0.2, seconds);
    chassis.drive_distance(6);
  }
  else{
    vex::task cascade_task(cascade_to_ground_pickup);
    claw_arm_to_ground_pickup();
    claw_rightside_up();
    claw_out();
    go_to_pos_iso(x+11.5, y, 90);
    chassis.drive_distance(-4);
    cascade_task.stop();
    wait(0.2, seconds);
    claw_in();
    wait(0.2, seconds);
    chassis.drive_distance(6);
    vex::task cascade_up(cascade_to_intake_pickup);
    wait(0.5, seconds);
    set_robot_dist_pos(150,5,3);
    wait(0.5, seconds);
    cascade_up.stop();
  }
}

void score_on_goal(Point goal, float height){
  float x = goal.x;
  float y = goal.y;
  claw_in();
  cascade_to_height(height);

  float dx = x - chassis.get_X_position();
  float dy = y - chassis.get_Y_position();
  float angle_to_goal = atan2(dx, dy) * 180.0 / M_PI; //0 = +y, clockwise
  float distance_to_goal = hypot(dx, dy);

  chassis.turn_to_angle(angle_to_goal + 180); //claw is on the back, so point the back at the goal
 //put in height detection here

  //Distance from the robot's center to the goal's center when it stops.
  chassis.drive_distance(-(distance_to_goal - 7.9), angle_to_goal+180);
  claw_arm_to_score();
  ClawArm.stop(hold);
  claw_arm_up();
  wait(0.3, seconds);
  claw_out();
  wait(0.4, seconds);
  claw_arm_stop();
  chassis.drive_distance(4.5); //move back a bit after scoring
  set_robot_dist_pos(75,2,2);
  wait(0.2,sec);
}

void go_to_goal(Point goal, float height){
  float x = goal.x;
  float y = goal.y;
  claw_in();
  cascade_to_height(height);

  float dx = x - chassis.get_X_position();
  float dy = y - chassis.get_Y_position();
  float angle_to_goal = atan2(dx, dy) * 180.0 / M_PI; //0 = +y, clockwise
  float distance_to_goal = hypot(dx, dy);

  chassis.turn_to_angle(angle_to_goal + 180); //claw is on the back, so point the back at the goal
 //put in height detection here

  //Distance from the robot's center to the goal's center when it stops.
  chassis.drive_distance(-(distance_to_goal - 9.2));
  wait(0.2, seconds);
}

void match_load_loop(Point goal, Point loader, float height, float time){
  while(time > 0) {
    get_from_loader(loader);
    wait(0.1,sec);
    score_on_goal(goal, height);
    time -= 10;
    height += 7;
    wait(0.1,sec);
  }
}

void get_from_loader(Point loader){
  float x = loader.x;
  float y = loader.y;
  Controller.rumble(".");
  if(x>0){
    vex::task cascade_task(cascade_to_ground_pickup);
    claw_arm_to_ground_pickup();
    claw_rightside_up();
    claw_out();
    go_to_pos_backwards(x-10.5, y, 270);
    chassis.drive_distance(-5);
    cascade_task.stop();
  }
  else{
    vex::task cascade_task(cascade_to_ground_pickup);
    claw_arm_to_ground_pickup();
    claw_rightside_up();
    claw_out();
    go_to_pos_backwards(x+10.5, y, 90);
    chassis.drive_distance(-5);
    cascade_task.stop();
  }
  wait(0.2, seconds);
  claw_in();
  wait(0.2, seconds);
  cascade_to_height(0.5);
  wait(0.1, seconds);
  chassis.drive_distance(6);
  cascade_to_height(3); 
  if(x>0){
  chassis.set_coordinates(x-13.5,y,chassis.get_absolute_heading());
  }
  else{
    chassis.set_coordinates(x+13.5,y,chassis.get_absolute_heading());
  }
  wait(0.1, seconds);
  set_robot_dist_pos(20,5,3);
  wait(0.1, seconds);
}

void score_on_goal(Point goal, float height){
  claw_in();
  cascade_to_height(height);

  float dx = goal.x - chassis.get_X_position();
  float dy = goal.y - chassis.get_Y_position();
  float dist = hypot(dx, dy);
  float angle_to_goal = atan2(dx, dy) * 180.0 / M_PI; 

  // angle adjustment for the claw offset
  float offset_angle = atan2(2, dist) * 180.0 / M_PI;

  chassis.turn_to_angle(angle_to_goal + 180.0 - offset_angle);
  // put in height detection here

  // Drive back so the claw (8.5" behind center) lands on the goal
  float drive_dist = dist - 10;
  chassis.drive_distance(-drive_dist);

  claw_arm_to_score();
  ClawArm.stop(hold);
  claw_arm_up();
  wait(0.3, seconds);
  claw_out();
  wait(0.4, seconds);
  claw_arm_stop();
  chassis.drive_distance(4.5); // move back a bit after scoring
  set_robot_dist_pos(75, 2, 2);
  wait(0.2, sec);
}

void go_to_pos_backwards(float x, float y, float heading){
  go_to_pos_backwards(x, y);
  chassis.turn_to_angle(heading);
}


void go_to_pos_backwards(float x, float y, float heading){
  go_to_pos_backwards(x, y);
  chassis.turn_to_angle(heading);
}

void go_to_pos_backwards(float x, float y){
  float dx = x - chassis.get_X_position();
  float dy = y - chassis.get_Y_position();
  float angle_to_goal = atan2(dx, dy) * 180.0 / M_PI; //0 = +y, clockwise
  float distance_to_goal = hypot(dx, dy);
  chassis.turn_to_angle(angle_to_goal+180); 
  chassis.drive_distance(-distance_to_goal); 
}