/**
 * @file gg_utils.h
 * @brief Field-state accessors, decision helpers and scoring-mechanism commands.
 *
 * Two groups of functions:
 *  - field_ai: reads sensors and tracked state and returns data; moves nothing.
 *  - scoring:  drives the cascade lift, intake and claw hardware.
 */
#pragma once

#include "gg_types.h"
#include "game_constants.h"
#include "ai_jetson.h"
#include <cmath>

// ---------------------------------------------------------------------------
// Accessors
// ---------------------------------------------------------------------------

/**
 * @brief Returns the pins currently stacked on every goal the camera can see.
 * @return Map from goal location to its pin colors, ordered bottom to top.
 *         A goal in view with no pins maps to an empty vector. A goal that was
 *         out of view is left out of the map, so check with find()/count().
 * @note Blocks for about 0.5 s while it collects frames; call it while stopped.
 */
PinMap getPinsPerGoal();

/**
 * @brief Converts a camera detection's location to field coordinates (inches).
 *        Without GPS the Jetson reports locations relative to the camera, which sits
 *        at the robot's center facing backwards.
 * @param loc          Detection location from the Jetson (meters, relative to the camera).
 * @param robotX       Robot field x in inches (from odometry).
 * @param robotY       Robot field y in inches (from odometry).
 * @param robotHeading Robot heading in degrees, 0 = +y, clockwise (from odometry).
 */
Point cameraToField(const MAP_DETECTION& loc, double robotX, double robotY, double robotHeading);

/**
 * @brief The math behind getPinsPerGoal(), run on frames you pass in.
 *        Split out so it can be tested with made-up frames.
 * @param frames       Camera frames, each one distinct. Object locations are relative to the camera (no GPS).
 * @param count        Number of frames.
 * @param robotX       Robot field x in inches (from odometry).
 * @param robotY       Robot field y in inches (from odometry).
 * @param robotHeading Robot heading in degrees, 0 = +y, clockwise (from odometry).
 */
PinMap pinsFromFrames(const AI_RECORD frames[], int count, double robotX, double robotY, double robotHeading);

// ---------------------------------------------------------------------------
// Live field map (goal index = position in goal_points[])
// ---------------------------------------------------------------------------

/// A goal sighting older than this is wiped from the field map.
const unsigned long FIELD_MAP_STALE_MS = 5000;

/**
 * @brief Keeps the field map up to date from the camera. Never returns, so
 *        start it in its own thread: `thread fieldMapThread(field_map_task);`
 * @note A goal only updates while the robot holds still for ~0.7 s with the
 *       goal in the camera's view; frames taken while moving are thrown away.
 */
void field_map_task();

/**
 * @brief Pins on every goal seen in the last FIELD_MAP_STALE_MS.
 * @return Same format as getPinsPerGoal(); stale or never-seen goals are left out.
 *         Doesn't block, so it's safe to call from a control loop.
 */
PinMap getFieldMap();

/// true if the goal was seen in the last FIELD_MAP_STALE_MS.
bool goalIsFresh(int goalIndex);

/// Milliseconds since the goal was last seen, or -1 if it's stale / never seen.
int goalAgeMs(int goalIndex);

/// Where to park so the camera can see a goal.
struct ViewPose {
    float x, y;      ///< Field position, inches
    float heading;   ///< Robot heading, degrees (camera faces backwards, so this points away from the goal)
    bool ok;         ///< false if no reachable spot has a clear view
};

/**
 * @brief Finds the closest reachable spot with a clear camera view of a goal.
 *        Tries points on circles around the goal, skipping ones that are off
 *        the field, in a goal/loader zone, on another robot, or whose line of
 *        sight to the goal passes through another goal or robot.
 */
ViewPose goal_view_pose(int goalIndex);

/**
 * @brief If the goal is stale, drives to goal_view_pose() and waits for the
 *        field map to see it.
 * @return true if the goal is fresh in the field map afterwards.
 */
bool go_see_goal(int goalIndex);

/**
 * @brief Returns the current color of every toggle on the field.
 * @return Map from toggle location to its color.
 */
ToggleMap getAllToggleColors();

/**
 * @brief Reads the color of the toggle in front of the robot's color sensor.
 * @pre The robot is positioned so the sensor faces a toggle.
 * @return The detected toggle color.
 */
OverrideColor getToggleColor();

/**
 * @brief Returns the positions of all four robots.
 * @return Array indexed by RobotIndex: [SELF, PARTNER, OPPONENT_1, OPPONENT_2].
 */
RobotPositions getAllRobotPositions();

/**
 * @brief Reports what the robot is currently holding.
 * @return A RobotLoad with the cup state and the held pin's color, if any.
 */
RobotLoad getCurrentLoad();

// ---------------------------------------------------------------------------
// Nearest-object queries (distances measured from this robot's position)
// ---------------------------------------------------------------------------

/**
 * @brief Finds the pin closest to this robot.
 * @return Location of the nearest pin.
 */
Point getNearestPinLocation();

/**
 * @brief Finds the goal closest to this robot.
 * @return Location of the nearest goal.
 */
Point calculateNearestGoalLocation();

/**
 * @brief Finds the toggle closest to this robot.
 * @return Location of the nearest toggle.
 */
Point calculateNearestToggleLocation();


/**
 * @brief Finds the other robot (partner or opponent) closest to this robot.
 * @note This robot's own position is excluded.
 * @return Position of the nearest other robot.
 */
Point getNearestRobotPosition();

//Goes to a coordinate on the field with x, y in inches. Ends up at desired heading in degrees.
  //@param x x coordinate in inches
  //@param y y coordinate in inches
  //@param heading heading in degrees from starting heading
  //@param velocity velocity out of 12
  bool go_to_pos(float x, float y, float heading, float velocity, float xBuffer, float yBuffer);
//Goes to a coordinate on the field with x, y in inches. Ends up at desired heading in degrees.
  //@param x x coordinate in inches
  //@param y y coordinate in inches
  bool go_to_pos(float x, float y, float velocity);

  void set_robot_dist_pos(float maxDist, float xRange, float yRange);

// ---------------------------------------------------------------------------
// Cascade lift
// ---------------------------------------------------------------------------
void cascade_up();
void cascade_stop();
void cascade_down();

/**
 * @brief Raises or lowers the cascade lift to its scoring height.
 * @note Blocks until the lift reaches the target height.
 */
void cascade_to_height(float height);
void cascade_setup_start_of_game();

int cascade_to_intake_pickup();
int cascade_to_ground_pickup();

// ---------------------------------------------------------------------------
// Intake
// ---------------------------------------------------------------------------
void intake_in();
void intake_stop();
/**
 * @brief Spins the intake inward to pull a game element into the robot.
 */
void roller_in();
/**
 * @brief Runs the intake outward to push a game element out of the robot.
 */
void roller_out();
/**
 * @brief Releases the held game element into the goal.
 * @pre The robot is aligned with a goal and the lift is at scoring height.
 */
void outtake();

void intake_spin(bool direction, double velocity);
// ---------------------------------------------------------------------------
// Claw
// ---------------------------------------------------------------------------

/**
 * @brief Raises the claw arm to its up position.
 */
void claw_arm_up();
void claw_arm_up_angle();
/**
 * @brief Lowers the claw arm to its down position.
 */
void claw_arm_down();

void claw_arm_stop();

/**
 * @brief Closes the claw to grip a game element.
 */
void claw_in();

/**
 * @brief Opens the claw to release a game element.
 */
void claw_out();

void claw_rightside_up();
void claw_upside_down();
int claw_arm_to_score();
int claw_arm_to_intake_pickup();
int claw_arm_to_ground_pickup();
void arm_to_angle(float target_angle);
void arm_to_angle(float target_angle, float percent_velocity);

//Testing scenarios
void odom_constants();

void claw_spin(bool direction, double velocity);

void close_claw();

/* goes to position, does not count obstacles */
void go_to_pos_iso(float x, float y);
void go_to_pos_iso(float x, float y, float heading);
void go_to_pos_iso(float x, float y, float heading, float voltage);

/* goes to position, does not count obstacles */
void go_to_pos_backwards(float x, float y);
void go_to_pos_backwards(float x, float y, float heading);

void print_robot_pos();

//Toggles
void spin_toggle_until_color(Point toggle, OverrideColor color);
bool toggleIsColor(Point toggle, OverrideColor color);
int toggleSnapshot(const aivision::colordesc& desc, Point expected);

//Interaction
void get_from_loader(Point toggle);
void match_load_loop(Point goal, Point loader, float height, float time);
void score_on_goal(Point goal, float height);
void go_to_goal(Point goal, float height);