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
#include <cmath>


// ---------------------------------------------------------------------------
// Accessors
// ---------------------------------------------------------------------------

/**
 * @brief Returns the pins currently stacked on every goal.
 * @return Map from goal location to its pin colors, ordered bottom to top.
 *         A goal with no pins maps to an empty vector.
 */
PinMap getPinsPerGoal();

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
 * @return Position of the nearest other robot.
 */
Point getNearestRobotPosition();


// ---------------------------------------------------------------------------
// Cascade lift
// ---------------------------------------------------------------------------

/**
 * @brief Raises or lowers the cascade lift to its scoring height.
 * @note Blocks until the lift reaches the target height.
 */
void cascade_to_height();

// ---------------------------------------------------------------------------
// Intake
// ---------------------------------------------------------------------------

/**
 * @brief Spins the intake inward to pull a game element into the robot.
 */
void intake_in();

/**
 * @brief Runs the intake outward to push a game element out of the robot.
 */
void intake_out();

/**
 * @brief Releases the held game element into the goal.
 * @pre The robot is aligned with a goal and the lift is at scoring height.
 */
void outtake();

// ---------------------------------------------------------------------------
// Claw
// ---------------------------------------------------------------------------

/**
 * @brief Raises the claw arm to its up position.
 */
void claw_arm_up();

/**
 * @brief Lowers the claw arm to its down position.
 */
void claw_arm_down();

/**
 * @brief Closes the claw to grip a game element.
 */
void claw_in();

/**
 * @brief Opens the claw to release a game element.
 */
void claw_out();

//Testing scenarios


