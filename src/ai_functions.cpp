/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Copyright (c) Innovation First 2023 All rights reserved.                */
/*    Licensed under the MIT license.                                         */
/*                                                                            */
/*    Module:     ai_functions.cpp                                            */
/*    Author:     VEX Robotics Inc.                                           */
/*    Created:    11 August 2023                                              */
/*    Description:  Helper movement functions for VEX AI program              */
/*                                                                            */
/*----------------------------------------------------------------------------*/


#include "vex.h"
#include "ai_functions.h"
#include <string>
#include <iostream>

using namespace vex;


// Calculates the distance to the coordinates from the current robot position
double distanceTo(double target_x, double target_y){
    double distance = sqrt(pow((target_x - GPSSensor.xPosition(vex::distanceUnits::cm)), 2) + pow((target_y - GPSSensor.yPosition(vex::distanceUnits::cm)), 2));
    return distance;
}

// Calculates the bearing to drive to the target coordinates in a straight line aligned with global coordinate/heading system.
double calculateBearing(double currX, double currY, double targetX, double targetY) {
    // Calculate the difference in coordinates
    double dx = targetX - currX;
    double dy = targetY - currY;

    // Calculate the bearing in radians
    double bearing_rad = atan2(dy, dx);

    // Convert to degrees
    double bearing_deg = bearing_rad * 180 / M_PI;

    // Normalize to the range 0 to 360
    if (bearing_deg < 0) {
        bearing_deg += 360;
    }

    // Convert from mathematical to navigation coordinates
    bearing_deg = fmod(90 - bearing_deg, 360);
    if (bearing_deg < 0) {
        bearing_deg += 360;
    }

    return bearing_deg;
}


// Method that moves to a given (x,y) position and a desired target theta to finish movement facing
void moveToPosition(double target_x, double target_y, double target_theta = -1) {
    // Calculate the angle to turn to face the target
    double initialHeading = calculateBearing(chassis.get_kalman_x_pos(), chassis.get_kalman_y_pos(), target_x, target_y);
    // Turn to face the target
    //turnTo(intialHeading, 3, 10);
    chassis.turn_to_angle(initialHeading,1.5);
    double distance = distanceTo(target_x, target_y);
    // Move to the target, only 30% of total distance to account for error
    chassis.drive_distance(distance*0.3, initialHeading,4,4);
    // Recalculate the heading and distance to the target
    double heading = calculateBearing(chassis.get_kalman_x_pos(), chassis.get_kalman_y_pos(), target_x, target_y);
    //turnTo(heading, 3, 10);
    chassis.turn_to_angle(heading,3);
    distance = distanceTo(target_x, target_y);
    // Move to the target, completing the remaining distance
    chassis.drive_distance(distance, heading, 3, 3);
    // // Turn to the final target heading if specified, otherwise use current heading
    // if (target_theta == -1){
    //     target_theta = chassis.get_kalman_heading();
    // }
    //turnTo(target_theta, 2, 10);
    chassis.turn_to_angle(target_theta,1.2);
}

// Function to find the target object based on type and return its record
DETECTION_OBJECT findTarget(OBJECT type){
    DETECTION_OBJECT target;
    static AI_RECORD local_map;
    jetson_comms.get_data(&local_map);
    double lowestDist = 1000000;
    // Iterate through detected objects to find the closest target of the specified type
    for(int i = 0; i < local_map.detectionCount; i++) {
        double distance = distanceTo(local_map.detections[i].mapLocation.x, local_map.detections[i].mapLocation.y);
        if (distance < lowestDist && local_map.detections[i].classID == (int) type) {
            target = local_map.detections[i];
            lowestDist = distance;
        }
    }
    return target;
}

int numObjects(){
    static AI_RECORD local_map;
    jetson_comms.get_data(&local_map);
    return local_map.detectionCount;
}

// Function to drive to an object based on detection
void goToObject(OBJECT type){
    DETECTION_OBJECT target = findTarget(type);
    // If no target found, turn and try to find again
    if (target.mapLocation.x == 0 && target.mapLocation.y == 0){
        //Drivetrain.turnFor(45, rotationUnits::deg, 50, velocityUnits::pct);
        chassis.turn_to_angle(45);
        wait(2,seconds);
        chassis.drive_stop(hold);
        target = findTarget(type);
    }
    // Move to the detected target's position
    moveToPosition(target.mapLocation.x*100, target.mapLocation.y*100);
}

double distFromStack() {  
    static AI_RECORD local_map;
    jetson_comms.get_data(&local_map);
    DETECTION_OBJECT nearestHighBlock = local_map.detections[0];
    for(int i = 0; i < local_map.detectionCount; i++) {
        int counter = 0;
        double currentX = local_map.detections[i].mapLocation.x;
        double currentY = local_map.detections[i].mapLocation.y;
        for(int j = 0; j < local_map.detectionCount; j++) {
            if(currentX >= local_map.detections[j].mapLocation.x-0.05 && currentX <= local_map.detections[j].mapLocation.x+0.05 &&
                currentY >= local_map.detections[j].mapLocation.y-0.05 && currentY <= local_map.detections[j].mapLocation.y+0.05 && j != i){
                counter++;
                if(local_map.detections[j].mapLocation.z > nearestHighBlock.mapLocation.z && local_map.detections[j].depth < nearestHighBlock.depth){
                    nearestHighBlock = local_map.detections[j];
                }
                if(counter >= 2){
                   return nearestHighBlock.depth;
                }
            }
        }

    }
   return -1;
}


void goToGoal() {
    int closestGoalX = 0;
    int closestGoalY = 0;
    int heading = 0;

    if (distanceTo(122, 0) < distanceTo(-122, 0)) {
        closestGoalX = 122;
        heading = 90;
    } else {
        closestGoalX = -122;
        heading = 270;
    }
    if (distanceTo(0, 122) < distanceTo(0, -122)) {
        closestGoalY = 122;
    } else {
        closestGoalY = -122;
    }

    moveToPosition(closestGoalX, closestGoalY, heading);

}