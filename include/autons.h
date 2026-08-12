#pragma once
#include "JAR-Template/drive.h"

//non-auton 
class Drive;
extern Drive chassis;
void default_constants();

void drive_until_bump(float angle);
void distance_test();

void checkCoordinatesWithGPS();
void go_to_pos_unless_bump(float x, float y, float h);
