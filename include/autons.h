#pragma once
#include "JAR-Template/drive.h"

//non-auton 
class Drive;
extern Drive chassis;
void default_constants();

void AITest();
void drive_until_bump(float angle);
void distance_test();
void red_left_interaction_get_blocks();
void red_left_interaction_get_blocks_from_high();
void blue_left_interaction_get_blocks_from_high();
void blue_left_interaction();
int wait_unloader_down();
void go_to_RR_loader_interaction();
void go_to_BR_loader_interaction();
bool get_nearest_block();
