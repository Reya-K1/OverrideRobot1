#pragma once
#include "JAR-Template/drive.h"

//non-auton 
class Drive;
extern Drive chassis;
void default_constants();

void AITest();
void drive_until_bump(float angle);
void distance_test();
int wait_unloader_down();
void go_to_RR_loader_interaction();
void go_to_BR_loader_interaction();
bool get_nearest_block();
void other_side_interaction_red();
void other_side_interaction_blue();
void score_unloader_interaction_red();
void score_unloader_interaction_blue();
void unload_guard_goal_blue();
int color_sort_blue_hunt();

int lookOnBlueSide();
int lookForRedOnBlueSide();
int lookOnRedSide();
int lookForBlueOnRedSide();

void only_guard_goal_blue();
void only_guard_goal_red();
void unload_guard_goal_red();
void unload_guard_goal_red();
void go_to_guard_goal_blue();
void go_to_guard_goal_red();

void unload_from_loader_slow();
void go_to_red_mid_goal_interaction_offset();
void go_to_blue_mid_goal_interaction_offset();
void go_to_blue_mid_goal_interaction_unloader_up();
void go_to_red_mid_goal_interaction_unloader_up();
void go_to_blue_low_goal_interaction();
void go_to_red_low_goal_interaction();
void checkCoordinatesWithGPS();
void go_to_pos_unless_bump(float x, float y, float h);

int get_blue_blocks(int xMin, int xMax, int yMin, int yMax);
int get_red_blocks(int xMin, int xMax, int yMin, int yMax);
bool isBlockReachable(float bx, float by, int minX, int maxX, int minY, int maxY);

void score_low_goal_interaction_red();
void score_low_goal_interaction_blue();
void score_low_goal_only_low_interaction_red();
void score_low_goal_only_low_interaction_blue();
