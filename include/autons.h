#pragma once
#include "JAR-Template/drive.h"

//non-auton 
class Drive;
extern Drive chassis;
void default_constants();

void drive_distance_pid(float distance);
void turn_to_angle_pid(float angle);
void drive_test();
void turn_test();
void swing_test();
void full_test();
void tank_odom_test();
void intake_block_in(int color);
void intake_stop();
void score_in_middle();
void score_in_high();
void score_in_low();
void intake_block_in();
void AITest();
void eject_block();
void go_to_red_low_goal();//
void go_to_blue_low_goal();//
void go_to_blue_mid_goal();//
void go_to_red_mid_goal();//
void kalman_test();
void park_in_red();//
void park_in_blue();//
void park_in_middle();
void go_to_RL_high_goal();//
void go_to_BR_high_goal();//
void go_to_BL_high_goal();//
void go_to_RR_high_goal();//
void go_to_RL_loader();//
void go_to_BR_loader();//
void go_to_BL_loader();//
void go_to_RR_loader();//
void unloader_up();
void unloader_down();
void move_in_square();
void step_1();
void step_2();
void step_3();
int color_sort_red();
int color_sort_blue();
void isolation(int color);
void auton_1();
void grab_from_stack(int color);
void unload_from_loader();