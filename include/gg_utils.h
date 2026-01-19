
 enum class GGColor {
            Unknown   = 0,
            Red = 1,
            Blue = 2
        };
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
void score_in_middle_slow();
void score_in_high();
void score_in_high_slow();
void score_in_low();
void intake_block_in();

void eject_block();
void go_to_red_low_goal();//
void go_to_blue_low_goal();//
void go_to_blue_mid_goal();//
void go_to_red_mid_goal();//
void go_to_red_mid_goal_color_sort();
void go_to_red_mid_goal_iso_blue();
void go_to_red_low_goal_no_turn();//
void go_to_blue_low_goal_no_turn();//
void go_to_blue_mid_goal_no_turn();//
void go_to_red_mid_goal_no_turn();//

void park_in_red();//
void park_in_blue();//
void go_to_pos(float x, float y, float heading);
void go_to_pos(float x, float y);
void go_to_RL_high_goal();//
void go_to_RL_high_goal_iso();
void go_to_BR_high_goal();//
void go_to_BL_high_goal();//
void go_to_RR_high_goal();//
void go_to_RL_loader();//
void go_to_RL_loader_iso();
void go_to_RL_loader_iso_blue();
void go_to_BR_loader();//
void go_to_BL_loader();//
void go_to_RR_loader();//
void unloader_up();
void unloader_down();
void color_sorter_piston_up();
void color_sorter_piston_down();
void move_in_square();
bool robot_in_range(float x, float y, float dist);

int color_sort_mid();
int color_sort_blue_mid();
int color_sort_red_mid();
int color_sort_red_high();
int color_sort_blue_high();

void grab_from_stack(int color);
void unload_from_loader(bool end_with_unloader_up);
void set_robot_dist_pos();
void set_robot_dist_pos_loader();
void set_robot_dist_pos_goal();
void set_robot_dist_pos_low_range();

bool isColor(GGColor color);