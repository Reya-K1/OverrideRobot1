//Intake and scoring functions
void intake_stop();
void score_in_middle(float p);
void score_in_high(float p);
void score_in_low(float p);
void score_in_middle();
void score_in_high();
void score_in_low();
void intake_block_in();

//Accessor_functions
float get_MAP_LOADER_Y_ABS();
float get_MAP_LOADER_X_ABS();
float get_MAP_HG_Y_ABS();
float get_MAP_HG_X_ABS();
void odom_constants();

//Color sort functions (must be used in a task)
int color_sort_red_mid();
int color_sort_blue_mid();
int color_sort_red_mid();
int color_sort_red_high();
int color_sort_blue_high();

//Other util functions
void unloader_up();
void unloader_down();
void color_sorter_piston_down();
void color_sorter_piston_up();
void unload_from_loader();
void unload_from_loader_with_mesh();
void unload_from_first_loader_with_mesh();
bool robot_in_range(float x, float y, float dist);
void set_robot_dist_pos(float maxDist, float xRange, float yRange);

//Basic go to pos functions (no turning, fast driving)
void go_to_pos(float x, float y, float heading);
void go_to_pos_slow(float x, float y, float heading);
void go_to_pos(float x, float y);
void go_to_pos_fast(float x, float y, float heading);
void go_to_pos_fast(float x, float y);

void go_to_red_low_goal();
void go_to_blue_low_goal();
void go_to_blue_mid_goal();
void go_to_red_mid_goal();

void go_to_RL_high_goal();
void go_to_BR_high_goal();
void go_to_BL_high_goal();
void go_to_RR_high_goal();

void go_to_RL_loader();
void go_to_BR_loader();
void go_to_BL_loader();
void go_to_RR_loader();

//Testing:
void move_in_square();


