//Intake and scoring functions
void intake_stop();
void intake_in();
void cascade_down();
void cascade_stop();
void cascade_to_height(float height);
void cascade_up();
void claw_arm_up();
void claw_arm_down();
void claw_in();
void claw_out();

//Accessor_functions
void odom_constants();

//Color sort functions (must be used in a task)


//Other util functions
bool robot_in_range(float x, float y, float dist);
void set_robot_dist_pos(float maxDist, float xRange, float yRange);

//Basic go to pos functions (no turning, fast driving)
void go_to_pos(float x, float y, float heading);
void go_to_pos_slow(float x, float y, float heading);
void go_to_pos(float x, float y);
void go_to_pos_fast(float x, float y, float heading);
void go_to_pos_fast(float x, float y);

//Testing:
void move_in_square();