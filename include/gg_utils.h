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
void bot_left_goal_height(); 
void top_left_goal_height();
void bot_right_goal_height();
void top_right_goal_height();

//Color sort functions (must be used in a task)


//Other util functions
bool robot_in_range(float x, float y, float dist);
void set_robot_dist_pos(float maxDist, float xRange, float yRange);

//Basic go to pos functions (no turning, fast driving)
void go_to_pos(float x, float y, float heading, float velocity);

//Testing scenarios
void square_test();
void intake_and_score_test();
void turn_test();
