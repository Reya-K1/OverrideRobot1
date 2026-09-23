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

//
// double[] get_bot_left_goal(); 
// double[] get_top_left_goal(); 
// double[] get_bot_right_goal(); 
// double[] get_top_right_goal(); 

//Color sort functions (must be used in a task)


//Other util functions
bool robot_in_range(float x, float y, float dist);


//Testing scenarios
void square_test();
void intake_and_score_test();
void turn_test();
