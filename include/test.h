//Drivetrain testing
void square_test();
void turn_test();
void test_go_to_center_goal();
void test_go_to_blue_goal();
void test_go_to_red_goal();
void test_go_to_neutral_blue_goal();
void test_go_to_neutral_red_goal();
void show_and_tell();

//Intake and claw testing
void intake_and_score_test();

//Cascade testing

//Pin map testing (no camera needed)
void pin_map_test();
void pin_map_live_test();   // needs the camera; run in its own thread

//Camera testing (needs the camera; run in its own thread)
void seen_objects_test();

//Robot Link testing
void robot_link_test();