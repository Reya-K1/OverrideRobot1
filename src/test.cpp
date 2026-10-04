#include "vex.h"

//Drivetrain Tests
void test_go_to_center_goal(){
  //this is current drive position, so place robot at -24,-24 with a heading of 0
  chassis.set_coordinates(-24,-24,0);
  chassis.go_to_pos(center_goal_point.x, center_goal_point.y, 0);
}