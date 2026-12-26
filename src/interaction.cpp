#include "vex.h"
#include "isolation.h"
#include "interaction.h"

void red_loader_interaction() {
  // //Go to loader from behind red goal
  // claw.out();
  // go_to_pos_timeout(bottom_left_loader_point.x + 15, bottom_left_loader_point.y);

  // //Line up so that the back of robot facing the loader
  // chassis.turn_to_point(bottom_left_loader_point.x, bottom_left_loader_point.y);
  // chassis.turn_to_angle(chassis.get_absolute_heading() + 180);

  // wait(1, seconds);
  // claw.in();
  // wait(200, msec);

  // //Raise cascade if needed + go to red goal + line up with correct height
  // chassis.drive_distance(6); // pull away from the loader
  // cascade_to_height(5); // later create constants for different pin heights for goal (this is a sample height)
  // go_to_pos_timeout(red_goal_point.x, red_goal_point.y - 15);
  // chassis.turn_to_point(red_goal_point.x, red_goal_point.y);
  // chassis.turn_to_angle(chassis.get_absolute_heading() + 180);

  // //Open claw + back up + cascade down
  // claw.out();
  // wait(300, msec);
  // chassis.drive_distance(6);
  // cascade_to_height(0);

}