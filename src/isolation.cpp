#include "vex.h"

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------
void isolation_red(){

    //start at corner right side
    // vex::task ColorSort = vex::task(color_sort_red);

    //make the stack of 2 fall
    chassis.drive_distance(34);
    
    // ColorSort.stop();
    //vex::task colorSort = vex::task(color_sort_red_high);
    //drive backwards and unload from loader
    // chassis.drive_distance(-15);
    chassis.turn_to_angle(-90);
    unload_from_loader();
    Brain.Screen.print("Going to score in high goal");

    //score in high goal
    chassis.turn_to_angle(88);
    chassis.drive_distance(16, chassis.get_absolute_heading(), 1000);
    //colorSort.stop();
    score_in_high();
    wait(4,seconds);
    chassis.drive_distance(-16);
    chassis.turn_to_angle(135);
    chassis.drive_distance(49);
    score_in_middle();
    
  }

void isolation(int color){
  //start with wheel touching corner of parking zone

  grab_from_stack(color);
  
  // TODO: Add code to go to loader 1

}

void test_isolation_red(){

    intake_block_in();
    //start at corner right side

    //make the stack of 2 fall
    chassis.drive_distance(34);
    
    // Go to the loader
    chassis.turn_to_angle(-90);
    unload_from_loader();
    

    
  }

  void new_isolation_red(){
    chassis.set_coordinates(-49, 16, 0);
    score_in_low();
    go_to_RL_loader();
    vex::task colorSort1 = vex::task(color_sort_red_high);
    unload_from_loader_modified();
    wait(0.1,seconds);
    chassis.turn_to_angle(270);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos_low_range();
    wait(0.1,seconds);
    intake_stop();
    colorSort1.stop();
    // score_in_high_slow();
    // go_to_RL_high_goal_iso();
    // score_in_high();
    // wait(1.1,seconds);
    // chassis.drive_distance(-4);
    go_to_red_mid_goal_iso();
    score_in_middle();
  }