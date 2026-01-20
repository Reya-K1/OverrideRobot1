#include "vex.h"

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------

  void isolation_red(){
    chassis.set_coordinates(-49, 16, 0); 
    color_sorter_piston_down();
    
    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    go_to_RL_loader();
    vex::task colorSort1 = vex::task(color_sort_red_high);
    unload_from_loader(true); //puts unloader up at end
    wait(0.1,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos_low_range();
    wait(0.1,seconds);

    //score in high goal
    go_to_RL_high_goal();
    intake_stop();
    colorSort1.stop();
    color_sorter_piston_up();
    wait(0.3,seconds);
    color_sorter_piston_down();
    wait(0.3,seconds);
    chassis.drive_distance(8);
    score_in_high();
    wait(10,seconds);

    //score in middle goal
    go_to_red_mid_goal_color_sort();
    score_in_middle();
  }

//works bc field corners are mirrored
  void isolation_blue(){
    chassis.set_coordinates(-49, 16, 0);
    go_to_RL_loader();
    vex::task colorSort1 = vex::task(color_sort_blue_high);
    unload_from_loader(false); //does not put unloader up at end
    wait(0.1,seconds);
    chassis.turn_to_angle(270);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos_low_range();
    wait(0.1,seconds);
    intake_stop();
    colorSort1.stop();
    go_to_red_mid_goal_iso_blue();
    score_in_middle();
  }