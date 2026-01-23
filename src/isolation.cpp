#include "vex.h"

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------

  void unload_from_loader_iso(bool c) {
    unloader_down();
    color_sorter_piston_down();
    chassis.drive_distance(19.5,chassis.get_absolute_heading(),6,6,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
    chassis.drive_with_voltage(6,6);
    // chassis.drive_distance(2, chassis.get_absolute_heading(), 50, 12, chassis.drive_settle_error, chassis.drive_settle_time, 1000);
    wait(1.5,sec);

    //move back from the loader
    chassis.drive_distance(-10);
    // if(end_with_unloader_up) {
    unloader_up();

  }

  void isolation_red(){
    chassis.set_coordinates(-47, 14, 0); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(34,chassis.get_absolute_heading(),12,7);
    chassis.turn_to_angle(-90,12);
    vex::task colorSort1 = vex::task(color_sort_red_high);
    unload_from_loader(true); //puts unloader up at end
    wait(0.1,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos_low_range();
    wait(0.1,seconds);

    //score in high goal
    unloader_up();
    intake_stop();
    colorSort1.stop();
    go_to_RL_high_goal_iso(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    score_in_high();
    wait(2,seconds);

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