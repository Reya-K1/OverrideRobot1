#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2000);
}

void go_to_RL_high_goal_iso(){
  vex::task s = vex::task(slow_score_task);
  go_to_pos_timeout(-get_MAP_HG_X_ABS() + 10,get_MAP_HG_Y_ABS());
  s.stop();
  intake_stop();
  //chassis.drive_distance(10, chassis.get_absolute_heading(),1000);
}

void go_to_red_mid_goal_iso(){
  vex::task cs = vex::task(color_sort_red_mid);
  go_to_pos(-24,24,135);
  wait(0.2,sec);
  cs.stop();
  chassis.drive_distance(12);
}

void go_to_red_mid_goal_iso_blue(){
  vex::task cs = vex::task(color_sort_red_mid);
  go_to_pos(-24,24,135);
  wait(0.2,sec);
  cs.stop();
  chassis.drive_distance(12);
}

void go_to_RL_loader_iso(){
  chassis.turn_to_point(-get_MAP_LOADER_X_ABS(),get_MAP_LOADER_Y_ABS()-0.5);
  chassis.drive_distance(hypot(-get_MAP_LOADER_X_ABS()-chassis.get_kalman_x_pos(),get_MAP_LOADER_Y_ABS()-0.5-chassis.get_kalman_y_pos()));
  chassis.drive_distance(4,chassis.get_absolute_heading(),6,6);
  chassis.drive_distance(-4);
  chassis.turn_to_angle(270);
}

void go_to_red_mid_goal_color_sort(){
  vex::task cs = vex::task(color_sort_red_high);
  color_sorter_piston_up();
  go_to_pos(-16.5,16.5);
  // chassis.turn_to_angle(135);
  // chassis.drive_distance(47,chassis.get_absolute_heading(),12,6);
  wait(0.2,sec);
  cs.stop();
  intake_stop();
  score_in_middle(100);
}

int slow_score_task(){
  wait(0.5,seconds);
  score_in_high(70);
  return(0);
}

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------

  void unload_from_loader_iso() {
    unloader_down();
    color_sorter_piston_down();
    chassis.drive_distance(9,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 1200);
    chassis.drive_with_voltage(8,8);
    wait(1.5,seconds);
    // chassis.drive_stop(hold);
    // chassis.drive_distance(-2, chassis.get_absolute_heading(), 400);
    // chassis.drive_distance(4, chassis.get_absolute_heading(), 500); //goes forward more so that the ramp is angled
    wait(1.5,seconds);

    //move back from the loader
    chassis.drive_distance(-10);
    unloader_up();
  }

  void isolation_red(){
    chassis.set_coordinates(-47, 14, 0); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(32,chassis.get_absolute_heading());
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_red_high);
    unload_from_loader_iso();
    colorSort1.stop();
    intake_stop();
    vex::task colorSort1a = vex::task(color_sort_red_mid);
    color_sorter_piston_up();
    wait(0.1,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,3);
    wait(0.1,seconds);
    color_sorter_piston_down();
    //score in high goal
    colorSort1a.stop();
    intake_stop();
    go_to_RL_high_goal_iso(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    score_in_high(100);
    wait(0.8,seconds);
    chassis.drive_distance(-16.5, chassis.get_absolute_heading(),12,6);
    chassis.set_coordinates(-48,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,0.1);
     //score in middle goal
    go_to_red_mid_goal_color_sort();
    score_in_middle(100);
  }

//works bc field corners are mirrored
  void isolation_blue(){
    chassis.set_coordinates(-49, 16, 0);
    go_to_RL_loader();
    vex::task colorSort1 = vex::task(color_sort_blue_high);
    unload_from_loader(); 
    wait(0.1,seconds);
    chassis.turn_to_angle(270);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,3);
    wait(0.1,seconds);
    intake_stop();
    colorSort1.stop();
    go_to_red_mid_goal_iso_blue();
    score_in_middle(100);
  }

