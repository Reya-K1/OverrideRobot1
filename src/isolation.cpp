#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2000);
}

void go_to_RL_high_goal_iso(){
  
  go_to_pos_timeout(-get_MAP_HG_X_ABS() + 8,get_MAP_HG_Y_ABS());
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

void go_to_pos_full_speed(float x, float y) {
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),12,6);
}

void go_to_red_mid_goal_no_cs(){
  color_sorter_piston_up();
  score_in_middle(70);
  RollerFrontBottom.stop();
  unloader_down();
  go_to_pos(-13,13);
  // chassis.turn_to_angle(135);
  // chassis.drive_distance(47,chassis.get_absolute_heading(),12,6);
  intake_stop();
}



int score_task_red(){
  vex::task cs = vex::task(color_sort_red_mid);
  wait(1.4,seconds);
  color_sorter_piston_up();
  cs.stop();
  intake_stop();
  score_in_high(100);
  wait(0.5,seconds);
  color_sorter_piston_down();
  return(0);
}

int score_task_blue(){
  vex::task cs = vex::task(color_sort_blue_mid);
  wait(1.4,seconds);
  color_sorter_piston_up();
  cs.stop();
  intake_stop();
  score_in_high(100);
  wait(0.5,seconds);
  color_sorter_piston_down();
  return(0);
}

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------

  void unload_from_loader_iso() {
    unloader_down();
    color_sorter_piston_down();

    chassis.drive_distance(9,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 600);
    chassis.drive_with_voltage(8,8);

    wait(0.5,seconds);
    // chassis.drive_stop(hold);
    chassis.drive_distance(-2, chassis.get_absolute_heading(), 350);
    chassis.drive_distance(4, chassis.get_absolute_heading(), 600); //goes forward more so that the ramp is angled
    wait(0.6,seconds);

    //move back from the loader
    chassis.drive_distance(-10,chassis.get_absolute_heading(),12,6);
    unloader_up();
  }

void score_in_middle_no_intake(float p = 100){
  RollerFrontTop.spin(reverse, p, percent);
  RollerFrontBottom.spin(reverse, 0, percent);
  RollerBackTop.spin(reverse, p, percent);
  FlexWheelAdjuster.spin(forward, p, percent);
}

  void isolation_red(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-47, 14, 0); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(33,chassis.get_absolute_heading(),12,6);
    
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_red_mid);
    unload_from_loader_iso();

    // ACTION: Go to high goal and score
    wait(0.6,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,3);
    colorSort1.stop();
    intake_stop();
    vex::task colorSort2 = vex::task(color_sort_red_mid);
    wait(0.3,seconds);
    //score in high goal
    colorSort2.stop();
    intake_stop();
    vex::task s = vex::task(score_task_red);
    go_to_RL_high_goal_iso(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    s.stop();
    intake_stop();
    score_in_high(100);
    wait(1,seconds);
    
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,100,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    // ACTION: Go to middle goal
    chassis.drive_distance(-16.5, chassis.get_absolute_heading(),12,6);
    chassis.set_coordinates(-47,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,0.1);
     //score in middle goal
    go_to_red_mid_goal_no_cs();
    intake_stop();
    score_in_middle(100);
    wait(2,seconds);
    // TEMP: Just for testing remove this.
    // chassis.drive_distance(-10, chassis.get_absolute_heading(), 1000);
  }

  /*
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
*/

//works bc field corners are mirrored
  void isolation_blue(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-47, 14, 0); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(33,chassis.get_absolute_heading(),12,6);
    
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_blue_high);
    unload_from_loader_iso();

    // ACTION: Go to high goal and score
    wait(0.6,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,3);
    colorSort1.stop();
    intake_stop();
    vex::task colorSort2 = vex::task(color_sort_blue_high);
    wait(0.1,seconds);
    //score in high goal
    colorSort2.stop();
    intake_stop();
    vex::task s = vex::task(score_task_blue);
    go_to_RL_high_goal_iso(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    s.stop();
    intake_stop();
    score_in_high(100);
    wait(0.9,seconds);
    
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,100,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    // ACTION: Go to middle goal
    chassis.drive_distance(-16.5, chassis.get_absolute_heading(),12,6);
    chassis.set_coordinates(-47,48,chassis.get_absolute_heading());
    set_robot_dist_pos(30,3,0.1);
     //score in middle goal
    go_to_red_mid_goal_no_cs(); //used for blue side as well
    intake_stop();
    score_in_middle(100);
    wait(2,seconds);
  }

void go_to_pos_slow(float x, float y, float heading){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),heading,6,6);
  chassis.turn_to_angle(heading);
}

void go_to_red_mid_goal_iso_simple(){
  vex::task cs = vex::task(color_sort_red_mid);
  go_to_pos_slow(-24,24,135);
  wait(0.2,sec);
  cs.stop();
  chassis.drive_distance(12);
}

void go_to_blue_mid_goal_iso_simple(){
  vex::task cs = vex::task(color_sort_blue_mid);
  go_to_pos_slow(-24,24,135);
  wait(0.2,sec);
  cs.stop();
  chassis.drive_distance(12);
}

void go_to_RL_high_goal_iso_simple(){
  
  go_to_pos_timeout(-get_MAP_HG_X_ABS()+7.5,get_MAP_HG_Y_ABS());
  intake_stop();
  //chassis.drive_distance(10, chassis.get_absolute_heading(),1000);
}

void drive_until_bump_close(float angle) {
  chassis.drive_with_voltage(3,3);
  
  // Allow time for motors to spin up so we don't trigger false positives
  wait(200, msec);

  bool bumping = false;
  
  while (!bumping) {
    if (LeftFront.current(amp) >= 1 || RightFront.current(amp) >= 1) {
      chassis.drive_stop(brake);
      //chassis.drive_distance(-5);
      chassis.turn_to_angle(angle);
      //chassis.drive_distance(4.5);
      bumping = true;
    }
    wait(20, msec);
  }
}

void isolation_red_simple(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-47, 14, 0); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(25,chassis.get_absolute_heading(),12,6);
    chassis.drive_distance(8,chassis.get_absolute_heading(),6,6);
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_red_mid);
    unload_from_loader_iso();

    // ACTION: Go to high goal and score
    wait(0.6,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos(35,3,3);
    wait(3,seconds);
    //score in high goal
    colorSort1.stop();
    intake_stop();
    vex::task s = vex::task(score_task_red);
    go_to_RL_high_goal_iso_simple(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    s.stop();
    intake_stop();
    score_in_high(100);
    wait(1.5,seconds);
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,100,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    wait(1,sec);
    intake_stop();
    wait(10,sec);
  }

void isolation_blue_simple(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-47, 14, 0); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(25,chassis.get_absolute_heading(),12,6);
    chassis.drive_distance(8,chassis.get_absolute_heading(),6,6);
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_blue_mid);
    unload_from_loader_iso();

    // ACTION: Go to high goal and score
    wait(0.6,seconds);
    chassis.set_coordinates(-49,48,chassis.get_absolute_heading());
    set_robot_dist_pos(35,3,3);
    wait(3,seconds);
    //score in high goal
    colorSort1.stop();
    intake_stop();
    vex::task s = vex::task(score_task_blue);
    go_to_RL_high_goal_iso_simple(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    s.stop();
    intake_stop();
    score_in_high(100);
    wait(1.5,seconds);
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,100,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    wait(1,sec);
    intake_stop();
    wait(10,sec);
  }