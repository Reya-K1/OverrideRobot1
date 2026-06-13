#include "vex.h"

void go_to_pos_timeout(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),2500);
}

void go_to_RL_high_goal_iso(){
  go_to_pos_timeout(-get_MAP_HG_X_ABS() + 9.9,get_MAP_HG_Y_ABS() + 1);
  intake_stop();
  //chassis.drive_distance(10, chassis.get_absolute_heading(),1000);
}

void go_to_RL_high_goal_iso_offset() {
  //Extra 0.5 inch offset to y axis for robolabs red field q49, remove for other fields
  go_to_pos_timeout(-get_MAP_HG_X_ABS() + 9.9,get_MAP_HG_Y_ABS() + 1 + 0.5);
  intake_stop();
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

void go_to_mid_goal_no_cs(){
  //score_in_middle(10);
  //RollerFrontBottom.stop();
  //unloader_down();
  go_to_pos(-42,42);
  // chassis.turn_to_angle(135);
  // chassis.drive_distance(47,chassis.get_absolute_heading(),12,6);
  intake_stop();
}

void go_to_mid_goal_awp(){
  color_sorter_piston_up();
  score_in_middle(20);
  go_to_pos(-15.5,15.5);
  intake_stop();
}

int mid_score_task_awp(){
  wait(0.2,seconds);
  intake_stop();
  //bring blocks down
  RollerBackTop.spin(forward,100,percent);
  RollerFrontBottom.spin(reverse,60,percent);
  wait(0.2,seconds);
  unloader_down();
  score_in_middle(20);
  wait(1.3,seconds);
  score_in_middle(100);
  return 0;
}

int score_task_blue(){
  vex::task cs = vex::task(color_sort_blue_mid);
  color_sorter_piston_up();
  wait(1.1,seconds);
  color_sorter_piston_down();
  wait(0.15,seconds);
  cs.stop();
  intake_stop();
  score_in_high(100);
  wait(0.2,seconds);
  return(0);
}

int score_task_red(){
  vex::task cs = vex::task(color_sort_red_mid);
  color_sorter_piston_up();
  wait(1.1,seconds);
  color_sorter_piston_down();
  wait(0.2,seconds);
  cs.stop();
  intake_stop();
  score_in_high(100);
  wait(0.2,seconds);
  return(0);
}

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------

  void unload_from_loader_iso() {
    unloader_down();
    //color_sorter_piston_down();
    chassis.drive_distance(9,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 600);
    chassis.drive_with_voltage(8,8);

    wait(0.5,seconds);
    // chassis.drive_stop(hold);
    chassis.drive_distance(-2, chassis.get_absolute_heading(), 350);
    chassis.drive_distance(4, chassis.get_absolute_heading(), 600); //goes forward more so that the ramp is angled
    wait(1.1,seconds);

    //move back from the loader
    chassis.drive_distance(-10,chassis.get_absolute_heading(),12,6);
  }

  void unload_from_loader_cb() {
    unloader_down();
    //color_sorter_piston_down();
    chassis.drive_distance(9.2,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 600);
    chassis.drive_with_voltage(8,8);
    wait(0.2,seconds);
    //chassis.set_heading(-90);
    wait(0.2,seconds);
    // // chassis.drive_stop(hold);
    chassis.drive_distance(-2, chassis.get_absolute_heading(), 350);
    chassis.drive_distance(4, chassis.get_absolute_heading(), 600); //goes forward more so that the ramp is angled
    wait(1.5,seconds);

    //move back from the loader
    chassis.drive_distance(-10,chassis.get_absolute_heading(),12,6);
  }

  void unload_from_loader_iso_long() {
    unloader_down();
    //color_sorter_piston_down();
    chassis.drive_distance(9,chassis.get_absolute_heading(),5,5,chassis.drive_settle_error, chassis.drive_settle_time, 600);
    chassis.drive_with_voltage(8,8);

    wait(0.5,seconds);
    // chassis.drive_stop(hold);
    chassis.drive_distance(-2, chassis.get_absolute_heading(), 350);
    chassis.drive_distance(4, chassis.get_absolute_heading(), 600); //goes forward more so that the ramp is angled
    wait(1,seconds);

    chassis.drive_distance(-2, chassis.get_absolute_heading(), 350);
    chassis.drive_distance(4, chassis.get_absolute_heading(), 600); //goes forward more so that the ramp is angled
    wait(0.5,seconds);

    //move back from the loader
    chassis.drive_distance(-12,chassis.get_absolute_heading(),12,6);
  }

void score_in_middle_no_intake(float p = 100){
  RollerFrontTop.spin(reverse, p, percent);
  RollerFrontBottom.spin(reverse, 0, percent);
  RollerBackTop.spin(reverse, p, percent);
  FlexWheelAdjuster.spin(forward, p, percent);
}

  void isolation_red(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-59, 17, 13); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(31.7,chassis.get_absolute_heading(),12,6);
    
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_red_high);
    unload_from_loader_cb();
    unloader_up();
    colorSort1.stop();
    intake_stop();
    // ACTION: Go to high goal and score
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,70,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    wait(0.4,seconds);
    RollerFrontBottom.stop();
    color_sorter_piston_up();
    vex::task colorSort2 = vex::task(color_sort_red_mid);
    chassis.set_coordinates(-49.5,47,chassis.get_absolute_heading());
    set_robot_dist_pos(30,4,4);
    wait(0.6,seconds);
    //score in high goal
    colorSort2.stop();
    intake_stop();
    vex::task s = vex::task(score_task_red);
    go_to_RL_high_goal_iso_offset(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    s.stop();
    intake_stop();
    vex::task score = vex::task(score_in_high_red);
    wait(1.15,seconds);
    score.stop();
    intake_stop();
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,100,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    //wait(0.2,seconds);
    // ACTION: Go to middle goal
    chassis.drive_distance(-16.5, chassis.get_absolute_heading(),12,6);
    wait(0.05,seconds);
    chassis.set_coordinates(-53,48.5,chassis.get_absolute_heading());
    set_robot_dist_pos(30,0.1,3);
    wait(0.05,seconds);

    //start to bring blocks up
    //score in middle goal
    // RollerBackTop.spin(forward,100,percent);
    // RollerFrontBottom.spin(reverse,50,percent);
    vex::task mid_score_task = vex::task(mid_score_task_awp);
    go_to_mid_goal_awp(); //used for blue side as well
    mid_score_task.stop();
    score_in_middle(100);
    //set_robot_dist_pos(50,1,1);
  }

//works bc field corners are mirrored
  void isolation_blue(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-59, 17, 13); 
    color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(31.7,chassis.get_absolute_heading(),12,6);
    
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_blue_high);
    unload_from_loader_cb();
    unloader_up();
    colorSort1.stop();
    intake_stop();
    // ACTION: Go to high goal and score
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,70,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    wait(0.4,seconds);
    RollerFrontBottom.stop();
    color_sorter_piston_up();
    vex::task colorSort2 = vex::task(color_sort_blue_mid);
    chassis.set_coordinates(-49.5,47,chassis.get_absolute_heading());
    set_robot_dist_pos(30,4,4);
    wait(0.6,seconds);
    //score in high goal
    colorSort2.stop();
    intake_stop();
    vex::task s = vex::task(score_task_blue);
    go_to_RL_high_goal_iso(); // includes moving color sort piston
    //go_to_pos(-35.5,50,90);
   // chassis.drive_distance(8);
    s.stop();
    intake_stop();
    vex::task score = vex::task(score_in_high_blue);
    wait(1.15,seconds);
    score.stop();
    intake_stop();
    RollerFrontTop.spin(reverse,100,percent);
    RollerBackTop.spin(forward,100,percent);
    RollerFrontBottom.spin(reverse,50,percent);
    //wait(0.2,seconds);
    // ACTION: Go to middle goal
    chassis.drive_distance(-16.5, chassis.get_absolute_heading(),12,6);
    wait(0.05,seconds);
    chassis.set_coordinates(-53,48.5,chassis.get_absolute_heading());
    set_robot_dist_pos(30,0.1,3);
    wait(0.05,seconds);

    //start to bring blocks up
    //score in middle goal
    // RollerBackTop.spin(forward,100,percent);
    // RollerFrontBottom.spin(reverse,50,percent);

    vex::task mid_score_task = vex::task(mid_score_task_awp);
    go_to_mid_goal_awp(); //used for blue side as well
    mid_score_task.stop();
    score_in_middle(100);
    //set_robot_dist_pos(50,1,1);
  }

int score_in_high_blue(){
  float p = 100;
  LowOpticalSensor.setLightPower(100,percent);
  while(true){
    //if red detected
    if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 340 || LowOpticalSensor.hue() < 10))){
      RollerBackTop.spin(reverse, p, percent);
      RollerFrontBottom.spin(forward, 0.2*p, percent);
      RollerFrontTop.spin(forward, p ,percent);
      FlexWheelAdjuster.spin(forward, p, percent);
      break;
    }
    else{ 
      RollerBackTop.spin(reverse, p, percent);
      RollerFrontBottom.spin(forward), p, percent;
      RollerFrontTop.spin(forward, p ,percent);
      FlexWheelAdjuster.spin(forward, p, percent);
    }
  wait(5,msec);
  }
  return(0);
} 

int score_in_high_red(){
  float p = 100;
  LowOpticalSensor.setLightPower(100,percent);
  while(true){
    //if blue detected
    if ((LowOpticalSensor.isNearObject() && (LowOpticalSensor.hue() > 200 && LowOpticalSensor.hue() < 240))){
      RollerBackTop.spin(reverse, p, percent);
      RollerFrontBottom.spin(forward, 0.2*p, percent);
      RollerFrontTop.spin(forward, p ,percent);
      FlexWheelAdjuster.spin(forward, p, percent);
    }
    else{ 
      RollerBackTop.spin(reverse, p, percent);
      RollerFrontBottom.spin(forward), p, percent;
      RollerFrontTop.spin(forward, p ,percent);
      FlexWheelAdjuster.spin(forward, p, percent);
    }
  wait(5,msec);
  }
  return(0);
} 


void go_to_pos_slow(float x, float y){
  odom_constants();
  chassis.turn_to_point(x,y);
  chassis.drive_distance(hypot(x-chassis.get_kalman_x_pos(),y-chassis.get_kalman_y_pos()),chassis.get_absolute_heading(),5,6);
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
  
  go_to_pos_timeout(-get_MAP_HG_X_ABS()+6.5,get_MAP_HG_Y_ABS()+0.5);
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
    wait(10,sec);
  }

void isolation_red_middle(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-59, 17, 13); 
    //color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(30.7,chassis.get_absolute_heading(),12,6);
    
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_red_high);
    unload_from_loader_iso_long();

    //set positioning
    wait(0.1,seconds);
    chassis.set_coordinates(-51.5,47.5,chassis.get_absolute_heading()); //should be -47, 47 but adjusting bc not aligning w/ goal
    //set_robot_dist_pos(30,4,3);
    color_sorter_piston_down();

    // ACTION: Go to middle goal
   

    //start to bring blocks up
    // RollerFrontTop.spin(forward,100,percent);
    // RollerBackTop.spin(reverse,100,percent);
    // RollerFrontBottom.spin(forward,50,percent);

    go_to_mid_goal_no_cs(); //used for blue side as well
    colorSort1.stop();
    intake_stop();
    score_in_middle(35);
    color_sorter_piston_up();
    go_to_pos_slow(-16.5, 16.5);
    score_in_middle(100);
    wait(2,seconds);

  }

void isolation_blue_middle(){
    // ACTION: Go and knock off the stack
    chassis.set_coordinates(-59, 17, 13); 
    //color_sorter_piston_down();

    //unload from loader
    unloader_down(); //unloader down before knocking over 2-stack so the blocks don't get stuck under unloader
    chassis.drive_distance(30.7,chassis.get_absolute_heading(),12,6);
    
    // ACTION: Unload the blocks from the loader
    chassis.turn_to_angle(-90);
    vex::task colorSort1 = vex::task(color_sort_blue_high);
    unload_from_loader_iso_long();

    //set positioning
    wait(0.1,seconds);
    chassis.set_coordinates(-51.5,47.5,chassis.get_absolute_heading()); //should be -47, 47 but adjusting bc not aligning w/ goal
    //set_robot_dist_pos(30,4,3);
    color_sorter_piston_down();

    // ACTION: Go to middle goal
   

    //start to bring blocks up
    // RollerFrontTop.spin(forward,100,percent);
    // RollerBackTop.spin(reverse,100,percent);
    // RollerFrontBottom.spin(forward,50,percent);

    go_to_mid_goal_no_cs(); //used for blue side as well
    colorSort1.stop();
    intake_stop();
    score_in_middle(35);
    color_sorter_piston_up();
    go_to_pos_slow(-16.5, 16.5);
    score_in_middle(100);
    wait(2,seconds);


}