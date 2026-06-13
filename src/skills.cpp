#include "vex.h"

extern const float skills_turn_settle_time = 150;
extern const float skills_turn_timeout = 2500;
extern const float skills_drive_settle_time = 150;

//Come out of park zone, unload first loader and knock stack into bullseye
void step_1() { //safe skills

  // ACTION: Come out of park zone
  float startAngle = 270;
  chassis.set_heading(startAngle);
  chassis.drive_distance(-25); //out of park
  chassis.turn_to_angle(startAngle);
  chassis.set_coordinates(-41,0,chassis.get_absolute_heading());
  set_robot_dist_pos(75,3,3);
  chassis.drive_distance(3);

  // ACTION: Go to RR stack and knock it off
  chassis.turn_to_angle(180);
  chassis.drive_distance(35);
  chassis.drive_distance(6,chassis.get_absolute_heading(), 6,6);
  chassis.drive_distance(-6);
  set_robot_dist_pos(50,3,3);

  // ACTION: Go to RR loader and unload
  unloader_down();
  go_to_RR_loader(); //in front of the first loader
  vex::task colorsorts1 = vex::task(color_sort_blue_high); //color sort was throwing out the wrong color and the bot doesn't usually get the red block
  color_sorter_piston_down();

  intake_block_in();
  unload_from_loader_with_mesh();
  colorsorts1.stop(); //color sort done
  intake_stop();
  chassis.drive_distance(4);
  //finished unloading from first loader


  // ACTION: Go to RL stack and knock it off
  chassis.set_coordinates(-46,-48,chassis.get_absolute_heading());
  set_robot_dist_pos(50,6,3);
  chassis.drive_distance(-7);
  chassis.turn_to_angle(startAngle+90);
  chassis.drive_distance(70, chassis.get_absolute_heading(), 9, 9);
  unloader_down();
  chassis.drive_distance(12, chassis.get_absolute_heading(), 9, 9);

  color_sorter_piston_up();
  intake_stop();
  chassis.drive_distance(17);  //knock blocks away
  chassis.drive_distance(-14);
  set_robot_dist_pos(50,3,3);

  // ACTION: Go to RL loader and unload
  vex::task colorsorts2 = vex::task(color_sort_blue_high);
  color_sorter_piston_down();
  unloader_down();//down earlier bc of short distance to loader
  go_to_RL_loader(); //in front of the second loader

  //unload from RL loader
  intake_block_in();
  unload_from_loader_with_mesh(); //finished unloading from second loader
  unloader_up();
  colorsorts2.stop();

  //turn to face low goal
  chassis.drive_distance(4);
  intake_stop();
  chassis.turn_to_angle(270);
  wait(0.1,seconds);
  color_sorter_piston_up(); //color sort done
  chassis.set_coordinates(-52,48,chassis.get_absolute_heading());
  set_robot_dist_pos(30,6,3);
}

void step_2() { //safe skills
  float startAngle = 270; //same as step 1

  // ACTION: Go to mid goal stack
 
  go_to_mid_goal_stack();

  wait(0.1, seconds);
  intake_block_in(); //if blocks r jamming on mid goal, stop intake
  //vex::task colorsorts2 = vex::task(color_sort_blue_high); //jamming so removing for now

  // ACTION: Go to middle goal and score
  chassis.drive_distance(12, chassis.get_absolute_heading(), 12, 6);
  //colorsorts2.stop();
  intake_stop(); //stop intake for scoring 
  score_in_middle(20);
  chassis.drive_distance(11, 135);
  score_in_middle(100);
  wait(4, sec);
  intake_stop();

  // ACTION: Go to low goal and score
  chassis.drive_distance(-19);
  chassis.turn_to_angle(90);
  intake_block_in();
  //colorsorts2.resume(); //will pick blocks on way to low goal
  chassis.drive_distance(60, chassis.get_absolute_heading(), 12, 9);
  chassis.turn_to_angle(90);
  set_robot_dist_pos(50,4,3); //gets new distance after scoring on middle
  chassis.drive_distance(-4);
  chassis.turn_to_angle(225);
  go_to_blue_low_goal(); //edit values based on field
  intake_stop();
  chassis.drive_distance(6, 225, 100);
  //colorsorts2.stop();
  chassis.drive_stop(hold);
  score_in_low(50); //scores first block faster so it doesn't fall out, then waits to score the rest
  wait(3, sec);

  // ACTION: Go park in blue zone
  chassis.drive_distance(-12);
  chassis.turn_to_angle(180);
  chassis.drive_distance(20.5);
  chassis.turn_to_angle(270);
  chassis.drive_with_voltage(-12,-12);
  wait(1.5, seconds);
  chassis.drive_stop(coast);

}

void go_to_mid_goal_stack(){
  go_to_pos_slow(-32, 32, 135); //(-32,32) would have been symmetric
}

void score_in_low_fast(){
  float p=100;
  RollerFrontBottom.spin(reverse,p*0.80,percent);
  RollerBackTop.spin(reverse,p*0.90,percent);
  RollerFrontTop.spin(reverse,p*0.90,percent);
  FlexWheelAdjuster.spin(forward,p*0.80,percent);
}


void risky_step_1(){
  
  // ACTION: Come out of park zone
  float startAngle = 270;
  chassis.set_heading(startAngle);
  chassis.drive_distance(-25); //out of park
  chassis.drive_distance(5);
  chassis.turn_to_angle(startAngle);
  wait(0.1,sec);
  chassis.set_coordinates(-41,0,chassis.get_absolute_heading());
  wait(0.05,sec);
  set_robot_dist_pos(75,3,3);
  wait(0.05,seconds);
  

  // ACTION: Go to RR stack and knock it off
  chassis.turn_to_angle(180);
  unloader_down();
  chassis.drive_distance(45);
  // chassis.drive_distance(6,chassis.get_absolute_heading(), 6,6);
  // chassis.drive_distance(-6);
  wait(0.1,sec);
  set_robot_dist_pos(60, 3, 3);
  wait(0.1,sec);
  // ACTION: Go to RR loader and unload
  go_to_RR_loader(); //in front of the first loader
  //vex::task colorsorts1 = vex::task(color_sort_blue_high); //color sort was throwing out the wrong color and the bot doesn't usually get the red block
  color_sorter_piston_down();

  intake_block_in();
  unload_from_loader_with_mesh();
  //colorsorts1.stop(); //color sort done
  intake_stop();
  //chassis.drive_distance(4);
  //finished unloading from first loader

  // ACTION: Score in RR high goal
  score_in_high(30);
  //wait(10,seconds);
  chassis.set_coordinates(-48,-48,chassis.get_absolute_heading());
  set_robot_dist_pos(50,6,6);
  wait(0.1,sec);
  chassis.drive_distance(-7);
  chassis.turn_to_angle(startAngle+181);
  //go_to_RR_high_goal(); //causing problems so we are not using it for now
  chassis.drive_distance(12);
  score_in_high(); 
  wait(1.25,seconds);
  intake_stop();
  RollerFrontTop.spin(reverse,100,percent);
  RollerFrontBottom.spin(reverse,50,percent);
  RollerBackTop.spin(forward,100,percent);
  
  wait(0.4,seconds);
  chassis.drive_distance(-14.5); //make this the same distance as go_to_RR_high_goal(); in opposite direction

  // ACTION: Go to RL stack and knock it off
  
  chassis.turn_to_angle(startAngle+90);
  RollerFrontTop.stop();
  RollerFrontBottom.stop();
  chassis.drive_distance(70, chassis.get_absolute_heading(), 9, 9);
  unloader_down();
  chassis.drive_distance(12, chassis.get_absolute_heading(), 9, 9);

  color_sorter_piston_up();
  intake_stop();
  chassis.drive_distance(3); //knock blocks away // 17 before
  //chassis.drive_distance(-14); 
  wait(0.1,sec);
  set_robot_dist_pos(50,4,4);
  wait(0.1,sec);
  // ACTION: Go to RL loader and unload
  vex::task colorsorts2 = vex::task(color_sort_blue_high);
  color_sorter_piston_down();
  unloader_down();//down earlier bc of short distance to loader
  go_to_RL_loader(); //in front of the second loader

  //unload from RL loader
  intake_block_in();
  unload_from_loader_with_mesh(); //finished unloading from second loader
  unloader_down();

  //turn to face middle goal
  chassis.drive_distance(4);
  intake_stop();
  chassis.turn_to_angle(270);
  wait(0.1,seconds);
  chassis.set_coordinates(-52,48,chassis.get_absolute_heading());
  wait(0.1,sec);
  set_robot_dist_pos(30,4,4);
  //wait(10,sec); //CHECKING SETTING POSITION
  color_sorter_piston_up(); //color sort done
  colorsorts2.stop();
}

void risky_step_2(){
  float startAngle = 270; //same as step 1

  // ACTION: Go to mid goal stack
 
  //go_to_mid_goal_stack();

  //wait(0.1, seconds);
  //intake_block_in(); //if blocks r jamming on mid goal, stop intake
  //vex::task colorsorts2 = vex::task(color_sort_blue_high); //jamming so removing for now

  // ACTION: Go to middle goal and score
  score_in_middle(10);
  // chassis.drive_distance(12, chassis.get_absolute_heading(), 12, 6);
  // //colorsorts2.stop();
  // //intake_stop(); //stop intake for scoring 
  // chassis.drive_distance(11, 135);
  go_to_red_mid_goal();
  score_in_middle(100);
  wait(4, sec);
  //intake_stop();
  chassis.drive_distance(-19.3);
  chassis.turn_to_angle(90);
  chassis.drive_distance(25);
  intake_stop();
  unloader_down();
  chassis.drive_distance(20);

  // ACTION: Go to BR loader and unload
  color_sorter_piston_down();
  wait(0.2,sec);
  set_robot_dist_pos(52,7,7);
  //wait(10,sec);
  wait(0.1,sec);
  chassis.drive_distance(24);
  go_to_BR_loader();
  vex::task colorsorts2 = vex::task(color_sort_red_high);
  intake_block_in();
  unload_from_loader_with_mesh(); //finished unloading from second loader
  color_sorter_piston_down();
  unloader_up();
  colorsorts2.stop();
  intake_stop();
  chassis.turn_to_angle(90);
  wait(0.1,sec);
  chassis.set_coordinates(48,48,chassis.get_absolute_heading());
  wait(0.1,sec);
  set_robot_dist_pos(30,10,10);
  //wait(10,sec);

  //finished unloading from  loader
  
  // ACTION: Go to BR high goal and  score
  chassis.drive_distance(-7);
  ///chassis.set_coordinates(48,48,90);
  go_to_BR_high_goal();
  chassis.drive_distance(10);
  score_in_high();
  wait(2,seconds);
  intake_stop();

  // ACTION: Go park in blue zone
  chassis.drive_distance(-12);
  chassis.turn_to_angle(180);
  chassis.drive_distance(45);
  chassis.turn_to_angle(270);
  chassis.drive_with_voltage(-12,-12);
  wait(1.5, seconds);
  chassis.drive_stop(coast);

}
