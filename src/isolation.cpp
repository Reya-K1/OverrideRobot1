#include "vex.h"

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------
void auton_1(){
    //start at corner right side
    intake_block_in();
    vex::task ColorSort = vex::task(color_sort_red);
    chassis.drive_distance(47,chassis.get_absolute_heading(),5,5);
    wait(2,seconds);
    ColorSort.stop();
    chassis.drive_distance(-14);
    chassis.turn_to_angle(-90);
    chassis.drive_distance(4);
    unload_from_loader();
    wait(3,sec);
    chassis.drive_distance(-10);
    chassis.turn_to_angle(180);
    chassis.drive_distance(10);
    score_in_high();
  }

void isolation(int color){
  //start with wheel touching corner of parking zone

  grab_from_stack(color);
  
  // TODO: Add code to go to loader 1

}