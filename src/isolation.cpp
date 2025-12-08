#include "vex.h"

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------
void isolation_red(){

    //start at corner right side
    intake_block_in();
    vex::task ColorSort = vex::task(color_sort_red);

    //make the stack of 2 fall and go untill the edge and pickup blocks
    chassis.drive_distance(49,chassis.get_absolute_heading(),5,5);
    wait(2,seconds);
    ColorSort.stop();

    //drive backwards and unload from loader
    chassis.drive_distance(-16);
    chassis.turn_to_angle(-90);
    unloader_down();
    chassis.drive_distance(4);
    unload_from_loader();
    wait(3,sec);

    //score in high goal
    chassis.turn_to_angle(180);
    chassis.drive_distance(20);
    score_in_high();
  }

void isolation(int color){
  //start with wheel touching corner of parking zone

  grab_from_stack(color);
  
  // TODO: Add code to go to loader 1

}