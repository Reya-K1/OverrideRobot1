#include "vex.h"

//--------------------------------------------------------------------------------------------------
//isolation functions:
//--------------------------------------------------------------------------------------------------
void isolation_red(){

    //start at corner right side
    intake_block_in();
    // vex::task ColorSort = vex::task(color_sort_red);

    //make the stack of 2 fall
    chassis.drive_distance(34);
    // wait(2,seconds);
    // ColorSort.stop();

    //drive backwards and unload from loader
    // chassis.drive_distance(-15);
    chassis.turn_to_angle(-90);
    unload_from_loader();
    Brain.Screen.print("Going to score in high goal");
    //score in high goal
    chassis.turn_to_angle(88);
    chassis.drive_distance(16, chassis.get_absolute_heading(), 1000);
    score_in_high();
    wait(4,seconds);
    intake_stop();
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