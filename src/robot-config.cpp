#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen.
brain  Brain;
controller Controller = controller();

//The motor constructor takes motors as (port, ratio, reversed), so for example
//motor LeftFront = motor(PORT1, ratio6_1, false);

//Add your devices below, and don't forget to do the same in robot-config.h:
//Drivetrain motors
motor LeftFront = motor(PORT19, ratio6_1, false);
motor LeftBackTop = motor(PORT17, ratio6_1, false);
motor LeftBackBottom = motor(PORT18, ratio6_1, false);
motor RightFront = motor(PORT8, ratio6_1, false);
motor RightBackBottom = motor(PORT9, ratio6_1, false);
motor RightBackTop = motor(PORT10, ratio6_1, false);
//Intake motors
motor BoxIntake = motor(PORT11, ratio6_1, true);
motor Chain = motor(PORT5, ratio6_1, true);
motor HighRoller = motor(PORT6, ratio6_1, true);
//Intake motors for robot 2
motor IntakeFrontMiddle = motor(PORT1, ratio6_1, true);
motor IntakeFrontTop = motor(PORT2, ratio6_1, true);
motor IntakeBackBottom = motor(PORT3, ratio6_1, true);
motor IntakeBackTop = motor(PORT4, ratio6_1, true);

//Pistons
digital_out IntakePiston = digital_out(Brain.ThreeWirePort.H);
digital_out HighPiston = digital_out(Brain.ThreeWirePort.G);
//GPS
gps GPSSensor = gps(PORT21,0.00, 0.00, inches, 180.00);

void vexcodeInit( void ) {
  // nothing to initialize
}