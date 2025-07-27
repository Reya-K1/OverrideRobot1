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
motor LeftFront = motor(PORT14, ratio6_1, true);
motor LeftBackTop = motor(PORT2, ratio6_1, false);
motor LeftBackBottom = motor(PORT6, ratio6_1, true);
motor RightFront = motor(PORT11, ratio6_1, false);
motor RightBackBottom = motor(PORT16, ratio6_1, false);
motor RightBackTop = motor(PORT15, ratio6_1, true);
//Intake motors
motor BoxIntake = motor(PORT10, ratio6_1, true);
motor Chain = motor(PORT8, ratio6_1, true);
motor HighRoller = motor(PORT9, ratio6_1, true);
//Pistons
digital_out IntakePiston = digital_out(Brain.ThreeWirePort.H);
digital_out HighPiston = digital_out(Brain.ThreeWirePort.G);
//AI Vision
aivision::colordesc AISensor__BLUE(1, 31, 159, 192, 19, 0.42);
aivision::colordesc AISensor__RED(2, 238, 46, 43, 10, 0.15);
aivision::colordesc AISensor__YELLOW(3, 241, 186, 54, 10, 0.19);
vex::aivision AISensor(PORT14, AISensor__BLUE, AISensor__RED, AISensor__YELLOW);
//GPS
gps GPSSensor = gps(PORT21,0.00, 0.00, inches, 180.00);

void vexcodeInit( void ) {
  // nothing to initialize
}