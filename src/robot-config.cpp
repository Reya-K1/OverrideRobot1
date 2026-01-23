#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

brain  Brain;
controller Controller = controller();

//Drivetrain motors
motor LeftFront = motor(PORT5, ratio6_1, true);
motor LeftBackTop = motor(PORT20, ratio6_1, false);
motor LeftBackBottom = motor(PORT15, ratio6_1, true);
motor RightFront = motor(PORT14, ratio6_1, false);
motor RightBackBottom = motor(PORT17, ratio6_1, false);
motor RightBackTop = motor(PORT16, ratio6_1, true);

//Scoring motors 
motor RollerBackTop = motor(PORT13, ratio6_1, false);
motor RollerFrontBottom = motor(PORT2, ratio6_1, false);
motor RollerFrontTop = motor(PORT4, ratio6_1, false);
motor FlexWheelAdjuster = motor(PORT10, ratio6_1, false);

//Pistons
digital_out UnloadPiston = digital_out(Brain.ThreeWirePort.H);
digital_out ColorSorterPiston = digital_out(Brain.ThreeWirePort.E);

//Sensors
gps GPSSensor = gps(PORT21, 0.00, -7.00, inches, 180.00);
optical LowOpticalSensor = optical(PORT11);
aivision HighAIVisionSensor = aivision(PORT6, aivision::ALL_AIOBJS);
distance FrontDistance = distance(PORT7);
distance LeftDistance = distance(PORT8);
distance RightDistance = distance(PORT9);
inertial InertialSensor = inertial(PORT3);

void vexcodeInit( void ) {
  RollerFrontBottom.setVelocity(90, percent);
  RollerFrontTop.setVelocity(90, percent);
  RollerBackTop.setVelocity(90, percent);
  FlexWheelAdjuster.setVelocity(90, percent);
  InertialSensor.calibrate();
}