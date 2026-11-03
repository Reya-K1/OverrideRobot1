#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

brain  Brain;
controller Controller = controller();

//Drivetrain motors
motor LeftFront = motor(PORT1, ratio6_1, true);
motor LeftBackBottom = motor(PORT8, ratio6_1, true);
motor LeftBackTop = motor(PORT7, ratio6_1, false);
motor RightFront = motor(PORT11, ratio6_1, false);
motor RightBackBottom = motor(PORT5, ratio6_1, false);
motor RightBackTop = motor(PORT6, ratio6_1, true);

//Scoring motors 
motor LeftCascade = motor(PORT10, ratio6_1, false);
motor RightCascade = motor(PORT2, ratio6_1, true);
motor Intake = motor(PORT17, ratio6_1, true);
motor ClawArm = motor(PORT9, ratio6_1, false);
motor Roller = motor(PORT20, ratio6_1, false);

//Pistons
digital_out ClawSpinner = digital_out(Brain.ThreeWirePort.G);
digital_out Claw = digital_out(Brain.ThreeWirePort.H);

//Sensors
gps GPSSensor = gps(PORT21, 0.00, -7.00, inches, 180.00);
distance FrontDistance = distance(PORT1);
distance BackDistance = distance(PORT1);
distance LeftDistance = distance(PORT1);
distance RightDistance = distance(PORT1);
inertial InertialSensor = inertial(PORT1);
rotation CascadeRotation = rotation(PORT15);                                                                                                                                                                                                                                                                                                                                                                                                                                      

void vexcodeInit( void ) {
  LeftCascade.setVelocity(90, percent);
  RightCascade.setVelocity(90, percent);
  Intake.setVelocity(100, percent);
  Roller.setVelocity(100,percent);
  ClawArm.setPosition(0, degrees);
  ClawArm.setVelocity(90, percent);
  InertialSensor.calibrate();
}