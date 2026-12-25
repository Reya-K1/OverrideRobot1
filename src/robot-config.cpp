#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

brain  Brain;
controller Controller = controller();

//Drivetrain motors
motor LeftFront = motor(PORT19, ratio6_1, true); //checked
motor LeftBackBottom = motor(PORT8, ratio6_1, true); //checked
motor LeftBackTop = motor(PORT7, ratio6_1, false);//checked
motor RightFront = motor(PORT11, ratio6_1, false); //checked
motor RightBackBottom = motor(PORT5, ratio6_1, false); //checked
motor RightBackTop = motor(PORT4, ratio6_1, true); //checked

//Scoring motors 
motor LeftCascade = motor(PORT10, ratio6_1, false); //checked
motor RightCascade = motor(PORT2, ratio6_1, true); //checked
motor Intake = motor(PORT17, ratio6_1, true);  //checked
motor ClawArm = motor(PORT9, ratio6_1, true); //checked
motor Roller = motor(PORT20, ratio6_1, false); //checked

//Pistons
digital_out ClawSpinner = digital_out(Brain.ThreeWirePort.G);
digital_out Claw = digital_out(Brain.ThreeWirePort.H);

//Sensors
gps GPSSensor = gps(PORT16, 0.00, -7.00, inches, 180.00);
//distance FrontDistance = distance(PORT1); //none yet
distance BackDistance = distance(PORT3);
distance LeftDistance = distance(PORT15);
distance RightDistance = distance(PORT13);
inertial InertialSensor = inertial(PORT18);
rotation CascadeRotation = rotation(PORT12, true); 
rotation ArmRotation = rotation(PORT1, false);
//aivision AIVision = aivision(PORT21, AIVision_Yellow, AIVision_Red, AIVision_Blue);

//Colors
// aivision::colordesc AIVision_Yellow(1, 246, 255, 168, 13, 0.6);
// aivision::colordesc AIVision_Red(2, 185, 24, 60, 13, 0.6);
// aivision::colordesc AIVision_Blue(3, 44, 125, 161, 13, 0.6);

void vexcodeInit( void ) {
  CascadeRotation.resetPosition(); //cascade must be all the way down when the program starts
  LeftCascade.setVelocity(90, percent);
  RightCascade.setVelocity(90, percent);
  Intake.setVelocity(100, percent);
  Roller.setVelocity(100,percent);
  ClawArm.setPosition(0, degrees);
  ClawArm.setVelocity(90, percent);
  InertialSensor.calibrate();
}