using namespace vex;

extern brain Brain;
extern controller Controller;

//Drivetrain motors
extern motor LeftFront;
extern motor LeftBackBottom;
extern motor LeftBackTop;
extern motor RightFront;
extern motor RightBackBottom;
extern motor RightBackTop;

//Scoring motors
extern motor LeftCascade;
extern motor RightCascade;
extern motor ClawArm;
extern motor Intake;
extern motor Roller;

//Pistons
extern digital_out ClawSpinner;
extern digital_out Claw;

//Sensors
extern gps GPSSensor;
extern distance FrontDistance;
extern distance BackDistance;
extern distance LeftDistance;
extern distance RightDistance;
extern rotation CascadeRotation;
extern rotation ArmRotation;
extern aivision AIVision;
extern aivision::colordesc AIVision_Yellow;
extern aivision::colordesc AIVision_Red;
extern aivision::colordesc AIVision_Blue;


void vexcodeInit(void);