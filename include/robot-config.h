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
//Intake motors
extern motor BoxIntake;
extern motor Chain;
extern motor HighRoller;
//Intake motors for Robot 2
extern motor IntakeFrontMiddle;
extern motor IntakeFrontTop;
extern motor IntakeBackBottom;
extern motor IntakeBackTop;
//Pistons
extern digital_out IntakePiston;
extern digital_out HighPiston;
//AI Vision
extern aivision AISensor;
extern gps GPSSensor;

//To set up a motor called LeftFront here, you'd use
//extern motor LeftFront;

//Add your devices below, and don't forget to do the same in robot-config.cpp:



void  vexcodeInit( void );