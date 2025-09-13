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
extern motor RollerBackTop;
extern motor RollerFrontBottom;
extern motor RollerFrontTop;
//Support Motors
extern motor FlexWheelAdjuster;
//Pistons
extern digital_out IntakePiston;
extern digital_out HighPiston;
//AI Vision
extern aivision AISensor;
extern gps GPSSensor;
extern optical VisionSensor;

//To set up a motor called LeftFront here, you'd use
//extern motor LeftFront;

//Add your devices below, and don't forget to do the same in robot-config.cpp:



void  vexcodeInit( void );