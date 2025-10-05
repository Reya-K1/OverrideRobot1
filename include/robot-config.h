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
extern motor RollerBackTop;
extern motor RollerFrontBottom;
extern motor RollerFrontTop;
extern motor FlexWheelAdjuster;

//Pistons
extern digital_out UnloadPiston;

//Sensors
extern aivision AISensor;
extern gps GPSSensor;
extern optical VisionSensor;

void  vexcodeInit(void);