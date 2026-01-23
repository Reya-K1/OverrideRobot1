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
extern digital_out ColorSorterPiston;

//Sensors
extern aivision HighAIVisionSensor;
extern gps GPSSensor;
extern optical LowOpticalSensor;
extern distance FrontDistance;
extern distance LeftDistance;
extern distance RightDistance;

void  vexcodeInit(void);