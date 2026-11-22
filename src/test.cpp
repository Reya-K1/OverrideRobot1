#include "vex.h"
#include "gg_utils.h"
#include "ai_functions.h"

//Drivetrain Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

void test_go_to_center_goal(){
  //this is current drive position, so place robot at -24,-24 with a heading of 0
  chassis.set_coordinates(-24,-24,0);
  go_to_pos(center_goal_point.x, center_goal_point.y, 0);
}

//all start at same position and heading
void test_go_to_blue_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(blue_goal_point.x, blue_goal_point.y, 0);
}

void test_go_to_red_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(red_goal_point.x, red_goal_point.y, 0);
}

void test_go_to_neutral_blue_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(neutral_blue_goal_point.x, neutral_blue_goal_point.y, 0);
}

void test_go_to_neutral_red_goal(){
  //set up robot at -48,0 with a heading of 90
  chassis.set_coordinates(-48,0,90);
  go_to_pos(neutral_red_goal_point.x, neutral_red_goal_point.y, 0);
}

void square_test() {
    for (int i = 0; i < 4; i++) {
        chassis.drive_distance(10);
        chassis.turn_to_angle(90*(i+1)); //repeats 4 times to make square
    }
}

void turn_test(){
    //one circle clockwise (4 x 90 degrees)
    for (int i = 1; i <= 4; i++) {
        chassis.turn_to_angle(i * 90);
        wait(0.1, sec);
    }
    //pause between directions
    wait(0.1, sec);
    //one circle counter-clockwise
    for (int i = 3; i >= 0; i--) {
        chassis.turn_to_angle(i * 90);
        wait(0.1, sec);
    }
}

//Intake and Claw Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

void intake_and_score_test(){
  intake_spin(true,100);
  wait(5,sec); //pick up pin and cup
  cascade_to_height(10);
  cascade_stop();
  claw_arm_up();
  claw_out(); //scored

}

//Robot Link Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 
void robot_link_test(){
  while(true){
  #if defined(MANAGER_ROBOT)
  link.set_remote_location(10.0, 20.0, 90.0, 1);   // manager sends these
  #else
    link.set_remote_location(-10.0, -20.0, 270.0, 1); // worker sends these
  #endif

  float rx, ry, rh;
  link.get_remote_location(rx, ry, rh);

  Brain.Screen.setCursor(1,1);
  Brain.Screen.print("linked: %d      ", link.isLinked());
  Brain.Screen.setCursor(2,1);
  Brain.Screen.print("rx pkts: %d  err: %d  timeouts: %d   ",
                    link.get_packets(), link.get_errors(), link.get_timeouts());
  Brain.Screen.setCursor(3,1);
  Brain.Screen.print("tx pkts: %d  err: %d   ", link.get_tx_packets(), link.get_tx_errors());
  Brain.Screen.setCursor(4,1);
  Brain.Screen.print("remote: %.1f %.1f %.1f   ", rx, ry, rh);
  wait(0.1, sec);
  }
}

//Matchload Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

void matchload_test(){
  //place robot in front of matchloader ~2 in gap
  intake_in();
  chassis.drive_distance(4); //drive into the matchloader. the intake shd lift up
  chassis.drive_distance(-8); //back away to make pin flat
  chassis.drive_distance(7); //pick up pin
}

//Overall Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
void show_and_tell(){
  //start at (-48,48) facing 180, picks up from loader and scores on goal closest
  cascade_setup_start_of_game();
  chassis.set_coordinates(48,-48,180);
  wait(0.1, sec);
  claw_arm_up(); 
  claw_out();
  go_to_pos(48,-58, 90);
  go_to_pos(52,-58, 90); //in front of loader
  claw_in();
  wait(2,sec);
  go_to_pos(28,-58, 90); //in front of goal
  cascade_up();
  wait(2,sec);
  cascade_stop();
  chassis.turn_to_angle(-45);
  claw_out();
}
//Pin Map Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
// Runs pinsFromFrames() on made-up camera frames and checks the result. No camera, pins or field needed.
// Results print to the Brain screen and the VEXcode terminal.

static const int PIN_TEST_FRAMES = 15;
static AI_RECORD pinFrames[PIN_TEST_FRAMES];
static int pinTestsRun = 0;
static int pinTestsPassed = 0;

// Clears the frames and puts the robot at (0, -48) facing +y (heading 0).
// From there only the center goal is in the camera's view; the other four are out of view.
static void resetPinFrames() {
  memset(pinFrames, 0, sizeof(pinFrames));
  for (int f = 0; f < PIN_TEST_FRAMES; f++) {
    pinFrames[f].pos.framecnt = f;
    pinFrames[f].pos.x = 0;
    pinFrames[f].pos.y = -48 / 39.37;   // frames are in meters
    pinFrames[f].pos.az = 0;
  }
}

// Adds one pin detection on a goal to one frame. z is height in meters.
static void addPin(int frame, int classID, Point goal, double z, double probability = 0.9) {
  AI_RECORD& r = pinFrames[frame];
  DETECTION_OBJECT& d = r.detections[r.detectionCount++];
  d.classID = classID;
  d.probability = probability;
  d.mapLocation.x = goal.x / 39.37;
  d.mapLocation.y = goal.y / 39.37;
  d.mapLocation.z = z;
}

// Writes a goal's colors bottom to top (like "RBBY") into out. Returns false if the goal isn't in the map.
static bool goalColors(const PinMap& pins, Point goal, char* out, int size) {
  PinMap::const_iterator it = pins.find(goal);
  if (it == pins.end()) return false;
  int n = 0;
  for (OverrideColor c : it->second) {
    if (n < size - 1) out[n++] = (char)c;
  }
  out[n] = '\0';
  return true;
}

// Checks one goal's colors, written bottom to top like "RBBY".
// expected = "" means in view with no pins; expected = nullptr means the goal should be missing (out of view).
static void checkGoal(const char* name, const PinMap& result, Point goal, const char* expected) {
  char actual[32];
  if (!goalColors(result, goal, actual, sizeof(actual))) strcpy(actual, "missing");
  const char* want = expected ? expected : "missing";

  pinTestsRun++;
  bool pass = (strcmp(actual, want) == 0);
  if (pass) pinTestsPassed++;

  printf("%s %s: want [%s] got [%s]\n", pass ? "PASS" : "FAIL", name, want, actual);
  Brain.Screen.print("%s %s", pass ? "PASS" : "FAIL", name);
  if (!pass) Brain.Screen.print(" want %s got %s", want, actual);
  Brain.Screen.newLine();
}

// void pin_map_test() {
//   Brain.Screen.clearScreen();
//   Brain.Screen.setCursor(1, 1);
//   pinTestsRun = 0;
//   pinTestsPassed = 0;
//   PinMap result;

//   // 1. No pins anywhere: center goal is in view so it's empty, blue goal is out of view so it's missing
//   //    (if CAMERA_HALF_FOV is raised above ~34 degrees, the blue goal comes into view and this fails)
//   resetPinFrames();
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("empty goal", result, center_goal_point, "");
//   checkGoal("unseen goal", result, blue_goal_point, nullptr);

//   // 2. One Red/Blue pin seen every frame, both halves visible
//   resetPinFrames();
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) addPin(f, RedBluePin, center_goal_point, 0.03);
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("one pin", result, center_goal_point, "RB");

//   // 3. Two stacked pins with +/-1.5 cm of depth noise stay two pins
//   resetPinFrames();
//   const double noise[3] = {-0.015, 0.0, 0.015};
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) {
//     addPin(f, RedBluePin,    center_goal_point, 0.03 + noise[f % 3]);
//     addPin(f, BlueYellowPin, center_goal_point, 0.08 + noise[(f + 1) % 3]);
//   }
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("two stacked", result, center_goal_point, "RBBY");

//   // 4. One half hidden: camera flips between Red/Blue and Red/Yellow, so only Red is certain
//   resetPinFrames();
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) {
//     addPin(f, (f % 2 == 0) ? RedBluePin : RedYellowPin, center_goal_point, 0.03);
//   }
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("half hidden", result, center_goal_point, "R");

//   // 5. A one-frame blip above a real pin is ignored
//   resetPinFrames();
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) addPin(f, RedBluePin, center_goal_point, 0.03);
//   addPin(7, BlueYellowPin, center_goal_point, 0.20);
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("blip ignored", result, center_goal_point, "RB");

//   // 6. Low-confidence detections are ignored
//   resetPinFrames();
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) addPin(f, RedBluePin, center_goal_point, 0.03, 0.3);
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("low confidence", result, center_goal_point, "");

//   // 7. Cups are not pins
//   resetPinFrames();
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) addPin(f, Cup, center_goal_point, 0.03);
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("cup ignored", result, center_goal_point, "");

//   // 8. Seeing a pin on a goal outside the view cone still counts that goal as seen
//   resetPinFrames();
//   for (int f = 0; f < PIN_TEST_FRAMES; f++) addPin(f, RedYellowPin, blue_goal_point, 0.03);
//   result = pinsFromFrames(pinFrames, PIN_TEST_FRAMES);
//   checkGoal("pin outside view", result, blue_goal_point, "RY");

//   printf("Pin map: %d/%d passed\n", pinTestsPassed, pinTestsRun);
//   Brain.Screen.print("Pin map: %d/%d passed", pinTestsPassed, pinTestsRun);
// }

// Live version: reads real frames from the Jetson and prints what the camera sees next to what
// getPinsPerGoal() decides, about once a second. Run it in its own thread so main() keeps calling
// jetson_comms.request_map(), otherwise no new frames arrive:  thread pinTest(pin_map_live_test);
static const char* objectName(int classID) {
  switch (classID) {
    case RedBluePin:    return "RedBluePin";
    case BlueYellowPin: return "BlueYellowPin";
    case RedYellowPin:  return "RedYellowPin";
    case YellowPin:     return "YellowPin";
    case Cup:           return "Cup";
    default:            return "unknown";
  }
}

void pin_map_live_test() {
  const char* goalNames[5] = {"center", "blue", "red", "neutral blue", "neutral red"};
  static AI_RECORD latest;

  while (true) {
    // What the camera reports right now
    jetson_comms.get_data(&latest);
    printf("\n--- frame %ld ---\n", (long) latest.pos.framecnt);
    printf("robot: x %.1f in, y %.1f in, heading %.1f, status %ld (0 = good)\n",
           latest.pos.x * 39.37, latest.pos.y * 39.37, latest.pos.az, (long) latest.pos.status);
    printf("%ld detections:\n", (long) latest.detectionCount);
    for (int j = 0; j < latest.detectionCount; j++) {
      const DETECTION_OBJECT& d = latest.detections[j];
      printf("  %-14s %3.0f%%  x %6.1f in  y %6.1f in  z %5.3f m\n", objectName(d.classID),
             d.probability * 100, d.mapLocation.x * 39.37, d.mapLocation.y * 39.37, d.mapLocation.z);
    }

    // What getPinsPerGoal() makes of the next ~0.5 s of frames
    PinMap pins = getPinsPerGoal();
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("frame %ld  status %ld", (long) latest.pos.framecnt, (long) latest.pos.status);
    Brain.Screen.newLine();
    for (int i = 0; i < 5; i++) {
      char colors[32];
      char text[40];
      if (goalColors(pins, goal_points[i], colors, sizeof(colors))) snprintf(text, sizeof(text), "[%s]", colors);
      else strcpy(text, "not in view");
      printf("goal %-12s %s\n", goalNames[i], text);
      Brain.Screen.print("%s: %s", goalNames[i], text);
      Brain.Screen.newLine();
    }

    this_thread::sleep_for(500);
  }
}

//Camera Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
// Lists every object the camera currently sees on the Brain screen, with field location in inches,
// refreshing about 4 times a second. Run it in its own thread so main() keeps calling
// jetson_comms.request_map(), otherwise no new frames arrive:  thread objectTest(seen_objects_test);
void seen_objects_test() {
  const int ROW_HEIGHT = 16;                                   // pixels per line in mono15
  const int MAX_ROWS   = 10;                                   // object lines; leaves the bottom free for the roller readout
  static AI_RECORD latest;

  while (true) {
    jetson_comms.get_data(&latest);

    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5, ROW_HEIGHT, "frame %ld  robot x %.1f y %.1f hdg %.0f  gps %s",
                         (long) latest.pos.framecnt, latest.pos.x * 39.37, latest.pos.y * 39.37,
                         latest.pos.az, latest.pos.status == 0 ? "ok" : "BAD");
    Brain.Screen.printAt(5, 2 * ROW_HEIGHT, "%ld objects   (x, y, z in inches)", (long) latest.detectionCount);

    for (int j = 0; j < latest.detectionCount && j < MAX_ROWS; j++) {
      const DETECTION_OBJECT& d = latest.detections[j];
      Brain.Screen.printAt(5, (j + 3) * ROW_HEIGHT, true, "%-13s %3.0f%%  x %6.1f  y %6.1f  z %5.1f",
                           objectName(d.classID), d.probability * 100,
                           d.mapLocation.x * 39.37, d.mapLocation.y * 39.37, d.mapLocation.z * 39.37);
    }
    if (latest.detectionCount > MAX_ROWS) {
      Brain.Screen.printAt(5, (MAX_ROWS + 3) * ROW_HEIGHT, "...and %ld more", (long) latest.detectionCount - MAX_ROWS);
    }

    Brain.Screen.render();   // draw everything at once so the list doesn't flicker
    this_thread::sleep_for(250);
  }
}
