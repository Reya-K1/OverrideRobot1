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


void intake_drive_score_test(){
  claw_out(); 
  thread clawThread(close_claw);

  cascade_to_intake_pickup(); //if it doenst work use 1.5 in cascade to height
  intake_in();
  chassis.drive_distance(7);
  wait(1, seconds);
  chassis.drive_distance(-7);
  chassis.drive_distance(-15);
  cascade_up();
  wait(1.5, seconds);
  cascade_stop();
  claw_arm_up();
  wait(0.5, seconds);
  claw_out();

}
//Pin Map Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
// Runs pinsFromFrames() on made-up camera frames and checks the result. No camera, pins or field needed.
// Results print to the Brain screen and the VEXcode terminal.

//Camera Tests - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
// Call these from the while loop in main(), after jetson_comms.request_map().
// Each call does one quick update and returns, so no thread is needed.

const char* objectName(int classID) {
  if (classID == RedBluePin)    return "RedBluePin";
  if (classID == BlueYellowPin) return "BlueYellowPin";
  if (classID == RedYellowPin)  return "RedYellowPin";
  if (classID == YellowPin)     return "YellowPin";
  if (classID == Cup)           return "Cup";
  return "unknown";
}

// Shows every object the camera sees and where it is on the field (inches)
void seen_objects_test() {
  static int calls = 0;
  calls++;
  if (calls % 15 != 0) return;   // only redraw about twice a second so it's readable

  static AI_RECORD data;
  jetson_comms.get_data(&data);
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  // Packets from the Jetson: if these stay at 0, the brain isn't getting any camera data at all
  Brain.Screen.print("Packets: %d  Errors: %d  Timeouts: %d", (int) jetson_comms.get_packets(),
                     (int) jetson_comms.get_errors(), (int) jetson_comms.get_timeouts());
  Brain.Screen.newLine();
  Brain.Screen.print("Robot x:%.0f y:%.0f heading:%.0f", chassis.get_X_position(), chassis.get_Y_position(),
                     chassis.get_absolute_heading());
  Brain.Screen.newLine();
  Brain.Screen.print("Objects seen: %d", (int) data.detectionCount);
  Brain.Screen.newLine();
  for (int i = 0; i < data.detectionCount; i++) {
    DETECTION_OBJECT obj = data.detections[i];
    // Field position = camera location turned into field coordinates using the robot's odometry
    Point p = cameraToField(obj.mapLocation, chassis.get_X_position(), chassis.get_Y_position(),
                            chassis.get_absolute_heading());
    Brain.Screen.print(objectName(obj.classID));
    Brain.Screen.print(" x:%.0f y:%.0f z:%.0f", p.x, p.y, obj.mapLocation.z * 39.37);
    Brain.Screen.newLine();
  }
}

// Shows which pins are on each goal, bottom to top.
// Saves one new camera frame per call, and once it has 15 it works out the pins and shows them.
void pin_map_live_test() {
  static AI_RECORD frames[15];
  static int count = 0;
  static int lastPacket = -1;

  int packet = jetson_comms.get_packets();
  if (packet == lastPacket) return;   // no new packet from the Jetson since last call
  lastPacket = packet;

  jetson_comms.get_data(&frames[count]);
  count++;
  if (count < 15) return;
  count = 0;

  PinMap pins = pinsFromFrames(frames, 15, chassis.get_X_position(), chassis.get_Y_position(),
                               chassis.get_absolute_heading());
  const char* goalNames[5] = {"center", "blue", "red", "neutral blue", "neutral red"};
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  Brain.Screen.print("Packets: %d  Objects: %d", packet, (int) frames[14].detectionCount);
  Brain.Screen.newLine();
  for (int i = 0; i < 5; i++) {
    Brain.Screen.print(goalNames[i]);
    Brain.Screen.print(": ");
    if (pins.count(goal_points[i]) == 0) {
      Brain.Screen.print("not in view");
    } else {
      for (OverrideColor c : pins[goal_points[i]]) Brain.Screen.print("%c ", (char) c);
    }
    Brain.Screen.newLine();
  }
}

static const char* goalNames[5] = {"center", "blue", "red", "neut blue", "neut red"};

// Shows the live field map from field_map_task (needs fieldMapThread running in main).
// Fresh goals show their pins and how old the sighting is; stale goals show where
// goal_view_pose() would send the robot to see them. Watch a goal go stale 5 s after
// you turn the camera away from it.
void field_map_live_test() {
  static int calls = 0;
  calls++;
  if (calls % 15 != 0) return;   // only redraw about twice a second so it's readable

  PinMap map = getFieldMap();
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  Brain.Screen.print("Robot x:%.0f y:%.0f heading:%.0f", chassis.get_X_position(), chassis.get_Y_position(),
                     chassis.get_absolute_heading());
  Brain.Screen.newLine();
  for (int i = 0; i < 5; i++) {
    Brain.Screen.print("%s: ", goalNames[i]);
    int age = goalAgeMs(i);
    if (age >= 0 && map.count(goal_points[i])) {
      Brain.Screen.print("%.1fs ago  ", age / 1000.0);
      if (map[goal_points[i]].empty()) Brain.Screen.print("no pins");
      for (OverrideColor c : map[goal_points[i]]) Brain.Screen.print("%c ", (char) c);
    } else {
      ViewPose vp = goal_view_pose(i);
      if (vp.ok) Brain.Screen.print("STALE  look from x:%.0f y:%.0f h:%.0f", vp.x, vp.y, vp.heading);
      else       Brain.Screen.print("STALE  no clear view spot");
    }
    Brain.Screen.newLine();
  }
}

// Drives to see every goal the field map doesn't know about, one at a time.
// Needs fieldMapThread running and the robot's coordinates set. Blocks until done.
void go_see_goal_test() {
  Brain.Screen.clearScreen();
  for (int i = 0; i < 5; i++) {
    Brain.Screen.setCursor(i + 1, 1);
    Brain.Screen.print("%s: ", goalNames[i]);
    if (goalIsFresh(i)) { Brain.Screen.print("already fresh"); continue; }

    ViewPose vp = goal_view_pose(i);
    if (!vp.ok) { Brain.Screen.print("no clear view spot"); continue; }
    Brain.Screen.print("going to x:%.0f y:%.0f h:%.0f... ", vp.x, vp.y, vp.heading);

    bool seen = go_see_goal(i);
    PinMap map = getFieldMap();
    if (!seen) { Brain.Screen.print("NOT SEEN"); Controller.rumble("-"); continue; }
    Brain.Screen.print("seen: ");
    if (map[goal_points[i]].empty()) Brain.Screen.print("no pins");
    for (OverrideColor c : map[goal_points[i]]) Brain.Screen.print("%c ", (char) c);
  }
}
