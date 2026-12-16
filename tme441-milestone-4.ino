/* TME 441 Fall 2026
*  Milestone 4: cleaning up the play pen. Send e to run the mission (see
*  navigation.ino): search from lookouts, remove each block by the shortest
*  path to the nearest wall, flip it bottom side up, return to the start.
*  The other commands test each part on its own.
*
*  Milestone 3 summary (still true): the block sits straight ahead, 5 to 50 cm away. The robot finds it with
*  the ultrasonic sensor and drives up with the carriage raised, so the
*  sonar and the HuskyLens see past the mechanism. It lowers the open jaws
*  around the block and closes them: thin ledges slide under the block's
*  side edges, so the block rests on the ledges instead of being squeezed.
*
*  No limit switch: after every power on, lower the ledges onto the floor
*  with h and a negative number, then send z. Heights count from there.
*
*  Commands over the HC-05 link (a number after the letter is optional):
*    s 1 to s 6  one step of the sequence (see runStep)
*    l          lift task: steps 1 to 4, hold, step 6
*    d [cm]     drive task: steps 1 to 6, driving the given distance
*    f          flip task: tip the block forward onto its next face
*    h mm       move the lift: positive up, negative down
*    z          the ledges are on the floor now: call this height 0
*    j [deg]    jaws to a servo angle (no number: just show the status)
*    m cm       drive straight (negative = backward)
*    t deg      turn in place by deg (positive = left)
*    a deg      turn to face a pen heading (0 = +x, 90 = +y)
*    p          print the pose (x, y, heading, distance)
*    o          the robot is on the start mark: set the pose to 0, 0, 0
*    v id       camera: range and heading to tag id
*    e          Milestone 4 mission: search, remove and flip every block, go home
*    r          sonar range        c   camera: tags in view
*    ?          status             x   stop     g   carry on / end a hold
*
*  Tabs: driving.ino (wheels, turns, lift, jaws), navigation.ino (approach),
*  sensors.ino (sonar, camera), motor_control.h (PID, feedforward, dead reckoning).
*
*  Starter code by Matthew Ford.
*  @authors Nestor Castro, Isaac Waithaka, Mark Medina
*  @team AA Team 2
*/
#include <Encoder.h>
#include <Servo.h>
#include <Stepper.h>
#include "HUSKYLENS.h"
#include "motor_control.h"

// ============================== SETTINGS ==============================
// Tasks
const float CARRY_CM = 10.0;              // [cm] step 5 and the d task: distance driven with the block held up
const unsigned long HOLD_MS = 10000;      // [ms] l task: hold time (g ends it sooner)
const float MAX_RANGE_CM = 65.0;          // [cm] farthest block the approach accepts (handout: 50 cm)
const float SONAR_TO_BACKREST_CM = 4.7;   // [cm] sonar face to the backrest (CAD): measure with the box on the backrest and r
const float FLIP_CHECK_CM = 5.0;          // [cm] a flipped block lands about 7.5 cm farther: more than this = flipped

// Lift heights: jaw ledge undersides above the floor [mm], counted from where z was sent
const float FLOOR_MM = -0.5;     // a little below zero: the ledges rest flat on the floor
const float SEAT_MM = 4.0;       // ledges just off the floor while the backrest nudges the block, so nothing drags
const float FLIP_MM = 70.0;      // flip: the block tips over at 45 mm (math write up)
const float RAISED_MM = 120.0;   // carriage above the sonar beam and camera view (CAD, lens at 110 mm)
const float CARRY_MM = 120.0;    // d, l and s 4: box height while held; below RAISED_MM the box shows in the camera and blocks the sonar
const float TOP_MM = 165.0;      // highest the carriage can go (CAD): once zeroed, h never goes past it
const int LIFT_RPM = 10;         // raise it until the lift skips with a block, then use 70 percent of that
const int LIFT_UP = -1;          // +1 if positive steps raise the carriage, else -1 (h 5 must go up)
const bool KEEP_COILS_ON = true; // false if the gearbox alone holds the carriage up (saves 0.2 A)

// Jaw servo angles [deg]: each degree moves each jaw 0.175 mm
const int JAW_OPEN = 50;        // ledges clear of the block
const int JAW_LEDGE = 133;       // ledges under the block, walls 1 mm off its faces: for the flip (75 mm box)
const int JAW_GRIP = 166;        // walls press into each face so the box can't shift while driving (tuned on the robot Dec 7; 140 was too loose)

// Driving [ticks/s]
const float DRIVE_SPEED = 1500;
const float CARRY_SPEED = 1000;  // gentler stops with the block up high
const float CREEP_SPEED = 300;   // last few cm to the block
const bool LOG_WHEELS = true;   // true prints the Milestone 1 PID log during every drive

// Milestone 4 play pen and search
const float PEN_CM = 150.0;               // [cm] play pen side
const float PEN_TOL_CM = 3.0;             // [cm] a block seen up to this far outside still counts as inside (camera error)
const int LOOKOUTS = 4;                   // quadrant centres: farthest pen point from each is 53 cm
const float LOOKOUT_XY[LOOKOUTS][2] = {{37.5, 37.5}, {112.5, 37.5}, {112.5, 112.5}, {37.5, 112.5}};
const float SPIN_SPEED = 300;             // [ticks/s] scan spin: 2 x 300 / (64.96 x 17.2) = 0.54 rad/s = 31 deg/s, 12 s per turn
const unsigned long SPIN_LOOK_MS = 100;   // [ms] ask the camera every 100 ms while spinning: about every 3 deg
const int MAX_TRIES = 2;                  // attempts at one block before giving up on it
const float CUBE_CM = 7.5;                // [cm] block side
const float CUBE_TAG_CM = 7.0;            // [cm] printed tag, outer edge to outer edge: camera reach 208.2 x 7 / 23 = 63 cm
const float RELOOK_RANGE_CM = 50.0;       // [cm] axle to tag: second look here (lens 38.5 cm away, where v read well; at 40 the tag was lost twice, Dec 10)
const float SONAR_FWD_CM = 12.5;          // [cm] sonar face ahead of the axle (Milestone 2 ruler): CHECK on the forklift robot
const float BLOCK_AHEAD_CM = SONAR_FWD_CM + SONAR_TO_BACKREST_CM + CUBE_CM / 2;   // [cm] held block centre ahead of the axle
const float CLEAR_CM = 3.0;               // [cm] set the block down this far past the wall line
const float BACK_OFF_CM = 10.0;           // [cm] reverse after the flips, before turning back into the pen
const int FLIP_ATTEMPTS = 4;              // most flip tries per block, counting failed ones
const int FLIP_TIPS = 2;                  // 90 deg tips: 2 = bottom side up
const int MAX_BLOCKS = 4;                 // handout: 2 to 4 blocks
const int MAX_TAG_ID = 12;                // tags TAG36H11-1 to 12 are learned on the HuskyLens
const float GOAL_TOL_CM = 1.0;            // [cm] closer than this counts as there
const float TILT_MIN_DEG = 15.0;          // [deg] smaller tilts are left to the backrest and jaws (2 px width step at 50 cm = about 15 to 20 deg)
const float STAND_MARGIN_CM = 12.0;       // [cm] a line up point must be this far inside every wall (axle to back edge 9.5 cm)

// Pins
const int LIFT_PINS[4] = {23, 27, 25, 29};   // ULN2003 inputs, in the starter's order
const int JAW_SERVO_PIN = 41;
const int SONAR_TRIG_PIN = 35;
const int SONAR_ECHO_PIN = 33;
// =======================================================================

// What a task or step reports when it ends
const int TASK_DONE = 1;
const int NO_BLOCK = -1;        // nothing within reach of the sonar
const int NOT_ZEROED = -2;      // the lift has no zero yet: ledges to the floor with h, then z
const int FLIP_NOT_SEEN = -3;   // after the flip the block was not where a flipped block lands
const int BAD_STEP = -4;        // s with a number other than 1 to 6

// What a camera look reports
const int TAG_FOUND = 1;
const int TAG_NOT_SEEN = -1;
const int CAMERA_NO_REPLY = -2;

const unsigned long FLIP_SETTLE_MS = 800;   // [ms] let the block finish falling before the jaws open
const float SEAT_CM = 2.5;                  // [cm] creep with the jaws down, onto the block's face: BLOCK_GAP_CM + 0.5 cm push

HUSKYLENS cam;
bool tag_done[MAX_TAG_ID + 1] = {};   // true once that tag's block is removed or given up on (index = tag ID)
int tag_tries[MAX_TAG_ID + 1] = {};   // failed attempts at each tag's block
int blocks_done = 0;


int main() {
  init();
  Serial.begin(115200);   // USB and HC-05 (pins 0 and 1)
  Serial.setTimeout(50);  // a command ends at a line ending or a 50 ms pause
  Serial3.begin(9600);    // HuskyLens
  initMotors();
  initSensors();
  initLift();
  initJaws();
  Serial.println(F("s 1..6 steps, l lift, d [cm] drive, f flip, h mm lift, z zero, j [deg] jaws, m cm drive, t deg turn, a deg face, p pose, o zero pose, v id look, e mission, r range, c camera, ? status"));
  Serial.println(F("First: lower the ledges onto the floor with h and a negative number, then send z"));
  while (true) {
    if (Serial.available() > 0) {
      runCommand(Serial.readStringUntil('\n'));
    }
  }
}


/* Run one command: a letter, then an optional number.
*
*  @param line  the command as typed
*/
void runCommand(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }
  char key = tolower(line[0]);
  bool has_number = line.length() > 1;
  float number = line.substring(1).toFloat();
  switch (key) {
    case 's': printResult("step", runStep(lround(number))); break;
    case 'l': printResult("lift", carryTask(0)); break;
    case 'd': printResult("drive", carryTask(has_number ? number : CARRY_CM)); break;
    case 'f': printResult("flip", flipTask()); break;
    case 'h': moveLiftBy(number); printStatus(); break;
    case 'z': zeroLift(); printStatus(); break;
    case 'j': if (has_number) { moveJawsTo(lround(number)); } printStatus(); break;
    case 'm': driveDistance(number, DRIVE_SPEED); printPose(); break;
    case 't': turnBy(number); printPose(); break;
    case 'a': turnTo(number); printPose(); break;
    case 'p': printPose(); break;
    case 'o': resetPose(); printPose(); break;
    case 'e': printResult("mission", runMission()); break;
    case 'v': printLook(lround(number)); break;
    case 'r': printRange("RANGE", rangeCm()); break;
    case 'c': printTagsInView(); break;
    case '?': printStatus(); break;
    case 'x':
    case 'g': Serial.println(F("Nothing is moving: x and g only act during a move or a hold")); break;
    default:  Serial.print(F("? unknown command: ")); Serial.println(line);
  }
}


/* Run one step of the lift and carry sequence, so each part can be run
*  and checked on its own. Send them in order, s 1 to s 6.
*
*  @param step  1 approach with the carriage raised, 2 drop the carriage
*               around the block, 3 close the jaws on it, 4 lift it,
*               5 drive CARRY_CM with it, 6 set it down
*               (step 4 lifts to CARRY_MM)
*  @return TASK_DONE, NO_BLOCK, NOT_ZEROED or BAD_STEP
*/
int runStep(int step) {
  if (!liftZeroed()) {
    return NOT_ZEROED;
  }
  switch (step) {
    case 1: return approachRaised();
    case 2: lowerAroundBlock(); return TASK_DONE;
    case 3: moveJawsTo(JAW_GRIP); return TASK_DONE;
    case 4: moveLiftTo(CARRY_MM); return TASK_DONE;
    case 5: driveDistance(CARRY_CM, CARRY_SPEED); return TASK_DONE;
    case 6: setDownBlock(); return TASK_DONE;
  }
  return BAD_STEP;
}


/* Lift the block, then hold it up (drive_cm = 0) or drive with it, then
*  set it down.
*
*  @param drive_cm  distance to drive with the block up [cm], 0 = hold for HOLD_MS
*  @return TASK_DONE, NO_BLOCK or NOT_ZEROED
*/
int carryTask(float drive_cm) {
  int status = grabBlock(JAW_GRIP);
  if (status != TASK_DONE) {
    return status;
  }
  moveLiftTo(CARRY_MM);
  if (drive_cm == 0) {
    Serial.println(F("HOLDING. g sets it down."));
    waitForGo(HOLD_MS);
  } else {
    driveDistance(drive_cm, CARRY_SPEED);
  }
  setDownBlock();
  return TASK_DONE;
}


/* Approach the block and tip it forward 90 deg onto its far face.
*
*  @return TASK_DONE, NO_BLOCK, NOT_ZEROED or FLIP_NOT_SEEN
*/
int flipTask() {
  int status = grabBlock(JAW_LEDGE);
  if (status != TASK_DONE) {
    return status;
  }
  return tipBlock();
}


/* Tip a block that already sits on the backrest, ledges on the floor and
*  jaws at JAW_LEDGE. The ledges reach under only the near 28 mm of the
*  block, so lifting raises its near edge while the far edge stays down: it
*  pivots on the far edge and falls over once past 45 deg. The sonar then
*  checks it landed one face (7.5 cm) farther away.
*
*  @return TASK_DONE or FLIP_NOT_SEEN
*/
int tipBlock() {
  moveLiftTo(FLIP_MM);
  delay(FLIP_SETTLE_MS);
  moveJawsTo(JAW_OPEN);
  moveLiftTo(RAISED_MM);
  if (rangeCm() < SONAR_TO_BACKREST_CM + FLIP_CHECK_CM) {
    return FLIP_NOT_SEEN;
  }
  return TASK_DONE;
}


/* Steps 1 to 3 in one go: approach, drop the carriage, close the jaws.
*
*  @param jaw_deg  JAW_GRIP to hold the block, JAW_LEDGE to let it pivot
*  @return TASK_DONE, NO_BLOCK or NOT_ZEROED
*/
int grabBlock(int jaw_deg) {
  if (!liftZeroed()) {
    return NOT_ZEROED;
  }
  int status = approachRaised();
  if (status != TASK_DONE) {
    return status;
  }
  lowerAroundBlock();
  moveJawsTo(jaw_deg);
  return TASK_DONE;
}


/* Step 1: open the jaws, raise the carriage clear of the sonar and the
*  camera, then drive up to the block with the sonar.
*
*  @return TASK_DONE or NO_BLOCK
*/
int approachRaised() {
  moveJawsTo(JAW_OPEN);
  moveLiftTo(RAISED_MM);
  return approachBlock();
}


/* Step 2: lower the open jaws around the block, nudge it onto the backrest
*  with the ledges just off the floor, then set the ledges on the floor. */
void lowerAroundBlock() {
  moveLiftTo(SEAT_MM);
  driveDistance(SEAT_CM, CREEP_SPEED);
  moveLiftTo(FLOOR_MM);
}


/* Step 6: lower the block to the floor, open the jaws, and lift clear of it. */
void setDownBlock() {
  moveLiftTo(FLOOR_MM);
  moveJawsTo(JAW_OPEN);
  moveLiftTo(RAISED_MM);
}


/* Called inside every motion loop: x stops the wheels and the lift, and
*  waits for g. */
void checkStop() {
  bool stop = false;
  while (Serial.available() > 0) {
    stop |= tolower(Serial.read()) == 'x';   // other keys sent mid move are dropped
  }
  if (!stop) {
    return;
  }
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  Serial.println(F("STOPPED. g carries on."));
  waitForGo(0);
  resetPID();   // otherwise the pause counts as one long PID step and the wheels lurch
}


/* Wait for the g key.
*
*  @param wait_ms  give up after this long [ms], 0 = wait forever
*/
void waitForGo(unsigned long wait_ms) {
  unsigned long start_ms = millis();
  while (wait_ms == 0 || millis() - start_ms < wait_ms) {
    if (Serial.available() > 0 && tolower(Serial.read()) == 'g') {
      return;
    }
  }
}


/* One camera look at a tag, for testing the range, reach and tilt.
*
*  @param tag_id  ID of the tag
*/
void printLook(int tag_id) {
  float range_cm, heading_deg;
  if (rangeAndHeadingToTag(tag_id, range_cm, heading_deg) != TAG_FOUND) {
    Serial.println(F("LOOK: tag not in view"));
    return;
  }
  tagTiltDeg(tag_id);   // prints a TILT line
}


void printResult(const char task[], int status) {
  Serial.print(F("RESULT "));
  Serial.print(task);
  Serial.print(F(": "));
  Serial.println(status);
}
