/* navigation.ino
*  Milestone 4 mission: search the play pen from lookout points, remove each
*  block by the shortest path to the nearest wall, flip it bottom side up,
*  then return to the start pose. Positions come from robot_pose (dead
*  reckoning, motor_control.h); blocks are found with the HuskyLens and the
*  last few cm are driven with the ultrasonic sensor (Milestone 3).
*
*  Pen frame: origin at the start corner, x along the wall the robot first
*  faces, y to its left, headings in deg from +x, CCW positive.
*
*  @team AA Team 2
*/

const float BLOCK_GAP_CM = 2.0;      // [cm] left between block and backrest, so the jaws come down clear of it (0.5 landed on top, Dec 10)
const float RELOOK_CM = 12.0;        // [cm] far blocks: stop this far short and look again
const float DRIVE_COAST_CM = 1.5;    // [cm] full speed drives roll this far past the target (Milestone 2)


/* Drive straight up to the block until its near face is just in front of
*  where the backrest will come down.
*
*  @return TASK_DONE, or NO_BLOCK if nothing is within MAX_RANGE_CM
*/
int approachBlock() {
  float stop_cm = SONAR_TO_BACKREST_CM + BLOCK_GAP_CM;
  printRange("APPROACH stop target", stop_cm);
  float range_cm = rangeCm();
  printRange("APPROACH look 1", range_cm);
  if (range_cm < 0 || range_cm > MAX_RANGE_CM) {
    return NO_BLOCK;
  }
  if (range_cm > stop_cm + RELOOK_CM) {
    driveDistance(range_cm - stop_cm - RELOOK_CM - DRIVE_COAST_CM, DRIVE_SPEED);
    range_cm = rangeCm();
    printRange("APPROACH look 2", range_cm);
    if (range_cm < 0) {
      return NO_BLOCK;
    }
  }
  driveDistance(range_cm - stop_cm, CREEP_SPEED);
  printRange("APPROACH stopped at", rangeCm());
  return TASK_DONE;
}

/* Drive to a point in the pen: turn to face it, then drive straight.
*
*  @param x_cm  target x [cm]
*  @param y_cm  target y [cm]
*/
void goToPoint(float x_cm, float y_cm) {
  float dx = x_cm - robot_pose.x;
  float dy = y_cm - robot_pose.y;
  float distance_cm = sqrt(dx * dx + dy * dy);
  if (distance_cm < GOAL_TOL_CM) {
    return;
  }
  turnTo(atan2(dy, dx) * RAD_TO_DEG);
  driveDistance(max(distance_cm - DRIVE_COAST_CM, 0.0f), DRIVE_SPEED);   // the coast covers the rest
}


/* Face start_deg, then spin slowly and steadily to the left, asking the
*  camera for tags every SPIN_LOOK_MS. When a tag not removed yet comes into
*  view, stop, take a careful still look (5 frames), and work out where the
*  block is in the pen. A block inside the pen ends the scan; a tag outside
*  the pen is skipped for the rest of this spin, and the spin carries on.
*
*  Why spin instead of stepping: a stepped scan takes one camera frame per
*  stop, and one frame often holds no tags (the run on Dec 10 saw nothing
*  at L1). Spinning asks for a frame about every 3 deg, and the camera
*  still gets a sharp picture because 300 ticks/s turns only about 1 deg
*  per camera frame.
*
*  @param start_deg  heading to start from [deg]
*  @param sweep_deg  how far to spin [deg]: 360 at a lookout, 90 at the start corner
*  @return the tag ID found, or 0 if none
*/
int scanForBlock(float start_deg, float sweep_deg) {
  turnTo(start_deg);
  bool skip[MAX_TAG_ID + 1] = {};   // tags seen outside the pen during this spin
  float end_theta = robot_pose.theta + sweep_deg * DEG_TO_RAD;
  unsigned long last_look_ms = 0;
  resetPID();
  while (robot_pose.theta < end_theta) {
    updatePID(-SPIN_SPEED, SPIN_SPEED, LOG_WHEELS);   // left (CCW): right wheel forward
    checkStop();
    if (millis() - last_look_ms < SPIN_LOOK_MS) {
      continue;
    }
    last_look_ms = millis();
    int ids[MAX_TAG_ID];
    int count = newTagsInView(ids);
    bool any_new = false;
    for (int i = 0; i < count; i++) {
      any_new |= !skip[ids[i]];
    }
    if (!any_new) {
      continue;
    }

    motorHalt(LMOTOR);   // stop for a still, careful look
    motorHalt(RMOTOR);
    delay(SETTLE_MS);
    updatePose();
    for (int i = 0; i < count; i++) {
      if (skip[ids[i]]) {
        continue;
      }
      float range_cm, heading_deg;
      if (rangeAndHeadingToTag(ids[i], range_cm, heading_deg) != TAG_FOUND) {
        continue;   // lost it while stopping: the spin will see it again
      }
      float direction = robot_pose.theta + heading_deg * DEG_TO_RAD;
      float block_x = robot_pose.x + (range_cm + CUBE_CM / 2) * cos(direction);
      float block_y = robot_pose.y + (range_cm + CUBE_CM / 2) * sin(direction);
      printBlockSpot(ids[i], block_x, block_y);
      if (insidePen(block_x, block_y)) {
        return ids[i];
      }
      skip[ids[i]] = true;
    }
    resetPID();   // carry on spinning
  }
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  delay(SETTLE_MS);
  updatePose();
  return 0;
}


/* Print where a block was worked out to be, and whether it counts as inside.
*
*  @param tag_id  ID of the block's tag
*  @param x_cm    block centre x [cm]
*  @param y_cm    block centre y [cm]
*/
void printBlockSpot(int tag_id, float x_cm, float y_cm) {
  Serial.print(F("BLOCK id:"));
  Serial.print(tag_id);
  Serial.print(F(", x:"));
  Serial.print(x_cm, 1);
  Serial.print(F(", y:"));
  Serial.print(y_cm, 1);
  Serial.println(insidePen(x_cm, y_cm) ? F(", inside the pen") : F(", outside the pen: skipped"));
}


/* Check that a point is inside the pen, allowing PEN_TOL_CM for camera error.
*
*  @param x_cm  [cm]
*  @param y_cm  [cm]
*  @return true if inside
*/
bool insidePen(float x_cm, float y_cm) {
  return x_cm > -PEN_TOL_CM && x_cm < PEN_CM + PEN_TOL_CM && y_cm > -PEN_TOL_CM && y_cm < PEN_CM + PEN_TOL_CM;
}


/* Face a tag, drive to RELOOK_RANGE_CM from it, look again and face it
*  again. Far looks are less accurate (one 2 px step at 60 cm is about 5 cm),
*  so the second look fixes the aim before the sonar approach. If the second
*  look misses, the robot is already pointed at the block from the first
*  look, so the sonar approach goes ahead anyway.
*
*  @param tag_id  ID of the block's tag
*  @return TASK_DONE, or NO_BLOCK if the tag was lost
*/
int aimAtTag(int tag_id) {
  float range_cm, heading_deg;
  if (rangeAndHeadingToTag(tag_id, range_cm, heading_deg) != TAG_FOUND) {
    Serial.println(F("AIM: tag lost at the first look"));
    return NO_BLOCK;
  }
  turnBy(heading_deg);
  if (range_cm > RELOOK_RANGE_CM) {
    driveDistance(range_cm - RELOOK_RANGE_CM, DRIVE_SPEED);
    if (rangeAndHeadingToTag(tag_id, range_cm, heading_deg) != TAG_FOUND) {
      // The first look already pointed the robot at the block, so carry on
      // and let the sonar find it. Print what the camera does see, to learn why.
      Serial.println(F("AIM: tag lost at the second look, going on with the sonar"));
      printTagsInView();
      return TASK_DONE;
    }
    turnBy(heading_deg);
  }
  return TASK_DONE;
}


/* Move so the robot faces a tilted block square on, so the jaws close on
*  two faces instead of two corners. Call it right after aimAtTag(), with
*  the robot pointed at the block.
*
*  The camera gives the tilt a (tagTiltDeg) but not its direction, so there
*  are two places the face could point. Both are tried, one at a time:
*
*                  A+                   A+ and A- are STAND_CM from the
*                    \                  block centre B, turned +a and -a
*                     \  a              from the line back to the robot.
*        robot  -------- B              From the right one the tag looks
*                     /  a              square (tilt near 0); from the
*                    /                  wrong one it looks turned by 2a.
*                  A-
*
*  The robot drives to the first one, faces B and looks. If the tilt went
*  down it is lined up; if not it drives to the other one. A point too
*  close to a wall is skipped. Tilts under TILT_MIN_DEG are left to the
*  backrest and jaws to square up.
*
*  @param tag_id  ID of the block's tag
*  @return TASK_DONE if lined up, NO_BLOCK if it could not (the grab goes ahead anyway)
*/
int alignToFace(int tag_id) {
  float range_cm, heading_deg;
  if (rangeAndHeadingToTag(tag_id, range_cm, heading_deg) != TAG_FOUND) {
    return NO_BLOCK;
  }
  turnBy(heading_deg);
  float tilt_deg = tagTiltDeg(tag_id);
  if (tilt_deg < TILT_MIN_DEG) {
    return (tilt_deg < 0) ? NO_BLOCK : TASK_DONE;
  }

  float to_block = robot_pose.theta;                 // the robot now points at the block
  float centre_cm = range_cm + CUBE_CM / 2;          // axle to block centre
  float block_x = robot_pose.x + centre_cm * cos(to_block);
  float block_y = robot_pose.y + centre_cm * sin(to_block);
  float stand_cm = RELOOK_RANGE_CM + CUBE_CM / 2;    // the tag face ends up RELOOK_RANGE_CM away, where the camera reads well
  float tilt_rad = tilt_deg * DEG_TO_RAD;

  for (int side = 1; side >= -1; side -= 2) {
    float stand_dir = to_block + PI + side * tilt_rad;   // from the block out to A+ or A-
    float stand_x = block_x + stand_cm * cos(stand_dir);
    float stand_y = block_y + stand_cm * sin(stand_dir);
    if (!standInside(stand_x, stand_y)) {
      continue;
    }
    goToPoint(stand_x, stand_y);
    turnTo(atan2(block_y - robot_pose.y, block_x - robot_pose.x) * RAD_TO_DEG);
    if (rangeAndHeadingToTag(tag_id, range_cm, heading_deg) != TAG_FOUND) {
      continue;
    }
    turnBy(heading_deg);
    float now_deg = tagTiltDeg(tag_id);
    if (now_deg >= 0 && now_deg < tilt_deg) {
      Serial.print(F("ALIGN: lined up, side "));
      Serial.println(side);
      return TASK_DONE;
    }
  }
  Serial.println(F("ALIGN: could not line up, grabbing as it is"));
  return NO_BLOCK;
}


/* Check that a line up point leaves the robot room inside the pen.
*
*  @param x_cm  [cm]
*  @param y_cm  [cm]
*  @return true if at least STAND_MARGIN_CM inside every wall
*/
bool standInside(float x_cm, float y_cm) {
  return x_cm > STAND_MARGIN_CM && x_cm < PEN_CM - STAND_MARGIN_CM && y_cm > STAND_MARGIN_CM && y_cm < PEN_CM - STAND_MARGIN_CM;
}


/* Fallback when the sonar hears no echo (a cube turned to the robot bounces
*  the sound away): drive up using the camera's range instead, then lower
*  the carriage and close the jaws like grabBlock().
*
*  @param tag_id   ID of the block's tag
*  @param jaw_deg  JAW_GRIP to hold the block
*  @return TASK_DONE, or NO_BLOCK if the camera lost the tag too
*/
int grabByCamera(int tag_id, int jaw_deg) {
  float range_cm, heading_deg;
  if (rangeAndHeadingToTag(tag_id, range_cm, heading_deg) != TAG_FOUND) {
    Serial.println(F("GRAB: sonar and camera both lost the block"));
    return NO_BLOCK;
  }
  turnBy(heading_deg);
  float gap_cm = range_cm - SONAR_FWD_CM - (SONAR_TO_BACKREST_CM + BLOCK_GAP_CM);   // tag face to where it should stop
  Serial.print(F("GRAB: no sonar echo, driving by camera cm "));
  Serial.println(gap_cm, 1);
  driveDistance(gap_cm, CREEP_SPEED);
  lowerAroundBlock();
  moveJawsTo(jaw_deg);
  return TASK_DONE;
}


/* Pick a block up, carry it by the shortest path out of the pen, and flip
*  it bottom side up just outside.
*
*  Shortest path: the nearest wall is the smallest of x, 150 - x, y and
*  150 - y. Once the robot faces that wall, the held block's centre is
*  BLOCK_AHEAD_CM closer to it than the axle, so the drive that puts the
*  whole block CLEAR_CM past the line is
*      wall distance - BLOCK_AHEAD_CM + CUBE_CM / 2 + CLEAR_CM.
*
*  @param tag_id  ID of the block's tag
*  @return TASK_DONE or NO_BLOCK
*/
int removeBlock(int tag_id) {
  if (aimAtTag(tag_id) != TASK_DONE) {
    return NO_BLOCK;
  }
  alignToFace(tag_id);
  if (grabBlock(JAW_GRIP) != TASK_DONE && grabByCamera(tag_id, JAW_GRIP) != TASK_DONE) {
    return NO_BLOCK;
  }
  moveLiftTo(CARRY_MM);

  float wall_cm[4] = {PEN_CM - robot_pose.x, PEN_CM - robot_pose.y, robot_pose.x, robot_pose.y};
  const float wall_heading_deg[4] = {0, 90, 180, 270};
  int nearest = 0;
  for (int wall = 1; wall < 4; wall++) {
    if (wall_cm[wall] < wall_cm[nearest]) {
      nearest = wall;
    }
  }
  turnTo(wall_heading_deg[nearest]);
  float out_cm = wall_cm[nearest] - BLOCK_AHEAD_CM + CUBE_CM / 2 + CLEAR_CM;
  if (out_cm > 0) {
    driveDistance(out_cm, CARRY_SPEED);
  }
  setDownBlock();

  int tips = 0;   // a tip can fail (Dec 10: the first one did), so try until FLIP_TIPS have worked
  for (int attempt = 0; attempt < FLIP_ATTEMPTS && tips < FLIP_TIPS; attempt++) {
    int status = flipTask();
    printResult("flip", status);
    if (status == TASK_DONE) {
      tips++;
    }
  }
  if (tips < FLIP_TIPS) {
    Serial.print(F("FLIP SHORT tag "));
    Serial.print(tag_id);
    Serial.print(F(": "));
    Serial.print(tips);
    Serial.print(F(" of "));
    Serial.println(FLIP_TIPS);
  }
  driveDistance(-BACK_OFF_CM, DRIVE_SPEED);   // room for the jaws to swing round in the next turn
  tag_done[tag_id] = true;
  blocks_done++;
  Serial.print(F("REMOVED tag "));
  Serial.println(tag_id);
  return TASK_DONE;
}


/* The whole Milestone 4 run: a 90 deg scan from the start corner, a full
*  scan at each lookout, removing every block found before moving on, then
*  back to the start pose. Stops early once MAX_BLOCKS are removed. Start it
*  with the robot on the start mark, facing +x.
*
*  @return TASK_DONE or NOT_ZEROED
*/
int runMission() {
  if (!liftZeroed()) {
    return NOT_ZEROED;
  }
  resetPose();             // the robot sits on the start mark: this is (0, 0), facing +x
  for (int id = 0; id <= MAX_TAG_ID; id++) {   // forget the last run's blocks
    tag_done[id] = false;
    tag_tries[id] = 0;
  }
  blocks_done = 0;
  moveJawsTo(JAW_OPEN);
  moveLiftTo(RAISED_MM);   // camera and sonar see past the carriage

  for (int lookout = -1; lookout < LOOKOUTS && blocks_done < MAX_BLOCKS; lookout++) {
    float look_x = (lookout < 0) ? 0 : LOOKOUT_XY[lookout][0];
    float look_y = (lookout < 0) ? 0 : LOOKOUT_XY[lookout][1];
    float sweep_deg = (lookout < 0) ? 90 : 360;
    goToPoint(look_x, look_y);
    printPose();
    int tag_id = scanForBlock(0, sweep_deg);
    while (tag_id > 0 && blocks_done < MAX_BLOCKS) {
      if (removeBlock(tag_id) != TASK_DONE) {
        tag_tries[tag_id]++;
        tag_done[tag_id] = tag_tries[tag_id] >= MAX_TRIES;   // give up only after MAX_TRIES failures
      }
      goToPoint(look_x, look_y);
      tag_id = scanForBlock(0, sweep_deg);
    }
  }

  goToPoint(0, 0);
  turnTo(0);
  printPose();
  return TASK_DONE;
}
