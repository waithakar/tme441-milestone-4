/* sensors.ino
*  HC-SR04 ultrasonic sensor (finds the block) and the HuskyLens, used only
*  to show that a lifted block leaves the camera's view clear (handout spec).
*
*  @team AA Team 2 (ranging from Matthew Ford's starter, rangeToTarget)
*/

const int TRIGGER_US = 10;                   // [us] trigger pulse (HC-SR04 datasheet: at least 10)
const unsigned long ECHO_TIMEOUT_US = 6000;  // [us] about 1 m out and back; later = nothing in range
const float ECHO_US_PER_CM = 58.0;           // [us per cm] out and back (starter)
const int PINGS = 5;                         // the median of 5 throws out a stray echo
const int PING_GAP_MS = 60;                  // [ms] let the last ping's echoes die (datasheet: 60 ms cycle)


void initSensors() {
  pinMode(SONAR_TRIG_PIN, OUTPUT);
  pinMode(SONAR_ECHO_PIN, INPUT);
  if (!cam.begin(Serial3)) {
    Serial.println(F("HuskyLens not found: the tasks do not need it, the c command does"));
    return;
  }
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
}


/* Range to whatever is straight ahead: the median of PINGS pings.
*
*  @return range from the sensor face [cm], -1 if most pings heard nothing
*/
float rangeCm() {
  float pings_cm[PINGS];
  for (int ping = 0; ping < PINGS; ping++) {
    digitalWrite(SONAR_TRIG_PIN, HIGH);
    delayMicroseconds(TRIGGER_US);
    digitalWrite(SONAR_TRIG_PIN, LOW);
    unsigned long echo_us = pulseIn(SONAR_ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
    float range_cm = (echo_us == 0) ? -1 : echo_us / ECHO_US_PER_CM;
    int slot = ping;                                   // insert in order, smallest first
    while (slot > 0 && pings_cm[slot - 1] > range_cm) {
      pings_cm[slot] = pings_cm[slot - 1];
      slot--;
    }
    pings_cm[slot] = range_cm;
    delay(PING_GAP_MS);
  }
  return pings_cm[PINGS / 2];   // a -1 sorts first, so the middle is -1 only if most pings failed
}


void printRange(const char label[], float range_cm) {
  Serial.print(label);
  Serial.print(F(": cm "));
  Serial.println(range_cm, 1);
}


/* Print every tag the camera sees, one TAG line each. Run it with the block
*  held up and a tag in front of the robot: if the tag shows, the view is clear. */
void printTagsInView() {
  if (!cam.request()) {
    Serial.println(F("CAMERA no reply"));
    return;
  }
  int tags_seen = 0;
  while (cam.available()) {
    HUSKYLENSResult tag = cam.read();
    tags_seen++;
    Serial.print(F("TAG id "));
    Serial.print(tag.ID);
    Serial.print(F(", x "));
    Serial.print(tag.xCenter);
    Serial.print(F(", y "));
    Serial.println(tag.yCenter);
  }
  Serial.print(F("CAMERA tags in view: "));
  Serial.println(tags_seen);
}

/* CAMERA MODEL (Milestone 2, Tests 3 and 5)
*  Pinhole camera. For a tag at depth Z in front of the lens:
*      Z = TAG_PX_PER_CM * S / height_px + RANGE_B
*      tan(a) = (CAM_X_CENTER - xCenter) / CAM_FOCAL_PX
*  S is the printed tag size, outer edge to outer edge. Height gives the
*  range, not width, because width shrinks when a face is seen at an angle. */
const float TAG_PX_PER_CM = 208.2;   // [px per cm of printed tag] 3435 / 16.5 (Test 3)
const float RANGE_B = -0.3;          // [cm] Test 3
const float CAM_X_CENTER = 156.0;    // [px] xCenter of a tag dead ahead (Test 5)
const float CAM_FOCAL_PX = 314.2;    // [px] Test 5, 0.55 deg rms over 13 aims
const float CAM_FWD_CM = 11.5;       // [cm] lens ahead of the middle of the axle (ruler)
const int LOOK_FRAMES = 5;           // camera frames averaged per look
const unsigned long LOOK_MS = 700;   // [ms] give up a look after this long


/* Average one tag's box over up to LOOK_FRAMES new camera frames
*  (Milestone 2).
*
*  @param tag_id     ID of the tag
*  @param x_center   set to the box centre [px]
*  @param height_px  set to the box height [px]
*  @param width_px   set to the box width [px]
*  @return frames the tag was seen in (0 = not in view), -1 = no reply from the HuskyLens
*/
int readTagBox(int tag_id, float &x_center, float &height_px, float &width_px) {
  int frames_seen = 0;
  int replies = 0;
  float sum_x = 0;
  float sum_height = 0;
  float sum_width = 0;
  int last_frame = -1;
  unsigned long last_new_ms = 0;
  unsigned long start_ms = millis();
  while (frames_seen < LOOK_FRAMES && millis() - start_ms < LOOK_MS) {
    if (!cam.request()) {
      continue;
    }
    replies++;
    int frame = cam.frameNumber();   // the camera is slower than we ask: skip repeats
    if (frame == last_frame && millis() - last_new_ms < 100) {
      continue;
    }
    last_frame = frame;
    last_new_ms = millis();
    while (cam.available()) {
      HUSKYLENSResult block = cam.read();
      if (block.command == COMMAND_RETURN_BLOCK && block.ID == tag_id) {
        sum_x += block.xCenter;
        sum_height += block.height;
        sum_width += block.width;
        frames_seen++;
        break;
      }
    }
  }
  if (replies == 0) {
    return -1;
  }
  if (frames_seen > 0) {
    x_center = sum_x / frames_seen;
    height_px = sum_height / frames_seen;
    width_px = sum_width / frames_seen;
  }
  return frames_seen;
}


/* Range and heading to a cube's tag from the middle of the axle
*  (Milestone 2 model, with the lens CAM_FWD_CM ahead of the axle).
*
*  @param tag_id       ID of the tag
*  @param range_cm     set to the range from the axle to the tag face [cm]
*  @param heading_deg  set to the direction to the tag [deg], + = left
*  @return TAG_FOUND, TAG_NOT_SEEN or CAMERA_NO_REPLY
*/
int rangeAndHeadingToTag(int tag_id, float &range_cm, float &heading_deg) {
  float x_center = 0;
  float height_px = 0;
  float width_px = 0;
  int frames_seen = readTagBox(tag_id, x_center, height_px, width_px);
  if (frames_seen < 0) {
    return CAMERA_NO_REPLY;
  }
  if (frames_seen == 0) {
    return TAG_NOT_SEEN;
  }
  float depth_cm = TAG_PX_PER_CM * CUBE_TAG_CM / height_px + RANGE_B;
  float side_cm = depth_cm * (CAM_X_CENTER - x_center) / CAM_FOCAL_PX;
  float fwd_cm = depth_cm + CAM_FWD_CM;
  range_cm = sqrt(fwd_cm * fwd_cm + side_cm * side_cm);
  heading_deg = atan2(side_cm, fwd_cm) * RAD_TO_DEG;
  Serial.print(F("LOOK id:"));
  Serial.print(tag_id);
  Serial.print(F(", h_px:"));
  Serial.print(height_px, 1);
  Serial.print(F(", range_cm:"));
  Serial.print(range_cm, 1);
  Serial.print(F(", heading_deg:"));
  Serial.println(heading_deg, 1);
  return TAG_FOUND;
}


/* How far a tag's face is turned away from the camera. Turning a square
*  tag about its upright axis shrinks its width but not its height:
*
*        seen square on        turned by a
*         +--------+            +-----+
*         |        | h          |     | h       width = h cos(a)
*         +--------+            +-----+
*             h                h cos(a)
*
*  so a = acos(width / height). It gives the size of the turn only, not
*  which way, because a face turned left and one turned right look the same.
*  Point the robot at the tag first (heading near 0) so the box is not
*  squeezed by the edge of the lens.
*
*  @param tag_id  ID of the tag
*  @return the tilt [deg], 0 to 90, or -1 if the tag is not in view
*/
float tagTiltDeg(int tag_id) {
  float x_center = 0;
  float height_px = 0;
  float width_px = 0;
  if (readTagBox(tag_id, x_center, height_px, width_px) <= 0) {
    return -1;
  }
  float ratio = min(width_px / height_px, 1.0f);   // a ratio over 1 is pixel noise on a square face
  float tilt_deg = acos(ratio) * RAD_TO_DEG;
  Serial.print(F("TILT id:"));
  Serial.print(tag_id);
  Serial.print(F(", w_px:"));
  Serial.print(width_px, 1);
  Serial.print(F(", h_px:"));
  Serial.print(height_px, 1);
  Serial.print(F(", tilt_deg:"));
  Serial.println(tilt_deg, 1);
  return tilt_deg;
}


/* Find the tag IDs in one camera frame that are not removed yet, biggest
*  box (nearest) first.
*
*  @param ids      filled with up to MAX_TAG_ID tag IDs, nearest first
*  @return how many were found, 0 if none or no reply
*/
int newTagsInView(int ids[]) {
  if (!cam.request()) {
    return 0;
  }
  int count = 0;
  int heights[MAX_TAG_ID];
  while (cam.available()) {
    HUSKYLENSResult block = cam.read();
    if (block.command != COMMAND_RETURN_BLOCK || block.ID < 1 || block.ID > MAX_TAG_ID || tag_done[block.ID]) {
      continue;
    }
    int slot = count;   // insert in order, biggest box first
    while (slot > 0 && heights[slot - 1] < block.height) {
      ids[slot] = ids[slot - 1];
      heights[slot] = heights[slot - 1];
      slot--;
    }
    ids[slot] = block.ID;
    heights[slot] = block.height;
    count++;
    if (count == MAX_TAG_ID) {
      break;
    }
  }
  return count;
}
