/* Motor Control Library
*  Utilities for configuring and controlling DC motors.
*  Includes PID feedback control and dead reckoning for robot pose estimation.
*
*  @author Matthew Ford
*  @version 2026
*
*  Feedforward added by AA Team 2 (Milestone 1 extra labor, Option 2).
*  Dead reckoning (robot_pose) from Dr. Ford's Milestone 4 library, merged
*  into our Milestone 3 file by AA Team 2.
*
*  This is the polled version: updatePID() does the math itself once every
*  PID_INT ms, so call it in a fast loop. On the Mega the Servo library uses
*  Timer5, so the Timer5 interrupt version from November cannot be used.
*/

// Robot pose: where the robot is, in the play pen frame
struct RobotPose {
  float x;      // X position [cm]
  float y;      // Y position [cm]
  float theta;  // Heading [rad], CCW positive, 0 = +x. Not wrapped: it keeps counting past 2 pi
  float s;      // Total distance traveled [cm]
};

RobotPose robot_pose = {0, 0, 0, 0};  // the start corner, facing +x

// Dead reckoning constants
const float COUNTS_PER_REV = 1632.7;                           // encoder counts per wheel turn
const float WHEEL_D_CM = 8.0;                                  // wheel diameter [cm]
const float TICKS_PER_CM = COUNTS_PER_REV / (PI * WHEEL_D_CM); // 1632.7 / 25.13 = 64.96
const float TRACK_WIDTH = 17.2;                                // [cm] effective, calibrated by turns in Milestone 1

// Motor pins
#define RMOTOR 0
#define RMOTOR_DIR_A 12
#define RMOTOR_DIR_B 11
#define RMOTOR_SPD 10

#define LMOTOR 1
#define LMOTOR_DIR_A 7
#define LMOTOR_DIR_B 8
#define LMOTOR_SPD 9

// PID timing
#define PID_INT 20       // [ms] PID and pose update interval
#define PID_REP_INT 50   // [ms] log interval

// Feedback gains, plain PID (Milestone 1 tuning)
const float K_P = 0.16;
const float K_I = 0.0013;
const float K_D = 0.0;

/* Feedforward model:  pwm_ff = K_S + K_V * |desired speed|  (sign follows direction)
*  Fitted from characterization run 2 (Oct 29, on the floor, 40 readings):
*  left R^2 = 0.974, right R^2 = 0.969. */
const float K_S_L = 58.6;      // [PWM] left wheel offset (deadband)
const float K_V_L = 0.0820;    // [PWM per tick/s] left wheel slope
const float K_S_R = 54.7;      // [PWM] right wheel offset
const float K_V_R = 0.0859;    // [PWM per tick/s] right wheel slope
const long FF_DEADZONE = 20;   // [ticks/s] smaller desired speeds get no feedforward

// Feedback gains with feedforward on: the model supplies most of the PWM, so feedback is gentler
const float K_P_FF = 0.15;
const float K_I_FF = 0.0004;   // chosen in Test 5 (0.0002 vs 0.0004)
const float K_D_FF = 0.0;

bool USE_FEEDFORWARD = true;   // false = plain PID, for comparison tests
bool USE_FEEDBACK = true;      // false = feedforward only, to check the model by itself

// Controller memory (resetPID() clears it)
unsigned long last_pid_time = 0;
unsigned long last_pid_rep_time = 0;
long last_enc_l = 0;
long last_enc_r = 0;
long err_int_l = 0;
long err_int_r = 0;
long last_speed_l = 0;
long last_speed_r = 0;

// Pose memory: kept apart from the PID memory, so resetPID() never drops ticks
long pose_enc_l = 0;
long pose_enc_r = 0;

// Pin order chosen so both encoders count up when the robot drives forward
Encoder enc_r(3, 20);
Encoder enc_l(21, 2);


/* Turn a motor on at a PWM command.
*
*  @param motor  LMOTOR or RMOTOR
*  @param speed  -255 to 255, negative = backwards
*/
void motorOn(int motor, int speed) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, (speed > 0));
    digitalWrite(LMOTOR_DIR_B, !(speed > 0));
    analogWrite(LMOTOR_SPD, abs(speed));
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, (speed > 0));
    digitalWrite(RMOTOR_DIR_B, !(speed > 0));
    analogWrite(RMOTOR_SPD, abs(speed));
  }
}


/* Stop a motor fast (electronic braking).
*
*  @param motor  LMOTOR or RMOTOR
*/
void motorHalt(int motor) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, LOW);
    digitalWrite(LMOTOR_DIR_B, LOW);
    digitalWrite(LMOTOR_SPD, HIGH);
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, LOW);
    digitalWrite(RMOTOR_DIR_B, LOW);
    digitalWrite(RMOTOR_SPD, HIGH);
  }
}


void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);
  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}


/* Feedforward: turn a desired speed into a PWM guess from the motor model.
*
*  @param speed  desired speed [ticks/s], negative = backwards
*  @param k_s    offset for this wheel [PWM]
*  @param k_v    slope for this wheel [PWM per tick/s]
*  @return PWM guess with the sign of the desired speed
*/
int feedForward(long speed, float k_s, float k_v) {
  if (!USE_FEEDFORWARD) {
    return 0;
  }
  if (speed > -FF_DEADZONE && speed < FF_DEADZONE) {
    return 0;
  }
  float pwm = k_s + k_v * fabs((float)speed);
  if (speed < 0) {
    pwm = -pwm;
  }
  return (int)pwm;
}


/* Dead reckoning: move robot_pose by what the wheels turned since the last
*  call. Called by updatePID() every PID_INT ms and by resetPID(), so the
*  coast after a stop is counted too.
*
*  Position uses the midpoint heading, theta + d_theta / 2, which cuts the
*  error during turns. The heading itself comes from the total encoder
*  difference since power on, so small rounding errors never add up.
*/
void updatePose() {
  long curr_enc_l = enc_l.read();
  long curr_enc_r = enc_r.read();
  float delta_s_l = (curr_enc_l - pose_enc_l) / TICKS_PER_CM;            // [cm] left wheel
  float delta_s_r = (curr_enc_r - pose_enc_r) / TICKS_PER_CM;            // [cm] right wheel
  float delta_s = (delta_s_l + delta_s_r) / 2.0;                         // [cm] robot centre
  float half_delta_theta = (delta_s_r - delta_s_l) / TRACK_WIDTH / 2.0;  // [rad]

  robot_pose.x += delta_s * cos(robot_pose.theta + half_delta_theta);
  robot_pose.y += delta_s * sin(robot_pose.theta + half_delta_theta);
  robot_pose.theta = (curr_enc_r - curr_enc_l) / TICKS_PER_CM / TRACK_WIDTH;
  robot_pose.s += delta_s;

  pose_enc_l = curr_enc_l;
  pose_enc_r = curr_enc_r;
}


/* Set the pose to the start corner: x = 0, y = 0, facing +x. Zeroes the
*  encoders too, because the heading is worked out from their total
*  difference. Call it with the robot sitting on the start mark. */
void resetPose() {
  enc_l.write(0);
  enc_r.write(0);
  pose_enc_l = 0;
  pose_enc_r = 0;
  last_enc_l = 0;
  last_enc_r = 0;
  robot_pose = {0, 0, 0, 0};
}


/* Print the pose on one line: x and y [cm], heading [deg], distance [cm]. */
void printPose() {
  Serial.print(F("POSE x:"));
  Serial.print(robot_pose.x, 1);
  Serial.print(F(", y:"));
  Serial.print(robot_pose.y, 1);
  Serial.print(F(", theta_deg:"));
  Serial.print(robot_pose.theta * RAD_TO_DEG, 1);
  Serial.print(F(", s:"));
  Serial.println(robot_pose.s, 1);
}


/* Log one line for the Serial Plotter: desired and measured speeds, the
*  feedforward and integral parts of the left command, both commands, and
*  the pose. */
void printPIDReport(long speed_l, long speed_meas_l, long speed_meas_r, int u_FF_l, int u_I_l, int u_l, int u_r) {
  Serial.print(F("time:"));
  Serial.print(millis());
  Serial.print(F(", v_des_l:"));
  Serial.print(speed_l);
  Serial.print(F(", v_meas_l:"));
  Serial.print(speed_meas_l);
  Serial.print(F(", v_meas_r:"));
  Serial.print(speed_meas_r);
  Serial.print(F(", ff_l:"));
  Serial.print(u_FF_l);
  Serial.print(F(", i_l:"));
  Serial.print(u_I_l);
  Serial.print(F(", voltage_l:"));
  Serial.print(u_l);
  Serial.print(F(", voltage_r:"));
  Serial.print(u_r);
  Serial.print(F(", x:"));
  Serial.print(robot_pose.x, 1);
  Serial.print(F(", y:"));
  Serial.print(robot_pose.y, 1);
  Serial.print(F(", theta_deg:"));
  Serial.println(robot_pose.theta * RAD_TO_DEG, 1);
}


/* Update the motor commands with feedforward plus feedback, and the pose.
*  Call it in a fast loop; it only acts once every PID_INT ms.
*
*  @param speed_l  desired left speed [ticks/s]
*  @param speed_r  desired right speed [ticks/s]
*  @param report   print the log every PID_REP_INT ms
*/
void updatePID(long speed_l, long speed_r, bool report) {
  unsigned long curr_time = millis();
  long dt = curr_time - last_pid_time;
  if (dt < PID_INT) {
    return;
  }
  long curr_enc_l = enc_l.read();
  long curr_enc_r = enc_r.read();
  long speed_meas_l = (1000 * (curr_enc_l - last_enc_l)) / dt;
  long speed_meas_r = (1000 * (curr_enc_r - last_enc_r)) / dt;

  float kp = USE_FEEDFORWARD ? K_P_FF : K_P;
  float ki = USE_FEEDFORWARD ? K_I_FF : K_I;
  float kd = USE_FEEDFORWARD ? K_D_FF : K_D;

  // Anti windup: the integral alone may never ask for more than 255 PWM.
  // The check on ki avoids Ford's 255 / K_I divide by zero when K_I is 0.
  long err_l = speed_l - speed_meas_l;
  long err_r = speed_r - speed_meas_r;
  err_int_l += err_l * dt;
  err_int_r += err_r * dt;
  if (ki > 0) {
    long max_err_i = 255 / ki;   // 637,500 with K_I_FF
    err_int_l = constrain(err_int_l, -max_err_i, max_err_i);
    err_int_r = constrain(err_int_r, -max_err_i, max_err_i);
  }

  int u_P_l = kp * err_l;
  int u_P_r = kp * err_r;
  int u_I_l = ki * err_int_l;
  int u_I_r = ki * err_int_r;
  int u_D_l = kd * (float)(speed_meas_l - last_speed_l) / dt;
  int u_D_r = kd * (float)(speed_meas_r - last_speed_r) / dt;
  if (!USE_FEEDBACK) {
    u_P_l = 0; u_I_l = 0; u_D_l = 0;
    u_P_r = 0; u_I_r = 0; u_D_r = 0;
  }

  int u_FF_l = feedForward(speed_l, K_S_L, K_V_L);
  int u_FF_r = feedForward(speed_r, K_S_R, K_V_R);
  int u_l = constrain(u_FF_l + u_P_l + u_I_l + u_D_l, -255, 255);
  int u_r = constrain(u_FF_r + u_P_r + u_I_r + u_D_r, -255, 255);
  motorOn(LMOTOR, u_l);
  motorOn(RMOTOR, u_r);

  updatePose();

  last_enc_l = curr_enc_l;
  last_enc_r = curr_enc_r;
  last_pid_time = curr_time;
  last_speed_l = speed_meas_l;
  last_speed_r = speed_meas_r;

  if (report && curr_time - last_pid_rep_time >= PID_REP_INT) {
    printPIDReport(speed_l, speed_meas_l, speed_meas_r, u_FF_l, u_I_l, u_l, u_r);
    last_pid_rep_time = curr_time;
  }
}


/* Clear the controller memory before a new move, so an old integral or a
*  long gap since the last update cannot kick the wheels. The pose is
*  brought up to date first, so ticks turned since the last update count. */
void resetPID() {
  updatePose();
  last_pid_time = millis();
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  err_int_l = 0;
  err_int_r = 0;
  last_speed_l = 0;
  last_speed_r = 0;
}
