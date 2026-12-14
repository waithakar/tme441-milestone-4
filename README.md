# TME 441 – Milestone 4: Cleaning Up the Playpen

**Fall 2026 | AA Team 2**  
**Team members:** Nestor Castro, Isaac Waithaka, and Mark Medina

## Project objective

The purpose of this milestone is to develop an autonomous robot that can locate, pick up, remove, and turn over blocks inside a 150 × 150 cm play area. The field contains two to four randomly placed cubes, each measuring 75 mm per side. Each cube has a unique AprilTag ID that is repeated on all six faces.

Our solution combines the motor control developed in Milestone 1, the camera and ultrasonic ranging from Milestone 2, and the forklift mechanism from Milestone 3. For Milestone 4, these systems are integrated with position tracking and autonomous mission planning. The robot is designed to remain inside the field during its search, transport blocks toward the nearest boundary, flip them 180°, and return to its initial position and heading.

## Getting started

1. Open `tme441-milestone-4.ino` in the Arduino IDE with its supporting files in the same sketch folder.
2. Select the Arduino Mega 2560 and the appropriate serial port, then upload the program.
3. After powering on the robot, manually lower the forklift ledges to floor level using `h` with a negative distance in millimeters. Send `z` to establish the lift zero. The mechanism has no limit switch.
4. Place the robot at the origin `(0, 0)` facing the positive x-direction.
5. Send `e` through the Serial Monitor to begin the autonomous mission.

### Serial commands

| Command | Description |
| --- | --- |
| `e` | Execute the complete cleaning mission. |
| `o` / `p` | Reset the pose at the origin / display the current pose. |
| `m cm` | Drive a specified distance in centimeters; negative values reverse. |
| `t deg` | Rotate by a relative angle in degrees. Positive angles turn left. |
| `a deg` | Turn to an absolute field heading. |
| `v id` | Report camera range, heading, and tilt for a tag ID. |
| `r` / `c` | Read ultrasonic range / visible camera tags. |
| `s 1` through `s 6` | Execute individual grab and carry steps. |
| `l` / `d [cm]` / `f` | Lift and hold / carry / flip. |
| `h mm` / `z` / `j deg` | Move the lift / zero the lift / adjust the jaws. |
| `?` / `x` / `g` | Display status / stop / resume. |

## System components

| Component | Function |
| --- | --- |
| Arduino Mega 2560 | Central controller for navigation, sensing, and actuation. |
| Two DC gearmotors with encoders | Differential-drive movement and position estimation; 1632.7 counts per revolution with 8 cm wheels. |
| HuskyLens 2 (Serial3) | AprilTag identification, distance, bearing, and face-angle estimation. |
| HC-SR04 ultrasonic sensor | Close-range positioning and verification of tipping motion. |
| 28BYJ stepper motor and string spool | Vertical movement of the forklift carriage. |
| SG90 servo and rack-and-pinion mechanism | Controls the gripping jaws and tipping ledges. |
| HC-05 Bluetooth module (pins 0 and 1) | Wireless serial communication and program upload. |

### Physical robot assembly

The completed robot integrates the differential-drive platform,
Arduino Mega 2560, HuskyLens camera, and custom forklift
mechanism developed during the previous milestones.

| Front view | Side view | Top view |
| :---: | :---: | :---: |
| <img src="docs/Front%20View.jpg" width="230"> | <img src="docs/side%20view.jpg" width="230"> | <img src="docs/Top%20View.jpg" width="230"> |
| Lifting and gripping mechanism | Robot chassis and forklift assembly | Electronics and sensor layout |
## Autonomous mission

The `runMission()` function coordinates the entire operation. It checks that the lift has been zeroed, resets the robot pose and tag history, opens the jaws, and raises the carriage out of the sensors' field of view.

Once a previously unprocessed cube is detected within the play area, the robot aims at it, corrects its approach angle when necessary, picks it up, transports it outside the field, performs two tipping operations, and backs away. The search then resumes from the same lookout. Each failed cube-handling sequence is allowed one additional attempt before that cube is skipped. The mission ends after all lookout locations have been visited or four cubes have been removed, followed by a return to `(0, 0)` facing +x.

![Autonomous mission logic](docs/mission-flow.png)

*Figure 1. Mission sequence and repeated cube-handling routine.*

## Navigation and motion control

### Encoder-based position tracking

The robot uses dead reckoning to estimate its x-coordinate, y-coordinate, heading and traveled distance. The pose is updated every 20 ms with the motor controller. With an 8 cm wheel diameter, the encoder conversion is:

$$
C = \frac{1632.7}{\pi(8)} = 64.96\ \text{ticks/cm}
$$

For changes in left and right encoder counts, the corresponding wheel distances and robot motion are:

$$
\Delta s_L = \frac{\Delta L}{C},\quad \Delta s_R = \frac{\Delta R}{C}
$$

$$
\Delta s = \frac{\Delta s_L+\Delta s_R}{2},\quad \Delta\theta = \frac{\Delta s_R-\Delta s_L}{W}
$$

The effective track width, $W$, is 17.2 cm. The midpoint heading is used to update the position:

$$
x_{new}=x+\Delta s\cos(\theta+\Delta\theta/2)
$$

$$
y_{new}=y+\Delta s\sin(\theta+\Delta\theta/2)
$$

Heading is calculated from total encoder counts and remains unwrapped for multi-revolution calibration. The `turnTo()` function wraps the requested heading difference to select the shorter rotation.

### Driving improvements

The wheel controller uses feedforward and PI feedback. The proportional gain is 0.15 and integral gain is 0.0004. Left-wheel feedforward constants are 58.6 and 0.0820; right-wheel constants are 54.7 and 0.0859.

To reduce sudden acceleration, the target speed starts at 200 ticks/s and increases at 3000 ticks/s² until it reaches the requested speed. Heading hold adjusts the two wheel speeds in opposite directions using a gain of 1500 ticks/s per radian, with correction limited to 200 ticks/s. Turns slow from 1000 to 300 ticks/s during the final 15°, with braking approximately 1.2° early. Point-to-point driving compensates for coasting by stopping 1.5 cm short of its target.

The starter motor controller was also revised to avoid division by zero in anti-windup when the integral gain is zero, preserve independent encoder history for pose estimation, and update the pose before resetting the PID controller or calculating a new turn.

### Search coverage

The robot first performs a 90° sweep at the starting corner. It then performs a full rotation at each of four lookout positions:

| Lookout | x (cm) | y (cm) |
| --- | ---: | ---: |
| 1 | 37.5 | 37.5 |
| 2 | 112.5 | 37.5 |
| 3 | 112.5 | 112.5 |
| 4 | 37.5 | 112.5 |

The maximum geometric distance from a quadrant center to its corners is approximately 53 cm. This is within the nominal camera detection range of about 60 cm. Continuous scanning at 300 ticks/s per wheel produces a rotation rate near 31°/s. Camera queries occur every 100 ms, or roughly every 3° of rotation. A detected tag is checked again using five stationary frames.

![Search positions and coverage](docs/search-pattern.png)

*Figure 2. Search locations and nominal coverage of the play area.*

## Block detection and alignment

The HuskyLens provides the tag ID, center position, width, and height. The calibrated model estimates depth from tag height rather than width because horizontal face rotation reduces the apparent width. For a 7 cm printed tag with height $h$ in pixels:

$$
Z=\frac{208.2(7)}{h}-0.3
$$

Using pixel center $u$, the lateral and forward distances relative to the axle are calculated as:

$$
y_c=Z\frac{156-u}{314.2},\quad x_c=Z+11.5
$$

The estimated range is $r=\sqrt{x_c^2+y_c^2}$ and bearing is $\beta=\mathrm{atan2}(y_c,x_c)$. The cube center is estimated using the robot pose, the measured bearing, and a 3.75 cm offset from the visible face. Tags outside the field (with a 3 cm tolerance) and IDs already processed are rejected.

The apparent aspect ratio of the tag also provides an estimate of horizontal face rotation:

$$
\alpha=\cos^{-1}(w/h)
$$

For measured rotations below 15°, the jaws and backrest are used to straighten the cube during pickup. For larger angles, `alignToFace()` tests a candidate approach point 53.75 cm from the estimated cube center and measures the tag again. If the angle does not decrease, the alternate approach side is used. Candidate positions within 12 cm of a boundary are skipped. This method is needed because the width-to-height ratio does not identify the direction of rotation by itself.

![Cube alignment geometry](docs/cube-alignment.png)

*Figure 3. Candidate approach positions for a rotated cube.*

## Pickup, transport, and flipping

### Collecting the cube

The camera provides the initial approach direction, with a second measurement at approximately 50 cm when needed. The ultrasonic sensor then supplies the final range using the median of five readings. The robot stops at a sonar distance of 6.7 cm, leaving a 2 cm gap for lowering the jaws. The open jaws are lowered to 4 mm, the robot advances 2.5 cm, and the jaws close to 166°. The carriage lifts the cube to 120 mm so it does not obstruct the camera or sonar. Camera-based pickup is available as a fallback when sonar returns no echo.

### Selecting an exit boundary

The navigation routine compares the four perpendicular distances from the robot's estimated position to the field edges:

| Boundary | Distance (cm) | Heading |
| --- | --- | ---: |
| Right | `150 - x` | 0° |
| Top | `150 - y` | 90° |
| Left | `x` | 180° |
| Bottom | `y` | 270° |

The smallest distance determines the exit direction. The center of a held cube is approximately 20.95 cm ahead of the axle. To place the entire cube 3 cm outside the field, the nominal travel distance is:

$$
d_{carry}=d-20.95+3.75+3=d-14.2\ \text{cm}
$$

For example, at `(40, 30)` the bottom boundary is closest, so the robot turns to 270° and the nominal carrying distance is 15.8 cm. Carrying speed is 1000 ticks/s. This method selects the nearest boundary from the robot pose rather than directly from the cube center.

![Carrying distance geometry](docs/carry-geometry.png)

*Figure 4. Forklift and block offsets used to calculate the required boundary clearance.*

### Turning the cube upside down

Rather than rotating the cube in the air, the forklift raises one edge while the opposite bottom edge acts as a pivot. The jaws close to the ledge setting of 133°, allowing the cube to rotate freely. The carriage rises to 70 mm and waits 0.8 seconds for the cube to settle before the jaws reopen.

Once the cube rotates past 45°, its center of mass crosses the pivot and gravity completes the tip. Two successive 90° tips invert the cube. For a 75 mm cube with an assumed mass of 50 g, the estimated initial lifting force is approximately 0.25–0.39 N, depending on the ledge contact point. The ideal near-edge rise to reach 45° is about 53 mm; the selected 70 mm lift provides additional travel.

![Forces during tipping](docs/flip-mechanics.png)

*Figure 5. Free-body diagram of a cube rotating around its far bottom edge.*

After each tip, the ultrasonic reading must exceed 9.7 cm for the tip to count. Up to four attempts are allowed to complete two accepted tips. This is an indirect check of cube displacement, not a direct measurement of which face is on top, because every face has the same tag ID.

## Program structure

| File | Responsibility |
| --- | --- |
| `tme441-milestone-4.ino` | Main sketch, configuration, serial interface, and lift, grab, carry and flip tasks. |
| `motor_control.h` | Wheel speed feedback, feedforward, anti-windup, and encoder-based pose tracking. |
| `driving.ino` | Straight driving, heading correction, turning, and forklift actuator control. |
| `navigation.ino` | Search locations, target alignment, block handling, nearest-boundary selection, and return to origin. |
| `sensors.ino` | Ultrasonic measurements and camera-based range, bearing, and tilt calculations. |

### Selected calibration values

| Parameter | Value |
| --- | --- |
| `TICKS_PER_CM` | 64.96 |
| `TRACK_WIDTH` | 17.2 cm |
| `RAMP_ACCEL` / `RAMP_START` | 3000 ticks/s² / 200 ticks/s |
| `K_HEADING` / `MAX_STEER` | 1500 ticks/s per rad / 200 ticks/s |
| `SPIN_SPEED` / `SPIN_LOOK_MS` | 300 ticks/s / 100 ms |
| `RELOOK_RANGE_CM` / `TILT_MIN_DEG` | 50 cm / 15° |
| `STAND_MARGIN_CM` / `BLOCK_GAP_CM` | 12 cm / 2 cm |
| `JAW_OPEN` / `JAW_LEDGE` / `JAW_GRIP` | 50° / 133° / 166° |
| `CARRY_MM` / `FLIP_MM` | 120 mm / 70 mm |
| `CLEAR_CM` | 3 cm |
| `FLIP_TIPS` / `FLIP_ATTEMPTS` | 2 / 4 |
| `MAX_TRIES` / `MAX_BLOCKS` | 2 / 4 |

## Testing and development results

The team tested the individual subsystems before evaluating the complete mission. Results from the team test notes are summarized below.

| Date | Test | Observed result |
| --- | --- | --- |
| Dec. 9 | Three laps of a 150 cm square | Turns within 0.8°; about 1.6 cm driving overshoot; encoder-estimated loop closure within about 2 cm. |
| Dec. 10 | Straight driving before heading correction | Approximately 4° leftward deviation over 150 cm. |
| Dec. 10 | Straight driving with heading correction | 0.3° final heading error and 0.6 cm sideways deviation. |
| Dec. 10 | Five full rotations | Encoder heading 1799.6°; actual rotation approximately 3° beyond target. |
| Dec. 10 | Initial autonomous mission | One of three cubes removed; return position about 25 cm off. |
| Dec. 10 | Improved autonomous mission | Three of three cubes removed, with two tips each; return position about 10 cm off. |
| Dec. 14 | Camera face-angle testing | Nominal angles of 0°, 15°, 30°, and 45° produced readings of 0°, 16.3°, 29.9°, and 45.8°. |
| Dec. 14 | Final mission with two rotated cubes | All mission stages reported successful. |

The initial tests exposed problems with abrupt acceleration, missed camera detections, accumulated navigation error, and inconsistent pickup and tipping. The principal improvements were gradual acceleration, heading correction, continuous camera scanning, resetting the processed-tag list before each mission, and limited retries for failed operations. Some experimental changes on December 10 reduced performance and were reverted before the final run.

## Robot demonstration

The following 30-second time-lapse demonstrates the robot's
operation during development testing on December 10, 2026.

[Watch or download the Milestone 4 demonstration video](https://github.com/waithakar/tme441-milestone-4/raw/refs/heads/main/docs/Milestone4_Demo_Clean.mp4)

## Conclusion and limitations

The final December 14 test demonstrated the integrated cleaning sequence with two rotated cubes. The system combines closed-loop wheel speed control, dead reckoning, camera-based alignment, ultrasonic ranging, and mechanical block manipulation into one autonomous routine.

Dead reckoning remains sensitive to wheel slip and accumulated position error. Camera angle estimates become coarse for small or distant tags, and sonar verification cannot independently establish final cube orientation. The nearest-boundary strategy is based on the robot position and does not guarantee obstacle-free travel. The final test notes do not provide a numerical return-position error or establish successful operation for every possible four-cube arrangement.

## Credits

Developed by **Nestor Castro, Isaac Waithaka, and Mark Medina (AA Team 2)** for TME 441 Mechatronics, Fall 2026. Starter code provided by Matthew Ford. Technical documentation, figures, and reported test results are based on Isaac Waithaka's team milestone summary dated December 14, 2026.
