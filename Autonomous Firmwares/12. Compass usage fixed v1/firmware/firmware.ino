// ======================================== MAZE SETTINGS (edit here) ========================================
// The robot faces N at the start (N = forward, E = right). x counts cells to the E, y to the N; (0,0) is the SW corner.
#define MAZE_W          14           // cells along x (E-W: left-right as the robot stands at the start)
#define MAZE_H          9          // cells along y (N-S: forward-back as the robot stands at the start)
                                   // Which one really runs forward is chosen at the 1st BOOTSEL press (orientation):
                                   //   robot ROLLED (one side down)  -> as written: MAZE_W across, MAZE_H forward
                                   //   robot PITCHED (nose up / down) -> swapped:   MAZE_H across, MAZE_W forward
                                   // The start, the goal and the grid are swapped together (x <-> y), so the far corner
                                   // stays the far corner and the centre stays the centre.
#define START_CELL_X    0           // start cell: (0,0) = SW corner, moves N / E go into the maze
#define START_CELL_Y    0
#define GOAL_CELL_X     (MAZE_W - 1)   // goal cell. Corner opposite the start: (MAZE_W - 1, MAZE_H - 1).
#define GOAL_CELL_Y     (MAZE_H - 1)   //   Centre: (MAZE_W / 2, MAZE_H / 2). Any cell: numbers, e.g. 3 and 7.
                                       //   "goal x y" over serial changes it until power-off (send it AFTER the
                                       //   orientation press: that press sets the goal of the chosen orientation).
#define WF_CONTINUOUS   true        // wall following: true = drives continuously along the wall, needs no cell count
                                    //                 false = cell by cell like the flood fill (old)
#define PITCH_FIXED_MM  240.0f      // cell pitch: wall centre to wall centre (corridor + one wall thickness)
#define PITCH_LEARN     false       // false = always PITCH_FIXED_MM (flash value ignored, never saved)
                                    // true  = measured in the maze from opposite wall pairs, starting at PITCH_FIXED_MM,
                                    //         kept in flash ("pitch" over serial shows the fit either way)
// ===========================================================================================================

// 4-motor closed-loop RPM controller, RP2040 (arduino-pico / Earle Philhower core)
// + RC PWM input -> mecanum mixing -> per-wheel rpm setpoints
//
//   core 0: setup()/loop()   -> serial test input + RC read (ISRs) -> setVelocities() + telemetry print
//   core 1: setup1()/loop1() -> PIO encoders + mecanum velocity layer (setVelocities) + PID + PWM/direction pins
//                               + GY-87 AHRS + 4x VL53L0X (I2C0, GP0/GP1), run in the idle time between PID ticks
//
// Easy API (callable from core 0, or anywhere):
//   motorSetRPM(m, rpm)         m = 0..3  (FL, FR, BL, BR), rpm signed, +CW / -CCW
//   motorSetAll(a, b, c, d)
//   motorGetRPM(m)             filtered measured rpm
//   setVelocities(vx, vy, vr)  body velocity target: vx strafe right (m/s), vy forward (m/s), vr rotation clockwise (deg/s).
//                              core 1 turns it into wheel rpm setpoints and closes the yaw rate on the gyro
//   setYawHold(deg)            -1 = no hold, 0..359 = hold this heading in the earth frame (clockwise from north).
//                              angle PID -> yaw-rate target (overrides vr) -> gyro rate loop
//   velocityGet(i)             i = 0..2 -> measured vx, vy (m/s), vr (deg/s) from wheel encoders
//   rcRead(ch)                 RC pulse width in us (0 = no signal)
//   lidarGet(i)                i = 0..3 -> dist1..dist4 in mm, -1 = no valid reading
//   IMU: g_roll g_pitch g_yaw (deg), g_acc[3] g_lin[3] (m/s2, x right / y up / z fwd), g_alt g_vz, g_tempC g_pressPa
//
// Serial (115200):  "rpm 100,200,300,400" -> manual wheel rpm (RC control off)
//                   "rc"                  -> back to RC control
//                   "vel 0.2,0,0"         -> vx,vy (m/s), vr (deg/s) via setVelocities (RC control off)
//                   "hold 90"             -> hold heading 90 deg ("hold -1" = off, "hold" = print)
//                   "auto 1" / "auto 0"   -> side-lidar auto strafe on / off ("auto" = print)
//                   "c"                   -> start/stop magnetometer calibration (rotate in all directions)
//                   "a"                   -> start/abort 6-position accelerometer calibration ("n" = capture each position)
//                   "n"                   -> capture current position during accel calibration
//                   "l"                   -> level calibration (robot on a flat surface) -> roll/pitch trim
//                   "z"                   -> re-zero baro altitude
//                   "m"                   -> compass in the heading filter on / off ("mag" = compass check: data rate,
//                                            field strength, dip, compass heading vs filter yaw)
//                   "cy"                  -> once a second: filter yaw vs compass yaw and how far each moved since "cy"
//                                            ("cy" again = off). Telemetry also carries cyaw (compass only, next to yaw).
//                   "cmp" / "cmp <s>"     -> compass heading loop: state / time constant (default 5 s, smaller = more
//                                            compass, 0 = off = compass inside Madgwick as before). The compass is used
//                                            only with the wheels stopped; "cmp drive 1" = while driving too. At every
//                                            stop the gyro's own drift is learned and removed ("cmp bias 0" = don't)
//
// MAZE (cell moves, ToF only, see the MAZE section): the robot never rotates, N = forward at the BOOTSEL press.
//   Maze size, start, goal, pitch: MAZE SETTINGS at the very top of this file.
//   RC: flick + release the pitch stick = 1 cell N/S, the roll stick = 1 cell E/W (full deflection = 2 cells). Ignored while solving.
//   BOOTSEL after power-up (once the gyro calibration is done, LED off). Each press acts when the button is RELEASED; the
//            tilt is read at the moment it is pressed:
//            1st press = orientation (which side of the maze runs forward), by tilting the robot ~30-45 deg while pressing:
//                ROLLED (left or right side down) -> MAZE_W cells across, MAZE_H forward (as in MAZE SETTINGS). LED: 1 blink
//                PITCHED (nose up or down)        -> swapped: MAZE_H across, MAZE_W forward.                    LED: 2 blinks
//                not clearly one of them          -> 5 fast blinks, nothing chosen: press again
//            2nd press = map choice, by tilting the robot while pressing:
//                nose DOWN (> 20 deg) -> use the map saved by the last run (LED stays on). Nothing saved / saved for the other
//                                        orientation -> new map (LED blinks)
//                nose UP or level     -> new map, the saved one is removed (LED blinks)
//            3rd press (robot on the start cell, facing N, level) = start (heading captured, position = start cell) + SOLVE.
//            Before the start: HOLD BOOTSEL 1.5 s = choices cleared (5 fast blinks), start again at the orientation.
//            With the saved map the flood fill plans on it from the start: straight along the best known path, no dead ends.
//            Every run's map (done / stopped / aborted / limp) is saved to flash once the robot has stood still for 1 s after
//            the run (never while driving): 3 quick LED blinks = saved, safe to power off. (ks / pitch are saved then too.)
//            Before the start the serial port answers only "map", "smap", "goal" and the IMU calibrations / checks
//            (c, a, n, l, z, m, mag, itc, cy, cmp): calibrate with the robot in your hand, no run needed.
//            Not read while solving / moving. To stop: tilt the robot past 60 deg pitch -> LIMP (wheels free, solve stopped),
//            or send "stop". short press while stopped = solve again from where it is (map kept; clears limp, turns back to N first).
//            hold 1.5 s while stopped = new start (heading captured, map cleared, position = start cell). LED on while solving.
//   SUSPECT move (settle offset >= 40 mm, or an odometry snap > 70 mm off): the window measured the error. The cell count is
//            checked (walls seen at the start, the map's walls, side openings passed vs the map): if it checks out (or cannot
//            be checked) the error is corrected right away. If something disagrees: the robot drives to the closest wall the
//            map knows on that axis, stops centred in front of it and takes the position from the map
//            (MOVE result FIXED; NOFIX = no usable wall, count kept; LOST = did not end at the wall).
//   Long corridors (no wall within ~70 cm either way and the wheels cannot do the move alone): LONG LOOK = the two axis
//            sensors switch to long-range high-accuracy mode for one standstill window (~2 s: 200 ms readings, up to 2 m),
//            position from the nearer wall whose cell count the map agrees with, then the move on the wheels (1+ cells).
//            While driving on the wheels, every side opening passed (side sensors 30 mm ahead of the centre) corrects the
//            position at its cell boundary; how far past the post face the sensor cone sees is learned on ToF moves.
//   Solving never gives up while something is left to try:
//            - a move refused / given up before really moving: the flood fill plans around it
//            - a move given up half-way: cell from the wheels, then the re-fix above
//            - flood fill stuck (no path, too many refusals, command limit, or no progress - no new cell, no new best
//              distance to the goal, no move towards it - for 30 s) or position LOST: wall following (hand rule).
//              WF_CONTINUOUS (default): it drives along the hand-side wall and stops only at an opening on that side, a wall
//              ahead or a blockage; it needs no cell count and does not hand back: it runs until you stop it ("stop" / tilt)
//              (WFC_GOAL_STOP = also stop when its rough count says goal). Going round an island (the same rough cell
//              again and again) -> it switches hands. WF_CONTINUOUS false: 1 cell at a time like the flood fill; stuck
//              (circling, boxed in, command limit, no progress for 30 s) -> flood fill again; up to 8 hand-overs per run.
//                   "limp"                -> print limp state ("limp 0" = clear)
//                   "fix"                 -> re-fix status; "fix 0/1" = off/on; "fix ns" / "fix ew" = re-fix on that axis now
//                   "wf"                  -> wall follow status; "wf 0" = flood fill now, "wf 1" = wall follow now, "wf l/r" = hand
//                   "clock"               -> run clock + hurry level; "clock 0/1" = off/on
//                   "prec 0/1"            -> long look: no ToF reference along the move and the wheels cannot do it -> the two
//                                            axis sensors switch to long-range high-accuracy mode for one window (~2 m)
//                   "edge 0/1"            -> side openings passed while driving as position marks (wheel drives, SUSPECT check)
//                   "look ns" / "look ew" -> long look at standstill along that axis: both sensors' readings in long-range
//                                            mode, cells, offset, and what the map says (check the long-range accuracy)
//                   "yaw kp,ki,kd"        -> yaw-rate loop gains ("yaw" = print); "ang kp,ki,kd" -> heading loop gains
//                   "pitch"               -> cell pitch (wall centre to wall centre) + what the maze measures (fit). Fixed at
//                                            PITCH_FIXED_MM unless PITCH_LEARN (MAZE SETTINGS at the top). "pitch 236.5" = set
//                                            by hand (until power-off when fixed), "pitch auto" = measure again (PITCH_LEARN
//                                            only), "pitch clr" = back to PITCH_FIXED_MM
//                   "ks"                  -> wheel slip K per direction N/E/S/W (learned from the main drive of ToF moves);
//                                            "ks strafe,fwd" / "ks n,e,s,w" = set + learn again; "ks clr" = code defaults
//   Run clock (competition time): starts at the first solve after a new start, keeps running through stops / limp.
//            From 60 s on: time still needed (cells to go x s per cell so far x 1.3) > half the time left -> hurry level 1
//            (a bit faster, shorter waits). Needed > time left with < 90 s left, or < 40 s left and the goal 3+ cells away
//            -> level 2 (fast, no waits, no re-fix drives: trades safety for the solve). At 310 s it stops at the next cell.
//                   "solve"               -> same as a short BOOTSEL press (start / stop the flood-fill run)
//                   "goal x y"            -> set the goal cell ("goal" = print)
//                   "go N 2"              -> move 2 cells N (N/E/S/W, n = 1..4), same as an RC flick
//                   "stop"                -> abort the current move now (and the solve run)
//                   "map"                 -> print the map in memory (values + drawing): any time, also before the start
//                   "smap"                -> print the map saved in flash (the one "nose down" would load): any time
//                   "win"                 -> take a standstill window, print readings / walls / free cells / offsets
//                   "reset"               -> new start: heading captured, map cleared, position = start cell (no solve)
//                   "ccal"                -> robot centred in a closed 4-wall cell: measure C_MM[] (print, paste into the code)
//                   "tcal i mm"           -> add a ruler point for sensor i (0 F, 1 B, 2 L, 3 R); "tcal i fit" -> gain/offset + residuals; "tcal i clr"
//                   "mv kp,vmax,vcreep"   -> drive tuning (no args = print)
//                   "tel 0/1"             -> 200 ms telemetry off/on (to read the MOVE lines)
//                   "mzdbg 0/1"           -> drive debug lines (progress, target, speed) every 50 ms

#include <Arduino.h>
#include <strings.h>
#include "hardware/pio.h"
#include <Wire.h>
#include <math.h>
#include <VL53L0X.h>               // "VL53L0X" by Pololu
#include <EEPROM.h>                // arduino-pico: flash-backed, keeps the learned ks

// must live above all functions, or the IDE's auto-prototypes hit "'Rot' does not name a type"
struct Rot { float r11, r21, r31, r32, r33; };

// ===================== CONFIG =====================

#define N_MOTORS 4
#define LIDAR_LEFT  2
#define LIDAR_RIGHT 3
#define LIDAR_FRONT 0
#define LIDAR_BACK  1
#define TELEMETRY_MS 200    // 0 = off
#define RC_PIN_CH1 18
#define RC_PIN_CH2 19
#define RC_PIN_CH3 20
#define RC_PIN_CH4 21
#define RC_CENTER_US     1485
#define RC_DEADBAND_US   5         // center +- this = zero
#define RC_MIN_US        995       // full stick one way
#define RC_MAX_US        1970      // full stick other way
#define RC_REJECT_MIN_US 800       // pulses outside this window are treated as noise
#define RC_REJECT_MAX_US 2200
#define RC_TIMEOUT_MS    100       // rcRead() returns 0 after this long with no valid pulse
#define RC_CH_STRAFE 1             // sideways   (stick right = +)
#define RC_CH_FWD    2             // forward    (stick up    = +)
#define RC_CH_ROT    4             // rotation   (stick right = +, clockwise)
#define SIGN_STRAFE  1.0f          // flip to -1.0f if a channel moves the wrong way
#define SIGN_FWD     1.0f
#define SIGN_ROT     1.0f
#define VEL_PERIOD_US 10000                   // velocity layer update period (100 Hz)
#define RC_UPDATE_MS 20            // RC -> setpoint update rate (50 Hz)
#define SENS_SDA_PIN 0
#define SENS_SCL_PIN 1
#define SENS_I2C_HZ  400000        // TCA9548A max is 400 kHz
#define SENSOR_GUARD_US 900        // a sensor job only starts if at least this much time is left before the next PID tick

// order: a=FL, b=FR, c=BL, d=BR.  encB is always encA+1
struct MotorPins { uint8_t cw, ccw, en, encA; };
static const MotorPins MOT[N_MOTORS] = {
  //  CW  CCW  EN  ENC_A
  {   26,  28, 16,  8 },   // FL  (ENC_B = 9)
  {   11,  10, 15,  6 },   // FR  (ENC_B = 7)
  {   22,  27, 17,  2 },   // BL  (ENC_B = 3)
  {   13,  12, 14,  4 },   // BR  (ENC_B = 5)
};

static const int8_t ENC_DIR[N_MOTORS] = { 1, -1, 1, -1 };  // flip to -1 for a motor if measured rpm is negative while driving CW
static const int8_t WHEEL_DIR[N_MOTORS] = { 1, 1, 1, 1 };  // 1 -1 1 -1 = right wrong way

static const uint8_t LIDAR_INVALID_MAX = 5;   // this many invalid samples in a row -> filtered value = -1

static const int TIME_WAIT_BOOT = 5000;   // time in milliseconds to wait before calibrating the IMU
static const int   WALL_SEEN_MM    = 140;     // a side lidar reading above this (or -1) = no wall on that side
static const int COLLISION_STOP_MM = 50;

static const float COUNTS_PER_REV   = 814.0f;     // x4 decoding -> counts per OUTPUT-shaft (wheel) rev, measured with cpr_calibrator (7 PPR x 4 x ~29)
static const float RPM_MAX          = 520.0f;     // motor limits
static const float MIN_DUTY         = 45.0f;      // duty (of 255) where the motor starts to move
static const float RPM_FILT_ALPHA   = 0.3f;       // measured-rpm EMA (1 = no filter)
static const float INTEG_LIM        = 80.0f;      // max duty contribution of I term
static const float DRIVE_MAX_RPM    = 290.0f;     // max wheel rpm ever commanded: the velocity layer scales all wheels down together,
                                                  // and every setpoint (also "rpm" commands) is clamped to it
static const float RPM_HARD_MAX     = 295.0f;     // a wheel measured above this ...
static const uint32_t RPM_HARD_MS   = 20;         // ... for this long (same direction as its setpoint) is braked
static const float BRAKE_DUTY       = 255.0f;     // brake strength when setpoint = 0 (0 = coast)
static const float BRAKE_MARGIN_RPM = 20.0f;      // brake when measured speed exceeds setpoint by this much (same direction)
static const float WHEEL_RADIUS_M   = 0.030f;     // FILL IN: wheel radius (m)
static const float ROBOT_LX_M       = 0.0375f;    // FILL IN: HALF the distance between front and rear axles (m)
static const float ROBOT_LY_M       = 0.05f;      // FILL IN: HALF the distance between left and right wheel centres (m)
static const float RC_MAX_VX_MS     = 1.20f;      // FILL IN: strafe speed at full stick (m/s)
static const float RC_MAX_VY_MS     = 1.20f;      // FILL IN: forward speed at full stick (m/s)
static const float RC_MAX_VR_DPS    = 780.0f;     // FILL IN: rotation rate at full stick (deg/s)
static const float YAW_I_LIM        = 135.0f;     // max deg/s contribution of the I term
static const float WALL_HOLD_MM     = 92.0f;      // distance kept from the wall when only one side wall is seen
static const float STRAFE_AUTO_MAX  = 0.40f;      // m/s max auto strafe
static const float STRAFE_DB_MM     = 3.0f;       // mm: error deadband (lidar noise), no strafe command inside it
static const float WALL_HOLD_FB_MM  = 70.0f;      // same as WALL_HOLD_MM, for the front/back pair (used while strafing)
static const float LIDAR_EMA_ALPHA  = 0.4f;       // EMA on each valid ToF sample (1 = no filter)
static const float LIDAR_F_CAP_MM   = 1000.0f;     // samples clipped to this before the EMA (out-of-range values like 8190 would drag it)
static const float ANG_DB_IN        = 0.4f;       // deg: heading error below this (and nothing commanded) -> brake, stop driving the wheels
static const float ANG_DB_OUT       = 1.0f;       // deg: heading error above this -> angle loop takes over again

static const uint32_t PWM_FREQ       = 20000;      // Hz
static const uint32_t PID_PERIOD_US  = 2000;      // 1000 Hz loop

static const float K_SLIP_STRAFE_DEF = 0.75f;     // your set values ("ks clr" goes back to these)
static const float K_SLIP_FWD_DEF    = 0.95f;
// slip factor (real body speed / wheel rim speed) per direction of travel: [0] N, [1] E, [2] S, [3] W (same order as D_N..D_W).
// Mecanum wheels often slip differently forward / backward and left / right, so each direction is learned on its own.
static volatile float K_SLIP[4] = { K_SLIP_FWD_DEF, K_SLIP_STRAFE_DEF, K_SLIP_FWD_DEF, K_SLIP_STRAFE_DEF };
static inline float ksX(float v) { return (v >= 0.0f) ? K_SLIP[1] : K_SLIP[3]; }   // E (+x) / W
static inline float ksY(float v) { return (v >= 0.0f) ? K_SLIP[0] : K_SLIP[2]; }   // N (+y) / S

static const bool  YAW_PID_EN = true;

static float YAW_KP       = 1.90f;
static float YAW_KI       = 6.00f;
static float YAW_KD       = 0.015f;  // s: acts on the change of the measured yaw rate (damps fast yaw jitter). Tune 0.005..0.03, 0 = off
static const float YAW_D_ALPHA = 0.6f;  // low-pass on that change (velocity layer runs at 100 Hz)
static float STRAFE_KP    = 0.006f;  // m/s of strafe per mm of error
static float ANG_KP       = 4.0f;     // deg/s per deg of heading error
static float ANG_KI       = 0.0f;
static float ANG_KD       = 0.0f;     // acts on measured yaw rate
static float ANG_I_LIM    = 60.0f;    // deg/s max from I term
static float ANG_RATE_MAX = 360.0f;   // deg/s max rate commanded to the rate loop
static float STRAFE_YAW_FF = -66.0f;
static float KP = 0.48f;
static float KI = 4.80f;
static float KD = 0.00f;

// ===================== SHARED STATE =====================
// 32-bit aligned float accesses are atomic on RP2040, so plain volatiles are fine.
static volatile float g_setpoint[N_MOTORS];
static volatile float g_measured[N_MOTORS];
static volatile bool  g_rcMode = true;             // true = RC drives the wheels, false = serial "rpm" command

uint32_t loopHz=0;

// ---- sensor data: written by core 1, read from either core (aligned 32-bit/16-bit accesses are atomic) ----
// IMU (GY-87). frame: x = right, y = up, z = forward
static volatile float    g_roll, g_pitch, g_yaw;          // deg. roll: right side down +, pitch: nose up +, yaw: clockwise from north 0..360
static volatile float    g_acc[3];                        // m/s^2, raw specific force (x right, y up, z fwd)
static volatile float    g_lin[3];                        // m/s^2, gravity removed
static volatile float    g_alt, g_vz;                     // m, m/s  (baro + accel fused)
static volatile float    g_tempC, g_pressPa;              // BMP180
static volatile float    g_imuTempC;                      // MPU6050 die temperature (C), drives the IMU temperature compensation
static volatile bool     g_magValid;
// compass diagnostics (core 1 -> "mag" command / telemetry): field strength, horizontal part, dip, compass-only heading
static volatile float    g_magB = 0, g_magH = 0, g_magDip = 0, g_magHdg = 0, g_magHz = 0;
static volatile float    g_compYaw = 0;          // compass-only yaw (deg, clockwise from north like g_yaw), smoothed ~0.3 s; no gyro in it
static volatile float    g_magRaw[3];                     // raw chip reading (uT), before offsets
static volatile uint32_t g_imuSeq;                        // +1 on every IMU publish (detect fresh data)
// lidar: 4x VL53L0X, mm, -1 = no valid reading. index 0..3 = dist1..dist4 (TCA ch 7,6,5,4)
static volatile int16_t  g_lidar[4] = {-1, -1, -1, -1};
static volatile float    g_lidarF[4] = {-1, -1, -1, -1};  // EMA-filtered g_lidar (mm), used by the auto centering
static volatile uint32_t g_lidarSeq;                      // +1 on every new lidar sample (any sensor)
static volatile uint32_t g_lidarSeqI[4];                  // +1 on every new sample of sensor i (maze layer: fresh-sample windows)
// status / cross-core commands
static volatile bool     g_sensorsReady = false;
static volatile bool     g_mpuOk, g_qmcOk, g_bmpOk;
static volatile uint8_t  g_mpuWho, g_qmcId, g_tofMask;    // g_tofMask bit i = dist(i+1) found
static volatile bool     g_cmdZero = false;               // core 0 -> core 1: re-zero altitude
static volatile bool     g_cmdMagCal = false;             // core 0 -> core 1: toggle mag calibration
static volatile uint8_t  g_calEvent = 0;                  // core 1 -> core 0: 1 = cal started, 2 = cal finished (core 0 prints, then clears)
static volatile bool g_magUse = true;
// accel 6-position calibration + level calibration
static volatile uint8_t  g_accCmd = 0;                    // core 0 -> core 1: 1 = start/abort, 2 = capture current position
static volatile uint8_t  g_accEvent = 0;                  // core 1 -> core 0: 1 started, 2 captured, 3 rejected (retry), 4 done, 5 aborted (core 0 prints, then clears)
static volatile uint8_t  g_accStep = 0;                   // current position index 0..5
static volatile bool     g_accActive = false;             // accel cal in progress
static volatile bool     g_cmdLevel = false;              // core 0 -> core 1: start level calibration
static volatile uint8_t  g_lvlEvent = 0;                  // core 1 -> core 0: 1 = level cal finished
// velocity layer (runs on core 1)
static volatile float    g_velCmd[3];                     // target: vx (m/s, right +), vy (m/s, fwd +), vr (deg/s, clockwise +)
static volatile float    g_velMeas[3];                    // measured from wheel encoders, same units
static volatile bool     g_velActive = false;             // true = velocity layer drives the wheel setpoints; any motorSetRPM/motorSetAll takes over
static volatile float    g_yawHold = -1.0f;               // -1 = off, 0..359 = hold this heading (earth frame, clockwise from north)
static volatile bool     g_autoStrafe = true;             // true = vx comes from the side lidars (overrides the commanded strafe), false = commanded vx
static volatile bool     g_yawHoldSet = false;            // true once any hold command was given; until then the boot heading is held
static bool g_started = false;

static volatile float g_posX = 0.0f;
static volatile float g_posY = 0.0f;

// ---- tilt kill switch: pitch beyond +-TILT_LIMP_DEG (robot picked up / tipped) -> limp ----
static volatile bool    g_limp = false;           // true = wheels coast, no PID, no velocity layer (core 1). Cleared by core 0
static volatile bool    g_tiltArm = false;        // core 0 -> core 1: detection on (after the start)
static volatile uint8_t g_limpEvent = 0;          // core 1 -> core 0: 1 = went limp
static volatile float   g_limpPitch = 0.0f;       // pitch that triggered it (printed by core 0)
static bool        TILT_EN          = true;       // false = never go limp on tilt
static const float TILT_LIMP_DEG    = 60.0f;      // |pitch| above this ...
static const uint32_t TILT_MS       = 20;         // ... for this long -> limp
static volatile float g_odoX = 0.0f;              // mm, wheel odometry from encoder count deltas (core 1, every PID tick), + = right
static volatile float g_odoY = 0.0f;              // mm, + = forward. Same kinematics + slip factors as g_velMeas, no filter

void motorSetRPM(uint8_t m, float rpm) {
  if (m < N_MOTORS) { g_velActive = false; g_setpoint[m] = constrain(rpm, -DRIVE_MAX_RPM, DRIVE_MAX_RPM); }
}
void motorSetAll(float a, float b, float c, float d) {
  motorSetRPM(0, a); motorSetRPM(1, b); motorSetRPM(2, c); motorSetRPM(3, d);
}
float motorGetRPM(uint8_t m) { return (m < N_MOTORS) ? g_measured[m] : 0.0f; }
int16_t lidarGet(uint8_t i) { return (i < 4) ? g_lidar[i] : (int16_t)-1; }
// vx = strafe right (m/s), vy = forward (m/s), vr = rotate clockwise (deg/s). Callable from either core.
void setVelocities(float vx, float vy, float vr) {
  g_velCmd[0] = vx; g_velCmd[1] = vy; g_velCmd[2] = vr;
  g_velActive = true;
}
// deg < 0 = hold off, 0..359 = hold this heading (earth frame, clockwise from north). Callable from either core.
void setYawHold(float deg) { g_yawHoldSet = true; g_yawHold = (deg < 0.0f) ? -1.0f : fmodf(deg, 360.0f); }
float velocityGet(uint8_t i) { return (i < 3) ? g_velMeas[i] : 0.0f; }

// ===================== ENCODERS (PIO, x4 quadrature) =====================
// One PIO state machine per encoder (pio0 has exactly 4), all running the same program.
// Counting is done in hardware, so no GPIO interrupts and no missed edges.
// Program is pre-assembled with pioasm (no .pio file needed). It reads pins encA, encA+1
// as state = (A<<1)|B, same direction convention as the old software decoder.
static const uint16_t ENC_PIO_INSTR[] = {
  0x0015, 0x0010, 0x0014, 0x0015, 0x0014, 0x0015, 0x0015, 0x0010,
  0x0010, 0x0015, 0x0015, 0x0014, 0x0015, 0x0014, 0x0010, 0x0015,
  0xa04a, 0x0092, 0xa04a, 0x0015, 0x0095, 0xa0c2, 0x8000, 0x60c2,
  0x4002, 0xa0e6, 0xa0a6
};
static PIO  enc_pio = pio0;
static uint enc_sm[N_MOTORS];

// drain the RX FIFO, plus one blocking read that is guaranteed fresh
static int32_t encRaw(int i) {
  int n = pio_sm_get_rx_fifo_level(enc_pio, enc_sm[i]) + 1;
  uint32_t v = 0;
  while (n-- > 0) v = pio_sm_get_blocking(enc_pio, enc_sm[i]);
  return (int32_t)v;
}

static void encInit() {
  static pio_program prog = {};
  prog.instructions = ENC_PIO_INSTR;
  prog.length = sizeof(ENC_PIO_INSTR) / sizeof(ENC_PIO_INSTR[0]);
  prog.origin = 0;
  const uint offset = 0;                                  // program needs offset 0 (jump table)
  pio_add_program_at_offset(enc_pio, &prog, offset);

  for (int i = 0; i < N_MOTORS; i++) {
    uint sm = pio_claim_unused_sm(enc_pio, true);
    enc_sm[i] = sm;
    for (uint p = MOT[i].encA; p < MOT[i].encA + 2u; p++) {
      pio_gpio_init(enc_pio, p);
      gpio_pull_up(p);
    }
    pio_sm_set_consecutive_pindirs(enc_pio, sm, MOT[i].encA, 2, false);

    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset, offset + prog.length - 1);
    sm_config_set_in_pins(&c, MOT[i].encA);
    sm_config_set_in_shift(&c, false, false, 32);         // shift left, no autopush
    sm_config_set_out_shift(&c, true, false, 32);         // shift right, no autopull
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, 1.0f);
    pio_sm_init(enc_pio, sm, offset, &c);
  }
  for (int i = 0; i < N_MOTORS; i++) pio_sm_set_enabled(enc_pio, enc_sm[i], true);
}

static int32_t encCount(int i) { return encRaw(i) * ENC_DIR[i]; }

// ===================== RC PWM INPUT =====================
#define RC_N 4
static const uint8_t RC_PINS[RC_N] = { RC_PIN_CH1, RC_PIN_CH2, RC_PIN_CH3, RC_PIN_CH4 };
static volatile uint32_t rcRise[RC_N];
static volatile uint16_t rcWidth[RC_N];
static volatile uint32_t rcLastMs[RC_N];

static void rcISR(void *arg) {
  int i = (int)(intptr_t)arg;
  uint32_t now = micros();
  if (gpio_get(RC_PINS[i])) {
    rcRise[i] = now;
  } else {
    uint32_t w = now - rcRise[i];
    if (w >= RC_REJECT_MIN_US && w <= RC_REJECT_MAX_US) {
      rcWidth[i]  = (uint16_t)w;
      rcLastMs[i] = millis();
    }
  }
}

static void rcInit() {
  for (int i = 0; i < RC_N; i++) {
    pinMode(RC_PINS[i], INPUT_PULLDOWN);
    attachInterruptParam(RC_PINS[i], rcISR, CHANGE, (void *)(intptr_t)i);
  }
}

// ch = 1..4 (RC channel number). returns pulse width in us, 0 = no signal
uint16_t rcRead(uint8_t ch) {
  if (ch < 1 || ch > RC_N) return 0;
  uint8_t i = ch - 1;
  if (millis() - rcLastMs[i] > RC_TIMEOUT_MS) return 0;
  return rcWidth[i];
}

// pulse width -> -1..+1, zero inside the center deadband, separate scaling each side
static float rcNorm(uint16_t us) {
  const int hi = RC_CENTER_US + RC_DEADBAND_US;
  const int lo = RC_CENTER_US - RC_DEADBAND_US;
  int u = (int)us;
  float v;
  if (u > hi)      v =  (float)(u - hi) / (float)(RC_MAX_US - hi);
  else if (u < lo) v = -(float)(lo - u) / (float)(lo - RC_MIN_US);
  else             v = 0.0f;
  return constrain(v, -1.0f, 1.0f);
}

// ===================== MOTOR DRIVE =====================
static void driveMotor(int i, float duty, bool brake = false) {
  if (brake) {                       // both inputs LOW + EN high = motor terminals shorted
    digitalWrite(MOT[i].cw,  LOW);
    digitalWrite(MOT[i].ccw, LOW);
    analogWrite(MOT[i].en, (int)BRAKE_DUTY);
    return;
  }
  int d = (int)lroundf(duty);
  if (d > 0)      { digitalWrite(MOT[i].ccw, LOW);  digitalWrite(MOT[i].cw, HIGH); }
  else if (d < 0) { digitalWrite(MOT[i].cw,  LOW);  digitalWrite(MOT[i].ccw, HIGH); }
  else            { digitalWrite(MOT[i].cw,  LOW);  digitalWrite(MOT[i].ccw, LOW); }
  analogWrite(MOT[i].en, abs(d));
}
// ===================== SENSORS (run on core 1, inside the PID core) =====================
// GY-87 (MPU6050 + QMC5883P via MPU bypass + BMP180) and 4x VL53L0X behind a TCA9548A, all on I2C0.
// ONLY core 1 touches Wire. sensorsStep() does ONE small job per call and loop1() only calls it when there
// is enough idle time before the next PID tick (SENSOR_GUARD_US), so PID timing is not disturbed.
// Results are published into the g_* variables in SHARED STATE -> readable from either core.
// Core 1 never prints; status/events go through g_* flags and core 0 prints them.

// ---- GY-87 config ----
static const uint8_t MPU_ADDR = 0x68;
static const uint8_t QMC_ADDR = 0x2C;
static const uint8_t BMP_ADDR = 0x77;

static const float DECLINATION_DEG = 1.0f;  // magnetic declination, Faridabad ~ +1 deg E
static const float BETA_START = 1.5f;       // Madgwick gain during initial convergence
static const float BETA_RUN   = 0.005f;      // Madgwick gain in steady state
static const uint32_t CONVERGE_MS = 2500;
static const float G0 = 9.80665f;
static const uint8_t BMP_OSS = 3;
// Mag hard/soft-iron calibration (chip frame, uT). Run 'c' and paste the printed values here.
static float magOff[3]   = {-9.40f, 2.13f, 4.21f};
static float magScale[3] = {1.029f, 0.984f, 0.988f};
// Accel calibration (chip frame, in g): cal = (raw - accOff) * accScale. Run 'a' (6 positions) and paste the printed values here.
static float accOff[3]   = {0.0213f, 0.0035f, 0.0352f};
static float accScale[3] = {1.0052f, 0.9989f, 0.9854f};
// Level trim (deg), subtracted from published roll/pitch. Run 'l' with the robot flat and paste the printed values here.
static float rollTrim = -1.05f, pitchTrim = 3.36f;
// IMU temperature compensation, on the MPU6050 die temperature (also used for the compass: same GY-87 board).
// Find the values with imu_temp_cal.ino (separate sketch) and paste its block here. All 0 = no compensation.
// Chip axes and units as gyroBias / accOff / magOff (before the axis mapping):
//   gyro : the bias measured at power-up (gyro calibration, robot still) is moved along with the temperature:
//          bias(T) = bias(boot) + GYRO_TC1 * (T - Tboot) + GYRO_TC2 * ((T - IMU_TREF)^2 - (Tboot - IMU_TREF)^2)
//   accel: accOff is the offset at accTref (the die temperature of the 'a' calibration, printed with its result):
//          off(T) = accOff + ACC_TC1 * (T - accTref) + ACC_TC2 * ((T - IMU_TREF)^2 - (accTref - IMU_TREF)^2)
//   mag  : magOff is the offset at magTref (the 'c' calibration, printed with its result): off(T) = magOff + MAG_TC1 * (T - magTref)
// "itc" over serial prints the die temperature and the corrections in use now.
static float IMU_TREF    = 32.3f;
static float GYRO_TC1[3] = { -0.013914f, 0.006339f, 0.015359f };        // deg/s per C
static float GYRO_TC2[3] = { 0.00012599f, 0.00000289f, 0.00000269f };        // deg/s per C^2
static float ACC_TC1[3]  = { -0.0004604f, 0.0005639f, -0.0029137f };        // g per C   (with a fresh 'a' calibration: accTref)
static float ACC_TC2[3]  = { 0.000051850f, -0.000002141f, -0.000019095f };        // g per C^2
static float MAG_TC1[3]  = { 0.18412f, -0.03329f, 0.21972f };        // uT per C  (with a fresh 'c' calibration: magTref)

static float accTref     = 30.1f;                       // C: die temperature during the 'a' calibration (set ACC_TC* only
                                                        //    together with this: re-run 'a' and paste both)
static float magTref     = 30.0f;                       // C: die temperature during the 'c' calibration (same for MAG_TC1)

static const float DEG2RAD = 0.017453292519943295f;
static const float RAD2DEG = 57.29577951308232f;

// ---- VL53L0X / TCA9548A config ----
static const uint8_t  TCA_ADDR = 0x70;
static const uint8_t  TOF_N    = 4;
static const uint8_t  TOF_CH[TOF_N] = {7, 6, 5, 4};          // dist1=ch7, dist2=ch6, dist3=ch5, dist4=ch4
static const uint32_t TOF_TIMING_BUDGET_US = 20000;          // minimum the lib allows -> ~50 Hz per sensor

// ----------------------------- axis mapping -----------------------------
// Internal body frame F = (fwd, left, up), right-handed (Madgwick convention).
// Default mount assumed: chip +X = right, chip +Y = up, chip +Z = BACK
// (your "x right, y up, z fwd" is left-handed, a real right-handed chip can't have all three).
// Must stay a proper rotation (det = +1). Edit if your board is mounted differently.
static inline void imuToBody(float cx, float cy, float cz, float &fx, float &fy, float &fz) {
  fx = -cz; fy = -cx; fz = cy;
}
// Mag chip axes may differ from the MPU. If heading is mirrored/jumpy, fix it here.
static inline void magToBody(float cx, float cy, float cz, float &fx, float &fy, float &fz) {
  fx = cz; fy = cy; fz = -cx;
}
// Body F -> your frame (x right, y up, z fwd), used for printing only.
static inline void bodyToUser(float fx, float fy, float fz, float &ux, float &uy, float &uz) {
  ux = -fy; uy = fz; uz = fx;
}

// ------------------------------ I2C helpers ------------------------------
static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (size_t)n) != (size_t)n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// ------------------------------ state ------------------------------
static float q0 = 1, q1 = 0, q2 = 0, q3 = 0;   // body->earth (earth: x=N, y=W, z=up)
static float beta = BETA_START;

static float gyroBias[3] = {0, 0, 0};          // chip frame, rad/s (measured at power-up, at die temperature gyroCalT)
static float gyroCalT = 25.0f;                 // C: MPU die temperature during that power-up gyro calibration
static float imuTemp = 25.0f;                  // C: MPU die temperature, filtered (read with every IMU sample)
static float gyroTcNow[3] = {0, 0, 0};         // deg/s, accel g, mag uT: temperature corrections in use now ("itc")
static float accTcNow[3] = {0, 0, 0}, magTcNow[3] = {0, 0, 0};
static float gyroYawRate = 0;                  // deg/s, clockwise +, bias removed (updated at 200 Hz, used by the velocity layer)
static float aF[3] = {0, 0, G0};               // accel, body F, m/s^2 (specific force)
static float mF[3] = {1, 0, 0};                // mag, body F, uT (calibrated)
static bool  magValid = false;
static float magRawChip[3] = {0, 0, 0};

static float fAlt = 0, fVz = 0;                // fused altitude / vertical speed
static float bTempC = 0, bPa = 0, baroAlt = 0, p0 = 0, pSum = 0;
static int   nRef = 0;
static uint32_t tLastBaro = 0;

static bool  calibrating = false;
static float calMin[3], calMax[3];
static uint32_t calStart = 0;

static uint32_t tImu = 0, tMag = 0, tStart = 0;
static uint32_t i2cErr = 0;

// ------------------------------ MPU6050 ------------------------------
static bool mpuInit() {
  writeReg(MPU_ADDR, 0x6B, 0x80);   // device reset
  delay(100);
  writeReg(MPU_ADDR, 0x6B, 0x01);   // wake, clock = gyro X PLL
  delay(10);
  writeReg(MPU_ADDR, 0x6A, 0x00);   // I2C_MST_EN = 0
  writeReg(MPU_ADDR, 0x37, 0x02);   // INT_PIN_CFG: I2C_BYPASS_EN = 1 -> mag/baro visible on main bus
  writeReg(MPU_ADDR, 0x1A, 0x03);   // DLPF ~44 Hz
  writeReg(MPU_ADDR, 0x19, 0x04);   // sample rate 1 kHz / 5 = 200 Hz
  writeReg(MPU_ADDR, 0x1B, 0x08);   // gyro  +-500 dps  (65.5 LSB/dps)
  writeReg(MPU_ADDR, 0x1C, 0x08);   // accel +-4 g      (8192 LSB/g)
  uint8_t who = 0;
  if (!readRegs(MPU_ADDR, 0x75, &who, 1)) return false;
  g_mpuWho = who;
  return true;
}

static float mpuTempC(const uint8_t *b) { return (int16_t)((b[0] << 8) | b[1]) / 340.0f + 36.53f; }   // TEMP_OUT -> C
static void mpuCalibGyro() {
  double s[3] = {0, 0, 0}, st = 0;
  int n = 0;
  for (int i = 0; i < 400; i++) {
    uint8_t b[8];
    if (readRegs(MPU_ADDR, 0x41, b, 8)) {         // die temperature + gyro
      st += mpuTempC(b);
      s[0] += (int16_t)((b[2] << 8) | b[3]);
      s[1] += (int16_t)((b[4] << 8) | b[5]);
      s[2] += (int16_t)((b[6] << 8) | b[7]);
      n++;
    }
    delay(3);
  }
  if (n > 0) {
    for (int i = 0; i < 3; i++) gyroBias[i] = (float)(s[i] / n) / 65.5f * DEG2RAD;
    gyroCalT = (float)(st / n);
    imuTemp = gyroCalT;
  }
}
// temperature corrections for the die temperature T (see IMU temperature compensation at the top)
static void imuTcUpdate(float T) {
  const float q = (T - IMU_TREF) * (T - IMU_TREF);
  const float qG = q - (gyroCalT - IMU_TREF) * (gyroCalT - IMU_TREF), qA = q - (accTref - IMU_TREF) * (accTref - IMU_TREF);
  for (int i = 0; i < 3; i++) {
    gyroTcNow[i] = GYRO_TC1[i] * (T - gyroCalT) + GYRO_TC2[i] * qG;
    accTcNow[i]  = ACC_TC1[i] * (T - accTref) + ACC_TC2[i] * qA;
    magTcNow[i]  = MAG_TC1[i] * (T - magTref);
  }
}

// ------------------------------ QMC5883P (0x2C) ------------------------------
static bool qmcInit() {
  uint8_t id = 0;
  if (!readRegs(QMC_ADDR, 0x00, &id, 1)) return false;
  g_qmcId = id;
  writeReg(QMC_ADDR, 0x0B, 0x80);   // soft reset
  delay(10);
  writeReg(QMC_ADDR, 0x0B, 0x08);   // range +-8 G, set/reset on
  writeReg(QMC_ADDR, 0x0A, 0x0B);   // continuous, ODR 100 Hz, OSR 8, downsample 1
  return true;
}

static bool qmcRead(float uT[3]) {
  uint8_t st = 0;
  if (!readRegs(QMC_ADDR, 0x09, &st, 1)) return false;
  if (!(st & 0x01)) return false;   // DRDY
  uint8_t b[6];
  if (!readRegs(QMC_ADDR, 0x01, b, 6)) return false;
  int16_t x = (int16_t)((b[1] << 8) | b[0]);
  int16_t y = (int16_t)((b[3] << 8) | b[2]);
  int16_t z = (int16_t)((b[5] << 8) | b[4]);
  const float k = 100.0f / 3750.0f; // 3750 LSB/G at +-8G, 1 G = 100 uT
  uT[0] = x * k; uT[1] = y * k; uT[2] = z * k;
  return true;
}

static void magCalStart() {
  for (int i = 0; i < 3; i++) { calMin[i] = 1e9f; calMax[i] = -1e9f; }
  calStart = millis();
  calibrating = true;
  g_calEvent = 1;
}

static void magCalFinish() {
  calibrating = false;
  magTref = imuTemp;                               // magOff below is the offset at this temperature
  float half[3], avg = 0;
  for (int i = 0; i < 3; i++) {
    magOff[i] = 0.5f * (calMax[i] + calMin[i]);
    half[i] = 0.5f * (calMax[i] - calMin[i]);
    if (half[i] < 1e-3f) half[i] = 1e-3f;
    avg += half[i];
  }
  avg /= 3.0f;
  for (int i = 0; i < 3; i++) magScale[i] = avg / half[i];
  g_calEvent = 2;
}

static void hdgMagUpdate();                        // compass heading loop, below (after getRot)

// field strength, dip and compass-only heading (tilt-compensated with the accel) from the calibrated body-frame field mF.
// Body frame F = (fwd, left, up); aF = specific force (points up at rest). Published for "mag" and the telemetry.
static bool magDiag() {
  const float an = sqrtf(aF[0] * aF[0] + aF[1] * aF[1] + aF[2] * aF[2]);
  const float B = sqrtf(mF[0] * mF[0] + mF[1] * mF[1] + mF[2] * mF[2]);
  if (an < 1.0f || B < 1e-3f) return false;
  const float u[3] = { aF[0] / an, aF[1] / an, aF[2] / an };                     // up
  const float mu = mF[0] * u[0] + mF[1] * u[1] + mF[2] * u[2];                  // vertical part (+ = up)
  const float h[3] = { mF[0] - mu * u[0], mF[1] - mu * u[1], mF[2] - mu * u[2] };  // horizontal part = magnetic north
  const float H = sqrtf(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
  if (H < 1e-3f) return false;
  const float N[3] = { h[0] / H, h[1] / H, h[2] / H };
  const float E[3] = { N[1] * u[2] - N[2] * u[1], N[2] * u[0] - N[0] * u[2], N[0] * u[1] - N[1] * u[0] };   // N x up = east
  const float f[3] = { 1.0f - u[0] * u[0], -u[0] * u[1], -u[0] * u[2] };     // robot forward, horizontal
  float hdg = atan2f(f[0] * E[0] + f[1] * E[1] + f[2] * E[2], f[0] * N[0] + f[1] * N[1] + f[2] * N[2]) * RAD2DEG + DECLINATION_DEG;
  while (hdg < 0.0f) hdg += 360.0f;
  while (hdg >= 360.0f) hdg -= 360.0f;
  g_magB = B; g_magH = H; g_magDip = atan2f(-mu, H) * RAD2DEG; g_magHdg = hdg;

  // compass yaw: the same heading smoothed on the unit circle (no jump at 0/360), ~0.3 s time constant
  static float cyC = 0, cyS = 0;
  static uint32_t cyMs = 0;
  const uint32_t ms = millis();
  const float hr = hdg * DEG2RAD;
  if (cyMs == 0 || ms - cyMs > 500) { cyC = cosf(hr); cyS = sinf(hr); }
  else { const float k = (float)(ms - cyMs) / (300.0f + (float)(ms - cyMs)); cyC += k * (cosf(hr) - cyC); cyS += k * (sinf(hr) - cyS); }
  cyMs = ms;
  float cy = atan2f(cyS, cyC) * RAD2DEG;
  if (cy < 0.0f) cy += 360.0f;
  g_compYaw = cy;
  return true;
}

static void stepMag() {
  uint32_t ms = millis();
  if (ms - tMag < 10) return;
  tMag = ms;
  static uint32_t tRate = 0, nRate = 0;               // compass readings per second (0 = no new data: no compass in the filter)
  if (ms - tRate >= 1000) { g_magHz = nRate * 1000.0f / (float)(ms - tRate); nRate = 0; tRate = ms; }
  float m[3];
  if (!qmcRead(m)) return;
  nRate++;
  for (int i = 0; i < 3; i++) { magRawChip[i] = m[i]; g_magRaw[i] = m[i]; }
  if (calibrating) {
    for (int i = 0; i < 3; i++) {
      if (m[i] < calMin[i]) calMin[i] = m[i];
      if (m[i] > calMax[i]) calMax[i] = m[i];
    }
    if (ms - calStart > 25000) magCalFinish();
  }
  float c[3];
  for (int i = 0; i < 3; i++) c[i] = (m[i] - magOff[i] - magTcNow[i]) * magScale[i];
  magToBody(c[0], c[1], c[2], mF[0], mF[1], mF[2]);
  magValid = true;
  magDiag();
  hdgMagUpdate();                                  // compass -> heading loop (see "compass heading loop")
}

// ------------------------------ BMP180 ------------------------------
static int16_t  bAC1, bAC2, bAC3, bB1, bB2, bMB, bMC, bMD;
static uint16_t bAC4, bAC5, bAC6;
static int bState = 0;
static uint32_t tBmp = 0;
static int32_t bUT = 0, bUP = 0;

static bool bmpInit() {
  uint8_t id = 0;
  if (!readRegs(BMP_ADDR, 0xD0, &id, 1) || id != 0x55) return false;
  uint8_t d[22];
  if (!readRegs(BMP_ADDR, 0xAA, d, 22)) return false;
  auto s16 = [&](int i) { return (int16_t)((d[i] << 8) | d[i + 1]); };
  auto u16 = [&](int i) { return (uint16_t)((d[i] << 8) | d[i + 1]); };
  bAC1 = s16(0); bAC2 = s16(2); bAC3 = s16(4);
  bAC4 = u16(6); bAC5 = u16(8); bAC6 = u16(10);
  bB1 = s16(12); bB2 = s16(14); bMB = s16(16); bMC = s16(18); bMD = s16(20);
  return true;
}

static void bmpCompute(int32_t ut, int32_t up) {
  int32_t x1 = ((ut - (int32_t)bAC6) * (int32_t)bAC5) >> 15;
  int32_t x2 = ((int32_t)bMC << 11) / (x1 + bMD);
  int32_t b5 = x1 + x2;
  bTempC = ((b5 + 8) >> 4) / 10.0f;
  int32_t b6 = b5 - 4000;
  x1 = ((int32_t)bB2 * ((b6 * b6) >> 12)) >> 11;
  x2 = ((int32_t)bAC2 * b6) >> 11;
  int32_t x3 = x1 + x2;
  int32_t b3 = ((((int32_t)bAC1 * 4 + x3) << BMP_OSS) + 2) >> 2;
  x1 = ((int32_t)bAC3 * b6) >> 13;
  x2 = ((int32_t)bB1 * ((b6 * b6) >> 12)) >> 16;
  x3 = ((x1 + x2) + 2) >> 2;
  uint32_t b4 = ((uint32_t)bAC4 * (uint32_t)(x3 + 32768)) >> 15;
  uint32_t b7 = ((uint32_t)up - (uint32_t)b3) * (uint32_t)(50000 >> BMP_OSS);
  int32_t p = (b7 < 0x80000000UL) ? (int32_t)((b7 << 1) / b4) : (int32_t)((b7 / b4) << 1);
  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3038) >> 16;
  x2 = (-7357 * p) >> 16;
  p += (x1 + x2 + 3791) >> 4;
  bPa = (float)p;
}

// complementary (alpha-beta) fusion of baro altitude into the accel-integrated state
static void baroFuse() {
  uint32_t ms = millis();
  if (nRef < 16) {                       // average first samples as ground reference
    pSum += bPa;
    if (++nRef == 16) { p0 = pSum / 16.0f; fAlt = 0; fVz = 0; }
    tLastBaro = ms;
    return;
  }
  baroAlt = 44330.0f * (1.0f - powf(bPa / p0, 0.190295f));
  float dt = (ms - tLastBaro) * 1e-3f;
  tLastBaro = ms;
  if (dt < 0.005f || dt > 0.5f) return;
  const float alpha = 0.15f;
  const float betaG = alpha * alpha / (2.0f - alpha);
  float err = baroAlt - fAlt;
  fAlt += alpha * err;
  fVz  += (betaG / dt) * err;
}

static bool stepBaro() {
  uint32_t ms = millis();
  switch (bState) {
    case 0:
      if (writeReg(BMP_ADDR, 0xF4, 0x2E)) { tBmp = ms; bState = 1; return true; }
      break;
    case 1:
      if (ms - tBmp >= 5) {
        uint8_t d[2];
        if (readRegs(BMP_ADDR, 0xF6, d, 2)) {
          bUT = (d[0] << 8) | d[1];
          writeReg(BMP_ADDR, 0xF4, 0x34 | (BMP_OSS << 6));
          tBmp = ms; bState = 2;
        } else bState = 0;
        return true;
      }
      break;
    case 2:
      if (ms - tBmp >= 26) {
        uint8_t d[3];
        if (readRegs(BMP_ADDR, 0xF6, d, 3)) {
          bUP = (((int32_t)d[0] << 16) | ((int32_t)d[1] << 8) | d[2]) >> (8 - BMP_OSS);
          bmpCompute(bUT, bUP);
          baroFuse();
        }
        bState = 0;
        return true;
      }
      break;
  }
  return false;
}

// ------------------------------ Madgwick MARG ------------------------------
// gyro rad/s, accel any unit, mag any unit; body F = (fwd, left, up)
static void madgwick(float gx, float gy, float gz, float ax, float ay, float az,
                     float mx, float my, float mz, float dt) {
  float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  float qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  float qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

  float an = sqrtf(ax * ax + ay * ay + az * az);
  float mn = sqrtf(mx * mx + my * my + mz * mz);
  if (an > 1e-6f && mn > 1e-6f) {
    ax /= an; ay /= an; az /= an;
    mx /= mn; my /= mn; mz /= mn;

    float _2q0mx = 2.0f * q0 * mx, _2q0my = 2.0f * q0 * my, _2q0mz = 2.0f * q0 * mz, _2q1mx = 2.0f * q1 * mx;
    float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
    float _2q0q2 = 2.0f * q0 * q2, _2q2q3 = 2.0f * q2 * q3;
    float q0q0 = q0 * q0, q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3;
    float q1q1 = q1 * q1, q1q2 = q1 * q2, q1q3 = q1 * q3;
    float q2q2 = q2 * q2, q2q3 = q2 * q3, q3q3 = q3 * q3;

    float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
    float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
    float _2bx = sqrtf(hx * hx + hy * hy);
    float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mx * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
    float _4bx = 2.0f * _2bx, _4bz = 2.0f * _2bz;

    float eA1 = 2.0f * q1q3 - _2q0q2 - ax;
    float eA2 = 2.0f * q0q1 + _2q2q3 - ay;
    float eA3 = 1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az;
    float eM1 = _2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx;
    float eM2 = _2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my;
    float eM3 = _2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz;

    float s0 = -_2q2 * eA1 + _2q1 * eA2 - _2bz * q2 * eM1 + (-_2bx * q3 + _2bz * q1) * eM2 + _2bx * q2 * eM3;
    float s1 =  _2q3 * eA1 + _2q0 * eA2 - 4.0f * q1 * eA3 + _2bz * q3 * eM1 + (_2bx * q2 + _2bz * q0) * eM2 + (_2bx * q3 - _4bz * q1) * eM3;
    float s2 = -_2q0 * eA1 + _2q3 * eA2 - 4.0f * q2 * eA3 + (-_4bx * q2 - _2bz * q0) * eM1 + (_2bx * q1 + _2bz * q3) * eM2 + (_2bx * q0 - _4bz * q2) * eM3;
    float s3 =  _2q1 * eA1 + _2q2 * eA2 + (-_4bx * q3 + _2bz * q1) * eM1 + (-_2bx * q0 + _2bz * q2) * eM2 + _2bx * q1 * eM3;

    float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (sn > 1e-9f) {
      s0 /= sn; s1 /= sn; s2 /= sn; s3 /= sn;
      qDot1 -= beta * s0; qDot2 -= beta * s1; qDot3 -= beta * s2; qDot4 -= beta * s3;
    }
  } else if (an > 1e-6f) {                          // compass off ("m"): accel only, so roll / pitch are still corrected
    ax /= an; ay /= an; az /= an;                   // (before, compass off also switched the accel correction off)
    const float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
    const float _4q0 = 4.0f * q0, _4q1 = 4.0f * q1, _4q2 = 4.0f * q2, _8q1 = 8.0f * q1, _8q2 = 8.0f * q2;
    const float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    const float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (sn > 1e-9f) {
      s0 /= sn; s1 /= sn; s2 /= sn; s3 /= sn;
      qDot1 -= beta * s0; qDot2 -= beta * s1; qDot3 -= beta * s2; qDot4 -= beta * s3;
    }
  }

  q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;
  float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 /= qn; q1 /= qn; q2 /= qn; q3 /= qn;
}

// body->earth rotation row 3 (gravity direction in body) and others, from q
static Rot getRot() {
  Rot r;
  r.r11 = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
  r.r21 = 2.0f * (q1 * q2 + q0 * q3);
  r.r31 = 2.0f * (q1 * q3 - q0 * q2);
  r.r32 = 2.0f * (q2 * q3 + q0 * q1);
  r.r33 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
  return r;
}

// ------------------------------ compass heading loop ------------------------------
// After the start-up convergence the Madgwick filter runs on gyro + accel only (roll / pitch), and the heading is pulled
// toward the compass by this separate slow loop: the gyro does everything fast, the compass only removes the slow drift.
// (Inside Madgwick the compass shares one normalised correction with the accel, so driving vibration crowds it out.)
//   e    = compass heading - filter yaw, at every compass reading (~100 Hz), clipped to +-20 deg. It is the angle of the
//          measured field in the filter's own earth frame, so the tilt comes from the smooth filter, not the raw accel
//          (driving vibration would otherwise shake the tilt compensation by several degrees per reading)
//   eLP  = e low-passed over HDG_TAU_ERR s           -> the compass noise is averaged away here
//   yaw turns toward the compass at eLP / HDG_TAU deg/s, never faster than HDG_MAX_RATE
// Readings are used ONLY while the wheels are idle (all setpoints 0, braked, not turning) for HDG_IDLE_MS: the motor
// currents bend the compass by tens of degrees while driving. While driving the heading is gyro only, and the drift
// collected meanwhile is taken out at the next stop (the maze stops between cells). "cmp drive 1" also uses the compass
// while driving (only if the compass sits far from the motors). Also skipped: turning fast, tilted, during the compass
// calibration, or when the field strength or dip jumps away from their slow averages (steel close by).
// Steady state: a gyro bias b leaves a constant b * HDG_TAU offset (0.1 deg/s -> 0.5 deg), no drift. "cmp" = settings.
static volatile float HDG_TAU   = 5.0f;    // s: smaller = leans more on the compass (and lets more of its noise in).
                                              //    0 = off (compass inside Madgwick as before)
static const float HDG_TAU_ERR  = 1.0f;    // s: compass error smoothing
static const float HDG_MAX_RATE = 1.0f;    // deg/s: most the loop may turn the heading (only at stops, so it must catch
                                           //   up the drift of the driving time too)
static const uint32_t HDG_IDLE_MS = 200;   // ms the wheels must be idle before the compass is trusted again
static volatile bool HDG_DRIVE   = false;  // true = use the compass while driving too ("cmp drive 1")
static const float HDG_MAX_TURN = 30.0f;   // deg/s: no compass correction while the robot turns faster than this
static const float HDG_MAX_TILT = 25.0f;   // deg: ... or is tilted more than this
static const float HDG_B_TOL    = 0.10f;   // ... or the field strength is more than 10 % off its slow average (~20 s)
static const float HDG_DIP_TOL  = 5.0f;    // ... or the dip is more than 5 deg off its slow average
static float    hdgELP = 0.0f, hdgBref = 0.0f, hdgDipRef = 0.0f;
static uint32_t hdgTok = 0, hdgTm = 0;                       // ms: last accepted reading, last reading
static uint32_t hdgNok = 0, hdgNturn = 0, hdgNtilt = 0, hdgNfield = 0, hdgNwheel = 0;

// wheels idle = no drive current (every setpoint 0 -> braked) and nothing turning: the compass is undisturbed and the
// robot cannot rotate. Core 1 (IMU / compass steps).
static uint32_t wheelsIdleSince = 0;                         // ms, 0 = driving now
static void wheelsIdleUpdate(uint32_t ms) {
  bool idle = true;
  for (int i = 0; i < N_MOTORS; i++)
    if ((!g_limp && fabsf(g_setpoint[i]) >= 0.5f) || fabsf(g_measured[i]) > 3.0f) idle = false;
  if (!idle) wheelsIdleSince = 0;
  else if (wheelsIdleSince == 0) wheelsIdleSince = ms ? ms : 1;
}
static bool wheelsIdleFor(uint32_t ms, uint32_t need) { return wheelsIdleSince != 0 && ms - wheelsIdleSince >= need; }

// standstill yaw-gyro drift: with the wheels braked the robot cannot turn, so whatever yaw rate the gyro still shows is
// its drift (bias). It is learned at every stop (slowly, ~GZB_TAU s of stops) and taken out of the gyro all the time,
// so less drift builds up while driving. Gated: no learning if the robot is being turned / tilted / handled.
static const float  GZB_TAU = 4.0f;                          // s of standstill to settle (summed over the stops)
static volatile bool GZB_ON = true;                          // "cmp bias 0|1"
static float gzBias = 0.0f;                                  // rad/s, body z (up)
static volatile float g_gzBias = 0.0f;                       // deg/s clockwise, as gyroYawRate: drift being removed
static void yawBiasTrack(float *gF, float dt) {
  const uint32_t ms = millis();
  wheelsIdleUpdate(ms);
  if (GZB_ON && wheelsIdleFor(ms, 150)) {                   // 150 ms after the wheels stop; turning / rocking is gated below
    const float r = gF[2] - gzBias;                          // yaw rate left after the current estimate
    const float an = sqrtf(aF[0] * aF[0] + aF[1] * aF[1] + aF[2] * aF[2]);
    if (fabsf(r) < 1.0f * DEG2RAD && fabsf(gF[0]) < 3.0f * DEG2RAD && fabsf(gF[1]) < 3.0f * DEG2RAD && fabsf(an - G0) < 0.5f) {
      gzBias += r * dt / GZB_TAU;
      gzBias = constrain(gzBias, -1.0f * DEG2RAD, 1.0f * DEG2RAD);
    }
  }
  if (GZB_ON) gF[2] -= gzBias;
  g_gzBias = -gzBias * RAD2DEG;
}
static volatile float   g_hdgCorr = 0.0f;                    // deg/s the loop is turning the heading now (+ = clockwise)
static volatile float   g_hdgErr = 0.0f;                     // deg, smoothed compass - filter yaw
static volatile uint8_t g_hdgState = 0;                      // 0 off, 1 following the compass, 2 skipping (turn/tilt/field)

static bool hdgActive() {
  return HDG_TAU > 0.0f && g_magUse && magValid && (uint32_t)(millis() - tStart) >= CONVERGE_MS;
}
static float hdgWrap(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }

// turn the attitude estimate about the earth vertical by deg (clockwise +); roll / pitch untouched
static void hdgTurn(float deg) {
  const float h = -0.5f * deg * DEG2RAD;                     // clockwise = negative about z (earth: x N, y W, z up)
  const float c = cosf(h), s = sinf(h);
  const float w = c * q0 - s * q3, x = c * q1 - s * q2, y = c * q2 + s * q1, z = c * q3 + s * q0;
  const float n = sqrtf(w * w + x * x + y * y + z * z);
  q0 = w / n; q1 = x / n; q2 = y / n; q3 = z / n;
}

// at every new compass heading (core 1, after magDiag)
static void hdgMagUpdate() {
  const uint32_t ms = millis();
  if (!hdgActive()) { hdgELP = 0.0f; hdgBref = 0.0f; g_hdgErr = 0.0f; g_hdgState = 0; hdgTm = ms; return; }
  // the field in the filter's earth frame (x N, y W, z up): h = R(q) * mF
  const float r11 = 1.0f - 2.0f * (q2 * q2 + q3 * q3), r12 = 2.0f * (q1 * q2 - q0 * q3), r13 = 2.0f * (q1 * q3 + q0 * q2);
  const float r21 = 2.0f * (q1 * q2 + q0 * q3), r22 = 1.0f - 2.0f * (q1 * q1 + q3 * q3), r23 = 2.0f * (q2 * q3 - q0 * q1);
  const float r31 = 2.0f * (q1 * q3 - q0 * q2), r32 = 2.0f * (q2 * q3 + q0 * q1), r33 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
  const float hx = r11 * mF[0] + r12 * mF[1] + r13 * mF[2];
  const float hy = r21 * mF[0] + r22 * mF[1] + r23 * mF[2];
  const float hz = r31 * mF[0] + r32 * mF[1] + r33 * mF[2];
  const float Hh = sqrtf(hx * hx + hy * hy);
  const float B = sqrtf(Hh * Hh + hz * hz), dip = atan2f(-hz, Hh) * RAD2DEG;
  if (B < 1e-3f || Hh < 1e-3f) return;
  if (hdgBref <= 0.0f) { hdgBref = B; hdgDipRef = dip; }
  const float dev = fabsf(B - hdgBref) / hdgBref, ddip = fabsf(dip - hdgDipRef);
  float dtm = (ms - hdgTm) * 0.001f; if (dtm > 0.1f) dtm = 0.1f;
  hdgTm = ms;

  wheelsIdleUpdate(ms);                                      // compass only with the wheels idle for HDG_IDLE_MS
  const bool wheelsQuiet = HDG_DRIVE || wheelsIdleFor(ms, HDG_IDLE_MS);

  bool ok = !calibrating;
  if (!wheelsQuiet) { ok = false; hdgNwheel++; }
  else if (fabsf(gyroYawRate) > HDG_MAX_TURN) { ok = false; hdgNturn++; }
  else if (r33 < cosf(HDG_MAX_TILT * DEG2RAD)) { ok = false; hdgNtilt++; }
  else if (dev > HDG_B_TOL || ddip > HDG_DIP_TOL) { ok = false; hdgNfield++; }
  if (!ok) { g_hdgState = 2; return; }
  hdgBref += (B - hdgBref) * dtm / 20.0f;                    // slow averages, learned only from quiet readings:
  hdgDipRef += (dip - hdgDipRef) * dtm / 20.0f;              // they follow slow changes, a jump stays out for a while

  float e = atan2f(hy, hx) * RAD2DEG;                        // = compass heading - filter yaw (declination cancels)
  if (e > 20.0f) e = 20.0f;
  if (e < -20.0f) e = -20.0f;                                // one bad reading can't swing it
  float dte = (ms - hdgTok) * 0.001f; if (dte > 0.1f) dte = 0.1f;
  hdgTok = ms;
  hdgELP += (e - hdgELP) * dte / (HDG_TAU_ERR + dte);
  g_hdgErr = hdgELP;
  g_hdgState = 1;
  hdgNok++;
}

// every IMU step (200 Hz), after Madgwick
static void hdgApply(float dt) {
  if (!hdgActive() || (uint32_t)(millis() - hdgTok) > 300) { g_hdgCorr = 0.0f; return; }   // no fresh compass: gyro only
  float rate = hdgELP / HDG_TAU;
  if (rate > HDG_MAX_RATE) rate = HDG_MAX_RATE;
  if (rate < -HDG_MAX_RATE) rate = -HDG_MAX_RATE;
  hdgTurn(rate * dt);
  g_hdgCorr = rate;
}

// ------------------------------ accel 6-position calibration ------------------------------
// Works on RAW chip-frame accel (before accOff/accScale and before imuToBody), so it is independent of the axis mapping.
// 6 positions, each one chip axis pointing straight up (+) or straight down (-). ~1 s of samples per position.
// Per axis: off = (hi + lo) / 2, scale = 2 / (hi - lo)  -> 1 g reads exactly 1 g on both sides.
static const uint8_t ACC_AXIS[6] = { 1, 1, 0, 0, 2, 2 };            // chip axis that points up/down in each position (0=X,1=Y,2=Z)
static const int8_t  ACC_SIGN[6] = { 1, -1, 1, -1, 1, -1 };         // +1 = that axis points up, -1 = down
static const uint16_t ACC_N = 200;                                  // samples per position (200 Hz -> 1 s)

static bool     accCal = false, accSampling = false;
static uint8_t  accStep = 0;
static uint16_t accCnt = 0;
static float    accSum[3], accDMin, accDMax;
static float    accPos[6][3];                                       // averaged raw accel per position, in g
static volatile float accLast[3];                                   // last captured average (core 0 prints it)

static void accSampleStart() {
  accSum[0] = accSum[1] = accSum[2] = 0;
  accDMin = 1e9f; accDMax = -1e9f;
  accCnt = 0;
  accSampling = true;
}

// x,y,z = raw chip-frame accel in g. Called from stepImu() at 200 Hz while accSampling.
static void accSample(float x, float y, float z) {
  accSum[0] += x; accSum[1] += y; accSum[2] += z;
  uint8_t ax = ACC_AXIS[accStep];
  float d = (ax == 0) ? x : (ax == 1) ? y : z;
  if (d < accDMin) accDMin = d;
  if (d > accDMax) accDMax = d;
  if (++accCnt < ACC_N) return;

  accSampling = false;
  float av[3] = { accSum[0] / ACC_N, accSum[1] / ACC_N, accSum[2] / ACC_N };
  for (int i = 0; i < 3; i++) accLast[i] = av[i];

  // accept only if the expected axis is ~+-1 g, the other two are small, and it stayed still
  bool ok = (av[ax] * ACC_SIGN[accStep] > 0.8f) && ((accDMax - accDMin) < 0.08f);
  for (int i = 0; i < 3; i++) if (i != ax && fabsf(av[i]) > 0.3f) ok = false;
  if (!ok) { g_accEvent = 3; return; }                 // same position again

  for (int i = 0; i < 3; i++) accPos[accStep][i] = av[i];
  accStep++;
  g_accStep = accStep;
  if (accStep < 6) { g_accEvent = 2; return; }

  float hi[3] = {0, 0, 0}, lo[3] = {0, 0, 0};
  for (int s = 0; s < 6; s++) {
    uint8_t a = ACC_AXIS[s];
    if (ACC_SIGN[s] > 0) hi[a] = accPos[s][a]; else lo[a] = accPos[s][a];
  }
  for (int a = 0; a < 3; a++) {
    float span = hi[a] - lo[a];
    accOff[a] = 0.5f * (hi[a] + lo[a]);
    accScale[a] = (span > 0.5f) ? (2.0f / span) : 1.0f;
  }
  accTref = imuTemp;                                    // accOff above is the offset at this temperature
  accCal = false;
  g_accActive = false;
  g_accEvent = 4;
}

// ------------------------------ level calibration (roll/pitch trim) ------------------------------
// Averages published roll/pitch (before trim) for ~1 s while the robot sits on a flat surface.
static bool     levelling = false;
static uint16_t lvN = 0;
static float    lvR = 0, lvP = 0;

// ------------------------------ IMU step ------------------------------
static void stepImu(float dt) {
  uint8_t b[14];
  if (!readRegs(MPU_ADDR, 0x3B, b, 14)) { i2cErr++; return; }
  int16_t rax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ray = (int16_t)((b[2] << 8) | b[3]);
  int16_t raz = (int16_t)((b[4] << 8) | b[5]);
  int16_t rgx = (int16_t)((b[8] << 8) | b[9]);
  int16_t rgy = (int16_t)((b[10] << 8) | b[11]);
  int16_t rgz = (int16_t)((b[12] << 8) | b[13]);
  imuTemp += 0.01f * (mpuTempC(b + 6) - imuTemp);  // die temperature (same burst read), ~0.5 s filter
  imuTcUpdate(imuTemp);

  if (accSampling) accSample(rax / 8192.0f, ray / 8192.0f, raz / 8192.0f);

  const float ak = G0 / 8192.0f;
  const float gk = DEG2RAD / 65.5f;
  float cax = (rax * ak - (accOff[0] + accTcNow[0]) * G0) * accScale[0];
  float cay = (ray * ak - (accOff[1] + accTcNow[1]) * G0) * accScale[1];
  float caz = (raz * ak - (accOff[2] + accTcNow[2]) * G0) * accScale[2];
  float cgx = rgx * gk - gyroBias[0] - gyroTcNow[0] * DEG2RAD;
  float cgy = rgy * gk - gyroBias[1] - gyroTcNow[1] * DEG2RAD;
  float cgz = rgz * gk - gyroBias[2] - gyroTcNow[2] * DEG2RAD;

  float gF[3];
  imuToBody(cax, cay, caz, aF[0], aF[1], aF[2]);
  imuToBody(cgx, cgy, cgz, gF[0], gF[1], gF[2]);
  yawBiasTrack(gF, dt);                             // learned at stops, removed always (see "standstill yaw-gyro drift")
  gyroYawRate = -gF[2] * RAD2DEG;

  const bool converging = (millis() - tStart < CONVERGE_MS);
  beta = converging ? BETA_START : BETA_RUN;
  if (magValid) {
    // compass inside Madgwick only for the start-up alignment (or with the heading loop off, "cmp 0");
    // after that Madgwick = gyro + accel and the compass comes in through hdgApply()
    float mk = (g_magUse && (converging || HDG_TAU <= 0.0f)) ? 1.0f : 0.0f;
    madgwick(gF[0], gF[1], gF[2], aF[0], aF[1], aF[2], mF[0] * mk, mF[1] * mk, mF[2] * mk, dt);
    hdgApply(dt);
  }

  // vertical channel: predict with gravity-removed earth-up accel
  Rot r = getRot();
  float aUp = r.r31 * aF[0] + r.r32 * aF[1] + r.r33 * aF[2] - G0;
  fAlt += fVz * dt + 0.5f * aUp * dt * dt;
  fVz  += aUp * dt;
}

// ------------------------------ publish IMU -> shared vars ------------------------------
static void publishImu() {
  Rot r = getRot();

  float roll  = atan2f(r.r32, r.r33) * RAD2DEG;                       // right side down +
  float s     = r.r31; if (s > 1) s = 1; if (s < -1) s = -1;
  float pitch = asinf(s) * RAD2DEG;                                   // nose up +
  float yaw   = -atan2f(r.r21, r.r11) * RAD2DEG + DECLINATION_DEG;    // clockwise from north
  while (yaw < 0) yaw += 360.0f;
  while (yaw >= 360.0f) yaw -= 360.0f;

  if (levelling) {
    lvR += roll; lvP += pitch;
    if (++lvN >= 200) {
      rollTrim = lvR / lvN; pitchTrim = lvP / lvN;
      levelling = false;
      g_lvlEvent = 1;
    }
  }
  roll -= rollTrim; pitch -= pitchTrim;
  roll=-roll;

  // accel in your frame (x right, y up, z fwd): raw specific force and gravity-removed
  float ux, uy, uz;
  bodyToUser(aF[0], aF[1], aF[2], ux, uy, uz);
  float lF[3] = { aF[0] - G0 * r.r31, aF[1] - G0 * r.r32, aF[2] - G0 * r.r33 };
  float lx, ly, lz;
  bodyToUser(lF[0], lF[1], lF[2], lx, ly, lz);

  g_roll = roll; g_pitch = pitch; g_yaw = yaw;
  g_acc[0] = ux; g_acc[1] = uy; g_acc[2] = uz;
  g_lin[0] = lx; g_lin[1] = ly; g_lin[2] = lz;
  g_alt = fAlt;  g_vz = fVz;
  g_tempC = bTempC; g_pressPa = bPa;
  g_imuTempC = imuTemp;
  g_magValid = magValid;
  g_imuSeq = g_imuSeq + 1;
}

// ------------------------------ VL53L0X via TCA9548A ------------------------------
static VL53L0X tof[TOF_N];
static bool    tofAlive[TOF_N];
static int8_t  curCh = -1;

static bool tcaSelect(uint8_t ch) {
  if ((int8_t)ch == curCh) return true;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1u << ch));
  if (Wire.endTransmission() != 0) return false;
  curCh = ch;
  return true;
}

// polls ONE sensor per call (round-robin over the alive ones), never waits on a measurement
static void stepTof() {
  static uint8_t k = 0;
  for (uint8_t n = 0; n < TOF_N; n++) {
    uint8_t i = (uint8_t)((k + n) % TOF_N);
    if (!tofAlive[i]) continue;
    k = (uint8_t)((i + 1) % TOF_N);
    if (!tcaSelect(TOF_CH[i])) return;
    // new sample ready? (bits 2:0 of RESULT_INTERRUPT_STATUS)
    if (tof[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) {
      uint16_t d = tof[i].readRangeContinuousMillimeters();   // data is ready, returns immediately
      g_lidar[i] = tof[i].timeoutOccurred() ? -1 : (int16_t)d;
      static float   emaV[TOF_N];
      static uint8_t emaBad[TOF_N] = {0};
      static bool    emaInit[TOF_N] = {false};
      if (g_lidar[i] < 0) {
        if (emaBad[i] < 255) emaBad[i]++;
        if (emaBad[i] >= LIDAR_INVALID_MAX) { emaInit[i] = false; g_lidarF[i] = -1.0f; }
      } else {
        float s = (float)g_lidar[i];
        if (s > LIDAR_F_CAP_MM) s = LIDAR_F_CAP_MM;
        emaV[i] = emaInit[i] ? emaV[i] + LIDAR_EMA_ALPHA * (s - emaV[i]) : s;
        emaInit[i] = true; emaBad[i] = 0;
        g_lidarF[i] = emaV[i];
      }
      g_lidarSeq = g_lidarSeq + 1;
      g_lidarSeqI[i] = g_lidarSeqI[i] + 1;
    }
    return;
  }
}

// ---- precise mode (long range + high accuracy), asked for by the maze layer only while the robot stands still ----
// Switching stops the sensor's continuous ranging and re-calibrates it: tens of ms of blocking I2C on core 1 (the wheel
// PIDs pause meanwhile, harmless at standstill). One sensor per sensorsStep() call.
static const uint32_t TOF_PREC_BUDGET_US = 200000;   // 200 ms per reading (VL53L0X "high accuracy")
static const float    TOF_PREC_SIGNAL    = 0.10f;    // MCPS: weaker returns accepted (VL53L0X "long range", ~2 m)
static volatile uint8_t g_tofPrecReq = 0;            // core 0 -> core 1: bit i = sensor i should be in precise mode
static volatile uint8_t g_tofPrecNow = 0;            // core 1 -> core 0: bit i = sensor i is in precise mode now
static void tofSetMode(uint8_t i, bool prec) {
  if (!tofAlive[i] || !tcaSelect(TOF_CH[i])) return;
  tof[i].stopContinuous();
  if (prec) {
    tof[i].setSignalRateLimit(TOF_PREC_SIGNAL);
    tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
    tof[i].setMeasurementTimingBudget(TOF_PREC_BUDGET_US);
  } else {                                           // back to the fast settings used for driving (library defaults + 20 ms)
    tof[i].setSignalRateLimit(0.25f);
    tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 14);
    tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 10);
    tof[i].setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  }
  tof[i].startContinuous();
}
static bool tofModeStep() {                          // true = did a (slow) mode switch this call
  const uint8_t req = g_tofPrecReq, now = g_tofPrecNow;
  if (req == now) return false;
  for (uint8_t i = 0; i < TOF_N; i++) {
    const uint8_t b = (uint8_t)(1u << i);
    if (!((req ^ now) & b)) continue;
    tofSetMode(i, (req & b) != 0);
    g_tofPrecNow = (uint8_t)((now & ~b) | (req & b));
    return true;
  }
  return false;
}

// ------------------------------ init / scheduler ------------------------------
static void sensorsInit() {
  Wire.setSDA(SENS_SDA_PIN);
  Wire.setSCL(SENS_SCL_PIN);
  Wire.setClock(SENS_I2C_HZ);
  Wire.begin();
  pinMode(LED_BUILTIN, OUTPUT);
  g_mpuOk = mpuInit();
  delay(20);
  g_qmcOk = qmcInit();
  g_bmpOk = bmpInit();
  delay(TIME_WAIT_BOOT);
  digitalWrite(LED_BUILTIN, HIGH);
  mpuCalibGyro();                              // ~1.2 s, keep the robot still at power-up
  digitalWrite(LED_BUILTIN, LOW);

  uint8_t mask = 0;
  for (uint8_t i = 0; i < TOF_N; i++) {
    tofAlive[i] = false;
    if (!tcaSelect(TOF_CH[i])) continue;
    tof[i].setTimeout(100);
    if (!tof[i].init()) continue;
    tof[i].setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    tof[i].startContinuous();                  // back-to-back continuous ranging
    tofAlive[i] = true;
    mask |= (uint8_t)(1u << i);
  }
  g_tofMask = mask;

  tStart = millis();
  tImu = micros();
  g_sensorsReady = true;
}

// one small job per call, priority: IMU (200 Hz) > mag (100 Hz) > baro state machine > one ToF poll
static void sensorsStep() {
  // default: once the heading has converged after boot, hold it (unless a hold command was already given)
  static bool bootHoldDone = false;
  if (!bootHoldDone && magValid && g_imuSeq > 0 && (uint32_t)(millis() - tStart) > CONVERGE_MS + 500) {
    bootHoldDone = true;
    if (!g_yawHoldSet) g_yawHold = g_yaw;
  }
  if (g_cmdZero)   { g_cmdZero = false; nRef = 0; pSum = 0; fAlt = 0; fVz = 0; }
  if (g_cmdMagCal) { g_cmdMagCal = false; if (calibrating) magCalFinish(); else magCalStart(); }
  if (g_cmdLevel)  { g_cmdLevel = false; lvR = 0; lvP = 0; lvN = 0; levelling = true; }
  uint8_t ac = g_accCmd;
  if (ac) {
    g_accCmd = 0;
    if (ac == 1) {                                       // start / abort
      if (accCal) { accCal = false; accSampling = false; g_accActive = false; g_accEvent = 5; }
      else { accCal = true; accSampling = false; accStep = 0; g_accStep = 0; g_accActive = true; g_accEvent = 1; }
    } else if (ac == 2 && accCal && !accSampling) {      // capture current position
      accSampleStart();
    }
  }

  if (tofModeStep()) return;                           // precise-mode switch (standstill only)
  uint32_t nowU = micros();
  if ((uint32_t)(nowU - tImu) >= 5000) {
    float dt = (nowU - tImu) * 1e-6f;
    tImu = nowU;
    stepImu(dt);
    publishImu();
    return;
  }
  stepTof();
  if (millis() - tMag >= 10) { stepMag(); return; }
  if (g_bmpOk && stepBaro()) return;
  
}

// ===================== VELOCITY LAYER (core 1) =====================
// setVelocities(vx, vy, vr) -> mecanum inverse kinematics -> wheel rpm setpoints (g_setpoint) for the wheel PIDs.
// Rotation is closed on the gyro yaw rate, so it holds straight when vr = 0 and tracks vr when turning.
// Also computes the measured body velocities from the wheel encoders (g_velMeas).
// RC is read on core 0 and just calls setVelocities().
static const float TWO_PI_F = 6.283185307f;
static float yawInteg = 0.0f;
static float angInteg = 0.0f;
static bool  angSettled = false;
static float yawRatePrev = 0.0f, yawDF = 0.0f;  // yaw D term: last gyro rate, filtered change (deg/s^2)
static bool  yawDInit = false;

static void velocityStep(float dt) {
  float vx = g_velCmd[0];                                        // m/s (replaced by the auto strafe while it is on)
  float vy = g_velCmd[1];                                        // m/s
  float vr = g_velCmd[2];                                        // deg/s (replaced by the angle loop while yaw hold is on)
  const float k = ROBOT_LX_M + ROBOT_LY_M;                       // m
  const float rpmPerMs = 60.0f / (TWO_PI_F * WHEEL_RADIUS_M);    // wheel rpm per m/s of rim speed

  // measured body velocities from the wheel encoders (forward kinematics)
  float wv[N_MOTORS];
  for (int i = 0; i < N_MOTORS; i++) wv[i] = g_measured[i] * WHEEL_DIR[i] / rpmPerMs;
  const float rimX = 0.25f * (wv[0] - wv[1] - wv[2] + wv[3]), rimY = 0.25f * (wv[0] + wv[1] + wv[2] + wv[3]);
  g_velMeas[0] = ksX(rimX) * rimX;                                         // vx  m/s
  g_velMeas[1] = ksY(rimY) * rimY;                                         // vy  m/s
  g_velMeas[2] = 0.25f * (wv[0] - wv[1] + wv[2] - wv[3]) / k * RAD2DEG;    // vr  deg/s

  g_posX += g_velMeas[0] * dt;   // m from start (+ = right)
  g_posY += g_velMeas[1] * dt;   // m from start (+ = forward)

  // auto strafe from the side lidars (P only), overrides vx. no wall -> 0, one wall -> hold WALL_HOLD_MM, both -> centre
  const float cmdMag = hypotf(g_velCmd[0], g_velCmd[1]);
  if (g_autoStrafe && cmdMag > 1e-3f) {
    // axis from the COMMANDED velocity: strafing -> correct vy with front/back, otherwise correct vx with left/right
    const bool  travelX = fabsf(g_velCmd[0]) > fabsf(g_velCmd[1]);
    const int   sNeg = travelX ? LIDAR_BACK  : LIDAR_LEFT;
    const int   sPos = travelX ? LIDAR_FRONT : LIDAR_RIGHT;
    const float holdMm = travelX ? WALL_HOLD_FB_MM : WALL_HOLD_MM;
    const float dn = g_lidarF[sNeg], dp = g_lidarF[sPos];
    const bool wn = (dn > 0.0f && dn < WALL_SEEN_MM);
    const bool wp = (dp > 0.0f && dp < WALL_SEEN_MM);
    float e = 0.0f;                                              // mm, + = move right (y travel) / forward (x travel)
    if (wn && wp)    e = 0.5f * (dp - dn);
    else if (wn)     e = holdMm - dn;
    else if (wp)     e = dp - holdMm;
    if (e > STRAFE_DB_MM)       e -= STRAFE_DB_MM;
    else if (e < -STRAFE_DB_MM) e += STRAFE_DB_MM;
    else                        e = 0.0f;
    const float corr = constrain(STRAFE_KP * e, -STRAFE_AUTO_MAX, STRAFE_AUTO_MAX);
    if (travelX) vy = corr; else vx = corr;
  }
  // collision guard: if a wall on the travel axis is closer than 50 mm in that direction, zero that axis
  const float df = (float)g_lidar[LIDAR_FRONT];
  const float db = (float)g_lidar[LIDAR_BACK];
  const float dl = (float)g_lidar[LIDAR_LEFT];
  const float dr = (float)g_lidar[LIDAR_RIGHT];

  if ((vy > 0.0f && df > 0.0f && df < COLLISION_STOP_MM) ||
      (vy < 0.0f && db > 0.0f && db < COLLISION_STOP_MM)) {
    vy = 0.0f;
  }
  if ((vx > 0.0f && dr > 0.0f && dr < (COLLISION_STOP_MM+10)) ||
      (vx < 0.0f && dl > 0.0f && dl < (COLLISION_STOP_MM+10))) {
    vx = 0.0f;
  }

  // change of the measured yaw rate (for the D term of the rate loop), filtered
  {
    const float gr = gyroYawRate;
    if (!yawDInit || dt <= 0.0f) { yawRatePrev = gr; yawDF = 0.0f; yawDInit = true; }
    else { yawDF += YAW_D_ALPHA * ((gr - yawRatePrev) / dt - yawDF); yawRatePrev = gr; }
  }

  // angle hold: outer loop -> yaw-rate target (overrides vr)
  const float hold = g_yawHold;
  const bool holdOn = (hold >= 0.0f) && g_mpuOk && g_magValid;
  if (holdOn) {
    float e = hold - g_yaw;
    while (e > 180.0f)  e -= 360.0f;
    while (e < -180.0f) e += 360.0f;
    if (fabsf(e) < ANG_DB_IN) angSettled = true;
    else if (fabsf(e) > ANG_DB_OUT) angSettled = false;
    angInteg = constrain(angInteg + ANG_KI * e * dt, -ANG_I_LIM, ANG_I_LIM);
    vr = constrain(ANG_KP * e + angInteg - ANG_KD * gyroYawRate, -ANG_RATE_MAX, ANG_RATE_MAX);
  } else {
    angInteg = 0.0f;
    angSettled = false;
  }

  // nothing commanded: exactly zero so the wheel controllers brake
  if (fabsf(vx) < 1e-4f && fabsf(vy) < 1e-4f && (holdOn ? angSettled : fabsf(vr) < 0.05f)) {
    yawInteg = 0.0f;
    angInteg = 0.0f;
    for (int i = 0; i < N_MOTORS; i++) g_setpoint[i] = 0.0f;
    return;
  }

  // yaw-rate PI on the gyro (deg/s, adds to the rotation command)
  float wr = vr + STRAFE_YAW_FF * vx;
  if (YAW_PID_EN && g_mpuOk) {
    float err = vr - gyroYawRate;
    yawInteg = constrain(yawInteg + YAW_KI * err * dt, -YAW_I_LIM, YAW_I_LIM);
    wr = vr + STRAFE_YAW_FF * vx + YAW_KP * err + yawInteg - YAW_KD * yawDF;
  }
  const float wrRad = wr * DEG2RAD;
  const float vxw = vx / ksX(vx);   // wheel-side rim speed needed for the desired actual speed (slip of that direction)
  const float vyw = vy / ksY(vy);

  float rpm[N_MOTORS] = {
    (vyw + vxw + k * wrRad) * rpmPerMs,   // FL
    (vyw - vxw - k * wrRad) * rpmPerMs,   // FR
    (vyw - vxw + k * wrRad) * rpmPerMs,   // BL
    (vyw + vxw - k * wrRad) * rpmPerMs,   // BR
  };
  // inverse kinematics: wheel rim speed (m/s) -> rpm, + = robot forward before WHEEL_DIR

  // scale everything down together if one wheel would exceed the limit (keeps the motion direction)
  const float lim = (DRIVE_MAX_RPM < RPM_MAX) ? DRIVE_MAX_RPM : RPM_MAX;
  float mx = 0.0f;
  for (int i = 0; i < N_MOTORS; i++) mx = max(mx, fabsf(rpm[i]));
  float sc = (mx > lim) ? (lim / mx) : 1.0f;

  for (int i = 0; i < N_MOTORS; i++) g_setpoint[i] = constrain(rpm[i] * sc * WHEEL_DIR[i], -DRIVE_MAX_RPM, DRIVE_MAX_RPM);
}

// called from loop1() on every PID tick
static void velocityTask(uint32_t nowU) {
  static uint32_t tVel = 0;
  if (g_velActive) {
    if ((uint32_t)(nowU - tVel) >= VEL_PERIOD_US) {
      float dt = (nowU - tVel) * 1e-6f;
      if (dt > 0.05f) dt = 0.05f;                    // first run after being idle
      tVel = nowU;
      velocityStep(dt);
    }
  } else {
    yawInteg = 0.0f;
    angInteg = 0.0f;
    angSettled = false;
    yawDInit = false;
  }
}

// wheel odometry from this PID tick's encoder count deltas (exact counts, no filter, no sampling of the speed)
static float odoCnt[N_MOTORS];
static void odoUpdate() {
  const float mmPerCount = TWO_PI_F * WHEEL_RADIUS_M * 1000.0f / COUNTS_PER_REV;
  float s[N_MOTORS];
  for (int i = 0; i < N_MOTORS; i++) s[i] = odoCnt[i] * WHEEL_DIR[i] * mmPerCount;
  const float dx = 0.25f * (s[0] - s[1] - s[2] + s[3]), dy = 0.25f * (s[0] + s[1] + s[2] + s[3]);
  g_odoX = g_odoX + ksX(dx) * dx;
  g_odoY = g_odoY + ksY(dy) * dy;
}

// tilt -> limp (core 1, every PID tick): |pitch| beyond TILT_LIMP_DEG for TILT_MS
static void tiltCheck(uint32_t nowU) {
  static bool over = false;
  static uint32_t tOver = 0;
  if (!g_tiltArm || g_limp) { over = false; return; }
  const float p = g_pitch;
  if (fabsf(p) <= TILT_LIMP_DEG) { over = false; return; }
  if (!over) { over = true; tOver = nowU; return; }
  if ((uint32_t)(nowU - tOver) < TILT_MS * 1000u) return;
  g_limp = true;
  g_velActive = false;
  for (int i = 0; i < N_MOTORS; i++) g_setpoint[i] = 0.0f;
  g_limpPitch = p;
  g_limpEvent = 1;
  over = false;
}

// ===================== CORE 1: PID =====================
static int32_t lastCount[N_MOTORS];
static float   rpmFilt[N_MOTORS], integ[N_MOTORS], prevMeas[N_MOTORS], prevSp[N_MOTORS];
static uint16_t overN[N_MOTORS];                     // PID ticks in a row above RPM_HARD_MAX

void setup1() {
  analogWriteFreq(PWM_FREQ);
  analogWriteRange(255);
  for (int i = 0; i < N_MOTORS; i++) {
    pinMode(MOT[i].cw, OUTPUT);  digitalWrite(MOT[i].cw, LOW);
    pinMode(MOT[i].ccw, OUTPUT); digitalWrite(MOT[i].ccw, LOW);
    pinMode(MOT[i].en, OUTPUT);  analogWrite(MOT[i].en, 0);
  }
  encInit();
  sensorsInit();
  for (int i = 0; i < N_MOTORS; i++) lastCount[i] = encCount(i);
}

void loop1() {
  static uint32_t tLast = micros();
  uint32_t now = micros();
  if ((uint32_t)(now - tLast) < PID_PERIOD_US) {
    // idle time before the next PID tick: run one small sensor job, but only if it fits
    if (PID_PERIOD_US - (uint32_t)(now - tLast) > SENSOR_GUARD_US) sensorsStep();
    return;
  }
  loopHz = 1000000UL / (now - tLast);
  float dt = (now - tLast) * 1e-6f;
  tLast = now;

  tiltCheck(now);
  if (g_limp) {                                     // limp: no braking, no PID, wheels free; encoders still followed
    yawInteg = 0.0f; angInteg = 0.0f; angSettled = false; yawDInit = false;   // the velocity layer is skipped: clear its state here
    for (int i = 0; i < N_MOTORS; i++) {
      lastCount[i] = encCount(i);
      rpmFilt[i] = 0.0f; integ[i] = 0.0f; prevSp[i] = 0.0f; prevMeas[i] = 0.0f; g_measured[i] = 0.0f;
      driveMotor(i, 0.0f, false);
    }
    return;
  }

  velocityTask(now);

  for (int i = 0; i < N_MOTORS; i++) {
    // --- measure ---
    int32_t c = encCount(i);
    int32_t d = (int32_t)((uint32_t)c - (uint32_t)lastCount[i]);
    lastCount[i] = c;
    odoCnt[i] = (float)d;
    float rpmRaw = ((float)d / COUNTS_PER_REV) / dt * 60.0f;
    rpmFilt[i] += RPM_FILT_ALPHA * (rpmRaw - rpmFilt[i]);
    g_measured[i] = rpmFilt[i];

    // --- control ---
    float sp = constrain(g_setpoint[i], -DRIVE_MAX_RPM, DRIVE_MAX_RPM);
    if (fabsf(rpmFilt[i]) > RPM_HARD_MAX) { if (overN[i] < 60000) overN[i]++; } else overN[i] = 0;
    float duty = 0.0f;
    bool brake = false;

    if (fabsf(sp) < 0.5f) {
      integ[i] = 0.0f;
      brake = true;
    } else {
      if (sp * prevSp[i] <= 0.0f) integ[i] = 0.0f;       // setpoint just started / reversed

      float err = sp - rpmFilt[i];

      // overshoot: moving the same direction as sp, but faster than sp -> active brake
      if (rpmFilt[i] * sp > 0.0f && fabsf(rpmFilt[i]) > fabsf(sp) + BRAKE_MARGIN_RPM) brake = true;
      // hard limit: above RPM_HARD_MAX for RPM_HARD_MS -> brake (never runs above it for long)
      if (rpmFilt[i] * sp > 0.0f && overN[i] * PID_PERIOD_US >= RPM_HARD_MS * 1000u) brake = true;

      // feedforward: linear map |rpm| 0..RPM_MAX -> MIN_DUTY..255
      float ff = copysignf(MIN_DUTY + (fabsf(sp) / RPM_MAX) * (255.0f - MIN_DUTY), sp);

      integ[i] += KI * err * dt;
      integ[i]  = constrain(integ[i], -INTEG_LIM, INTEG_LIM);
      float dTerm = -KD * (rpmFilt[i] - prevMeas[i]) / dt;  // on measurement, no kick

      duty = ff + KP * err + integ[i] + dTerm;
      // never drive against the setpoint direction
      duty = (sp > 0) ? constrain(duty, 0.0f, 255.0f) : constrain(duty, -255.0f, 0.0f);

      if (brake) integ[i] = 0.0f;                        // don't wind up while braking
    }
    prevSp[i]   = sp;
    prevMeas[i] = rpmFilt[i];
    driveMotor(i, duty, brake);
  }
  odoUpdate();                                      // wheel odometry from this tick's count deltas
}

// ===================== CORE 0: serial test =====================
static const char *ACC_PROMPT[6] = {
  "+Y up  (robot level, upright)",
  "-Y up  (robot upside down)",
  "+X up  (robot on its LEFT side, right side facing up)",
  "-X up  (robot on its RIGHT side, left side facing up)",
  "+Z up  (nose down, back facing up)",
  "-Z up  (nose up, back facing down)",
};

// RC sticks -> velocity targets (runs on core 0). Core 1 does the kinematics.
// NOT CALLED any more: the RC now commands cell moves (rcFlick() in the MAZE section). Kept for reference.
static void rcControl() {
  uint16_t a = rcRead(RC_CH_STRAFE);
  uint16_t b = rcRead(RC_CH_FWD);
  if (!a || !b) { setVelocities(0, 0, 0); return; }   // failsafe: signal lost -> stop
  setVelocities(SIGN_STRAFE * rcNorm(a) * RC_MAX_VX_MS,
                SIGN_FWD    * rcNorm(b) * RC_MAX_VY_MS,
                0);
}

// ===================== MAZE: ToF-only cell moves + wall map (core 0) =====================
// MAZE_SECTION_BEGIN
// The robot never rotates: the heading is held from the BOOTSEL press, so N = forward at start, E = right, S = back, W = left.
// Position and map come from the ToFs. Wheel odometry is used only when a move has no ToF reference (NOREF: ODO / RUN
// moves), and it hands over to the ToF as soon as a wall comes in range. The velocity layer on core 1 (lidar centering, yaw hold,
// collision guard) is NOT changed: a move only commands the speed along the direction of travel via setVelocities().
//
//   IDLE -> SENSE (standstill window) -> GATE -> DRIVE -> SETTLE (window, up to 2 creep corrections) -> MAP -> IDLE
//   A refused gate or an abort goes back to IDLE; position and map stay unchanged.
//
// RC: flick the pitch stick (CH2) up/down = N/S, the roll stick (CH1) right/left = E/W. The move fires when the stick
//     comes back to centre: peak deflection >= RC_FLICK_MIN -> 1 cell, >= RC_FLICK_FULL -> 2 cells.
// Map: maze[y][x], x grows E, y grows N, start = (START_X, START_Y).
//     bits: 1 = visited, 2 = N wall (front), 4 = E (right), 8 = S (back), 16 = W (left). 0 = unvisited.
//     A wall is written to both neighbours, so an unvisited cell can already hold a wall seen from its neighbour.
// One CSV line per move (header: see logHeader()).

// grid size, start, goal, pitch: MAZE SETTINGS at the top of the file
static int8_t START_X = START_CELL_X;               // swapped with the orientation (see MAZE SETTINGS)
static int8_t START_Y = START_CELL_Y;

// ---- geometry / calibration: measure, then paste the values printed by "ccal" / "tcal" ----
static float CELL_P_MM   = PITCH_FIXED_MM;                  // cell pitch, wall centre to wall centre (MAZE SETTINGS, "pitch")
static float C_MM[4]     = { 61.8f, 57.9f, 96.2f, 97.0f };  // reading when centred in a closed cell: front, back, left, right
static float TOF_GAIN[4] = { 1.0f, 1.0f, 1.0f, 1.0f };      // per-sensor ToF calibration (maze layer only): mm = gain * raw + off
static float TOF_OFF[4]  = { 0.0f, 0.0f, 0.0f, 0.0f };
// ---- sample window / classification ----
#define WIN_N 8                                     // fresh samples per sensor in a standstill window
#define WIN_N_FAR 16                                // settle window when the nearest wall along the move axis is far
static const uint8_t  WIN_MIN        = 4;           // fewer kept samples -> sensor invalid (counts as a wall / blocked)
static const float    WIN_OUTLIER_MM = 15.0f;       // samples further than this from the median are dropped ...
static const float    WIN_OUTLIER_FRAC = 0.03f;     // ... or 3 % of the median if larger (ToF noise grows with range)
static const float    SETTLE_FAR_MM  = 400.0f;      // nearest along-axis reading above this -> settle window of WIN_N_FAR
static const float    SCATTER_MARGIN_MM = 20.0f;    // window too scattered to be valid, but every sample beyond the cell boundary (C + P/2 + this)
                                                    // -> no wall in this cell on that side: open / far, not a wall
static int            OFFSET_K_MAX   = 2;           // start offset (e0) and settle check only use walls up to this many cells away. 0 = only the
                                                    // walls of the current cell (your ToFs read 30-50 mm short / unsteady at 1 cell). Raise to 1..3
                                                    // once "win" shows walls 1 cell away reading C + 225 within a few mm
static const uint32_t WIN_TIMEOUT_MS = 600;
static const int16_t  TOF_FAR_RAW    = 1400;        // raw reading >= this (incl. 8190 "no target") = far: clear, no obstacle
static const int16_t  TOF_PREC_FAR_RAW = 2300;      // same for a sensor in long-range high-accuracy mode (long look)
static const int16_t  TOF_MIN_RAW    = 20;          // raw reading below this (the 0s the VL53L0X gives with no target) = invalid
static const uint8_t  FAR_MIN_N      = 2;           // window with at least this many 8190s and no steady group of readings = clear
static const float    TOF_FAR_MM     = 9999.0f;     // value stored for a far sample
static float          TRUST_MAX_MM   = 700.0f;      // reliable ToF range: a reading is used for target / progress only below this, and a
                                                    // move needs a reference that stays below it. Raise it if "win" shows steady readings
                                                    // further out (a wall 3 cells away reads ~735 front/back, ~772 left/right)
static float          TRUST_FAR_MM   = 1200.0f;     // no reference below TRUST_MAX_MM (walls 3+ cells away both ways): a reading up to this
                                                    // is still used if the gate window was steady (no 8190, at most 2 samples off) and the
                                                    // sensor has already been seen reading steadily that far (learned per sensor). 0 = off
static const int      FREE_MAX       = 4;           // max cells per move
static const uint8_t  FAR_MAX_CELLS  = 3;           // a move on the far tier (readings up to TRUST_FAR_MM) is never longer than this
static const float    HO_MARGIN_MM   = 50.0f;       // handover move (behind wall at the start, ahead wall at the end): both counted in
                                                    // range only below TRUST_MAX_MM - this ...
static const float    HO_OVERLAP_MM  = 80.0f;       // ... and both in range together over at least this much travel
static const float    BRIDGE_MAX_MM  = 400.0f;      // all ToF references lost mid-move: carry on on the wheels this far at most
static const uint32_t BRIDGE_AFTER_MS = 120;        // ... once no ToF progress came for this long (ks checked on that axis only)

// ---- drive ----
static float MV_KP     = 3.0f;                      // m/s per m of remaining distance (3 -> full speed beyond ~80 mm)
static float MV_VMAX   = 0.54f;                     // m/s
static float MV_VCREEP = 0.05f;                     // m/s, minimum speed outside the stop band
static float MV_ACC    = 5.0f;                      // m/s^2, limits speeding up only (stopping is never limited)
static float MV_DEC    = 0.85f;                     // m/s^2 the robot can really brake at: speed <= sqrt(2 * MV_DEC * remaining distance)
static float MV_LAG_MS = 60.0f;                     // ms of sensing + motor delay: the speed is chosen for where the robot will be this much later
static float MV_VMAX_EW   = 0.54f;                  // m/s max for E/W (strafe) moves: at 0.4 the robot drifted ~30 mm N/S and clipped wall ends
static float MV_VCREEP_EW = 0.07f;                  // m/s creep for E/W moves (strafing stalls at very low wheel speed)
static const float    MV_VCORR        = 0.10f;      // m/s max during a settle correction
static const float    MV_TOL_MM       = 3.0f;       // stop band: enter within this (speed 0) ...
static const float    MV_TOL_EXIT_MM  = 10.0f;      // ... leave only beyond this (2 updates in a row); settle does the fine check
static const uint32_t MV_DONE_MS      = 100;        // in the band this long -> stopped
static const uint32_t MV_NOSENS_MS    = 300;        // no valid progress sensor this long -> abort
static const uint32_t MV_TICK_MS      = 10;         // speed command rate
static const uint32_t MV_TIMEOUT_MS   = 5000;       // + MV_TIMEOUT_CELL_MS per cell
static const uint32_t MV_TIMEOUT_CELL_MS = 1500;
static const uint32_t CORR_TIMEOUT_MS = 1500;
static const float    FUSE_R0_MM      = 300.0f;     // progress fusion weight 1 / (1 + (reading / R0)^2)
static const float    SUM_DRIFT_MM    = 12.0f;      // (A + B) drifting more than this from A0 + B0 -> drop one sensor
static const float    JUMP_BASE_MM    = 20.0f;      // a progress sample jumping more than this (+ 1.5 * vmax * dt) is ignored
static const float    E0_AGREE_MM     = 8.0f;       // start offsets from ahead / behind averaged if they agree this well
static const float    CLOSE_MM        = 3.0f;       // ahead reading below C + this -> stop (arrived if a wall was expected there, else abort)
static const uint32_t SAMPLE_STALE_MS = 150;
static const float    SPIKE_MM        = 25.0f;      // a sample this far (+ 3 %) from the median of its last 3 counts as scatter
static const float    AB_ALPHA        = 0.30f;      // alpha-beta filter on the fused progress (ToF only, runs every MV_TICK_MS): position gain
static const float    AB_BETA         = 0.03f;      // ... speed gain

// ---- settle ----
static const uint32_t SETTLE_MS   = 400;            // wait after stopping before the verify window
static const float    CORR_MIN_MM = 4.0f;           // |e| above this (and below CORR_MAX_MM) -> creep correction
static const float    CORR_MAX_MM = 40.0f;          // |e| at/above this -> no correction, logged SUSPECT
static const uint8_t  CORR_MAX_N  = 2;              // corrections per move

// ---- side walls of intermediate cells (multi-cell runs) ----
static const float    SIDE_WIN_MM  = 40.0f;         // +- window around the cell centre crossing
static const float    SIDE_LEAD_MM = 30.0f;         // side sensors sit this far ahead (N) of the robot centre
static const float    SIDE_FRAC    = 0.6f;          // wall if at least this fraction of samples is below the threshold
static const uint16_t SIDE_MIN_N   = 3;             // fewer samples -> that edge is left as it was

// ---- flood-fill solver ----
static int8_t   GOAL_X = GOAL_CELL_X;               // goal cell (MAZE SETTINGS). "goal x y" changes it until power-off
static int8_t   GOAL_Y = GOAL_CELL_Y;
static const int      RAY_K_MAX      = 2;           // map what each ToF sees along its line up to this many cells (walls 2 cells away: 510 / 547 mm)
static const uint16_t SOLVE_MAX_CMDS = 600;         // give up after this many commands
static const uint8_t  SOLVE_MAX_REFUSE = 16;        // refused moves in a row (no successful move between) before giving up
static const uint32_t WIN_REUSE_MS   = 1500;        // next move within this time of the last standstill window (no motion since) reuses it
static const uint32_t LONG_PRESS_MS  = 1500;        // BOOTSEL held this long while stopped = new start

// ---- wheel odometry: ks learning + moves without a ToF reference (NOREF) ----
static bool  KS_LEARN             = true;           // learn K_SLIP[N/E/S/W] from ToF-measured moves (each direction on its own)
static const uint8_t  KS_N_APPLY  = 3;              // measurements before the learned value replaces K_SLIP[d] ...
static const float    KS_GROSS    = 0.15f;          // ... unless the first one already says K_SLIP[d] is this far (15 %) off: then at once
static const float    KS_FIRST_V  = 0.5f;           // speed factor until one move has checked K_SLIP in that direction (a K_SLIP far off
                                                    // makes the robot faster than commanded; flash-loaded ks counts as checked)
static const uint8_t  KS_N_FULL   = 6;              // measurements (per direction) for full confidence
static const float    KS_SPREAD0  = 0.05f;          // spread assumed before any measurement (5 %)
static const float    KS_SPREAD_MAX = 0.10f;        // spread (relative) at which the confidence is 0 (3 % -> 0.7, 5 % -> 0.5)
static const float    KS_OUTLIER  = 0.15f;          // a measurement this far (15 %) off the estimate is not learned (slip / bump)
static const float    KS_W_MIN    = 0.10f;          // slowest learning rate (weight of the newest measurement)
static bool  ODO_EN               = true;           // NOREF (after waiting): drive on wheel odometry for as many cells as keep ...
static float ODO_SIG_MAX_MM       = 45.0f;          // ... the position uncertainty on that axis below this (P/2 = wrong cell)
static float ODO_CONF_MIN         = 0.5f;           // ks confidence below this: odometry assumed KS_REL_LOW wrong (allows only ~1-2 cells)
static const float    KS_REL_LOW  = 0.15f;          // odometry error per distance driven while the confidence is low (15 %)
static bool  RUN_EN               = true;           // odometry used up: drive on until the wall ahead is seen (re-anchors the position),
static float RUN_SIG_MAX_MM       = 65.0f;          // ... but only as far as keeps the uncertainty below this
static const uint8_t  RUN_MAX_REPEAT = 3;           // more runs than this without a normal ToF move in between -> NOREF (solver re-plans)
static float MV_VODO              = 0.30f;          // m/s top speed while on odometry (ODO / RUN)
static const uint32_t LIDAR_WAIT_MS = 1000;         // NOREF: wait this long, then look again (lidar glitch?) before using odometry
#define SNAP_N 5                                    // wall seen while on odometry: used once SNAP_N samples in a row ...
static const float    SNAP_AGREE_MM = 8.0f;         // ... give the same correction within this (junk readings never do)
static const float    SNAP_WARN_MM  = 70.0f;        // correction above this at the snap: warning (cell count may be off)
static const uint8_t  RUN_MAX_CELLS = 8;            // run to wall: never more than this many cells (also stops at the goal / grid edge)
static const float    SIG_TOF_MM    = 3.0f;         // position uncertainty after a ToF-checked stop

// ---- long look: no ToF reference along the move axis and the wheels cannot do the move -> the two axis sensors go to
// long-range high-accuracy mode for one standstill window (VL53L0X: ~2 m, 200 ms per reading), then back ----
static bool  PREC_EN              = true;           // "prec 0/1"
static const uint8_t  PREC_N       = 7;             // readings per sensor in the long-look window (~1.4 s)
static const uint8_t  PREC_WIN_MIN = 4;             // ... that must agree (the fast windows' outlier band, 3 % of the range)
static const uint32_t PREC_WIN_MS  = 2500;          // window timeout
static const uint32_t PREC_SWITCH_MS = 1500;        // waiting for core 1 to switch the sensors, at most
static const float    PREC_MAX_MM  = 2000.0f;       // readings up to this are used (steady window only)
static const float    PREC_SIG0_MM = 5.0f;          // position uncertainty after a long look: this + PREC_SIG_REL * reading
static const float    PREC_SIG_REL = 0.015f;
static const int      PREC_RAY_MAX = 7;             // map up to this many cells along the line from a long look
static const float    PREC_AMBIG   = 0.30f;         // x P: a reading this far from a whole number of cells is not used
// ---- side openings as position marks: a side sensor going wall -> opening (or back) is at a cell boundary ----
static bool  EDGE_EN              = true;           // "edge 0/1"
static const float    EDGE_OPEN_MARGIN = 40.0f;     // side reading above C + P/2 + this (or far) = opening; below C + P/2 = wall
static const float    EDGE_BIAS_MM = 0.0f;          // the beam sees a wall a little past its end (cone): add here if the
                                                    // EDGE lines show a steady offset
static const float    EDGE_MAX_CORR = 0.30f;        // x P: an edge implying more than this is not used (wrong boundary)
static const float    EDGE_GAP_MM  = 40.0f;         // the two samples around an edge must be this close (else too coarse)
static const float    EDGE_SIG_MM  = 15.0f;         // position uncertainty right after an edge fix
static const float    TOF_LAG_MS   = 10.0f;         // a ToF sample shows where the robot was this long ago
// ---- SUSPECT move: the settle window measured the error; correct it right away if the cell count checks out ----
static float          SUSP_CORR_MAX = 0.40f;        // x P: errors up to this are corrected (beyond: too close to the next cell)
static const float    SUSP_CORR_V   = 0.15f;        // m/s for that correction
// ---- solver: no progress (no new cell, no new best distance to the goal) this long -> hand over (flood fill <-> wall follow)
static uint32_t       STUCK_MS     = 30000;
// ---- wall-follow test build: true = solving starts with wall following and never hands over (wall_follow_test.ino)
static bool  WF_TEST              = false;
// ---- re-fix after a SUSPECT move ----
static bool  FIX_EN               = true;           // SUSPECT (cell count in doubt): drive to the closest wall the map knows on that
                                                    // axis, stop centred in front of it (C_MM, the normal stop), position from the map
static const int      FIX_MAX_CELLS = 6;            // ... only walls up to this many cells away
// ---- wall following: last resort while solving ----
static bool  WF_EN                = true;           // the flood fill cannot go on by itself (no path / stuck / command limit / position
                                                    // lost) -> wall following instead of stopping
static bool  WF_AT_NOREF          = false;          // true = also switch right away at NOREF (after the wait) when ks conf < WF_CONF_MIN.
static float WF_CONF_MIN          = 0.40f;          // Off: in the sims, letting the flood fill re-plan around it first solved more
static bool  WF_RIGHT             = true;           // true = right-hand rule, false = left-hand rule ("wf l" / "wf r")
static const uint8_t  WF_MAX_VISITS = 6;            // wall following entered one cell more often than this = going in circles
static const uint8_t  SOLVE_MAX_SWITCHES = 8;      // flood fill <-> wall follow hand-overs per run: the mode that gets stuck hands
                                                    // over to the other one (fresh refusal memory) until these are used up, then stop
// ---- run clock + hurry levels (competition time) ----
static bool  CLOCK_EN             = true;
static const float CLOCK_RUN_S    = 300.0f;         // the time the goal has to be reached in
static const float CLOCK_STOP_S   = 310.0f;         // stop at the next cell after this
static const float HURRY_PRIOR_S  = 3.0f;           // s per cell assumed before enough cells are driven ...
static const float HURRY_PRIOR_N  = 6.0f;           // ... weighted like this many cells
static const float HURRY_DETOUR   = 1.3f;           // the flood fill is optimistic (unknown = open): real path ~this much longer
static const float HURRY_MIN_S    = 60.0f;          // no hurry before this much clock time (a slow start says little yet)
static const float HURRY1_FRAC    = 0.5f;           // level 1: time needed > this share of the time left
static const float HURRY2_LEFT_S  = 90.0f;          // level 2: time needed > time left, and less than this left ...
static const float HURRY2_LAST_S  = 40.0f;          // ... or less than this left with the goal more than 2 cells away
//                                     level:   0 (stable)  1 (a bit)  2 (desperate)
static const float    HURRY_V[3]      = { 1.00f, 1.25f, 1.50f };   // top speed factor (the 290 rpm wheel limit still applies)
static const float    HURRY_DEC[3]    = { 1.00f, 1.00f, 1.30f };   // braking curve factor (> 1 = brakes later, harder)
static const uint32_t HURRY_SETTLE[3] = { 400, 250, 150 };         // ms wait after stopping before a window
static const uint32_t HURRY_WAIT[3]   = { 1000, 500, 0 };          // ms NOREF wait before looking again
static const uint8_t  HURRY_CORR[3]   = { 2, 1, 0 };               // settle corrections per move
static const float    HURRY_SIG[3]    = { 1.00f, 1.00f, 2.00f };   // odometry uncertainty allowed for wheel moves (ODO / RUN)
// level 2 also: no re-fix drives (a SUSPECT move keeps its cell count; a move given up half-way takes the wheels' cell)

// ---- RC flicks ----
static const float RC_FLICK_CENTER = 0.15f;         // |stick| below this = centred
static const float RC_FLICK_MIN    = 0.50f;         // peak deflection for a 1-cell move
static const float RC_FLICK_FULL   = 0.90f;         // peak deflection for a 2-cell move
static const bool  RC_FLICK_N2     = true;          // false = every flick is 1 cell

// ---- directions / sensors (robot never rotates: front = N, right = E, back = S, left = W) ----
#define D_N 0
#define D_E 1
#define D_S 2
#define D_W 3
#define W_VISITED 1
static const char    DIR_CH[4]      = { 'N', 'E', 'S', 'W' };
static const int8_t  DIR_DX[4]      = { 0, 1, 0, -1 };
static const int8_t  DIR_DY[4]      = { 1, 0, -1, 0 };
static const uint8_t DIR_BIT[4]     = { 2, 4, 8, 16 };
static const uint8_t DIR_OPP[4]     = { D_S, D_W, D_N, D_E };
static const uint8_t DIR_AHEAD[4]   = { LIDAR_FRONT, LIDAR_RIGHT, LIDAR_BACK,  LIDAR_LEFT  };
static const uint8_t DIR_BEHIND[4]  = { LIDAR_BACK,  LIDAR_LEFT,  LIDAR_FRONT, LIDAR_RIGHT };
static const uint8_t DIR_SIDE1[4]   = { LIDAR_LEFT,  LIDAR_FRONT, LIDAR_LEFT,  LIDAR_FRONT };
static const uint8_t DIR_SIDE2[4]   = { LIDAR_RIGHT, LIDAR_BACK,  LIDAR_RIGHT, LIDAR_BACK  };
static const float   DIR_SIDE_SHIFT[4] = { -SIDE_LEAD_MM, 0.0f, SIDE_LEAD_MM, 0.0f };  // N: sensors lead -> sample earlier
static const uint8_t SENSOR_DIR[4]  = { D_N, D_S, D_W, D_E };                         // wall seen by: front, back, left, right
static const char    SENSOR_CH[4]   = { 'F', 'B', 'L', 'R' };

// ---- map ----
// grid in the robot's frame: gW across (x, E) x gH forward (y, N) = MAZE_W x MAZE_H, or swapped by the orientation choice.
// The tables are MAZE_D x MAZE_D so both fit; only [0..gH-1][0..gW-1] is used.
#define MAZE_D ((MAZE_W > MAZE_H) ? MAZE_W : MAZE_H)
static int8_t  gW = MAZE_W, gH = MAZE_H;
static bool    gSwap = false;                       // true = MAZE_W runs forward
static uint8_t maze[MAZE_D][MAZE_D];                // [y][x]
static uint8_t mzOpen[MAZE_D][MAZE_D];              // edges the robot has driven through (same bits): never turned into a wall
static uint8_t mzSeen[MAZE_D][MAZE_D];              // edges observed by any sensor (same bits): known, wall or open
static int8_t  mzX = START_CELL_X, mzY = START_CELL_Y;   // current cell, updated only after a successful settle
static bool    wfOn = false;                        // wall following instead of the flood fill (until a new start / "wf 0")
static bool     clkRun = false;                     // run clock started (first solve after a new start)
static uint32_t clkT0 = 0;
static uint8_t  g_hurry = 0;                        // 0 stable, 1 a bit of hurry, 2 desperate (only rises during a run)
static uint32_t mzCells = 0;                        // cells driven since the new start
static bool     slActiveFlag = false;               // = slActive (the hurry level only applies while solving)
static uint8_t  hurryLvl() { return slActiveFlag ? g_hurry : 0; }
static float    clkSec() { return clkRun ? (millis() - clkT0) * 1e-3f : 0.0f; }
static uint32_t settleMs() { return HURRY_SETTLE[hurryLvl()]; }
static float    mvDec() { return MV_DEC * HURRY_DEC[hurryLvl()]; }
static uint8_t wfDir = 0;                           // wall following: direction of the last move (the hand rule turns relative to it)

static bool inGrid(int x, int y) { return x >= 0 && y >= 0 && x < gW && y < gH; }
static bool edgeKnown(int x, int y, uint8_t d) {
  if (inGrid(x, y)) return (mzSeen[y][x] & DIR_BIT[d]) != 0;
  const int nx = x + DIR_DX[d], ny = y + DIR_DY[d];
  return inGrid(nx, ny) && (mzSeen[ny][nx] & DIR_BIT[DIR_OPP[d]]);
}
static void setEdge(int x, int y, uint8_t d, bool wall) {   // writes the edge into both neighbours
  const int nx = x + DIR_DX[d], ny = y + DIR_DY[d];
  const uint8_t b = DIR_BIT[d], ob = DIR_BIT[DIR_OPP[d]];
  if (wall && ((inGrid(x, y) && (mzOpen[y][x] & b)) || (inGrid(nx, ny) && (mzOpen[ny][nx] & ob)))) return;   // driven through = open
  if (inGrid(x, y))   { if (wall) maze[y][x]   |= b;  else maze[y][x]   &= (uint8_t)~b;  mzSeen[y][x]   |= b;  }
  if (inGrid(nx, ny)) { if (wall) maze[ny][nx] |= ob; else maze[ny][nx] &= (uint8_t)~ob; mzSeen[ny][nx] |= ob; }
}
static bool edgeOpenKnown(int x, int y, uint8_t d) { return edgeKnown(x, y, d) && inGrid(x, y) && !(maze[y][x] & DIR_BIT[d]); }
static void lockOpen(int x, int y, uint8_t d) {     // the robot drove through this edge: open for good
  setEdge(x, y, d, false);
  const int nx = x + DIR_DX[d], ny = y + DIR_DY[d];
  if (inGrid(x, y))   mzOpen[y][x]   |= DIR_BIT[d];
  if (inGrid(nx, ny)) mzOpen[ny][nx] |= DIR_BIT[DIR_OPP[d]];
}

// ---- ToF samples ----
// newest sample of sensor i if it is newer than *lastSeq. raw: mm, TOF_FAR_MM = far, -1 = invalid
static bool tofFresh(uint8_t i, uint32_t *lastSeq, float *raw) {
  uint32_t s1 = g_lidarSeqI[i];
  if (s1 == *lastSeq) return false;
  int16_t r = -1;
  for (uint8_t t = 0; t < 3; t++) {                 // re-read if core 1 published a newer sample meanwhile
    r = g_lidar[i];
    const uint32_t s2 = g_lidarSeqI[i];
    if (s2 == s1) break;
    s1 = s2;
  }
  *lastSeq = s1;
  const int16_t farRaw = ((g_tofPrecNow >> i) & 1) ? TOF_PREC_FAR_RAW : TOF_FAR_RAW;
  *raw = (r < TOF_MIN_RAW) ? -1.0f : (r >= farRaw) ? TOF_FAR_MM : (float)r;
  return true;
}
static float tofCal(uint8_t i, float raw) {         // keeps -1 (invalid) and TOF_FAR_MM (far) unchanged
  if (raw < 0.0f || raw >= TOF_FAR_MM) return raw;
  return TOF_GAIN[i] * raw + TOF_OFF[i];
}

// ---- standstill sample window: WIN_N fresh samples per sensor, median outlier rejection ----
static float    wnRaw[4][WIN_N_FAR];
static uint8_t  wnGot[4];
static uint8_t  wnN = WIN_N;                        // samples per sensor for the current window
static uint32_t wnSeq[4];
static uint32_t wnT0;
static bool     wnPrec = false;                     // the current window is a long look (precise mode, slow readings)
static bool     lookOnly = false;                   // "look ns/ew": print only
static uint32_t wnDoneT = 0;                        // when the last window completed
static bool     wnDone = false;                     // a completed standstill window is in the buffers
static bool     mzReuse = false;                    // SENSE_WIN: gate on the last window instead of a new one
static float    tofSteadyMax[4] = { 0, 0, 0, 0 };   // farthest distance each sensor has read steadily in a window (since power-up)
static float    wnRawAvg[4], wnAvg[4];              // raw / calibrated mean of the kept samples (TOF_FAR_MM = far, -1 = none)
static uint8_t  wnCnt[4];
static bool     wnOk[4];
static float    wnNear[4];                          // scattered far window: nearest sample (caps the free cells), else TOF_FAR_MM

static void winStart(uint8_t n = WIN_N) {
  wnN = (n > WIN_N_FAR) ? WIN_N_FAR : n;
  wnDone = false;
  wnPrec = false;
  for (uint8_t i = 0; i < 4; i++) { wnGot[i] = 0; wnSeq[i] = g_lidarSeqI[i]; }
  wnT0 = millis();
}
static void winReduce(uint8_t i) {
  float a[WIN_N_FAR];
  uint8_t n = 0;
  for (uint8_t k = 0; k < wnGot[i]; k++) if (wnRaw[i][k] >= 0.0f) a[n++] = wnRaw[i][k];
  wnRawAvg[i] = -1.0f; wnAvg[i] = -1.0f; wnCnt[i] = 0; wnOk[i] = false; wnNear[i] = TOF_FAR_MM;
  if (n == 0) return;
  for (uint8_t p = 1; p < n; p++) {                 // insertion sort
    const float v = a[p];
    int q = p - 1;
    while (q >= 0 && a[q] > v) { a[q + 1] = a[q]; q--; }
    a[q + 1] = v;
  }
  const float med = a[(n - 1) / 2];                 // lower median = a real sample
  const float band = fmaxf(WIN_OUTLIER_MM, WIN_OUTLIER_FRAC * med);
  float sum = 0.0f;
  uint8_t m = 0;
  for (uint8_t k = 0; k < n; k++) if (fabsf(a[k] - med) <= band) { sum += a[k]; m++; }
  wnCnt[i] = m;
  wnRawAvg[i] = sum / m;                            // m >= 1 (the median itself)
  wnAvg[i] = tofCal(i, wnRawAvg[i]);
  wnOk[i] = (m >= (wnPrec ? PREC_WIN_MIN : WIN_MIN));
  // 8190 = nothing in range. Between its 8190s a VL53L0X with no target also returns random values (200..800, 0), so
  // no steady group forms. A window with 8190s and no steady group of readings = clear (far), no cap on the free cells.
  // A real wall reads steadily (WIN_MIN samples agreeing) and still wins, 8190s or not.
  if (!wnOk[i]) {
    uint8_t nFar = 0;
    for (uint8_t k = 0; k < n; k++) if (a[k] >= TOF_FAR_MM) nFar++;
    if (nFar >= FAR_MIN_N) {
      wnRawAvg[i] = TOF_FAR_MM; wnAvg[i] = TOF_FAR_MM; wnCnt[i] = nFar; wnOk[i] = true;
      return;
    }
  }
  // VL53L0X near its range limit (or its cone catching side walls far down a corridor): readings scatter, so no WIN_MIN
  // of them agree. A wall inside the cell reads close and steady, so "enough samples, all far" = open / far, not a wall.
  // Stored as far (never used for target / progress); the nearest sample still caps the free cells (winFree).
  if (!wnOk[i] && !wnPrec && n >= WIN_MIN && tofCal(i, a[0]) > C_MM[i] + 0.5f * CELL_P_MM + SCATTER_MARGIN_MM) {
    wnNear[i] = tofCal(i, a[0]);
    wnRawAvg[i] = TOF_FAR_MM; wnAvg[i] = TOF_FAR_MM; wnCnt[i] = n; wnOk[i] = true;
  }
}
// steady window: a real reading (no 8190 / far sample, at most 2 samples off the median group)
static bool winSteady(uint8_t i) {
  if (!wnOk[i] || !(wnAvg[i] < TOF_FAR_MM) || wnCnt[i] + 2 < wnGot[i]) return false;
  for (uint8_t k = 0; k < wnGot[i]; k++) if (wnRaw[i][k] >= TOF_FAR_MM) return false;
  return true;
}
static void pitchFromWindow();
static bool winPoll() {                             // true when the window is complete (or timed out)
  bool full = true;
  for (uint8_t i = 0; i < 4; i++) {
    float r;
    if (wnGot[i] < wnN && tofFresh(i, &wnSeq[i], &r)) wnRaw[i][wnGot[i]++] = r;
    if (wnGot[i] < wnN) full = false;
  }
  if (!full && (uint32_t)(millis() - wnT0) < (wnPrec ? PREC_WIN_MS : WIN_TIMEOUT_MS * wnN / WIN_N)) return false;
  for (uint8_t i = 0; i < 4; i++) {
    winReduce(i);
    if (!wnPrec && winSteady(i) && wnAvg[i] < TRUST_FAR_MM && wnAvg[i] > tofSteadyMax[i]) tofSteadyMax[i] = wnAvg[i];
  }
  wnDone = true; wnDoneT = millis();
  pitchFromWindow();                                // maze windows: cell pitch from opposite wall pairs
  return true;
}
static bool winWall(uint8_t i) { return !wnOk[i] || wnAvg[i] < C_MM[i] + 0.5f * CELL_P_MM; }   // invalid counts as a wall
static int  winK(uint8_t i) {                       // free cells before the wall seen by sensor i (round)
  const int k = (int)lroundf((wnAvg[i] - C_MM[i]) / CELL_P_MM);
  return (k < 0) ? 0 : k;
}
static int  winFree(uint8_t i) {
  if (!wnOk[i]) return 0;
  int k = winK(i);
  if (wnNear[i] < TOF_FAR_MM) {                     // scattered far window: be conservative, the nearest sample may be a wall
    int kn = (int)lroundf((wnNear[i] - C_MM[i]) / CELL_P_MM);
    if (kn < 0) kn = 0;
    if (kn < k) k = kn;
  }
  return (k > FREE_MAX) ? FREE_MAX : k;
}

// offset of the robot from its cell centre along dir (+ = already ahead of centre), from the nearest wall
// within FREE_MAX cells ahead or behind. Both usable and agreeing within E0_AGREE_MM -> averaged.
static char  offSrc = '-';                          // 'A' ahead, 'B' behind, '2' both, '-' none
static bool winOffset(uint8_t dir, float *e) {
  const uint8_t a = DIR_AHEAD[dir], b = DIR_BEHIND[dir];
  const bool okA = wnOk[a] && wnAvg[a] < TRUST_MAX_MM && winK(a) <= OFFSET_K_MAX;
  const bool okB = wnOk[b] && wnAvg[b] < TRUST_MAX_MM && winK(b) <= OFFSET_K_MAX;
  const int  kA = okA ? winK(a) : 99, kB = okB ? winK(b) : 99;
  const float eA = okA ? C_MM[a] + kA * CELL_P_MM - wnAvg[a] : 0.0f;
  const float eB = okB ? wnAvg[b] - C_MM[b] - kB * CELL_P_MM : 0.0f;
  if (okA && okB && fabsf(eA - eB) <= E0_AGREE_MM) { *e = 0.5f * (eA + eB); offSrc = '2'; return true; }
  if (okA && (!okB || kA < kB || (kA == kB && wnAvg[a] <= wnAvg[b]))) { *e = eA; offSrc = 'A'; return true; }
  if (okB) { *e = eB; offSrc = 'B'; return true; }
  *e = 0.0f; offSrc = '-';
  return false;
}

// ---- FSM ----
#define M_OFF         0
#define M_IDLE        1
#define M_START_WAIT  2
#define M_START_WIN   3
#define M_CAL_WIN     4
#define M_SENSE_WAIT  5
#define M_SENSE_WIN   6
#define M_DRIVE       7
#define M_SETTLE_WAIT 8
#define M_SETTLE_WIN  9
#define M_REF_WAIT    10                            // NOREF: waiting LIDAR_WAIT_MS before looking again
#define M_PREC_ON     11                            // long look: waiting for the axis sensors to switch to precise mode
#define M_PREC_WIN    12                            // long look: the precise window
#define M_PREC_OFF    13                            // long look: waiting for them to switch back
#define M_CW_SETTLE   14                            // continuous wall following: coming to rest before a look
#define M_CW_WIN      15                            // continuous wall following: standstill window -> hand rule
#define M_CW_DRIVE    16                            // continuous wall following: driving along the wall
static uint8_t  mzState = M_OFF;
static uint32_t mzT = 0;                            // state timer
static uint32_t mzLastMotion = 0;                   // last time a non-zero speed was commanded (standstill check)
static uint8_t  mzWinReq = 0, mzWinArgI = 0;        // serial window request: 1 print, 2 ccal, 3 tcal point
static float    mzWinArgMm = 0.0f;
static bool     g_telOn = true;                     // 200 ms telemetry line on/off ("tel 0/1")
static bool     g_mzDbg = false;                    // drive debug lines ("mzdbg 0/1")

// ---- cell pitch, measured on the fly ----
// Two opposite sensors seeing walls k1 and k2 cells away read (C1 + k1*P - e) and (C2 + k2*P + e): the robot's offset e
// cancels in the sum, so sum - C1 - C2 = (k1 + k2) * P. Every standstill window gives up to two such sums (front+back,
// left+right). They are fitted for the pitch P and the two C sums (ccal values as a prior: the real maze corrects them, a
// corridor with both side walls adjacent measures C_L + C_R directly). Only the 22 cm corridor spec is needed: P = 220 mm +
// the wall thickness. Applied between moves only (never during one), at most PITCH_STEP_MAX per update; kept in flash.
// Only readings below TRUST_MAX_MM are used: the same range the moves measure in (far readings run a few % long, and a sum
// spanning many cells weighs heavily, so they pulled the pitch up). The pitch is in the ToFs' own scale: if they read 2 %
// long, it shows ~2 % more than the tape measure, which is what the moves need (tcal fixes the scale itself).
static const float   PITCH_DEF      = PITCH_FIXED_MM;   // MAZE SETTINGS: the pitch used, and the start value when learning
static const float   PITCH_MIN      = 224.0f;       // limits (22 cm corridor + 4..30 mm walls)
static const float   PITCH_MAX      = 250.0f;
static const float   PITCH_SIG_S    = 4.5f;         // mm: noise of one sum (two window averages, both within TRUST_MAX_MM)
static const float   PITCH_SIG_C    = 6.0f;         // mm: how far the ccal C sums may be off in the real maze
static const float   PITCH_SIG_DEF  = 8.0f;         // mm: trust in PITCH_DEF (a guess)
static const float   PITCH_SIG_SAVED = 4.0f;        // mm: trust in a value measured before (flash): may be another maze
static const float   PITCH_GATE_MM  = 12.0f;        // a sum this far off the fit is dropped (wall end, gap, junk)
static const float   PITCH_STEP_MAX = 8.0f;         // mm one update may move CELL_P_MM while only one sum backs the fit (a bad
                                                    // early reading cannot jump it); 2+ agreeing sums (fit +-3 mm): no limit
static const float   PITCH_HDG_DEG  = 2.0f;         // only windows with the heading held this well (a turned robot reads long)
static const uint8_t PITCH_BUF      = 40;           // newest sums kept for the fit (keeps fine tuning)
static bool  PITCH_AUTO = PITCH_LEARN;              // false = fixed / set by hand ("pitch 236.5"), not measured
static float pitchP0 = PITCH_DEF, pitchSigP0 = PITCH_SIG_DEF;   // prior: value + trust
static float pitchEst = PITCH_DEF, pitchSig = PITCH_SIG_DEF;    // fit
static float pitchCs[2] = { 0.0f, 0.0f };           // fitted C sums: [0] front + back, [1] left + right (0 = not fitted yet)
static bool  pitchPending = false;
static float pitchLogged = 0.0f, pitchSavedP = 0.0f;
static bool  pitchSavedAuto = true;
static uint8_t  pitchN = 0, pitchHead = 0;
static uint16_t pitchUsedN = 0;                     // sums with walls 1+ cells away in the last fit (these carry the pitch)
struct PitchSample { uint8_t ax, n; float s, w; };   // w = 1 / sigma^2
static PitchSample pitchBuf[PITCH_BUF];
static bool hdgSettled(float tolDeg);
static float pitchCprior(uint8_t ax) { return ax ? C_MM[2] + C_MM[3] : C_MM[0] + C_MM[1]; }
static float pitchCnow(uint8_t ax)   { return (pitchCs[ax] > 0.0f) ? pitchCs[ax] : pitchCprior(ax); }
static void pitchReset(float p0, float sig0) {
  pitchP0 = p0; pitchSigP0 = sig0; pitchEst = p0; pitchSig = sig0;
  pitchCs[0] = pitchCs[1] = 0.0f; pitchN = pitchHead = 0; pitchUsedN = 0; pitchPending = false;
}
// weighted least squares for (cFB, cLR, P) with priors; 3 passes, sums off the fit by > PITCH_GATE_MM dropped
static bool pitchFit() {
  const float cp[2] = { pitchCprior(0), pitchCprior(1) };
  float x[3] = { pitchCnow(0), pitchCnow(1), pitchEst };
  const float wc = 1.0f / (PITCH_SIG_C * PITCH_SIG_C), wp = 1.0f / (pitchSigP0 * pitchSigP0);
  float var22 = pitchSigP0 * pitchSigP0;
  uint16_t used = 0;
  for (uint8_t pass = 0; pass < 3; pass++) {
    float A[3][3] = { { wc, 0, 0 }, { 0, wc, 0 }, { 0, 0, wp } };
    float b[3] = { wc * cp[0], wc * cp[1], wp * pitchP0 };
    used = 0;
    for (uint8_t k = 0; k < pitchN; k++) {
      const PitchSample &q = pitchBuf[k];
      const float gate = PITCH_GATE_MM * fmaxf(1.0f, 1.0f / (PITCH_SIG_S * sqrtf(q.w)));   // wider for far (noisier) sums
      if (pass > 0 && fabsf(q.s - x[q.ax] - q.n * x[2]) > gate) continue;
      const float n = (float)q.n, ws = q.w;
      A[q.ax][q.ax] += ws; A[q.ax][2] += ws * n; A[2][q.ax] += ws * n; A[2][2] += ws * n * n;
      b[q.ax] += ws * q.s; b[2] += ws * n * q.s;
      if (q.n) used++;
    }
    // 3x3 inverse (cofactors)
    const float c00 = A[1][1] * A[2][2] - A[1][2] * A[2][1], c01 = A[1][2] * A[2][0] - A[1][0] * A[2][2], c02 = A[1][0] * A[2][1] - A[1][1] * A[2][0];
    const float det = A[0][0] * c00 + A[0][1] * c01 + A[0][2] * c02;
    if (!(fabsf(det) > 1e-12f)) return false;
    const float inv[3][3] = {
      { c00 / det, (A[0][2] * A[2][1] - A[0][1] * A[2][2]) / det, (A[0][1] * A[1][2] - A[0][2] * A[1][1]) / det },
      { c01 / det, (A[0][0] * A[2][2] - A[0][2] * A[2][0]) / det, (A[0][2] * A[1][0] - A[0][0] * A[1][2]) / det },
      { c02 / det, (A[0][1] * A[2][0] - A[0][0] * A[2][1]) / det, (A[0][0] * A[1][1] - A[0][1] * A[1][0]) / det } };
    for (uint8_t r = 0; r < 3; r++) x[r] = inv[r][0] * b[0] + inv[r][1] * b[1] + inv[r][2] * b[2];
    var22 = inv[2][2];
  }
  if (!(x[2] > 100.0f && x[2] < 400.0f)) return false;
  pitchCs[0] = x[0]; pitchCs[1] = x[1];
  pitchEst = constrain(x[2], PITCH_MIN, PITCH_MAX);
  pitchSig = sqrtf(fmaxf(var22, 0.0f));
  pitchUsedN = used;
  return true;
}
static void pitchAddPair(uint8_t ax, uint8_t i1, uint8_t i2) {
  if (!(winSteady(i1) && winSteady(i2))) return;
  if (!(wnAvg[i1] < TRUST_MAX_MM && wnAvg[i2] < TRUST_MAX_MM)) return;   // both in the range the moves measure in
  const float s = wnAvg[i1] + wnAvg[i2], c = pitchCnow(ax);
  const int n = (int)lroundf((s - c) / pitchEst);
  if (n < 0 || n > 4) return;
  const float sig = PITCH_SIG_S;
  if (n == 0) { if (fabsf(s - c) > 3.0f * PITCH_SIG_C + PITCH_GATE_MM) return; }       // both walls adjacent: near the C sum
  else { const float pi = (s - c) / n; if (pi < PITCH_MIN - 8.0f || pi > PITCH_MAX + 8.0f) return; }   // implied pitch plausible
  const PitchSample q = { ax, (uint8_t)n, s, 1.0f / (sig * sig) };
  if (pitchN < PITCH_BUF) pitchBuf[pitchN++] = q;
  else { pitchBuf[pitchHead] = q; pitchHead = (uint8_t)((pitchHead + 1) % PITCH_BUF); }
  if (g_mzDbg) Serial.printf("PS %s n%d sum %.1f -> %.1f mm/cell\n", ax ? "L+R" : "F+B", n, s, n ? (s - c) / n : 0.0f);
}
// a standstill window in the maze (start / gate / settle): add its sums, refit
static void pitchFromWindow() {
  if (mzState != M_START_WIN && mzState != M_SENSE_WIN && mzState != M_SETTLE_WIN) return;   // not ccal / tcal / "win"
  if (!hdgSettled(PITCH_HDG_DEG)) return;
  const uint8_t n0 = pitchN, h0 = pitchHead;
  pitchAddPair(0, 0, 1);                            // front + back
  pitchAddPair(1, 2, 3);                            // left + right
  if (pitchN == n0 && pitchHead == h0) return;      // nothing new
  if (pitchFit() && PITCH_AUTO && pitchUsedN >= 1) pitchPending = true;
}
// between moves: move CELL_P_MM to the fit (at most PITCH_STEP_MAX per update)
static void pitchApply() {
  if (!pitchPending || !PITCH_AUTO) return;
  pitchPending = false;
  const float old = CELL_P_MM;
  const float lim = (pitchUsedN >= 2 && pitchSig < 3.0f) ? (PITCH_MAX - PITCH_MIN) : PITCH_STEP_MAX;
  CELL_P_MM = old + constrain(pitchEst - old, -lim, lim);
  if (fabsf(CELL_P_MM - pitchLogged) >= 0.5f) {
    Serial.printf("PITCH %.1f mm (was %.1f): measured from %u sums with walls 1+ cells away, fit %.1f +-%.1f mm, C sums F+B %.1f L+R %.1f\n",
                  CELL_P_MM, old, (unsigned)pitchUsedN, pitchEst, pitchSig, pitchCnow(0), pitchCnow(1));
    pitchLogged = CELL_P_MM;
  }
}
// flash writes: storeAll() (after a run) puts ks, pitch and the map, then writes the flash once
static bool eeBatch = false, eeDirty = false;
static void eeCommit() { if (eeBatch) eeDirty = true; else EEPROM.commit(); }
// flash: after the ks store
struct PitchStore { uint32_t magic; float pitch; uint8_t autoOn; };
static const uint32_t PITCH_MAGIC = 0x50495431;     // "PIT1"
static const int      PITCH_ADDR  = 128;
static void pitchSave(bool force) {
  if (!PITCH_LEARN) return;                         // fixed pitch: flash left alone
  if (!force && fabsf(CELL_P_MM - pitchSavedP) < 0.3f && PITCH_AUTO == pitchSavedAuto) return;
  PitchStore k; k.magic = PITCH_MAGIC; k.pitch = CELL_P_MM; k.autoOn = PITCH_AUTO ? 1 : 0;
  EEPROM.put(PITCH_ADDR, k);
  eeCommit();
  pitchSavedP = CELL_P_MM; pitchSavedAuto = PITCH_AUTO;
  Serial.printf("PITCH saved: %.1f mm (%s)\n", CELL_P_MM, PITCH_AUTO ? "auto" : "set by hand");
}
static void pitchLoad() {
  if (!PITCH_LEARN) {                               // fixed in code: the flash value (if any) is ignored
    PITCH_AUTO = false; CELL_P_MM = PITCH_DEF; pitchReset(PITCH_DEF, PITCH_SIG_DEF);
    pitchSavedP = CELL_P_MM; pitchSavedAuto = false; pitchLogged = CELL_P_MM;
    Serial.printf("PITCH fixed: %.1f mm (PITCH_LEARN off in the code)\n", CELL_P_MM);
    return;
  }
  PitchStore k;
  EEPROM.get(PITCH_ADDR, k);
  if (k.magic != PITCH_MAGIC || !(k.pitch >= 150.0f && k.pitch <= 400.0f)) {
    CELL_P_MM = PITCH_DEF; pitchReset(PITCH_DEF, PITCH_SIG_DEF); pitchSavedP = CELL_P_MM; pitchLogged = CELL_P_MM;
    Serial.printf("PITCH: nothing saved, starting at %.1f mm (auto)\n", CELL_P_MM);
    return;
  }
  PITCH_AUTO = (k.autoOn != 0);
  CELL_P_MM = k.pitch;
  pitchReset(constrain(k.pitch, PITCH_MIN, PITCH_MAX), PITCH_SIG_SAVED);
  pitchSavedP = CELL_P_MM; pitchSavedAuto = PITCH_AUTO; pitchLogged = CELL_P_MM;
  Serial.printf("PITCH loaded: %.1f mm (%s)\n", CELL_P_MM, PITCH_AUTO ? "auto: measured again in the maze" : "set by hand");
}

#define MODE_TOF 0
#define MODE_ODO 1
#define MODE_RUN 2
#define EDGE_MAX_N 6
struct EdgeObs { uint8_t sd, w2o; int8_t j; float d; bool fine; };   // side sensor 0/1, wall->opening?, boundary j (between
                                                    // cells j and j+1 from the start along dir), implied correction, sharp
struct MazeMove {
  uint8_t  dir, nReq, nTgt, nCorr, closeA, closeB, outCnt, aHistN, used, settleN;
  uint8_t  badA, badB;                              // last samples of the ahead / behind reference: bit = out of range / invalid / scatter
  bool     sickA, sickB;                            // reference currently scattering -> not used until it is clean again
  bool     corr, useA, useB, inBand, wallAtDest, suspect;
  float    trust;                                   // reference range limit for this move: TRUST_MAX_MM, or TRUST_FAR_MM (gate found only a far one)
  uint8_t  mode;                                    // MODE_TOF: ToF progress; MODE_ODO / MODE_RUN: wheel odometry until a wall is seen
  bool     waited, snapped;                         // NOREF already waited + looked again; odometry drive switched over to the ToF
  bool     fix;                                     // re-fix drive: to the closest known wall on axis fixAx (direction chosen at the gate)
  uint8_t  fixAx;                                   // 0 = E/W, 1 = N/S
  const char *src;                                  // who asked: "solve", "wf", "fix", "rc", "serial"
  float    pos0, odo0, snapD;                       // odometry (mm along dir) at the main drive start / this drive's start; snap correction
  float    dHist[SNAP_N]; uint8_t dHistN;           // snap check: ToF-implied minus odometry position, last SNAP_N ahead samples
  int8_t   sx, sy;
  int      gateFree, kA, kB;
  float    A0, B0, e0, T, sFinal, eSettle;          // logged values (gate window / main drive)
  float    eMain, odoMain;                          // first settle window after the main drive (before any creep): offset, odometry
  float    dA0, dB0;                                // baseline of the current drive (main or correction)
  float    tgt, s, sv, Anow, Bnow, vCmd, vmax;      // target / filtered progress (mm) / its rate (mm/ms) of the current drive, live readings, speed
  float    zSum; uint8_t zN;                        // fused progress measurements since the last tick
  float    aHist[3], bHist[3];                      // last 3 valid ahead / behind samples (progress uses their median)
  uint8_t  bHistN;
  uint32_t tReq, tDrive, tS, tA, tB, tBand, tTick, tDbg, timeoutMs;
  uint32_t seq[4];
  uint16_t sideTot[3][2], sideHit[3][2];            // [intermediate cell 1..3][side sensor 1..2]
  bool     handover;                                // gate: behind wall covers the start, the ahead one is picked up on the way
  bool     bridge;                                  // no ToF progress for a moment: carrying on on the wheels
  float    bridged;                                 // mm driven on the wheels that way (this move)
  float    brOdo0, brS0;                            // bridge start: odometry, progress
  float    acqHist[SNAP_N]; uint8_t acqN;           // ahead wall coming into range mid-move: implied baselines, must agree
  uint8_t  fixTry;                                  // re-fix: 0 = first wall, 1 = second (other side) wall
  int8_t   fixForce;                                // re-fix: only this direction (-1 = closest)
  char     e0src;
  const char *gate;
  bool     precDone, precOk;                        // long look done for this move / it gave a position
  int8_t   precKA;                                  // long look: cells free ahead to its wall (99 = nothing within ~2 m, -1 = no reading)
  float    precE;                                   // long look: offset from the cell centre
  bool     mainRec;                                 // eMain / odoMain recorded (first settle window after the main drive)
  bool     bigCorr;                                 // SUSPECT error corrected right away (once per move)
  uint8_t  edgeCls[2], edgeCnt[2];                  // side sensors: 0 unknown / 1 wall / 2 opening, new class samples in a row
  float    edgeP0[2], edgeP1[2];                    // position at the last sample of the old class / first of the new one
  EdgeObs  edges[EDGE_MAX_N]; uint8_t nEdge;        // side edges seen on this move
  float    odoCorr;                                 // ODO / RUN / bridge: correction from side edges added to the wheel progress
  uint8_t  edgeFix;                                 // edges used for that
  float    edgeOdo;                                 // odometry at the last edge fix
};
static MazeMove mv;

static void mvSetSpeed(float v) {                   // v along the direction of travel (m/s); centering / yaw hold untouched
  float vx = 0.0f, vy = 0.0f;
  if (mv.dir == D_N) vy = v; else if (mv.dir == D_S) vy = -v; else if (mv.dir == D_E) vx = v; else vx = -v;
  setVelocities(vx, vy, 0.0f);
  if (v != 0.0f) mzLastMotion = millis();
}

static int axisOf(uint8_t dir) { return (dir == D_N || dir == D_S) ? 1 : 0; }   // 0 = E/W (strafe), 1 = N/S (forward)
static float odoAxisMm(uint8_t dir) {               // wheel odometry along dir (mm): encoder counts summed on core 1 (g_odoX / g_odoY)
  const float p = axisOf(dir) ? g_odoY : g_odoX;
  return (dir == D_N || dir == D_E) ? p : -p;
}

// ---- ks learning: every ToF-measured move compares the distance the ToFs saw with the distance the wheels saw ----
// One value per direction of travel (index = D_N, D_E, D_S, D_W): mecanum wheels often slip differently N vs S and E vs W.
static float    ksEst[4]  = { 0.0f, 0.0f, 0.0f, 0.0f };   // learned slip factor (-> K_SLIP[d])
static float    ksVar[4]  = { 0.0f, 0.0f, 0.0f, 0.0f };   // spread of the measurements around it (relative, squared)
static float    ksConf[4] = { 0.0f, 0.0f, 0.0f, 0.0f };   // 0..1: how far the wheel odometry can be trusted in that direction
static uint16_t ksN[4]    = { 0, 0, 0, 0 };
static uint16_t ksOut[4]  = { 0, 0, 0, 0 };               // rejected measurements (slip / bump)
static uint8_t  ksRej[4]  = { 0, 0, 0, 0 };               // rejected in a row
static float    mzSig[2]  = { 3.0f, 3.0f };         // position uncertainty along each axis (mm): small after a ToF-checked stop,
                                                    // grows with every metre driven on odometry
static const char *const KS_NAME[4] = { "N", "E", "S", "W" };
static void ksResetAll() { for (int i = 0; i < 4; i++) { ksEst[i] = ksVar[i] = ksConf[i] = 0.0f; ksN[i] = ksOut[i] = 0; ksRej[i] = 0; } }
static int ksOpp(int d) { return (d + 2) & 3; }
// K_SLIP[d] in use: its own estimate once it has KS_N_APPLY measurements. Before that the axis pooled (own + opposite direction,
// weighted by their counts) as soon as the two together have KS_N_APPLY, so a K far off is fixed as fast as with one value per axis;
// or its own first measurement at once if that says the value in use is more than KS_GROSS off.
static void ksApply(int d) {
  const int o = ksOpp(d);
  if (ksN[d] >= KS_N_APPLY) { K_SLIP[d] = ksEst[d]; return; }
  const float no = (float)((ksN[o] > KS_N_FULL) ? KS_N_FULL : ksN[o]);
  if (ksN[d] + ksN[o] >= KS_N_APPLY) K_SLIP[d] = (ksN[d] * ksEst[d] + no * ksEst[o]) / (ksN[d] + no);
  else if (ksN[d] >= 1 && fabsf(ksEst[d] / K_SLIP[d] - 1.0f) > KS_GROSS) K_SLIP[d] = ksEst[d];
}
static float ksConfOf(int d) {
  return fminf(1.0f, ksN[d] / (float)KS_N_FULL) * constrain(1.0f - sqrtf(ksVar[d]) / KS_SPREAD_MAX, 0.0f, 1.0f);
}
static void ksUpdate(int d, float kMeas) {
  if (ksN[d] == 0) { ksEst[d] = kMeas; ksVar[d] = KS_SPREAD0 * KS_SPREAD0; ksN[d] = 1; }
  else {
    const float r = kMeas / ksEst[d] - 1.0f;
    const float w = fmaxf(1.0f / (ksN[d] + 1), KS_W_MIN);
    if (ksN[d] >= KS_N_APPLY && fabsf(r) > KS_OUTLIER) {   // slipped / bumped: not learned, but it costs confidence
      ksVar[d] = (1.0f - w) * ksVar[d] + w * KS_OUTLIER * KS_OUTLIER;
      ksOut[d]++;
      if (++ksRej[d] >= 3) { ksN[d] = 0; ksRej[d] = 0; }   // 3 in a row: the estimate itself is off, start again
    } else {
      ksRej[d] = 0;
      ksEst[d] += w * (kMeas - ksEst[d]);
      ksVar[d] = (1.0f - w) * ksVar[d] + w * r * r;
      if (ksN[d] < 60000) ksN[d]++;
    }
  }
  ksConf[d] = ksConfOf(d);
  ksApply(d);
  ksApply(ksOpp(d));                                  // the opposite direction may still be running on the pooled value
}
// after a successful move: only a pure ToF move whose start offset AND the offset right after the main drive were measured by
// a window. The main drive only: the creep corrections after it are left out (at creep speed the rollers slip a lot, noisy)
static void ksLearn() {
  if (!KS_LEARN || mv.mode != MODE_TOF || mv.suspect) return;
  const int d = mv.dir;
  if (isnan(mv.eMain) || mv.e0src == '-') {
    if (g_mzDbg) Serial.printf("KS %s: skipped (no wall in range to measure the %s)\n", KS_NAME[d], isnan(mv.eMain) ? "stop" : "start");
    return;
  }
  const float dTof = mv.nTgt * CELL_P_MM + mv.eMain - mv.e0;    // mm the robot really moved in the main drive
  const float dOdo = mv.odoMain - mv.pos0;                      // mm the wheels say for the same drive (scaled by the current ks)
  if (dTof < 150.0f || dOdo < 100.0f) { if (g_mzDbg) Serial.printf("KS %s: skipped (too short)\n", KS_NAME[d]); return; }
  const float kMeas = K_SLIP[d] * dTof / dOdo;
  if (kMeas < 0.3f || kMeas > 1.6f) {
    if (g_mzDbg) Serial.printf("KS %s: skipped (tof %.1f odo %.1f -> %.3f out of range: check CPR / wheel radius)\n", KS_NAME[d], dTof, dOdo, kMeas);
    return;
  }
  ksUpdate(d, kMeas);
  if (g_mzDbg) Serial.printf("KS %s: main drive tof %.1f odo %.1f -> %.3f | est %.3f n %u spread %.1f%% conf %.2f\n", KS_NAME[d],
                             dTof, dOdo, kMeas, ksEst[d], (unsigned)ksN[d], 100.0f * sqrtf(ksVar[d]), ksConf[d]);
}
// uncertainty after driving distMm on odometry in direction d. ks not learned yet: it may be off the same way every time, so
// the error adds up linearly (KS_REL_LOW per mm). Learned: what is left is random from move to move and adds up as a root sum
// of squares, with the measured spread if the confidence is good, else KS_REL_LOW.
static float sigGrow(int d, float sig, float distMm) {
  if (ksN[d] < KS_N_APPLY) return sig + KS_REL_LOW * distMm;
  const float rel = (ksConf[d] >= ODO_CONF_MIN) ? fmaxf(sqrtf(ksVar[d]), 0.01f) : KS_REL_LOW;
  const float dd = rel * distMm;
  return sqrtf(sig * sig + dd * dd);
}
static uint8_t mzRuns = 0;                          // runs to the wall since the last normal ToF move
// learned ks in flash: saved when a solve run ends (robot standing still: writing flash briefly halts core 1), loaded at boot
struct KsStore { uint32_t magic; float est[4], var[4]; uint16_t n[4]; float cpr, radius; };
struct KsStoreAxis { uint32_t magic; float est[2], var[2]; uint16_t n[2]; float cpr, radius; };   // older files: [0] E/W, [1] N/S
static const uint32_t KS_MAGIC = 0x4B530003, KS_MAGIC_AXIS = 0x4B530002;
static uint16_t ksNSaved[4] = { 0, 0, 0, 0 };
static void ksSave() {
  bool same = true;
  for (int i = 0; i < 4; i++) if (ksN[i] != ksNSaved[i]) same = false;
  if (same) return;                                 // nothing new learned
  KsStore k;
  k.magic = KS_MAGIC; k.cpr = COUNTS_PER_REV; k.radius = WHEEL_RADIUS_M;
  for (int i = 0; i < 4; i++) { k.est[i] = ksEst[i]; k.var[i] = ksVar[i]; k.n[i] = ksN[i]; ksNSaved[i] = ksN[i]; }
  EEPROM.put(0, k);
  eeCommit();
  Serial.println("KS saved");
}
static void ksLoadOne(int d, float est, float var, uint16_t n) {
  if (!(est > 0.3f && est < 1.6f) || !(var >= 0.0f && var < 0.1f)) return;
  ksEst[d] = est; ksVar[d] = var;
  ksN[d] = (n > KS_N_FULL) ? KS_N_FULL : n;          // new runs can still move it
  ksNSaved[d] = ksN[d];
  ksConf[d] = ksConfOf(d);
}
static void ksLoad() {
  uint32_t magic = 0;
  EEPROM.get(0, magic);
  if (magic == KS_MAGIC) {
    KsStore k;
    EEPROM.get(0, k);
    if (k.cpr != COUNTS_PER_REV || k.radius != WHEEL_RADIUS_M) { Serial.println("KS: saved values are for another CPR / wheel radius, ignored"); return; }
    for (int d = 0; d < 4; d++) ksLoadOne(d, k.est[d], k.var[d], k.n[d]);
  } else if (magic == KS_MAGIC_AXIS) {              // saved by the older per-axis code: start each direction from its axis value,
    KsStoreAxis k;                                  // with few measurements so the per-direction ones take over quickly
    EEPROM.get(0, k);
    if (k.cpr != COUNTS_PER_REV || k.radius != WHEEL_RADIUS_M) { Serial.println("KS: saved values are for another CPR / wheel radius, ignored"); return; }
    for (int d = 0; d < 4; d++) {
      const int a = (d == D_N || d == D_S) ? 1 : 0;
      ksLoadOne(d, k.est[a], k.var[a], (k.n[a] > KS_N_APPLY) ? KS_N_APPLY : k.n[a]);
      ksNSaved[d] = 0xFFFF;                         // re-save in the new layout
    }
    Serial.println("KS: older per-axis values loaded into all 4 directions");
  } else { Serial.println("KS: nothing saved yet"); return; }
  for (int d = 0; d < 4; d++) ksApply(d);
  Serial.printf("KS loaded: N %.3f (conf %.2f)  E %.3f (conf %.2f)  S %.3f (conf %.2f)  W %.3f (conf %.2f)\n",
                (float)K_SLIP[0], ksConf[0], (float)K_SLIP[1], ksConf[1], (float)K_SLIP[2], ksConf[2], (float)K_SLIP[3], ksConf[3]);
}

// position uncertainty along the move axis after a successful move
static void sigAfterMove() {
  const int ax = axisOf(mv.dir), d = mv.dir;
  if (mv.bridged > 0.0f) mzSig[ax] = sigGrow(d, mzSig[ax], mv.bridged);   // part of it on the wheels
  if (!isnan(mv.eSettle)) mzSig[ax] = SIG_TOF_MM;                 // the final window measured the offset on this axis
  else if (mv.mode == MODE_TOF || mv.snapped) mzSig[ax] += 2.0f;  // ToF-tracked, end not checked
  else if (mv.edgeFix) mzSig[ax] = sigGrow(d, EDGE_SIG_MM, fabsf(odoAxisMm(mv.dir) - mv.edgeOdo)) + 2.0f;   // wheels, fixed on a side edge
  else mzSig[ax] = sigGrow(d, mzSig[ax], fabsf(odoAxisMm(mv.dir) - mv.pos0)) + 2.0f;   // whole move on odometry
  if (mv.mode == MODE_TOF) mzRuns = 0;
}
// how many cells (<= n) may be driven on odometry: the predicted uncertainty must stay below sigMax. 0 = none
// wheels usable in this direction: a ToF-measured move has checked K_SLIP[d], or it runs on the pooled axis value (a K_SLIP far
// off would put the robot cells away)
static bool odoUsable(int d) { return !KS_LEARN || ksN[d] >= 1 || ksN[d] + ksN[ksOpp(d)] >= KS_N_APPLY; }
static uint8_t odoCells(uint8_t dir, uint8_t n, float sigMax) {
  const int ax = axisOf(dir);
  if (!odoUsable(dir)) return 0;
  for (; n >= 1; n--) if (sigGrow(dir, mzSig[ax], n * CELL_P_MM) <= sigMax) return n;
  return 0;
}

static void logHeader() {
  Serial.println("MOVEHDR,sx,sy,dir,n,gate,free,A0,B0,kA,kB,e0,T,s,F,B,L,R,err,corr,ms,result,nDone,x,y");
}
static const char *mzLastResult = "";              // result of the last move request (for the solver)
static uint32_t     mzResultSeq = 0;
static void logMove(const char *result, bool finalWin, uint8_t nDone) {
  mzLastResult = result;
  mzResultSeq++;
  Serial.printf("MOVE,%d,%d,%c,%u,%s,%d,%.1f,%.1f,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%lu,%s,%u,%d,%d\n",
                (int)mv.sx, (int)mv.sy, DIR_CH[mv.dir], (unsigned)mv.nReq, mv.gate, mv.gateFree,
                mv.A0, mv.B0, mv.kA, mv.kB, mv.e0, mv.T, mv.sFinal,
                finalWin ? wnAvg[0] : NAN, finalWin ? wnAvg[1] : NAN, finalWin ? wnAvg[2] : NAN, finalWin ? wnAvg[3] : NAN,
                mv.eSettle, (unsigned)mv.nCorr, (unsigned long)(millis() - mv.tReq), result, (unsigned)nDone, (int)mzX, (int)mzY);
}
static void warnInvalid() {
  for (uint8_t i = 0; i < 4; i++)
    if (!wnOk[i]) Serial.printf("WARN sensor %c invalid (%u good samples) -> blocked for moves, map edge not written\n", SENSOR_CH[i], (unsigned)wnCnt[i]);
}

// write the edges of cell (x,y) from the current (standstill) window; skipDir = edge known open (came from there), -1 = none.
// An invalid sensor writes nothing (that edge stays as it was / unknown); it only counts as blocked for the gate.
static void mapStandstill(int x, int y, int skipDir) {
  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t d = SENSOR_DIR[i];
    if ((int)d == skipDir || !wnOk[i]) continue;
    setEdge(x, y, d, winWall(i));
  }
  if (inGrid(x, y)) maze[y][x] |= W_VISITED;
}

// what each ToF sees along its line from cell (x,y), beyond the cell's own edges (those are written by mapStandstill):
// open edges up to the first wall, and that wall, up to RAY_K_MAX cells away. Steady readings only; 8190 / far = open
// up to RAY_K_MAX. Only fills edges not known yet (a closer look always wins; driven-through edges stay open).
static void mapRays(int x, int y) {
  for (uint8_t i = 0; i < 4; i++) {
    if (!wnOk[i]) continue;
    const uint8_t d = SENSOR_DIR[i];
    const bool steady = wnAvg[i] < TRUST_MAX_MM;    // a real reading within the trusted range
    const int free = steady ? winK(i) : winFree(i); // cells free before the wall (far / scattered: capped, no wall)
    int cx = x + DIR_DX[d], cy = y + DIR_DY[d];
    for (int j = 1; j <= RAY_K_MAX && inGrid(cx, cy); j++) {
      if (j < free) { if (!edgeKnown(cx, cy, d)) setEdge(cx, cy, d, false); }
      else { if (steady && j == free && !edgeKnown(cx, cy, d)) setEdge(cx, cy, d, true); break; }
      cx += DIR_DX[d]; cy += DIR_DY[d];
    }
  }
}

// ---- saved map (flash): written after every run once the robot has stood still SAVE_STILL_MS, loaded at the map choice ----
struct MapStore {
  uint32_t magic, sum;
  uint8_t  w, h, sx, sy, cells, ex, ey;              // grid size + start cell (must match), cells visited, cell the run ended in
  uint8_t  walls[MAZE_D][MAZE_D], open[MAZE_D][MAZE_D], seen[MAZE_D][MAZE_D];   // maze[][], mzOpen[][], mzSeen[][]
};
static const uint32_t MAP_MAGIC     = 0x4D415033;   // "MAP3"
static const int      MAP_ADDR      = 256;          // after the ks store (0) and the pitch store (128)
static const int      EE_SIZE       = 1024;         // EEPROM.begin(EE_SIZE)
static_assert(MAP_ADDR + (int)sizeof(MapStore) <= EE_SIZE, "map store does not fit: raise EE_SIZE (max 4096)");
static const uint32_t SAVE_STILL_MS = 1000;         // after a run: standing still this long before the flash write
static MapStore mapBuf;
static bool     mapSavePending = false;             // a run ended: ks, pitch and the map are saved once the robot stands still
static bool     mzFromSaved = false;                // the map in memory came from the saved one: plan on known-open edges first
static uint32_t mapSum() {                          // FNV-1a over the three tables
  uint32_t h = 2166136261u;
  const uint8_t *p = &mapBuf.walls[0][0];
  for (size_t i = 0; i < 3u * MAZE_D * MAZE_D; i++) { h ^= p[i]; h *= 16777619u; }
  return h ^ (uint32_t)mapBuf.w ^ ((uint32_t)mapBuf.h << 8) ^ ((uint32_t)mapBuf.sx << 16) ^ ((uint32_t)mapBuf.sy << 24);
}
static bool mapRead() {                             // flash -> mapBuf; true = a valid map of this maze (either orientation)
  EEPROM.get(MAP_ADDR, mapBuf);
  const bool asCode = (mapBuf.w == MAZE_W && mapBuf.h == MAZE_H), swapped = (mapBuf.w == MAZE_H && mapBuf.h == MAZE_W);
  return mapBuf.magic == MAP_MAGIC && (asCode || swapped) && mapBuf.sum == mapSum();
}
static bool mapFits() {                             // mapBuf is for the orientation chosen now (grid and start cell)
  return mapBuf.w == (uint8_t)gW && mapBuf.h == (uint8_t)gH && mapBuf.sx == (uint8_t)START_X && mapBuf.sy == (uint8_t)START_Y;
}
static void mapSave() {
  mapBuf.magic = MAP_MAGIC; mapBuf.w = (uint8_t)gW; mapBuf.h = (uint8_t)gH; mapBuf.sx = (uint8_t)START_X; mapBuf.sy = (uint8_t)START_Y;
  mapBuf.ex = (uint8_t)mzX; mapBuf.ey = (uint8_t)mzY;
  memcpy(mapBuf.walls, maze, sizeof(maze)); memcpy(mapBuf.open, mzOpen, sizeof(mzOpen)); memcpy(mapBuf.seen, mzSeen, sizeof(mzSeen));
  unsigned v = 0;
  for (int y = 0; y < gH; y++) for (int x = 0; x < gW; x++) if (maze[y][x] & W_VISITED) v++;
  mapBuf.cells = (uint8_t)((v > 255) ? 255 : v);
  mapBuf.sum = mapSum();
  EEPROM.put(MAP_ADDR, mapBuf);
  eeCommit();
  Serial.printf("MAP saved: %u cells visited\n", v);
}
static bool mapLoad() {                             // true = a saved map for this orientation / start cell was loaded
  if (!mapRead() || !mapFits()) return false;
  memcpy(maze, mapBuf.walls, sizeof(maze)); memcpy(mzOpen, mapBuf.open, sizeof(mzOpen)); memcpy(mzSeen, mapBuf.seen, sizeof(mzSeen));
  return true;
}
static void mapErase() {                            // only if something is saved (no needless flash write)
  uint32_t m = 0;
  EEPROM.get(MAP_ADDR, m);
  if (m != MAP_MAGIC) return;
  m = 0;
  EEPROM.put(MAP_ADDR, m);
  eeCommit();
  Serial.println("MAP: saved map removed");
}
static void storeAll() {                            // robot standing still: ks, pitch, map -> one flash write
  mapSavePending = false;
  eeBatch = true; eeDirty = false;
  ksSave(); pitchSave(false); mapSave();
  eeBatch = false;
  if (eeDirty) EEPROM.commit();
}

// new start: position = start cell, record the start cell walls (robot must be still). keepMap = the map in memory is used
// (the saved one, loaded at the map choice), else it is cleared
static void mazeReset(bool keepMap) {
  if (mapSavePending) storeAll();                   // the last run's map first (robot is standing still here)
  mzFromSaved = keepMap;
  if (!keepMap) {
    memset(maze, 0, sizeof(maze));
    memset(mzOpen, 0, sizeof(mzOpen));
    memset(mzSeen, 0, sizeof(mzSeen));
  }
  mzX = START_X; mzY = START_Y;
  mzSig[0] = mzSig[1] = SIG_TOF_MM;
  mzRuns = 0;
  wfOn = false;                                     // new start: flood fill again
  clkRun = false; g_hurry = 0; mzCells = 0;         // new start: the run clock starts again at the next solve
  mzWinReq = 0;
  mzT = millis();
  mzState = M_START_WAIT;
}
static bool mazeIdle() { return mzState == M_IDLE; }

// request a move of n cells in direction dir (D_N..D_W). Ignored unless idle.
static void mazeRequest(uint8_t dir, uint8_t n, const char *src) {
  if (mzState == M_OFF) return;
  if (g_limp) { Serial.printf("MOVE %c%u from %s ignored (limp: BOOTSEL / \"limp 0\" first)\n", DIR_CH[dir & 3], (unsigned)n, src); return; }
  if (mzState != M_IDLE) { Serial.printf("MOVE %c%u from %s ignored (busy)\n", DIR_CH[dir & 3], (unsigned)n, src); return; }
  if (n < 1) n = 1;
  if (n > FREE_MAX) n = FREE_MAX;
  pitchApply();                                     // between moves only
  memset(&mv, 0, sizeof(mv));
  mv.dir = dir & 3; mv.nReq = n; mv.nTgt = n;
  mv.sx = mzX; mv.sy = mzY;
  mv.src = src;
  mv.tReq = millis();
  mv.gate = "-"; mv.gateFree = -1; mv.kA = -1; mv.kB = -1; mv.e0src = '-'; mv.fixForce = -1;
  mv.A0 = mv.B0 = mv.e0 = mv.T = mv.sFinal = mv.eSettle = mv.eMain = NAN;
  mv.precKA = -1;
  mzState = M_SENSE_WAIT;
}

static const char *cwAbortWhy = NULL;               // continuous wall following stopped by an abort (limp / stop / manual)
static void cwHalt();
static void mvAbort(const char *why, bool stopMotors) {   // move failed: position and map unchanged
  g_tofPrecReq = 0; lookOnly = false;               // a long look in progress: sensors back to the fast settings
  if (mzState >= M_CW_SETTLE) {                     // continuous wall following: just stop (no move to log)
    cwHalt();
    cwAbortWhy = why;
    Serial.printf("WALL FOLLOW stopped: %s\n", why);
    return;
  }
  if (stopMotors) { mvSetSpeed(0.0f); mv.vCmd = 0.0f; }
  const bool moved = (mzState == M_DRIVE || mzState == M_SETTLE_WAIT || mzState == M_SETTLE_WIN) && fabsf(mv.s) > 0.3f * CELL_P_MM;
  if (mzState == M_DRIVE && !mv.corr) mv.sFinal = mv.s;
  logMove(why, false, 0);
  if (moved) Serial.printf("WARN aborted after moving ~%.0f mm: the map position may now be wrong ('reset' / BOOTSEL to restart)\n", mv.s);
  mzState = M_IDLE;
}
static void mazeStop() {                            // serial "stop"
  if (mzState >= M_SENSE_WAIT) mvAbort("ABORT_USER", true);
  else if (mzState == M_START_WAIT || mzState == M_START_WIN || mzState == M_CAL_WIN) mzState = M_IDLE;
}

// the move has a ToF reference below lim for its whole length: the ahead one (only gets closer) or the behind one at the
// end (B0 + n*P). steadyOnly: that sensor's gate window must be steady (at most 2 samples off, none 8190)
// Far tier: the ahead one is fine if steady now (it only gets closer); the behind one must end within the range where this
// sensor has already read steadily (tofSteadyMax): a sensor that turns to junk past ~700 mm never gets the far tier.
static bool gateRef(uint8_t a, uint8_t b, float lim, bool steadyOnly) {
  const bool okA = wnOk[a] && wnAvg[a] < lim && (!steadyOnly || winSteady(a));
  const float bEnd = wnAvg[b] + mv.nReq * CELL_P_MM;
  const bool okB = wnOk[b] && bEnd < lim && (!steadyOnly || (winSteady(b) && bEnd <= tofSteadyMax[b] + 15.0f));
  return okA || okB;
}

// handover move: the behind wall is in range (steady) at the start and carries the first part; the ahead wall (beyond
// TRUST_MAX_MM now) is picked up on the way and carries the rest. Only readings below TRUST_MAX_MM drive the progress.
// OK if (a) the ahead wall is known to come into range before the behind one leaves it and to be in range at the end
// (where it is: the map, else a steady reading beyond 700 mm, used only for this check), or (b) the wheels are trusted
// (ks conf >= ODO_CONF_MIN) and the part the behind wall cannot cover is at most BRIDGE_MAX_MM (wheels until the ahead
// wall comes into range).
static int fixMapCells(int x, int y, uint8_t d);
static bool gateHandover(uint8_t a, uint8_t b) {
  const float lim = TRUST_MAX_MM - HO_MARGIN_MM;
  if (!(wnOk[b] && winSteady(b) && wnAvg[b] < lim)) return false;
  float e0 = 0.0f;
  const char src = offSrc;
  winOffset(mv.dir, &e0);
  offSrc = src;
  const float T = mv.nReq * CELL_P_MM - e0;
  const float sOut = lim - wnAvg[b];                // the behind wall goes out of range at this progress
  const int m = fixMapCells(mv.sx, mv.sy, mv.dir);  // cells to the first wall the map knows that way (-1 = unknown edge first)
  if (m >= 0 && m < (int)mv.nReq) return false;     // the map has a wall before the destination
  float aStart = -1.0f;                             // ahead reading expected now (-1 = not known)
  if (m >= 0) aStart = C_MM[a] + m * CELL_P_MM - e0;
  else if (winSteady(a) && wnAvg[a] < TRUST_FAR_MM) aStart = wnAvg[a];
  if (aStart > 0.0f && aStart - T <= lim && sOut - (aStart - lim) >= HO_OVERLAP_MM) return true;   // (a)
  return ksConf[mv.dir] >= ODO_CONF_MIN && T - sOut <= BRIDGE_MAX_MM - 20.0f;               // (b)
}

// start a drive with the current window as baseline. T = target progress (mm, + = forward along mv.dir)
static void startDrive(bool corr, float T, uint32_t timeoutMs, float vmax) {
  const uint8_t a = DIR_AHEAD[mv.dir], b = DIR_BEHIND[mv.dir];
  const uint32_t now = millis();
  mv.corr = corr;
  mv.dA0 = wnAvg[a]; mv.dB0 = wnAvg[b];
  if (!(mv.trust > 0.0f)) mv.trust = TRUST_MAX_MM;
  mv.useA = wnOk[a] && wnAvg[a] < mv.trust;
  mv.useB = wnOk[b] && wnAvg[b] < mv.trust;
  mv.Anow = mv.dA0; mv.Bnow = mv.dB0;
  if (!corr) mv.T = T;                              // mv.T = main target (logged), mv.tgt = target of this drive
  mv.tgt = T;
  mv.s = 0.0f; mv.sv = 0.0f; mv.used = 0; mv.zSum = 0.0f; mv.zN = 0;
  mv.tS = mv.tA = mv.tB = mv.tDrive = mv.tTick = mv.tDbg = now;
  mv.timeoutMs = timeoutMs; mv.vmax = vmax; mv.vCmd = 0.0f;
  mv.inBand = false; mv.outCnt = 0; mv.closeA = 0; mv.closeB = 0; mv.badA = 0; mv.badB = 0; mv.sickA = mv.sickB = false;
  mv.aHist[0] = mv.aHist[1] = mv.dA0; mv.aHistN = (mv.dA0 >= 0.0f) ? 2 : 0;   // start the medians at the standstill values
  mv.bHist[0] = mv.bHist[1] = mv.dB0; mv.bHistN = (mv.dB0 >= 0.0f) ? 2 : 0;
  for (uint8_t i = 0; i < 4; i++) mv.seq[i] = g_lidarSeqI[i];
  if (!corr) { memset(mv.sideTot, 0, sizeof(mv.sideTot)); memset(mv.sideHit, 0, sizeof(mv.sideHit)); }
  mv.odo0 = odoAxisMm(mv.dir);
  if (!corr) mv.pos0 = mv.odo0;
  mv.dHistN = 0; mv.acqN = 0; mv.bridge = false;
  if (!corr && mv.mode != MODE_TOF) mv.useA = mv.useB = false;   // ODO / RUN: no ToF reference until a wall is seen
  mzState = M_DRIVE;
}

static float med3(const float *v, uint8_t n) {
  if (n == 1) return v[0];
  if (n == 2) return 0.5f * (v[0] + v[1]);
  return fmaxf(fminf(v[0], v[1]), fminf(fmaxf(v[0], v[1]), v[2]));
}

// progress of the current drive from the ahead / behind ToFs (on every new ahead / behind sample):
//   sA = A0 - A_now, sB = B_now - B0, fused with weights 1 / (1 + (reading / 300)^2).
// The fused value is filtered in mvFilter() (alpha-beta, every MV_TICK_MS): smooths the ToF noise without lag and
// uses only the ToF progress itself (no wheel odometry).
static void mvMeasure(uint32_t now) {
  bool okA = mv.useA && !mv.sickA && mv.Anow >= 0.0f && mv.Anow < mv.trust && (uint32_t)(now - mv.tA) < SAMPLE_STALE_MS;
  bool okB = mv.useB && !mv.sickB && mv.Bnow >= 0.0f && mv.Bnow < mv.trust && (uint32_t)(now - mv.tB) < SAMPLE_STALE_MS;
  const float sPred = mv.s + mv.sv * (float)(uint32_t)(now - mv.tTick);   // filter estimate, extrapolated to now
  const float sA = mv.dA0 - mv.Anow, sB = mv.Bnow - mv.dB0;
  if (okA && okB && fabsf((mv.Anow + mv.Bnow) - (mv.dA0 + mv.dB0)) > SUM_DRIFT_MM) {
    // the two disagree: drop the one further from the estimate (can't tell -> drop the farther one)
    const float dA = fabsf(sA - sPred), dB = fabsf(sB - sPred);
    if (fabsf(dA - dB) < 5.0f) { if (mv.Anow > mv.Bnow) okA = false; else okB = false; }
    else if (dA > dB) okA = false;
    else okB = false;
  }
  const float lim = JUMP_BASE_MM + 1.5f * mv.vmax * (float)(uint32_t)(now - mv.tS);   // m/s == mm/ms
  if (okA && fabsf(sA - sPred) > lim) okA = false;
  if (okB && fabsf(sB - sPred) > lim) okB = false;
  if (!okA && !okB) return;                         // nothing usable -> the MV_NOSENS_MS timer keeps running
  const float wA = okA ? 1.0f / (1.0f + (mv.Anow / FUSE_R0_MM) * (mv.Anow / FUSE_R0_MM)) : 0.0f;
  const float wB = okB ? 1.0f / (1.0f + (mv.Bnow / FUSE_R0_MM) * (mv.Bnow / FUSE_R0_MM)) : 0.0f;
  mv.zSum += (wA * sA + wB * sB) / (wA + wB);
  mv.zN++;
  if (mv.bridge) {
    mv.bridge = false; mv.bridged += fabsf(odoAxisMm(mv.dir) - mv.brOdo0);
    if (g_mzDbg) Serial.println("DRV ToF back, bridge over");
  }
  mv.tS = now;
  mv.used = (okA ? 1 : 0) | (okB ? 2 : 0);
}

// alpha-beta step (every MV_TICK_MS) + stop band: enter within MV_TOL_MM (speed -> 0), leave only beyond
// MV_TOL_EXIT_MM (2 updates in a row)
static void mvFilter(uint32_t now, float dtMs) {
  mv.s += mv.sv * dtMs;
  if (mv.zN == 0) return;
  const float r = mv.zSum / mv.zN - mv.s;
  mv.zSum = 0.0f; mv.zN = 0;
  mv.s += AB_ALPHA * r;
  mv.sv += AB_BETA * r / dtMs;
  const float svMax = 1.5f * mv.vmax;
  mv.sv = constrain(mv.sv, -svMax, svMax);
  const float err = fabsf(mv.tgt - mv.s);
  if (!mv.inBand) {
    if (err <= MV_TOL_MM) { mv.inBand = true; mv.tBand = now; mv.outCnt = 0; }
  } else if (err > MV_TOL_EXIT_MM) {
    if (++mv.outCnt >= 2) mv.inBand = false;
  } else {
    mv.outCnt = 0;
  }
}

// multi-cell runs: no stop at intermediate centres. Re-gate on the live ahead reading (median of the last 3 samples)
// on every new ahead sample: the wall it sees is at cell boundary j = round((A - C_ahead + p) / P), p = position from
// the start-cell centre. A wall before the planned end -> the target becomes the cell in front of it. Checking on every
// sample (not only at each centre crossing) leaves a whole cell to brake. Never re-targets the start cell (obstacles
// that close are handled by the CLOSE_MM abort).
static bool histHasFar(const float *h, uint8_t n) {  // an 8190 among the last samples = that sensor sees nothing: clear
  for (uint8_t k = 0; k < n; k++) if (h[k] >= TOF_FAR_MM) return true;
  return false;
}

static void mvRegate() {
  if (mv.corr || mv.aHistN < 3 || histHasFar(mv.aHist, mv.aHistN)) return;
  if (mv.fix && mv.mode != MODE_TOF && !mv.snapped) return;   // re-fix on the wheels: cell count unknown until the snap
  const uint8_t a = DIR_AHEAD[mv.dir];
  const float am = med3(mv.aHist, mv.aHistN);
  if (am > C_MM[a] + 2.0f * CELL_P_MM) return;      // only walls up to 2 cells ahead (reliable ToF range) can re-target
  const float p = mv.s + mv.e0;
  const int j = (int)lroundf((am - C_MM[a] + p) / CELL_P_MM);
  if (j == (int)mv.nTgt && !mv.wallAtDest) {        // wall at the far side of the destination (gate could not see it)
    mv.wallAtDest = true;
    if (g_mzDbg) Serial.printf("DRV wall seen at the destination (ahead %.0f)\n", am);
  }
  if (j >= 1 && j < (int)mv.nTgt) {
    mv.nTgt = (uint8_t)j;
    mv.tgt = mv.T = mv.nTgt * CELL_P_MM - mv.e0;
    mv.wallAtDest = true;
    mv.inBand = false;
    if (g_mzDbg) Serial.printf("DRV re-gate: ahead %.0f at p=%.0f -> stop after %u cell(s)\n", am, p, (unsigned)mv.nTgt);
  }
}

// stop request during a multi-cell run: end at the first cell centre the speed law can still stop at smoothly
// (remaining distance >= vCmd / Kp), so the robot stops on a cell and its position stays known
static void mvShorten() {
  if (mzState != M_DRIVE || mv.corr || mv.fix || mv.nTgt <= 1) return;   // a re-fix drive always goes on to its wall
  const float p = mv.s + mv.e0;                     // mm from the start cell centre
  const float v = fabsf(mv.vCmd);
  const float need = fmaxf(v * 1000.0f / MV_KP, v * v * 500.0f / mvDec()) + v * MV_LAG_MS + 10.0f;   // mm to stop smoothly
  int j = (int)ceilf((p + need) / CELL_P_MM);
  if (j < 1) j = 1;
  if (j >= (int)mv.nTgt) return;
  mv.nTgt = (uint8_t)j;
  mv.tgt = mv.T = mv.nTgt * CELL_P_MM - mv.e0;
  mv.inBand = false;
  Serial.printf("MOVE shortened to %u cell(s) (stop request)\n", (unsigned)mv.nTgt);
}

// side walls of the intermediate cells: +-SIDE_WIN_MM window around each cell-centre crossing,
// shifted for the side-sensor lead (N: -20 mm, S: +20 mm, E/W: 0)
static void mvSide(uint8_t i, float mm) {
  if (mv.corr || mm < 0.0f) return;
  const uint8_t sd = (i == DIR_SIDE1[mv.dir]) ? 0 : 1;
  const float p = mv.s + mv.e0;
  for (uint8_t c = 1; c < mv.nReq && c <= 3; c++) {
    if (fabsf(p - (c * CELL_P_MM + DIR_SIDE_SHIFT[mv.dir])) > SIDE_WIN_MM) continue;
    if (mv.sideTot[c - 1][sd] >= 60000) continue;
    mv.sideTot[c - 1][sd]++;
    if (mm < C_MM[i] + 0.5f * CELL_P_MM) mv.sideHit[c - 1][sd]++;
  }
}

// ---- side openings as position marks ----
// A side sensor going from wall to opening (or back) while driving is at a cell boundary: a side wall ends at the far face of
// the post on the boundary (half a wall thickness past it, P - 220 mm = the wall thickness). The side sensors sit SIDE_LEAD_MM
// ahead (N) of the robot centre. Each edge gives the position along the move modulo one cell: used at once while the progress
// comes from the wheels (ODO / RUN / bridge), and to check the cell count of a SUSPECT move against the map.
static float edgeLead(uint8_t dir) { return (dir == D_N) ? SIDE_LEAD_MM : (dir == D_S) ? -SIDE_LEAD_MM : 0.0f; }
// The sensor's cone sees a wall a little before / after its end: the edge sits a bit further out than the post face. That
// extra is learned on ToF moves (position known to a few mm): edgeBias = mean of what the edges there say it is.
static bool edgeSrcTof = false;                     // last position came from a raw ToF sample (near wall): good to learn from
static float    edgeBiasSum = 0.0f;
static uint16_t edgeBiasN = 0;
static const uint8_t EDGE_BIAS_MIN_N = 6;           // edges on ToF moves before the learned extra is used
static float edgeBias() { return EDGE_BIAS_MM + ((edgeBiasN >= EDGE_BIAS_MIN_N) ? constrain(edgeBiasSum / edgeBiasN, -35.0f, 35.0f) : 0.0f); }
static float edgeHalf() { return constrain(0.5f * (CELL_P_MM - 220.0f), 0.0f, 20.0f) + edgeBias(); }
static void edgeSeen(uint8_t sd, bool w2o, float pe, bool fine) {
  const float off = w2o ? edgeHalf() : -edgeHalf();      // edge = boundary + off (along the move)
  const float sp = pe + edgeLead(mv.dir);                // sensor position at the edge (mm from the start cell centre)
  const float jf = roundf((sp - off) / CELL_P_MM - 0.5f); // boundary between cells j and j+1 (counted from the start)
  const float d = (jf + 0.5f) * CELL_P_MM + off - sp;    // true minus believed position
  if (mv.nEdge < EDGE_MAX_N) { EdgeObs &o = mv.edges[mv.nEdge++]; o.sd = sd; o.w2o = w2o; o.j = (int8_t)jf; o.d = d; o.fine = fine; }
  if (edgeSrcTof && fine && fabsf(d) < 40.0f) {
    const float b = edgeBias() + (w2o ? -d : d);         // the extra this edge says (position from the ToF = right)
    if (edgeBiasN < 1000) { edgeBiasSum += b; edgeBiasN++; }
    else edgeBiasSum += b - edgeBiasSum / edgeBiasN;     // running mean once plenty
  }
  const bool wheels = (mv.mode != MODE_TOF && !mv.snapped) || mv.bridge;   // progress from the wheels right now
  const bool use = wheels && fine && fabsf(d) <= EDGE_MAX_CORR * CELL_P_MM;
  if (use) {
    if (mv.bridge) mv.brS0 += d; else mv.odoCorr += d;
    mv.s += d;
    mv.edgeFix++; mv.edgeOdo = odoAxisMm(mv.dir);
  }
  if (use || g_mzDbg)
    Serial.printf("EDGE %c %s at boundary %d: position %+.0f mm%s\n", SENSOR_CH[sd ? DIR_SIDE2[mv.dir] : DIR_SIDE1[mv.dir]],
                  w2o ? "wall->opening" : "opening->wall", (int)jf, d, use ? " (wheel progress corrected)" : fine ? "" : " (coarse)");
}
// robot position (mm from the start cell centre) when the side sample in hand was taken. Not the drive filter (it lags
// 10-25 mm while speeding up): wheels -> the odometry now minus the sensor lag; ToF drive -> the newest ahead (or behind)
// sample moved on to now (both sensors lag the same)
static float edgePos(uint32_t now) {
  const float e0 = isnan(mv.e0) ? 0.0f : mv.e0, lagV = mv.sv * TOF_LAG_MS;
  edgeSrcTof = false;
  if (mv.bridge) return e0 + mv.brS0 + (odoAxisMm(mv.dir) - mv.brOdo0) - lagV;
  if (mv.mode != MODE_TOF && !mv.snapped) return e0 + (odoAxisMm(mv.dir) - mv.odo0 + mv.odoCorr) - lagV;
  if (mv.useA && !mv.sickA && mv.Anow >= 0.0f && mv.Anow < TRUST_MAX_MM && (uint32_t)(now - mv.tA) < SAMPLE_STALE_MS) {
    edgeSrcTof = true; return e0 + (mv.dA0 - mv.Anow) + mv.sv * (float)(uint32_t)(now - mv.tA); }
  if (mv.useB && !mv.sickB && mv.Bnow >= 0.0f && mv.Bnow < TRUST_MAX_MM && (uint32_t)(now - mv.tB) < SAMPLE_STALE_MS) {
    edgeSrcTof = true; return e0 + (mv.Bnow - mv.dB0) + mv.sv * (float)(uint32_t)(now - mv.tB); }
  return e0 + mv.s + mv.sv * ((float)(uint32_t)(now - mv.tTick) - TOF_LAG_MS);
}
// every side sample of a main drive: wall below C + P/2, opening above C + P/2 + EDGE_OPEN_MARGIN (or far); a change that
// holds for 2 samples is an edge, placed between the last sample before it and the first after it
static void mvEdge(uint8_t i, float mm, uint32_t now) {
  if (!EDGE_EN || mv.corr || mm < 0.0f) return;
  const uint8_t sd = (i == DIR_SIDE1[mv.dir]) ? 0 : 1;
  const float th = C_MM[i] + 0.5f * CELL_P_MM;
  uint8_t cls;
  if (mm >= TOF_FAR_MM || mm > th + EDGE_OPEN_MARGIN) cls = 2;
  else if (mm < th) cls = 1;
  else return;
  const float p = edgePos(now);
  if (mv.edgeCls[sd] == 0 || cls == mv.edgeCls[sd]) { mv.edgeCls[sd] = cls; mv.edgeCnt[sd] = 0; mv.edgeP0[sd] = p; return; }
  if (mv.edgeCnt[sd] == 0) mv.edgeP1[sd] = p;
  if (++mv.edgeCnt[sd] < 2) return;
  edgeSeen(sd, cls == 2, 0.5f * (mv.edgeP0[sd] + mv.edgeP1[sd]), fabsf(mv.edgeP1[sd] - mv.edgeP0[sd]) <= EDGE_GAP_MM);
  mv.edgeCls[sd] = cls; mv.edgeCnt[sd] = 0; mv.edgeP0[sd] = p;
}

static void mvEndDrive(uint32_t now) {              // drive finished (or correction ended): stop, then settle + verify
  if (mv.bridge) { mv.bridge = false; mv.bridged += fabsf(odoAxisMm(mv.dir) - mv.brOdo0); }
  mvSetSpeed(0.0f);
  mv.vCmd = 0.0f;
  // nearest wall along the move axis far away -> twice the samples in the verify window (ToF noise grows with range)
  float nearMm = TOF_FAR_MM;
  if (mv.Anow >= 0.0f) nearMm = fminf(nearMm, mv.Anow);
  if (mv.Bnow >= 0.0f) nearMm = fminf(nearMm, mv.Bnow);
  mv.settleN = (nearMm > SETTLE_FAR_MM) ? WIN_N_FAR : WIN_N;
  if (!mv.corr) mv.sFinal = mv.s;
  mzT = now;
  mzState = M_SETTLE_WAIT;
}

// a reference sensor returning out-of-range / invalid / scattered samples (3 of its last 5) is unreliable right now
// (VL53L0X near its range limit, or the cone catching side walls): paused until at most 1 of its last 5 is bad
static void mvHealth(uint8_t *bits, bool *sick, bool bad, char which) {
  *bits = (uint8_t)((*bits << 1) | (bad ? 1 : 0));
  const uint8_t b5 = *bits & 0x1F;
  const uint8_t nBad = (uint8_t)((b5 & 1) + ((b5 >> 1) & 1) + ((b5 >> 2) & 1) + ((b5 >> 3) & 1) + ((b5 >> 4) & 1));
  if (!*sick && nBad >= 3)     { *sick = true;  if (g_mzDbg) Serial.printf("DRV sensor %c scattering -> paused\n", which); }
  else if (*sick && nBad <= 1) { *sick = false; if (g_mzDbg) Serial.printf("DRV sensor %c clean again\n", which); }
}

// push a valid sample into a 3-deep history, return the median (single scattered samples never reach the progress)
static float histMed(float *h, uint8_t *n, float x) {
  if (*n < 3) h[(*n)++] = x;
  else { h[0] = h[1]; h[1] = h[2]; h[2] = x; }
  return med3(h, *n);
}

// speed for the remaining distance err (mm) while moving at sv (mm/ms = m/s, measured). Looks MV_LAG_MS ahead (sensing +
// motor delay), then takes the lowest of: top speed, the braking curve sqrt(2 * MV_DEC * d), the P law (final approach).
// Creep below that, also when the look-ahead says it gets there anyway (the wheel controllers brake down to creep, so it
// does not stop short and crawl).
static float mvSpeedFor(float err, float sv) {
  const float creep = (mv.dir == D_E || mv.dir == D_W) ? MV_VCREEP_EW : MV_VCREEP;
  float d = err;
  if (sv * err > 0.0f) d = err - sv * MV_LAG_MS;    // only motion towards the target counts
  if (d * err <= 0.0f) return copysignf(creep, err);
  const float dm = fabsf(d) * 0.001f;               // m
  float v = fminf(mv.vmax, fminf(MV_KP * dm, sqrtf(2.0f * mvDec() * dm)));
  if (v < creep) v = creep;
  return copysignf(v, err);
}

// the ahead wall comes into range mid-move (it was beyond TRUST_MAX_MM at the start, e.g. a handover move): each sample
// implies a baseline A0 = A + s (s = progress so far, from the behind wall or the wheels). SNAP_N samples in a row agreeing
// -> the ahead wall joins the progress measurement (and takes over when the behind one goes out of range).
static void mvAcquireA(uint32_t now, float mm) {
  const float sNow = mv.s + mv.sv * (float)(uint32_t)(now - mv.tTick);
  const float c = mm + sNow;
  if (mv.acqN < SNAP_N) mv.acqHist[mv.acqN++] = c;
  else { for (uint8_t k = 1; k < SNAP_N; k++) mv.acqHist[k - 1] = mv.acqHist[k]; mv.acqHist[SNAP_N - 1] = c; }
  if (mv.acqN < SNAP_N) return;
  float lo = mv.acqHist[0], hi = mv.acqHist[0], sum = 0.0f;
  for (uint8_t k = 0; k < SNAP_N; k++) { lo = fminf(lo, mv.acqHist[k]); hi = fmaxf(hi, mv.acqHist[k]); sum += mv.acqHist[k]; }
  if (hi - lo > 2.0f * SNAP_AGREE_MM) return;
  mv.dA0 = sum / SNAP_N;
  mv.useA = true; mv.sickA = false; mv.badA = 0; mv.tA = now; mv.acqN = 0;
  mv.Anow = mm; mv.aHist[0] = mv.aHist[1] = mv.aHist[2] = mm; mv.aHistN = 3;
  if (g_mzDbg) Serial.printf("DRV ahead wall picked up at %.0f mm (s=%.0f)\n", mm, sNow);
}

// ODO / RUN: a wall face is always a whole number of cells from a centred position, so an ahead reading gives the position
// modulo the cell pitch: p = m * P - (A - C), m = the one nearest to the odometry. SNAP_N samples in a row giving the same
// correction -> take it, and continue as a normal ToF move on the ahead sensor.
static void mvSnapCheck(uint32_t now, float mm) {
  if (mm >= TRUST_MAX_MM) { mv.dHistN = 0; return; }   // not in the trusted range yet
  const uint8_t a = DIR_AHEAD[mv.dir];
  const float z = odoAxisMm(mv.dir) - mv.odo0 + mv.odoCorr;   // odometry progress of this drive, now (+ side-edge fixes)
  const float pOdo = mv.e0 + z;                     // position from the start cell centre (mm along dir)
  const float rel = mm - C_MM[a];
  const float m = roundf((pOdo + rel) / CELL_P_MM);
  const float d = m * CELL_P_MM - rel - pOdo;       // ToF position minus odometry position
  if (mv.dHistN < SNAP_N) mv.dHist[mv.dHistN++] = d;
  else { for (uint8_t k = 1; k < SNAP_N; k++) mv.dHist[k - 1] = mv.dHist[k]; mv.dHist[SNAP_N - 1] = d; }
  if (mv.dHistN < SNAP_N) return;
  float lo = mv.dHist[0], hi = mv.dHist[0], sum = 0.0f;
  for (uint8_t k = 0; k < SNAP_N; k++) { lo = fminf(lo, mv.dHist[k]); hi = fmaxf(hi, mv.dHist[k]); sum += mv.dHist[k]; }
  if (hi - lo > 2.0f * SNAP_AGREE_MM) return;       // not consistent (yet)
  const float md = sum / SNAP_N;
  const float sNew = z + md;                        // progress as the ToF sees it
  mv.s = sNew;
  mv.dA0 = mm + sNew;                               // from now on s = dA0 - A, like any ToF drive
  mv.Anow = mm; mv.aHist[0] = mv.aHist[1] = mv.aHist[2] = mm; mv.aHistN = 3;
  mv.useA = true; mv.sickA = false; mv.badA = 0; mv.tA = now; mv.tS = now;
  mv.trust = TRUST_MAX_MM;
  mv.zSum = 0.0f; mv.zN = 0;
  mv.snapped = true; mv.snapD = md;
  Serial.printf("ODO snap: wall ahead at %.0f mm, position corrected %+.1f mm, now on the ToF\n", mm, md);
  if (fabsf(md) > SNAP_WARN_MM) {
    Serial.printf("WARN odometry was %.0f mm off: the cell count may be wrong\n", -md);
    mv.suspect = true;                              // -> SUSPECT: re-fix on a known wall after this move
  }
}

static void mvDriveStep(uint32_t now) {
  const uint8_t a = DIR_AHEAD[mv.dir], b = DIR_BEHIND[mv.dir];
  bool upd = false;
  const bool onOdo = (mv.mode != MODE_TOF && !mv.corr && !mv.snapped);
  for (uint8_t i = 0; i < 4; i++) {
    float r;
    if (!tofFresh(i, &mv.seq[i], &r)) continue;
    const float mm = tofCal(i, r);
    if (i == a) {
      if (mm < 0.0f) { mvHealth(&mv.badA, &mv.sickA, true, 'A'); continue; }   // invalid sample: no update
      const float med = histMed(mv.aHist, &mv.aHistN, mm);
      mvHealth(&mv.badA, &mv.sickA, mm >= mv.trust || fabsf(mm - med) > SPIKE_MM + 0.03f * med, 'A');
      mv.Anow = med; mv.tA = now; upd = true;
      if (onOdo) mvSnapCheck(now, mm);
      else if (!mv.useA && !mv.corr && mm < mv.trust) mvAcquireA(now, mm);
      if (mm < C_MM[a] + CLOSE_MM && mv.vCmd >= 0.0f && !histHasFar(mv.aHist, mv.aHistN)) mv.closeA++; else mv.closeA = 0;   // at/inside centred distance (2 in a row, no 8190 in the last 3)
    } else if (i == b) {
      if (mm < 0.0f) { mvHealth(&mv.badB, &mv.sickB, true, 'B'); continue; }
      const float med = histMed(mv.bHist, &mv.bHistN, mm);
      mvHealth(&mv.badB, &mv.sickB, mm >= mv.trust || fabsf(mm - med) > SPIKE_MM + 0.03f * med, 'B');
      mv.Bnow = med; mv.tB = now; upd = true;
      if (mm < C_MM[b] + CLOSE_MM && mv.vCmd < 0.0f && !histHasFar(mv.bHist, mv.bHistN)) mv.closeB++; else mv.closeB = 0;
    } else {
      mvSide(i, mm);
      mvEdge(i, mm, now);
    }
  }
  if (upd) { mvMeasure(now); mvRegate(); }

  // ahead reading below C + 3 mm (2 samples in a row): arrived if that wall was expected there, otherwise abort
  if (mv.closeA >= 2 || mv.closeB >= 2) {
    const bool nearEnd = fabsf(mv.tgt - mv.s) < 0.3f * CELL_P_MM;   // a wall at centred distance this close to the target is the destination wall
    if (mv.corr || (mv.closeA >= 2 && (mv.wallAtDest || nearEnd))) mvEndDrive(now);
    else mvAbort(mv.closeA >= 2 ? "ABORT_CLOSE" : "ABORT_CLOSE_B", true);
    return;
  }
  // no valid sensor for 300 ms / timeout: abort. Exception: already within CORR_MAX_MM of the target -> stop and let
  // SETTLE verify / correct (aborting there would leave the map one cell behind the robot)
  const bool nearTgt = fabsf(mv.tgt - mv.s) < CORR_MAX_MM;
  // all ToF references gone for a moment (behind out of range, ahead not picked up yet): carry on on the wheels (ks checked)
  if (!mv.corr && !mv.bridge && !onOdo && (uint32_t)(now - mv.tS) > BRIDGE_AFTER_MS && odoUsable(mv.dir)) {
    mv.bridge = true; mv.brOdo0 = odoAxisMm(mv.dir); mv.brS0 = mv.s;
    if (g_mzDbg) Serial.printf("DRV no ToF progress: bridging on the wheels from s=%.0f\n", mv.s);
  }
  if (mv.bridge && fabsf(odoAxisMm(mv.dir) - mv.brOdo0) > BRIDGE_MAX_MM) {   // too far blind: let it stop / abort
    mv.bridge = false; mv.bridged += fabsf(odoAxisMm(mv.dir) - mv.brOdo0);
  }
  if ((uint32_t)(now - mv.tS) > MV_NOSENS_MS)     { if (mv.corr || nearTgt) mvEndDrive(now); else mvAbort("ABORT_NOSENS", true);  return; }
  if ((uint32_t)(now - mv.tDrive) > mv.timeoutMs) { if (mv.corr || nearTgt) mvEndDrive(now); else mvAbort("ABORT_TIMEOUT", true); return; }

  if ((uint32_t)(now - mv.tTick) < MV_TICK_MS) return;
  const float dtMs = (float)(uint32_t)(now - mv.tTick);
  const float dt = (dtMs > 50.0f) ? 0.05f : dtMs * 1e-3f;
  mv.tTick = now;
  if (mv.mode != MODE_TOF && !mv.corr && !mv.snapped) {   // ODO / RUN: wheel odometry is the progress measurement
    mv.zSum = odoAxisMm(mv.dir) - mv.odo0 + mv.odoCorr; mv.zN = 1; mv.tS = now; mv.used = 4;
  } else if (mv.bridge && mv.zN == 0) {             // bridge: wheels since the last ToF progress
    mv.zSum = mv.brS0 + (odoAxisMm(mv.dir) - mv.brOdo0); mv.zN = 1; mv.tS = now; mv.used = 4;
  }
  mvFilter(now, dtMs);
  if (mv.inBand && (uint32_t)(now - mv.tBand) >= MV_DONE_MS) { mvEndDrive(now); return; }   // within 3 mm for 100 ms

  const float err = mv.tgt - mv.s;                  // mm
  float v = 0.0f;
  if (!mv.inBand) v = mvSpeedFor(err, mv.sv);
  if (fabsf(v) > fabsf(mv.vCmd) && v * mv.vCmd >= 0.0f) {   // limit speeding up only
    const float vUp = fabsf(mv.vCmd) + MV_ACC * dt;
    if (fabsf(v) > vUp) v = copysignf(vUp, v);
  }
  mv.vCmd = v;
  mvSetSpeed(v);
  if (g_mzDbg && (uint32_t)(now - mv.tDbg) >= 50) {
    mv.tDbg = now;
    Serial.printf("DRV%s s=%.1f tgt=%.1f v=%.3f A=%.0f B=%.0f use=%u band=%d n=%u\n", mv.corr ? "(corr)" : "",
                  mv.s, mv.tgt, v, mv.Anow, mv.Bnow, (unsigned)mv.used, (int)mv.inBand, (unsigned)mv.nTgt);
  }
}

// ---- re-fix after a SUSPECT move: the cell count along that axis is in doubt. Drive to the closest wall the map knows on
// that axis and stop centred in front of it: the robot is then in the cell next to that wall, wherever the count said it was.
// The map is in world cells (built before the doubt), so the map's wall cell is the position. One cell of count error is
// allowed (the live ToF must agree with the map within a cell); anything worse = no re-fix.
static uint8_t fxDir = 0;                           // chosen wall: direction, cells on the map, ToF cells (-1 = beyond range), wall cell
static int     fxM = 0, fxK = 0, fxX = 0, fxY = 0;

static int fixMapCells(int x, int y, uint8_t d) {   // cells from (x,y) to the first wall the map knows along d; -1 = unknown edge first
  for (int m = 0; inGrid(x, y) && m <= FIX_MAX_CELLS; m++) {
    if (!edgeKnown(x, y, d)) return -1;
    if (maze[y][x] & DIR_BIT[d]) return m;
    x += DIR_DX[d]; y += DIR_DY[d];
  }
  return -1;
}
// what the live window says about a wall m cells away along d: >= 0 = the ToF sees it, that many cells away (within 1 of m);
// -1 = nothing in ToF range, fine because the map wall is 2+ cells away (approach on the wheels); -2 = not usable
static int fixLiveK(uint8_t d, int m) {
  const uint8_t s = DIR_AHEAD[d];
  if (!wnOk[s]) return -2;
  if (wnAvg[s] < TRUST_MAX_MM || (winSteady(s) && wnAvg[s] < TRUST_FAR_MM)) {
    const int k = winK(s);
    return (abs(k - m) <= 1) ? k : -2;
  }
  return (m >= 2) ? -1 : -2;
}
// pick the closest usable wall on axis ax (1 = N/S, 0 = E/W) from cell (x,y); ties: the one the ToF can already see
static bool fixPlan(int x, int y, uint8_t ax, int force = -1) {
  bool found = false;
  int best = 0;
  for (uint8_t t = 0; t < 2; t++) {
    const uint8_t d = ax ? (t ? D_S : D_N) : (t ? D_W : D_E);
    if (force >= 0 && d != force) continue;
    const int m = fixMapCells(x, y, d);
    if (m < 0) continue;
    const int k = fixLiveK(d, m);
    if (k == -2) continue;
    // map and ToF agreeing exactly beats a closer wall they disagree on by a cell (that one may be an obstacle / map error)
    const int key = ((k < 0) ? 1 : abs(k - m)) * 100 + m;
    if (!found || key < best) { found = true; best = key; fxDir = d; fxM = m; fxK = k; }
  }
  if (!found) return false;
  fxX = x + DIR_DX[fxDir] * fxM; fxY = y + DIR_DY[fxDir] * fxM;
  return true;
}
static void fixRequest(uint8_t ax, const char *src) {   // direction is chosen at the gate (fresh look)
  mazeRequest(ax ? D_N : D_E, 1, src);
  if (mzState == M_SENSE_WAIT) { mv.fix = true; mv.fixAx = ax; }
}
// a move that gave up (abort): did it really move? Wheels, more than 0.3 cell (the ToF progress may be junk by then)
static float mvOdoDone() { return odoAxisMm(mv.dir) - mv.pos0; }
static bool mvDrove() { return mv.timeoutMs != 0 && fabsf(mvOdoDone()) > 0.3f * CELL_P_MM; }
// solver recovery after a move gave up half-way: cell from the wheels, then re-fix on a known wall on that axis.
// false = could not start the re-fix
// 0 = could not start the re-fix, 1 = re-fix started, 2 = hurry level 2: wheel cell taken, no re-fix drive
static uint8_t abortRefix() {
  const uint8_t d = mv.dir;
  const float p = (isnan(mv.e0) ? 0.0f : mv.e0) + mvOdoDone();
  const int n = (int)lroundf(p / CELL_P_MM);
  const int x = constrain(mv.sx + DIR_DX[d] * n, 0, gW - 1), y = constrain(mv.sy + DIR_DY[d] * n, 0, gH - 1);
  mzX = (int8_t)x; mzY = (int8_t)y;
  mzSig[axisOf(d)] = 0.5f * CELL_P_MM;
  if (hurryLvl() >= 2 || !FIX_EN) {
    Serial.printf("RECOVER: move gave up after ~%.0f mm (wheels): taking cell (%d,%d) (no re-fix: hurry)\n", p, x, y);
    return 2;
  }
  Serial.printf("RECOVER: move gave up after ~%.0f mm (wheels): taking cell (%d,%d), re-fixing on a known wall\n", p, x, y);
  fixRequest((uint8_t)axisOf(d), "fix");
  return (mzState == M_SENSE_WAIT) ? 1 : 0;
}
// a re-fix drive that did not end at its wall (or gave up): try once more on the wall on the other side of the same axis.
// Plan first (no side effects), then start (the log line of the failed try is printed in between).
static bool fixRetryPlan(int *x, int *y, uint8_t *dirOut) {
  if (!mv.fix || mv.fixTry >= 1 || !FIX_EN || hurryLvl() >= 2) return false;
  const uint8_t d = mv.dir, other = DIR_OPP[d];
  const float p = (isnan(mv.e0) ? 0.0f : mv.e0) + ((mv.timeoutMs != 0) ? mvOdoDone() : 0.0f);   // where the wheels say it is
  const int n = (int)lroundf(p / CELL_P_MM);
  *x = constrain(mv.sx + DIR_DX[d] * n, 0, gW - 1); *y = constrain(mv.sy + DIR_DY[d] * n, 0, gH - 1);
  *dirOut = other;
  return fixMapCells(*x, *y, other) >= 0;           // the map knows a wall that way
}
static bool fixRetryStart(int x, int y, uint8_t dir, uint8_t ax) {
  mzX = (int8_t)x; mzY = (int8_t)y;
  Serial.printf("FIX: trying the wall on the other side (%c) from (%d,%d)\n", DIR_CH[dir], x, y);
  fixRequest(ax, "fix");
  if (mzState != M_SENSE_WAIT) return false;
  mv.fixTry = 1; mv.fixForce = (int8_t)dir;
  return true;
}
// gate of a re-fix drive (standstill window ready). Nothing is written into the map here: the position is in doubt.
static void fixGate() {
  const bool ok = fixPlan(mv.sx, mv.sy, mv.fixAx, mv.fixForce);
  if (ok) mv.dir = fxDir;
  const uint8_t a = DIR_AHEAD[mv.dir], b = DIR_BEHIND[mv.dir];
  mv.gate = "FIX";
  mv.A0 = wnAvg[a]; mv.B0 = wnAvg[b];
  mv.kA = wnOk[a] ? winK(a) : -1; mv.kB = wnOk[b] ? winK(b) : -1;
  mv.gateFree = winFree(a);
  if (!ok) {
    wnDone = false;
    Serial.printf("FIX %s: no usable wall (map unknown that way, or the ToF disagrees with the map by more than a cell): count kept\n",
                  mv.fixAx ? "N/S" : "E/W");
    logMove(mv.fixTry ? "LOST" : "NOFIX", true, 0);   // second wall unusable too: position unknown
    mzState = M_IDLE;
    return;
  }
  mv.wallAtDest = true;                             // the drive ends at that wall
  float vmax = ((mv.dir == D_E || mv.dir == D_W) ? fminf(MV_VMAX, MV_VMAX_EW) : MV_VMAX) * HURRY_V[hurryLvl()];
  float T;
  if (fxK >= 0) {                                   // the ToF sees it: drive until it reads the centred distance
    mv.mode = MODE_TOF;
    mv.trust = (wnAvg[a] < TRUST_MAX_MM) ? TRUST_MAX_MM : TRUST_FAR_MM;
    mv.nReq = mv.nTgt = (uint8_t)fxK;
    mv.e0 = C_MM[a] + fxK * CELL_P_MM - wnAvg[a]; mv.e0src = 'A';
    T = wnAvg[a] - C_MM[a];
  } else {                                          // beyond the ToF range: wheels until it is seen (snap), then on to it
    mv.mode = MODE_RUN;
    mv.trust = TRUST_MAX_MM;
    mv.nReq = mv.nTgt = (uint8_t)(fxM + 1);         // one cell spare: the count may be a cell short
    float e0 = 0.0f;
    winOffset(mv.dir, &e0);
    mv.e0 = e0; mv.e0src = offSrc;
    T = mv.nTgt * CELL_P_MM - e0;
    vmax = fminf(vmax, MV_VODO * HURRY_V[hurryLvl()]);
  }
  if (!odoUsable(mv.dir)) vmax *= KS_FIRST_V;
  Serial.printf("FIX %c: closest wall the map knows on this axis: %d cell(s) -> cell (%d,%d). ToF %c: %.0f mm (%s)\n",
                DIR_CH[mv.dir], fxM, fxX, fxY, SENSOR_CH[a], wnAvg[a], fxK >= 0 ? "sees it" : "out of range, wheels until it does");
  startDrive(false, T, MV_TIMEOUT_MS + MV_TIMEOUT_CELL_MS * (mv.nReq + 1), vmax);
}
// end of a re-fix drive: at the wall -> position = the map's wall cell; not at the wall -> LOST
static void fixCommit() {
  const uint8_t d = mv.dir, a = DIR_AHEAD[d];
  const int ax = axisOf(d);
  if (!(wnOk[a] && fabsf(wnAvg[a] - C_MM[a]) < CORR_MAX_MM)) {
    mzSig[ax] = 0.5f * CELL_P_MM;
    Serial.printf("WARN FIX: did not end at the wall (%c reads %.0f mm): the position along %s is unknown\n",
                  SENSOR_CH[a], wnAvg[a], ax ? "N/S" : "E/W");
    int rx = 0, ry = 0; uint8_t rd = 0;
    const bool retry = fixRetryPlan(&rx, &ry, &rd);
    logMove(retry ? "FIXFAIL" : "LOST", true, 0);
    mzState = M_IDLE;
    if (retry && !fixRetryStart(rx, ry, rd, (uint8_t)ax)) logMove("LOST", true, 0);
    return;
  }
  const int cx = mv.sx + DIR_DX[d] * mv.nTgt, cy = mv.sy + DIR_DY[d] * mv.nTgt;   // where counting cells would have put it
  const int nLock = ((int)mv.nTgt < fxM) ? (int)mv.nTgt : fxM;                   // driven through AND known open on the map
  for (int c = 1; c <= nLock; c++) lockOpen(fxX - DIR_DX[d] * c, fxY - DIR_DY[d] * c, d);
  mzX = (int8_t)fxX; mzY = (int8_t)fxY;
  mzCells += mv.nTgt;
  mapStandstill(fxX, fxY, nLock ? (int)DIR_OPP[d] : -1);
  mapRays(fxX, fxY);
  warnInvalid();
  ksLearn();
  sigAfterMove();
  const int off = ax ? (fxY - cy) : (fxX - cx);
  if (off) Serial.printf("FIX: position corrected by %+d cell(s) in %c -> (%d,%d)\n", off, ax ? 'y' : 'x', fxX, fxY);
  else     Serial.printf("FIX: cell count was right, at (%d,%d)\n", fxX, fxY);
  logMove("FIXED", true, mv.nTgt);
  mzState = M_IDLE;
}

// ---- SUSPECT: does the cell count of this move check out? +1 = confirmed (something agrees, nothing disagrees),
// 0 = nothing to check it against, -1 = something disagrees (*why says what). Checks: the walls the gate window saw (ahead
// now nTgt cells closer, behind nTgt farther), the map's walls along the axis from the destination, and the side openings
// passed on the way against the side walls the map knows.
// (takes the index into mv.edges, not the struct: the Arduino IDE writes a prototype for every function near the top of the
// sketch, before EdgeObs is defined, and a struct type in the parameter list then does not compile)
static int8_t edgeMapCheck(uint8_t q) {             // +1 the map has this change at that boundary, -1 one boundary off, 0 unknown
  const EdgeObs &o = mv.edges[q];
  const uint8_t sdir = SENSOR_DIR[o.sd ? DIR_SIDE2[mv.dir] : DIR_SIDE1[mv.dir]];
  const int dx = DIR_DX[mv.dir], dy = DIR_DY[mv.dir];
  for (int t = 0; t < 3; t++) {
    const int j = o.j + ((t == 0) ? 0 : (t == 1) ? -1 : 1);
    const int x1 = mv.sx + dx * j, y1 = mv.sy + dy * j, x2 = x1 + dx, y2 = y1 + dy;
    const bool known = inGrid(x1, y1) && inGrid(x2, y2) && edgeKnown(x1, y1, sdir) && edgeKnown(x2, y2, sdir);
    if (!known) { if (t == 0) return 0; continue; }
    const bool w1 = (maze[y1][x1] & DIR_BIT[sdir]) != 0, w2 = (maze[y2][x2] & DIR_BIT[sdir]) != 0;
    const bool match = o.w2o ? (w1 && !w2) : (!w1 && w2);
    if (t == 0) { if (match) return 1; }
    else if (match) return -1;
  }
  return 0;
}
static int8_t countCheck(const char **why) {
  const uint8_t d = mv.dir, a = DIR_AHEAD[d], b = DIR_BEHIND[d];
  const int x = mv.sx + DIR_DX[d] * mv.nTgt, y = mv.sy + DIR_DY[d] * mv.nTgt;   // destination by the count
  const bool inA = winSteady(a) && wnAvg[a] < TRUST_MAX_MM, inB = winSteady(b) && wnAvg[b] < TRUST_MAX_MM;
  int good = 0, bad = 0;
  *why = "";
  if (mv.mode == MODE_TOF && inA && mv.kA >= 0 && mv.A0 < TRUST_MAX_MM) {
    if (winK(a) == mv.kA - (int)mv.nTgt) good++; else { bad++; *why = "the wall ahead is not where the start window saw it"; } }
  if (mv.mode == MODE_TOF && inB && mv.kB >= 0 && mv.B0 < TRUST_MAX_MM) {
    if (winK(b) == mv.kB + (int)mv.nTgt) good++; else { bad++; *why = "the wall behind is not where the start window saw it"; } }
  int m = fixMapCells(x, y, d);
  if (inA && m >= 0) { if (winK(a) == m) good++; else { bad++; *why = "the wall ahead disagrees with the map"; } }
  m = fixMapCells(x, y, DIR_OPP[d]);
  if (inB && m >= 0) { if (winK(b) == m) good++; else { bad++; *why = "the wall behind disagrees with the map"; } }
  for (uint8_t q = 0; q < mv.nEdge; q++) {
    const int8_t r = edgeMapCheck(q);
    if (r > 0) good++; else if (r < 0) { bad++; *why = "a side opening is one cell off from the map"; }
  }
  return bad ? -1 : (good ? 1 : 0);
}

// ---- long look (no ToF reference along the axis, the wheels cannot do the move): both axis sensors in precise mode ----
static bool precWanted(bool wfMove, uint8_t nAsk, uint8_t lvl) {
  if (!PREC_EN || mv.precDone || lvl >= 2) return false;
  const int ax = axisOf(mv.dir);
  if (wfMove) return !odoUsable(mv.dir) || sigGrow(mv.dir, mzSig[ax], CELL_P_MM) > ODO_SIG_MAX_MM;   // 1 cell on the wheels too blind
  return odoCells(mv.dir, nAsk, ODO_SIG_MAX_MM * HURRY_SIG[lvl]) < nAsk;                            // the wheels cannot do it all
}
static void precBegin(uint8_t a, uint8_t b) {
  mv.precDone = true; mv.waited = true;
  g_tofPrecReq = (uint8_t)((1u << a) | (1u << b));
  mzT = millis(); mzState = M_PREC_ON;
  if (lookOnly) Serial.printf("LONG LOOK: %c and %c to long-range high-accuracy mode...\n", SENSOR_CH[a], SENSOR_CH[b]);
  else Serial.printf("LONG LOOK %c%u: no ToF reference, %c and %c to long-range high-accuracy mode\n", DIR_CH[mv.dir], (unsigned)mv.nReq,
                     SENSOR_CH[a], SENSOR_CH[b]);
}
static int mapCellsN(int x, int y, uint8_t d, int maxN) {   // cells from (x,y) to the first wall the map knows along d; -1 unknown
  for (int m = 0; inGrid(x, y) && m <= maxN; m++) {
    if (!edgeKnown(x, y, d)) return -1;
    if (maze[y][x] & DIR_BIT[d]) return m;
    x += DIR_DX[d]; y += DIR_DY[d];
  }
  return -1;
}
static void mapRaysPrec(int x, int y, uint8_t i, int k) {   // line of sensor i from cell (x,y): k cells free then a wall (99 = none seen)
  const uint8_t d = SENSOR_DIR[i];
  const int kFar = (int)((TRUST_FAR_MM - C_MM[i]) / CELL_P_MM) - 1;   // nothing seen: open this far at least (a weak far wall
  const int free = (k >= 99) ? kFar : k;                               // can be missed: only the first few cells)
  int cx = x + DIR_DX[d], cy = y + DIR_DY[d];
  for (int j = 1; j <= PREC_RAY_MAX && inGrid(cx, cy); j++) {
    if (j < free) { if (!edgeKnown(cx, cy, d)) setEdge(cx, cy, d, false); }
    else { if (k < 99 && j == free && !edgeKnown(cx, cy, d)) setEdge(cx, cy, d, true); break; }
    cx += DIR_DX[d]; cy += DIR_DY[d];
  }
}
// the last long look, reused while the robot has not moved (the solver asking again with fewer cells, the other direction)
static struct { bool valid, ok; int8_t x, y, kA, kB; uint8_t dir; float e; uint32_t motion, t; } lookC;
static bool lookReuse() {
  if (!lookC.valid || lookC.x != mv.sx || lookC.y != mv.sy || axisOf(lookC.dir) != axisOf(mv.dir) || lookC.motion != mzLastMotion ||
      (uint32_t)(millis() - lookC.t) > 20000) return false;
  const bool same = (lookC.dir == mv.dir);
  mv.precDone = true; mv.waited = true; mv.precOk = lookC.ok;
  mv.precE = same ? lookC.e : -lookC.e;
  mv.precKA = same ? lookC.kA : lookC.kB;
  if (g_mzDbg) Serial.printf("LONG LOOK %c%u: nothing moved since the last one, using it\n", DIR_CH[mv.dir], (unsigned)mv.nReq);
  return true;
}
// Each axis sensor: a steady reading below PREC_MAX_MM gives k cells to its wall and the offset e. It is used only if the map
// does not know that wall or puts it at the same k (else the pitch / scale at that range or the cell count is off), and if
// the reading sits clearly at a cell (|e| <= PREC_AMBIG x P). Both usable and agreeing: weighted mean; disagreeing: the
// nearer one, with the disagreement in the uncertainty.
static void precProcess() {
  const uint8_t s2[2] = { DIR_AHEAD[mv.dir], DIR_BEHIND[mv.dir] };
  const uint8_t d2[2] = { mv.dir, DIR_OPP[mv.dir] };
  const int ax = axisOf(mv.dir);
  float r[2] = { -1.0f, -1.0f }, e[2] = { 0.0f, 0.0f }, sg[2] = { 0.0f, 0.0f };
  int k[2] = { -1, -1 }, km[2];
  bool use[2] = { false, false };
  for (int t = 0; t < 2; t++) {
    const uint8_t i = s2[t];
    km[t] = mapCellsN(mv.sx, mv.sy, d2[t], PREC_RAY_MAX + 2);
    if (!wnOk[i]) continue;
    if (wnAvg[i] >= TOF_FAR_MM) { k[t] = 99; continue; }          // nothing within range
    if (!winSteady(i) || !(wnAvg[i] < PREC_MAX_MM)) continue;
    r[t] = wnAvg[i]; k[t] = winK(i);
    e[t] = (t == 0) ? C_MM[i] + k[t] * CELL_P_MM - r[t] : r[t] - C_MM[i] - k[t] * CELL_P_MM;
    sg[t] = PREC_SIG0_MM + PREC_SIG_REL * r[t];
    use[t] = (km[t] < 0 || km[t] == k[t]) && fabsf(e[t]) <= PREC_AMBIG * CELL_P_MM;
  }
  char tx[2][112];
  for (int t = 0; t < 2; t++) {
    char mk[24] = "";
    if (km[t] >= 0) snprintf(mk, sizeof mk, ", map %d", km[t]);
    if (r[t] > 0.0f) snprintf(tx[t], 112, "%.0f mm = %d cells %+.0f mm%s%s", r[t], k[t], e[t], mk,
                              use[t] ? "" : (km[t] >= 0 && km[t] != k[t]) ? " (disagrees with the map: not used)" : " (between cells: not used)");
    else snprintf(tx[t], 112, "%s%s", (k[t] == 99) ? "nothing within 2 m" : "no steady reading", mk);
  }
  if (lookOnly) {
    Serial.printf("LONG LOOK at (%d,%d): %c %s | %c %s\n", (int)mv.sx, (int)mv.sy, SENSOR_CH[s2[0]], tx[0], SENSOR_CH[s2[1]], tx[1]);
    if (r[0] > 0.0f && r[1] > 0.0f && km[0] >= 0 && km[1] >= 0 && km[0] + km[1] > 0)
      Serial.printf("  walls the map knows %d cells apart: %.0f + %.0f mm -> %.1f mm per cell (pitch now %.1f)\n", km[0] + km[1] + 1,
                    r[0] - C_MM[s2[0]], r[1] - C_MM[s2[1]], (r[0] - C_MM[s2[0]] + r[1] - C_MM[s2[1]]) / (km[0] + km[1]), CELL_P_MM);
    return;
  }
  int u = -1;
  if (use[0] && use[1]) u = (r[0] <= r[1]) ? 0 : 1; else if (use[0]) u = 0; else if (use[1]) u = 1;
  float sig = 0.0f;
  if (u >= 0) {
    float ee = e[u];
    sig = sg[u];
    const int o = 1 - u;
    if (use[o]) {
      if (fabsf(e[o] - ee) < 2.0f * (sig + sg[o])) {   // both: weighted mean if they agree
        const float w1 = 1.0f / (sig * sig), w2 = 1.0f / (sg[o] * sg[o]);
        ee = (w1 * ee + w2 * e[o]) / (w1 + w2); sig = 1.0f / sqrtf(w1 + w2);
      } else sig = fmaxf(sig, 0.5f * fabsf(e[o] - ee));
    }
    mv.precOk = true; mv.precE = ee;
    mzSig[ax] = fminf(mzSig[ax], sig);
  }
  mv.precKA = (int8_t)(use[0] || k[0] == 99 ? k[0] : -1);
  for (int t = 0; t < 2; t++) if (use[t] || (k[t] == 99 && km[t] < 0)) mapRaysPrec(mv.sx, mv.sy, s2[t], k[t]);
  lookC.valid = true; lookC.ok = mv.precOk; lookC.x = (int8_t)mv.sx; lookC.y = (int8_t)mv.sy; lookC.dir = mv.dir; lookC.e = mv.precE;
  lookC.kA = mv.precKA; lookC.kB = (int8_t)(use[1] || k[1] == 99 ? k[1] : -1); lookC.motion = mzLastMotion; lookC.t = millis();
  if (mv.precOk) Serial.printf("LONG LOOK: %c %s | %c %s -> offset %+.0f mm, position +-%.0f mm\n", SENSOR_CH[s2[0]], tx[0], SENSOR_CH[s2[1]], tx[1], mv.precE, sig);
  else Serial.printf("LONG LOOK: %c %s | %c %s -> no position\n", SENSOR_CH[s2[0]], tx[0], SENSOR_CH[s2[1]], tx[1]);
}

// successful move: map (intermediate cells + destination), position, log line, back to IDLE
static void mvCommit() {
  if (mv.fix) { fixCommit(); return; }
  const uint8_t d = mv.dir, back = DIR_OPP[d];
  mzCells += mv.nTgt;
  if (mv.suspect && FIX_EN && hurryLvl() < 2) {     // cell count in doubt: map nothing from here, re-fix on a known wall first
    const int x = mv.sx + DIR_DX[d] * mv.nTgt, y = mv.sy + DIR_DY[d] * mv.nTgt;
    if (fixPlan(x, y, (uint8_t)axisOf(d))) {
      mzX = (int8_t)x; mzY = (int8_t)y;
      mzSig[axisOf(d)] = fmaxf(mzSig[axisOf(d)], CORR_MAX_MM);
      logMove("SUSPECT", true, mv.nTgt);
      Serial.printf("FIX: SUSPECT move, re-fixing on the closest known wall (%d cell(s) %c)\n", fxM, DIR_CH[fxDir]);
      mzState = M_IDLE;
      fixRequest((uint8_t)axisOf(d), "fix");
      return;
    }
    Serial.println("FIX: SUSPECT move, but no usable wall on this axis (map unknown, or the ToF disagrees): count kept");
  }
  for (uint8_t c = 1; c < mv.nTgt; c++) {
    const int x = mv.sx + DIR_DX[d] * c, y = mv.sy + DIR_DY[d] * c;
    lockOpen(x, y, back);                           // drove through: travel-axis edges are open for good
    lockOpen(x, y, d);
    for (uint8_t sd = 0; sd < 2 && c <= 3; sd++) {  // side walls from the in-motion window, only into unknown edges
      const uint8_t i = sd ? DIR_SIDE2[d] : DIR_SIDE1[d];
      const uint16_t tot = mv.sideTot[c - 1][sd], hit = mv.sideHit[c - 1][sd];
      if (tot >= SIDE_MIN_N && !edgeKnown(x, y, SENSOR_DIR[i])) setEdge(x, y, SENSOR_DIR[i], hit >= SIDE_FRAC * tot);
    }
    if (inGrid(x, y)) maze[y][x] |= W_VISITED;
  }
  const int x = mv.sx + DIR_DX[d] * mv.nTgt, y = mv.sy + DIR_DY[d] * mv.nTgt;
  lockOpen(x, y, back);                             // came in through this edge
  mapStandstill(x, y, back);                        // the other 3 edges from the final standstill window
  mapRays(x, y);
  mzX = (int8_t)x; mzY = (int8_t)y;
  warnInvalid();
  ksLearn();
  sigAfterMove();
  if (mv.suspect) mzSig[axisOf(d)] = fmaxf(mzSig[axisOf(d)], CORR_MAX_MM);   // offset not trusted: no odometry runs on it
  logMove(mv.suspect ? "SUSPECT" : (mv.nTgt < mv.nReq ? "OK_SHORT" : "OK"), true, mv.nTgt);
  mzState = M_IDLE;
}

// ---- serial helpers: window print, C calibration, ToF calibration, map print ----
static void printWindow() {
  Serial.println("WIN  sensor: avg mm (kept/got)  wall  free");
  for (uint8_t i = 0; i < 4; i++)
    Serial.printf("  %c: %7.1f (%u/%u)  %s  free %d   raw %.1f\n", SENSOR_CH[i], wnAvg[i], (unsigned)wnCnt[i], (unsigned)wnGot[i],
                  winWall(i) ? (wnOk[i] ? "WALL" : "WALL(invalid)") : (wnAvg[i] >= TOF_FAR_MM ? "clear (8190 / far)" : (wnNear[i] < TOF_FAR_MM ? "open(far, scattered)" : "open")), winFree(i), wnRawAvg[i]);
  float e;
  bool ok = winOffset(D_N, &e);
  Serial.printf("  N/S offset: %s%+.1f mm (src %c)", ok ? "" : "n/a ", e, offSrc);
  ok = winOffset(D_E, &e);
  Serial.printf("   E/W offset: %s%+.1f mm (src %c)\n", ok ? "" : "n/a ", e, offSrc);
  uint8_t v = W_VISITED;
  for (uint8_t i = 0; i < 4; i++) if (winWall(i)) v |= DIR_BIT[SENSOR_DIR[i]];
  Serial.printf("  cell value here: %u\n", (unsigned)v);
  Serial.printf("  steady range seen so far: F %.0f  B %.0f  L %.0f  R %.0f mm\n", tofSteadyMax[0], tofSteadyMax[1], tofSteadyMax[2], tofSteadyMax[3]);
}

static void ccalDone() {                            // robot centred in a closed 4-wall cell
  for (uint8_t i = 0; i < 4; i++) {
    if (wnOk[i] && wnAvg[i] > 10.0f && wnAvg[i] < 0.5f * CELL_P_MM + 40.0f) C_MM[i] = wnAvg[i];
    else Serial.printf("CCAL: sensor %c invalid or no close wall (%.1f), C not changed\n", SENSOR_CH[i], wnAvg[i]);
  }
  Serial.printf("CCAL done (active now). static float C_MM[4] = { %.1ff, %.1ff, %.1ff, %.1ff };  // front, back, left, right\n",
                C_MM[0], C_MM[1], C_MM[2], C_MM[3]);
}

#define TCAL_MAXP 8
static float   tcRaw[4][TCAL_MAXP], tcMm[4][TCAL_MAXP];
static uint8_t tcN[4] = { 0, 0, 0, 0 };
static void tcalPrint() {
  Serial.printf("static float TOF_GAIN[4] = { %.4ff, %.4ff, %.4ff, %.4ff };\n", TOF_GAIN[0], TOF_GAIN[1], TOF_GAIN[2], TOF_GAIN[3]);
  Serial.printf("static float TOF_OFF[4]  = { %.2ff, %.2ff, %.2ff, %.2ff };\n", TOF_OFF[0], TOF_OFF[1], TOF_OFF[2], TOF_OFF[3]);
}
static void tcalPoint() {
  const uint8_t i = mzWinArgI;
  if (!wnOk[i] || wnRawAvg[i] >= TOF_FAR_MM) { Serial.printf("TCAL %c: no valid reading, point not added\n", SENSOR_CH[i]); return; }
  if (tcN[i] >= TCAL_MAXP) { Serial.printf("TCAL %c: %u points already, send 'tcal %u clr' first\n", SENSOR_CH[i], (unsigned)tcN[i], (unsigned)i); return; }
  tcRaw[i][tcN[i]] = wnRawAvg[i];
  tcMm[i][tcN[i]] = mzWinArgMm;
  tcN[i]++;
  Serial.printf("TCAL %c point %u: raw %.1f -> true %.1f mm (%u samples kept)\n", SENSOR_CH[i], (unsigned)tcN[i], wnRawAvg[i], mzWinArgMm, (unsigned)wnCnt[i]);
}
static void tcalFit(uint8_t i) {
  const uint8_t n = tcN[i];
  if (n < 2) { Serial.printf("TCAL %c: need at least 2 points (have %u)\n", SENSOR_CH[i], (unsigned)n); return; }
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (uint8_t k = 0; k < n; k++) {
    sx += tcRaw[i][k]; sy += tcMm[i][k];
    sxx += (double)tcRaw[i][k] * tcRaw[i][k]; sxy += (double)tcRaw[i][k] * tcMm[i][k];
  }
  float rmin = tcRaw[i][0], rmax = tcRaw[i][0];
  for (uint8_t k = 1; k < n; k++) { rmin = fminf(rmin, tcRaw[i][k]); rmax = fmaxf(rmax, tcRaw[i][k]); }
  if (rmax - rmin < 50.0f) { Serial.printf("TCAL %c: points only %.0f mm apart, spread them out (e.g. 60 .. 700 mm). Not applied.\n", SENSOR_CH[i], rmax - rmin); return; }
  const double den = n * sxx - sx * sx;
  const float g = (float)((n * sxy - sx * sy) / den);
  const float o = (float)((sy - g * sx) / n);
  if (g < 0.7f || g > 1.45f || fabsf(o) > 80.0f) {
    Serial.printf("TCAL %c: fit gain %.3f off %.1f is implausible (check sensor index / ruler values). Not applied.\n", SENSOR_CH[i], g, o);
    return;
  }
  TOF_GAIN[i] = g; TOF_OFF[i] = o;
  Serial.printf("TCAL %c fit (active now): gain %.4f  off %.2f\n", SENSOR_CH[i], g, o);
  float worst = 0.0f;
  for (uint8_t k = 0; k < n; k++) {
    const float r = g * tcRaw[i][k] + o - tcMm[i][k];
    worst = fmaxf(worst, fabsf(r));
    Serial.printf("  raw %.1f  true %.1f  -> %.1f  residual %+.1f\n", tcRaw[i][k], tcMm[i][k], g * tcRaw[i][k] + o, r);
  }
  Serial.printf("  max residual %.1f mm%s\n", worst, (worst <= 2.0f) ? "" : "  (> 2 mm: re-check the points)");
  tcalPrint();
}

// serial window request (only when idle): 1 = print, 2 = ccal, 3 = tcal point (sensor i, true mm)
static void mazeWinRequest(uint8_t req, uint8_t i, float mm) {
  if (mzState != M_IDLE) { Serial.println("busy (move or window running), try again when idle"); return; }
  mzWinReq = req; mzWinArgI = i; mzWinArgMm = mm;
}

// the map print works on any tables: the map in memory ("map") or the one saved in flash ("smap")
static const uint8_t *prW = &maze[0][0], *prS = &mzSeen[0][0];   // walls / seen tables being printed, [y * MAZE_D + x]
static int prX = 0, prY = 0, prSX = 0, prSY = 0;                   // robot cell drawn as R, start cell
static int prGW = MAZE_W, prGH = MAZE_H;                           // grid size of the tables being printed
static bool prIn(int x, int y) { return x >= 0 && y >= 0 && x < prGW && y < prGH; }
static bool prKnown(int x, int y, uint8_t d) {      // edgeKnown() on the tables being printed
  if (prIn(x, y)) return (prS[y * MAZE_D + x] & DIR_BIT[d]) != 0;
  const int nx = x + DIR_DX[d], ny = y + DIR_DY[d];
  return prIn(nx, ny) && (prS[ny * MAZE_D + nx] & DIR_BIT[DIR_OPP[d]]);
}
static void mazeEdgeLine(int y, uint8_t d) {        // horizontal edges (d = D_N or D_S) of row y
  char ln[MAZE_D * 4 + 4];
  int k = 0;
  for (int x = 0; x < prGW; x++) {
    ln[k++] = '+';
    const char *seg = !prKnown(x, y, d) ? " . " : (prW[y * MAZE_D + x] & DIR_BIT[d]) ? "---" : "   ";
    memcpy(ln + k, seg, 3); k += 3;
  }
  ln[k++] = '+'; ln[k] = 0;
  Serial.printf("   %s\n", ln);
}
static void mazeCellLine(int y) {                   // vertical edges + cells of row y
  char ln[MAZE_D * 4 + 4];
  int k = 0;
  for (int x = 0; x < prGW; x++) {
    ln[k++] = !prKnown(x, y, D_W) ? ':' : (prW[y * MAZE_D + x] & DIR_BIT[D_W]) ? '|' : ' ';
    const char *in = (x == prX && y == prY) ? " R " : (prW[y * MAZE_D + x] & W_VISITED) ? "   " : " ? ";
    memcpy(ln + k, in, 3); k += 3;
  }
  ln[k++] = !prKnown(prGW - 1, y, D_E) ? ':' : (prW[y * MAZE_D + prGW - 1] & DIR_BIT[D_E]) ? '|' : ' ';
  ln[k] = 0;
  Serial.printf("%2d %s\n", y, ln);
}
static void mapPrintTables() {                      // prW / prS / prX / prY / prSX / prSY / prGW / prGH set by the caller
  Serial.printf("MAP %dx%d, robot (%d,%d), start (%d,%d). Values: 1 visited, 2 N, 4 E, 8 S, 16 W. Row = y (N at top), column = x.\n",
                prGW, prGH, prX, prY, prSX, prSY);
  for (int y = prGH - 1; y >= 0; y--) {
    Serial.printf("%2d:", y);
    for (int x = 0; x < prGW; x++) Serial.printf("%3u", (unsigned)prW[y * MAZE_D + x]);
    Serial.println();
  }
  Serial.print("   ");
  for (int x = 0; x < prGW; x++) Serial.printf("%3d", x);
  Serial.println();
  Serial.println("--- = wall, blank = open, . / : = unknown, R = robot, ? = unvisited");
  for (int y = prGH - 1; y >= 0; y--) { mazeEdgeLine(y, D_N); mazeCellLine(y); }
  mazeEdgeLine(0, D_S);
}
static void mazePrint() {                           // the map in memory
  prW = &maze[0][0]; prS = &mzSeen[0][0]; prX = mzX; prY = mzY; prSX = START_X; prSY = START_Y; prGW = gW; prGH = gH;
  mapPrintTables();
}
static void mapPrintSaved() {                       // the map saved in flash, drawn with the robot on the start cell
  if (!mapRead()) {
    Serial.println(mapBuf.magic == MAP_MAGIC ? "SAVED MAP: none usable (saved for another maze size, or damaged)"
                                             : "SAVED MAP: none (nothing saved, or removed by a 'new map' choice)");
    return;
  }
  Serial.printf("SAVED MAP (flash): %u cells visited, the run ended at (%u,%u), %u across x %u forward%s\n",
                (unsigned)mapBuf.cells, (unsigned)mapBuf.ex, (unsigned)mapBuf.ey, (unsigned)mapBuf.w, (unsigned)mapBuf.h,
                mapFits() ? ": a nose-down map choice loads it" : " = the OTHER orientation than chosen now: it would not be loaded");
  prW = &mapBuf.walls[0][0]; prS = &mapBuf.seen[0][0]; prX = mapBuf.sx; prY = mapBuf.sy; prSX = mapBuf.sx; prSY = mapBuf.sy;
  prGW = mapBuf.w; prGH = mapBuf.h;
  mapPrintTables();
}

// ---- main maze task (core 0, called every loop) ----
// ===== continuous wall following (WF_CONTINUOUS): drives along the hand-side wall, no cell count needed =====
// At rest: a standstill window, then the hand rule on what the four sensors see right now (hand side, straight, other side,
// back). Driving (centering / yaw hold on core 1 as always) it stops:
//   - centred in the next opening on the hand side: the hand-side sensor goes wall -> opening (the post's far face, or the
//     wall end), or is still open a little past a cell boundary. The stop point is measured on the wheels from that edge
//     (a short distance), so the wheels' scale hardly matters;
//   - centred in front of a wall ahead: 4 ahead readings in a row below TRUST_MAX_MM that agree once the robot's own
//     motion is taken out (junk does not agree);
//   - when the wheels stop making progress (blocked): that direction is left out at the next look.
// The cell count is kept only roughly (wheels + side edges) for the map print, the "at the goal" line and to notice going
// round an island (the same rough cell again and again -> the other hand). A wrong count can only delay or trigger that
// hand switch; the motion never uses it.
static const float    WFC_V        = 0.35f;         // m/s cruise (the sensors trail the centre by 30 mm driving S: room to brake)
static const float    WFC_ACC      = 1.0f;          // m/s^2 speeding up
static const float    WFC_DEC      = 1.0f;          // m/s^2 planned braking (the wheels can brake harder)
static const float    WFC_VMIN     = 0.06f;         // m/s creep for the last few mm
static const float    WFC_STOP_MM  = 6.0f;          // at the target within this: stop
static const float    WFC_LAG_MS   = 45.0f;         // command -> wheels lag: braking is planned from where it will be then
static const float    WFC_OPEN_PAST = 18.0f;        // hand side still open this far past a boundary (+ half a wall) = opening
static const float    WFC_FRONT_AGREE = 30.0f;      // 4 ahead readings in a row within this (motion taken out) = a wall
                                                    // (junk past ~700 mm scatters over 100s of mm: 4 in a row never agree)
static const uint32_t WFC_PROG_MS  = 1500;          // driving but under 15 mm of progress in this long = blocked
static const uint32_t WFC_TGT_MS   = 4000;          // a stop target not reached in this long: stop where it is
static bool  WFC_GOAL_STOP         = false;         // true = stop when the rough cell count reaches the goal (may be a cell off)
static const uint8_t  WFC_LOOP_N   = 5;             // stops at the same (rough) cell more often than this = going round an
                                                    // island: switch hands (a junction is passed at most 4 times otherwise)
static uint8_t cwVis[MAZE_D][MAZE_D];

static struct {
  uint8_t  dir, tries, hCls, hCnt, nA, nEdge;
  int8_t   excl;                                    // direction left out at the next look (blocked), -1 = none
  float    s0, odo0, corr, v, tgt;                  // position along dir from the start cell centre = s0 + wheels + corr
  float    hP0, hP1, wA[4];
  uint32_t tTick, tProg, tTgt, tH, seqH, seqA;
  float    sProg;
  const char *why;
  bool     goal, right;                             // right: the hand used now (starts as WF_RIGHT, switched on a loop)
} cw;

static uint8_t cwHand(uint8_t d) { return cw.right ? (uint8_t)((d + 1) & 3) : (uint8_t)((d + 3) & 3); }
static float cwPos() { return cw.s0 + (odoAxisMm(cw.dir) - cw.odo0) + cw.corr; }
static void cwHalt() { mv.dir = cw.dir; mvSetSpeed(0.0f); cw.v = 0.0f; mzState = M_IDLE; }
static void cwStart() {
  cw.dir = (wfDir < 4) ? wfDir : D_N; cw.tries = 0; cw.excl = -1; cw.goal = false; cw.v = 0.0f; cw.right = WF_RIGHT;
  memset(cwVis, 0, sizeof(cwVis));
  mzT = millis(); mzState = M_CW_SETTLE;
  Serial.printf("WALL FOLLOW (continuous, %s hand): drives along the wall, no cell count needed\n", WF_RIGHT ? "right" : "left");
}
static void cwStop(uint32_t now, const char *why) {
  mv.dir = cw.dir; mvSetSpeed(0.0f); cw.v = 0.0f;
  const float s = cwPos();
  const int n = (int)lroundf(s / CELL_P_MM);
  mzX = (int8_t)constrain(mzX + DIR_DX[cw.dir] * n, 0, gW - 1);
  mzY = (int8_t)constrain(mzY + DIR_DY[cw.dir] * n, 0, gH - 1);
  Serial.printf("WF %c: %d cell(s) (%.0f mm, %u side edge(s)) -> about (%d,%d), stopped: %s\n", DIR_CH[cw.dir], n, s,
                (unsigned)cw.nEdge, (int)mzX, (int)mzY, why);
  if (mzX == GOAL_X && mzY == GOAL_Y) {
    Serial.println("WF: at the goal by the rough cell count");
    if (WFC_GOAL_STOP) { cw.goal = true; mzState = M_IDLE; return; }
  }
  mzT = now; mzState = M_CW_SETTLE;
}
// a hand-side edge at position pe (robot centre, mm from the start cell centre): wall -> opening = the far face of the post
// (boundary + half a wall), opening -> wall = the near face. Fixes the position modulo one cell; wall -> opening = stop target
static void cwEdge(bool w2o, float pe, bool fine) {
  const float off = w2o ? edgeHalf() : -edgeHalf();
  const float sp = pe + edgeLead(cw.dir);
  const float jf = roundf((sp - off) / CELL_P_MM - 0.5f);
  const float d = (jf + 0.5f) * CELL_P_MM + off - sp;
  for (int q = 0; q < 4; q++) cw.wA[q] += d;        // the wall-ahead track is in the same frame: move it along
  cw.corr += d; cw.nEdge++;                         // always: the stop point is measured from this edge. A wheel error over half
                                                    // a cell only puts the rough count one cell off, the motion stays right
  if (w2o && jf >= 0.0f && isnan(cw.tgt)) { cw.tgt = (jf + 1.0f) * CELL_P_MM; cw.why = "opening on the hand side"; cw.tTgt = millis(); }
  if (g_mzDbg) Serial.printf("WF edge %s at boundary %d: %+.0f mm%s\n", w2o ? "wall->opening" : "opening->wall", (int)jf, d, fine ? "" : " (coarse)");
}
static void cwDecide(uint32_t now) {
  if (!wfOn) { mzState = M_IDLE; return; }                       // "wf 0": the solver takes over (flood fill)
  if (CLOCK_EN && clkRun && clkSec() >= CLOCK_STOP_S) { mzState = M_IDLE; return; }
  if (cw.tries == 0 && inGrid(mzX, mzY) && ++cwVis[mzY][mzX] > WFC_LOOP_N) {   // round and round: the other hand
    cw.right = !cw.right;
    memset(cwVis, 0, sizeof(cwVis));
    Serial.printf("WF: stopped at about (%d,%d) %u times: going round in a loop -> %s hand now\n", (int)mzX, (int)mzY,
                  (unsigned)(WFC_LOOP_N + 1), cw.right ? "right" : "left");
  }
  const uint8_t d0 = cw.dir, hand = cwHand(d0);
  const uint8_t order[4] = { hand, d0, DIR_OPP[hand], DIR_OPP[d0] };
  bool op[4];
  int pick = -1;
  for (int q = 0; q < 4; q++) {
    const uint8_t sn = DIR_AHEAD[order[q]];
    op[q] = wnOk[sn] && !winWall(sn) && winFree(sn) >= 1 && (int)order[q] != cw.excl;
    if (op[q] && pick < 0) pick = q;
  }
  if (g_mzDbg || WF_TEST) {
    Serial.printf("WF at about (%d,%d), last move %c, %s hand: ", (int)mzX, (int)mzY, DIR_CH[d0], cw.right ? "right" : "left");
    for (int q = 0; q < 4; q++) Serial.printf("%c %s%s", DIR_CH[order[q]], op[q] ? "open" : "closed", q < 3 ? ", " : "");
    if (pick >= 0) Serial.printf(" -> %c\n", DIR_CH[order[pick]]); else Serial.println(" -> none");
  }
  if (pick < 0) {
    if (++cw.tries >= 3) { cwHalt(); cwAbortWhy = "boxed in (all four sides read closed 3 times)"; return; }
    cw.excl = -1; mzT = now; mzState = M_CW_SETTLE;               // look again
    return;
  }
  const uint8_t d = order[pick];
  float e0 = 0.0f;
  if (!winOffset(d, &e0)) e0 = 0.0f;
  cw.tries = 0; cw.excl = -1;
  cw.dir = d; wfDir = d; mv.dir = d;
  cw.s0 = e0; cw.odo0 = odoAxisMm(d); cw.corr = 0.0f; cw.v = 0.0f; cw.tgt = NAN; cw.why = NULL;
  cw.hCls = 0; cw.hCnt = 0; cw.nA = 0; cw.nEdge = 0;
  cw.seqH = g_lidarSeqI[DIR_AHEAD[cwHand(d)]]; cw.seqA = g_lidarSeqI[DIR_AHEAD[d]];
  cw.tTick = cw.tProg = cw.tH = now; cw.sProg = cw.s0;
  mzState = M_CW_DRIVE;
}
static void cwDrive(uint32_t now) {
  const float dt = (float)(uint32_t)(now - cw.tTick);
  cw.tTick = now;
  const float s = cwPos();
  const uint8_t hs = DIR_AHEAD[cwHand(cw.dir)], as = DIR_AHEAD[cw.dir];
  float raw;
  // hand side: wall / opening, 2 samples to change, edge between the last sample before and the first after
  if (tofFresh(hs, &cw.seqH, &raw)) {
    const float mm = tofCal(hs, raw);
    const float th = C_MM[hs] + 0.5f * CELL_P_MM;
    uint8_t cls = 0;
    if (mm >= TOF_FAR_MM || mm > th + EDGE_OPEN_MARGIN) cls = 2; else if (mm >= 0.0f && mm < th) cls = 1;
    if (cls) {
      const float p = s - cw.v * TOF_LAG_MS;        // where the robot was when the sample was taken
      cw.tH = now;
      if (cw.hCls == 0 || cls == cw.hCls) { cw.hCls = cls; cw.hCnt = 0; cw.hP0 = p; }
      else {
        if (cw.hCnt == 0) cw.hP1 = p;
        if (++cw.hCnt >= 2) {
          cwEdge(cls == 2, 0.5f * (cw.hP0 + cw.hP1), fabsf(cw.hP1 - cw.hP0) <= EDGE_GAP_MM);
          cw.hCls = cls; cw.hCnt = 0; cw.hP0 = p;
        }
      }
    }
  }
  const float sNow = cwPos();                       // (an edge may have corrected it)
  // hand side still open a little past a boundary (no edge: open cell after open cell, or a missed post): stop in that cell
  if (isnan(cw.tgt) && cw.hCls == 2 && cw.hCnt == 0 && (uint32_t)(now - cw.tH) < 100) {
    const float sp = sNow + edgeLead(cw.dir) - cw.v * TOF_LAG_MS;
    const int k = (int)floorf((sp - edgeHalf() - WFC_OPEN_PAST) / CELL_P_MM + 0.5f);
    if (k >= 1) { cw.tgt = k * CELL_P_MM; cw.why = "opening on the hand side"; cw.tTgt = now; }
  }
  // wall ahead: W = reading + position at that sample is the same for every sample of a real wall
  if (tofFresh(as, &cw.seqA, &raw)) {
    const float mm = tofCal(as, raw);
    if (mm >= 0.0f && mm < TRUST_MAX_MM) {
      cw.wA[0] = cw.wA[1]; cw.wA[1] = cw.wA[2]; cw.wA[2] = cw.wA[3]; cw.wA[3] = mm + sNow - cw.v * TOF_LAG_MS;
      if (cw.nA < 4) cw.nA++;
    } else if (mm >= TRUST_MAX_MM) cw.nA = 0;       // far: no wall to track (invalid samples are just skipped)
  }
  float T = cw.tgt;
  const char *why = cw.why;
  if (cw.nA >= 4) {
    float lo = cw.wA[0], hi = cw.wA[0], sum = 0.0f;
    for (int q = 0; q < 4; q++) { lo = fminf(lo, cw.wA[q]); hi = fmaxf(hi, cw.wA[q]); sum += cw.wA[q]; }
    if (hi - lo <= WFC_FRONT_AGREE) {
      const float W = 0.5f * (sum - lo - hi);       // mean of the middle two
      const float Tf = W - C_MM[as];                // centred in front of it
      if (isnan(T) || Tf < T) { T = Tf; why = "wall ahead"; }
    }
  }
  // speed: cruise, or brake to the target (both ways: an overshoot is driven back slowly)
  float vDes = WFC_V;
  if (!isnan(T)) {
    const float rem = T - sNow;
    if (fabsf(rem) <= WFC_STOP_MM && fabsf(cw.v) <= 0.12f) { cwStop(now, why); return; }
    if (!isnan(cw.tgt) && (uint32_t)(now - cw.tTgt) > WFC_TGT_MS) { cwStop(now, "target not reached in time"); return; }
    const float remL = rem - cw.v * WFC_LAG_MS;
    const float vb = fmaxf(sqrtf(2.0f * WFC_DEC * 1e-3f * fabsf(remL)), WFC_VMIN);
    vDes = (fabsf(remL) <= WFC_STOP_MM) ? 0.0f : copysignf(fminf(WFC_V, vb), remL);
  }
  if (vDes * cw.v < 0.0f) cw.v = 0.0f;              // reversing: through zero
  else if (fabsf(vDes) > fabsf(cw.v)) cw.v = copysignf(fminf(fabsf(vDes), fabsf(cw.v) + WFC_ACC * 1e-3f * dt), vDes);
  else cw.v = vDes;                                 // slowing down: at once (the wheels brake as hard as they can)
  mv.dir = cw.dir;
  mvSetSpeed(cw.v);
  // blocked: commanded but no progress
  if (fabsf(sNow - cw.sProg) >= 15.0f || fabsf(cw.v) < 0.1f) { cw.sProg = sNow; cw.tProg = now; }
  else if ((uint32_t)(now - cw.tProg) > WFC_PROG_MS) { cw.excl = (int8_t)cw.dir; cwStop(now, "no progress (blocked?)"); return; }
}

static void mazeTask() {
  const uint32_t now = millis();
  if (g_tofPrecReq && mzState != M_PREC_ON && mzState != M_PREC_WIN) g_tofPrecReq = 0;   // precise mode only for a long look
  if (mzState == M_OFF) return;
  if (!g_rcMode && mzState >= M_SENSE_WAIT) mvAbort("ABORT_MANUAL", false);   // serial rpm / vel took over: leave the motors to it
  switch (mzState) {
    case M_IDLE:
      if (mzWinReq == 4) {                          // "look ns/ew": long look along that axis, print only
        mzWinReq = 0; lookOnly = true;
        mv.dir = (mzWinArgI == 0) ? D_N : D_E; mv.sx = mzX; mv.sy = mzY; mv.nReq = 0;
        precBegin(DIR_AHEAD[mv.dir], DIR_BEHIND[mv.dir]);
      }
      else if (mzWinReq) { winStart(); mzState = M_CAL_WIN; }
      break;

    case M_START_WAIT:                              // let the robot come to rest after the button press
      if ((uint32_t)(now - mzT) >= 500) { winStart(); mzState = M_START_WIN; }
      break;

    case M_START_WIN:
      if (!winPoll()) break;
      pitchApply();
      mapStandstill(mzX, mzY, -1);
      mapRays(mzX, mzY);
      Serial.printf("START cell (%d,%d) = %u   F %.0f  B %.0f  L %.0f  R %.0f\n", (int)mzX, (int)mzY,
                    (unsigned)maze[mzY][mzX], wnAvg[0], wnAvg[1], wnAvg[2], wnAvg[3]);
      warnInvalid();
      logHeader();
      mzState = M_IDLE;
      break;

    case M_CAL_WIN:
      if (!winPoll()) break;
      if (mzWinReq == 1) printWindow();
      else if (mzWinReq == 2) ccalDone();
      else if (mzWinReq == 3) tcalPoint();
      mzWinReq = 0;
      mzState = M_IDLE;
      break;

    case M_SENSE_WAIT:                              // the gate is only evaluated on a standstill window
      // the verify window of the last move is still fresh and nothing moved since it started: use it (saves a window)
      if (wnDone && (int32_t)(wnT0 - mzLastMotion) > 0 && (uint32_t)(now - wnDoneT) < WIN_REUSE_MS) { mzReuse = true; mzState = M_SENSE_WIN; }
      else if ((uint32_t)(now - mzLastMotion) >= settleMs()) { winStart(); mzState = M_SENSE_WIN; }
      break;

    case M_SENSE_WIN: {                             // GATE + TARGET
      if (!mzReuse && !winPoll()) break;
      mzReuse = false;
      pitchApply();                                 // before anything of this move uses the pitch
      if (mv.fix) { fixGate(); break; }             // re-fix: own gate, no map writes (position in doubt)
      mapStandstill(mv.sx, mv.sy, -1);              // standstill look at the current cell: own walls + what lies further along each line
      mapRays(mv.sx, mv.sy);
      const uint8_t a = DIR_AHEAD[mv.dir], b = DIR_BEHIND[mv.dir];
      mv.A0 = wnAvg[a]; mv.B0 = wnAvg[b];
      mv.kA = wnOk[a] ? winK(a) : -1;
      mv.kB = wnOk[b] ? winK(b) : -1;
      mv.gateFree = winFree(a);                     // round((A - C_ahead) / P), clamped to 3
      const char *refuse = NULL;
      if (mv.precDone && mv.precKA >= 0 && mv.precKA < (int)mv.nReq) {   // the long look saw a wall before the destination
        if (mv.precKA == 0) refuse = "BLOCKED";
        else { Serial.printf("LONG LOOK: wall %d cell(s) ahead, move shortened\n", (int)mv.precKA); mv.nReq = mv.nTgt = (uint8_t)mv.precKA; }
      }
      const int dx = mv.sx + DIR_DX[mv.dir] * mv.nReq, dy = mv.sy + DIR_DY[mv.dir] * mv.nReq;
      if (refuse) {}
      else if (!wnOk[a])              refuse = "NOSENSOR";   // invalid ahead sensor counts as blocked
      else if (mv.gateFree < mv.nReq) refuse = "BLOCKED";
      else if (!inGrid(dx, dy))       refuse = "OUTGRID";
      // progress needs a ToF reference for the whole move: the ahead one only gets closer; the behind one must still be
      // in range at the end (B0 + n*P), otherwise the move would lose its reference halfway and abort
      else {
        mv.trust = TRUST_MAX_MM;
        if (!gateRef(a, b, TRUST_MAX_MM, false)) {
          const uint8_t nAsk = mv.nReq;
          // a single reference for the whole move, or a handover from the behind wall to the ahead wall; else a shorter run
          while (mv.nReq > 1 && !gateRef(a, b, TRUST_MAX_MM, false) && !gateHandover(a, b)) mv.nReq--;
          if (gateRef(a, b, TRUST_MAX_MM, false)) mv.nTgt = mv.nReq;              // normal ToF move, maybe fewer cells
          else if (gateHandover(a, b)) { mv.nTgt = mv.nReq; mv.handover = true; } // behind -> ahead on the way
          else {
            mv.nReq = mv.nTgt = (nAsk > FAR_MAX_CELLS) ? FAR_MAX_CELLS : nAsk;   // far tier: 3 cells at most
            uint8_t nOdo;
            const bool wfMove = !strcmp(mv.src, "wf");
            const uint8_t lvl = hurryLvl();
            if (gateRef(a, b, TRUST_FAR_MM, true)) mv.trust = TRUST_FAR_MM;   // only a far one: use it if it read steadily
            else if (precWanted(wfMove, nAsk, lvl)) {   // long look: axis sensors in long-range high-accuracy mode
              mv.nReq = mv.nTgt = nAsk;
              if (lookReuse()) { mzReuse = true; break; }   // nothing moved since the last look: gate again with it
              precBegin(a, b);
              break;
            }
            else if (mv.precOk) {                   // the long look fixed the start: at least 1 cell on the wheels (with the
              nOdo = odoCells(mv.dir, nAsk, ODO_SIG_MAX_MM * HURRY_SIG[lvl]);   // configured K_SLIP if not learned yet:
              mv.mode = MODE_ODO; mv.nReq = mv.nTgt = nOdo ? nOdo : 1;          // better than standing still)
            }
            else if (wfMove && odoUsable(mv.dir)) { mv.mode = MODE_ODO; mv.nReq = mv.nTgt = 1; }  // wall following: 1 cell on the wheels, no wait
            else if (wfMove) refuse = "NOREF";      // wheels not checked yet on this axis: wall following tries another side
            else if (!mv.waited && HURRY_WAIT[lvl] > 0) {   // no reference: maybe a lidar glitch -> wait, then a fresh window
              mv.nReq = mv.nTgt = nAsk;
              mv.waited = true; wnDone = false; mzT = now; mzState = M_REF_WAIT;
              Serial.printf("NOREF %c%u: waiting %lu ms, then looking again\n", DIR_CH[mv.dir], (unsigned)mv.nReq, (unsigned long)HURRY_WAIT[lvl]);
              break;
            }
            else if (WF_EN && WF_AT_NOREF && !strcmp(mv.src, "solve") && ksConf[mv.dir] < WF_CONF_MIN) refuse = "NOREF_WF";   // solver -> wall following
            else if (ODO_EN && (nOdo = odoCells(mv.dir, nAsk, ODO_SIG_MAX_MM * HURRY_SIG[lvl])) > 0) { mv.mode = MODE_ODO; mv.nReq = mv.nTgt = nOdo; }
            else if (RUN_EN && mzRuns < RUN_MAX_REPEAT && (nOdo = odoCells(mv.dir, RUN_MAX_CELLS, RUN_SIG_MAX_MM * HURRY_SIG[lvl])) > 0) {
              mv.mode = MODE_RUN; mv.nTgt = nOdo; mzRuns++;   // re-anchor on the wall ahead, as far as the uncertainty allows
            }
            else refuse = "NOREF";
          }
        }
      }
      if (refuse) {
        wnDone = false;                             // a retry takes a fresh window
        mv.gate = refuse;
        warnInvalid();
        logMove(refuse, true, 0);
        mzState = M_IDLE;
        break;
      }
      mv.gate = (mv.mode == MODE_ODO) ? "ODO" : (mv.mode == MODE_RUN) ? "RUN" : (mv.trust > TRUST_MAX_MM) ? "OKFAR" : mv.handover ? "OKHO" : "OK";
      float e0;
      if (winOffset(mv.dir, &e0)) mzSig[axisOf(mv.dir)] = SIG_TOF_MM;   // no wall within reach either way -> e0 = 0
      else if (mv.precOk) { e0 = mv.precE; offSrc = 'P'; }   // offset from the long look
      mv.e0 = e0; mv.e0src = offSrc;
      mv.wallAtDest = (mv.kA == (int)mv.nReq);      // the wall ahead is at the far side of the destination cell
      if (mv.mode == MODE_RUN) {                    // run to the wall: up to the cells allowed (mv.nTgt) / grid edge / goal; the wall
        int x = mv.sx, y = mv.sy, k = 0;            // ahead (re-gate) sets the real stop cell once the ToF sees it
        if (mv.precKA >= 1 && mv.precKA < 99 && mv.precKA < (int)mv.nTgt) mv.nTgt = (uint8_t)mv.precKA;   // the long look saw the wall
        while (k < (int)mv.nTgt && inGrid(x + DIR_DX[mv.dir], y + DIR_DY[mv.dir])) {
          x += DIR_DX[mv.dir]; y += DIR_DY[mv.dir]; k++;
          if (x == GOAL_X && y == GOAL_Y) break;
        }
        mv.nReq = mv.nTgt = (uint8_t)(k > 0 ? k : 1);
      }
      const bool ew = (mv.dir == D_E || mv.dir == D_W);
      float vmax = (ew ? fminf(MV_VMAX, MV_VMAX_EW) : MV_VMAX) * HURRY_V[hurryLvl()];
      if (mv.mode != MODE_TOF) vmax = fminf(vmax, MV_VODO * HURRY_V[hurryLvl()]);
      if (!odoUsable(mv.dir)) vmax *= KS_FIRST_V;
      if (mv.mode != MODE_TOF) Serial.printf("%s %c%u: no ToF reference, on wheel odometry (ks conf %.2f, pos +-%.0f mm)\n", mv.gate,
                                             DIR_CH[mv.dir], (unsigned)mv.nReq, ksConf[mv.dir], mzSig[axisOf(mv.dir)]);
      startDrive(false, mv.nReq * CELL_P_MM - e0, MV_TIMEOUT_MS + MV_TIMEOUT_CELL_MS * mv.nReq, vmax);
      break;
    }

    case M_CW_SETTLE:                               // continuous wall following: at rest, then a look
      if ((uint32_t)(now - mzT) >= 100 && (uint32_t)(now - mzLastMotion) >= settleMs()) { winStart(); mzState = M_CW_WIN; }
      break;

    case M_CW_WIN:
      if (!winPoll()) break;
      cwDecide(now);
      break;

    case M_CW_DRIVE:
      cwDrive(now);
      break;

    case M_PREC_ON:                                 // long look: axis sensors switching to precise mode (core 1)
      if (g_tofPrecNow == g_tofPrecReq || (uint32_t)(now - mzT) >= PREC_SWITCH_MS) { winStart(PREC_N); wnPrec = true; mzState = M_PREC_WIN; }
      break;

    case M_PREC_WIN:
      if (!winPoll()) break;
      precProcess();
      g_tofPrecReq = 0; mzT = now; mzState = M_PREC_OFF;
      break;

    case M_PREC_OFF:                                // back to the fast settings, then a fresh gate window (it knows the long look)
      if (g_tofPrecNow == 0 || (uint32_t)(now - mzT) >= PREC_SWITCH_MS) {
        if (lookOnly) { lookOnly = false; mzState = M_IDLE; }
        else { winStart(); mzState = M_SENSE_WIN; }
      }
      break;

    case M_REF_WAIT:                                // NOREF: wait (lidar glitch?), then a fresh gate window
      if ((uint32_t)(now - mzT) >= HURRY_WAIT[hurryLvl()]) { winStart(); mzState = M_SENSE_WIN; }
      break;

    case M_DRIVE:
      mvDriveStep(now);
      break;

    case M_SETTLE_WAIT:
      if ((uint32_t)(now - mzT) >= settleMs()) { winStart(mv.settleN); mzState = M_SETTLE_WIN; }
      break;

    case M_SETTLE_WIN: {                            // VERIFY: offset from the nearest wall, up to 2 creep corrections
      if (!winPoll()) break;
      float e;
      const bool ok = winOffset(mv.dir, &e);
      mv.eSettle = ok ? e : NAN;
      if (!mv.mainRec) { mv.mainRec = true; mv.eMain = mv.eSettle; mv.odoMain = odoAxisMm(mv.dir); }   // main drive only, for ks
      if (ok && fabsf(e) > CORR_MIN_MM && fabsf(e) < CORR_MAX_MM && mv.nCorr < HURRY_CORR[hurryLvl()]) {
        mv.nCorr++;
        startDrive(true, -e, CORR_TIMEOUT_MS, MV_VCORR);
        break;
      }
      // SUSPECT (error too big for a creep correction, or the odometry snap was far off): the window measured the error, so
      // correct it right away if the cell count checks out (or cannot be checked); if something disagrees: re-fix drive
      if (!mv.fix && !mv.bigCorr && ((ok && fabsf(e) >= CORR_MAX_MM) || mv.suspect)) {
        const char *why = "";
        const int8_t chk = countCheck(&why);
        if (chk < 0) Serial.printf("SUSPECT: the cell count disagrees (%s)\n", why);
        else if (ok && fabsf(e) >= CORR_MAX_MM && fabsf(e) <= SUSP_CORR_MAX * CELL_P_MM) {
          mv.bigCorr = true;
          if (chk > 0) mv.suspect = false;
          Serial.printf("SUSPECT error %+.0f mm, cell count %s: correcting it now\n", e, chk > 0 ? "confirmed" : "not checkable");
          startDrive(true, -e, 2 * CORR_TIMEOUT_MS, SUSP_CORR_V);
          break;
        } else if (mv.suspect && chk > 0 && !(ok && fabsf(e) >= CORR_MAX_MM)) {
          mv.suspect = false;
          Serial.println("SUSPECT (odometry snap far off): cell count confirmed by the walls, kept");
        }
      }
      mv.suspect = mv.suspect || (ok && fabsf(e) >= CORR_MAX_MM);   // (or already: odometry snap far off)
      mvCommit();
      break;
    }
  }
}

// ---- flood-fill solver (optimistic: unknown edges = open), re-planned after every move ----
#define FF_UNREACH 0xFFFF
static uint16_t ffDist[MAZE_D][MAZE_D];
static uint8_t  slVisits[MAZE_D][MAZE_D];
static bool     slActive = false;                   // solving
static bool     slStopReq = false;                  // stop after the current move
static bool     slWait = false;                     // a solver move is running, result pending
static uint32_t slSeq = 0;                          // mzResultSeq when the solver move was requested
static uint8_t  slPendDir = 0, slPendN = 1;
static uint8_t  slLastDir = 255;                    // direction of the last move (prefer going straight)
static uint16_t slCap[MAZE_D][MAZE_D];              // per cell, 3 bits per direction: longest run the gate accepted / may accept
                                                    // from here (7 = untested). Lowered when a run is refused; 0 = no move that way
static bool     slRetried = false;                  // the last refused request was already retried once
static uint16_t slRefuse = 0;
static uint16_t slCmds = 0;
static uint32_t slT0 = 0;
static uint8_t  slSwitches = 0;                     // flood fill <-> wall follow hand-overs this run
static uint32_t slProgT = 0;                        // last progress (a cell not visited before in this run, a new best distance
static uint16_t slBest = 0xFFFF;                    // to the goal, a flood fill move that went downhill, a wall-follow move into a
static uint16_t slIssueDl = 0xFFFF;                 // cell visited at most twice): none for STUCK_MS -> hand over
static bool     slMovedOk = false;
static uint16_t slSeg0 = 0;                         // slCmds when the current mode started (command limit per mode)

static uint8_t slCapGet(int x, int y, uint8_t d) { return (uint8_t)((slCap[y][x] >> (3 * d)) & 7); }
static void slCapSet(int x, int y, uint8_t d, uint8_t c) { slCap[y][x] = (uint16_t)((slCap[y][x] & ~(7u << (3 * d))) | ((c & 7u) << (3 * d))); }
// saved map: plan only through edges known to be open while that reaches the goal (the known path, no exploring into
// dead ends); if it does not (goal not reached last time, or a wall where the map said open), plan as usual
static bool ffKnownOnly = false;
static bool ffBlocked(int x, int y, uint8_t d) {    // planning: can the robot move from (x,y) towards d? (wall / grid / refused)
  if (!inGrid(x + DIR_DX[d], y + DIR_DY[d])) return true;
  if (maze[y][x] & DIR_BIT[d]) return true;
  if (ffKnownOnly && !edgeOpenKnown(x, y, d)) return true;
  return slCapGet(x, y, d) == 0;
}
static void ffFlood() {                             // BFS distance (moves) to the goal over all edges not known to be walls
  static uint8_t qx[MAZE_D * MAZE_D], qy[MAZE_D * MAZE_D];
  for (int y = 0; y < gH; y++) for (int x = 0; x < gW; x++) ffDist[y][x] = FF_UNREACH;
  int h = 0, t = 0;
  ffDist[GOAL_Y][GOAL_X] = 0; qx[t] = GOAL_X; qy[t] = GOAL_Y; t++;
  while (h < t) {
    const int x = qx[h], y = qy[h]; h++;
    for (uint8_t d = 0; d < 4; d++) {               // neighbour (nx,ny) reaches (x,y) by moving opposite to d
      const int nx = x + DIR_DX[d], ny = y + DIR_DY[d];
      if (!inGrid(nx, ny) || ffBlocked(nx, ny, DIR_OPP[d])) continue;
      if (ffDist[ny][nx] != FF_UNREACH) continue;
      ffDist[ny][nx] = ffDist[y][x] + 1;
      qx[t] = (uint8_t)nx; qy[t] = (uint8_t)ny; t++;
    }
  }
}

static void solveLed(bool on) { digitalWrite(LED_BUILTIN, on ? HIGH : LOW); }

static float hdgErr() { float e = g_yawHold - g_yaw; while (e > 180.0f) e -= 360.0f; while (e < -180.0f) e += 360.0f; return e; }
static bool hdgSettled(float tolDeg) {             // heading held within tol (or no heading hold running)
  return g_yawHold < 0.0f || !g_mpuOk || !g_magValid || fabsf(hdgErr()) < tolDeg;
}
static void limpClear() {                           // motors back on: holds the heading again (turns back to it first)
  if (!g_limp) return;
  mzLastMotion = millis(); wnDone = false;          // the next move takes a fresh window, after SETTLE_MS
  g_limp = false;                                   // first: if core 1 re-limps right now, it stays consistently limp
  setVelocities(0.0f, 0.0f, 0.0f);
  Serial.println("LIMP cleared");
}

static void solveStart() {
  if (slActive) return;
  if (mapSavePending) storeAll();                   // last run's map not written yet (robot is standing still here)
  limpClear();
  if (!g_rcMode) { setVelocities(0, 0, 0); mzLastMotion = millis(); g_rcMode = true; }   // leave manual mode
  slActive = true; slStopReq = false; slWait = false;
  memset(slCap, 0xFF, sizeof(slCap)); slRetried = false; slRefuse = 0;
  slCmds = 0; slT0 = millis(); slLastDir = 255;
  slSwitches = 0; slSeg0 = 0;
  memset(slVisits, 0, sizeof(slVisits));
  slActiveFlag = true;
  slProgT = millis(); slBest = 0xFFFF;
  if (WF_TEST && !wfOn) { wfOn = true; wfDir = D_N; }   // wall-follow test build: wall following from the start
  cwAbortWhy = NULL; cw.goal = false;
  if (!clkRun) { clkRun = true; clkT0 = millis(); g_hurry = 0; }
  solveLed(true);
  Serial.printf("SOLVE start at (%d,%d) -> goal (%d,%d)%s, clock %.0f s%s\n", (int)mzX, (int)mzY, (int)GOAL_X, (int)GOAL_Y,
                wfOn ? " by wall following (\"wf 0\" = flood fill)" : "", clkSec(), CLOCK_EN ? "" : " (clock off)");
}
static void solveEnd(const char *why) {
  slActive = false; slStopReq = false; slWait = false; slActiveFlag = false;
  solveLed(false);
  mapSavePending = true;                            // ks, pitch and this run's map: written once the robot has stood still (loop)
  Serial.printf("SOLVE %s at (%d,%d): %u commands, %.1f s (clock %.1f s, hurry %u)\n", why, (int)mzX, (int)mzY, (unsigned)slCmds,
                (millis() - slT0) * 1e-3f, clkSec(), (unsigned)g_hurry);
}
// button / "solve" while solving: stop at the next cell centre (a run is shortened), position stays valid.
// A second press before it has stopped = stop immediately (emergency; the position may then be off).
static void solveStopRequest() {
  if (!slActive) return;
  if (mazeIdle()) { solveEnd("stopped"); return; }
  if (mzState == M_SENSE_WAIT || mzState == M_SENSE_WIN || mzState == M_REF_WAIT || mzState >= M_PREC_ON) {   // not moving yet: cancel
    mazeStop();
    solveEnd("stopped");
    return;
  }
  if (slStopReq) {
    mazeStop();
    solveEnd("stopped immediately (position may be off: hold BOOTSEL 1.5 s at the start cell to restart)");
    return;
  }
  slStopReq = true;
  mvShorten();
  Serial.println("SOLVE stopping at the next cell (press again = stop immediately)");
}

// ---- wall following: 1 cell at a time by the hand rule (right-hand: right, straight, left, back; relative to the last move).
// The robot never rotates, so "right of N" is E, and so on. Open / closed comes from the last standstill window (taken where
// the robot is), not from the map, so it still works when the map position is off.
static bool wfOpen(int x, int y, uint8_t d) {
  if (!inGrid(x, y) || !inGrid(x + DIR_DX[d], y + DIR_DY[d])) return false;
  if (slCapGet(x, y, d) == 0) return false;          // refused from here before
  const uint8_t s = DIR_AHEAD[d];
  return wnOk[s] && !winWall(s) && winFree(s) >= 1;  // invalid sensor counts as a wall
}
// the current mode cannot go on by itself: flood fill -> wall following (last resort), wall following -> flood fill again
// (fresh refusal memory, from where it is now), while hand-overs are left. Then: end.
static void solveFail(const char *why) {
  slProgT = millis(); slBest = 0xFFFF;
  if (!WF_EN || slSwitches >= SOLVE_MAX_SWITCHES || WF_TEST) {
    static char msg[160];
    snprintf(msg, sizeof msg, "gave up (%u hand-overs used): %s %s", (unsigned)slSwitches, wfOn ? "wall following" : "flood fill", why);
    solveEnd(msg);
    return;
  }
  slSwitches++;
  memset(slCap, 0xFF, sizeof(slCap));
  memset(slVisits, 0, sizeof(slVisits));
  slRefuse = 0; slRetried = false; slSeg0 = slCmds;
  if (!wfOn) {
    wfOn = true; wfDir = (slLastDir < 4) ? slLastDir : D_N;
    Serial.printf("WALL FOLLOW: flood fill %s -> %s-hand wall following%s (hand-over %u of %u)\n", why, WF_RIGHT ? "right" : "left",
                  WF_CONTINUOUS ? " (continuous: runs until stopped)" : "", (unsigned)slSwitches, (unsigned)SOLVE_MAX_SWITCHES);
  } else {
    wfOn = false;
    Serial.printf("FLOOD FILL again: wall following %s (hand-over %u of %u)\n", why, (unsigned)slSwitches, (unsigned)SOLVE_MAX_SWITCHES);
  }
}
static void wfStep() {
  const uint8_t hand = WF_RIGHT ? (uint8_t)((wfDir + 1) & 3) : (uint8_t)((wfDir + 3) & 3);
  const uint8_t order[4] = { hand, wfDir, DIR_OPP[hand], DIR_OPP[wfDir] };
  for (uint8_t k = 0; k < 4; k++) {
    const uint8_t d = order[k];
    if (!wfOpen(mzX, mzY, d)) continue;
    if (g_mzDbg || WF_TEST) {
      Serial.printf("WF at (%d,%d), last move %c, %s hand: ", (int)mzX, (int)mzY, DIR_CH[wfDir], WF_RIGHT ? "right" : "left");
      for (uint8_t q = 0; q < 4; q++) Serial.printf("%c %s%s", DIR_CH[order[q]], wfOpen(mzX, mzY, order[q]) ? "open" : "closed", q < 3 ? ", " : "");
      Serial.printf(" -> %c\n", DIR_CH[d]);
    }
    slPendDir = d; slPendN = 1; slLastDir = d;
    slSeq = mzResultSeq; slWait = true;
    mazeRequest(d, 1, "wf");
    return;
  }
  solveFail("found no open side");
}

// run clock: estimate the time still needed (flood-fill cells to the goal x seconds per cell so far x detour) and raise the
// hurry level when it gets tight. Levels only go up during a run.
static void hurryUpdate(uint16_t cellsLeft) {
  if (!CLOCK_EN || !clkRun) return;
  const float el = clkSec(), left = CLOCK_RUN_S - el;
  if (el < HURRY_MIN_S) return;
  const float rate = (el + HURRY_PRIOR_S * HURRY_PRIOR_N) / ((float)mzCells + HURRY_PRIOR_N);   // s per cell
  const float need = cellsLeft * rate * HURRY_DETOUR;
  uint8_t lvl = 0;
  if (need > HURRY1_FRAC * left) lvl = 1;
  if ((need > left && left < HURRY2_LEFT_S) || (left < HURRY2_LAST_S && cellsLeft > 2)) lvl = 2;
  if (lvl <= g_hurry) return;
  g_hurry = lvl;
  Serial.printf("HURRY %u: %.0f s used, %.0f s left, goal ~%u cells away at %.1f s/cell -> ~%.0f s needed\n",
                (unsigned)lvl, el, left, (unsigned)cellsLeft, rate, need);
}
// called every loop: at CLOCK_STOP_S stop at the next cell (a little over is fine), 10 s later stop at once
static void solveTimeCheck() {
  if (!slActive || !CLOCK_EN || !clkRun) return;
  const float el = clkSec();
  if (el < CLOCK_STOP_S) return;
  if (mazeIdle()) { solveEnd("time up"); return; }
  if (el > CLOCK_STOP_S + 10.0f || mzState == M_SENSE_WAIT || mzState == M_SENSE_WIN || mzState == M_REF_WAIT || mzState >= M_PREC_ON) {
    mazeStop(); solveEnd("time up"); return;        // not moving yet (or far over): stop now
  }
  if (!slStopReq) { slStopReq = true; mvShorten(); Serial.printf("TIME %.0f s: stopping at the next cell\n", el); }
}

// one solver step: called every loop; acts only when the move layer is idle
static void solveStep() {
  if (!slActive || !mazeIdle() || !hdgSettled(5.0f)) return;
  if (slWait) {                                     // result of our last move
    if (mzResultSeq == slSeq) return;               // not finished yet
    slWait = false;
    const char *r = mzLastResult;
    if (!strncmp(r, "ABORT", 5)) {                  // the move layer gave up
      if (!strcmp(r, "ABORT_LIMP") || !strcmp(r, "ABORT_USER") || !strcmp(r, "ABORT_MANUAL")) {   // you / tilt: stop
        solveEnd(mvDrove() ? "aborted mid-move: position may be wrong (put it on the start cell, hold BOOTSEL 1.5 s)"
                           : "aborted before moving: position still valid (short press = continue)");
        return;
      }
      if (mv.fix) {                                 // a re-fix drive gave up: try the wall on the other side once
        int rx = 0, ry = 0; uint8_t rd = 0;
        if (fixRetryPlan(&rx, &ry, &rd) && fixRetryStart(rx, ry, rd, mv.fixAx)) { slSeq = mzResultSeq; slWait = true; return; }
        r = mvDrove() ? "LOST" : "NOFIX";
      } else if (mvDrove()) {                       // gave up half-way: cell from the wheels, re-fix on a known wall
        const uint8_t k = abortRefix();
        if (k == 0) { solveFail("lost its position (move gave up half-way)"); return; }
        if (k == 1) { slSeq = mzResultSeq; slWait = true; return; }
        r = "NOFIX";                                // hurry: carry on from the wheels' cell
      }                                             // else: did not really move -> like a refused move (below)
    }
    if (!strcmp(r, "LOST")) {                       // re-fix did not end at its wall: position unknown
      if (!wfOn) { solveFail("lost its position (re-fix did not end at the wall)"); return; }
      Serial.println("WALL FOLLOW: position lost, carrying on (the goal is recognised by the cell count)");
    } else if (!strncmp(r, "OK", 2) || !strcmp(r, "SUSPECT") || !strcmp(r, "FIXED") || !strcmp(r, "NOFIX")) {
      slCmds++; slRetried = false; slRefuse = 0;
      if (inGrid(mzX, mzY) && slVisits[mzY][mzX] < 255) slVisits[mzY][mzX]++;
      if (inGrid(mzX, mzY) && slVisits[mzY][mzX] == 1) slProgT = millis();   // a cell not visited before in this run
      if (wfOn && inGrid(mzX, mzY) && slVisits[mzY][mzX] <= 2) slProgT = millis();   // wall following: out and back is normal
      slMovedOk = true;
      if (wfOn) wfDir = slPendDir;                  // the hand rule turns relative to the move asked for (not the re-fix)
    } else if (!strcmp(r, "NOREF_WF")) {            // no ToF reference after waiting and ks not trusted (WF_AT_NOREF)
      if (!wfOn) { slLastDir = slPendDir; solveFail("has no ToF reference and ks conf is low"); }
    } else {                                        // refused (BLOCKED / NOREF / NOSENSOR / OUTGRID) or gave up before moving
      if (++slRefuse > SOLVE_MAX_REFUSE) { solveFail("is stuck (too many refused moves)"); return; }
      const bool retry = !strcmp(r, "NOSENSOR");     // may be one bad window: try once more (NOREF already waited)
      if (retry && !slRetried && !slStopReq) {
        slRetried = true;
        slSeq = mzResultSeq; slWait = true;
        mazeRequest(slPendDir, slPendN, wfOn ? "wf" : "solve");
        return;
      }
      slRetried = false;
      if (slCapGet(mzX, mzY, slPendDir) >= slPendN) slCapSet(mzX, mzY, slPendDir, slPendN - 1);   // 0 = never that way from here
    }
  }
  if (wfOn && WF_CONTINUOUS) {                      // continuous wall following: runs until stopped (no hand-back: no cells)
    if (cwAbortWhy) { static char m[96]; snprintf(m, sizeof m, "wall following stopped: %s", cwAbortWhy); cwAbortWhy = NULL; solveEnd(m); return; }
    if (cw.goal) { cw.goal = false; solveEnd("GOAL reached (rough cell count of the wall follower)"); return; }
    if (slStopReq) { solveEnd("stopped"); return; }
    if (CLOCK_EN && clkRun && clkSec() >= CLOCK_STOP_S) { solveEnd("time up"); return; }
    cwStart();
    return;
  }
  if (slStopReq) { solveEnd((CLOCK_EN && clkRun && clkSec() >= CLOCK_STOP_S) ? "time up" : "stopped"); return; }
  if (mzX == GOAL_X && mzY == GOAL_Y) { solveEnd("GOAL reached"); mazePrint(); return; }
  if (slCmds - slSeg0 >= SOLVE_MAX_CMDS) { solveFail("gave up (command limit)"); return; }
  if (CLOCK_EN && clkRun && clkSec() >= CLOCK_STOP_S) { solveEnd("time up"); return; }
  ffKnownOnly = mzFromSaved && !wfOn;
  ffFlood();
  if (ffKnownOnly && ffDist[mzY][mzX] == FF_UNREACH) {   // no fully known path from here: explore like a new map
    ffKnownOnly = false;
    ffFlood();
    static uint16_t noteCmds = 0xFFFF;
    if (noteCmds != slCmds) { noteCmds = slCmds; Serial.printf("SOLVE (saved map): no known-open path from (%d,%d) to the goal: exploring\n", (int)mzX, (int)mzY); }
  }
  {
    const uint16_t dl = ffDist[mzY][mzX];
    hurryUpdate((dl != FF_UNREACH) ? dl : (uint16_t)(abs(mzX - GOAL_X) + abs(mzY - GOAL_Y)));
    if (dl < slBest) { slBest = dl; slProgT = millis(); }
    if (slMovedOk && !wfOn && dl < slIssueDl) slProgT = millis();   // flood fill: the move went downhill (also backtracking)
    slMovedOk = false;
  }
  if ((uint32_t)(millis() - slProgT) > STUCK_MS) {   // going nowhere for a while: let the other mode try
    static char msg[48];
    snprintf(msg, sizeof msg, "made no progress for %lu s", (unsigned long)(STUCK_MS / 1000));
    solveFail(msg);
    return;
  }
  if (wfOn) {
    if (inGrid(mzX, mzY) && slVisits[mzY][mzX] > WF_MAX_VISITS) { solveFail("is going in circles"); return; }
    wfStep();
    return;
  }
  const uint16_t here = ffDist[mzY][mzX];
  if (here == FF_UNREACH) { solveFail("has no path to the goal (walls seen + moves the ToF gate refused)"); return; }
  int best = -1; long bestKey = 0;
  for (uint8_t d = 0; d < 4; d++) {                 // downhill neighbour; ties: straight on, closer to the goal, fewer visits
    if (ffBlocked(mzX, mzY, d)) continue;
    const int nx = mzX + DIR_DX[d], ny = mzY + DIR_DY[d];
    if (ffDist[ny][nx] + 1 != here) continue;
    const long key = (d == slLastDir ? 0L : 1000000L) + (long)(abs(nx - GOAL_X) + abs(ny - GOAL_Y)) * 1000L + (long)slVisits[ny][nx] * 4L + d;
    if (best < 0 || key < bestKey) { best = d; bestKey = key; }
  }
  if (best < 0) { solveFail("has no downhill move (map inconsistent)"); return; }   // cannot happen: BFS distances are consistent
  const uint8_t d = (uint8_t)best;
  // run length: keep going straight while the next edge is KNOWN open and the flood keeps going downhill
  uint8_t n = 1;
  const uint8_t cap = slCapGet(mzX, mzY, d);
  int cx = mzX + DIR_DX[d], cy = mzY + DIR_DY[d];
  while (n < cap && n < FREE_MAX) {
    if (cx == GOAL_X && cy == GOAL_Y) break;
    // edges known open; the last cell of a 4-cell run may be unknown (the gate looks before the move)
    if (!edgeOpenKnown(cx, cy, d) && !(n == FREE_MAX - 1 && !edgeKnown(cx, cy, d))) break;
    const int nx = cx + DIR_DX[d], ny = cy + DIR_DY[d];
    if (!inGrid(nx, ny) || ffDist[ny][nx] + 1 != ffDist[cy][cx]) break;
    n++; cx = nx; cy = ny;
  }
  if (g_mzDbg) Serial.printf("PLAN at (%d,%d) dist %u -> %c%u\n", (int)mzX, (int)mzY, (unsigned)here, DIR_CH[d], (unsigned)n);
  slPendDir = d; slPendN = n; slLastDir = d;
  slIssueDl = here;
  slSeq = mzResultSeq; slWait = true;
  mazeRequest(d, n, "solve");
}

// tilt kill switch, core 0 side: armed after the start; on limp (core 1 already cut the motors) stop the move and the run
static void tiltService() {
  g_tiltArm = TILT_EN && g_started && g_mpuOk && !g_limp;
  if (!g_limpEvent) return;
  g_limpEvent = 0;
  Serial.printf("LIMP: tilted (pitch %.0f deg): motors off\n", (float)g_limpPitch);
  if (mzState >= M_SENSE_WAIT) mvAbort("ABORT_LIMP", false);
  if (slActive) solveEnd("LIMP (tilted). Short press = continue from this cell (set it back facing N), hold 1.5 s = new start");
}

// ---- RC sticks -> cell moves: flick and release. pitch (fwd stick, CH2) = N/S, roll (strafe stick, CH1) = E/W ----
static float fkPeakX = 0.0f, fkPeakY = 0.0f;
static bool  fkArmed = false;                       // sticks seen centred (with signal) since start / signal loss
static void rcFlick() {
  const uint16_t a = rcRead(RC_CH_STRAFE), b = rcRead(RC_CH_FWD);
  if (!a || !b) { fkArmed = false; fkPeakX = fkPeakY = 0.0f; return; }   // no signal: nothing fires
  if (slActive) { fkArmed = false; fkPeakX = fkPeakY = 0.0f; return; }   // solving: sticks ignored
  const float x = SIGN_STRAFE * rcNorm(a), y = SIGN_FWD * rcNorm(b);
  if (fabsf(x) < RC_FLICK_CENTER && fabsf(y) < RC_FLICK_CENTER) {
    const float px = fabsf(fkPeakX), py = fabsf(fkPeakY), pk = fmaxf(px, py);
    if (fkArmed && pk >= RC_FLICK_MIN) {
      const uint8_t d = (py >= px) ? (fkPeakY > 0.0f ? D_N : D_S) : (fkPeakX > 0.0f ? D_E : D_W);
      mazeRequest(d, (RC_FLICK_N2 && pk >= RC_FLICK_FULL) ? 2 : 1, "rc");
    }
    fkArmed = true;
    fkPeakX = fkPeakY = 0.0f;
    return;
  }
  if (fabsf(x) > fabsf(fkPeakX)) fkPeakX = x;
  if (fabsf(y) > fabsf(fkPeakY)) fkPeakY = y;
}
// MAZE_SECTION_END

// "cy": filter yaw and compass yaw once a second, and how far each has moved since "cy" was sent.
// Leave the robot still: the one that keeps moving is the one that drifts.
static bool     yawCmpOn = false;
static float    yawCmpF0 = 0.0f, yawCmpC0 = 0.0f;
static uint32_t yawCmpT0 = 0, yawCmpTp = 0;
static float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }
static void yawCmpToggle() {
  yawCmpOn = !yawCmpOn;
  if (!yawCmpOn) { Serial.println("cy off"); return; }
  yawCmpF0 = g_yaw; yawCmpC0 = g_compYaw; yawCmpT0 = yawCmpTp = millis();
  Serial.printf("cy on: filter yaw %.1f, compass yaw %.1f (compass %s in the filter, %.0f readings/s). 'cy' again = off\n",
                yawCmpF0, yawCmpC0, g_magUse ? "ON" : "OFF", (float)g_magHz);
}
static void yawCmpPrint() {
  if (!yawCmpOn || millis() - yawCmpTp < 1000) return;
  yawCmpTp = millis();
  const float f = g_yaw, c = g_compYaw, t = (millis() - yawCmpT0) / 1000.0f;
  const float df = wrap180(f - yawCmpF0), dc = wrap180(c - yawCmpC0);
  Serial.printf("YAW %5.0fs | filter %6.1f (%+6.2f) | compass %6.1f (%+6.2f) | compass-filter %+6.1f | loop %+.3f deg/s%s | %.1f uT %.1f C%s\n",
                t, f, df, c, dc, wrap180(c - f), (float)g_hdgCorr,
                g_hdgState == 0 ? " (off)" : g_hdgState == 2 ? " (skipping)" : "", (float)g_magB, (float)g_imuTempC,
                g_magHz < 10.0f ? " | NO COMPASS DATA" : "");
}

// "cmp": compass heading loop state; "cmp <s>" sets its time constant (smaller = more compass), "cmp 0" = off
static void hdgReport() {
  const float tau = HDG_TAU;
  if (tau <= 0.0f) {
    Serial.printf("CMP: heading loop OFF (compass inside Madgwick as before). 'cmp 5' turns it on | gyro drift learned at "
                  "stops %+.4f deg/s, %s\n", (float)g_gzBias, GZB_ON ? "removed" : "not removed");
    return;
  }
  Serial.printf("CMP: heading loop tau %.1f s (error smoothing %.1f s, max %.2f deg/s) | %s | turning %+.3f deg/s "
                "(drift left over after the learned gyro drift) | smoothed compass-filter %+.2f deg\n", tau, HDG_TAU_ERR, HDG_MAX_RATE,
                g_hdgState == 0 ? (g_magUse ? "waiting" : "compass OFF ('m')") : g_hdgState == 1 ? "following the compass" :
                "skipping now", (float)g_hdgCorr, (float)g_hdgErr);
  Serial.printf("  compass used %s | readings used %lu | skipped: wheels driving %lu, turning %lu, tilted %lu, field jump %lu\n",
                HDG_DRIVE ? "always ('cmp drive 0' = only at stops)" : "only with the wheels stopped ('cmp drive 1' = always)",
                (unsigned long)hdgNok, (unsigned long)hdgNwheel, (unsigned long)hdgNturn, (unsigned long)hdgNtilt,
                (unsigned long)hdgNfield);
  Serial.printf("  field avg %.1f uT now %.1f, dip avg %+.1f now %+.1f\n", hdgBref, (float)g_magB, hdgDipRef, (float)g_magDip);
  Serial.printf("  gyro drift learned at stops: %+.4f deg/s (%+.2f deg/min) %s ('cmp bias 0|1')\n", (float)g_gzBias,
                (float)g_gzBias * 60.0f, GZB_ON ? "removed" : "NOT removed");
}
static void hdgCmd(const char *a) {
  while (*a == ' ') a++;
  if (!strncasecmp(a, "drive", 5)) {
    const char *b = a + 5;
    while (*b == ' ') b++;
    if (*b == '0' || *b == '1') HDG_DRIVE = (*b == '1');
    else { Serial.println("usage: cmp drive 0|1   (1 = use the compass while the wheels drive too)"); return; }
  } else if (!strncasecmp(a, "bias", 4)) {
    const char *b = a + 4;
    while (*b == ' ') b++;
    if (*b == '0' || *b == '1') GZB_ON = (*b == '1');
    else { Serial.println("usage: cmp bias 0|1   (1 = learn the gyro drift at stops and remove it)"); return; }
  } else if (*a) {
    char *e; const float t = strtof(a, &e);
    if (e == a || !(t == 0.0f || (t >= 0.5f && t <= 120.0f))) {
      Serial.println("usage: cmp | cmp <s> (0.5..120, smaller = more compass) | cmp 0 (off) | cmp drive 0|1 | cmp bias 0|1"); return;
    }
    HDG_TAU = t;
  }
  hdgReport();
}

// "mag": is the compass in the heading filter, is it giving data, how strong / steady is the field here
static float MAG_EXPECT_UT = 0.0f;                  // local field strength (uT, from a geomagnetic calculator for your place) for
                                                    // the check below; 0 = not checked. Delhi NCR is roughly 47-49 uT
static void magReport() {
  const float hz = g_magHz, B = g_magB, yaw = g_yaw, hdg = g_magHdg;
  float d = hdg - yaw;
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  Serial.printf("MAG: compass %s in the heading filter | QMC %s, %.0f readings/s | field %.1f uT (horizontal %.1f, dip %+.1f deg)\n",
                g_magUse ? "ON" : "OFF ('m' turns it on)", g_qmcOk ? "ok" : "MISSING", hz, B, (float)g_magH, (float)g_magDip);
  Serial.printf("  compass heading %.1f deg (compass yaw, smoothed %.1f) | filter yaw %.1f deg | difference %+.1f deg | hold %s\n",
                hdg, (float)g_compYaw, yaw, d, g_yawHold < 0.0f ? "off" : "on");
  Serial.printf("  raw chip %.1f %.1f %.1f uT | magOff {%.2f, %.2f, %.2f} magScale {%.3f, %.3f, %.3f} magTref %.1f\n",
                (float)g_magRaw[0], (float)g_magRaw[1], (float)g_magRaw[2], magOff[0], magOff[1], magOff[2],
                magScale[0], magScale[1], magScale[2], magTref);
  hdgReport();
  if (!g_qmcOk || hz < 10.0f) Serial.println("  -> NO NEW COMPASS DATA: the filter has no compass, the heading drifts like gyro only");
  else if (!g_magUse) Serial.println("  -> compass OFF: the heading is gyro only and drifts with the gyro bias");
  else if (fabsf(d) > 5.0f) Serial.println("  -> filter yaw and compass disagree by more than 5 deg: still settling, or the field here is disturbed");
  if (MAG_EXPECT_UT > 0.0f) {
    const float off = 100.0f * (B / MAG_EXPECT_UT - 1.0f);
    Serial.printf("  field %+.0f %% from the %.1f uT expected here: %s\n", off, MAG_EXPECT_UT,
                  fabsf(off) <= 10.0f ? "clean" : "disturbed here (steel / magnets / cables nearby) or the calibration is off");
  }
}

static void handleLine(char *s) {
  while (*s == ' ') s++;
  if (!strcasecmp(s, "c")) { g_cmdMagCal = true; Serial.println("OK mag cal toggle"); return; }
  if (!strcasecmp(s, "z")) { g_cmdZero = true;   Serial.println("OK zero altitude"); return; }
  if (!strcasecmp(s, "m")) { g_magUse = !g_magUse; Serial.println(g_magUse ? "OK mag on" : "OK mag off (heading = gyro only, roll / pitch still from the accel)"); return; }
  if (!strcasecmp(s, "mag")) { magReport(); return; }
  if (!strcasecmp(s, "a")) { g_accCmd = 1; return; }
  if (!strcasecmp(s, "n")) {
    if (!g_accActive) { Serial.println("no accel cal running, send 'a' first"); return; }
    g_accCmd = 2; Serial.println("  sampling ~1 s, hold still...");
    return;
  }
  if (!strcasecmp(s, "l")) { g_cmdLevel = true; Serial.println("OK level cal, keep the robot still on a flat surface (~1 s)"); return; }
  if (!strncasecmp(s, "rc", 2)) {
    if (!g_rcMode) { setVelocities(0, 0, 0); mzLastMotion = millis(); }   // stop the manual motion first
    g_rcMode = true;
    Serial.println("OK RC cell moves (position may be stale after manual driving: BOOTSEL or \"reset\" to restart the map)");
    return;
  }
  if (!strncasecmp(s, "vel", 3)) {
    float vv[3]; int nv = 0;
    char *pv = s + 3;
    while (nv < 3) {
      char *end;
      float f = strtof(pv, &end);
      if (end == pv) break;
      vv[nv++] = f;
      pv = end;
      while (*pv == ',' || *pv == ' ') pv++;
    }
    if (nv == 3) {
      g_rcMode = false;
      setVelocities(vv[0], vv[1], vv[2]);
      Serial.printf("OK vel vx=%.2f vy=%.2f vr=%.2f (RC off, send \"rc\" to resume)\n", vv[0], vv[1], vv[2]);
    } else {
      Serial.println("usage: vel vx,vy,vr   (m/s right+, m/s fwd+, deg/s clockwise+)");
    }
    return;
  }
  if (!strncasecmp(s, "hold", 4)) {
    char *end;
    float f = strtof(s + 4, &end);
    if (end != s + 4) setYawHold(f);
    float h = g_yawHold;
    if (h < 0.0f) Serial.println("hold off");
    else Serial.printf("hold %.1f deg\n", h);
    return;
  }
  if (!strncasecmp(s, "auto", 4)) {
    char *end;
    float f = strtof(s + 4, &end);
    if (end != s + 4) g_autoStrafe = (f != 0.0f);
    Serial.println(g_autoStrafe ? "auto strafe on" : "auto strafe off");
    return;
  }
  if (!strncasecmp(s, "pitch", 5)) {                      // pitch | pitch <mm> | pitch auto | pitch clr
    char *p = s + 5;
    while (*p == ' ') p++;
    const bool idle = !slActive && mazeIdle();
    if (*p && !idle) { Serial.println("pitch: only while stopped"); return; }
    if (!PITCH_LEARN && !strncasecmp(p, "auto", 4)) { Serial.println("pitch: measuring is off in the code (PITCH_LEARN false)"); return; }
    if (!strncasecmp(p, "auto", 4)) {
      PITCH_AUTO = true; pitchReset(constrain(CELL_P_MM, PITCH_MIN, PITCH_MAX), PITCH_SIG_SAVED);
    } else if (!strncasecmp(p, "clr", 3)) {
      PITCH_AUTO = PITCH_LEARN; CELL_P_MM = PITCH_DEF; pitchReset(PITCH_DEF, PITCH_SIG_DEF); pitchLogged = CELL_P_MM;
    } else if (*p) {
      char *e; const float f = strtof(p, &e);
      if (e == p || !(f >= 150.0f && f <= 400.0f)) { Serial.println("usage: pitch | pitch <mm> (set by hand) | pitch auto | pitch clr"); return; }
      PITCH_AUTO = false; CELL_P_MM = f; pitchLogged = f;
    }
    if (*p) pitchSave(true);
    if (*p && !PITCH_LEARN) Serial.println("(PITCH_LEARN off: not saved, back to PITCH_FIXED_MM at power-up)");
    Serial.printf("pitch %.1f mm (%s) | fit %.1f +-%.1f mm from %u sums with walls 1+ cells away (%u kept) | C sums F+B %.1f (ccal %.1f)  L+R %.1f (ccal %.1f)\n",
                  CELL_P_MM, PITCH_AUTO ? "auto" : PITCH_LEARN ? "set by hand" : "fixed in code", pitchEst, pitchSig, (unsigned)pitchUsedN, (unsigned)pitchN,
                  pitchCnow(0), pitchCprior(0), pitchCnow(1), pitchCprior(1));
    return;
  }
  if (!strcasecmp(s, "ks clr")) {
    if (slActive || !mazeIdle()) { Serial.println("ks clr: only while stopped (it writes flash)"); return; }
    ksResetAll();
    K_SLIP[D_N] = K_SLIP[D_S] = K_SLIP_FWD_DEF; K_SLIP[D_E] = K_SLIP[D_W] = K_SLIP_STRAFE_DEF;
    for (int i = 0; i < 4; i++) ksNSaved[i] = 0xFFFF;
    ksSave();
    Serial.println("KS learning cleared, K_SLIP back to the values in the code");
    return;
  }
  if (!strncasecmp(s, "ks", 2)) {
    float kv[4]; int nk = 0;
    char *pk = s + 2;
    while (nk < 4) {
      char *end;
      float f = strtof(pk, &end);
      if (end == pk) break;
      kv[nk++] = f;
      pk = end;
      while (*pk == ',' || *pk == ' ') pk++;
    }
    if (nk == 2) {                                          // ks strafe,fwd: E = W = strafe, N = S = fwd
      K_SLIP[D_E] = K_SLIP[D_W] = constrain(kv[0], 0.2f, 1.5f);
      K_SLIP[D_N] = K_SLIP[D_S] = constrain(kv[1], 0.2f, 1.5f);
      ksResetAll();                                         // learning starts again from these
    } else if (nk == 4) {                                   // ks n,e,s,w
      for (int i = 0; i < 4; i++) K_SLIP[i] = constrain(kv[i], 0.2f, 1.5f);
      ksResetAll();
    } else if (nk != 0) {
      Serial.println("usage: ks strafe,fwd  |  ks n,e,s,w   (no args = print)");
      return;
    }
    for (int i = 0; i < 4; i++)
      Serial.printf("ks %s %.3f | learned n %u (+%u rejected) spread %.1f%% conf %.2f\n", KS_NAME[i], (float)K_SLIP[i],
                    (unsigned)ksN[i], (unsigned)ksOut[i], 100.0f * sqrtf(ksVar[i]), ksConf[i]);
    Serial.printf("pos +-%.0f mm (E/W) / %.0f mm (N/S)\n", mzSig[0], mzSig[1]);
    return;
  }
  // ---- maze ----
  if (!strcasecmp(s, "map"))   { mazePrint(); return; }
  if (!strcasecmp(s, "smap"))  { mapPrintSaved(); return; }
  if (!strcasecmp(s, "cy")) { yawCmpToggle(); return; }  // filter yaw vs compass yaw, once a second
  if (!strncasecmp(s, "cmp", 3) && (s[3] == 0 || s[3] == ' ')) { hdgCmd(s + 3); return; }   // compass heading loop
  if (!strcasecmp(s, "itc")) {                            // IMU temperature compensation: state now
    Serial.printf("IMU die %.2f C (gyro cal at %.2f C, accTref %.1f, magTref %.1f, IMU_TREF %.1f) | corrections now: gyro "
                  "%+.4f %+.4f %+.4f deg/s, accel %+.5f %+.5f %+.5f g, mag %+.2f %+.2f %+.2f uT (chip axes)\n",
                  (float)g_imuTempC, gyroCalT, accTref, magTref, IMU_TREF, gyroTcNow[0], gyroTcNow[1], gyroTcNow[2],
                  accTcNow[0], accTcNow[1], accTcNow[2], magTcNow[0], magTcNow[1], magTcNow[2]);
    return;
  }
  if (!strcasecmp(s, "win"))   { mazeWinRequest(1, 0, 0.0f); return; }
  if (!strncasecmp(s, "look", 4)) {                       // look ns | look ew: long look at standstill, print only
    const char *p = s + 4;
    while (*p == ' ') p++;
    const bool ew = (tolower((unsigned char)p[0]) == 'e' || tolower((unsigned char)p[0]) == 'w');
    mazeWinRequest(4, ew ? 1 : 0, 0.0f);
    return;
  }
  if (!strcasecmp(s, "ccal"))  { mazeWinRequest(2, 0, 0.0f); Serial.println("CCAL: robot centred in a closed 4-wall cell, hold still..."); return; }
  if (!strcasecmp(s, "stop"))  { if (slActive) solveEnd("stopped"); mazeStop(); Serial.println("OK stop"); return; }
  if (!strncasecmp(s, "limp", 4)) {
    if (strchr(s, '0')) limpClear();
    Serial.printf("limp %d, tilt check %s, pitch %.1f deg\n", (int)g_limp, g_tiltArm ? "armed" : "off", (float)g_pitch);
    return;
  }
  if (!strncasecmp(s, "fix", 3)) {                        // fix | fix 0/1 | fix ns | fix ew
    char *p = s + 3;
    while (*p == ' ') p++;
    if (*p == '0' || *p == '1') FIX_EN = (*p == '1');
    else if (*p) {
      const char c = (char)toupper((unsigned char)*p);
      if (c != 'N' && c != 'S' && c != 'E' && c != 'W') { Serial.println("usage: fix | fix 0/1 | fix ns | fix ew"); return; }
      if (slActive) { Serial.println("solving: stop first"); return; }
      if (!g_rcMode) { setVelocities(0, 0, 0); mzLastMotion = millis(); g_rcMode = true; }
      wnDone = false;                                     // fresh look (the robot may have been moved by hand)
      fixRequest((c == 'N' || c == 'S') ? 1 : 0, "serial");
      return;
    }
    Serial.printf("re-fix after SUSPECT moves %s (walls up to %d cells on the map)\n", FIX_EN ? "on" : "off", FIX_MAX_CELLS);
    return;
  }
  if (!strncasecmp(s, "wf", 2)) {                         // wf | wf 0/1 | wf l/r
    char *p = s + 2;
    while (*p == ' ') p++;
    const char c = (char)toupper((unsigned char)*p);
    if (c == '0') wfOn = false;
    else if (c == '1') { if (!wfOn) { wfOn = true; wfDir = (slLastDir < 4) ? slLastDir : D_N; } }
    else if (c == 'L' || c == 'R') WF_RIGHT = (c == 'R');
    else if (c) { Serial.println("usage: wf | wf 0/1 | wf l/r"); return; }
    Serial.printf("wall follow %s (%s hand, %s); last resort when the flood fill cannot go on%s%s\n", wfOn ? "ON" : "off",
                  WF_RIGHT ? "right" : "left", WF_CONTINUOUS ? "continuous" : "cell by cell", WF_AT_NOREF ? ", and at NOREF with low ks conf" : "", WF_EN ? "" : " (WF_EN false: never)");
    return;
  }
  if (!strncasecmp(s, "prec", 4) || !strncasecmp(s, "edge", 4)) {   // prec 0/1 (long look) | edge 0/1 (side openings)
    const bool pr = (tolower((unsigned char)s[0]) == 'p');
    char *p = s + 4;
    while (*p == ' ') p++;
    if (*p == '0' || *p == '1') { if (pr) PREC_EN = (*p == '1'); else EDGE_EN = (*p == '1'); }
    Serial.printf("long look (no ToF reference: axis sensors to long-range high-accuracy mode) %s | side openings as position marks %s\n",
                  PREC_EN ? "on" : "off", EDGE_EN ? "on" : "off");
    Serial.printf("side edges: cone extra %.1f mm learned from %u edges on ToF moves (%s), edge = post face %+.1f mm\n",
                  edgeBiasN ? edgeBiasSum / edgeBiasN : 0.0f, (unsigned)edgeBiasN, edgeBiasN >= EDGE_BIAS_MIN_N ? "in use" : "not yet used",
                  edgeBias());
    return;
  }
  if (!strncasecmp(s, "clock", 5)) {                      // clock | clock 0/1
    char *p = s + 5;
    while (*p == ' ') p++;
    if (*p == '0' || *p == '1') CLOCK_EN = (*p == '1');
    Serial.printf("clock %s: %s %.1f s of %.0f (stops at %.0f), hurry level %u, %lu cells driven\n", CLOCK_EN ? "on" : "off",
                  clkRun ? "running" : "not started", clkSec(), CLOCK_RUN_S, CLOCK_STOP_S, (unsigned)g_hurry, (unsigned long)mzCells);
    return;
  }
  if (!strncasecmp(s, "yaw", 3) || !strncasecmp(s, "ang", 3)) {   // yaw kp,ki,kd (rate loop) | ang kp,ki,kd (heading loop)
    const bool yaw = (tolower((unsigned char)s[0]) == 'y');
    float kv[3]; int nk = 0;
    char *pk = s + 3;
    while (nk < 3) {
      char *end;
      float f = strtof(pk, &end);
      if (end == pk) break;
      kv[nk++] = f;
      pk = end;
      while (*pk == ',' || *pk == ' ') pk++;
    }
    if (nk == 3) {
      if (yaw) { YAW_KP = constrain(kv[0], 0.0f, 20.0f); YAW_KI = constrain(kv[1], 0.0f, 50.0f); YAW_KD = constrain(kv[2], 0.0f, 0.5f); }
      else     { ANG_KP = constrain(kv[0], 0.0f, 50.0f); ANG_KI = constrain(kv[1], 0.0f, 50.0f); ANG_KD = constrain(kv[2], 0.0f, 2.0f); }
    } else if (nk != 0) { Serial.println("usage: yaw kp,ki,kd | ang kp,ki,kd   (no args = print)"); return; }
    Serial.printf("yaw rate loop kp=%.3f ki=%.3f kd=%.4f | heading loop kp=%.3f ki=%.3f kd=%.4f\n", YAW_KP, YAW_KI, YAW_KD, ANG_KP, ANG_KI, ANG_KD);
    return;
  }
  if (!strcasecmp(s, "solve")) { if (slActive) solveStopRequest(); else solveStart(); return; }
  if (!strncasecmp(s, "goal", 4)) {
    char *e1, *e2;
    long gx = strtol(s + 4, &e1, 10), gy = strtol(e1, &e2, 10);
    if (e1 != s + 4 && e2 != e1) {
      if (inGrid((int)gx, (int)gy)) { GOAL_X = (int8_t)gx; GOAL_Y = (int8_t)gy; }
      else Serial.printf("goal must be inside the %dx%d grid (x 0..%d, y 0..%d)\n", gW, gH, gW - 1, gH - 1);
    }
    Serial.printf("goal (%d,%d)\n", (int)GOAL_X, (int)GOAL_Y);
    return;
  }
  if (!strcasecmp(s, "reset")) {
    if (slActive) solveEnd("stopped");
    mazeStop();
    limpClear();
    setYawHold(g_yaw);                                    // new start: N = current forward
    mazeReset(false);
    Serial.println("OK map cleared, position = start, heading captured");
    return;
  }
  if (!strncasecmp(s, "go", 2)) {                         // go N 2  -> same as an RC flick (n = 1..4) ("goal" is handled above)
    if (slActive) { Serial.println("solving: press BOOTSEL or send \"solve\" / \"stop\" first"); return; }
    char *p = s + 2;
    while (*p == ' ') p++;
    const char *dirs = "NESW";
    const char *hit = (*p) ? strchr(dirs, toupper((unsigned char)*p)) : NULL;
    if (!hit) { Serial.println("usage: go N|E|S|W [n]   (n = 1..4)"); return; }
    long n = strtol(p + 1, NULL, 10);
    if (n < 1) n = 1;
    if (!g_rcMode) { setVelocities(0, 0, 0); mzLastMotion = millis(); g_rcMode = true; }
    mazeRequest((uint8_t)(hit - dirs), (uint8_t)constrain(n, 1L, (long)FREE_MAX), "serial");
    return;
  }
  if (!strncasecmp(s, "tcal", 4)) {                       // tcal | tcal i mm | tcal i fit | tcal i clr   (i: 0 F, 1 B, 2 L, 3 R)
    char *p = s + 4, *end;
    while (*p == ' ') p++;
    if (!*p) { tcalPrint(); return; }
    long i = strtol(p, &end, 10);
    if (end == p || i < 0 || i > 3) { Serial.println("usage: tcal i mm | tcal i fit | tcal i clr   (i: 0 front, 1 back, 2 left, 3 right)"); return; }
    p = end;
    while (*p == ' ' || *p == ',') p++;
    if (!strncasecmp(p, "fit", 3)) { tcalFit((uint8_t)i); return; }
    if (!strncasecmp(p, "clr", 3)) { tcN[i] = 0; Serial.printf("TCAL %c points cleared\n", SENSOR_CH[i]); return; }
    float mm = strtof(p, &end);
    if (end == p || mm <= 0.0f) { Serial.println("usage: tcal i mm   (true distance sensor face -> wall, from the ruler)"); return; }
    mazeWinRequest(3, (uint8_t)i, mm);
    return;
  }
  if (!strncasecmp(s, "tel", 3))   { char *e; float f = strtof(s + 3, &e); if (e != s + 3) g_telOn = (f != 0.0f); Serial.println(g_telOn ? "telemetry on" : "telemetry off"); return; }
  if (!strncasecmp(s, "mzdbg", 5)) { char *e; float f = strtof(s + 5, &e); if (e != s + 5) g_mzDbg = (f != 0.0f); Serial.println(g_mzDbg ? "drive debug on" : "drive debug off"); return; }
  if (!strncasecmp(s, "mv", 2)) {                         // mv kp,vmax,vcreep[,acc[,vmaxEW[,dec[,lag]]]]
    float kv[7]; int nk = 0;
    char *pk = s + 2;
    while (nk < 7) {
      char *end;
      float f = strtof(pk, &end);
      if (end == pk) break;
      kv[nk++] = f;
      pk = end;
      while (*pk == ',' || *pk == ' ') pk++;
    }
    if (nk >= 3) {
      MV_KP = constrain(kv[0], 0.5f, 20.0f);
      MV_VMAX = constrain(kv[1], 0.05f, 1.0f);
      MV_VCREEP = constrain(kv[2], 0.0f, MV_VMAX);
      if (nk >= 4) MV_ACC = constrain(kv[3], 0.2f, 10.0f);
      if (nk >= 5) MV_VMAX_EW = constrain(kv[4], 0.05f, 1.0f);
      if (nk >= 6) MV_DEC = constrain(kv[5], 0.2f, 10.0f);
      if (nk >= 7) MV_LAG_MS = constrain(kv[6], 0.0f, 200.0f);
    } else if (nk != 0) {
      Serial.println("usage: mv kp,vmax,vcreep[,acc[,vmaxEW[,dec[,lag]]]]   (no args = print)");
      return;
    }
    Serial.printf("mv kp=%.2f vmax=%.3f vcreep=%.3f acc=%.2f vmaxEW=%.3f dec=%.2f lag=%.0f\n", MV_KP, MV_VMAX, MV_VCREEP, MV_ACC, MV_VMAX_EW, MV_DEC, MV_LAG_MS);
    return;
  }
  if (!strncasecmp(s, "rpm", 3)) s += 3;
  float v[4]; int n = 0;
  char *p = s;
  while (n < 4) {
    char *end;
    float f = strtof(p, &end);
    if (end == p) break;
    v[n++] = f;
    p = end;
    while (*p == ',' || *p == ' ') p++;
  }
  if (n == 4) {
    g_rcMode = false;
    motorSetAll(v[0], v[1], v[2], v[3]);
    Serial.printf("OK set %.0f %.0f %.0f %.0f (RC off, send \"rc\" to resume)\n", v[0], v[1], v[2], v[3]);
  } else {
    Serial.println("usage: rpm a,b,c,d   (FL,FR,BL,BR; signed, +-500)  |  rc  |  vel vx,vy,vr  |  hold deg (-1 = off)  |  auto 0/1  |  c (mag cal)  |  a/n (accel 6-pos cal)  |  l (level)  |  z (zero alt)");
    Serial.println("maze: solve  |  goal x y  |  go N|E|S|W [n]  |  stop  |  map  |  smap  |  win  |  reset  |  ccal  |  tcal i mm / tcal i fit / tcal i clr  |  mv kp,vmax,vcreep[,acc[,vmaxEW[,dec[,lag]]]]  |  itc  |  mag  |  cy  |  cmp [s | drive 0/1 | bias 0/1]  |  ks [clr | strafe,fwd | n,e,s,w]  |  pitch [mm | auto | clr]  |  prec 0/1  |  edge 0/1  |  look ns/ew  |  limp [0]  |  fix [0/1|ns|ew]  |  wf [0/1|l|r]  |  clock [0/1]  |  yaw kp,ki,kd  |  ang kp,ki,kd  |  tel 0/1  |  mzdbg 0/1");
  }
}

void setup() {
  Serial.begin(115200);
  rcInit();                    // RC pin interrupts live on core 0 only
  EEPROM.begin(EE_SIZE);       // ks at 0, pitch at 128, map at 256
  ksLoad();
  pitchLoad();
}

// ---- map choice at power-up (1st BOOTSEL press): robot tilted nose down = saved map, nose up / level = new map ----
static const float MAP_TILT_DEG    = 20.0f;         // map choice: |pitch| beyond this = tilted
static const float ORIENT_TILT_DEG = 25.0f;         // orientation: the tilt must be at least this ...
static const float ORIENT_RATIO    = 0.5f;          // ... and the other axis at most this share of it (a clear roll or pitch)
static uint8_t  g_bootStage = 0;                    // 0 = orientation press, 1 = map choice press, 2 = start press
static bool     g_useSaved = false;                 // the choice: start on the saved map
static uint32_t ledFlashT = 0;                      // 5 fast LED blinks (unclear orientation / choices cleared) from here
static void setOrientation(bool swap) {             // grid, start and goal of the chosen orientation; the map in memory is cleared
  gSwap = swap;
  gW = swap ? MAZE_H : MAZE_W;           gH = swap ? MAZE_W : MAZE_H;
  START_X = swap ? START_CELL_Y : START_CELL_X; START_Y = swap ? START_CELL_X : START_CELL_Y;
  GOAL_X = swap ? GOAL_CELL_Y : GOAL_CELL_X;    GOAL_Y = swap ? GOAL_CELL_X : GOAL_CELL_Y;
  mzX = START_X; mzY = START_Y;
  memset(maze, 0, sizeof(maze)); memset(mzOpen, 0, sizeof(mzOpen)); memset(mzSeen, 0, sizeof(mzSeen));
}
static bool orientChoice(float roll, float pitch) { // 1st press: rolled = as in MAZE SETTINGS, pitched = swapped
  const float r = fabsf(roll), p = fabsf(pitch);
  const bool isRoll = r >= ORIENT_TILT_DEG && p <= ORIENT_RATIO * r;
  const bool isPitch = p >= ORIENT_TILT_DEG && r <= ORIENT_RATIO * p;
  if (!isRoll && !isPitch) {
    Serial.printf("ORIENTATION: not clear (roll %.0f deg, pitch %.0f deg), 5 fast blinks: tip the robot clearly to one side "
                  "(roll) or nose up / down (pitch), about 30-45 deg, and press again\n", roll, pitch);
    return false;
  }
  setOrientation(isPitch);
  Serial.printf("ORIENTATION: %s (roll %.0f deg, pitch %.0f deg) -> %d cells across (left-right) x %d forward%s, start (%d,%d), "
                "goal (%d,%d). LED: %s. Next press = map choice (nose down = saved map, level / nose up = new map)\n",
                isPitch ? "pitched" : "rolled", roll, pitch, (int)gW, (int)gH, isPitch ? " (swapped)" : " (as in the code)",
                (int)START_X, (int)START_Y, (int)GOAL_X, (int)GOAL_Y, isPitch ? "2 blinks" : "1 blink");
  return true;
}
static void bootRestart() {                         // BOOTSEL held before the start: back to the orientation press
  g_bootStage = 0; g_useSaved = false;
  setOrientation(false);
  ledFlashT = millis() | 1u;
  Serial.println("BOOTSEL held: choices cleared (5 fast blinks). 1st press = orientation again");
}
static void mapChoice(float pitch) {
  const float p = -pitch;                           // IMU sign flipped on this robot: p is nose up +
  if (p < -MAP_TILT_DEG) {
    g_useSaved = mapLoad();
    if (g_useSaved) Serial.printf("MAP CHOICE: nose down (pitch %.0f deg) -> saved map loaded (%u cells visited), LED on. "
                                  "Robot on the start cell facing N, level: press BOOTSEL to start\n", p, (unsigned)mapBuf.cells);
    else Serial.printf("MAP CHOICE: nose down (pitch %.0f deg), but no saved map for this orientation (nothing saved, or saved "
                       "for the other orientation) -> new map, LED blinks. Press BOOTSEL to start\n", p);
  } else {
    g_useSaved = false;
    memset(maze, 0, sizeof(maze)); memset(mzOpen, 0, sizeof(mzOpen)); memset(mzSeen, 0, sizeof(mzSeen));
    mapErase();                                     // robot in your hand, not driving: flash write is fine
    Serial.printf("MAP CHOICE: %s (pitch %.0f deg) -> new map, LED blinks. Robot on the start cell facing N, level: press BOOTSEL "
                  "to start\n", (p > MAP_TILT_DEG) ? "nose up" : "level", p);
  }
}
static void bootLed() {                             // before the start (core 1 has finished with the LED: sensors ready)
  const uint32_t now = millis();
  bool on = false;
  if (ledFlashT && (uint32_t)(now - ledFlashT) < 1000) on = !(((now - ledFlashT) / 100) & 1);   // 5 fast blinks
  else {
    ledFlashT = 0;
    if (g_bootStage == 1) {                         // orientation chosen: 1 blink (rolled) / 2 blinks (pitched) every 1.5 s
      const uint32_t ph = now % 1500;
      on = ph < (gSwap ? 600u : 300u) && (ph % 300) < 150;
    } else if (g_bootStage == 2) on = g_useSaved || ((now / 250) & 1);   // map chosen: on = saved map, blinking = new map
  }
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}
// messages of the IMU calibrations running on core 1 (c / a / n / l): before and after the start
static void calEvents() {
  uint8_t calEv = g_calEvent;
  if (calEv) {
    g_calEvent = 0;
    if (calEv == 1) Serial.println("MAG CAL: rotate through all orientations for ~25 s ('c' again to stop)");
    else Serial.printf("MAG CAL done. magOff = {%.2f, %.2f, %.2f}; magScale = {%.3f, %.3f, %.3f}; magTref = %.1f;\n",
                       magOff[0], magOff[1], magOff[2], magScale[0], magScale[1], magScale[2], magTref);
  }

  uint8_t accEv = g_accEvent;
  if (accEv) {
    g_accEvent = 0;
    uint8_t st = g_accStep;
    if (accEv == 1) Serial.println("ACC CAL: 6 positions, motors off, keep still. 'n' = capture position, 'a' = abort");
    if (accEv == 2 || accEv == 4) Serial.printf("  captured, avg g = {%.3f, %.3f, %.3f}\n", (float)accLast[0], (float)accLast[1], (float)accLast[2]);
    if (accEv == 3) Serial.printf("  REJECTED (moved, or wrong orientation), avg g = {%.3f, %.3f, %.3f} -> repeat this position\n",
                                  (float)accLast[0], (float)accLast[1], (float)accLast[2]);
    if (accEv == 5) Serial.println("ACC CAL aborted");
    if (accEv <= 3) Serial.printf("[%u/6] place robot: %s, then send 'n'\n", (unsigned)(st + 1), ACC_PROMPT[st]);
    if (accEv == 4) Serial.printf("ACC CAL done (active now). accOff = {%.4f, %.4f, %.4f}; accScale = {%.4f, %.4f, %.4f}; accTref = %.1f;\n",
                                  accOff[0], accOff[1], accOff[2], accScale[0], accScale[1], accScale[2], accTref);
  }
  if (g_lvlEvent) {
    g_lvlEvent = 0;
    Serial.printf("LEVEL done (active now). rollTrim = %.2f; pitchTrim = %.2f;\n", rollTrim, pitchTrim);
  }
}
// before the start only commands that print, set the goal or run an IMU calibration are taken: nothing can move the robot yet
static void preStartLine(char *s) {
  while (*s == ' ') s++;
  static const char *const ok[] = { "map", "smap", "c", "a", "n", "l", "z", "m", "mag", "itc", "cy" };
  for (const char *c : ok) if (!strcasecmp(s, c)) { handleLine(s); return; }
  if (!strncasecmp(s, "goal", 4) || (!strncasecmp(s, "cmp", 3) && (s[3] == 0 || s[3] == ' '))) { handleLine(s); return; }
  Serial.printf("not started yet (BOOTSEL: %s). Before the start only: map, smap, goal, c, a, n, l, z, m, mag, itc, cy, cmp\n",
                g_bootStage == 0 ? "1st press = orientation, 2nd = map choice, 3rd = start" :
                g_bootStage == 1 ? "next press = map choice, then start" : "next press = start");
}
static void serialPoll() {
  static char buf[64];
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { buf[len] = 0; if (g_started) handleLine(buf); else preStartLine(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }
}

void loop() {
  // Wait until IMU/sensors are ready, do nothing until button press
  static bool btnPrev = false;
  static uint32_t tBtn = 0;
  static uint32_t tDown = 0;                      // when the current press began
  static bool btnUsed = false;                    // the current press already acted (start / stop / long press)
  if (!g_started) {
    serialPoll();                                 // map / smap / goal and the IMU calibrations only
    calEvents();
    yawCmpPrint();
    static float pressRoll = 0.0f, pressPitch = 0.0f;   // tilt at the moment the button went down
    if (g_sensorsReady && g_imuSeq > 0) bootLed();
    if (g_sensorsReady && g_imuSeq > 0 && (millis() - tBtn >= 50)) {
      tBtn = millis();
      bool b = BOOTSEL;   // or digitalRead(YOUR_BTN_PIN) == LOW
      if (b && !btnPrev) { tDown = millis(); btnUsed = false; pressRoll = g_roll; pressPitch = g_pitch; }
      if (b && btnPrev && !btnUsed && g_bootStage > 0 && millis() - tDown >= LONG_PRESS_MS) {   // held: choices cleared
        btnUsed = true;
        bootRestart();
      }
      if (!b && btnPrev && !btnUsed) {            // released: act
        if (g_bootStage == 0) {                   // 1st press: orientation by roll / pitch
          if (orientChoice(pressRoll, pressPitch)) g_bootStage = 1;
          else ledFlashT = millis() | 1u;
        } else if (g_bootStage == 1) {            // 2nd press: map choice by nose down / level
          mapChoice(pressPitch);
          g_bootStage = 2;
        } else {                                  // 3rd press: start (robot level and still on the start cell)
          digitalWrite(LED_BUILTIN, LOW);
          setYawHold(g_yaw);      // capture heading now
          g_started = true;
          g_posX=0.0f;
          g_posY=0.0f;
          setVelocities(0.0f, 0.0f, 0.0f);
          mazeReset(g_useSaved);  // position = start cell, map = saved (choice) or empty, start cell walls recorded (keep still)
          solveStart();           // flood fill to the goal (starts once the start cell is recorded)
        }
        btnUsed = true;
      }
      btnPrev = b;
    }
    return;   // stay idle/limp while waiting for the button press
  }
  serialPoll();

  // sensor status / events coming from core 1 (core 1 never prints)
  static bool sensorsReported = false;
  if (!sensorsReported && g_sensorsReady) {
    sensorsReported = true;
    Serial.printf("SENSORS: MPU %s (WHO_AM_I 0x%02X) | QMC %s (ID 0x%02X) | BMP180 %s | ToF found 0x%X (bit0=dist1 .. bit3=dist4)\n",
                  g_mpuOk ? "ok" : "MISSING", (unsigned)g_mpuWho, g_qmcOk ? "ok" : "MISSING", (unsigned)g_qmcId,
                  g_bmpOk ? "ok" : "MISSING", (unsigned)g_tofMask);
    bool tcOn = false;
    for (int i = 0; i < 3; i++) if (GYRO_TC1[i] != 0.0f || GYRO_TC2[i] != 0.0f || ACC_TC1[i] != 0.0f || ACC_TC2[i] != 0.0f || MAG_TC1[i] != 0.0f) tcOn = true;
    Serial.printf("IMU temperature: die %.1f C, gyro calibrated at %.1f C, temperature compensation %s\n", (float)g_imuTempC, gyroCalT,
                  tcOn ? "on" : "off (all coefficients 0)");
    magReport();
    Serial.printf("KS: N %.3f (n %u, conf %.2f)  E %.3f (n %u, conf %.2f)  S %.3f (n %u, conf %.2f)  W %.3f (n %u, conf %.2f)\n",
                  (float)K_SLIP[0], (unsigned)ksN[0], ksConf[0], (float)K_SLIP[1], (unsigned)ksN[1], ksConf[1],
                  (float)K_SLIP[2], (unsigned)ksN[2], ksConf[2], (float)K_SLIP[3], (unsigned)ksN[3], ksConf[3]);
  }
  calEvents();                                    // mag / accel / level calibration messages
  yawCmpPrint();                                  // "cy": filter yaw vs compass yaw

  // RC flicks -> cell moves (pitch = N/S, roll = E/W)
  static uint32_t tRc = 0;
  if (g_rcMode && millis() - tRc >= RC_UPDATE_MS) {
    tRc = millis();
    rcFlick();
  }

  tiltService();
  mazeTask();
  solveStep();
  solveTimeCheck();
  // a run ended: save ks, pitch and its map once the robot has stood still a moment (never while driving); then 3 quick
  // LED blinks = saved, safe to power off
  static uint32_t tSaved = 0;
  if (mapSavePending && !slActive && (g_limp || (mazeIdle() && (uint32_t)(millis() - mzLastMotion) >= SAVE_STILL_MS))) {
    storeAll();
    tSaved = millis() | 1u;
  }
  if (tSaved) {
    const uint32_t e = millis() - tSaved;
    if (slActive) tSaved = 0;                       // a new run took over the LED
    else if (e < 600) digitalWrite(LED_BUILTIN, ((e / 100) & 1) ? LOW : HIGH);
    else { digitalWrite(LED_BUILTIN, LOW); tSaved = 0; }
  }

  // BOOTSEL: polled only while stopped (not solving, no move running): reading it briefly halts core 1. To stop a run,
  // tilt the robot past 60 deg pitch (limp), or send "stop". While stopped: short press = solve from here (map kept),
  // hold LONG_PRESS_MS = new start (heading captured, map cleared, position = start cell)
  if (!slActive && mazeIdle() && millis() - tBtn >= 50) {
    tBtn = millis();
    bool b = BOOTSEL;
    if (b && !btnPrev) { tDown = millis(); btnUsed = false; }
    if (b && btnPrev && !btnUsed && millis() - tDown >= LONG_PRESS_MS) {
      btnUsed = true;
      limpClear();
      setYawHold(g_yaw);
      mazeReset(false);
      Serial.println("BOOTSEL (long): new start, map cleared, heading captured. Short press = solve");
    }
    if (!b && btnPrev && !btnUsed) {              // short press released while stopped: solve from here (map kept)
      if (mazeIdle()) solveStart();
      else Serial.println("BOOTSEL: busy (start cell still being recorded), press again");
    }
    btnPrev = b;
  }

#if TELEMETRY_MS
  static uint32_t tPrint = 0;
  static uint32_t lastLidarSeq = 0;
  static bool     lidarRateInit = false;
  static float    lidarRateHz = 0.0f;

  if (g_telOn && millis() - tPrint >= TELEMETRY_MS) {
    uint32_t now = millis();
    uint32_t dtMs = now - tPrint;
    uint32_t seqNow = g_lidarSeq;

    if (!lidarRateInit) {
      lidarRateInit = true;
      lidarRateHz = 0.0f;
    } else if (dtMs > 0) {
      uint32_t dSeq = seqNow - lastLidarSeq;
      lidarRateHz = (dSeq * 1000.0f) / (float)dtMs;
    }

    lastLidarSeq = seqNow;
    tPrint = now;

    Serial.printf("sp1:%.0f,sp2:%.0f,sp3:%.0f,sp4:%.0f,rpm1:%.1f,rpm2:%.1f,rpm3:%.1f,rpm4:%.1f,hz:%lu,"
                  "roll:%.1f,pitch:%.1f,yaw:%.1f,cyaw:%.1f,ax:%.2f,ay:%.2f,az:%.2f,lx:%.2f,ly:%.2f,lz:%.2f,"
                  "alt:%.2f,vz:%.2f,temp:%.1f,pa:%.0f,d1:%d,d2:%d,d3:%d,d4:%d,tof_hz:%.1f,"
                  "odox:%.1f,odoy:%.1f,kn:%.3f,ke:%.3f,ks:%.3f,kw:%.3f,cn:%.2f,ce:%.2f,cs:%.2f,cw:%.2f,itemp:%.2f,"
                  "mb:%.1f,mdip:%.1f,mhdg:%.1f,mhz:%.0f,magon:%d,hcor:%.3f,herr:%.2f,gzb:%.4f\n",
                  (float)g_setpoint[0], (float)g_setpoint[1], (float)g_setpoint[2], (float)g_setpoint[3],
                  (float)g_measured[0], (float)g_measured[1], (float)g_measured[2], (float)g_measured[3], (unsigned long)loopHz,
                  (float)g_roll, (float)g_pitch, (float)g_yaw, (float)g_compYaw,      // cyaw = compass only (no gyro)
                  (float)g_acc[0], (float)g_acc[1], (float)g_acc[2],
                  (float)g_lin[0], (float)g_lin[1], (float)g_lin[2],
                  (float)g_alt, (float)g_vz, (float)g_tempC, (float)g_pressPa,
                  (int)g_lidar[0], (int)g_lidar[1], (int)g_lidar[2], (int)g_lidar[3],
                  lidarRateHz,
                  (float)g_odoX, (float)g_odoY,                       // wheel odometry (mm): x = right (E), y = forward (N)
                  (float)K_SLIP[0], (float)K_SLIP[1], (float)K_SLIP[2], (float)K_SLIP[3],   // ks in use per direction N/E/S/W
                  ksConf[0], ksConf[1], ksConf[2], ksConf[3],                               // learned confidence 0..1
                  (float)g_imuTempC,                                                        // MPU die temperature (C)
                  (float)g_magB, (float)g_magDip, (float)g_magHdg, (float)g_magHz, g_magUse ? 1 : 0,
                  (float)g_hdgCorr, (float)g_hdgErr, (float)g_gzBias);                     // heading loop deg/s, deg; gyro drift deg/s   // compass: field uT, dip, heading, rate
  }
#endif
}