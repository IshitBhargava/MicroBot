// 4-motor closed-loop RPM controller, RP2040 (arduino-pico / Earle Philhower core)
// + RC PWM input -> one-cell moves (ToF referenced) for a mecanum maze robot
//
//   core 0: setup()/loop()   -> serial input + RC read (ISRs) -> move requests + telemetry print
//   core 1: setup1()/loop1() -> PIO encoders + mecanum velocity layer (setVelocities) + PID + PWM/direction pins
//                               + GY-87 AHRS + 4x VL53L0X (I2C0, GP0/GP1), run in the idle time between PID ticks
//
// RUN FLOW:
//   power on -> 5 s wait -> gyro calibration (LED on, keep still) -> LED off
//   BOOTSEL press #1 -> current heading = maze N (held during moves), RC sticks enabled. Robot does NOTHING until a stick command.
//   stick flick (pitch up N / down S, roll right E / left W) -> one cell move, ToF referenced, then full stop.
//   idle = full stop: no yaw hold, no strafe/front/back hold, wheels just brake.
//   BOOTSEL press #2 -> stop, sticks disabled.
//
// Side centring (while a move is running only): the perpendicular ToF pair is combined with weights 1/d^3,
// so the nearer wall dominates heavily. Axis comes from the MOVE direction, not from the commanded velocity.
//
// Easy API (callable from core 0, or anywhere):
//   motorSetRPM(m, rpm)         m = 0..3  (FL, FR, BL, BR), rpm signed, +CW / -CCW
//   motorSetAll(a, b, c, d)
//   motorGetRPM(m)             filtered measured rpm
//   setVelocities(vx, vy, vr)  body velocity target: vx strafe right (m/s), vy forward (m/s), vr rotation clockwise (deg/s).
//   setYawHold(deg)            -1 = no hold, 0..359 = hold this heading in the earth frame (clockwise from north).
//   velocityGet(i)             i = 0..2 -> measured vx, vy (m/s), vr (deg/s) from wheel encoders
//   rcRead(ch)                 RC pulse width in us (0 = no signal)
//   lidarGet(i)                i = 0..3 -> dist1..dist4 in mm, -1 = no valid reading
//
// Serial (115200):  "rpm 100,200,300,400" -> manual wheel rpm (RC control off)
//                   "rc"                  -> back to RC control
//                   "vel 0.2,0,0"         -> vx,vy (m/s), vr (deg/s) via setVelocities (RC control off)
//                   "mv N 1" / "mvm N 0.2"-> one-off ToF move in cells / metres
//                   "cen"                 -> robot centred by hand in a closed cell: store the 4 ToF readings as centred distances
//                   "hold 90"             -> hold heading 90 deg ("hold -1" = off, "hold" = print)
//                   "auto 1" / "auto 0"   -> side-lidar auto strafe on / off ("auto" = print)
//                   "c"                   -> start/stop magnetometer calibration (rotate in all directions)
//                   "a" / "n"             -> 6-position accelerometer calibration
//                   "l"                   -> level calibration
//                   "z"                   -> re-zero baro altitude

#include <Arduino.h>
#include <strings.h>
#include "hardware/pio.h"
#include <Wire.h>
#include <math.h>
#include <VL53L0X.h>               // "VL53L0X" by Pololu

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
#define RC_UPDATE_MS 20            // RC update rate (50 Hz)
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

static const float COUNTS_PER_REV   = 672.0f;     // x4 decoding -> counts per OUTPUT-shaft rev = encoder PPR * 4 * gear ratio = 3 * 4 * 24
static const float RPM_MAX          = 520.0f;     // motor limits
static const float MIN_DUTY         = 45.0f;      // duty (of 255) where the motor starts to move
static const float RPM_FILT_ALPHA   = 0.3f;       // measured-rpm EMA (1 = no filter)
static const float INTEG_LIM        = 80.0f;      // max duty contribution of I term
static const float DRIVE_MAX_RPM    = 450.0f;     // max duty to use when driving
static const float BRAKE_DUTY       = 255.0f;     // brake strength when setpoint = 0 (0 = coast)
static const float BRAKE_MARGIN_RPM = 20.0f;      // brake when measured speed exceeds setpoint by this much (same direction)
static const float WHEEL_RADIUS_M   = 0.030f;     // wheel radius (m)
static const float ROBOT_LX_M       = 0.0375f;    // HALF the distance between front and rear axles (m)
static const float ROBOT_LY_M       = 0.05f;      // HALF the distance between left and right wheel centres (m)
static const float YAW_I_LIM        = 135.0f;     // max deg/s contribution of the I term
static const float WALL_HOLD_MM     = 85.0f;      // distance kept from the wall when only one side wall is seen
static const float STRAFE_AUTO_MAX  = 0.40f;      // m/s max auto strafe
static const float STRAFE_DB_MM     = 3.0f;       // mm: error deadband (lidar noise), no strafe command inside it
static const float WALL_HOLD_FB_MM  = 60.0f;      // same as WALL_HOLD_MM, for the front/back pair (used while strafing)
static const float LIDAR_EMA_ALPHA  = 0.4f;       // EMA on each valid ToF sample (1 = no filter)
static const float LIDAR_F_CAP_MM   = 100.0f;     // samples clipped to this before the EMA (out-of-range values like 8190 would drag it)
static const float ANG_DB_IN        = 0.4f;       // deg: heading error below this (and nothing commanded) -> brake, stop driving the wheels
static const float ANG_DB_OUT       = 1.0f;       // deg: heading error above this -> angle loop takes over again

// distance-controlled moves: "mv N|E|S|W cells" / "mvm N|E|S|W metres"   (N = forward, E = right, S = back, W = left)
// ToF only, no odometry: s = progress derived from the ahead/behind ToF vs. the reference taken before the move.
static const float MV_VMAX          = 0.25f;   // m/s max speed during a move (no accel limiter: it steps straight to this)
static const float MV_VMIN          = 0.05f;   // m/s creep speed near the target (below this the wheels stall)
static const float MV_KP            = 4.0f;    // 1/s: speed = MV_KP * remaining distance (this is the braking)
static const float MV_TOL_M         = 0.003f;  // m: done when within this of the target
static const int   MV_WALL_RANGE_MM = 400;     // wall-ahead stop is used when the ahead ToF reads below this
static const uint32_t MV_TIMEOUT_MS = 8000;
static volatile float g_cellPitch   = 0.225f;  // fixed cell pitch, set manually with the "pitch" command
static const float MV_LIDAR_K      = 0.8f;    // how much of each new ToF sample is blended into the move position (1 = trust ToF fully)
static const uint8_t MV_REF_N      = 6;       // ToF samples averaged per sensor before a move (6 = ~120 ms at 50 Hz)
static const uint16_t MV_SETTLE_MS = 500;     // stand still this long after a move, average the ToFs, correct if needed
static const float MV_FIX_TOL_M    = 0.01f;  // m: correct if the averaged ToF says we are further than this from the target
static const uint8_t MV_FIX_MAX    = 2;       // max corrections per move
static const int   MV_REF_MIN_MM   = 40;      // ToF readings outside this range are not used as a reference
static const int   MV_REF_MAX_MM   = 1800;

static const uint32_t PWM_FREQ       = 20000;      // Hz
static const uint32_t PID_PERIOD_US  = 2000;      // 1000 Hz loop

static volatile float K_SLIP_STRAFE = 0.75f;
static volatile float K_SLIP_FWD    = 0.95f;

static const bool  YAW_PID_EN = true;

static float YAW_KP       = 2.50f;
static float YAW_KI       = 8.00f;
static float STRAFE_KP    = 0.006f;  // m/s of strafe per mm of error
static float ANG_KP       = 4.0f;     // deg/s per deg of heading error
static float ANG_KI       = 0.0f;
static float ANG_KD       = 0.0f;     // acts on measured yaw rate
static float ANG_I_LIM    = 60.0f;    // deg/s max from I term
static float ANG_RATE_MAX = 360.0f;   // deg/s max rate commanded to the rate loop
static float STRAFE_YAW_FF = -80.0f;
static float KP = 0.40f;
static float KI = 4.00f;
static float KD = 0.00f;

static const float WALL_ON_MM   = 130.0f;   // side wall counts as seen below this ...
static const float WALL_OFF_MM  = 160.0f;   // ... and as gone above this (hysteresis instead of one hard 140 threshold)
static const float STRAFE_TAU_S = 0.12f;    // smoothing time constant of the centring correction

// side ToFs sit ~20 mm ahead of the centre, so they report "wall gone" before the rear has passed the wall end.
// After a side wall vanishes it still counts as present for this much travel (mm), per travel direction N E S W:
//   N = half length + 20 + margin, S = half length - 20 + margin, E/W = half width + margin
static const float WALL_LATCH_MM[4] = { 115.0f, 50.0f, 30.0f, 45.0f };

// reading of each sensor with the robot centred in a cell and a wall on that side: front, back, left, right (set with "cen")
static float CEN_MM[4] = { 60.0f, 55.0f, 85.0f, 112.0f };

// ===================== SHARED STATE =====================
// 32-bit aligned float accesses are atomic on RP2040, so plain volatiles are fine.
static volatile float g_setpoint[N_MOTORS];
static volatile float g_measured[N_MOTORS];
static volatile bool  g_rcMode = true;             // true = RC sticks active (only effective while g_run), false = serial control

uint32_t loopHz=0;
static volatile uint16_t g_lidarN[4];                     // +1 on every new sample of sensor i (shows which sensor is fresh)

// ---- sensor data: written by core 1, read from either core (aligned 32-bit/16-bit accesses are atomic) ----
// IMU (GY-87). frame: x = right, y = up, z = forward
static volatile float    g_roll, g_pitch, g_yaw;          // deg. roll: right side down +, pitch: nose up +, yaw: clockwise from north 0..360
static volatile float    g_acc[3];                        // m/s^2, raw specific force (x right, y up, z fwd)
static volatile float    g_lin[3];                        // m/s^2, gravity removed
static volatile float    g_alt, g_vz;                     // m, m/s  (baro + accel fused)
static volatile float    g_tempC, g_pressPa;              // BMP180
static volatile bool     g_magValid;
static volatile uint32_t g_imuSeq;                        // +1 on every IMU publish (detect fresh data)
// lidar: 4x VL53L0X, mm, -1 = no valid reading. index 0..3 = dist1..dist4 (TCA ch 7,6,5,4)
static volatile int16_t  g_lidar[4] = {-1, -1, -1, -1};
static volatile float    g_lidarF[4] = {-1, -1, -1, -1};  // EMA-filtered g_lidar (mm), used by the auto centering
static volatile uint32_t g_lidarSeq;                      // +1 on every new lidar sample (any sensor)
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
static volatile float    g_velMeas[3];                    // measured from wheel encoders, same units (telemetry/info only)
static volatile bool     g_velActive = false;             // true = velocity layer drives the wheel setpoints; any motorSetRPM/motorSetAll takes over
static volatile float    g_yawHold = -1.0f;               // -1 = off, 0..359 = hold this heading (earth frame, clockwise from north)
static volatile bool     g_autoStrafe = true;             // true = vx comes from the side lidars (overrides the commanded strafe), false = commanded vx
static volatile bool     g_yawHoldSet = false;            // true once any hold command was given; until then the boot heading is held

static volatile float    g_pose[2];                       // unused (odometry removed), kept so the pose commands still compile
static volatile bool     g_cmdPose0 = false;              // core 0 -> core 1: zero the pose
static volatile uint8_t  g_mvCmd = 0;                     // core 0 -> core 1: 1 = start the move
static volatile uint8_t  g_mvDirReq = 0;                  // 0..3 = N E S W
static volatile float    g_mvDistReq = 0.0f;              // m
static volatile bool     g_mvActive = false;              // move in progress (core 1)
static volatile uint8_t  g_mvDir = 0;                     // direction of the running move (0..3 = N E S W), set by moveStep
static volatile uint8_t  g_mvPhase = 0;                   // phase of the running move: 0 reference, 1 run, 2 settle (set by moveStep)
static volatile uint8_t  g_mvDone = 0;                    // core 1 -> core 0: 1 = finished, 2 = timed out / no reference (core 0 prints, then clears)
static volatile float    g_mvRes[4];                      // result: travelled m (ToF), target m, ahead ToF mm, time ms
static volatile bool     g_run = false;                   // maze run active (BOOTSEL toggles): sticks enabled, idle = full stop
static volatile bool     g_stopReq = false;               // BOOTSEL stop -> core 1 zeroes the wheel setpoints once


void motorSetRPM(uint8_t m, float rpm) {
  if (m < N_MOTORS) { g_velActive = false; g_setpoint[m] = constrain(rpm, -RPM_MAX, RPM_MAX); }
}
void motorSetAll(float a, float b, float c, float d) {
  motorSetRPM(0, a); motorSetRPM(1, b); motorSetRPM(2, c); motorSetRPM(3, d);
}
float motorGetRPM(uint8_t m) { return (m < N_MOTORS) ? g_measured[m] : 0.0f; }
int16_t lidarGet(uint8_t i) { return (i < 4) ? g_lidar[i] : (int16_t)-1; }
// vx = strafe right (m/s), vy = forward (m/s), vr = rotate clockwise (deg/s). Callable from either core.
void setVelocities(float vx, float vy, float vr) {
  g_mvActive = false;                                  // any new velocity command (vel, RC) cancels a running move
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
static float accOff[3]   = {0.0219f, 0.0f, 0.0364f};
static float accScale[3] = {1.0057f, 0.9977f, 0.9868f};
// Level trim (deg), subtracted from published roll/pitch. Run 'l' with the robot flat and paste the printed values here.
static float rollTrim = -1.59f, pitchTrim = 3.10f;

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

static float gyroBias[3] = {0, 0, 0};          // chip frame, rad/s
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

static void mpuCalibGyro() {
  double s[3] = {0, 0, 0};
  int n = 0;
  for (int i = 0; i < 400; i++) {
    uint8_t b[6];
    if (readRegs(MPU_ADDR, 0x43, b, 6)) {
      s[0] += (int16_t)((b[0] << 8) | b[1]);
      s[1] += (int16_t)((b[2] << 8) | b[3]);
      s[2] += (int16_t)((b[4] << 8) | b[5]);
      n++;
    }
    delay(3);
  }
  if (n > 0) for (int i = 0; i < 3; i++) gyroBias[i] = (float)(s[i] / n) / 65.5f * DEG2RAD;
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

static void stepMag() {
  uint32_t ms = millis();
  if (ms - tMag < 10) return;
  tMag = ms;
  float m[3];
  if (!qmcRead(m)) return;
  for (int i = 0; i < 3; i++) magRawChip[i] = m[i];
  if (calibrating) {
    for (int i = 0; i < 3; i++) {
      if (m[i] < calMin[i]) calMin[i] = m[i];
      if (m[i] > calMax[i]) calMax[i] = m[i];
    }
    if (ms - calStart > 25000) magCalFinish();
  }
  float c[3];
  for (int i = 0; i < 3; i++) c[i] = (m[i] - magOff[i]) * magScale[i];
  magToBody(c[0], c[1], c[2], mF[0], mF[1], mF[2]);
  magValid = true;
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

  if (accSampling) accSample(rax / 8192.0f, ray / 8192.0f, raz / 8192.0f);

  const float ak = G0 / 8192.0f;
  const float gk = DEG2RAD / 65.5f;
  float cax = (rax * ak - accOff[0] * G0) * accScale[0];
  float cay = (ray * ak - accOff[1] * G0) * accScale[1];
  float caz = (raz * ak - accOff[2] * G0) * accScale[2];
  float cgx = rgx * gk - gyroBias[0], cgy = rgy * gk - gyroBias[1], cgz = rgz * gk - gyroBias[2];

  float gF[3];
  imuToBody(cax, cay, caz, aF[0], aF[1], aF[2]);
  imuToBody(cgx, cgy, cgz, gF[0], gF[1], gF[2]);
  gyroYawRate = -gF[2] * RAD2DEG;

  beta = (millis() - tStart < CONVERGE_MS) ? BETA_START : BETA_RUN;
  if (magValid) {
    float mk = g_magUse ? 1.0f : 0.0f;
    madgwick(gF[0], gF[1], gF[2], aF[0], aF[1], aF[2], mF[0] * mk, mF[1] * mk, mF[2] * mk, dt);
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
      g_lidarN[i] = g_lidarN[i] + 1;
    }
    return;
  }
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

  uint32_t nowU = micros();
  if ((uint32_t)(nowU - tImu) >= 5000) {
    float dt = (nowU - tImu) * 1e-6f;
    tImu = nowU;
    stepImu(dt);
    publishImu();
    return;
  }
  if (millis() - tMag >= 10) { stepMag(); return; }
  if (g_bmpOk && stepBaro()) return;
  stepTof();
}

// ===================== VELOCITY LAYER (core 1) =====================
// setVelocities(vx, vy, vr) -> mecanum inverse kinematics -> wheel rpm setpoints (g_setpoint) for the wheel PIDs.
// Rotation is closed on the gyro yaw rate, so it holds straight when vr = 0 and tracks vr when turning.
// g_velMeas (from the wheel encoders) is only informational; moves do not use it.
static const float TWO_PI_F = 6.283185307f;
static float yawInteg = 0.0f;
static float angInteg = 0.0f;
static bool  angSettled = false;
static float strafeF = 0.0f;
static bool strafeTX = false;
static bool  wallSeen[4]  = {false, false, false, false};
static float wallHeld[4]  = {0, 0, 0, 0};                 // last distance while the wall was seen (mm)
static float wallLatch[4] = {0, 0, 0, 0};                 // mm of travel left during which a vanished wall still counts

// cos(theta) correction for the ToFs: the walls are aligned with the held heading (maze N), so when the robot is yawed by theta
// a ToF reads d / cos(theta) instead of the perpendicular distance d. Multiply readings by this. theta clamped to +-30 deg.
static float yawCos() {
  const float hold = g_yawHold;
  if (hold < 0.0f || !g_magValid) return 1.0f;
  float e = hold - g_yaw;
  while (e > 180.0f)  e -= 360.0f;
  while (e < -180.0f) e += 360.0f;
  e = constrain(e, -30.0f, 30.0f);
  return cosf(e * DEG2RAD);
}

static void velocityStep(float dt) {
  const float ksx = K_SLIP_STRAFE, ksy = K_SLIP_FWD;
  float vx = g_velCmd[0];                                        // m/s (replaced by the auto strafe while it is on)
  float vy = g_velCmd[1];                                        // m/s
  float vr = g_velCmd[2];                                        // deg/s (replaced by the angle loop while yaw hold is on)
  const float k = ROBOT_LX_M + ROBOT_LY_M;                       // m
  const float rpmPerMs = 60.0f / (TWO_PI_F * WHEEL_RADIUS_M);    // wheel rpm per m/s of rim speed

  // measured body velocities from the wheel encoders (forward kinematics), informational only
  float wv[N_MOTORS];
  for (int i = 0; i < N_MOTORS; i++) wv[i] = g_measured[i] * WHEEL_DIR[i] / rpmPerMs;
  g_velMeas[0] = ksx * 0.25f * (wv[0] - wv[1] - wv[2] + wv[3]);            // vx  m/s
  g_velMeas[1] = ksy * 0.25f * (wv[0] + wv[1] + wv[2] + wv[3]);            // vy  m/s
  g_velMeas[2] = 0.25f * (wv[0] - wv[1] + wv[2] - wv[3]) / k * RAD2DEG;    // vr  deg/s

  // auto strafe from the perpendicular ToF pair. The nearer wall dominates (weights 1/d^3).
  // Axis comes from the MOVE direction (not from the commanded velocity, which is 0 during reference/settle and used to flip the axis).
  // During a move it only acts in the run phase: no strafing while the reference is taken or while settling.
  if (g_autoStrafe) {
    const bool inMove = g_mvActive;
    const uint8_t mdir = g_mvDir;
    const bool  travelX = inMove ? ((mdir & 1) != 0) : (fabsf(g_velCmd[0]) > fabsf(g_velCmd[1]));
    if (travelX != strafeTX) { strafeTX = travelX; strafeF = 0.0f; for (int i = 0; i < 4; i++) wallLatch[i] = 0.0f; }
    const int   sNeg = travelX ? LIDAR_BACK  : LIDAR_LEFT;
    const int   sPos = travelX ? LIDAR_FRONT : LIDAR_RIGHT;
    const int   dirIdx = inMove ? (int)mdir
                                : (travelX ? ((g_velCmd[0] >= 0.0f) ? 1 : 3) : ((g_velCmd[1] >= 0.0f) ? 0 : 2));   // N E S W
    const bool  active = !inMove || (g_mvPhase == 1);
    float corrT = 0.0f;
    if (active) {
      const float stepMm = fabsf(travelX ? g_velMeas[0] : g_velMeas[1]) * dt * 1000.0f;                     // travel this tick (wheel speed, short range only)
      // wall present? hysteresis + latch for the sensor lead
      const float cosT = yawCos();
      auto seen = [&](int i, float &d) -> bool {
        const float rawM = g_lidarF[i];
        const float raw = (rawM > 0.0f) ? rawM * cosT : rawM;                   // perpendicular distance (cos theta corrected)
        if (raw > 0.0f && raw < WALL_ON_MM) { wallSeen[i] = true; wallLatch[i] = 0.0f; }
        else if (raw < 0.0f || raw > WALL_OFF_MM) {
          if (wallSeen[i]) wallLatch[i] = WALL_LATCH_MM[dirIdx];                // wall just ended: its end is still beside the rear
          wallSeen[i] = false;
        }
        if (wallSeen[i]) { wallHeld[i] = raw; d = raw; return true; }
        if (wallLatch[i] > 0.0f) { wallLatch[i] -= stepMm; d = wallHeld[i]; return true; }   // pretend it is still there, at its last distance
        return false;
      };
      float dn = 0.0f, dp = 0.0f;
      const bool  wn = seen(sNeg, dn), wp = seen(sPos, dp);
      const float cN = CEN_MM[sNeg], cP = CEN_MM[sPos];                         // centred readings of the two sensors
      const float eN = cN - dn;                                                 // mm, + = move right/forward (too close to the negative-side wall)
      const float eP = dp - cP;                                                 // mm, + = move right/forward (too far from the positive-side wall)
      float e = 0.0f;
      if (wn && wp) {
        const float a = max(dn, 20.0f), b = max(dp, 20.0f);
        const float wN = 1.0f / (a * a * a);                                    // nearer wall gets the larger weight
        const float wP = 1.0f / (b * b * b);
        e = (wN * eN + wP * eP) / (wN + wP);
      }
      else if (wn)     e = eN;
      else if (wp)     e = eP;
      if (e > STRAFE_DB_MM)       e -= STRAFE_DB_MM;
      else if (e < -STRAFE_DB_MM) e += STRAFE_DB_MM;
      else                        e = 0.0f;
      corrT = constrain(STRAFE_KP * e, -STRAFE_AUTO_MAX, STRAFE_AUTO_MAX);
      strafeF += (corrT - strafeF) * (dt / (dt + STRAFE_TAU_S));                // smoothing: no sudden jump when a wall appears or disappears
    } else {
      strafeF = 0.0f;                                                           // reference / settle phase: no lateral movement at all
    }
    if (active) { if (travelX) vy = strafeF; else vx = strafeF; }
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
    wr = vr + STRAFE_YAW_FF * vx + YAW_KP * err + yawInteg;
  }
  const float wrRad = wr * DEG2RAD;
  const float vxw = vx / ksx;   // wheel-side rim speed needed for the desired actual speed
  const float vyw = vy / ksy;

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

  for (int i = 0; i < N_MOTORS; i++) g_setpoint[i] = constrain(rpm[i] * sc * WHEEL_DIR[i], -RPM_MAX, RPM_MAX);
}

// distance-controlled move along one maze axis, ToF ONLY (no odometry), referenced to the ToFs in the travel direction.
// phase 0: average the ahead/behind ToF before moving | 1: run | 2: stand still, average the ToFs, correct if needed.
// Progress s = (ref_ahead - ahead_now) or (behind_now - ref_behind), i.e. the target ToF reading is ref_ahead - cell pitch.
// If a wall is closer than MV_WALL_RANGE_MM ahead, the stop is absolute (hold distance from that wall) regardless of pitch.
// Writes g_velCmd; side-wall centring in velocityStep uses g_mvDir/g_mvPhase and only acts in phase 1.
static void moveStep(float dt) {
  (void)dt;
  static uint8_t  dir = 0, phase = 0, still = 0, fixes = 0;
  static float    dist = 0, s = 0;
  static float    ref[2], acc[2];
  static uint8_t  refN[2], accN[2];
  static uint16_t lastN[2];
  static uint32_t t0 = 0, tPhase = 0;
  static const float ux[4] = { 0, 1, 0, -1 };                                   // N E S W -> x (right +)
  static const float uy[4] = { 1, 0, -1, 0 };                                   // y (forward +)
  static const uint8_t aheadIdx[4] = { LIDAR_FRONT, LIDAR_RIGHT, LIDAR_BACK, LIDAR_LEFT };

  if (g_mvCmd == 1) {                                                           // start request from core 0
    g_mvCmd = 0;
    dir = g_mvDirReq & 3; dist = g_mvDistReq;
    s = 0.0f; still = 0; fixes = 0; phase = 0;
    for (int i = 0; i < 4; i++) wallLatch[i] = 0.0f;
    for (int j = 0; j < 2; j++) { ref[j] = 0.0f; refN[j] = 0; acc[j] = 0.0f; accN[j] = 0; }
    t0 = millis(); tPhase = t0;
    g_mvDir = dir; g_mvPhase = 0;                                               // set before g_mvActive so the centring never sees a stale axis
    g_mvActive = true;
  }
  if (!g_mvActive) return;
  g_mvPhase = phase;

  const uint8_t sIdx[2] = { aheadIdx[dir], aheadIdx[(dir + 2) & 3] };           // 0 = ahead, 1 = behind
  const float holdA = (dir & 1) ? WALL_HOLD_MM : WALL_HOLD_FB_MM;               // E/W use the left/right pair, N/S the front/back pair

  auto fresh = [&](int j, float &mm) -> bool {                                  // new valid ToF sample of reference sensor j, in mm
    const uint16_t n = g_lidarN[sIdx[j]];
    if (n == lastN[j]) return false;
    lastN[j] = n;
    const int d = g_lidar[sIdx[j]];
    if (d < MV_REF_MIN_MM || d > MV_REF_MAX_MM) return false;
    mm = (float)d * yawCos();                                                   // cos theta corrected
    return true;
  };
  auto finish = [&](uint8_t code) {
    g_mvRes[0] = s; g_mvRes[1] = dist; g_mvRes[2] = (float)g_lidar[sIdx[0]]; g_mvRes[3] = (float)(millis() - t0);
    g_velCmd[0] = 0.0f; g_velCmd[1] = 0.0f; g_velCmd[2] = 0.0f;
    g_mvActive = false;
    g_mvDone = code;
  };

  if ((uint32_t)(millis() - t0) > MV_TIMEOUT_MS) { finish(2); return; }
  float mm = 0.0f;

  if (phase == 0) {                                                             // reference: average the ToFs before moving
    g_velCmd[0] = 0.0f; g_velCmd[1] = 0.0f; g_velCmd[2] = 0.0f;
    for (int j = 0; j < 2; j++) if (fresh(j, mm)) { ref[j] += mm; refN[j]++; }
    if ((refN[0] >= MV_REF_N && refN[1] >= MV_REF_N) || (uint32_t)(millis() - tPhase) > 400) {
      for (int j = 0; j < 2; j++) if (refN[j]) ref[j] /= (float)refN[j];
      if (!refN[0] && !refN[1]) { finish(2); return; }                          // no ToF reference at all: don't drive blind
      phase = 1; still = 0;
    }
    return;
  }

  if (phase == 1) {                                                             // run, ToF only
    for (int j = 0; j < 2; j++) if (refN[j] && fresh(j, mm)) {
      const float sj = ((j == 0) ? (ref[0] - mm) : (mm - ref[1])) * 0.001f;     // progress seen by sensor j
      s += MV_LIDAR_K * (sj - s);
    }
    float rem = dist - s;                                                       // m still to go
    const int dA0 = g_lidar[sIdx[0]];                                           // wall ahead: stop at the cell-centre distance from it
    const float dA = (dA0 > 0) ? (float)dA0 * yawCos() : -1.0f;                 // cos theta corrected
    if (dA > 0.0f && dA < MV_WALL_RANGE_MM) { const float remW = (dA - holdA) * 0.001f; if (remW < rem) rem = remW; }
    float v = constrain(MV_KP * rem, -MV_VMAX, MV_VMAX);
    if (fabsf(rem) > MV_TOL_M && fabsf(v) < MV_VMIN) v = (rem > 0.0f) ? MV_VMIN : -MV_VMIN;
    if (fabsf(rem) <= MV_TOL_M) v = 0.0f;
    g_velCmd[0] = ux[dir] * v; g_velCmd[1] = uy[dir] * v; g_velCmd[2] = 0.0f;
    if (fabsf(rem) <= MV_TOL_M) { if (still < 255) still++; } else still = 0;
    if (still >= 10) {                                                          // 100 ms within tolerance -> settle
      phase = 2; tPhase = millis();
      for (int j = 0; j < 2; j++) { acc[j] = 0.0f; accN[j] = 0; }
    }
    return;
  }

  // phase 2: stand still, average the ToFs, correct if the average says we are off target
  g_velCmd[0] = 0.0f; g_velCmd[1] = 0.0f; g_velCmd[2] = 0.0f;
  const uint32_t tIn = (uint32_t)(millis() - tPhase);
  for (int j = 0; j < 2; j++) if (fresh(j, mm) && tIn >= 100) { acc[j] += mm; accN[j]++; }   // first 100 ms skipped: let the robot stop rocking
  if (tIn < MV_SETTLE_MS) return;

  float sum = 0.0f; int cnt = 0;
  for (int j = 0; j < 2; j++) if (refN[j] && accN[j]) {
    const float m = acc[j] / (float)accN[j];
    sum += ((j == 0) ? (ref[0] - m) : (m - ref[1])) * 0.001f;
    cnt++;
  }
  if (cnt) s = sum / (float)cnt;                                                // ToF average replaces the running value
  float err = dist - s;                                                         // + = still short of the target
  if (accN[0]) {
    const float a = acc[0] / (float)accN[0];
    if (a < MV_WALL_RANGE_MM) { const float eW = (a - holdA) * 0.001f; if (eW < err) err = eW; }
  }
  if (cnt && fabsf(err) > MV_FIX_TOL_M && fabsf(err) < 0.05f && fixes < MV_FIX_MAX) {
    fixes++; phase = 1; still = 0;                                              // go again; phase 1 recomputes the remaining distance from s
    return;
  }
  finish(1);
}

// called from loop1() on every PID tick
static void velocityTask(uint32_t nowU) {
  static uint32_t tVel = 0;
  if (g_cmdPose0) { g_cmdPose0 = false; g_pose[0] = 0.0f; g_pose[1] = 0.0f; }
  if (g_velActive) {
    if ((uint32_t)(nowU - tVel) >= VEL_PERIOD_US) {
      float dt = (nowU - tVel) * 1e-6f;
      if (dt > 0.05f) dt = 0.05f;                    // first run after being idle
      tVel = nowU;
      moveStep(dt);
      if (g_run && !g_mvActive && !g_mvCmd) {        // run mode, no move pending/active: full stop, nothing holds
        for (int i = 0; i < N_MOTORS; i++) g_setpoint[i] = 0.0f;
        yawInteg = 0.0f; angInteg = 0.0f; angSettled = false; strafeF = 0.0f;
        g_velActive = false;                         // layer off -> no yaw hold, no strafe centring while idle
        return;
      }
      velocityStep(dt);
    }
  } else {
    g_mvActive = false;
    yawInteg = 0.0f;
    angInteg = 0.0f;
    angSettled = false;
    strafeF = 0.0f;
    if (g_stopReq) { g_stopReq = false; for (int i = 0; i < N_MOTORS; i++) g_setpoint[i] = 0.0f; }
  }
}

// ===================== CORE 1: PID =====================
static int32_t lastCount[N_MOTORS];
static float   rpmFilt[N_MOTORS], integ[N_MOTORS], prevMeas[N_MOTORS], prevSp[N_MOTORS];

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

  velocityTask(now);

  for (int i = 0; i < N_MOTORS; i++) {
    // --- measure ---
    int32_t c = encCount(i);
    int32_t d = (int32_t)((uint32_t)c - (uint32_t)lastCount[i]);
    lastCount[i] = c;
    float rpmRaw = ((float)d / COUNTS_PER_REV) / dt * 60.0f;
    rpmFilt[i] += RPM_FILT_ALPHA * (rpmRaw - rpmFilt[i]);
    g_measured[i] = rpmFilt[i];

    // --- control ---
    float sp = constrain(g_setpoint[i], -RPM_MAX, RPM_MAX);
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


// RC sticks -> one-cell moves: pitch up = N, pitch down = S, roll right = E, roll left = W.
// Only active while g_run (BOOTSEL pressed once). The stick must return to centre before the next move is accepted.
static void rcControl() {
  static bool armed = true;
  if (!g_run) return;
  const uint16_t a = rcRead(RC_CH_STRAFE), b = rcRead(RC_CH_FWD);
  if (!a || !b) return;                                    // no signal: do nothing
  const float sx = SIGN_STRAFE * rcNorm(a), sy = SIGN_FWD * rcNorm(b);
  const float mag = max(fabsf(sx), fabsf(sy));
  if (mag < 0.2f) { armed = true; return; }                // stick centred: ready for the next command
  if (!armed || mag < 0.6f || g_mvActive || g_mvCmd) return;
  armed = false;
  uint8_t d;
  if (fabsf(sy) >= fabsf(sx)) d = (sy > 0.0f) ? 0 : 2;     // N / S
  else                        d = (sx > 0.0f) ? 1 : 3;     // E / W
  g_mvDirReq = d;
  g_mvDistReq = g_cellPitch;
  g_mvCmd = 1;                                             // request first, then switch the velocity layer on
  setVelocities(0, 0, 0);
}

static void handleLine(char *s) {
  while (*s == ' ') s++;
  if (!strcasecmp(s, "c")) { g_cmdMagCal = true; Serial.println("OK mag cal toggle"); return; }
  if (!strcasecmp(s, "z")) { g_cmdZero = true;   Serial.println("OK zero altitude"); return; }
  if (!strcasecmp(s, "m")) { g_magUse = !g_magUse; Serial.println(g_magUse ? "OK mag on" : "OK mag off (gyro only)"); return; }
  if (!strcasecmp(s, "a")) { g_accCmd = 1; return; }
  if (!strcasecmp(s, "n")) {
    if (!g_accActive) { Serial.println("no accel cal running, send 'a' first"); return; }
    g_accCmd = 2; Serial.println("  sampling ~1 s, hold still...");
    return;
  }
  if (!strcasecmp(s, "l")) { g_cmdLevel = true; Serial.println("OK level cal, keep the robot still on a flat surface (~1 s)"); return; }
  if (!strncasecmp(s, "rc", 2)) {
    g_rcMode = true;
    Serial.println("OK RC control");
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
  if (!strcasecmp(s, "cen")) {                  // robot centred by hand in a closed cell: store the 4 readings as the centred distances
    bool ok = true;
    for (int i = 0; i < 4; i++) if (g_lidarF[i] < 20.0f || g_lidarF[i] > 200.0f) ok = false;
    if (!ok) { Serial.println("cen: needs a wall within 200 mm on all four sides"); return; }
    for (int i = 0; i < 4; i++) CEN_MM[i] = g_lidarF[i];
    Serial.printf("CEN front %.0f back %.0f left %.0f right %.0f mm\n", CEN_MM[0], CEN_MM[1], CEN_MM[2], CEN_MM[3]);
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
  if (!strncasecmp(s, "ks", 2)) {
    float kv[2]; int nk = 0;
    char *pk = s + 2;
    while (nk < 2) {
      char *end;
      float f = strtof(pk, &end);
      if (end == pk) break;
      kv[nk++] = f;
      pk = end;
      while (*pk == ',' || *pk == ' ') pk++;
    }
    if (nk == 2) {
      K_SLIP_STRAFE = constrain(kv[0], 0.2f, 1.5f);
      K_SLIP_FWD    = constrain(kv[1], 0.2f, 1.5f);
    } else if (nk != 0) {
      Serial.println("usage: ks strafe,fwd   (no args = print)");
      return;
    }
    Serial.printf("ks strafe=%.3f fwd=%.3f\n", (float)K_SLIP_STRAFE, (float)K_SLIP_FWD);
    return;
  }
  if (!strcasecmp(s, "pose0")) { g_cmdPose0 = true; Serial.println("OK pose zeroed"); return; }
  if (!strcasecmp(s, "pose"))  { Serial.println("pose unused (odometry removed)"); return; }
  if (!strncasecmp(s, "pitch", 5)) {
    char *end;
    float f = strtof(s + 5, &end);
    if (end != s + 5 && f > 0.15f && f < 0.35f) g_cellPitch = f;
    Serial.printf("pitch %.4f m\n", (float)g_cellPitch);
    return;
  }
  if (!strcasecmp(s, "zero")) {                 // current heading becomes maze N (held during moves)
    setYawHold(g_yaw);
    g_cmdPose0 = true;
    Serial.printf("OK zero: heading %.1f deg held as N\n", (float)g_yaw);
    return;
  }
  if (!strncasecmp(s, "mv", 2)) {                           // mv N 3 (cells) | mvm N 0.5 (metres)
    const bool metres = (s[2] == 'm' || s[2] == 'M');
    char *p = s + (metres ? 3 : 2);
    while (*p == ' ') p++;
    char ch = *p;
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    const char *dirs = "NESW";
    const char *hit = ch ? strchr(dirs, ch) : NULL;
    char *end = p;
    float val = hit ? strtof(p + 1, &end) : 0.0f;
    if (!hit || end == p + 1 || val <= 0.0f) { Serial.println("usage: mv N|E|S|W cells  |  mvm N|E|S|W metres"); return; }
    g_rcMode = false;
    g_mvDirReq = (uint8_t)(hit - dirs);
    g_mvDistReq = metres ? val : val * g_cellPitch;
    g_mvCmd = 1;                                            // request first, then switch the velocity layer on
    setVelocities(0, 0, 0);
    Serial.printf("OK mv %c %.3f m (RC off)\n", ch, (float)g_mvDistReq);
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
    Serial.println("usage: rpm a,b,c,d   (FL,FR,BL,BR; signed, +-500)  |  rc  |  vel vx,vy,vr  |  mv N|E|S|W cells  |  hold deg (-1 = off)  |  auto 0/1  |  c (mag cal)  |  a/n (accel 6-pos cal)  |  l (level)  |  z (zero alt)");
  }
}

// BOOTSEL: press 1 = zero heading (current heading = N) and enable the sticks, robot waits for a command.
//          press 2 = stop everything, sticks disabled.
static void onStartButton() {
  if (!g_run) {
    if (!g_sensorsReady || !g_magValid || g_imuSeq == 0) {
      Serial.println("not ready: wait for gyro calibration (LED off)");
      return;
    }
    setYawHold(g_yaw);          // zero: current heading = maze N (only acts while a move runs)
    g_cmdPose0 = true;
    g_rcMode = true;
    g_run = true;               // velocity layer stays off until the first command
    digitalWrite(LED_BUILTIN, HIGH);
    Serial.printf("START: heading %.1f deg = N, waiting for command\n", (float)g_yaw);
  } else {
    g_run = false;
    g_mvActive = false;
    g_velActive = false;
    g_stopReq = true;
    digitalWrite(LED_BUILTIN, LOW);
    Serial.println("STOP");
  }
}

void setup() {
  Serial.begin(115200);
  rcInit();                    // RC pin interrupts live on core 0 only
}

void loop() {
  static char buf[64];
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { buf[len] = 0; handleLine(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }

  // sensor status / events coming from core 1 (core 1 never prints)
  static bool sensorsReported = false;
  if (!sensorsReported && g_sensorsReady) {
    sensorsReported = true;
    Serial.printf("SENSORS: MPU %s (WHO_AM_I 0x%02X) | QMC %s (ID 0x%02X) | BMP180 %s | ToF found 0x%X (bit0=dist1 .. bit3=dist4)\n",
                  g_mpuOk ? "ok" : "MISSING", (unsigned)g_mpuWho, g_qmcOk ? "ok" : "MISSING", (unsigned)g_qmcId,
                  g_bmpOk ? "ok" : "MISSING", (unsigned)g_tofMask);
  }
  uint8_t calEv = g_calEvent;
  if (calEv) {
    g_calEvent = 0;
    if (calEv == 1) Serial.println("MAG CAL: rotate through all orientations for ~25 s ('c' again to stop)");
    else Serial.printf("MAG CAL done. magOff = {%.2f, %.2f, %.2f}; magScale = {%.3f, %.3f, %.3f};\n",
                       magOff[0], magOff[1], magOff[2], magScale[0], magScale[1], magScale[2]);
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
    if (accEv == 4) Serial.printf("ACC CAL done (active now). accOff = {%.4f, %.4f, %.4f}; accScale = {%.4f, %.4f, %.4f};\n",
                                  accOff[0], accOff[1], accOff[2], accScale[0], accScale[1], accScale[2]);
  }
  if (g_lvlEvent) {
    g_lvlEvent = 0;
    Serial.printf("LEVEL done (active now). rollTrim = %.2f; pitchTrim = %.2f;\n", rollTrim, pitchTrim);
  }
  if (g_mvDone) {
    uint8_t r = g_mvDone; g_mvDone = 0;
    Serial.printf("MV %s: travelled %.1f mm (ToF) of %.1f mm, ahead ToF %.0f mm, %.0f ms\n", r == 2 ? "TIMEOUT/NO REF" : "done",
                  (float)g_mvRes[0] * 1000.0f, (float)g_mvRes[1] * 1000.0f, (float)g_mvRes[2], (float)g_mvRes[3]);
  }
  static uint32_t tBtn = 0;
  static bool btnPrev = false;
  if (millis() - tBtn >= 50) {                            // 20 Hz poll: reading BOOTSEL briefly stalls both cores
    tBtn = millis();
    const bool b = BOOTSEL;
    if (b && !btnPrev) onStartButton();
    btnPrev = b;
  }
  static uint32_t tRc = 0;
  if (g_rcMode && millis() - tRc >= RC_UPDATE_MS) {
    tRc = millis();
    rcControl();
  }

#if TELEMETRY_MS
  static uint32_t tPrint = 0;
  if (millis() - tPrint >= TELEMETRY_MS) {
    tPrint = millis();
    Serial.printf("sp1:%.0f,sp2:%.0f,sp3:%.0f,sp4:%.0f,rpm1:%.1f,rpm2:%.1f,rpm3:%.1f,rpm4:%.1f,hz:%lu,"
                  "roll:%.1f,pitch:%.1f,yaw:%.1f,ax:%.2f,ay:%.2f,az:%.2f,lx:%.2f,ly:%.2f,lz:%.2f,"
                  "alt:%.2f,vz:%.2f,temp:%.1f,pa:%.0f,d1:%d,d2:%d,d3:%d,d4:%d,run:%d,rc:%d\n",
                  (float)g_setpoint[0], (float)g_setpoint[1], (float)g_setpoint[2], (float)g_setpoint[3],
                  (float)g_measured[0], (float)g_measured[1], (float)g_measured[2], (float)g_measured[3], (unsigned long)loopHz,
                  (float)g_roll, (float)g_pitch, (float)g_yaw,
                  (float)g_acc[0], (float)g_acc[1], (float)g_acc[2],
                  (float)g_lin[0], (float)g_lin[1], (float)g_lin[2],
                  (float)g_alt, (float)g_vz, (float)g_tempC, (float)g_pressPa,
                  (int)g_lidar[0], (int)g_lidar[1], (int)g_lidar[2], (int)g_lidar[3],
                  (int)g_run, (int)g_rcMode);
  }
#endif
}