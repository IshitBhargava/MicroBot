// imu_temp_cal.ino - temperature calibration of the GY-87 (MPU6050 gyro + accel, QMC5883P compass) for
// wall_hold_yaw_hold_maze.ino. RP2040 / RP2350, arduino-pico core. Same wiring as the robot: I2C0 on GP0 (SDA) / GP1 (SCL),
// MPU6050 at 0x68, QMC5883P at 0x2C through the MPU's I2C bypass. The motor pins are held low (motors off).
//
// WHAT IT DOES
//   The robot stands perfectly still while its temperature changes. Everything the sensors report then that changes is
//   drift. Every 2 s it averages the gyro (deg/s), accel (g) and compass (uT) readings and the MPU die temperature, then
//   fits   drift = a + TC1 * (T - IMU_TREF) + TC2 * (T - IMU_TREF)^2   per axis, and prints the values ready to paste
//   into the robot sketch (block "IMU temperature compensation", next to accOff / magOff).
//
// HOW (about 30-60 min)
//   1. Start cold: leave the robot switched off in a cool place (or 20-30 min in a fridge, inside a closed zip bag so no
//      water condenses on it; leave it in the bag until it is back at room temperature).
//   2. Put it on a steady, flat table, level, where nothing will touch or shake it. Plug in USB, upload this sketch, open
//      the Serial Monitor (115200) or the GCS console. It starts logging right away: the first minutes after power-up are
//      the most useful (the board warms itself by several degrees).
//   3. Do not touch the robot or the table. Moved blocks are detected and left out ("moved" count), but keep it still.
//   4. Get as wide a temperature range as you can, covering what the robot sees in use (the main sketch shows the die
//      temperature as "itemp" in the telemetry, typically 30-45 C). Optional: warm it gently with a hair dryer from ~50 cm
//      (low heat) or a desk lamp, then let it cool. A hair dryer has a motor and magnets: the compass data from that time
//      is junk, so if you use one, leave MAG_TC1 at 0 (the fit warns when the compass readings were not steady).
//      Aim for a span of 15 C or more; 10 C works for a straight-line fit.
//   5. Send f: it prints the fit and a block of lines starting with "static float". Paste them over the same lines in
//      wall_hold_yaw_hold_maze.ino. Axes are the chip axes, exactly what the main sketch uses (no remapping needed).
//      Accel: paste ACC_TC1 / ACC_TC2 only together with a fresh 'a' calibration in the main sketch (it prints accTref).
//      Compass: same with 'c' (prints magTref).
//
// Serial: f = fit now + print the lines to paste | r = start over | l = straight-line fit only (on / off) | v = per-block
//         lines (on / off). A short status line comes every 30 s, the full fit every 5 min.

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

static const uint8_t MPU_ADDR = 0x68, QMC_ADDR = 0x2C;
static const uint8_t SDA_PIN = 0, SCL_PIN = 1;
static const uint8_t MOTOR_PINS[] = { 26, 28, 16, 11, 10, 15, 22, 27, 17, 13, 12, 14 };   // CW, CCW, EN of FL, FR, BL, BR

static const uint32_t SAMPLE_US     = 5000;     // 200 Hz (the MPU's sample rate)
static const uint32_t BLOCK_MS      = 2000;     // one averaged point every 2 s
static const float    MOVE_GYRO_DPS = 0.30f;    // gyro std in a block above this (any axis) = moved: block left out
static const float    MOVE_ACC_G    = 0.010f;   // same for the accel
static const float    MAG_NOISY_UT  = 2.0f;     // compass std above this = disturbed (metal / motor nearby): compass point left out
static const float    QUAD_SPAN_C   = 12.0f;    // a curved (quadratic) fit only over at least this temperature span ...
static const uint16_t QUAD_MIN_N    = 30;       // ... and this many points
// below these changes over the whole span the drift is too small to matter: the line to paste gets 0
static const float    NEED_GYRO_DPS = 0.02f;    // 0.02 deg/s = 1.2 deg/min of heading
static const float    NEED_ACC_G    = 0.002f;   // 0.002 g = 0.1 deg of tilt
static const float    NEED_MAG_UT   = 0.5f;     // 0.5 uT = ~1 deg of heading
static const float    MAG_RMS_MAX   = 1.0f;     // compass fit scatter above this: not trusted (leave MAG_TC1 at 0)

// least-squares sums for one axis (above all functions: the Arduino IDE puts its function prototypes before the first
// function, and a struct used in a parameter list must already be known there)
struct Fit { double sx[5], sy[3], syy; };

// ---------------- I2C ----------------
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

// same settings as the robot sketch: gyro +-500 dps, accel +-4 g, DLPF ~44 Hz, 200 Hz, bypass on for the compass
static bool mpuInit() {
  writeReg(MPU_ADDR, 0x6B, 0x80); delay(100);
  writeReg(MPU_ADDR, 0x6B, 0x01); delay(10);
  writeReg(MPU_ADDR, 0x6A, 0x00);
  writeReg(MPU_ADDR, 0x37, 0x02);
  writeReg(MPU_ADDR, 0x1A, 0x03);
  writeReg(MPU_ADDR, 0x19, 0x04);
  writeReg(MPU_ADDR, 0x1B, 0x08);
  writeReg(MPU_ADDR, 0x1C, 0x08);
  uint8_t who = 0;
  return readRegs(MPU_ADDR, 0x75, &who, 1);
}
static bool qmcInit() {
  uint8_t id = 0;
  if (!readRegs(QMC_ADDR, 0x00, &id, 1)) return false;
  writeReg(QMC_ADDR, 0x0B, 0x80); delay(10);
  writeReg(QMC_ADDR, 0x0B, 0x08);
  writeReg(QMC_ADDR, 0x0A, 0x0B);
  return true;
}
static bool qmcRead(float uT[3]) {
  uint8_t st = 0;
  if (!readRegs(QMC_ADDR, 0x09, &st, 1) || !(st & 0x01)) return false;
  uint8_t b[6];
  if (!readRegs(QMC_ADDR, 0x01, b, 6)) return false;
  const float k = 100.0f / 3750.0f;
  uT[0] = (int16_t)((b[1] << 8) | b[0]) * k;
  uT[1] = (int16_t)((b[3] << 8) | b[2]) * k;
  uT[2] = (int16_t)((b[5] << 8) | b[4]) * k;
  return true;
}

// ---------------- least squares y = c0 + c1 x + c2 x^2, x = T - T0 ----------------
static Fit fitG[3], fitA[3], fitM[3];
static double T0 = 0.0;
static bool   haveT0 = false;
static float  tMin = 1e9f, tMax = -1e9f, mtMin = 1e9f, mtMax = -1e9f;
static uint32_t nKept = 0, nMoved = 0, nMagKept = 0, nMagNoisy = 0, nBlocks = 0;
static float  firstG[3], firstT;
static bool   linearOnly = false, verbose = true;

static void fitAdd(Fit &f, double x, double y) {
  double p = 1.0;
  for (int k = 0; k < 5; k++) { f.sx[k] += p; if (k < 3) f.sy[k] += y * p; p *= x; }
  f.syy += y * y;
}
// c[0..2]; false = not enough data. rms = scatter of the points around the fit
static bool fitSolve(const Fit &f, bool quad, double c[3], double *rms) {
  const int m = quad ? 3 : 2;
  double A[3][4];
  for (int i = 0; i < m; i++) { for (int j = 0; j < m; j++) A[i][j] = f.sx[i + j]; A[i][m] = f.sy[i]; }
  for (int col = 0; col < m; col++) {
    int piv = col;
    for (int r = col + 1; r < m; r++) if (fabs(A[r][col]) > fabs(A[piv][col])) piv = r;
    if (fabs(A[piv][col]) < 1e-9) return false;
    for (int j = 0; j <= m; j++) { const double t = A[col][j]; A[col][j] = A[piv][j]; A[piv][j] = t; }
    for (int r = 0; r < m; r++) {
      if (r == col) continue;
      const double k = A[r][col] / A[col][col];
      for (int j = col; j <= m; j++) A[r][j] -= k * A[col][j];
    }
  }
  c[0] = c[1] = c[2] = 0.0;
  for (int i = 0; i < m; i++) c[i] = A[i][m] / A[i][i];
  const double rss = f.syy - (c[0] * f.sy[0] + c[1] * f.sy[1] + c[2] * f.sy[2]);
  *rms = sqrt(fmax(rss, 0.0) / f.sx[0]);
  return true;
}
static double fitAt(const double c[3], double T) { const double x = T - T0; return c[0] + c[1] * x + c[2] * x * x; }

static void resetAll() {
  memset(fitG, 0, sizeof(fitG)); memset(fitA, 0, sizeof(fitA)); memset(fitM, 0, sizeof(fitM));
  haveT0 = false; tMin = mtMin = 1e9f; tMax = mtMax = -1e9f;
  nKept = nMoved = nMagKept = nMagNoisy = nBlocks = 0;
}

// fit one group of 3 axes; out = TC1, TC2 around tref (0 where negligible / not trusted). Prints one summary line.
static void fitGroup(const char *name, const char *unit, Fit *f, uint32_t n, float lo, float hi, float need, float rmsMax,
                     double tref, double tc1[3], double tc2[3], bool *usable, bool allowQuad) {
  const bool quad = allowQuad && !linearOnly && (hi - lo) >= QUAD_SPAN_C && n >= QUAD_MIN_N;
  *usable = false;
  Serial.printf("%-6s", name);
  for (int i = 0; i < 3; i++) {
    double c[3], rms = 0.0;
    tc1[i] = tc2[i] = 0.0;
    if (n < 5 || !fitSolve(f[i], quad, c, &rms)) { Serial.printf("  %c: not enough data", 'X' + i); continue; }
    const double d = tref - T0;
    const double chg = fitAt(c, hi) - fitAt(c, lo);              // drift between the coldest and the warmest point
    const bool use = fabs(chg) >= need && rms <= rmsMax;
    if (use) { tc1[i] = c[1] + 2.0 * c[2] * d; tc2[i] = c[2]; *usable = true; }
    Serial.printf("  %c: %+.4f %s over the span (fit scatter %.4f)%s", 'X' + i, chg, unit, rms,
                  use ? "" : (rms > rmsMax ? " NOT STEADY -> 0" : " negligible -> 0"));
  }
  Serial.printf("   [%s]\n", quad ? "curved fit" : "straight-line fit");
}

static void printFit() {
  const float span = tMax - tMin;
  Serial.printf("\n=== FIT: %lu points kept (%lu left out: moved), die %.1f .. %.1f C (span %.1f C) ===\n",
                (unsigned long)nKept, (unsigned long)nMoved, tMin, tMax, span);
  if (nKept < 5 || span < 3.0f) {
    Serial.println("Not enough temperature change yet (need at least ~5-10 C). Keep it running / warm it, then send f again.");
    return;
  }
  if (span < 10.0f) Serial.println("NOTE: span below 10 C: the values are rough. Wider is better (15 C+).");
  const double tref = roundf((tMin + tMax) * 5.0f) / 10.0f;      // middle of the range, 0.1 C
  double g1[3], g2[3], a1[3], a2[3], m1[3], m2[3];
  bool gu, au, mu;
  fitGroup("gyro", "deg/s", fitG, nKept, tMin, tMax, NEED_GYRO_DPS, 0.05f, tref, g1, g2, &gu, true);
  fitGroup("accel", "g", fitA, nKept, tMin, tMax, NEED_ACC_G, 0.003f, tref, a1, a2, &au, true);
  if (nMagKept >= 5) fitGroup("mag", "uT", fitM, nMagKept, mtMin, mtMax, NEED_MAG_UT, MAG_RMS_MAX, tref, m1, m2, &mu, false);   // MAG_TC1 only
  else { Serial.println("mag     no compass data (QMC5883P not found, or every point disturbed) -> MAG_TC1 = 0"); mu = false; m1[0] = m1[1] = m1[2] = 0.0; }
  // the robot's yaw axis is chip Y (imuToBody: up = chip y): what that drift does to the heading
  {
    double c[3], rms;
    const bool quad = !linearOnly && span >= QUAD_SPAN_C && nKept >= QUAD_MIN_N;
    if (fitSolve(fitG[1], quad, c, &rms)) {
      const double dps = fitAt(c, tMax) - fitAt(c, tMin);
      Serial.printf("Heading: the yaw-axis bias (chip Y) changes %+.3f deg/s from %.1f C to %.1f C = %.1f deg/min of heading drift "
                    "that the power-up gyro calibration cannot remove. The compensation takes it out.\n", dps, tMin, tMax, 60.0 * fabs(dps));
    }
  }
  if (nMagNoisy) Serial.printf("Compass: %lu points left out as disturbed (metal / motor / hair dryer nearby)\n", (unsigned long)nMagNoisy);
  Serial.println("// ---- paste into wall_hold_yaw_hold_maze.ino (IMU temperature compensation), over the same lines ----");
  Serial.printf("static float IMU_TREF    = %.1ff;\n", tref);
  Serial.printf("static float GYRO_TC1[3] = { %.6ff, %.6ff, %.6ff };        // deg/s per C\n", g1[0], g1[1], g1[2]);
  Serial.printf("static float GYRO_TC2[3] = { %.8ff, %.8ff, %.8ff };        // deg/s per C^2\n", g2[0], g2[1], g2[2]);
  Serial.printf("static float ACC_TC1[3]  = { %.7ff, %.7ff, %.7ff };        // g per C   (with a fresh 'a' calibration: accTref)\n", a1[0], a1[1], a1[2]);
  Serial.printf("static float ACC_TC2[3]  = { %.9ff, %.9ff, %.9ff };        // g per C^2\n", a2[0], a2[1], a2[2]);
  Serial.printf("static float MAG_TC1[3]  = { %.5ff, %.5ff, %.5ff };        // uT per C  (with a fresh 'c' calibration: magTref)\n", m1[0], m1[1], m1[2]);
  Serial.println("// ---- end ----");
  if (!gu) Serial.println("Gyro drift is negligible over this span: the gyro is not the cause of heading drift here.");
  if (!au) Serial.println("Accel drift is negligible: leave ACC_TC1 / ACC_TC2 at 0.");
  if (!mu) Serial.println("Compass: leave MAG_TC1 at 0.");
  Serial.println();
}

// ---------------- sampling ----------------
static double bT, bG[3], bG2[3], bA[3], bA2[3], bM[3], bM2[3];
static uint32_t bN, bMN, tBlock, tSample, tMag;

static void blockStart() {
  bT = 0; bN = bMN = 0;
  for (int i = 0; i < 3; i++) { bG[i] = bG2[i] = bA[i] = bA2[i] = bM[i] = bM2[i] = 0; }
  tBlock = millis();
}

static void blockEnd() {
  nBlocks++;
  if (bN < 50) { blockStart(); return; }                         // I2C trouble: nothing to use
  const double T = bT / bN;
  double g[3], a[3], m[3], gs = 0, as = 0, ms = 0;
  for (int i = 0; i < 3; i++) {
    g[i] = bG[i] / bN; a[i] = bA[i] / bN;
    gs = fmax(gs, sqrt(fmax(bG2[i] / bN - g[i] * g[i], 0.0)));
    as = fmax(as, sqrt(fmax(bA2[i] / bN - a[i] * a[i], 0.0)));
    if (bMN) { m[i] = bM[i] / bMN; ms = fmax(ms, sqrt(fmax(bM2[i] / bMN - m[i] * m[i], 0.0))); } else m[i] = NAN;
  }
  const bool moved = gs > MOVE_GYRO_DPS || as > MOVE_ACC_G;
  const bool magOk = bMN >= 20 && ms <= MAG_NOISY_UT && !moved;
  if (!haveT0) { T0 = T; haveT0 = true; firstT = (float)T; for (int i = 0; i < 3; i++) firstG[i] = (float)g[i]; }
  if (moved) nMoved++;
  else {
    nKept++;
    tMin = fminf(tMin, (float)T); tMax = fmaxf(tMax, (float)T);
    for (int i = 0; i < 3; i++) { fitAdd(fitG[i], T - T0, g[i]); fitAdd(fitA[i], T - T0, a[i]); }
    if (magOk) {
      nMagKept++;
      mtMin = fminf(mtMin, (float)T); mtMax = fmaxf(mtMax, (float)T);
      for (int i = 0; i < 3; i++) fitAdd(fitM[i], T - T0, m[i]);
    } else if (bMN) nMagNoisy++;
  }
  if (verbose)
    Serial.printf("B,%lu,%.2f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%s\n", (unsigned long)(millis() / 1000), T,
                  g[0], g[1], g[2], a[0], a[1], a[2], m[0], m[1], m[2], moved ? "MOVED" : (magOk || !bMN) ? "ok" : "mag-noisy");
  if (nBlocks % 15 == 0)
    Serial.printf("-- %.1f min: die %.2f C (span %.1f .. %.1f = %.1f C), %lu points kept, %lu moved | gyro Y now %+.3f deg/s "
                  "(at the start %+.3f at %.1f C). Send f for the fit.\n", millis() / 60000.0f, T, tMin, tMax, tMax - tMin,
                  (unsigned long)nKept, (unsigned long)nMoved, g[1], firstG[1], firstT);
  if (nBlocks % 150 == 0) printFit();
  blockStart();
}

void setup() {
  for (uint8_t p : MOTOR_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // motors off
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  Wire.setSDA(SDA_PIN);
  Wire.setSCL(SCL_PIN);
  Wire.setClock(400000);
  Wire.begin();
  const bool mpu = mpuInit();
  delay(20);
  const bool qmc = qmcInit();
  Serial.println("\nIMU TEMPERATURE CALIBRATION (imu_temp_cal.ino). Keep the robot perfectly still, let its temperature change.");
  Serial.printf("MPU6050 %s, QMC5883P %s. One point every %lu ms. Commands: f = fit, r = start over, l = straight line only, v = point lines\n",
                mpu ? "ok" : "MISSING", qmc ? "ok" : "MISSING (compass part skipped)", (unsigned long)BLOCK_MS);
  Serial.println("B,time_s,die_C,gyroX,gyroY,gyroZ (deg/s),accX,accY,accZ (g),magX,magY,magZ (uT),state");
  resetAll();
  blockStart();
  tSample = micros(); tMag = millis();
}

void loop() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == 'f' || c == 'F') printFit();
    else if (c == 'r' || c == 'R') { resetAll(); blockStart(); Serial.println("-- started over"); }
    else if (c == 'l' || c == 'L') { linearOnly = !linearOnly; Serial.printf("-- straight-line fit only: %s\n", linearOnly ? "on" : "off"); }
    else if (c == 'v' || c == 'V') { verbose = !verbose; Serial.printf("-- point lines %s\n", verbose ? "on" : "off"); }
  }
  const uint32_t now = micros();
  if ((uint32_t)(now - tSample) >= SAMPLE_US) {
    tSample += SAMPLE_US;
    if ((uint32_t)(now - tSample) > 10 * SAMPLE_US) tSample = now;   // fell behind (USB): no burst of catch-up reads
    uint8_t b[14];
    if (readRegs(MPU_ADDR, 0x3B, b, 14)) {
      bT += (int16_t)((b[6] << 8) | b[7]) / 340.0 + 36.53;
      for (int i = 0; i < 3; i++) {
        const double a = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / 8192.0;        // g, raw (no offsets)
        const double g = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]) / 65.5;      // deg/s, raw (no bias)
        bA[i] += a; bA2[i] += a * a; bG[i] += g; bG2[i] += g * g;
      }
      bN++;
    }
  }
  if (millis() - tMag >= 10) {
    tMag = millis();
    float m[3];
    if (qmcRead(m)) { for (int i = 0; i < 3; i++) { bM[i] += m[i]; bM2[i] += (double)m[i] * m[i]; } bMN++; }
  }
  if (millis() - tBlock >= BLOCK_MS) blockEnd();
  digitalWrite(LED_BUILTIN, ((millis() / 500) % 4) == 0 ? HIGH : LOW);   // short blink every 2 s = logging
}