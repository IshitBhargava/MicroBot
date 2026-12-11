// Motor consistency tester, RP2040 (arduino-pico core)
// Pin map + PIO encoder code taken from the 4-motor PID car sketch.
//
// Serial (115200):  "test"           -> run with default TEST_DUTY for TEST_MS
//                   "test 120"       -> duty 120 (0..255), default time
//                   "test 120,2000"  -> duty 120, 2000 ms
//                   "test -120,2000" -> negative duty = CCW
// All 4 motors start at the same moment, run open loop at the same duty, then brake.
// Reports the encoder counts of each motor for that time window.

#include <Arduino.h>
#include <strings.h>
#include "hardware/pio.h"

// ===================== CONFIG =====================
#define N_MOTORS 4

// order: a=FL, b=FR, c=BL, d=BR.  encB is always encA+1
struct MotorPins { uint8_t cw, ccw, en, encA; };
static const MotorPins MOT[N_MOTORS] = {
  //  CW  CCW  EN  ENC_A
  {   26,  28, 16,  8 },   // FL  (ENC_B = 9)
  {   11,  10, 15,  6 },   // FR  (ENC_B = 7)
  {   22,  27, 17,  2 },   // BL  (ENC_B = 3)
  {   13,  12, 14,  4 },   // BR  (ENC_B = 5)
};
static const char *MOT_NAME[N_MOTORS] = { "FL", "FR", "BL", "BR" };

static const int8_t ENC_DIR[N_MOTORS] = { 1, -1, 1, -1 };  // same as the car sketch: +counts when driven CW

static const uint32_t PWM_FREQ      = 20000;   // Hz
static const float    BRAKE_DUTY    = 255.0f;
static const float    COUNTS_PER_REV = 672.0f; // output-shaft counts per rev (3 * 4 * 24)

static int   TEST_DUTY = 150;      // 0..255, default for "test"
static int   TEST_MS   = 3000;     // default run time

// ===================== ENCODERS (PIO, x4 quadrature) =====================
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

// ===================== MOTOR DRIVE =====================
static void driveMotor(int i, int duty, bool brake = false) {
  if (brake) {                       // both inputs LOW + EN high = motor terminals shorted
    digitalWrite(MOT[i].cw,  LOW);
    digitalWrite(MOT[i].ccw, LOW);
    analogWrite(MOT[i].en, (int)BRAKE_DUTY);
    return;
  }
  if (duty > 0)      { digitalWrite(MOT[i].ccw, LOW);  digitalWrite(MOT[i].cw, HIGH); }
  else if (duty < 0) { digitalWrite(MOT[i].cw,  LOW);  digitalWrite(MOT[i].ccw, HIGH); }
  else               { digitalWrite(MOT[i].cw,  LOW);  digitalWrite(MOT[i].ccw, LOW); }
  analogWrite(MOT[i].en, abs(duty));
}

// ===================== TEST =====================
static void runTest(int duty, int ms) {
  duty = constrain(duty, -255, 255);
  if (ms < 100) ms = 100;

  int32_t c0[N_MOTORS], c1[N_MOTORS], d[N_MOTORS];

  Serial.printf("TEST start: duty=%d time=%d ms\n", duty, ms);

  for (int i = 0; i < N_MOTORS; i++) c0[i] = encCount(i);   // start counts

  uint32_t t0 = micros();
  for (int i = 0; i < N_MOTORS; i++) driveMotor(i, duty);   // all start together

  while ((uint32_t)(micros() - t0) < (uint32_t)ms * 1000UL) { /* run */ }

  for (int i = 0; i < N_MOTORS; i++) c1[i] = encCount(i);   // end counts, read right at the time limit
  uint32_t tEnd = micros();
  for (int i = 0; i < N_MOTORS; i++) driveMotor(i, 0, true); // brake

  float actualMs = (tEnd - t0) / 1000.0f;

  // stats
  float mean = 0;
  for (int i = 0; i < N_MOTORS; i++) { d[i] = c1[i] - c0[i]; mean += (float)d[i]; }
  mean /= N_MOTORS;

  Serial.printf("actual window: %.1f ms\n", actualMs);
  Serial.println("motor | counts | rev   | avg rpm | vs mean");
  for (int i = 0; i < N_MOTORS; i++) {
    float rev = (float)d[i] / COUNTS_PER_REV;
    float rpm = rev / (actualMs / 60000.0f);
    float dev = (mean != 0.0f) ? ((float)d[i] - mean) / fabsf(mean) * 100.0f : 0.0f;
    Serial.printf("%s    | %ld | %.2f | %.1f | %+.1f %%\n", MOT_NAME[i], (long)d[i], rev, rpm, dev);
  }
  int32_t mn = d[0], mx = d[0];
  for (int i = 1; i < N_MOTORS; i++) { if (d[i] < mn) mn = d[i]; if (d[i] > mx) mx = d[i]; }
  Serial.printf("mean=%.1f  min=%ld  max=%ld  spread=%.1f %% of mean\n",
                mean, (long)mn, (long)mx, (mean != 0.0f) ? (float)(mx - mn) / fabsf(mean) * 100.0f : 0.0f);
  Serial.printf("CSV,%d,%d,%ld,%ld,%ld,%ld\n", duty, ms, (long)d[0], (long)d[1], (long)d[2], (long)d[3]);
  Serial.println("TEST done (motors braked)");
}

static void handleLine(char *s) {
  while (*s == ' ') s++;
  if (!strncasecmp(s, "test", 4)) {
    s += 4;
    int duty = TEST_DUTY, ms = TEST_MS;
    char *end;
    long a = strtol(s, &end, 10);
    if (end != s) {
      duty = (int)a;
      s = end;
      while (*s == ',' || *s == ' ') s++;
      long b = strtol(s, &end, 10);
      if (end != s) ms = (int)b;
    }
    runTest(duty, ms);
    return;
  }
  Serial.println("usage: test  |  test duty  |  test duty,ms   (duty -255..255)");
}

void setup() {
  Serial.begin(115200);
  analogWriteFreq(PWM_FREQ);
  analogWriteRange(255);
  for (int i = 0; i < N_MOTORS; i++) {
    pinMode(MOT[i].cw, OUTPUT);  digitalWrite(MOT[i].cw, LOW);
    pinMode(MOT[i].ccw, OUTPUT); digitalWrite(MOT[i].ccw, LOW);
    pinMode(MOT[i].en, OUTPUT);  analogWrite(MOT[i].en, 0);
  }
  encInit();
  Serial.println("Motor consistency tester ready. Send: test  |  test duty  |  test duty,ms");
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
}