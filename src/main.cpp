// T PRO plain line follower (25 Dec 2026). No maze, no path memory, no encoders: PD on the ARC8 only.
// Same control loop as the "Line follower simulator" page, run at the page's 2 ms step so KP / KD carry over 1:1.
// Pins: ../PINS_AND_CONNECTIONS.txt (same glue as MAZE_FW/src/main.cpp).
//
// KEY (PA0, or GO on v5):
//   press 1  -> 1 s later the robot wiggles on the line for ~2 s to calibrate (set it on the line first)
//   press 2  -> 1 s later it runs
//   press during calibration or a run -> stop
// Blue LED: slow blink = needs calibration, solid = calibrated and ready, fast blink = running.
// Red LED: on = finished in the box; blinking with blue = battery low (stopped for good).
#include <Arduino.h>

// ---------------------------------------------------------------- settings (tuned, see bottom of file)
const float BASE      = 1.00f;  // straight-line duty: full speed (motor-limited, ~0.77 m/s on 6.4 V)
const float MIN_BASE  = 1.00f;  // duty when the line is at the edge of the sensor bar (1.0 = no slow-down on curves)
const float PIVOT     = 1.00f;  // spin duty when the line is lost (sharp corners)
const float KP        = 0.30f;  // duty per sensor pitch of error
const float KD        = 0.60f;  // duty per sensor pitch of error change per 2 ms step
const uint32_t FINISH_MS = 120; // dark under >= 6 sensors this long = finish box (a crossing is shorter)
const float DARK      = 0.50f;  // normalised reading above this = sensor on the line
const int   WIDE_N    = 6;      // this many dark sensors = junction / crossing -> drive straight
const uint32_t LOST_MS = 1500;  // line lost this long = stop
const float SLEW      = 2.00f;  // max duty change per 2 ms step; 2.0 = off (was 0.10 = full reverse in 40 ms, guards the 5 V rail)
#define LINE_IS_BLACK 1         // 1 = black line on white (sim track); 0 = white line on black (Meshmerize floor)

// ---------------------------------------------------------------- pins
#ifdef BOARD_V5
static const uint8_t SENS[8] = {PB0, PA7, PA6, PA5, PA4, PA3, PA2, PA1};  // sensor 1 (robot left) .. 8 (right)
#define PIN_GO PA9
#else
static const uint8_t SENS[8] = {PA1, PA2, PA3, PA4, PA5, PA6, PA7, PB0};  // sensor 1 (robot left) .. 8 (right)
#endif
#define PIN_AIN1 PB13
#define PIN_AIN2 PB12
#define PIN_BIN1 PB15
#define PIN_BIN2 PA8
#define PIN_STBY PB14
#define PIN_PWMA PA15   // TIM2 ch1, left
#define PIN_PWMB PB3    // TIM2 ch2, right
#define PIN_KEY  PA0    // pressed = low
#define PIN_BLUE PC13   // lit = low
#define PIN_FIN  PB2    // red LED, lit = high
#define PIN_BAT  PB1    // battery / 3

#ifdef BAT_LIPO
static const float BAT_STOP = 6.8f, BAT_STOP_RUN = 6.4f;
#else
static const float BAT_STOP = 6.2f, BAT_STOP_RUN = 5.8f;   // 2S LiFePO4, no BMS
#endif
static const float V_MOTOR_MAX = 99.0f;                    // no cap: motors get full battery voltage (was 7.3 V)
static const int MOT_L = +1, MOT_R = -1;                   // right motor mounted mirrored

// ---------------------------------------------------------------- motors
static HardwareTimer* pwmTim;
static void motorsInit() {
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, HIGH);
  pwmTim = new HardwareTimer(TIM2);
  pwmTim->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PIN_PWMA);
  pwmTim->setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PIN_PWMB);
  pwmTim->setOverflow(20000, HERTZ_FORMAT);
  pwmTim->setCaptureCompare(1, 0, RESOLUTION_12B_COMPARE_FORMAT);
  pwmTim->setCaptureCompare(2, 0, RESOLUTION_12B_COMPARE_FORMAT);
  pwmTim->resume();
}
static void motorSet(int ch, float p) {   // p -1..1, forward positive
  float s = p * (ch == 0 ? MOT_L : MOT_R);
  uint32_t duty = (uint32_t)(fminf(fabsf(s), 1.0f) * 4095.0f);
  uint8_t in1 = ch == 0 ? PIN_AIN1 : PIN_BIN1, in2 = ch == 0 ? PIN_AIN2 : PIN_BIN2;
  if (duty < 20) { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); duty = 0; }   // short brake
  else if (s > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); }
  pwmTim->setCaptureCompare(ch + 1, duty, RESOLUTION_12B_COMPARE_FORMAT);
}
static float cmdL = 0, cmdR = 0, kmot = 1;
static float clamp1(float x) { return x > 1 ? 1 : x < -1 ? -1 : x; }
static float slew(float want, float was) { return want > was + SLEW ? was + SLEW : want < was - SLEW ? was - SLEW : want; }
static void drive(float l, float r) {     // called once per 2 ms step
  cmdL = slew(clamp1(l), cmdL); cmdR = slew(clamp1(r), cmdR);
  motorSet(0, cmdL * kmot); motorSet(1, cmdR * kmot);
}
static void motorsOff() { cmdL = cmdR = 0; motorSet(0, 0); motorSet(1, 0); }

// ---------------------------------------------------------------- sensors
static float lo[8], hi[8];
static bool calibrated = false;
static float v[8];                         // 0 = floor, 1 = line
static void readSensors() {
  for (int i = 0; i < 8; i++) {
    float raw = analogRead(SENS[i]), span = hi[i] - lo[i];
    float n = span > 50 ? (raw - lo[i]) / span : 0;          // ARC8: black = HIGH
    if (!LINE_IS_BLACK) n = 1 - n;
    v[i] = n < 0 ? 0 : n > 1 ? 1 : n;
  }
}

// ---------------------------------------------------------------- LEDs, battery
static void blue(bool on) { digitalWrite(PIN_BLUE, on ? LOW : HIGH); }
static void red(bool on) { digitalWrite(PIN_FIN, on ? HIGH : LOW); }
static float vbat = 0;
static float readBattery() { return analogRead(PIN_BAT) * (3.3f / 4095.0f) * 3.0f; }

// ---------------------------------------------------------------- states
enum State { IDLE, WAIT_CAL, CAL, WAIT_RUN, RUN, DONE, LOWBAT };
static State st = IDLE;
static uint32_t stT = 0;                   // ms the state started
static void go(State s) { st = s; stT = millis(); }

// run state (same names as the simulator)
static float lastErr = 0; static int lastSide = 0;
static bool wide = false, lost = false; static uint32_t wideSince = 0, lostSince = 0;
static bool finished = false;

static void runStep(uint32_t now) {
  int count = 0; float sum = 0, wsum = 0;
  for (int i = 0; i < 8; i++) { if (v[i] > DARK) count++; sum += v[i]; wsum += v[i] * (i - 3.5f); }

  if (count >= WIDE_N) {                           // junction / crossing: straight on; long = finish box
    if (!wide) { wide = true; wideSince = now; }
    if (now - wideSince > FINISH_MS) { finished = true; motorsOff(); go(DONE); return; }
    lost = false; drive(BASE, BASE); return;
  }
  wide = false;

  if (count == 0 || sum < 0.3f) {                  // line lost: spin toward the side it left
    if (!lost) { lost = true; lostSince = now; }
    if (now - lostSince > LOST_MS) { motorsOff(); go(DONE); return; }
    if (lastSide < 0) drive(-PIVOT, PIVOT);
    else if (lastSide > 0) drive(PIVOT, -PIVOT);
    else drive(BASE * 0.6f, BASE * 0.6f);
    return;
  }
  lost = false;

  float err = wsum / sum;                          // -3.5 (line under sensor 1, left) .. +3.5 (sensor 8, right)
  if (err < -1) lastSide = -1; else if (err > 1) lastSide = 1;
  if (v[0] > DARK) lastSide = -1;
  if (v[7] > DARK) lastSide = 1;
  float turn = KP * err + KD * (err - lastErr); lastErr = err;
  float base = BASE - (BASE - MIN_BASE) * (fabsf(err) / 3.5f);
  drive(base + turn, base - turn);
}

static void calStep(uint32_t t) {                  // wiggle on the spot: L 0.25 s, R 0.5 s, L 0.25 s, twice
  for (int i = 0; i < 8; i++) { float raw = analogRead(SENS[i]); if (raw < lo[i]) lo[i] = raw; if (raw > hi[i]) hi[i] = raw; }
  uint32_t ph = t % 1000; float w = 0.25f;
  if (t >= 2000) {
    motorsOff();
    calibrated = true;
    for (int i = 0; i < 8; i++) if (hi[i] - lo[i] < 300) calibrated = false;   // a sensor never saw the line
    go(IDLE); return;
  }
  if (ph < 250 || ph >= 750) drive(-w, w); else drive(w, -w);
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  pinMode(PIN_KEY, INPUT_PULLUP);
#ifdef BOARD_V5
  pinMode(PIN_GO, INPUT_PULLUP);
#endif
  pinMode(PIN_BLUE, OUTPUT); pinMode(PIN_FIN, OUTPUT); blue(false); red(false);
  analogReadResolution(12);
  motorsInit(); motorsOff();
  vbat = readBattery();
}

void loop() {
  static uint32_t lastUs = micros();
  uint32_t nowUs = micros();
  if (nowUs - lastUs < 2000) return;              // fixed 2 ms step (the simulator's DT)
  lastUs += 2000;
  if (nowUs - lastUs > 10000) lastUs = nowUs;     // fell behind: resync
  uint32_t ms = millis();

  // battery every 20 ms
  static uint32_t batT = 0, lowT = 0;
  if (ms - batT >= 20) {
    batT = ms; vbat += 0.1f * (readBattery() - vbat);
    bool moving = st == RUN || st == CAL;
    if (vbat > 3.0f && vbat < (moving ? BAT_STOP_RUN : BAT_STOP)) { if (!lowT) lowT = ms; } else lowT = 0;
    if (lowT && ms - lowT > (moving ? 2000u : 1000u)) go(LOWBAT);
    kmot = vbat > V_MOTOR_MAX ? V_MOTOR_MAX / vbat : 1.0f;
  }
  if (st == LOWBAT) { motorsOff(); digitalWrite(PIN_STBY, LOW); bool f = (ms / 150) % 2; blue(f); red(f); return; }

  // key: act on release
  static bool keyWas = false; static uint32_t keyDown = 0;
  bool key = digitalRead(PIN_KEY) == LOW;
#ifdef BOARD_V5
  key = key || digitalRead(PIN_GO) == LOW;
#endif
  if (key && !keyWas) keyDown = ms;
  if (!key && keyWas && ms - keyDown > 30) {
    if (st == RUN || st == CAL || st == WAIT_CAL || st == WAIT_RUN) { motorsOff(); go(IDLE); }
    else if (!calibrated) {
      for (int i = 0; i < 8; i++) { lo[i] = 4095; hi[i] = 0; }
      go(WAIT_CAL);
    } else {
      lastErr = 0; lastSide = 0; wide = lost = finished = false; cmdL = cmdR = 0;
      go(WAIT_RUN);
    }
  }
  keyWas = key;

  uint32_t t = ms - stT;
  switch (st) {
    case WAIT_CAL: motorsOff(); if (t >= 1000) go(CAL); break;
    case CAL:      calStep(t); break;
    case WAIT_RUN: motorsOff(); if (t >= 1000) go(RUN); break;
    case RUN:      readSensors(); runStep(ms); break;
    default:       motorsOff(); break;
  }
  // DONE -> next press starts a new run with the same calibration
  if (st == DONE) go(IDLE);

  // LEDs
  if (st == RUN) blue((ms / 100) % 2);
  else if (st == WAIT_CAL || st == WAIT_RUN || st == CAL) blue(true);
  else blue(calibrated ? true : (ms / 500) % 2);
  red(finished);
}

// ---------------------------------------------------------------- tuning record
// 25 Dec 2026, simulator page physics (2 ms step, 1st-order motor lag, IIT track tracing) with T PRO stats from WORKING_STATS.txt:
//   sensor lead 120 mm, track 115 mm, ARC8 pitch 12 mm (as MAZE_FW brain), top speed 0.77 m/s at full PWM on 6 V (bench 4 Dec).
// Grid of 2142 settings x 23 robots (motor lag 40/70/120 ms, top speed 0.65/0.77/0.90 m/s, noise 0.03/0.08,
// lead 115/125 mm, track 110/120 mm), plus a 40 ms reversal ramp: every setting finished, so this pick is the
// centre of the region whose KP / KD neighbours also all finish.
//   result: 16.2 s nominal, 20.5 s worst case; top 0.76 m/s; peak sideways accel 2.6 m/s^2 (no wheel slip expected).
//   BASE 0.9 = 16.8 s, 0.8 = 17.8 s, page firmware defaults (0.40 / 0.11 / 0.90) = 35.7 s.
// 25 Dec 2026 (user: "max speed, no limits"; flashed version in _versions/2026-12-25_LFR_FW_runs_perfect):
//   MIN_BASE 1.0, reversal ramp off, 7.3 V motor cap off; KP / KD kept. Sim 28/28 robots finish.
//   On LiFePO4 (6.5 V) this gains ~0.3 s only: the motors are already at full duty. Sim at 1.05 m/s (2S LiPo uncapped) = 12.3 s.
// Motor lag is an estimate: if it weaves on straights lower KP, if it overshoots corners raise KD.
