// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON hardware + RUN MODE engine (spec 2.x + advanced motion addendum).
// Board-independent: the sensor backend (talon_sens_*.cpp) fills opp[] and
// the raw edge flags; everything below runs the same on STM32 and ESP32.
//
// Real-time structure (spec 6.1):
//  - Sensor reads happen in talonHwTick() (main loop), non-blocking.
//  - A 200 Hz control tick computes steering PID from a snapshot and writes
//    motor PWM: a TIM5 ISR on STM32, an esp_timer callback on ESP32 (its own
//    task, possibly the other core - hence a spinlock instead of masking
//    interrupts). Multi-field updates use brief critical sections.
//
// Engine semantics decided with the team (2026-07-26):
//  - Edge Escape is the strategy-level edge interrupt; a phase whose OWN
//    trigger is Until-edge-detected keeps its trigger (advances normally)
//    and escape covers every other phase.
//  - Sensor Ignore Window filters TRIGGER evaluation only (opponent/edge
//    detection, give-up progress) - motion/aiming and Sensor Health always
//    use raw readings; time triggers unaffected (addendum 1.6).
#include "talon_hw.h"

#include <LzOS.h>
#include <LzUi.h>
#include <Wire.h>

#include "pin_config.h"
#include "talon_blackbox.h"
#include "talon_model.h"

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_timer.h>
static portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
#define CMD_LOCK() portENTER_CRITICAL(&cmdMux)
#define CMD_UNLOCK() portEXIT_CRITICAL(&cmdMux)
#define CTL_LOCK() portENTER_CRITICAL(&cmdMux)  // control tick is a task
#define CTL_UNLOCK() portEXIT_CRITICAL(&cmdMux)
#else
#include <HardwareTimer.h>
#define CMD_LOCK() noInterrupts()
#define CMD_UNLOCK() interrupts()
#define CTL_LOCK()  // control tick is the ISR: nothing can preempt it here
#define CTL_UNLOCK()
#endif

LzMotor motorL, motorR;
LzEncoder encL, encR;
OppSensor opp[5];
bool edgeL = false, edgeR = false;
bool edgeTripL = false, edgeTripR = false;
bool bumpContact = false;
bool expander2Ok = false;
ImuState imu;

static uint32_t lastImuMs = 0;
static float accMag = 1.0f;

// ---- motor command shared with the 200 Hz control tick ----
struct MotorCmd {
  volatile int16_t l = 0, r = 0;
  volatile bool steerPid = false;
  volatile int16_t base = 0;
  volatile int8_t dirIdx = 2;
  volatile int16_t bearingX10 = 0;  // target bearing, deg x10 (+ = left)
  volatile bool valid = false;
  volatile bool urgent = false;          // bypass the accel limit (escapes)
  volatile uint8_t slipScalePct = 100;  // traction "Reduce Power" response
};
static MotorCmd cmd;
static volatile bool motorsPaused = false;  // set while re-initialising PWM

static uint32_t pulseEnd = 0;
static bool pulsing = false;

// ---------------- PCF8574 #2: physical strategy-select switch -----------
static bool expander2Write(uint8_t val) {
  Wire.beginTransmission(TALON_EXPANDER2_ADDR);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool expander2Read(uint8_t &val) {
  if (Wire.requestFrom((int)TALON_EXPANDER2_ADDR, 1) != 1) return false;
  val = (uint8_t)Wire.read();
  return true;
}

// Polls a DIP/rotary switch on expander #2's P0-P2 (3-bit position, 0-7)
// and maps it directly to the Nth USED strategy slot. Debounced for
// mechanical switch bounce; only sampled while idle/post-match — a
// physical flick can never change the active strategy mid-match. Raw bits
// are read as the position value as-is; adjust the decode once the actual
// switch part (DIP vs. rotary, active-high vs. active-low) is chosen.
//
// Gated behind Lock Config (team decision, overturns the original "treat
// it like Quick Rematch" call): unlike Quick Rematch, which only resets
// run state, this changes which strategy actually FIGHTS — exactly what
// Lock Config exists to freeze. While locked, a new stable switch position
// is ignored outright (not queued — moving the switch again after
// unlocking is required) and reported on-screen once per change attempt,
// not on every poll.
static void stratSwitchTick(uint32_t now) {
  if (!expander2Ok) return;
  RunState rs = runState();
  if (rs != RS_IDLE && rs != RS_POSTMATCH) return;  // never mid-match
  static uint32_t lastPoll = 0, candT0 = 0;
  static uint8_t candidate = 0xFF, stable = 0xFF;
  if (now - lastPoll < 100) return;  // 10 Hz — plenty for a mechanical switch
  lastPoll = now;
  uint8_t v;
  if (!expander2Read(v)) return;
  uint8_t pos = v & 0x07;
  if (pos != candidate) {
    candidate = pos;
    candT0 = now;
  } else if (now - candT0 >= 50 && pos != stable) {  // 50 ms debounce
    stable = pos;  // absorbed either way — no deferred/queued apply on unlock
    if (OS.locked()) {
      Buzzer.play(SND_ERROR);
      Message.show("Locked - switch", "has no effect");
      return;
    }
    uint8_t n = 0;
    for (uint8_t i = 0; i < TALON_MAX_STRATEGIES; i++) {
      if (!G.strategies[i].used) continue;
      if (n == stable) {
        if (G.cur.activeStrategy != i) {
          G.cur.activeStrategy = i;  // RAM only — persists on next Save
          Buzzer.play(SND_CLICK);
          OS.requestRedraw();
        }
        break;
      }
      n++;
    }
  }
}

static bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static void imuInit() { imu.present = imuWrite(0x6B, 0x00); }

static void imuUpdate(uint32_t now) {
  if (!imu.present || now - lastImuMs < 20) return;  // 50 Hz
  lastImuMs = now;
  Wire.beginTransmission(IMU_I2C_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom((int)IMU_I2C_ADDR, 6) != 6) return;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  float fx = ax / 16384.0f, fy = ay / 16384.0f, fz = az / 16384.0f;
  float horiz = sqrtf(fx * fx + fy * fy);
  imu.tiltDeg = atan2f(horiz, fz) * 57.2958f;
  imu.flipped = (fz < 0);
  float mag = sqrtf(fx * fx + fy * fy + fz * fz);
  accMag = accMag * 0.7f + mag * 0.3f;
  if (fabsf(mag - accMag) > G.cur.pushSense * 0.1f) imu.impact = true;
}

// ---------------- opponent sensors (backend-independent) ----------------
bool oppSensorEnabled(uint8_t i) { return (G.cur.sensorEnable >> i) & 1; }

static bool oppSeen[5] = {};
bool oppSees(uint8_t i) { return i < 5 && oppSeen[i]; }

// hysteresis in time: flip a sensor's seen-state only after the raw
// in-range condition has disagreed with it for detectConfirmMs
static bool blindRun = false;
void runSetBlind(bool on) { blindRun = on; }
bool runBlind() { return blindRun; }

static void oppConfirmTick(uint32_t now) {
  static uint32_t since[5] = {};
  uint32_t hold = (uint32_t)(G.cur.detectConfirmMs > 0 ? G.cur.detectConfirmMs : 0);
  // blind test run: during the bout nothing ever counts as the enemy
  bool blind = blindRun && (runState() == RS_COUNTDOWN || runState() == RS_RUNNING);
  for (uint8_t i = 0; i < 5; i++) {
    bool raw = !blind && opp[i].ok && oppSensorEnabled(i) &&
               opp[i].mm <= G.cur.detectMm;
    if (raw == oppSeen[i]) {
      since[i] = now;
    } else if (now - since[i] >= hold) {
      oppSeen[i] = raw;
      since[i] = now;
    }
  }
}

static bool oppUsable(uint8_t i, uint8_t mask) {
  return oppSeen[i] && opp[i].ok && !(mask & TOF_IGN_BIT[i]);
}

int opponentDistMm() {
  int best = -1;
  for (uint8_t i = 0; i < 5; i++)
    if (oppUsable(i, 0) && (best < 0 || opp[i].mm < best)) best = opp[i].mm;
  return best;
}

int opponentDirIdx() {
  int best = -1, idx = 2;
  for (uint8_t i = 0; i < 5; i++)
    if (oppUsable(i, 0) && (best < 0 || opp[i].mm < best)) {
      best = opp[i].mm;
      idx = i;
    }
  return idx;
}

static const int8_t SENSOR_BEARING[5] = TALON_SENSOR_BEARINGS;

float opponentBearingDeg(bool *seen) {
  static float last = 0;
  static uint32_t lastMs = 0;
  float wsum = 0, bsum = 0;
  for (uint8_t i = 0; i < 5; i++)
    if (oppUsable(i, 0)) {
      float w = 1.0f / (opp[i].mm + 50.0f);  // closer sensors count more
      wsum += w;
      bsum += w * SENSOR_BEARING[i];
    }
  uint32_t now = millis();
  if (wsum > 0) {
    last = bsum / wsum;
    lastMs = now;
    if (seen) *seen = true;
    return last;
  }
  bool hold = lastMs && now - lastMs < 250;
  if (seen) *seen = hold;
  return hold ? last : 0;
}

// masked variant - used ONLY for transition-trigger / give-up evaluation
static int opponentDistMasked(uint8_t mask) {
  int best = -1;
  for (uint8_t i = 0; i < 5; i++)
    if (oppUsable(i, mask) && (best < 0 || opp[i].mm < best)) best = opp[i].mm;
  return best;
}

// Edge Confirm filter: a trip only counts once it has held for
// edgeConfirmMs (rejects specks/glare). 0 = instant, the default.
static void edgeFilterTick(uint32_t now) {
  static uint32_t tL = 0, tR = 0;
  static bool wasL = false, wasR = false;
  // per-side mode: Inverted flips that side; OFF (not fitted) ignores it —
  // unwired pins read as white through their pull-ups, so a missing sensor
  // would otherwise trigger edge escape forever.
  bool trL = G.cur.edgeModeL == EDGE_INVERTED ? !edgeTripL : edgeTripL;
  bool trR = G.cur.edgeModeR == EDGE_INVERTED ? !edgeTripR : edgeTripR;
  if (G.cur.edgeModeL == EDGE_OFF) trL = false;
  if (G.cur.edgeModeR == EDGE_OFF) trR = false;
  if (trL && !wasL) tL = now;
  if (trR && !wasR) tR = now;
  wasL = trL;
  wasR = trR;
  uint32_t hold = (uint32_t)(G.cur.edgeConfirmMs > 0 ? G.cur.edgeConfirmMs : 0);
  edgeL = trL && (now - tL) >= hold;
  edgeR = trR && (now - tR) >= hold;
}

// ---------------- 200 Hz control tick ----------------
// Output slew, per 5 ms tick. Why it matters: the BTS7960 BRAKES the motors
// whenever both inputs are low, and a hard cut or an instant forward->full
// reverse flip makes the biggest current transients the firmware can cause.
// The blackbox logged 12 BROWNOUT resets, always when the motors stopped or
// reversed — so:
//  - speeding up is limited by Accel limit (urgent commands excepted),
//  - slowing down / stopping ramps at STOP_RAMP (800 %/s: 100 -> 0 in
//    125 ms) except for urgent moves,
//  - a direction change always passes through zero, even when urgent, but
//    only FLIP_RAMP (3000 %/s: ~33 ms) so an edge escape still bites at once.
static const float STOP_RAMP = 800.0f / 200.0f;
static const float FLIP_RAMP = 3000.0f / 200.0f;

static float slewTo(float cur, float tgt, float aStep, float dStep, bool urgent) {
  bool flip = (cur > 0 && tgt < 0) || (cur < 0 && tgt > 0);
  float eff = flip ? 0.0f : tgt;  // a reversal goes through zero first
  if (fabsf(eff) <= fabsf(cur)) {  // slowing down (or heading to zero)
    float ds = urgent ? (flip ? FLIP_RAMP : 0.0f) : dStep;
    if (ds <= 0) return eff;
    return cur > 0 ? fmaxf(eff, cur - ds) : fminf(eff, cur + ds);
  }
  if (urgent || aStep <= 0) return eff;  // speeding up, unlimited
  return eff > cur ? fminf(eff, cur + aStep) : fmaxf(eff, cur - aStep);
}

// Min Duty (deadband): rescale 1..100 onto minDuty..100 so the first step
// above zero already turns the wheels. Then the per-side direction invert.
static int16_t shapeOut(float v, bool invert) {
  int16_t p = (int16_t)lroundf(v);
  int16_t md = G.cur.minDutyPct;
  if (p != 0 && md > 0) {
    int16_t m = (int16_t)(md + (int32_t)abs(p) * (100 - md) / 100);
    p = p > 0 ? m : (int16_t)-m;
  }
  return invert ? (int16_t)-p : p;
}

static void controlTick() {
  static float integ = 0, prevErr = 0, errF = 0;
  static float outL = 0, outR = 0;
  if (motorsPaused) return;
  CTL_LOCK();
  bool steer = cmd.steerPid && cmd.valid;
  int16_t base = cmd.base, cl = cmd.l, cr = cmd.r;
  float bearing = cmd.bearingX10 / 10.0f;
  bool urgent = cmd.urgent;
  uint8_t s = cmd.slipScalePct;  // traction "Reduce Power" (addendum 1.1)
  CTL_UNLOCK();

  float l, r;
  if (steer) {
    // error in "15 degree steps", + = target to the right (as before: an
    // angled sensor = 1.0); derivative on a low-passed error so a sensor
    // hand-over can't kick the motors
    float err = -bearing / 15.0f;
    integ += err * 0.005f;
    if (integ > 50) integ = 50;
    if (integ < -50) integ = -50;
    errF += 0.2f * (err - errF);
    float d = (errF - prevErr) * 200.0f;
    prevErr = errF;
    float lim = (float)G.cur.steerMaxPct;
    float st = G.cur.kp * err * 10.0f + G.cur.ki * integ + G.cur.kd * d;
    if (st > lim) st = lim;
    if (st < -lim) st = -lim;
    l = base + st;
    r = base - st;
  } else {
    integ = 0;
    prevErr = 0;
    errF = 0;
    l = cl;
    r = cr;
  }
  l = l * s / 100.0f;
  r = r * s / 100.0f;
  // Straight-line trim: + slows the right side, - slows the left
  int16_t t = G.cur.trimPct;
  if (t > 0) r = r * (100 - t) / 100.0f;
  else if (t < 0) l = l * (100 + t) / 100.0f;

  float aStep = urgent ? 0 : G.cur.accelPctS / 200.0f;  // per 5 ms tick
  float dStep = urgent ? 0 : STOP_RAMP;
  outL = slewTo(outL, l, aStep, dStep, urgent);
  outR = slewTo(outR, r, aStep, dStep, urgent);
  motorL.setPercent(shapeOut(outL, G.cur.invertL));
  motorR.setPercent(shapeOut(outR, G.cur.invertR));
}

#if defined(ARDUINO_ARCH_ESP32)
static esp_timer_handle_t ctlTimer = nullptr;
static void ctlTimerCb(void *) { controlTick(); }
static void controlTimerBegin() {
  esp_timer_create_args_t a = {};
  a.callback = ctlTimerCb;
  a.name = "talon_ctl";
  if (esp_timer_create(&a, &ctlTimer) == ESP_OK)
    esp_timer_start_periodic(ctlTimer, 5000);  // 200 Hz
}
#else
static HardwareTimer ctlTimer(TIM5);
static void controlTimerBegin() {
  ctlTimer.setOverflow(200, HERTZ_FORMAT);
  ctlTimer.attachInterrupt(controlTick);
  ctlTimer.resume();
}
#endif

// ---------------- motors ----------------
static bool pushActive = false;   // low push PWM frequency applied
static bool testFreqActive = false;

// Switch both motors' PWM carrier while running. The control tick is paused
// for the instant of the change so no duty write lands mid-reconfigure.
static void motorsSetFrequency(uint32_t hz) {
  motorsPaused = true;
#if defined(ARDUINO_ARCH_ESP32)
  delayMicroseconds(200);  // let an in-flight control tick finish
#endif
  motorL.setFrequency(hz);
  motorR.setFrequency(hz);
  motorsPaused = false;
}

static void motorsBeginAll() {
  pushActive = false;  // (re)initialised at the normal frequency
  testFreqActive = false;
  LzMotor::Mode m = G.cur.motorMode == 0   ? LzMotor::ESC
                    : G.cur.motorMode == 2 ? LzMotor::DUALPWM
                                           : LzMotor::HBRIDGE;
  uint32_t f = (uint32_t)(G.cur.pwmFreqHz > 0 ? G.cur.pwmFreqHz : 20000);
  motorL.begin(m, PIN_MOTOR_L_A, PIN_MOTOR_L_B, f);
  motorR.begin(m, PIN_MOTOR_R_A, PIN_MOTOR_R_B, f);
}

void talonHwBegin() {
  motorsBeginAll();
  encL.begin(PIN_ENC_L_A, PIN_ENC_L_B);
  encR.begin(PIN_ENC_R_A, PIN_ENC_R_B);
  sensBegin();
  expander2Ok = expander2Write(0xFF);  // all-input mode (strategy switch)
  imuInit();
  controlTimerBegin();
}

void talonMotorsReinit() {  // driver type / PWM frequency changed
  motorsPaused = true;
#if defined(ARDUINO_ARCH_ESP32)
  delayMicroseconds(200);  // let an in-flight control tick finish
#endif
  motorsBeginAll();
  motorsPaused = false;
}

static void cmdOpenLoop(int16_t l, int16_t r, bool urgent = false) {
  CMD_LOCK();
  cmd.steerPid = false;
  cmd.l = l;
  cmd.r = r;
  cmd.urgent = urgent;
  CMD_UNLOCK();
}

void talonMotorsStop() {
  pulsing = false;
  cmdOpenLoop(0, 0, false);  // soft stop: ramps down over ~125 ms (STOP_RAMP)
  if (testFreqActive) {  // a frequency bench test just ended
    testFreqActive = false;
    motorsSetFrequency((uint32_t)G.cur.pwmFreqHz);
  }
}

bool talonManualDrive(int16_t pctL, int16_t pctR, uint16_t holdMs) {
  if (runState() == RS_COUNTDOWN || runState() == RS_RUNNING) return false;
  cmdOpenLoop(pctL, pctR);
  pulseEnd = millis() + holdMs;
  pulsing = true;
  return true;
}

bool runPushFreqActive() { return pushActive; }

void talonMotorsTestPulseFreq(int16_t pctL, int16_t pctR, uint16_t ms, uint16_t hz) {
  if (runState() != RS_IDLE || G.cur.motorMode == 0) return;
  testFreqActive = true;
  motorsSetFrequency(hz);
  cmdOpenLoop(pctL, pctR);
  pulseEnd = millis() + ms;
  pulsing = true;
}

void talonMotorsTestPulse(int16_t pctL, int16_t pctR, uint16_t ms) {
  if (runState() != RS_IDLE) return;
  cmdOpenLoop(pctL, pctR);
  pulseEnd = millis() + ms;
  pulsing = true;
}

// ---------------- RUN MODE engine ----------------
static RunState rs = RS_IDLE;
static uint32_t rsT0 = 0;
static uint32_t matchT0 = 0;
static uint8_t phase = 0;
static uint32_t phaseT0 = 0;
static uint32_t giveUpT0 = 0;
static int bestDist = -1;
static uint32_t lastSeenMs = 0;  // TR_LOST: last time the opponent was seen
static uint8_t cdBeeps = 0;
static char stopReason[20] = "";
static const char *actionName = "IDLE";
static bool boosted = false;
static bool angleDone = false;
// Edge Escape sub-state
static bool escaping = false;
static uint32_t escT0 = 0;
// give-up retreat sub-state
static bool givingUp = false;
static uint32_t giveT0v = 0;
// traction
static bool slipFlag = false;
static uint32_t slipHoldUntil = 0, lastTracMs = 0;
static uint8_t slipCount = 0;

RunState runState() { return rs; }

uint8_t runPhaseIdx() { return phase; }
uint32_t runPhaseElapsedMs() { return rs == RS_RUNNING ? millis() - phaseT0 : 0; }
const char *runActionName() { return actionName; }
uint32_t runElapsedMs() { return rs == RS_RUNNING ? millis() - matchT0 : 0; }
const char *runStopReason() { return stopReason; }
bool runBoosted() { return boosted; }
bool tractionSlipActive() { return slipFlag; }
static uint32_t countdownTotalMs() {
  int16_t c = G.cur.countdownS;
  return (uint32_t)(c > 0 ? c : 0) * 1000;
}

uint16_t runCountdownMs() {
  if (rs != RS_COUNTDOWN) return 0;
  uint32_t e = millis() - rsT0, total = countdownTotalMs();
  return e >= total ? 0 : (uint16_t)(total - e);
}

static Strategy &activeStrategy() {
  uint8_t i = G.cur.activeStrategy;
  if (i >= TALON_MAX_STRATEGIES || !G.strategies[i].used) i = 0;
  return G.strategies[i];
}

uint32_t runMatchRemainingMs() {
  if (rs != RS_RUNNING) return (uint32_t)activeStrategy().matchDurS * 1000;
  uint32_t dur = (uint32_t)activeStrategy().matchDurS * 1000;
  uint32_t e = millis() - matchT0;
  return e >= dur ? 0 : dur - e;
}

void talonSnapshot(TalonSnap &o) {
  o.rs = rs;
  o.phase = phase;
  if (rs == RS_RUNNING)
    o.act = escaping ? 100 : givingUp ? 101 : activeStrategy().phases[phase].type;
  else if (rs == RS_COUNTDOWN) o.act = 102;
  else if (rs == RS_POSTMATCH) o.act = 104;
  else o.act = pulsing ? 105 : 103;
  CMD_LOCK();
  o.steer = cmd.steerPid && cmd.valid;
  o.cmdL = o.steer ? cmd.base : cmd.l;
  o.cmdR = o.steer ? cmd.base : cmd.r;
  o.dirIdx = cmd.dirIdx;
  CMD_UNLOCK();
  o.escaping = escaping;
  o.givingUp = givingUp;
  o.boosted = boosted;
  o.slip = slipFlag;
  o.push = pushActive;
  o.remMs = runMatchRemainingMs();
}

static bool armed = false;  // armed, waiting for GO (motors off)

// Everything that must be true before the robot is allowed to move.
static bool preflightOk() {
  Strategy &s = activeStrategy();
  if (!s.used || s.phaseCount == 0) {
    Buzzer.play(SND_ERROR);
    return false;
  }
  // Safety interlock (spec 2.1): never arm blind to the boundary — if the
  // edge sensors show FAIL in Sensor Health, refuse with an explanation.
  bool anyEdge = G.cur.edgeModeL != EDGE_OFF || G.cur.edgeModeR != EDGE_OFF;
  if (anyEdge && !sensEdgeHwOk()) {  // both OFF = deliberately none fitted
    Buzzer.play(SND_ERROR);
    Leds.setState(LZLED_FAULT);
    Message.show("Cannot arm: edge", "sensors FAIL. Fix!");
    return false;
  }
  // Arm Edge Check (CONFIG > Sensors): the bot starts on the dark ring, so
  // an edge already reading white means wrong polarity or a cut wire (the
  // ESP32's pull-ups make a cut wire read HIGH) — catch it before it moves.
  if (G.cur.armEdgeCheck && (edgeL || edgeR)) {
    Buzzer.play(SND_ERROR);
    Leds.setState(LZLED_FAULT);
    Message.show(edgeL && edgeR ? "Cannot arm: edges" : edgeL ? "Cannot arm: edge L"
                                                              : "Cannot arm: edge R",
                 "see white. Polarity?");
    return false;
  }
  return true;
}

bool runArmed() { return armed; }

void runDisarm() {
  if (!armed) return;
  armed = false;
  Leds.setState(rs == RS_POSTMATCH ? LZLED_POSTMATCH : LZLED_READY);
  OS.requestRedraw();
}

bool runArm() {
  if (rs != RS_IDLE && rs != RS_POSTMATCH) return false;
  if (!preflightOk()) return false;
  armed = true;
  Leds.setState(LZLED_STANDBY);  // red on = armed, motors off
  Buzzer.play(SND_CONFIRM);
  OS.requestRedraw();
  return true;
}

void runStart() {  // GO: initial run AND Quick Rematch: full state reset
  Strategy &s = activeStrategy();
  if (!preflightOk()) return;
  armed = false;
  rs = RS_COUNTDOWN;
  rsT0 = millis();
  cdBeeps = 0;
  stopReason[0] = 0;
  boosted = false;
  escaping = false;
  givingUp = false;
  slipFlag = false;
  cmd.slipScalePct = 100;
  OS.setRunActive(true);
  Leds.startCountdown(countdownTotalMs());  // LED countdown = OLED number
  actionName = "COUNTDOWN";
  uint8_t slot = &s - G.strategies;  // blackbox: one session per bout
  bbBegin(BB_MATCH, slot);
  bbEvent(BB_EV_COUNTDOWN, slot);
  if (blindRun) bbEvent(BB_EV_BLIND, 1);  // log: enemy sensors ignored
}

void runArmOrGo() {
  if (armed) runStart();
  else runArm();
}

void runAbort(const char *reason) {
  armed = false;
  rs = RS_IDLE;
  talonMotorsStop();
  OS.setRunActive(false);
  Leds.setState(LZLED_READY);
  snprintf(stopReason, sizeof(stopReason), "%s", reason);
  actionName = "IDLE";
  bbEnd(reason);
}

static void postMatch(const char *reason) {
  armed = false;
  rs = RS_POSTMATCH;
  talonMotorsStop();
  OS.setRunActive(false);
  Leds.setState(LZLED_POSTMATCH);
  snprintf(stopReason, sizeof(stopReason), "%s", reason);
  actionName = "POST-MATCH";
  Buzzer.play(SND_MATCH_START);
  bbEnd(reason);
}

static void enterPhase(uint8_t idx, uint32_t now, uint8_t cause = BB_C_START) {
  Strategy &s = activeStrategy();
  phase = (idx < s.phaseCount) ? idx : 0;
  phaseT0 = now;
  angleDone = false;
  imu.impact = false;
  bbEvent(BB_EV_PHASE, phase, (int16_t)(s.phases[phase].type | (cause << 8)));
}

// phase after the current one; past the end wraps to the strategy's loop
// point (so an opening runs once)
static uint8_t nextPhase(const Strategy &s) {
  if (phase + 1 < s.phaseCount) return (uint8_t)(phase + 1);
  return s.loopTo < s.phaseCount ? s.loopTo : 0;
}

// active phase's ignore mask, valid only inside its window (addendum 1.6)
static uint8_t curIgnoreMask(uint32_t now) {
  Strategy &s = activeStrategy();
  Phase &p = s.phases[phase];
  return (p.ignoreMs && (now - phaseT0) < p.ignoreMs) ? p.ignoreMask : 0;
}

// shared retreat-style motion patterns (RETREAT phases, Edge Escape,
// give-up retreat). kind: 0=Backup+Turn 1=Backup-only 2=Center.
// Timings come from CONFIG > Motion Timing (Backup time / Escape turn).
static uint32_t retreatLenMs(uint8_t kind) {
  uint32_t b = (uint32_t)G.cur.backupMs, t = (uint32_t)G.cur.escTurnMs;
  uint32_t len = kind == 0 ? b + t : kind == 1 ? b : b + t + b;
  return len ? len : 1;
}

// Edge escape / give-up turn, chosen fresh each time they start: a random
// angle in [escAngleMin, escAngleMax] (time from Turn 90 time), turning AWAY
// from the edge that tripped. -1 = use the fixed escTurnMs, turning right.
static int32_t escTurnMsPick = -1;
static int8_t escTurnDir = 1;  // +1 = pivot right, -1 = pivot left

// Returns the chosen turn as signed degrees (+ right, - left) for the log.
static int16_t pickEscapeTurn(bool edgeLeft, bool edgeRight) {
  int16_t lo = G.cur.escAngleMin, hi = G.cur.escAngleMax;
  if (hi < lo) hi = lo;
  if (hi > 200) hi = 200;  // hard ceiling: never more than 200 deg
  if (lo > hi) lo = hi;
  long deg = random(lo, hi + 1);
  long ms = deg * G.cur.turn90Ms / 90;
  // belt and braces against a bad Turn 90 calibration: no escape turn runs
  // longer than the time 200 deg should take, plus 25 %
  long cap = 200L * G.cur.turn90Ms / 90 * 5 / 4;
  if (ms > cap) ms = cap;
  escTurnMsPick = ms;
  if (edgeLeft && !edgeRight) escTurnDir = 1;        // white on the left: go right
  else if (edgeRight && !edgeLeft) escTurnDir = -1;  // white on the right: go left
  else escTurnDir = random(2) ? 1 : -1;              // straight on: either way
  return (int16_t)(deg * escTurnDir);
}

static bool driveRetreatPattern(uint8_t kind, uint32_t el, float ramp,
                                bool urgent) {
  uint32_t b = (uint32_t)G.cur.backupMs;
  uint32_t t = (urgent && escTurnMsPick >= 0) ? (uint32_t)escTurnMsPick
                                              : (uint32_t)G.cur.escTurnMs;
  int16_t fwd = (int16_t)(G.cur.maxFwdPct * ramp);
  // urgent (edge escape / give-up): own reverse speed, not Max reverse
  int16_t rev = urgent ? (int16_t)-G.cur.escRevPct
                       : (int16_t)(-G.cur.maxRevPct * ramp);
  int16_t turn = (int16_t)(G.cur.turnPct * ramp * (urgent ? escTurnDir : 1));
  switch (kind) {
    case 0:  // Backup+Turn
      if (el < b) cmdOpenLoop(rev, rev, urgent);
      else if (el < b + t) cmdOpenLoop(turn, (int16_t)-turn, urgent);
      else return true;
      break;
    case 1:  // Backup-only
      if (el < b) cmdOpenLoop(rev, rev, urgent);
      else return true;
      break;
    default:  // Reposition-to-center
      if (el < b) cmdOpenLoop(rev, rev, urgent);
      else if (el < b + t) cmdOpenLoop(turn, (int16_t)-turn, urgent);
      else if (el < b + t + b) cmdOpenLoop((int16_t)(fwd / 2), (int16_t)(fwd / 2), urgent);
      else return true;
      break;
  }
  return false;
}

static void drivePhase(uint32_t now) {
  Strategy &s = activeStrategy();
  Phase &p = s.phases[phase];
  uint32_t el = now - phaseT0;
  // ramp-up/ramp-down factor (addendum 1.2): 0 = instant
  float ramp = 1.0f;
  if (p.rampMs > 0 && (phaseIsAttack(p.type) || phaseIsRetreat(p.type))) {
    ramp = (float)el / p.rampMs;
    if (ramp > 1.0f) ramp = 1.0f;
  }
  int16_t fwd = (int16_t)(G.cur.maxFwdPct * ramp);
  int16_t rev = (int16_t)(-G.cur.maxRevPct * ramp);
  actionName = PHASE_TYPE_NAMES[p.type];

  switch (p.type) {
    case PH_SEARCH_SPIN:
    case PH_SEARCH_SWEEP: {
      // differential-speed search radius (addendum 1.3):
      // outer = s, inner = s*(2r-100)/100 -> r=0 pure spin, r=100 straight
      int16_t s0 = G.cur.searchPct;
      int16_t inner = (int16_t)((int32_t)s0 * (2 * p.searchRadius - 100) / 100);
      bool swap = (p.type == PH_SEARCH_SWEEP) && ((el / 1000) & 1);
      cmdOpenLoop(swap ? inner : s0, swap ? s0 : inner);
      break;
    }
    case PH_SEARCH_FWD:  // straight forward, slow (Search speed)
      cmdOpenLoop(G.cur.searchPct, G.cur.searchPct);
      break;
    case PH_WAIT:  // stand still, watching (counter-attack styles)
      cmdOpenLoop(0, 0);
      break;
    case PH_SEARCH_CRAWL:  // addendum 1.4: own low speed
      cmdOpenLoop((int16_t)p.crawlPct, (int16_t)p.crawlPct);
      break;
    case PH_ANGLED_TURN: {  // addendum 1.5: timed pivot to target angle
      // open-loop: CONFIG > Motion Timing > Turn 90 time at Turn speed
      uint32_t target = (uint32_t)abs(p.angleDeg) * (uint32_t)G.cur.turn90Ms / 90;
      if (!angleDone && el < target) {
        int16_t s0 = G.cur.turnPct;
        if (p.angleCW) cmdOpenLoop(s0, (int16_t)-s0);
        else cmdOpenLoop((int16_t)-s0, s0);
      } else {
        angleDone = true;
        cmdOpenLoop(0, 0);  // hold; phase's trigger decides what's next
      }
      break;
    }
    case PH_SEARCH_CHARGE:
    case PH_ATT_RAM: {
      int8_t dirIdx = (int8_t)opponentDirIdx();  // motion uses raw sensors
      bool valid = false;
      float bearing = opponentBearingDeg(&valid);
      int16_t base = (p.type == PH_ATT_RAM) ? fwd : (int16_t)(fwd * 3 / 4);
      if (!valid) {  // target gone: straight ahead, not whatever L/R was left
        cmdOpenLoop(base, base);
        break;
      }
      CMD_LOCK();
      cmd.steerPid = true;
      cmd.urgent = false;
      cmd.base = base;
      cmd.dirIdx = dirIdx;
      cmd.bearingX10 = (int16_t)(bearing * 10.0f);
      cmd.valid = valid;
      CMD_UNLOCK();
      break;
    }
    case PH_ATT_CURVE: {
      // curve toward the target's real bearing (+ = left); +/-6 deg = ahead
      bool seen = false;
      float b = opponentBearingDeg(&seen);
      int16_t inner = (int16_t)(fwd / 2), outer = fwd;
      if (seen && b > 6) cmdOpenLoop(inner, outer);
      else if (seen && b < -6) cmdOpenLoop(outer, inner);
      else cmdOpenLoop(outer, (int16_t)(outer * 4 / 5));
      break;
    }
    case PH_ATT_SIDE: {
      if (el < (uint32_t)(p.durDs * 40))
        cmdOpenLoop(fwd, (int16_t)(fwd / 4));
      else
        cmdOpenLoop((int16_t)(fwd / 4), fwd);
      break;
    }
    case PH_RET_BACKTURN:
    case PH_RET_BACKONLY:
    case PH_RET_CENTER:
    default:
      (void)rev;
      {
        uint8_t kind = (uint8_t)(p.type - PH_RET_BACKTURN);
        driveRetreatPattern(kind, el % retreatLenMs(kind), ramp,
                            false);  // loop the pattern for duration
      }
      break;
  }
}

// traction / wheel-slip detection (addendum 1.1). Inert without encoders.
static void tractionTick(uint32_t now) {
  if (!G.cur.tractionEnable || !imu.present ||
      (!encL.present() && !encR.present())) {
    slipFlag = false;
    return;
  }
  if (now - lastTracMs < 50) return;
  lastTracMs = now;
  int32_t wheel = labs(encL.takeDelta()) + labs(encR.takeDelta());
  int16_t cmdMag = (int16_t)(abs(cmd.l) + abs(cmd.r));
  // wheels turning fast + commanded hard + IMU sees no acceleration change
  bool slipNow = cmdMag > 80 && wheel > (int32_t)(10 * G.cur.slipSense) &&
                 fabsf(accMag - 1.0f) < 0.02f * G.cur.slipSense;
  slipCount = slipNow ? (uint8_t)(slipCount + 1) : 0;
  if (slipCount >= 3) {  // ~150 ms sustained
    slipFlag = true;
    bbEvent(BB_EV_SLIP);
    switch (G.cur.slipResponse) {
      case 0:  // Reduce Power briefly, then reapply
        cmd.slipScalePct = 50;
        slipHoldUntil = now + 300;
        break;
      case 2:  // Trigger Retreat: trip the give-up timer immediately
        giveUpT0 = now - (uint32_t)activeStrategy().giveUpDs * 100 - 1;
        break;
      default:
        break;  // Alert Only: flag shows on Run screen / red LED
    }
    slipCount = 0;
  }
  if (slipHoldUntil && now > slipHoldUntil) {
    cmd.slipScalePct = 100;
    slipHoldUntil = 0;
  }
  if (slipFlag && !slipNow && slipCount == 0 && cmd.slipScalePct == 100)
    slipFlag = false;
}

static void engineTick(uint32_t now) {
  if (rs == RS_COUNTDOWN) {
    uint32_t e = now - rsT0;
    uint8_t sec = (uint8_t)(e / 1000);
    uint32_t total = countdownTotalMs();
    if (sec + 1 > cdBeeps && sec < total / 1000) {
      cdBeeps = (uint8_t)(sec + 1);
      Buzzer.play(SND_CLICK);
      OS.requestRedraw();
    }
    if (e >= total) {
      Buzzer.play(SND_MATCH_START);
      rs = RS_RUNNING;
      Leds.setState(LZLED_RUNNING);
      matchT0 = now;
      giveUpT0 = now;
      bestDist = -1;
      lastSeenMs = now;
      bbEvent(BB_EV_GO);
      enterPhase(0, now, BB_C_START);  // phase 0 = the opening, runs once
    }
    return;
  }
  if (rs != RS_RUNNING) return;

  Strategy &s = activeStrategy();
  Phase &p = s.phases[phase];
  uint8_t mask = curIgnoreMask(now);

  // --- IMU safety
  if (G.cur.autoStopFlip && imu.present &&
      (imu.flipped || imu.tiltDeg > G.cur.tiltLimitDeg)) {
    Buzzer.play(SND_ERROR);
    bbEvent(BB_EV_FLIP, 0, (int16_t)imu.tiltDeg);
    runAbort("FLIP AUTO-STOP");
    return;
  }

  // --- Match Timer (addendum 1.8): expiry -> post-match screen
  uint32_t matchDur = (uint32_t)s.matchDurS * 1000;
  uint32_t matchEl = now - matchT0;
  if (matchEl >= matchDur) {
    bbEvent(BB_EV_TIMEUP);
    postMatch("TIME UP");
    return;
  }
  // Aggression Boost: no clear win by threshold -> jump to boost phase
  if (!boosted && s.boostThreshS > 0 &&
      (matchDur - matchEl) <= (uint32_t)s.boostThreshS * 1000) {
    boosted = true;
    if (s.boostPhase < s.phaseCount) {
      bbEvent(BB_EV_BOOST, s.boostPhase);
      enterPhase(s.boostPhase, now, BB_C_BOOST);
      giveUpT0 = now;  // boost is a fresh commitment
      bestDist = -1;
      Buzzer.play(SND_LOWBATT);  // audible escalation cue
    }
  }

  tractionTick(now);

  // --- edge handling: masked edges are invisible to triggers AND escape
  bool eL = edgeL && !(mask & IGN_EDGE_L);
  bool eR = edgeR && !(mask & IGN_EDGE_R);
  if ((eL || eR) && !escaping && !givingUp) {
    if (p.trigger == TR_EDGE) {
      // phase explicitly listening for edge keeps its own trigger
      enterPhase(nextPhase(s), now, BB_C_EDGE);
    } else {
      escaping = true;  // Edge Escape interrupt (addendum 1.7)
      // reverse, then a random angle away from the edge — logged with the
      // exact turn picked so the blackbox shows what each escape did
      int16_t pick = pickEscapeTurn(eL, eR);
      bbEvent(BB_EV_ESCAPE, (uint8_t)((eL ? 1 : 0) | (eR ? 2 : 0)), pick);
      Leds.setState(LZLED_ESCAPE);
      escT0 = now;
      Buzzer.play(SND_CLICK);
    }
  }
  if (escaping) {
    actionName = "EDGE-ESCAPE";
    if (driveRetreatPattern(s.escapeManeuver, now - escT0, 1.0f, true)) {
      escaping = false;
      Leds.setState(LZLED_RUNNING);
      switch (s.escapeResume) {  // resume behavior (addendum 1.7)
        case 1:  // resume next phase in sequence
          enterPhase(nextPhase(s), now, BB_C_ESCAPE);
          break;
        case 2: {  // fall back to the first SEARCH phase of the loop —
                   // searched from the loop point so an opening dash (a
                   // Charge counts as search) isn't replayed
          uint8_t start = s.loopTo < s.phaseCount ? s.loopTo : 0;
          uint8_t tgt = start;
          for (uint8_t k = 0; k < s.phaseCount; k++) {
            uint8_t i = (uint8_t)((start + k) % s.phaseCount);
            if (phaseIsSearch(s.phases[i].type)) {
              tgt = i;
              break;
            }
          }
          enterPhase(tgt, now, BB_C_ESCAPE);
          break;
        }
        default:  // restart strategy (at the loop point, skipping the opening)
          enterPhase(s.loopTo, now, BB_C_ESCAPE);
          break;
      }
      bbEvent(BB_EV_ESCAPE_END, phase);
      giveUpT0 = now;
    }
    return;  // escape overrides phase motion
  }

  // --- give-up safety timer (uses masked distance: trigger-class logic)
  int dist = opponentDistMasked(mask);
  if (dist >= 0) lastSeenMs = now;
  bool bumpTrig = bumpContact && !(mask & IGN_CONTACT);
  if (dist >= 0 && (bestDist < 0 || dist < bestDist - 50)) {
    bestDist = dist;
    giveUpT0 = now;
  }
  if (imu.impact && phaseIsAttack(p.type)) giveUpT0 = now;
  // physical contact is unambiguous progress — resets give-up same as impact
  if (bumpTrig && phaseIsAttack(p.type)) giveUpT0 = now;
  if (!givingUp && phaseIsAttack(p.type) &&
      (now - giveUpT0) > (uint32_t)s.giveUpDs * 100) {
    givingUp = true;
    giveT0v = now;
    int16_t gpick = pickEscapeTurn(false, false);
    bbEvent(BB_EV_GIVEUP, 0, gpick);
  }
  if (givingUp) {
    actionName = "GIVE-UP RETREAT";
    if (driveRetreatPattern(s.giveUpRetreat, now - giveT0v, 1.0f, true)) {
      givingUp = false;
      bbEvent(BB_EV_GIVEUP_END);
      enterPhase(s.loopTo, now, BB_C_GIVEUP);
      giveUpT0 = now;
      bestDist = -1;
    }
    return;
  }

  // --- normal phase transitions (masked sensors; time unaffected)
  bool advance = false;
  switch (p.trigger) {
    case TR_TIME:
      advance = (now - phaseT0) >= (uint32_t)p.durDs * 100;
      break;
    case TR_OPPONENT:
      advance = dist >= 0;  // already limited to CONFIG > Sensors > Detect range
      break;
    case TR_EDGE:
      break;  // handled above
    case TR_CONTACT:
      advance = bumpTrig;
      break;
    case TR_LOST:  // out of sight long enough (and the phase ran a moment)
      advance = (now - lastSeenMs) >= TALON_LOST_MS &&
                (now - phaseT0) >= TALON_LOST_MS;
      break;
  }
  // Angled Turn with a Time trigger: duration counts AFTER the turn finishes
  if (p.type == PH_ANGLED_TURN && p.trigger == TR_TIME && !angleDone)
    advance = false;
  if (advance) {
    static const uint8_t TRIG_CAUSE[TR_COUNT] = {BB_C_TIME, BB_C_OPPONENT,
                                                 BB_C_EDGE, BB_C_CONTACT, BB_C_LOST};
    enterPhase(nextPhase(s), now, TRIG_CAUSE[p.trigger % TR_COUNT]);
  }

  drivePhase(now);
}

// ---------------- serial sensor stream ('@' toggles) ----------------
// One line every 200 ms: each opponent sensor as raw/mm (raw = mV on the
// analog board, mm on ToF; mm '-' = nothing in range, 'X' = not answering)
// plus the edge inputs before (raw) and after per-side mode/filters.
static bool sensStream = false;
// ---------------- motor pin self-test ('T' over serial) ----------------
// Does each motor-driver input pin really follow the ESP32's output? Each
// pin is driven as a plain GPIO — 3 ms HIGH, then LOW — and read back, with
// the red status LED pin (IO13) as a known-good control. A pin that can't
// reach HIGH or LOW is shorted or the ESP32's pad is damaged. One pin at a
// time and 3 ms is far too short to move the robot. Idle only.
#if defined(ARDUINO_ARCH_ESP32)
static void motorPinSelfTest() {
  if (rs != RS_IDLE) {
    Serial.println(F("[MOTOR] pin test only when idle"));
    return;
  }
  motorsPaused = true;
  delayMicroseconds(300);
  motorL.stop();
  motorR.stop();
  static const uint8_t pins[5] = {PIN_MOTOR_L_A, PIN_MOTOR_L_B, PIN_MOTOR_R_A,
                                  PIN_MOTOR_R_B, LZ_PIN_LED_RED};
  static const char *const names[5] = {"L fwd (1PWMA)", "L rev (1PWMB)",
                                       "R fwd (2PWMA)", "R rev (2PWMB)",
                                       "control: red LED"};
  Serial.println(F("[MOTOR] pin test (3 ms pulses, read back):"));
  for (uint8_t i = 0; i < 5; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(pins[i]);
#else
    ledcDetachPin(pins[i]);
#endif
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], HIGH);
    delay(3);
    int hi = digitalRead(pins[i]);
    digitalWrite(pins[i], LOW);
    delay(3);
    int lo = digitalRead(pins[i]);
    Serial.printf("[MOTOR]   IO%-2d %-17s high->%d low->%d  %s\n", pins[i], names[i],
                  hi, lo, (hi == 1 && lo == 0) ? "OK" : "FAIL");
  }
  motorsBeginAll();  // hand the pins back to the PWM driver
  Leds.begin();      // and the LED pin to the LED driver
  motorsPaused = false;
  Serial.println(F("[MOTOR] done"));
}
#endif

void lzSerialKeyHook(char c) {
  bbSerialKey(c);  // '$' list / '%' '&' dump the blackbox
#if defined(ARDUINO_ARCH_ESP32)
  if (c == 'T') {
    motorPinSelfTest();
    return;
  }
#endif
  if (c != '@') return;
  sensStream = !sensStream;
  Serial.println(sensStream ? F("[SEN] stream ON") : F("[SEN] stream OFF"));
}

static void sensStreamTick(uint32_t now) {
  static uint32_t last = 0;
  if (!sensStream || now - last < 200) return;
  last = now;
  char line[160];
  size_t n = (size_t)snprintf(line, sizeof(line), "[SEN] %lu", (unsigned long)now);
  for (uint8_t i = 0; i < 5 && n < sizeof(line); i++) {
    const OppSensor &o = opp[i];
    char mm[8];
    if (!o.present) snprintf(mm, sizeof(mm), "X");
    else if (o.mm < 0) snprintf(mm, sizeof(mm), "-");
    else snprintf(mm, sizeof(mm), "%d", o.mm);
    n += (size_t)snprintf(line + n, sizeof(line) - n, " %s=%u/%s%s",
                          OPP_SENSOR_NAMES[i], (unsigned)o.raw, mm,
                          oppSeen[i] ? "*" : "");
  }
  if (n < sizeof(line))
    snprintf(line + n, sizeof(line) - n, " | edgeRaw L=%d R=%d -> L=%d R=%d",
             edgeTripL, edgeTripR, edgeL, edgeR);
  Serial.println(line);
}

// ---------------- push PWM frequency (ESP32) ----------------
// Pushing = an attack phase (ram / curve / side / charge) AND something is
// really in contact: bump switch, impact, or a confirmed enemy within
// pushDistMm. Enter at once; leave after 400 ms without it (switching the
// carrier is not free, so no flapping). Never during escape / give-up.
static void pushFreqTick(uint32_t now) {
#if defined(ARDUINO_ARCH_ESP32)
  static uint32_t lastTrue = 0;
  bool enabled = G.cur.motorMode != 0 && G.cur.pushFreqHz < G.cur.pwmFreqHz;
  bool want = false;
  if (enabled && rs == RS_RUNNING && !escaping && !givingUp) {
    Strategy &s = activeStrategy();
    uint8_t t = s.phases[phase].type;
    if (phaseIsAttack(t) || t == PH_SEARCH_CHARGE) {
      int d = opponentDistMm();
      want = bumpContact || imu.impact || (d >= 0 && d <= G.cur.pushDistMm);
    }
  }
  bool forceOff = !enabled || rs != RS_RUNNING || escaping || givingUp;
  if (want) {
    lastTrue = now;
    if (!pushActive) {
      pushActive = true;
      motorsSetFrequency((uint32_t)G.cur.pushFreqHz);
      bbEvent(BB_EV_PUSH, 1, G.cur.pushFreqHz);
    }
  } else if (pushActive && (forceOff || now - lastTrue >= 400)) {
    pushActive = false;
    motorsSetFrequency((uint32_t)G.cur.pwmFreqHz);
    bbEvent(BB_EV_PUSH, 0, G.cur.pwmFreqHz);
  }
#else
  (void)now;
#endif
}

void talonHwTick(uint32_t now) {
  sensStreamTick(now);
  sensUpdate(now);
  oppConfirmTick(now);
  edgeFilterTick(now);
  imuUpdate(now);
  stratSwitchTick(now);
  engineTick(now);
  pushFreqTick(now);
  bbTick(now);
  if (pulsing && (int32_t)(now - pulseEnd) >= 0) talonMotorsStop();
}
