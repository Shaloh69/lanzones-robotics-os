// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON data model v2: tuning, strategies (spec 2.2 + advanced motion
// control addendum), profiles, persistence.
// All edits happen in RAM; flash is written only on explicit Save actions
// (spec 6.1/6.2 — batched writes, never during RUN MODE, never per keypress).
#pragma once
#include <Arduino.h>
#include <LzConfig.h>

#include "pin_config.h"  // TALON_DEFAULT_* per-board defaults

// ---------------- Phase types ----------------
// New v2 types appended so v1 indices keep their meaning in code.
enum PhaseType : uint8_t {
  // SEARCH
  PH_SEARCH_SPIN, PH_SEARCH_SWEEP, PH_SEARCH_CHARGE,
  // ATTACK
  PH_ATT_RAM, PH_ATT_CURVE, PH_ATT_SIDE,
  // RETREAT
  PH_RET_BACKTURN, PH_RET_BACKONLY, PH_RET_CENTER,
  // addendum
  PH_SEARCH_CRAWL,   // slow probing creep, own speed field (addendum 1.4)
  PH_ANGLED_TURN,    // precise angle + direction (addendum 1.5)
  PH_WAIT,           // stand still, sensors live (counter-attack styles)
  PH_SEARCH_FWD,     // drive straight forward at Search speed (default search)
  PH_TYPE_COUNT
};
// TR_CONTACT (spec, this pass): the front bumper microswitch — a genuine
// "contact made" confirmation, distinct from ToF proximity.
// TR_LOST: the opponent has been out of sight (all enabled sensors, within
// Detect range) for TALON_LOST_MS — ends an attack so the loop goes back
// to searching instead of ramming blind.
enum PhaseTrigger : uint8_t { TR_TIME, TR_OPPONENT, TR_EDGE, TR_CONTACT, TR_LOST, TR_COUNT };
#define TALON_LOST_MS 300

static inline bool phaseIsAttack(uint8_t t) {
  return t >= PH_ATT_RAM && t <= PH_ATT_SIDE;
}
static inline bool phaseIsRetreat(uint8_t t) {
  return t >= PH_RET_BACKTURN && t <= PH_RET_CENTER;
}
static inline bool phaseIsSearch(uint8_t t) {
  return t <= PH_SEARCH_CHARGE || t == PH_SEARCH_CRAWL || t == PH_WAIT ||
         t == PH_SEARCH_FWD;
}
static inline bool phaseIsSpinSweep(uint8_t t) {
  return t == PH_SEARCH_SPIN || t == PH_SEARCH_SWEEP;
}

extern const char *const PHASE_TYPE_NAMES[PH_TYPE_COUNT];
enum EdgeMode : uint8_t { EDGE_NORMAL, EDGE_INVERTED, EDGE_OFF };
extern const char *const EDGE_MODE_NAMES[3];
extern const char *const PHASE_TRIG_NAMES[TR_COUNT];
extern const char *const RETREAT_NAMES[3];
extern const char *const RESUME_NAMES[3];     // Edge Escape resume behavior
extern const char *const SLIP_RESP_NAMES[3];  // traction response
extern const char *const IGN_SENSOR_NAMES[8]; // ignore-window multi-select
extern const char *const OPP_SENSOR_NAMES[5]; // short names, index order

// ---------------- Opponent distance sensor models (this pass) ------------
// Analog boards convert ADC millivolts to mm with each model's curve; ToF
// boards ignore this (they measure mm directly).
enum SensorModel : uint8_t {
  SM_GP2Y0A21,   // Sharp 10-80 cm
  SM_GP2Y0A02,   // Sharp 20-150 cm
  SM_GP2Y0A41,   // Sharp 4-30 cm
  SM_DIGITAL_LO, // on/off module, output LOW = object (JS40F, E18-D80NK)
  SM_DIGITAL_HI, // on/off module, output HIGH = object
  SM_COUNT
};
extern const char *const SENSOR_MODEL_NAMES[SM_COUNT];
extern const char *const SENSOR_FILTER_NAMES[3];

// ---------------- Sensor Ignore Window mask (addendum 1.6) ----------------
enum : uint8_t {
  IGN_TOF_FRONT = 1 << 0,  // Center — opponent distance sensors (ToF or analog)
  IGN_TOF_AL    = 1 << 1,  // Left
  IGN_TOF_AR    = 1 << 2,  // Right
  IGN_TOF_WL    = 1 << 3,  // Side-Left
  IGN_TOF_WR    = 1 << 4,  // Side-Right
  IGN_EDGE_L    = 1 << 5,
  IGN_EDGE_R    = 1 << 6,
  IGN_CONTACT   = 1 << 7,  // bump/contact microswitch (this pass)
};
// Sensor array index (0=Side-L,1=Left,2=Center,3=Right,4=Side-R) -> bit
extern const uint8_t TOF_IGN_BIT[5];

// ---------------- Phase ----------------
struct Phase {
  uint8_t type = PH_SEARCH_SPIN;
  uint8_t trigger = TR_TIME;
  uint16_t durDs = 20;        // deciseconds
  uint16_t rampMs = 0;        // ATTACK ramp-up / RETREAT ramp-down; 0=instant
  uint8_t searchRadius = 0;   // Spin/Sweep: 0=in-place .. 100=straight arc
  uint8_t crawlPct = 25;      // Crawl speed (own field, addendum 1.4)
  int16_t angleDeg = 45;      // Angled Turn target angle (15 deg steps)
  uint8_t angleCW = 1;        // 1=clockwise
  uint16_t ignoreMs = 0;      // Sensor Ignore Window at phase start
  uint8_t ignoreMask = 0;     // IGN_* bits muted during the window
};

#define TALON_MAX_PHASES 8
struct Strategy {
  char name[LZ_NAME_LEN] = "";
  uint8_t used = 0;
  uint8_t phaseCount = 0;
  Phase phases[TALON_MAX_PHASES];
  uint16_t giveUpDs = 40;       // give-up safety timer (spec 2.2)
  uint8_t giveUpRetreat = 0;    // RETREAT_NAMES index
  // Edge Escape (addendum 1.7) — strategy-level interrupt, always on;
  // suppressed only via a phase's ignore window that includes Edge-L/R.
  uint8_t escapeManeuver = 0;   // RETREAT_NAMES index
  uint8_t escapeResume = 0;     // RESUME_NAMES index
  // Match Timer + Aggression Boost (addendum 1.8)
  uint16_t matchDurS = 180;     // match duration, seconds (3:00)
  uint16_t boostThreshS = 20;   // remaining-seconds threshold; 0 = disabled
  uint8_t boostPhase = 0;       // phase index to jump to on boost
  // After the last phase, continue from this phase (0 = restart). Lets an
  // opening move (side-step, back-away...) run ONCE, then loop the rest.
  // Also where "Restart" (escape resume) and the give-up retreat return to.
  uint8_t loopTo = 0;
};

// ---------------- Tuning / configuration ----------------
struct TalonTuning {
  // Steering PID on the target's BEARING (sensor angle, see pin_config.h):
  // error 1.0 = 15 deg off centre -> kp*10 % differential.
  float kp = 2.0f, ki = 0.0f, kd = 0.05f;
  int16_t maxFwdPct = 80, maxRevPct = 60;
  int16_t edgeThreshold = 500;   // retained for digital-edge polarity docs
  int16_t tofZeroOffsetMm = 0;   // distance offset, all opponent sensors
  uint8_t motorMode = TALON_DEFAULT_MOTOR_MODE;  // 0=ESC 1=H-bridge 2=Dual-PWM
  uint8_t closedLoop = 0;
  uint8_t autoStopFlip = 1;
  int16_t tiltLimitDeg = 60;
  int16_t pushSense = 5;         // impact threshold, 0.1 g units
  float warnVoltage = 7.0f;
  uint8_t activeStrategy = 0;
  // Traction Control (addendum 1.1) — needs encoders + IMU
  uint8_t tractionEnable = 0;
  int16_t slipSense = 5;         // mismatch threshold (higher = less touchy)
  uint8_t slipResponse = 1;      // 0=Reduce Power, 1=Alert Only, 2=Retreat
  // Edge module polarity (spec: Edge Calibration): 0 = Active-High
  // (module output HIGH on the white boundary), 1 = Active-Low.
  uint8_t edgePolarity = TALON_DEFAULT_EDGE_POLARITY;
  // Bump switch polarity, same convention (this pass): 0 = Active-High,
  // 1 = Active-Low. Default matches the wiring assumed before this
  // setting existed (a normally-open switch shorting to GND on contact).
  uint8_t bumpPolarity = 1;

  // ---- Motor output (this pass) ----
  int16_t pwmFreqHz = 25000;     // H-bridge/Dual-PWM carrier, BTS7960 max (ESC: 50 Hz)
  // Push PWM: while pushing head-on (attack phase + enemy this close, or
  // bump / impact) the motor PWM drops to pushFreqHz, back to pwmFreqHz after
  // the push. Low frequency = pulsed, "jumpy" drive; at a dead stall the
  // torque is the same either way (average current = duty x V / R), so this
  // is a test knob — the blackbox logs PUSH_PWM events to compare matches.
  // >= pwmFreqHz means OFF. ESP32 board only. DEFAULT = OFF (same as the
  // normal 25 kHz); enable it from SETTINGS > Motors > Push PWM freq to test.
  int16_t pushFreqHz = 25000;
  int16_t pushDistMm = 250;
  int16_t minDutyPct = 0;        // deadband: smallest non-zero output
  int16_t trimPct = 0;           // + slows RIGHT side, - slows LEFT (drift fix)
  uint8_t invertL = 0, invertR = 0;  // flip a side's direction in software
  int16_t accelPctS = 600;       // accel limit, %/s; 0 = off. 600 = 0->60% in
                                 // 0.1 s: no jolts/current spikes vs 11 kgf of
                                 // magnet down-force (escapes are never limited)
  int16_t steerMaxPct = 60;      // PID steering correction clamp
  // ---- Speeds / motion timing (were fixed constants) ----
  int16_t searchPct = 25;        // Spin/Sweep search speed — slow by default
  int16_t turnPct = 40;          // pivot speed: Angled Turn + retreat turns
  // Pivot time for 90 deg at Turn speed. Estimated from the CAD (580 RPM,
  // 42 mm wheels, 169 mm track: ~300 deg/s at 40%) — CALIBRATE with the
  // full-spin test in SETTINGS > Timing: every escape angle scales from it.
  int16_t turn90Ms = 300;
  int16_t backupMs = 700;        // retreat/escape reverse time
  // Edge-escape / give-up reverse: ALWAYS full power (user's call), for
  // backupMs. Separate from Max reverse so the escape ignores that limit.
  // 100% for 0.7 s is roughly 60 cm on the ring (est., 580 RPM motors) and
  // the rear has no edge sensor — SETTINGS > Timing shows the estimate.
  int16_t escRevPct = 100;
  int16_t escTurnMs = 500;       // RETREAT-phase turn time
  // Edge escape / give-up: after reversing, turn a RANDOM angle in
  // [min, max] degrees, away from the edge that tripped (both = random side)
  int16_t escAngleMin = 90, escAngleMax = 200;
  int16_t countdownS = 0;        // RUN MODE start countdown; 0 = start at once
                                 // (many rulesets require 5 s — set it in
                                 // SETTINGS > Timing > Countdown)
  // ---- Opponent sensors (this pass) ----
  int16_t detectMm = TALON_DEFAULT_DETECT_MM;  // "opponent seen" range
  uint8_t sensorEnable = 0x1F;   // bit i = sensor i in use (0=Side-L..4=Side-R)
  uint8_t sensorModel[5] = TALON_DEFAULT_SENSOR_MODELS;  // per board, pin_config.h
  uint8_t sensorFilter = 2;      // 0=Off 1=Median-3 2=Median-5 (smoothest)
  // Detect confirm: a sensor must be in range this long before it counts as
  // seeing the enemy, and out of range this long before it lets go — stops
  // seen/lost flicker making the robot twitch (blackbox: 1.7 flips/s).
  int16_t detectConfirmMs = 60;
  // Sensor baseline (TOOLS > Calibrate > Sensor baseline): each analog
  // sensor's reading with a CLEAR view. A Sharp that sees its own fascia /
  // blade-catcher (CAD: ~10 mm in front of the side lenses) idles high; a
  // target must then read baseMarginMv above that to count. 0 = not set.
  int16_t baseMv[5] = {0, 0, 0, 0, 0};
  int16_t baseMarginMv = 300;
  int16_t edgeConfirmMs = TALON_DEFAULT_EDGE_CONFIRM_MS;  // edge must hold this long
  uint8_t armEdgeCheck = 1;      // refuse to arm while an edge reads white
  // Per-side edge mode: EDGE_NORMAL / EDGE_INVERTED (flips that side on
  // top of the global Edge Polarity) / EDGE_OFF (not fitted: ignored, and
  // skipped by the arm checks — the bot can't see that side of the ring!).
  uint8_t edgeModeL = TALON_DEFAULT_EDGE_MODE, edgeModeR = TALON_DEFAULT_EDGE_MODE;
  // ---- IR remote (this pass) ----
  uint8_t remoteEnable = 1;      // 0 = ignore the remote entirely
  int16_t manualPct = 75;        // manual RC drive speed (# key cycles it);
                                 // MEGASUMO used 200/255 = 78%
  int16_t manualTurnPct = 75;    // manual RC pivot speed (MEGASUMO: same 78%)
  uint8_t manualEdgeStop = 0;    // 1 = manual can't drive FORWARD over white
};

#define TALON_MAX_PROFILES 5
struct TalonProfile {
  char name[LZ_NAME_LEN] = "";
  uint8_t used = 0;
  TalonTuning t;
};

#define TALON_MAX_STRATEGIES 9  // remote keys 1-9
struct TalonStore {
  TalonTuning cur;
  uint8_t lockedFlag = 0;  // Lock Config persists across power cycles (spec 1)
  TalonProfile profiles[TALON_MAX_PROFILES];
  Strategy strategies[TALON_MAX_STRATEGIES];
};
#define TALON_STORE_VERSION 19  // v19: no start countdown by default; older images load as defaults

extern TalonStore G;

void talonDefaults();
void talonLoadDefaultStrategies();  // talon_presets.cpp: slots 1-9 = presets
bool talonLoad();
bool talonSaveAll();
void talonSaveWithFeedback();
// ESP32: quietly saves settings ~3 s after they last changed (never during
// a match or blackbox session), so a reboot can't lose them. No-op on STM32
// (a flash-sector erase there blocks for seconds — explicit Save only).
void talonAutoSaveTick(uint32_t now);
