// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON hardware layer: motors, 5 opponent distance sensors, 2 digital edge
// sensors, optional bump switch + IMU, and the RUN MODE engine (spec 2.1 +
// advanced motion control addendum).
//
// Sensor backends (one is compiled per board, see pin_config.h):
//  - talon_sens_tof.cpp    STM32: 5x VL53L1X + edges/bump via PCF8574
//  - talon_sens_analog.cpp ESP32: 5x analog (Sharp-class) + direct GPIO edges
// Everything else — engine, control loop, IMU, strategy switch — is shared.
#pragma once
#include <Arduino.h>
#include <LzMotor.h>

extern LzMotor motorL, motorR;
extern LzEncoder encL, encR;

// ---------------- sensors ----------------
struct OppSensor {
  int16_t mm = -1;       // distance incl. offset; -1 = nothing in range
  uint16_t raw = 0;      // ToF: raw mm; analog: filtered ADC millivolts
  bool present = false;  // sensor responding / wired
  bool ok = false;       // valid in-range reading right now
};
// index: 0=Side-L, 1=Left, 2=Center, 3=Right, 4=Side-R
extern OppSensor opp[5];
extern bool edgeL, edgeR;        // edge state after polarity + confirm filter
extern bool bumpContact;         // front bumper microswitch (if fitted)
extern bool expander2Ok;         // PCF8574 #2 (strategy switch) responded

struct ImuState {
  bool present = false;
  float tiltDeg = 0;
  bool flipped = false;
  bool impact = false;
};
extern ImuState imu;

// Nearest/direction of an enabled sensor reading within CONFIG > Sensors >
// Detect range. Unmasked: used for motion/aiming and the Run screen.
int opponentDistMm();            // -1 = none
int opponentDirIdx();
// Target bearing in degrees (+ = left), closeness-weighted over the
// confirmed sensors using their real mounting angles. When the target
// drops out it holds the last bearing for 250 ms instead of snapping to 0.
// `seen` = a confirmed sensor (or the hold) has it.
float opponentBearingDeg(bool *seen);
bool oppSensorEnabled(uint8_t i);
// Confirmed detection: in Detect range steadily for Detect confirm ms (and
// held until it's been out of range that long). Everything that decides
// "the enemy is there" — strategy, steering, radar, Track test — uses this.
bool oppSees(uint8_t i);

// ---------------- sensor backend (per board) ----------------
extern bool edgeTripL, edgeTripR;  // polarity applied, before confirm filter
void sensBegin();
void sensUpdate(uint32_t now);
bool sensEdgeHwOk();               // false = edge hardware unreachable
const char *sensKindName();        // "ToF" / "IR"

// ---------------- lifecycle ----------------
void talonHwBegin();
void talonMotorsReinit();
void talonHwTick(uint32_t now);
void talonMotorsTestPulse(int16_t pctL, int16_t pctR, uint16_t ms);
void talonMotorsStop();
// Manual RC drive (remote arrows): refused during countdown/match. Motors
// stop by themselves holdMs after the last call (lost signal = stop).
bool talonManualDrive(int16_t pctL, int16_t pctR, uint16_t holdMs);

// ---------------- RUN MODE engine ----------------
enum RunState : uint8_t { RS_IDLE, RS_COUNTDOWN, RS_RUNNING, RS_POSTMATCH };
RunState runState();
uint8_t runPhaseIdx();
uint32_t runPhaseElapsedMs();     // time in the current phase (RUNNING)
const char *runActionName();
uint16_t runCountdownMs();
uint32_t runElapsedMs();
uint32_t runMatchRemainingMs();  // match timer countdown (addendum 1.8)
bool runBoosted();               // aggression boost fired
bool tractionSlipActive();       // traction control slip flag (addendum 1.1)
const char *runStopReason();
void runStart();                 // GO: starts the bout (also Quick Rematch)
// Two-step start (remote board): OK arms — red LED on, motors off, nothing
// moves — and OK again runs. BACK / * / leaving RUN / changing strategy
// disarm. runArmOrGo() is what OK on the RUN screen and # call.
bool runArmed();
bool runArm();
void runDisarm();
void runArmOrGo();
void runAbort(const char *reason);
// Blind test run (RUN screen, OK toggles before starting): the enemy
// sensors are ignored for the whole bout, so the strategy only ever
// searches — for testing search patterns and edge escape safely. RAM only;
// the RUN screen turns it off when you leave it.
void runSetBlind(bool on);
bool runBlind();
bool runPushFreqActive();  // low "push" PWM frequency currently applied
// Bench test of a PWM frequency: pulse the motors with the carrier at `hz`,
// then restore the normal frequency (RUN screen idle only).
void talonMotorsTestPulseFreq(int16_t pctL, int16_t pctR, uint16_t ms, uint16_t hz);

// Everything the blackbox needs from the engine in one read.
struct TalonSnap {
  uint8_t rs, phase;
  uint8_t act;           // phase type, or 100 escape 101 give-up 102 countdown
                         // 103 idle 104 post-match 105 manual/test drive
  int16_t cmdL, cmdR;    // commanded (PID: base speed both sides)
  int8_t dirIdx;         // PID steering target sensor
  bool steer, escaping, givingUp, boosted, slip, push;
  uint32_t remMs;        // match time left
};
void talonSnapshot(TalonSnap &s);
