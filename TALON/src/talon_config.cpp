// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON CONFIGURE tree (spec 2.1): PID Tuning (with test-drive), Speeds,
// Motor Config (spec 2.3 + PWM frequency/deadband/trim/invert), Motion
// Timing, Sensors (detect range, per-sensor enable/model, filter, edge
// confirm), Traction, Strategy Builder (talon_strategy.cpp), Profiles
// (Save As / Load / Delete), Save-all. Editors with a START test-drive
// pulse the motors with the working value before you commit it.
#include <LzOS.h>
#include <LzTransfer.h>
#include <LzUi.h>

#include "pin_config.h"
#include "talon_hw.h"
#include "talon_model.h"

void openRemoteMenu();  // talon_remote.cpp

// Strategy Builder entry point — implemented in talon_strategy.cpp (Step 3b).
void openStrategyBuilder() __attribute__((weak));
void openStrategyBuilder() { Message.show("Strategy Builder", "Coming in Step 3b"); }

// ---------------- PID tuning (test-drive briefly spins motors) ----------
static void pidTestDrive() { talonMotorsTestPulse(50, 50, 400); }

static void editKp() { NumEditor.openF("Kp", &G.cur.kp, 0.0f, 20.0f, 0.1f, 2, nullptr, pidTestDrive); }
static void editKi() { NumEditor.openF("Ki", &G.cur.ki, 0.0f, 5.0f, 0.01f, 2, nullptr, pidTestDrive); }
static void editKd() { NumEditor.openF("Kd", &G.cur.kd, 0.0f, 5.0f, 0.01f, 2, nullptr, pidTestDrive); }
static void editSteerMax() {
  NumEditor.openI("Steer limit", &G.cur.steerMaxPct, 10, 100, 5, "%");
}

static void vKp(char *o, size_t n) { snprintf(o, n, "%.2f", (double)G.cur.kp); }
static void vKi(char *o, size_t n) { snprintf(o, n, "%.2f", (double)G.cur.ki); }
static void vKd(char *o, size_t n) { snprintf(o, n, "%.2f", (double)G.cur.kd); }
static void vSteerMax(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.steerMaxPct); }

static const LzMenuItem PID_ITEMS[] = {
    {"Kp", editKp, vKp},
    {"Ki", editKi, vKi},
    {"Kd", editKd, vKd},
    {"Steer limit", editSteerMax, vSteerMax},
};
static LzMenuScreen pidMenu("PID", PID_ITEMS, 4, "SEL:Edit ST:Try BK:Back");
static void openPid() { OS.push(&pidMenu); }

// ---------------- Speeds ----------------
static void pivotTest() {  // START in the editor: pivot at the working speed
  talonMotorsTestPulse(G.cur.turnPct, (int16_t)-G.cur.turnPct, 500);
}
static void searchTest() {
  talonMotorsTestPulse(G.cur.searchPct, (int16_t)-G.cur.searchPct, 800);
}
static void editFwd() { NumEditor.openI("Max forward %", &G.cur.maxFwdPct, 10, 100, 5, "%"); }
static void editRev() { NumEditor.openI("Max reverse %", &G.cur.maxRevPct, 10, 100, 5, "%"); }
static void editSearch() {
  NumEditor.openI("Search speed", &G.cur.searchPct, 5, 100, 5, "%", searchTest);
}
static void editTurn() {
  NumEditor.openI("Turn speed", &G.cur.turnPct, 5, 100, 5, "%", pivotTest);
}
static void editAccel() {
  NumEditor.openI("Accel limit 0=off", &G.cur.accelPctS, 0, 2000, 50, "%/s");
}
static void vFwd(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.maxFwdPct); }
static void vRev(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.maxRevPct); }
static void vSearch(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.searchPct); }
static void vTurn(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.turnPct); }
static void vAccel(char *o, size_t n) {
  if (G.cur.accelPctS <= 0) snprintf(o, n, "OFF");
  else snprintf(o, n, "%d", G.cur.accelPctS);
}

static const LzMenuItem SPEED_ITEMS[] = {
    {"Max forward", editFwd, vFwd},
    {"Max reverse", editRev, vRev},
    {"Search speed", editSearch, vSearch},
    {"Turn speed", editTurn, vTurn},
    {"Accel limit", editAccel, vAccel},
};
static LzMenuScreen speedMenu("SPEED", SPEED_ITEMS, 5, "SEL:Edit BK:Back");
static void openSpeed() { OS.push(&speedMenu); }

// ---------------- Motor config (spec 2.3 + motor output tuning) ----------
static const char *const MOTOR_MODES[] = {"ESC (1xPWM)", "PWM+DIR", "Dual-PWM BTS7960"};
static const char *const LOOP_MODES[] = {"Open-loop", "Encoders"};
static const char *const INVERT_NAMES[] = {"Normal", "Inverted"};

static void motorReinitDone(bool saved) {
  if (saved) talonMotorsReinit();
}
static void editMotorMode() {
  EnumEditor.open("Motor driver", MOTOR_MODES, 3, &G.cur.motorMode, motorReinitDone);
}
static void editLoopMode() {
  EnumEditor.open("Speed control", LOOP_MODES, 2, &G.cur.closedLoop);
}
static void freqTest() {  // hear/feel the working frequency before saving
  talonMotorsReinit();
  talonMotorsTestPulse(30, 30, 600);
}
// Re-init on save AND on cancel: a test may have applied the working value.
static void freqDone(bool saved) {
  (void)saved;
  talonMotorsReinit();
}
static void editPwmFreq() {
  NumEditor.openI("PWM frequency", &G.cur.pwmFreqHz, 1000, 25000, 500, "Hz",
                  freqTest, freqDone);
}
// Push PWM: ▶ in the editor pulses the motors at the working frequency so
// you can hear/feel the "jumpy" low-frequency drive, then it restores.
static void pushFreqTest() {
  talonMotorsTestPulseFreq(50, 50, 700, (uint16_t)G.cur.pushFreqHz);
}
static void editPushFreq() {
  NumEditor.openI("Push PWM freq", &G.cur.pushFreqHz, 200, 25000, 100, "Hz",
                  pushFreqTest);
}
static void editPushDist() {
  NumEditor.openI("Push range", &G.cur.pushDistMm, 50, 600, 25, "mm");
}
static void vPushFreq(char *o, size_t n) {
  if (G.cur.motorMode == 0 || G.cur.pushFreqHz >= G.cur.pwmFreqHz)
    snprintf(o, n, "OFF");
  else
    snprintf(o, n, "%d.%dk", G.cur.pushFreqHz / 1000, (G.cur.pushFreqHz % 1000) / 100);
}
static void vPushDist(char *o, size_t n) { snprintf(o, n, "%dmm", G.cur.pushDistMm); }
static void minDutyTest() {  // lowest step: the wheels should JUST turn
  talonMotorsTestPulse(1, 1, 700);
}
static void editMinDuty() {
  NumEditor.openI("Min duty (deadband)", &G.cur.minDutyPct, 0, 50, 1, "%", minDutyTest);
}
static void trimTest() { talonMotorsTestPulse(50, 50, 1200); }  // should run straight
static void editTrim() {
  NumEditor.openI("Trim  +slows R", &G.cur.trimPct, -30, 30, 1, "%", trimTest);
}
static void editInvL() { EnumEditor.open("Left side", INVERT_NAMES, 2, &G.cur.invertL); }
static void editInvR() { EnumEditor.open("Right side", INVERT_NAMES, 2, &G.cur.invertR); }

static void vMotorMode(char *o, size_t n) {
  static const char *const SHORT[] = {"ESC", "PWM+DIR", "DualPWM"};
  snprintf(o, n, "%s", SHORT[G.cur.motorMode < 3 ? G.cur.motorMode : 1]);
}
static void vLoopMode(char *o, size_t n) { snprintf(o, n, "%s", G.cur.closedLoop ? "Enc" : "Open"); }
static void vPwmFreq(char *o, size_t n) {
  if (G.cur.motorMode == 0) snprintf(o, n, "50Hz");  // ESC frame is fixed
  else snprintf(o, n, "%d.%dk", G.cur.pwmFreqHz / 1000, (G.cur.pwmFreqHz % 1000) / 100);
}
static void vMinDuty(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.minDutyPct); }
static void vTrim(char *o, size_t n) { snprintf(o, n, "%+d%%", G.cur.trimPct); }
static void vInvL(char *o, size_t n) { snprintf(o, n, "%s", G.cur.invertL ? "INV" : "norm"); }
static void vInvR(char *o, size_t n) { snprintf(o, n, "%s", G.cur.invertR ? "INV" : "norm"); }

static const LzMenuItem MOTORCFG_ITEMS[] = {
    {"Driver type", editMotorMode, vMotorMode},
    {"PWM freq", editPwmFreq, vPwmFreq},
    {"Push PWM freq", editPushFreq, vPushFreq},
    {"Push range", editPushDist, vPushDist},
    {"Min duty", editMinDuty, vMinDuty},
    {"Straight trim", editTrim, vTrim},
    {"Invert left", editInvL, vInvL},
    {"Invert right", editInvR, vInvR},
    {"Speed control", editLoopMode, vLoopMode},
};
static LzMenuScreen motorCfgMenu("MOTORS", MOTORCFG_ITEMS,
                                 sizeof(MOTORCFG_ITEMS) / sizeof(MOTORCFG_ITEMS[0]),
                                 "SEL:Edit BK:Back");
static void openMotorCfg() { OS.push(&motorCfgMenu); }

// ---------------- Motion timing (were fixed constants) ----------------
// Calibrate with a FULL SPIN (4 x the 90 deg time): easy to judge by eye —
// it should end facing exactly the way it started. Too far round = lower the
// time; stops short = raise it. (A 90 deg test hid a 20 % error.)
static void turn90Test() {
  talonMotorsTestPulse(G.cur.turnPct, (int16_t)-G.cur.turnPct,
                       (uint16_t)(4 * (int32_t)G.cur.turn90Ms));
}
static void backupTest() {  // the escape reverse, as it will really run
  talonMotorsTestPulse((int16_t)-G.cur.escRevPct, (int16_t)-G.cur.escRevPct,
                       (uint16_t)G.cur.backupMs);
}
static void editEscRev() {
  NumEditor.openI("Escape reverse spd", &G.cur.escRevPct, 10, 100, 5, "%", backupTest);
}
// rough no-load estimate: 580 RPM x 42 mm wheel, x0.7 for load/friction
static int escRevCm() {
  float mmps = G.cur.escRevPct / 100.0f * 580.0f / 60.0f * 131.9f * 0.7f;
  return (int)(mmps * G.cur.backupMs / 1000.0f / 10.0f + 0.5f);
}
static void vEscRev(char *o, size_t n) {
  snprintf(o, n, "%d%% ~%dcm", G.cur.escRevPct, escRevCm());
}
static void escTurnTest() {
  talonMotorsTestPulse(G.cur.turnPct, (int16_t)-G.cur.turnPct, (uint16_t)G.cur.escTurnMs);
}
static void editTurn90() {
  NumEditor.openI("Turn90: > = full spin", &G.cur.turn90Ms, 50, 3000, 10, "ms",
                  turn90Test);
}
static void editBackup() {
  NumEditor.openI("Backup time", &G.cur.backupMs, 50, 3000, 50, "ms", backupTest);
}
static void editEscMin() {
  NumEditor.openI("Escape angle min", &G.cur.escAngleMin, 0, 360, 10, " deg");
}
static void editEscMax() {
  NumEditor.openI("Escape angle max", &G.cur.escAngleMax, 0, 360, 10, " deg");
}
static void vEscMin(char *o, size_t n) { snprintf(o, n, "%d deg", G.cur.escAngleMin); }
static void vEscMax(char *o, size_t n) { snprintf(o, n, "%d deg", G.cur.escAngleMax); }
static void editEscTurn() {
  NumEditor.openI("Escape turn time", &G.cur.escTurnMs, 0, 3000, 50, "ms", escTurnTest);
}
static void editCountdown() {
  NumEditor.openI("Start countdown", &G.cur.countdownS, 0, 10, 1, "s");
}
static void vTurn90(char *o, size_t n) { snprintf(o, n, "%dms", G.cur.turn90Ms); }
static void vBackup(char *o, size_t n) {
  snprintf(o, n, "%dms ~%dcm", G.cur.backupMs, escRevCm());
}
static void vEscTurn(char *o, size_t n) { snprintf(o, n, "%dms", G.cur.escTurnMs); }
static void vCountdown(char *o, size_t n) { snprintf(o, n, "%ds", G.cur.countdownS); }

static const LzMenuItem TIMING_ITEMS[] = {
    {"Turn 90 time", editTurn90, vTurn90},
    {"Escape reverse time", editBackup, vBackup},
    {"Escape reverse spd", editEscRev, vEscRev},
    {"Escape angle min", editEscMin, vEscMin},
    {"Escape angle max", editEscMax, vEscMax},
    {"Retreat turn", editEscTurn, vEscTurn},
    {"Countdown", editCountdown, vCountdown},
};
static LzMenuScreen timingMenu("TIMING", TIMING_ITEMS,
                               sizeof(TIMING_ITEMS) / sizeof(TIMING_ITEMS[0]),
                               "SEL:Edit BK:Back");
static void openTiming() { OS.push(&timingMenu); }

// ---------------- Sensors (opponent + edge) ----------------
static void editDetect() {
  NumEditor.openI("Detect range", &G.cur.detectMm, 100, 2000, 50, "mm");
}
static void editConfirm() {
  NumEditor.openI("Detect confirm", &G.cur.detectConfirmMs, 0, 300, 10, "ms");
}
static void vConfirm(char *o, size_t n) { snprintf(o, n, "%dms", G.cur.detectConfirmMs); }
static void editFilter() {
  EnumEditor.open("Sensor filter", SENSOR_FILTER_NAMES, 3, &G.cur.sensorFilter);
}
static void editOffset() {
  NumEditor.openI("Distance offset", &G.cur.tofZeroOffsetMm, -200, 200, 5, "mm");
}
static void editEdgeConfirm() {
  NumEditor.openI("Edge confirm", &G.cur.edgeConfirmMs, 0, 50, 1, "ms");
}
static const char *const ONOFF_NAMES[] = {"OFF", "ON"};
static void editEdgeL() { EnumEditor.open("Left edge sensor", EDGE_MODE_NAMES, 3, &G.cur.edgeModeL); }
static void editEdgeR() { EnumEditor.open("Right edge sensor", EDGE_MODE_NAMES, 3, &G.cur.edgeModeR); }
static void vEdgeMode(uint8_t m, char *o, size_t n) {
  static const char *const SHORT[3] = {"normal", "INVERT", "OFF"};
  snprintf(o, n, "%s", SHORT[m < 3 ? m : 0]);
}
static void vEdgeL(char *o, size_t n) { vEdgeMode(G.cur.edgeModeL, o, n); }
static void vEdgeR(char *o, size_t n) { vEdgeMode(G.cur.edgeModeR, o, n); }
static void editArmCheck() {
  EnumEditor.open("Arm: edge clear", ONOFF_NAMES, 2, &G.cur.armEdgeCheck);
}
static void vDetect(char *o, size_t n) { snprintf(o, n, "%dmm", G.cur.detectMm); }
static void vFilter(char *o, size_t n) {
  snprintf(o, n, "%s", SENSOR_FILTER_NAMES[G.cur.sensorFilter < 3 ? G.cur.sensorFilter : 1]);
}
static void vOffset(char *o, size_t n) { snprintf(o, n, "%+dmm", G.cur.tofZeroOffsetMm); }
static void vEdgeConfirm(char *o, size_t n) {
  if (G.cur.edgeConfirmMs <= 0) snprintf(o, n, "instant");
  else snprintf(o, n, "%dms", G.cur.edgeConfirmMs);
}
static void vArmCheck(char *o, size_t n) { snprintf(o, n, "%s", G.cur.armEdgeCheck ? "ON" : "OFF"); }

// per-sensor enable toggles: SELECT flips ON/OFF in place
template <uint8_t I>
static void toggleSensor() {
  if (!OS.editAllowed()) return;
  G.cur.sensorEnable ^= (uint8_t)(1 << I);
  Buzzer.play(SND_CONFIRM);
}
template <uint8_t I>
static void vSensorOn(char *o, size_t n) {
  snprintf(o, n, "%s", ((G.cur.sensorEnable >> I) & 1) ? "ON" : "OFF");
}
static const LzMenuItem ENABLE_ITEMS[] = {
    {"Side-L", toggleSensor<0>, vSensorOn<0>},
    {"Left", toggleSensor<1>, vSensorOn<1>},
    {"Center", toggleSensor<2>, vSensorOn<2>},
    {"Right", toggleSensor<3>, vSensorOn<3>},
    {"Side-R", toggleSensor<4>, vSensorOn<4>},
};
static LzMenuScreen enableMenu("USE", ENABLE_ITEMS, 5, "SEL:Toggle BK:Back");
static void openEnable() { OS.push(&enableMenu); }

#if TALON_SENSORS_ANALOG
// per-sensor model (curve) picker — analog boards only
static const char *const MODEL_TITLES[5] = {"Side-L model", "Left model",
                                            "Center model", "Right model",
                                            "Side-R model"};
template <uint8_t I>
static void editModel() {
  EnumEditor.open(MODEL_TITLES[I], SENSOR_MODEL_NAMES, SM_COUNT, &G.cur.sensorModel[I]);
}
template <uint8_t I>
static void vModel(char *o, size_t n) {
  static const char *const SHORT[SM_COUNT] = {"A21", "A02", "A41", "DigLO", "DigHI"};
  uint8_t m = G.cur.sensorModel[I];
  snprintf(o, n, "%s", SHORT[m < SM_COUNT ? m : 0]);
}
static void setAllModels(bool saved) {
  if (!saved) return;
  for (uint8_t i = 1; i < 5; i++) G.cur.sensorModel[i] = G.cur.sensorModel[0];
}
static void editAllModels() {
  EnumEditor.open("Set ALL sensors to", SENSOR_MODEL_NAMES, SM_COUNT,
                  &G.cur.sensorModel[0], setAllModels);
}
static const LzMenuItem MODEL_ITEMS[] = {
    {"Set all...", editAllModels, nullptr},
    {"Side-L", editModel<0>, vModel<0>},
    {"Left", editModel<1>, vModel<1>},
    {"Center", editModel<2>, vModel<2>},
    {"Right", editModel<3>, vModel<3>},
    {"Side-R", editModel<4>, vModel<4>},
};
static LzMenuScreen modelMenu("MODEL", MODEL_ITEMS, 6, "SEL:Edit BK:Back");
static void openModels() { OS.push(&modelMenu); }
#endif

static const LzMenuItem SENSOR_ITEMS[] = {
    {"Edge left", editEdgeL, vEdgeL},
    {"Edge right", editEdgeR, vEdgeR},
    {"Detect range", editDetect, vDetect},
    {"Detect confirm", editConfirm, vConfirm},
    {"Sensors in use", openEnable, nullptr},
#if TALON_SENSORS_ANALOG
    {"Sensor models", openModels, nullptr},
    {"Filter", editFilter, vFilter},
#endif
    {"Dist offset", editOffset, vOffset},
    {"Edge confirm", editEdgeConfirm, vEdgeConfirm},
    {"Arm edge check", editArmCheck, vArmCheck},
};
static LzMenuScreen sensorMenu("SENSORS", SENSOR_ITEMS,
                               sizeof(SENSOR_ITEMS) / sizeof(SENSOR_ITEMS[0]),
                               "SEL:Edit BK:Back");
static void openSensors() { OS.push(&sensorMenu); }

// ---------------- Traction Control (addendum 1.1) ----------------
static const char *const TRAC_MODES[] = {"Disabled", "Enabled"};
static void editTracEnable() {
  EnumEditor.open("Traction control", TRAC_MODES, 2, &G.cur.tractionEnable);
}
static void editSlipSense() {
  NumEditor.openI("Slip sensitivity", &G.cur.slipSense, 1, 20, 1);
}
static void editSlipResp() {
  EnumEditor.open("Response on slip", SLIP_RESP_NAMES, 3, &G.cur.slipResponse);
}
static void vTracEnable(char *o, size_t n) {
  snprintf(o, n, "%s", G.cur.tractionEnable ? "ON" : "OFF");
}
static void vSlipSense(char *o, size_t n) { snprintf(o, n, "%d", G.cur.slipSense); }
static void vSlipResp(char *o, size_t n) {
  snprintf(o, n, "%s", SLIP_RESP_NAMES[G.cur.slipResponse < 3 ? G.cur.slipResponse : 1]);
}

static const LzMenuItem TRAC_ITEMS[] = {
    {"Enable", editTracEnable, vTracEnable},
    {"Slip sensitivity", editSlipSense, vSlipSense},
    {"Response on slip", editSlipResp, vSlipResp},
};
static LzMenuScreen tracMenu("TRACTION", TRAC_ITEMS, 3, "SEL:Edit BK:Back");
static void openTraction() { OS.push(&tracMenu); }

// ---------------- Profiles (Save As / Load / Delete) ----------------
static uint8_t profCount() {
  uint8_t n = 0;
  for (auto &p : G.profiles)
    if (p.used) n++;
  return n;
}
// map visible index -> storage slot
static int profSlot(uint8_t vis) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < TALON_MAX_PROFILES; i++)
    if (G.profiles[i].used && n++ == vis) return i;
  return -1;
}
static void profName(uint8_t i, char *out, size_t n) {
  int s = profSlot(i);
  snprintf(out, n, "%s", s >= 0 ? G.profiles[s].name : "?");
}
static void profOpen(uint8_t i) {
  int s = profSlot(i);
  if (s < 0) return;
  if (!OS.editAllowed()) return;  // loading changes config
  G.cur = G.profiles[s].t;
  talonMotorsReinit();
  Battery.setWarnVoltage(G.cur.warnVoltage);
  Buzzer.play(SND_CONFIRM);
  Message.show("Profile loaded:", G.profiles[s].name);
}
static char newProfName[LZ_NAME_LEN];
static void profNameDone(bool ok) {
  if (!ok) return;
  for (uint8_t i = 0; i < TALON_MAX_PROFILES; i++) {
    if (!G.profiles[i].used) {
      G.profiles[i].used = 1;
      memcpy(G.profiles[i].name, newProfName, LZ_NAME_LEN);
      G.profiles[i].t = G.cur;  // snapshot of current full config
      talonSaveWithFeedback();  // explicit Save As -> batched flash write
      return;
    }
  }
}
static bool profCreate() {
  if (profCount() >= TALON_MAX_PROFILES) return false;  // bounds (spec 6.2)
  newProfName[0] = 0;
  NameEditor.open("Profile name:", newProfName, profNameDone);
  return true;
}
static void profDel(uint8_t i) {
  int s = profSlot(i);
  if (s < 0) return;
  G.profiles[s].used = 0;
  G.profiles[s].name[0] = 0;
  talonSaveWithFeedback();
}
static const LzSlotOps PROF_OPS = {
    profCount, profName, profOpen, profCreate, profDel,
    "+ Save As (new)", "Profile slots full"};
static LzSlotListScreen profSlots("SLOTS", &PROF_OPS);
static void openProfSlots() { OS.push(&profSlots); }

// ---- Config Export/Import via serial (spec 1), from the Profiles menu ----
static TalonStore importStaging;  // verified fully before touching G
static void onImported() {
  G = importStaging;
  talonMotorsReinit();
  Battery.setWarnVoltage(G.cur.warnVoltage);
  OS.setLocked(G.lockedFlag != 0);
}
static void openExport() {
  Transfer.openExport("TALON", TALON_STORE_VERSION, &G, sizeof(G));
}
static void openImport() {
  if (!OS.editAllowed()) return;  // imports change config
  Transfer.openImport("TALON", TALON_STORE_VERSION, &importStaging,
                      sizeof(importStaging), onImported);
}

static const LzMenuItem PROFILES_ITEMS[] = {
    {"Profile Slots", openProfSlots, nullptr},
    {"Export via Serial", openExport, nullptr},
    {"Import via Serial", openImport, nullptr},
};
static LzMenuScreen profMenu("PROFILES", PROFILES_ITEMS, 3);
static void openProfiles() { OS.push(&profMenu); }

// ---------------- CONFIGURE menu ----------------
static void saveAll() { talonSaveWithFeedback(); }

// ---------------- Advanced (rarely touched) ----------------
static const LzMenuItem ADV_ITEMS[] = {
    {"Steering PID", openPid, nullptr},
    {"Traction control", openTraction, nullptr},
};
static LzMenuScreen advMenu("ADVANCED", ADV_ITEMS, 2);
static void openAdvanced() { OS.push(&advMenu); }

// ---------------- SETTINGS ----------------
// Most-used first. Strategy editing lives on the main menu (STRATEGIES).
static const LzMenuItem CFG_ITEMS[] = {
    {"Speed", openSpeed, nullptr},
    {"Sensors", openSensors, nullptr},
    {"Motors", openMotorCfg, nullptr},
    {"Timing", openTiming, nullptr},
#if TALON_HAS_IR
    {"Remote / drive", openRemoteMenu, nullptr},
#endif
    {"Advanced", openAdvanced, nullptr},
    {"Profiles", openProfiles, nullptr},
    {"Save to flash", saveAll, nullptr},
};
static LzMenuScreen cfgMenu("SETTINGS", CFG_ITEMS,
                            sizeof(CFG_ITEMS) / sizeof(CFG_ITEMS[0]));
void openConfigure() { OS.push(&cfgMenu); }
