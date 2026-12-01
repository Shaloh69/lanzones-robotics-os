// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON — Sumobot OS entry point.
// Shared OS-layer pins (spec 1.2): see shared/LanzonesOS/src/LzPins.h
// Project pins (PLACEHOLDERS until PCB final): see include/pin_config.h
#include <Arduino.h>

#include <LzBatteryScreen.h>
#include <LzLogos.h>
#include <LzOS.h>
#include <LzUi.h>

#include "build_id.h"
#include "talon_blackbox.h"
#include "pin_config.h"
#include "talon_hw.h"
#include "talon_model.h"

// screens implemented across talon_*.cpp
void openConfigure();
void openRunMode();
void openSensorHealth();
void openCalibrate();
void openMotorTest();
void openOrientation();
void openTrackTest();
void openHelpScreen();
void openStrategiesMenu();
void openDriveScreen();
void remoteBegin();
void remoteTick(uint32_t now);

// ---------------- Battery ----------------
static void warnChanged() {}
static LzBatteryScreen batteryScreen(&G.cur.warnVoltage, warnChanged);
static void openBattery() { OS.push(&batteryScreen); }

// ---------------- Lock Config (spec 1: persists across power cycles) ----
static void doUnlock() {
  OS.setLocked(false);
  G.lockedFlag = 0;
  talonSaveWithFeedback();  // explicit action; persists the unlocked state
}
static void toggleLock() {
  if (!OS.locked()) {
    OS.setLocked(true);
    G.lockedFlag = 1;
    Buzzer.play(SND_CONFIRM);
    talonSaveWithFeedback();  // survives a bench power-cycle (spec 1)
  } else {
    Confirm.open("Unlock config", doUnlock);  // explicit hold-gesture unlock
  }
  OS.requestRedraw();
}
static void lockValue(char *out, size_t n) {
  snprintf(out, n, "%s", OS.locked() ? "ON" : "OFF");
}

// ---------------- TOOLS (bench checks, rarely needed at a match) --------
static const LzMenuItem TOOLS_ITEMS[] = {
    {"Blackbox (logs)", openBlackbox, nullptr},
    {"Track test (face)", openTrackTest, nullptr},
    {"Calibrate", openCalibrate, nullptr},
    {"Motor test", openMotorTest, nullptr},
    {"Tilt / IMU", openOrientation, nullptr},
    {"Battery", openBattery, nullptr},
};
static LzMenuScreen toolsMenu("TOOLS", TOOLS_ITEMS, 6);
static void openTools() { OS.push(&toolsMenu); }

// ---------------- Main menu (spec 2.1, regrouped) ----------------
// Match things first (run, drive, pick/edit strategies, watch sensors),
// then tuning (SETTINGS) and bench tools.
static const LzMenuItem MAIN_ITEMS[] = {
    {"RUN", openRunMode, nullptr},
    {"DRIVE (remote)", openDriveScreen, nullptr},
    {"STRATEGIES", openStrategiesMenu, nullptr},
    {"SENSORS", openSensorHealth, nullptr},
    {"SETTINGS", openConfigure, nullptr},
    {"TOOLS", openTools, nullptr},
    {"HELP", openHelpScreen, nullptr},
    {"LOCK SETTINGS", toggleLock, lockValue},
};
static LzMenuScreen mainMenu("MAIN", MAIN_ITEMS,
                             sizeof(MAIN_ITEMS) / sizeof(MAIN_ITEMS[0]));

void setup() {
  talonLoad();  // flash image or defaults (before anything reads G)
  bbInit();     // blackbox storage + RAM (before the watchdog starts)
  OS.begin("TALON", TALON_BUILD_ID);
  OS.showSplash(logo_talon_eagle);  // two-frame splash (spec 1 + logos.h)
  talonHwBegin();
  remoteBegin();  // IR remote: match control + manual RC (talon_remote.cpp)
  OS.push(&mainMenu);
  Leds.setState(LZLED_READY);  // ready/healthy at a glance
  Battery.setWarnVoltage(G.cur.warnVoltage);
  OS.setLocked(G.lockedFlag != 0);  // Lock Config persists (spec 1)
  // Say so if the last restart wasn't a normal power-on (brownout when the
  // motors stop hard, a crash, a watchdog) — also logged in the blackbox.
  if (const char *why = bbNoteBootReason()) {
    Leds.setState(LZLED_FAULT);
    Message.show("Last reset:", why);
  }
}

void loop() {  // non-blocking state machine — no delay() anywhere
  OS.tick();
  talonHwTick(millis());
  remoteTick(millis());
  talonAutoSaveTick(millis());
}
