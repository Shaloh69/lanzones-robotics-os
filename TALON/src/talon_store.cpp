// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
#include <LzOS.h>
#include <LzStore.h>
#include <LzUi.h>

#include "talon_blackbox.h"
#include "talon_model.h"

TalonStore G;
static TalonStore flashCopy;  // what flash holds right now (auto-save diff)
static void markSaved() { memcpy(&flashCopy, &G, sizeof(G)); }

const char *const PHASE_TYPE_NAMES[PH_TYPE_COUNT] = {
    "S:Spin", "S:Sweep", "S:Charge",
    "A:Ram", "A:Curve", "A:SideSlam",
    "R:Bk+Turn", "R:Backup", "R:Center",
    "S:Crawl", "AngledTurn", "S:Wait", "S:Forward",
};
const char *const EDGE_MODE_NAMES[3] = {"Normal", "Inverted", "OFF (not fitted)"};
const char *const PHASE_TRIG_NAMES[TR_COUNT] = {"Time", "Opponent", "Edge",
                                                "Contact", "Lost opp"};
const char *const RETREAT_NAMES[3] = {"Bk+Turn", "Backup", "Center"};
const char *const RESUME_NAMES[3] = {"Restart", "NextPhase", "ToSearch"};
const char *const SLIP_RESP_NAMES[3] = {"ReducePwr", "AlertOnly", "Retreat"};
const char *const IGN_SENSOR_NAMES[8] = {
    "Center sensor", "Left sensor", "Right sensor",
    "Side-L sensor", "Side-R sensor", "Edge-L", "Edge-R", "Contact"};
const char *const OPP_SENSOR_NAMES[5] = {"Side-L", "Left  ", "Center", "Right ", "Side-R"};
const char *const SENSOR_MODEL_NAMES[SM_COUNT] = {
    "GP2Y0A21 10-80", "GP2Y0A02 20-150", "GP2Y0A41 4-30",
    "Digital Act-LO", "Digital Act-HI"};
const char *const SENSOR_FILTER_NAMES[3] = {"Off", "Median-3", "Median-5"};
// Sensor array index (0=Side-L,1=Left,2=Center,3=Right,4=Side-R) -> bit
const uint8_t TOF_IGN_BIT[5] = {IGN_TOF_WL, IGN_TOF_AL, IGN_TOF_FRONT,
                                IGN_TOF_AR, IGN_TOF_WR};

void talonDefaults() {
  G = TalonStore();
  // ship nine ready strategies (preset library) so RUN works out of the box
  talonLoadDefaultStrategies();
}

bool talonLoad() {
  bool ok = LzStore::load(&G, sizeof(G), TALON_STORE_VERSION);
  if (!ok) talonDefaults();
  markSaved();  // fresh defaults get written by the first auto-save change
  return ok;
}

bool talonSaveAll() {
  bool ok = LzStore::save(&G, sizeof(G), TALON_STORE_VERSION);
  if (ok) markSaved();
  return ok;
}

void talonAutoSaveTick(uint32_t now) {
#if defined(ARDUINO_ARCH_ESP32)
  static uint32_t lastCheck = 0, changedAt = 0;
  if (now - lastCheck < 500) return;
  lastCheck = now;
  if (OS.runActive() || bbRecording()) return;  // never mid-fight / mid-log
  if (memcmp(&flashCopy, &G, sizeof(G)) == 0) {
    changedAt = 0;
    return;
  }
  if (!changedAt) changedAt = now;
  if (now - changedAt < 3000) return;  // let a burst of edits settle
  talonSaveAll();
  changedAt = 0;
#else
  (void)now;
#endif
}

void talonSaveWithFeedback() {
  // immediate feedback before the blocking erase (drawn directly, since the
  // normal render pass won't run until after the save returns)
  U8G2 &g = Display.gfx();
  g.clearBuffer();
  g.setFont(u8g2_font_7x13B_tr);
  g.drawStr((128 - g.getStrWidth("Saving...")) / 2, 36, "Saving...");
  g.sendBuffer();

  if (talonSaveAll()) {
    Buzzer.play(SND_CONFIRM);
    Message.show("Saved to flash");
  } else {
    Buzzer.play(SND_ERROR);
    Message.show("Save FAILED", OS.runActive() ? "Blocked in RUN MODE" : "Flash error");
  }
}
