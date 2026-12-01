// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights
// reserved.
//
// Preset strategy library: 18 ready-made fights built from the phase engine
// (search -> attack loops, start routines, pecking, flanking, waiting).
// Presets live in flash (read-only). "Copy to slot" turns one into a normal,
// fully editable strategy in slots 1-9 (remote number keys). A fresh board
// / reset fills slots 1-9 with the first nine presets.
//
// Building blocks, from common sumo practice: a start routine that runs once
// (side-step, back-away, 180 turn, straight dash — Strategy.loopTo skips it
// afterwards), a search (spin "tornado", wide sweep, slow patrol, or wait),
// and an attack that ends when the opponent is lost (TR_LOST) so the loop
// goes back to searching. Edge escape is always on underneath.
#include <LzOS.h>
#include <LzUi.h>

#include "talon_model.h"

struct PresetPhase {
  uint8_t type, trigger;
  uint16_t durDs;   // time trigger only
  uint16_t rampMs;  // attack ramp-up / retreat ramp-down
  uint8_t radius;   // spin/sweep: 0 = in place .. 100 = straight
  uint8_t crawlPct;
  int16_t angleDeg;
  uint8_t cw;
};

struct Preset {
  const char *name;            // <= 9 chars (slot name)
  const char *desc1, *desc2;   // <= 21 chars each
  uint8_t n;
  PresetPhase ph[6];
  uint8_t loopTo;              // phase to loop back to (skips the opening)
  uint16_t giveUpDs;
  uint8_t giveUpRetreat;       // RETREAT_NAMES: 0 Bk+Turn 1 Backup 2 Center
  uint8_t escape;              // RETREAT_NAMES
  uint8_t resume;              // RESUME_NAMES: 0 Restart 1 NextPhase 2 ToSearch
  uint16_t boostS;             // 0 = off
  uint8_t boostPhase;
};

// phase shorthands
#define SPIN          {PH_SEARCH_SPIN, TR_OPPONENT, 30, 0, 0, 25, 45, 1}
#define SPIN_T(ds)    {PH_SEARCH_SPIN, TR_TIME, ds, 0, 0, 25, 45, 1}
#define SWEEP(r)      {PH_SEARCH_SWEEP, TR_OPPONENT, 30, 0, r, 25, 45, 1}
#define CRAWL(p)      {PH_SEARCH_CRAWL, TR_OPPONENT, 30, 0, 0, p, 45, 1}
#define WAIT_OPP      {PH_WAIT, TR_OPPONENT, 30, 0, 0, 25, 45, 1}
#define FWD           {PH_SEARCH_FWD, TR_OPPONENT, 30, 0, 0, 25, 45, 1}
#define FWD_T(ds)     {PH_SEARCH_FWD, TR_TIME, ds, 0, 0, 25, 45, 1}
#define DASH(ds)      {PH_SEARCH_CHARGE, TR_TIME, ds, 0, 0, 25, 45, 1}
#define TURN(a, cw)   {PH_ANGLED_TURN, TR_TIME, 1, 0, 0, 25, a, cw}
#define BACK(ds)      {PH_RET_BACKONLY, TR_TIME, ds, 0, 0, 25, 45, 1}
#define RAM_LOST(ms)  {PH_ATT_RAM, TR_LOST, 30, ms, 0, 25, 45, 1}
#define RAM_T(ds)     {PH_ATT_RAM, TR_TIME, ds, 0, 0, 25, 45, 1}
#define CURVE_LOST    {PH_ATT_CURVE, TR_LOST, 30, 0, 0, 25, 45, 1}
#define CURVE_T(ds)   {PH_ATT_CURVE, TR_TIME, ds, 0, 0, 25, 45, 1}
#define SIDE_T(ds)    {PH_ATT_SIDE, TR_TIME, ds, 0, 0, 25, 45, 1}

static const Preset PRESETS[] = {
    // Every search is S:Forward — straight ahead at the slow Search speed;
    // edge escape (reverse, then a random 90-200 deg turn) re-aims it.
    // ---- the nine that ship in slots 1-9 ----
    {"Classic", "Forward until seen,", "ram until lost.",
     2, {FWD, RAM_LOST(0)}, 0, 40, 0, 0, 2, 0, 0},
    {"Tornado", "Forward search,", "full ram, no ramp.",
     2, {FWD, RAM_LOST(0)}, 0, 60, 0, 0, 2, 0, 0},
    {"Sentry", "Wait still, strike", "when it comes close",
     3, {WAIT_OPP, RAM_LOST(0), FWD_T(5)}, 0, 40, 0, 0, 0, 0, 0},
    {"SideStepR", "Dodge right 45 at", "start, then hunt.",
     5, {TURN(45, 1), DASH(5), TURN(90, 0), FWD, CURVE_LOST},
     3, 40, 0, 0, 2, 0, 0},
    {"SideStepL", "Dodge left 45 at", "start, then hunt.",
     5, {TURN(45, 0), DASH(5), TURN(90, 1), FWD, CURVE_LOST},
     3, 40, 0, 0, 2, 0, 0},
    {"Woodpeck", "Hit-back-hit pecks", "to break wedges.",
     3, {FWD, RAM_T(4), BACK(3)}, 0, 60, 0, 0, 2, 0, 0},
    {"Flanker", "Curl into its side,", "then push.",
     3, {FWD, SIDE_T(10), RAM_LOST(0)}, 0, 40, 0, 0, 2, 0, 0},
    {"BackAway", "Back off at start,", "turn, then hunt.",
     4, {BACK(4), TURN(180, 1), FWD, RAM_LOST(0)}, 2, 40, 0, 0, 2, 0, 0},
    {"Blitz", "Charge straight at", "start, then hunt.",
     3, {DASH(10), FWD, RAM_LOST(0)}, 1, 40, 0, 0, 2, 0, 0},
    // ---- more in the library ----
    {"Turn180", "Start back-to-back:", "turn and charge.",
     4, {TURN(180, 1), DASH(6), FWD, RAM_LOST(0)}, 2, 40, 0, 0, 2, 0, 0},
    {"Curver", "Arc onto target,", "avoid head-on.",
     2, {FWD, CURVE_LOST}, 0, 40, 0, 0, 2, 0, 0},
    {"Patrol", "Forward, bounce off", "edges, ram on sight.",
     2, {FWD, RAM_LOST(0)}, 0, 40, 0, 0, 2, 0, 0},
    {"Spiral", "Forward search,", "long give-up.",
     2, {FWD, RAM_LOST(0)}, 0, 80, 0, 0, 2, 0, 0},
    {"Feint", "Fake charge, back", "off, then flank.",
     5, {RAM_T(3), BACK(3), FWD, CURVE_T(6), RAM_LOST(0)},
     2, 40, 0, 0, 2, 0, 0},
    {"Pusher", "Soft-start ram for", "grip vs heavy bots.",
     2, {FWD, RAM_LOST(400)}, 0, 80, 0, 0, 2, 0, 0},
    {"Bully", "Never backs off,", "max aggression.",
     2, {FWD, RAM_LOST(0)}, 0, 300, 0, 0, 2, 20, 1},
    {"Counter", "Wait, dodge-curve,", "then hit its side.",
     3, {WAIT_OPP, CURVE_T(5), RAM_LOST(0)}, 0, 40, 0, 0, 0, 0, 0},
    {"Cautious", "Forward, soft ram,", "escape to centre.",
     2, {FWD, RAM_LOST(300)}, 0, 30, 2, 2, 2, 0, 0},
};
static const uint8_t PRESET_COUNT = sizeof(PRESETS) / sizeof(PRESETS[0]);

static void presetToStrategy(const Preset &p, Strategy &s) {
  s = Strategy();
  snprintf(s.name, sizeof(s.name), "%s", p.name);
  s.used = 1;
  s.phaseCount = p.n;
  for (uint8_t i = 0; i < p.n; i++) {
    const PresetPhase &q = p.ph[i];
    Phase &d = s.phases[i];
    d.type = q.type;
    d.trigger = q.trigger;
    d.durDs = q.durDs;
    d.rampMs = q.rampMs;
    d.searchRadius = q.radius;
    d.crawlPct = q.crawlPct;
    d.angleDeg = q.angleDeg;
    d.angleCW = q.cw;
  }
  s.loopTo = p.loopTo;
  s.giveUpDs = p.giveUpDs;
  s.giveUpRetreat = p.giveUpRetreat;
  s.escapeManeuver = p.escape;
  s.escapeResume = p.resume;
  s.boostThreshS = p.boostS;
  s.boostPhase = p.boostPhase;
}

// Fresh board / factory reset: slots 1-9 = the first nine presets.
void talonLoadDefaultStrategies() {
  for (uint8_t i = 0; i < TALON_MAX_STRATEGIES && i < PRESET_COUNT; i++)
    presetToStrategy(PRESETS[i], G.strategies[i]);
  G.cur.activeStrategy = 0;
}

// ---------------- Preset library screens ----------------
static const char *const CHAIN_SHORT[PH_TYPE_COUNT] = {
    "SPIN", "SWEP", "CHRG", "RAM", "CURV", "SIDE",
    "BK+T", "BACK", "CNTR", "CRWL", "TURN", "WAIT", "FWD"};

static uint8_t viewIdx = 0;
static int16_t slotPick = 1;

static void copyDone(bool saved) {
  if (!saved) return;
  uint8_t slot = (uint8_t)(slotPick - 1);
  if (slot >= TALON_MAX_STRATEGIES) return;
  presetToStrategy(PRESETS[viewIdx], G.strategies[slot]);
  talonSaveWithFeedback();
}

class PresetViewScreen : public LzScreen {
 public:
  PresetViewScreen() : LzScreen("PRESET") {}
  bool onEvent(const LzEvent &ev) override {
    if (ev.type != EV_PRESS && ev.type != EV_REPEAT) return false;
    if (ev.btn == BTN_UP || ev.btn == BTN_DOWN) {  // flip through presets
      viewIdx = (uint8_t)((viewIdx + (ev.btn == BTN_DOWN ? 1 : PRESET_COUNT - 1)) %
                          PRESET_COUNT);
      return true;
    }
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      slotPick = 1;  // first free slot, else slot 1
      for (uint8_t i = 0; i < TALON_MAX_STRATEGIES; i++)
        if (!G.strategies[i].used) {
          slotPick = (int16_t)(i + 1);
          break;
        }
      NumEditor.openI("Copy into slot #", &slotPick, 1, TALON_MAX_STRATEGIES, 1,
                      nullptr, nullptr, copyDone);
      return true;
    }
    return false;
  }
  void draw(U8G2 &g) override {
    const Preset &p = PRESETS[viewIdx];
    char b[32];
    g.setFont(u8g2_font_9x15B_tr);
    g.drawStr(0, 24, p.name);
    g.setFont(u8g2_font_5x7_tr);
    snprintf(b, sizeof(b), "%d/%d", viewIdx + 1, PRESET_COUNT);
    g.drawStr(128 - g.getStrWidth(b), 18, b);
    g.drawStr(0, 33, p.desc1);
    g.drawStr(0, 41, p.desc2);
    // phase chain; '|' marks where it loops back to
    size_t n = 0;
    b[0] = 0;
    for (uint8_t i = 0; i < p.n && n + 7 < sizeof(b); i++)
      n += (size_t)snprintf(b + n, sizeof(b) - n, "%s%s",
                            i == 0 ? "" : (i == p.loopTo ? "|" : ">"),
                            CHAIN_SHORT[p.ph[i].type]);
    g.drawStr(0, 51, b);
  }
  const char *hint() override { return "UD:Next SEL:Copy BK:Back"; }
};
static PresetViewScreen presetView;

static void presetNameOf(uint8_t i, char *out, size_t n) {
  snprintf(out, n, "%s", PRESETS[i].name);
}

class PresetListScreen : public LzScreen {
 public:
  PresetListScreen() : LzScreen("PRESETS") {}
  bool onEvent(const LzEvent &ev) override {
    if (ev.type != EV_PRESS && ev.type != EV_REPEAT) return false;
    if (ev.btn == BTN_UP) sel_ = (uint8_t)((sel_ + PRESET_COUNT - 1) % PRESET_COUNT);
    else if (ev.btn == BTN_DOWN) sel_ = (uint8_t)((sel_ + 1) % PRESET_COUNT);
    else if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      viewIdx = sel_;
      OS.push(&presetView);
      return true;
    } else {
      return false;
    }
    if (sel_ < top_) top_ = sel_;
    if (sel_ >= (uint8_t)(top_ + 4)) top_ = (uint8_t)(sel_ - 3);
    return true;
  }
  void onEnter() override {  // come back on the preset last viewed
    sel_ = viewIdx;
    if (sel_ < top_ || sel_ >= (uint8_t)(top_ + 4)) top_ = sel_ > 3 ? (uint8_t)(sel_ - 3) : 0;
  }
  void draw(U8G2 &g) override {
    (void)g;
    for (uint8_t r = 0; r < 4; r++) {
      uint8_t i = (uint8_t)(top_ + r);
      if (i >= PRESET_COUNT) break;
      char name[16], row[26];
      presetNameOf(i, name, sizeof(name));
      snprintf(row, sizeof(row), "%2d %-9s %s", i + 1, name, PRESETS[i].desc1);
      Display.bodyRow(r, row, i == sel_);
    }
  }
  const char *hint() override { return "SEL:View BK:Back"; }

 private:
  uint8_t sel_ = 0, top_ = 0;
};
static PresetListScreen presetList;

// ---------------- STRATEGIES menu (main menu) ----------------
void openStrategyBuilder();  // talon_strategy.cpp: slots 1-9

static void doResetSlots() {
  talonLoadDefaultStrategies();
  talonSaveWithFeedback();
}
static void openPresets() { OS.push(&presetList); }
static void resetSlots() {
  if (!OS.editAllowed()) return;
  Confirm.open("Reset slots 1-9", doResetSlots);
}

static const LzMenuItem STRAT_MENU_ITEMS[] = {
    {"My strategies (1-9)", openStrategyBuilder, nullptr},
    {"Preset library", openPresets, nullptr},
    {"Reset 1-9 to presets", resetSlots, nullptr},
};
static LzMenuScreen stratMenu("STRATEGIES", STRAT_MENU_ITEMS, 3);
void openStrategiesMenu() { OS.push(&stratMenu); }
