// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON screens: RUN MODE (countdown + live status + match timer +
// post-match Quick Rematch), SENSOR HEALTH, CALIBRATE (edge check +
// distance zero), MOTOR TEST, ORIENTATION. Live screens redraw change-driven.
#include <LzOS.h>
#include <LzUi.h>

#include "pin_config.h"
#include "talon_blackbox.h"
#include "talon_hw.h"
#include "talon_model.h"

// ---------------- shared drawing: the sensor radar ----------------
// Five bars, left to right Side-L, Left, Center, Right, Side-R.
//   bar height  = how close the object is
//   solid bar   = inside Detect range -> counts as the opponent
//   hollow bar  = something seen, but farther than Detect range
//   X           = sensor not answering (unplugged / failed)
//   -           = sensor switched off in SETTINGS > Sensors
// The dotted line marks the Detect range.
static const char *const RADAR_LABELS[5] = {"SL", "L", "C", "R", "SR"};

static void drawRadar(U8G2 &g, int x, int y, int w, int h, bool labels) {
  const int gap = 3, bw = (w - gap * 4) / 5;
  const int base = y + h;                   // bars grow up from here
  const float scale = G.cur.detectMm * 1.5f;  // top of the bar = touching
  const int thY = base - h / 3;             // detect range = 1/3 height
  for (uint8_t i = 0; i < 5; i++) {
    int bx = x + i * (bw + gap);
    g.drawHLine(bx, base, bw);
    const OppSensor &o = opp[i];
    if (!oppSensorEnabled(i)) {
      g.drawHLine(bx + bw / 4, base - h / 2, bw / 2);  // "-"
    } else if (!o.present) {
      g.drawLine(bx + 2, base - h + 4, bx + bw - 3, base - 4);  // "X"
      g.drawLine(bx + bw - 3, base - h + 4, bx + 2, base - 4);
    } else if (o.ok) {
      float frac = 1.0f - o.mm / scale;
      if (frac < 0.08f) frac = 0.08f;
      if (frac > 1.0f) frac = 1.0f;
      int bh = (int)(frac * h);
      if (oppSees(i)) g.drawBox(bx, base - bh, bw, bh);
      else g.drawFrame(bx, base - bh, bw, bh);
    }
    if (labels) {
      g.setFont(u8g2_font_5x7_tr);
      g.drawStr(bx + (bw - g.getStrWidth(RADAR_LABELS[i])) / 2, base + 9,
                RADAR_LABELS[i]);
    }
  }
  for (int xx = x; xx < x + w; xx += 3) g.drawPixel(xx, thY);  // detect line
}

// edge light: filled box = white line under that sensor
static void drawEdgeLight(U8G2 &g, int x, int y, bool white) {
  if (white) g.drawBox(x, y, 12, 10);
  else g.drawFrame(x, y, 12, 10);
}

// ---------------- RUN MODE ----------------
// Idle: the strategy picked right here (UP/DOWN or remote 1-9), its phases
// as boxes, and a one-line readiness check.
// Running: phase + clock on top, the live sensor radar with edge lights,
// and what the robot is doing right now.
static uint8_t usedStrategyCount() {
  uint8_t n = 0;
  for (auto &s : G.strategies)
    if (s.used) n++;
  return n;
}
// 1-based position of the active strategy among the used ones (0 = none)
static uint8_t activeStrategyPos() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < TALON_MAX_STRATEGIES; i++) {
    if (!G.strategies[i].used) continue;
    n++;
    if (i == G.cur.activeStrategy) return n;
  }
  return 0;
}
// 4-letter phase names for the phase boxes (PhaseType order)
static const char *const PHASE_BOX[PH_TYPE_COUNT] = {
    "SPIN", "SWEP", "CHRG", "RAM", "CURV", "SIDE",
    "BK+T", "BACK", "CNTR", "CRWL", "TURN", "WAIT", "FWD"};
static const char *phaseBox(uint8_t t) { return PHASE_BOX[t < PH_TYPE_COUNT ? t : 0]; }

static void drawCentered(U8G2 &g, int baseline, const char *s) {
  g.drawStr((128 - g.getStrWidth(s)) / 2, baseline, s);
}

// phase chain as boxes; `cur` = index to highlight (-1 none)
static void drawPhaseBoxes(U8G2 &g, const Strategy &st, int y, int cur) {
  g.setFont(u8g2_font_5x7_tr);
  const int bw = 23, step = 25;
  uint8_t fit = (uint8_t)(128 / step);
  uint8_t n = st.phaseCount < fit ? st.phaseCount : fit;
  int x = (128 - (n * step - 2)) / 2;
  for (uint8_t i = 0; i < n; i++, x += step) {
    const char *t = phaseBox(st.phases[i].type);
    if ((int)i == cur) {
      g.drawBox(x, y, bw, 10);
      g.setDrawColor(0);
      g.drawStr(x + (bw - g.getStrWidth(t)) / 2, y + 8, t);
      g.setDrawColor(1);
    } else {
      g.drawFrame(x, y, bw, 10);
      g.drawStr(x + (bw - g.getStrWidth(t)) / 2, y + 8, t);
    }
  }
}

class RunScreen : public LzScreen {
 public:
  RunScreen() : LzScreen("RUN") {}
  void onEnter() override { snap_ = 0xFFFFFFFF; }
  void onLeave() override {
    if (runState() == RS_COUNTDOWN || runState() == RS_RUNNING)
      runAbort("EXIT");
    else if (runState() == RS_POSTMATCH)
      Leds.setState(LZLED_READY);  // left the result screen: back to ready
    runDisarm();         // leaving RUN never leaves the robot armed
    runSetBlind(false);  // never carry a blind test into the next real bout
  }
  bool onEvent(const LzEvent &ev) override {
    bool idle = runState() == RS_IDLE || runState() == RS_POSTMATCH;
#if LZ_REMOTE_UI
    // Remote board: OK arms (red LED, motors off), OK again runs. The
    // remote's > toggles the blind test run before arming.
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS && idle) {
      runArmOrGo();
      return true;
    }
    if (ev.btn == BTN_START && ev.type == EV_PRESS) {
      if (!idle) runAbort("STOP BTN");
      else if (!runArmed()) {
        runSetBlind(!runBlind());
        Buzzer.play(SND_CONFIRM);
      }
      return true;
    }
    if (ev.btn == BTN_BACK && ev.type == EV_PRESS && runArmed()) {
      runDisarm();  // BACK while armed = cancel, stay on RUN
      return true;
    }
#else
    if (ev.btn == BTN_START && ev.type == EV_PRESS) {
      if (idle)
        runStart();  // from post-match this IS Quick Rematch (spec 2.1)
      else
        runAbort("STOP BTN");
      return true;
    }
    // OK before starting: toggle the blind test run (sensors ignored)
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS && idle) {
      runSetBlind(!runBlind());
      Buzzer.play(SND_CONFIRM);
      return true;
    }
#endif
    if (ev.btn == BTN_BACK && ev.type == EV_PRESS &&
        (runState() == RS_COUNTDOWN || runState() == RS_RUNNING)) {
      runAbort("STOP BTN");
      return true;
    }
    // Strategy picker: only while idle / between bouts, never mid-match.
    if ((ev.btn == BTN_UP || ev.btn == BTN_DOWN) && ev.type == EV_PRESS && idle) {
      runDisarm();  // a different strategy means a fresh arm
      stepStrategy(ev.btn == BTN_DOWN ? 1 : -1);
      return true;
    }
    return false;
  }
  void onTick(uint32_t now) override {
    // running: redraw at 10 Hz for the radar; otherwise only on change
    if (runState() == RS_RUNNING || runState() == RS_COUNTDOWN) {
      if (now - lastFrame_ >= 100) {
        lastFrame_ = now;
        OS.requestRedraw();
      }
      return;
    }
    uint32_t s = ((uint32_t)runState() << 28) ^
                 ((edgeL ? 2 : 0) | (edgeR ? 1 : 0)) ^
                 ((runCountdownMs() / 100) << 16) ^
                 ((uint32_t)G.cur.activeStrategy << 20) ^ ((uint32_t)runBlind() << 26) ^
                 ((uint32_t)runArmed() << 25);
    if (s != snap_) {
      snap_ = s;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    char b[26];
    Strategy &st = G.strategies[G.cur.activeStrategy];
    switch (runState()) {
      case RS_COUNTDOWN: {
        // big seconds digit + one block per remaining second underneath;
        // the traffic-light LEDs count down in step (red, yellow, both)
        uint16_t rem = runCountdownMs();
        uint8_t sec = (uint8_t)((rem + 999) / 1000);
        g.setFont(u8g2_font_5x7_tr);
        snprintf(b, sizeof(b), "%s  %s", runBlind() ? "BLIND TEST" : "START IN", st.name);
        drawCentered(g, 18, b);
        snprintf(b, sizeof(b), "%d", sec);
        g.setFont(u8g2_font_logisoso28_tn);
        drawCentered(g, 46, b);
        uint8_t total = (uint8_t)(G.cur.countdownS > 0 ? G.cur.countdownS : 1);
        int w = 120 / total;
        for (uint8_t i = 0; i < total; i++) {
          int x = 4 + i * w;
          if (i < sec) g.drawBox(x, 48, w - 2, 4);
          else g.drawFrame(x, 48, w - 2, 4);
        }
        return;
      }
      case RS_RUNNING: {
        // top: phase (left) + match clock (right)
        g.setFont(u8g2_font_6x10_tr);
        snprintf(b, sizeof(b), "P%d/%d %s", runPhaseIdx() + 1, st.phaseCount,
                 phaseBox(st.phases[runPhaseIdx()].type));
        g.drawStr(0, 20, b);
        uint32_t rem = runMatchRemainingMs() / 1000;
        snprintf(b, sizeof(b), "%lu:%02lu", (unsigned long)(rem / 60),
                 (unsigned long)(rem % 60));
        g.setFont(u8g2_font_7x13B_tr);
        g.drawStr(128 - g.getStrWidth(b), 21, b);
        // middle: radar between the two edge lights
        drawRadar(g, 18, 24, 92, 20, false);
        drawEdgeLight(g, 0, 34, edgeL);
        drawEdgeLight(g, 116, 34, edgeR);
        // bottom: what it's doing right now
        g.setFont(u8g2_font_5x7_tr);
        snprintf(b, sizeof(b), "%s%s%s%s", runBlind() ? "BLIND " : "", runActionName(),
                 runBoosted() ? " BOOST" : "", tractionSlipActive() ? " SLIP!" : "");
        drawCentered(g, 52, b);
        return;
      }
      case RS_POSTMATCH:
        g.setFont(u8g2_font_7x13B_tr);
        drawCentered(g, 23, "MATCH OVER");
        g.setFont(u8g2_font_6x10_tr);
        drawCentered(g, 35, runStopReason());
        g.setFont(u8g2_font_5x7_tr);
        snprintf(b, sizeof(b), "Next: %s (%d/%d)", st.used ? st.name : "-",
                 activeStrategyPos(), usedStrategyCount());
        drawCentered(g, 47, b);
        return;
      default:
        break;
    }
    // ---- armed: red LED on, waiting for the second OK ----
    if (runArmed()) {
      g.setFont(u8g2_font_ncenB14_tr);
      drawCentered(g, 33, "ARMED");
      g.setFont(u8g2_font_6x10_tr);
      drawCentered(g, 44, st.name);
      g.setFont(u8g2_font_5x7_tr);
      drawCentered(g, 52, runBlind() ? "BLIND  OK = GO" : "OK = GO   < = cancel");
      return;
    }
    // ---- idle ----
    uint8_t total = usedStrategyCount();
    g.setFont(u8g2_font_5x7_tr);
    snprintf(b, sizeof(b), "STRATEGY %d/%d", activeStrategyPos(), total);
    g.drawStr(0, 18, b);
    snprintf(b, sizeof(b), "%d:%02d", st.matchDurS / 60, st.matchDurS % 60);
    g.drawStr(128 - g.getStrWidth(b), 18, b);
    if (!st.used || total == 0) {
      g.setFont(u8g2_font_6x10_tr);
      drawCentered(g, 33, "No strategy saved");
      return;
    }
    g.setFont(u8g2_font_9x15B_tr);
    drawCentered(g, 33, st.name);
    if (total > 1) {  // more to pick from: arrows either side of the name
      g.setFont(u8g2_font_6x10_tr);
      g.drawStr(0, 32, "<");
      g.drawStr(122, 32, ">");
    }
    drawPhaseBoxes(g, st, 36, -1);
    // readiness, in words
    g.setFont(u8g2_font_5x7_tr);
    bool offL = G.cur.edgeModeL == EDGE_OFF, offR = G.cur.edgeModeR == EDGE_OFF;
    const char *ready = runBlind() ? "BLIND: search+edge only"
                        : (offL && offR) ? "Ready - EDGES OFF!"
                        : offL ? "Ready - EDGE L OFF!"
                        : offR ? "Ready - EDGE R OFF!"
                        : !sensEdgeHwOk()                         ? "Edge sensors FAIL!"
                        : (G.cur.armEdgeCheck && (edgeL || edgeR)) ? "Edge sees WHITE!"
                        : runStopReason()[0]                     ? runStopReason()
                                                                 : "Ready";
    drawCentered(g, 53, ready);
  }
  const char *hint() override {
    switch (runState()) {
#if LZ_REMOTE_UI
      case RS_IDLE:
        return runArmed() ? "SEL:GO!  BK:Cancel"
               : runBlind() ? "UD:Pick SEL:Arm ST:Normal" : "UD:Pick SEL:Arm ST:Blind";
      case RS_POSTMATCH: return runArmed() ? "SEL:GO!  BK:Cancel" : "UD:Pick SEL:Arm BK:Exit";
      default: return "# or *: STOP";
#else
      case RS_IDLE: return runBlind() ? "SEL:Normal ST:Start test" : "UD:Pick SEL:Blind ST:Go";
      case RS_POSTMATCH: return "UD:Pick ST:Again BK:Exit";
      default: return "ST/BK:ABORT";
#endif
    }
  }

 private:
  // Cycle through the USED strategy slots. RAM only — like the strategy
  // switch, it persists on the next Save; Lock Config blocks it.
  void stepStrategy(int dir) {
    if (usedStrategyCount() < 2) return;
    if (!OS.editAllowed()) return;
    uint8_t i = G.cur.activeStrategy;
    for (uint8_t k = 0; k < TALON_MAX_STRATEGIES; k++) {
      i = (uint8_t)((i + TALON_MAX_STRATEGIES + dir) % TALON_MAX_STRATEGIES);
      if (G.strategies[i].used) break;
    }
    G.cur.activeStrategy = i;
  }
  uint32_t snap_ = 0, lastFrame_ = 0;
};
static RunScreen runScreen;
void openRunMode() { OS.push(&runScreen); }

// ---- hooks for the IR remote (talon_remote.cpp) ----
// Bring the RUN screen up without disturbing the stack under it, so BACK
// still returns to wherever the user was.
bool runScreenShow() {
  if (OS.top() != &runScreen) OS.push(&runScreen);
  return OS.top() == &runScreen;  // false only if the stack was full
}
bool runScreenOnTop() { return OS.top() == &runScreen; }
// Select the Nth (1-based) saved strategy. Idle/post-match only; Lock
// Config blocks it like the physical strategy switch.
bool runSelectNth(uint8_t n) {
  if (runState() != RS_IDLE && runState() != RS_POSTMATCH) return false;
  if (n == 0 || n > usedStrategyCount()) {
    Buzzer.play(SND_ERROR);
    return false;
  }
  if (!OS.editAllowed()) return false;
  uint8_t k = 0;
  for (uint8_t i = 0; i < TALON_MAX_STRATEGIES; i++)
    if (G.strategies[i].used && ++k == n) {
      G.cur.activeStrategy = i;  // RAM only — persists on the next Save
      runDisarm();               // a different strategy means a fresh arm
      Buzzer.play(SND_CLICK);
      OS.requestRedraw();
      return true;
    }
  return false;
}

// ---------------- SENSORS (live view) ----------------
// Default: the radar picture + edge lights. SELECT flips to the numbers
// (mV / mm per sensor) for tuning.
// ---------------- TRACK TEST (stay put, face the target) ----------------
// Bench test for the enemy sensors + turning: the robot never drives
// forward, it only pivots in place to face whatever the sensors see (your
// hand, or an opponent) and holds still once the Center sensor has it.
// Side sensors turn at Turn speed, angled ones at 60 % of it. Motors stop
// the moment you leave the screen, or if it's left with nothing to see.
class TrackScreen : public LzScreen {
 public:
  TrackScreen() : LzScreen("TRACK") {}
  void onEnter() override {
    if (runState() == RS_COUNTDOWN || runState() == RS_RUNNING) {
      OS.pop();  // never during a match
      return;
    }
    Leds.setState(LZLED_MANUAL);
    bbBegin(BB_TRACK, G.cur.activeStrategy);
  }
  void onLeave() override {
    talonMotorsStop();
    Leds.setState(LZLED_READY);
    bbEnd("TRACK END");
  }
  void onTick(uint32_t now) override {
    if (now - last_ < 20) return;  // 50 Hz is plenty
    last_ = now;
    // aim by the target's real bearing (sensor angles from the CAD):
    // proportional — fast when it's far round, gentle near the centre, and
    // still inside +/-6 deg so it doesn't hunt back and forth
    bool seen = false;
    float bearing = opponentBearingDeg(&seen);
    int idx = !seen ? -1 : (bearing > 6 ? 1 : bearing < -6 ? 3 : 2);
    int16_t t = G.cur.turnPct;
    int16_t l = 0, r = 0;
    if (idx == 1 || idx == 3) {
      float mag = fabsf(bearing) / 45.0f;  // full turn speed at >= 45 deg
      if (mag > 1) mag = 1;
      int16_t sp = (int16_t)(t * (0.45f + 0.55f * mag));
      if (idx == 1) { l = (int16_t)-sp; r = sp; }   // target left: pivot left
      else { l = sp; r = (int16_t)-sp; }
    }
    talonManualDrive(l, r, 120);  // re-sent every tick; stops if we stop
    if (idx != shown_) {
      shown_ = idx;
      OS.requestRedraw();
    }
    if (now - lastDraw_ >= 100) {  // keep the radar live
      lastDraw_ = now;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    drawRadar(g, 18, 12, 92, 26, true);
    const char *s = shown_ == 2 ? "FACING IT"
                    : (shown_ == 0 || shown_ == 1) ? "<< TURN LEFT"
                    : (shown_ == 3 || shown_ == 4) ? "TURN RIGHT >>"
                                                   : "no target";
    g.setFont(u8g2_font_5x7_tr);
    g.drawStr((128 - g.getStrWidth(s)) / 2, 52, s);
  }
  const char *hint() override { return "Faces target BK:Stop"; }

 private:
  int shown_ = -2;
  uint32_t last_ = 0, lastDraw_ = 0;
};
static TrackScreen trackScreen;
void openTrackTest() { OS.push(&trackScreen); }

class SensorHealthScreen : public LzScreen {
 public:
  SensorHealthScreen() : LzScreen("SENSORS") {}
  void onEnter() override { top_ = 0; }
  bool onEvent(const LzEvent &ev) override {
    if (ev.type != EV_PRESS && ev.type != EV_REPEAT) return false;
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      numbers_ = !numbers_;
      return true;
    }
    if (ev.btn == BTN_START && ev.type == EV_PRESS) {  // remote >: track test
      openTrackTest();
      return true;
    }
    if (!numbers_) return false;
    if (ev.btn == BTN_UP && top_ > 0) top_--;
    else if (ev.btn == BTN_DOWN && top_ < 4) top_++;  // 8 rows, window of 4
    else return false;
    return true;
  }
  void onTick(uint32_t now) override {
    if (now - last_ >= 100) {
      last_ = now;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    if (!numbers_) {
      drawRadar(g, 18, 12, 92, 28, true);
      g.setFont(u8g2_font_5x7_tr);
      g.drawStr(0, 27, "EDGE");
      drawEdgeLight(g, 2, 30, edgeL);
      g.drawStr(108, 27, "EDGE");
      drawEdgeLight(g, 114, 30, edgeR);
      if (G.cur.edgeModeL == EDGE_OFF) g.drawStr(2, 50, "OFF");
      if (G.cur.edgeModeR == EDGE_OFF) g.drawStr(113, 50, "OFF");
      if (!sensEdgeHwOk()) g.drawStr(0, 50, "FAIL");
      return;
    }
    char b[26];
    for (uint8_t r = 0; r < 4; r++) {
      uint8_t i = (uint8_t)(top_ + r);
      if (i < 5) {
        const OppSensor &o = opp[i];
        const char *nm = OPP_SENSOR_NAMES[i];
        char d[8];
        if (o.ok) snprintf(d, sizeof(d), "%4dmm", o.mm);
        else snprintf(d, sizeof(d), "  ----");
#if TALON_SENSORS_ANALOG
        if (!oppSensorEnabled(i))
          snprintf(b, sizeof(b), "%s %4umV  OFF", nm, (unsigned)o.raw);
        else if (!o.present)
          snprintf(b, sizeof(b), "%s %4umV FAIL", nm, (unsigned)o.raw);
        else
          snprintf(b, sizeof(b), "%s %4umV %s", nm, (unsigned)o.raw, d);
#else
        snprintf(b, sizeof(b), "%s %s %s", nm, d,
                 !oppSensorEnabled(i) ? "OFF" : o.present ? "PASS" : "FAIL");
#endif
      } else if (i == 5) {
        snprintf(b, sizeof(b), "EdgeL %s %s", edgeL ? "WHITE" : "dark ",
                 sensEdgeHwOk() ? "" : "FAIL");
      } else if (i == 6) {
        snprintf(b, sizeof(b), "EdgeR %s %s", edgeR ? "WHITE" : "dark ",
                 sensEdgeHwOk() ? "" : "FAIL");
      } else {
#if TALON_SENSORS_ANALOG
        if (PIN_BUMP == LZ_PIN_NONE)
          snprintf(b, sizeof(b), "Bump  not fitted");
        else
#endif
          snprintf(b, sizeof(b), "Bump  %s", bumpContact ? "HIT" : "clear");
      }
      Display.bodyRow(r, b, false);
    }
  }
  const char *hint() override {
    return numbers_ ? "UD:Scrl SEL:Graph BK:Back" : "SEL:Nums ST:Track BK:Back";
  }

 private:
  bool numbers_ = false;
  uint8_t top_ = 0;
  uint32_t last_ = 0;
};
static SensorHealthScreen sensorHealth;
void openSensorHealth() { OS.push(&sensorHealth); }

// ---------------- CALIBRATE: Edge sensor check (digital modules) ---------
// Edge sensors are digital (expander P5/P6) per updated spec 1.2 — the
// threshold lives in each module's onboard pot, so the old analog capture
// wizard becomes a guided VERIFICATION: white must TRIP, dark must CLEAR.
class EdgeCheckScreen : public LzScreen {
 public:
  EdgeCheckScreen() : LzScreen("EDGE-CAL") {}
  void onEnter() override { step_ = 0; okWhite_ = okDark_ = false; }
  bool onEvent(const LzEvent &ev) override {
    if (ev.btn != BTN_SELECT || ev.type != EV_PRESS) return false;
    if (step_ == 0) {
      okWhite_ = edgeL && edgeR;  // both must see the white boundary
      step_ = 1;
    } else if (step_ == 1) {
      okDark_ = !edgeL && !edgeR;  // both must clear on dark clay
      step_ = 2;
      Buzzer.play((okWhite_ && okDark_) ? SND_CONFIRM : SND_ERROR);
    } else {
      step_ = 0;
    }
    return true;
  }
  void onTick(uint32_t now) override {
    if (now - last_ >= 150) {
      last_ = now;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    (void)g;
    char b[26];
    snprintf(b, sizeof(b), "Live: L=%s R=%s", edgeL ? "TRIP" : "clr",
             edgeR ? "TRIP" : "clr");
    if (step_ == 0) {
      Display.bodyRow(0, "1/3 Sensors on", false);
      Display.bodyRow(1, "WHITE line...", false);
      Display.bodyRow(2, b, false);
      Display.bodyRow(3, "SELECT: check", false);
    } else if (step_ == 1) {
      Display.bodyRow(0, "2/3 Sensors on", false);
      Display.bodyRow(1, "DARK surface...", false);
      Display.bodyRow(2, b, false);
      Display.bodyRow(3, "SELECT: check", false);
    } else {
      snprintf(b, sizeof(b), "White:%s Dark:%s", okWhite_ ? "PASS" : "FAIL",
               okDark_ ? "PASS" : "FAIL");
      Display.bodyRow(0, "3/3 Result", false);
      Display.bodyRow(1, b, false);
      Display.bodyRow(2, okWhite_ && okDark_ ? "Edge sensors OK"
                                             : "Adjust module pot!",
                      false);
      Display.bodyRow(3, "SELECT: redo", false);
    }
  }
  const char *hint() override { return "SEL:Step BK:Back"; }

 private:
  uint8_t step_ = 0;
  bool okWhite_ = false, okDark_ = false;
  uint32_t last_ = 0;
};
static EdgeCheckScreen edgeCheck;

// ---------------- CALIBRATE: distance zero reference ----------------
// Center sensor against a flat target at TALON_CAL_REF_MM; the difference
// becomes the offset applied to every opponent sensor.
class DistZeroScreen : public LzScreen {
 public:
  DistZeroScreen() : LzScreen("DIST-CAL") {}
  bool onEvent(const LzEvent &ev) override {
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      if (opp[2].ok) {
        int16_t raw = (int16_t)(opp[2].mm - G.cur.tofZeroOffsetMm);
        G.cur.tofZeroOffsetMm = (int16_t)(TALON_CAL_REF_MM - raw);
        talonSaveWithFeedback();
      } else {
        Buzzer.play(SND_ERROR);
        Message.show("Center sensor: no", "reading. Check wiring");
      }
      return true;
    }
    return false;
  }
  void onTick(uint32_t now) override {
    if (now - last_ >= 150) {
      last_ = now;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    (void)g;
    char b[26];
    snprintf(b, sizeof(b), "Target at %dmm,", TALON_CAL_REF_MM);
    Display.bodyRow(0, b, false);
    Display.bodyRow(1, "then SELECT.", false);
    if (opp[2].ok)
      snprintf(b, sizeof(b), "Center: %dmm", opp[2].mm);
    else
      snprintf(b, sizeof(b), "Center: no reading");
    Display.bodyRow(2, b, false);
    snprintf(b, sizeof(b), "Offset: %+dmm", G.cur.tofZeroOffsetMm);
    Display.bodyRow(3, b, false);
  }
  const char *hint() override { return "SEL:Capture BK:Back"; }

 private:
  uint32_t last_ = 0;
};
static DistZeroScreen distZero;

static void openEdgeCheck() { OS.push(&edgeCheck); }
static void openDistZero() {
  if (OS.editAllowed()) OS.push(&distZero);
}
// Polarity settings (spec Edge Calibration, extended this pass to the bump
// switch): matches whichever module/switch's output sense is wired in.
static const char *const POLARITY_NAMES[2] = {"Active-High", "Active-Low"};
static void editEdgePolarity() {
  EnumEditor.open("Edge polarity", POLARITY_NAMES, 2, &G.cur.edgePolarity);
}
static void vEdgePol(char *o, size_t n) {
  snprintf(o, n, "%s", G.cur.edgePolarity ? "Act-LO" : "Act-HI");
}
static void editBumpPolarity() {
  EnumEditor.open("Bump polarity", POLARITY_NAMES, 2, &G.cur.bumpPolarity);
}
static void vBumpPol(char *o, size_t n) {
  snprintf(o, n, "%s", G.cur.bumpPolarity ? "Act-LO" : "Act-HI");
}
// ---------------- CALIBRATE: sensor baseline (clear view) ----------------
// Averages each analog enemy sensor for 1 s with NOTHING in front (40 cm+
// clear). Sharps that see the robot's own fascia/legs idle high; afterwards
// a target has to read Margin above this to count. Digital sensors skip.
class BaselineScreen : public LzScreen {
 public:
  BaselineScreen() : LzScreen("BASELINE") {}
  void onEnter() override { st_ = 0; }
  bool onEvent(const LzEvent &ev) override {
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS && st_ != 1) {
      for (uint8_t i = 0; i < 5; i++) sum_[i] = 0;
      n_ = 0;
      t0_ = millis();
      st_ = 1;
      return true;
    }
    if (ev.btn == BTN_START && ev.type == EV_PRESS && st_ != 1) {  // clear
      for (uint8_t i = 0; i < 5; i++) G.cur.baseMv[i] = 0;
      st_ = 3;
      return true;
    }
    return false;
  }
  void onTick(uint32_t now) override {
    if (st_ != 1) return;
    if (now - last_ >= 20) {
      last_ = now;
      for (uint8_t i = 0; i < 5; i++) sum_[i] += opp[i].raw;
      n_++;
    }
    if (now - t0_ >= 1000 && n_) {
      for (uint8_t i = 0; i < 5; i++) {
        uint8_t m = G.cur.sensorModel[i];
        bool sharp = m == SM_GP2Y0A21 || m == SM_GP2Y0A02 || m == SM_GP2Y0A41;
        G.cur.baseMv[i] = sharp ? (int16_t)(sum_[i] / n_) : 0;
      }
      st_ = 2;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    (void)g;
    char b[26];
    if (st_ == 1) {
      Display.bodyRow(1, "Measuring... keep", false);
      Display.bodyRow(2, "the front CLEAR", false);
      return;
    }
    if (st_ == 0 || st_ == 3) {
      Display.bodyRow(0, "Nothing within 40cm", false);
      Display.bodyRow(1, "of the front, then", false);
      Display.bodyRow(2, "OK = capture", false);
      Display.bodyRow(3, st_ == 3 ? "(baselines cleared)" : "> = clear baselines", false);
      return;
    }
    // result: show each sensor's idle mV; > ~900 mV = it sees itself
    for (uint8_t r = 0; r < 4; r++) {
      if (r == 0) {
        snprintf(b, sizeof(b), "L %d  C %d  R %d mV", G.cur.baseMv[1],
                 G.cur.baseMv[2], G.cur.baseMv[3]);
      } else if (r == 1) {
        bool bl = G.cur.baseMv[1] > 900, br = G.cur.baseMv[3] > 900,
             bc = G.cur.baseMv[2] > 900;
        if (bl || br || bc)
          snprintf(b, sizeof(b), "BLOCKED:%s%s%s", bl ? " L" : "", bc ? " C" : "",
                   br ? " R" : "");
        else
          snprintf(b, sizeof(b), "All clear - saved");
      } else if (r == 2) {
        snprintf(b, sizeof(b), "Blocked = sees own");
      } else {
        snprintf(b, sizeof(b), "fascia: fix mount");
      }
      Display.bodyRow(r, b, r == 1);
    }
  }
  const char *hint() override { return "SEL:Capture BK:Back"; }

 private:
  uint8_t st_ = 0;  // 0 ready, 1 measuring, 2 done, 3 cleared
  uint32_t t0_ = 0, last_ = 0, n_ = 0;
  uint32_t sum_[5] = {};
};
static BaselineScreen baselineScreen;
static void openBaseline() { OS.push(&baselineScreen); }

static const LzMenuItem CAL_ITEMS[] = {
    {"Sensor baseline", openBaseline, nullptr},
    {"Edge Sensor Check", openEdgeCheck, nullptr},
    {"Edge Polarity", editEdgePolarity, vEdgePol},
    {"Bump Polarity", editBumpPolarity, vBumpPol},
    {"Distance Zero", openDistZero, nullptr},
};
static LzMenuScreen calMenu("CALIB", CAL_ITEMS, 5);
void openCalibrate() { OS.push(&calMenu); }

// ---------------- MOTOR TEST ----------------
class MotorTestScreen : public LzScreen {
 public:
  MotorTestScreen() : LzScreen("MTEST") {}
  void onLeave() override { talonMotorsStop(); }
  bool onEvent(const LzEvent &ev) override {
    if ((ev.btn == BTN_UP || ev.btn == BTN_DOWN) && ev.type == EV_PRESS) {
      sel_ = (uint8_t)((sel_ + (ev.btn == BTN_DOWN ? 1 : 2)) % 3);
      return true;
    }
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      if (sel_ == 0) motor_ ^= 1;
      else if (sel_ == 1) rev_ ^= 1;
      else speed_ = (uint8_t)(speed_ % 4 + 1);
      return true;
    }
    if (ev.btn == BTN_START) {
      if (ev.type == EV_PRESS) {
        int16_t p = (int16_t)(speed_ * 25) * (rev_ ? -1 : 1);
        talonMotorsTestPulse(motor_ == 0 ? p : 0, motor_ == 1 ? p : 0, 30000);
      } else if (ev.type == EV_RELEASE) {
        talonMotorsStop();
      }
      return true;
    }
    return false;
  }
  void draw(U8G2 &g) override {
    (void)g;
    char b[26];
    snprintf(b, sizeof(b), "Motor: %s", motor_ == 0 ? "LEFT" : "RIGHT");
    Display.bodyRow(0, b, sel_ == 0);
    snprintf(b, sizeof(b), "Dir:   %s", rev_ ? "REVERSE" : "FORWARD");
    Display.bodyRow(1, b, sel_ == 1);
    snprintf(b, sizeof(b), "Speed: %d%%", speed_ * 25);
    Display.bodyRow(2, b, sel_ == 2);
    Display.bodyRow(3, "Hold START to jog", false);
  }
  const char *hint() override { return "SEL:Cyc ST:Jog BK:Back"; }

 private:
  uint8_t sel_ = 0, motor_ = 0, speed_ = 1;
  bool rev_ = false;
};
static MotorTestScreen motorTest;
void openMotorTest() { OS.push(&motorTest); }

// ---------------- ORIENTATION (IMU) ----------------
static void editTilt() {
  NumEditor.openI("Tilt limit", &G.cur.tiltLimitDeg, 20, 90, 5, " deg");
}
static void editPush() {
  NumEditor.openI("Push sense x0.1g", &G.cur.pushSense, 1, 20, 1);
}

class OrientationScreen : public LzScreen {
 public:
  OrientationScreen() : LzScreen("IMU") {}
  bool onEvent(const LzEvent &ev) override {
    if ((ev.btn == BTN_UP || ev.btn == BTN_DOWN) && ev.type == EV_PRESS) {
      sel_ = (uint8_t)((sel_ + (ev.btn == BTN_DOWN ? 1 : 2)) % 3);
      return true;
    }
    if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      if (sel_ == 0) {
        if (OS.editAllowed()) {
          G.cur.autoStopFlip ^= 1;
          Buzzer.play(SND_CONFIRM);
        }
      } else if (sel_ == 1) {
        editTilt();
      } else {
        editPush();
      }
      return true;
    }
    return false;
  }
  void onTick(uint32_t now) override {
    if (now - last_ >= 150) {
      last_ = now;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    (void)g;
    char b[26];
    const char *st = !imu.present ? "IMU FAIL"
                     : imu.flipped ? "FLIPPED!"
                     : imu.tiltDeg > G.cur.tiltLimitDeg ? "TILTED!"
                                                        : "FLAT ok";
    snprintf(b, sizeof(b), "[%s] %d deg %s", st, (int)imu.tiltDeg,
             imu.present ? "PASS" : "FAIL");
    Display.bodyRow(0, b, false);
    snprintf(b, sizeof(b), "AutoStop flip: %s", G.cur.autoStopFlip ? "ON" : "OFF");
    Display.bodyRow(1, b, sel_ == 0);
    snprintf(b, sizeof(b), "Tilt limit: %d deg", G.cur.tiltLimitDeg);
    Display.bodyRow(2, b, sel_ == 1);
    snprintf(b, sizeof(b), "Push sense: %d", G.cur.pushSense);
    Display.bodyRow(3, b, sel_ == 2);
  }
  const char *hint() override { return "UD SEL:Edit BK:Back"; }

 private:
  uint8_t sel_ = 0;
  uint32_t last_ = 0;
};
static OrientationScreen orientation;
void openOrientation() { OS.push(&orientation); }
