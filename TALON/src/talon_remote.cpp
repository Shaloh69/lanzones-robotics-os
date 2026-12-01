// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// IR remote (NEC, HX1838-class receiver) — the robot's ONLY input on the
// ESP32 board (its buttons are disabled, see LzPins.h). Keys are mapped onto
// the five OS buttons, so every screen works unchanged:
//
//   key      menus / editors                RUN screen        DRIVE mode
//   ^ v      move / change value (hold=fast) switch strategy   fwd / reverse
//   OK       select / save (hold=confirm)    -                 exit
//   <        back / cancel                   back              spin left
//   >        test / jog (START)              -                 spin right
//   #        START / STOP from any screen (opens RUN and arms the countdown)
//   *        STOP everything (match or drive)
//   1-9      pick strategy N (opens RUN)                       1-4: speed
//   0        open manual DRIVE                                 exit
//
// Power-up is always the menus, motors off, nothing armed.
// Key codes are copied from the MEGASUMO build's config.h (IR_0..IR_TUNE) —
// the same 17-key NEC remote; the address byte is ignored, as there.
#include "pin_config.h"

#include <LzOS.h>
#include <LzUi.h>

#include "talon_blackbox.h"
#include "talon_hw.h"
#include "talon_model.h"

bool runScreenShow();
bool runScreenOnTop();
bool runSelectNth(uint8_t n);

#if TALON_HAS_IR
#define DECODE_NEC  // only NEC: keeps the build lean
#include <IRremote.hpp>

enum RKey : uint8_t {
  RK_NONE, RK_0, RK_1, RK_2, RK_3, RK_4, RK_5, RK_6, RK_7, RK_8, RK_9,
  RK_OK, RK_UP, RK_DOWN, RK_LEFT, RK_RIGHT, RK_STAR, RK_HASH
};
static const char *const RKEY_NAMES[] = {
    "?", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9",
    "OK", "UP", "DOWN", "LEFT", "RIGHT", "*", "#"};

struct KeyCode {
  uint8_t cmd;
  RKey key;
};
static const KeyCode KEYMAP[] = {  // MEGASUMO config.h IR_* values
    {0x19, RK_0}, {0x45, RK_1}, {0x46, RK_2}, {0x47, RK_3}, {0x44, RK_4},
    {0x40, RK_5}, {0x43, RK_6}, {0x07, RK_7}, {0x15, RK_8}, {0x09, RK_9},
    {0x1C, RK_OK}, {0x18, RK_UP}, {0x52, RK_DOWN}, {0x08, RK_LEFT},
    {0x5A, RK_RIGHT}, {0x16, RK_STAR}, {0x0D, RK_HASH},
};

// A key counts as held while NEC repeat frames keep arriving (every
// ~108 ms). MEGASUMO's MANUAL_PULSE_MS was 150; menu keys get a bit more.
static const uint16_t DRIVE_HOLD_MS = 150;
static const uint16_t KEY_HOLD_MS = 170;
static uint8_t irPin = PIN_IR;  // resolved at boot, see remoteBegin()

static RKey lookup(uint8_t cmd) {
  for (const KeyCode &k : KEYMAP)
    if (k.cmd == cmd) return k.key;
  return RK_NONE;
}

// last frame, for the Remote test screen
static uint8_t lastCmd = 0;
static uint16_t lastAddr = 0;
static RKey lastKey = RK_NONE;
static bool lastRepeat = false;
static uint32_t frames = 0;

// ---------------- DRIVE (manual RC) screen ----------------
// Picture, not numbers: a direction arrow in the middle, a speed bar under
// it, and edge lights in the corners.
class DriveScreen : public LzScreen {
 public:
  DriveScreen() : LzScreen("DRIVE") {}
  void onEnter() override {
    Leds.setState(LZLED_MANUAL);  // yellow solid
    bbBegin(BB_DRIVE, G.cur.activeStrategy);
  }
  void onLeave() override {
    talonMotorsStop();
    Leds.setState(LZLED_READY);
    bbEnd("DRIVE END");
  }
  void onTick(uint32_t now) override {
    if (dir_ && now - lastDrive_ > DRIVE_HOLD_MS) {  // released: stopped
      dir_ = 0;
      OS.requestRedraw();
    }
    uint8_t e = (uint8_t)((edgeL ? 1 : 0) | (edgeR ? 2 : 0));
    if (e != edges_) {
      edges_ = e;
      OS.requestRedraw();
    }
  }
  // dir: 0 stop, 1 fwd, 2 rev, 3 left, 4 right
  void drive(uint8_t dir, bool blocked, uint32_t now) {
    if (dir != dir_) bbEvent(BB_EV_DRIVE, dir);
    if (dir != dir_ || blocked != blocked_) OS.requestRedraw();
    dir_ = dir;
    blocked_ = blocked;
    lastDrive_ = now;
  }
  void draw(U8G2 &g) override {
    // direction arrow, centred at (64, 29)
    const int cx = 64, cy = 29;
    switch (dir_) {
      case 1: g.drawTriangle(cx, cy - 13, cx - 11, cy + 3, cx + 11, cy + 3);
              g.drawBox(cx - 4, cy + 3, 9, 9); break;
      case 2: g.drawTriangle(cx, cy + 13, cx - 11, cy - 3, cx + 11, cy - 3);
              g.drawBox(cx - 4, cy - 12, 9, 9); break;
      case 3: g.drawTriangle(cx - 16, cy, cx - 2, cy - 11, cx - 2, cy + 11);
              g.drawBox(cx - 2, cy - 4, 14, 9); break;
      case 4: g.drawTriangle(cx + 16, cy, cx + 2, cy - 11, cx + 2, cy + 11);
              g.drawBox(cx - 12, cy - 4, 14, 9); break;
      default: g.drawFrame(cx - 9, cy - 9, 19, 19);  // stopped: square
               g.drawBox(cx - 4, cy - 4, 9, 9); break;
    }
    g.setFont(u8g2_font_5x7_tr);
    if (blocked_) g.drawStr(cx - 30, 51, "EDGE! no fwd");
    // edge lights (filled = white line under that sensor)
    g.drawStr(0, 19, "EDGE");
    if (edgeL) g.drawBox(0, 21, 14, 8); else g.drawFrame(0, 21, 14, 8);
    g.drawStr(108, 19, "EDGE");
    if (edgeR) g.drawBox(114, 21, 14, 8); else g.drawFrame(114, 21, 14, 8);
    // speed bar (bottom-left): 1-4 keys pick 25/50/75/100 %
    g.drawStr(0, 41, "SPEED 1-4");
    g.drawFrame(0, 43, 30, 7);
    g.drawBox(1, 44, (uint8_t)(28 * G.cur.manualPct / 100), 5);
    char b[8];
    snprintf(b, sizeof(b), "%d%%", G.cur.manualPct);
    g.drawStr(108, 49, b);
  }
  const char *hint() override { return "Arrows:drive OK:exit"; }

 private:
  uint8_t dir_ = 0, edges_ = 0;
  bool blocked_ = false;
  uint32_t lastDrive_ = 0;
};
static DriveScreen driveScreen;

void openDriveScreen() {
  if (runState() == RS_COUNTDOWN || runState() == RS_RUNNING) {
    Message.show("Match running", "Stop it first (*)");
    return;
  }
  OS.push(&driveScreen);
}

// ---------------- Remote test screen ----------------
class RemoteTestScreen : public LzScreen {
 public:
  RemoteTestScreen() : LzScreen("IR-TEST") {}
  void onEnter() override { seen_ = frames; }
  void onTick(uint32_t now) override {
    (void)now;
    if (frames != seen_) {
      seen_ = frames;
      OS.requestRedraw();
    }
  }
  void draw(U8G2 &g) override {
    (void)g;
    char b[26];
    snprintf(b, sizeof(b), "Receiver on IO%d", irPin);
    Display.bodyRow(0, b, false);
    if (!frames) {
      Display.bodyRow(1, "Press any key...", false);
      return;
    }
    snprintf(b, sizeof(b), "Key: %s%s", RKEY_NAMES[lastKey],
             lastKey == RK_NONE ? " (unknown)" : "");
    Display.bodyRow(1, b, true);
    snprintf(b, sizeof(b), "cmd 0x%02X addr 0x%02X", lastCmd, lastAddr);
    Display.bodyRow(2, b, false);
    snprintf(b, sizeof(b), "frames %lu %s", (unsigned long)frames,
             lastRepeat ? "(held)" : "");
    Display.bodyRow(3, b, false);
  }
  const char *hint() override { return "BK:Back"; }

 private:
  uint32_t seen_ = 0;
};
static RemoteTestScreen remoteTest;

// ---------------- key handling ----------------
static bool matchActive() {
  return runState() == RS_COUNTDOWN || runState() == RS_RUNNING;
}

static void driveKey(RKey k, bool repeat, uint32_t now) {
  int16_t v = G.cur.manualPct, t = G.cur.manualTurnPct;
  if (k == RK_UP || k == RK_DOWN || k == RK_LEFT || k == RK_RIGHT) {
    int16_t l, r;
    uint8_t dir;
    if (k == RK_UP) { l = v; r = v; dir = 1; }
    else if (k == RK_DOWN) { l = -v; r = -v; dir = 2; }
    else if (k == RK_LEFT) { l = -t; r = t; dir = 3; }
    else { l = t; r = -t; dir = 4; }
    // Edge stop: never forward onto white; backing off still works
    bool blocked = G.cur.manualEdgeStop && k == RK_UP && (edgeL || edgeR);
    if (blocked) l = r = 0;
    talonManualDrive(l, r, DRIVE_HOLD_MS);
    driveScreen.drive(blocked ? 0 : dir, blocked, now);
    return;
  }
  if (repeat) return;
  switch (k) {
    case RK_1: case RK_2: case RK_3: case RK_4:
      G.cur.manualPct = (int16_t)((k - RK_0) * 25);
      OS.requestRedraw();
      break;
    case RK_OK: case RK_STAR: case RK_0:
      OS.pop();  // onLeave stops the motors
      break;
    case RK_HASH:  // from drive mode: leave it, then arm (OK/# again = GO)
      OS.pop();
      if (runScreenShow()) runArmOrGo();
      break;
    default: break;
  }
}

static void handleKey(RKey k, bool repeat, uint32_t now) {
  if (OS.top() == &driveScreen) {
    driveKey(k, repeat, now);
    return;
  }
  // navigation keys -> OS buttons; repeats extend the press (= holding)
  switch (k) {
    case RK_UP:    Buttons.virtualPress(BTN_UP, KEY_HOLD_MS); return;
    case RK_DOWN:  Buttons.virtualPress(BTN_DOWN, KEY_HOLD_MS); return;
    case RK_OK:    Buttons.virtualPress(BTN_SELECT, KEY_HOLD_MS); return;
    case RK_LEFT:  Buttons.virtualPress(BTN_BACK, KEY_HOLD_MS); return;
    case RK_RIGHT:  // START = test/jog; on RUN it toggles the blind test
      Buttons.virtualPress(BTN_START, KEY_HOLD_MS);
      return;
    default: break;
  }
  if (repeat) return;  // the rest act once per press
  switch (k) {
    case RK_HASH:  // ARM, then GO — same as OK on the RUN screen, any screen
      if (matchActive()) runAbort("REMOTE STOP");
      else if (runScreenShow()) runArmOrGo();  // only ever armed with RUN visible
      break;
    case RK_STAR:  // STOP everything, and disarm
      if (matchActive()) runAbort("REMOTE STOP");
      runDisarm();
      talonMotorsStop();
      break;
    case RK_0:
      openDriveScreen();
      break;
    case RK_NONE:
      break;
    default:  // 1-9: strategy select
      if (!matchActive() && runScreenShow()) runSelectNth((uint8_t)(k - RK_0));
      break;
  }
}

// A receiver's output idles HIGH. With the internal pull-down on IO4, only
// a connected receiver can read HIGH there — otherwise fall back to J10.
void remoteBegin() {
  pinMode(PIN_IR, INPUT_PULLDOWN);
  delay(2);  // boot-time only
  uint8_t highs = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (digitalRead(PIN_IR) == HIGH) highs++;
    delayMicroseconds(250);
  }
  irPin = highs >= 6 ? PIN_IR : PIN_IR_ALT;
  pinMode(PIN_IR, INPUT);
  IrReceiver.begin(irPin, DISABLE_LED_FEEDBACK);
}

void remoteTick(uint32_t now) {
  if (!IrReceiver.decode()) return;
  uint8_t cmd = (uint8_t)IrReceiver.decodedIRData.command;
  uint16_t addr = IrReceiver.decodedIRData.address;
  bool repeat = IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT;
  bool nec = IrReceiver.decodedIRData.protocol == NEC;
  IrReceiver.resume();  // ready for the next frame ASAP
  if (!nec) return;     // noise / other protocols
  if (repeat) cmd = lastCmd;  // NEC repeat frames carry no command byte
  lastCmd = cmd;
  lastAddr = addr;
  lastKey = lookup(cmd);
  lastRepeat = repeat;
  frames++;
  if (!repeat) bbEvent(BB_EV_KEY, (uint8_t)lastKey);  // every press, logged
#if !LZ_REMOTE_UI
  if (!G.cur.remoteEnable) return;  // remote-only boards can't switch it off
#endif
  handleKey(lastKey, repeat, now);
}

// ---------------- SETTINGS > Remote ----------------
static const char *const ONOFF[] = {"OFF", "ON"};
static void editManual() {
  NumEditor.openI("Drive speed", &G.cur.manualPct, 10, 100, 5, "%");
}
static void editManualTurn() {
  NumEditor.openI("Drive turn speed", &G.cur.manualTurnPct, 10, 100, 5, "%");
}
static void editEdgeStop() {
  EnumEditor.open("Stop fwd at edge", ONOFF, 2, &G.cur.manualEdgeStop);
}
static void openTest() { OS.push(&remoteTest); }
static void vManual(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.manualPct); }
static void vManualTurn(char *o, size_t n) { snprintf(o, n, "%d%%", G.cur.manualTurnPct); }
static void vEdgeStop(char *o, size_t n) { snprintf(o, n, "%s", G.cur.manualEdgeStop ? "ON" : "OFF"); }

static const LzMenuItem REMOTE_ITEMS[] = {
    {"Drive speed", editManual, vManual},
    {"Drive turn", editManualTurn, vManualTurn},
    {"Edge stop", editEdgeStop, vEdgeStop},
    {"Remote test", openTest, nullptr},
};
static LzMenuScreen remoteMenu("REMOTE", REMOTE_ITEMS, 4, "SEL:Edit BK:Back");
void openRemoteMenu() { OS.push(&remoteMenu); }

#else  // board without an IR receiver
void remoteBegin() {}
void remoteTick(uint32_t now) { (void)now; }
void openRemoteMenu() { Message.show("No IR receiver", "on this board"); }
void openDriveScreen() { Message.show("No IR receiver", "on this board"); }
#endif
