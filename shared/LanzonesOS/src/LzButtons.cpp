// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
#include "LzButtons.h"
#include "LzPins.h"

static const uint8_t PIN_OF[BTN_COUNT] = {
    LZ_PIN_BTN_UP, LZ_PIN_BTN_DOWN, LZ_PIN_BTN_SELECT,
    LZ_PIN_BTN_BACK, LZ_PIN_BTN_START};

// No dedicated BACK button (3-button boards): BACK is a double-click of
// SELECT (OK). See okDoubleClick().
static const bool BACK_IS_DCLICK =
    (LZ_PIN_BTN_BACK == LZ_PIN_NONE) && (LZ_PIN_BTN_SELECT != LZ_PIN_NONE);

void LzButtons::begin() {
  for (uint8_t i = 0; i < BTN_COUNT; i++)
    if (PIN_OF[i] != LZ_PIN_NONE) pinMode(PIN_OF[i], INPUT_PULLUP);
}

void LzButtons::virtualTap(LzBtn b) {
  if (b >= BTN_COUNT) return;  // bounds check
  virtualUntil_[b] = millis() + 80;  // clears debounce, registers one press
}

void LzButtons::virtualPress(LzBtn b, uint16_t ms) {
  if (b >= BTN_COUNT) return;
  uint32_t until = millis() + ms;
  // extend, never shorten: back-to-back calls keep one continuous press
  if (virtualUntil_[b] == 0 || (int32_t)(until - virtualUntil_[b]) > 0)
    virtualUntil_[b] = until;
}

void LzButtons::virtualHold(LzBtn b) {
  if (b >= BTN_COUNT) return;
  virtualUntil_[b] = millis() + (LZ_HOLD_MS + 200);  // outlasts the hold gesture
}

void LzButtons::push(LzBtn b, LzEvType t) {
  uint8_t nextTail = (uint8_t)((qTail_ + 1) % QLEN);
  if (nextTail == qHead_) return;  // queue full: drop (bounds-safe)
  q_[qTail_] = {b, t};
  qTail_ = nextTail;
}

bool LzButtons::next(LzEvent &ev) {
  if (qHead_ == qTail_) return false;
  ev = q_[qHead_];
  qHead_ = (uint8_t)((qHead_ + 1) % QLEN);
  return true;
}

// Splits the physical OK button into SELECT and BACK:
//  - single click  -> SELECT, sent LZ_DCLICK_MS after release (the wait is
//                     what lets a second click turn it into BACK)
//  - double click  -> BACK (second press within LZ_DCLICK_MS of release)
//  - press & hold  -> SELECT held from LZ_DCLICK_MS on, so hold-to-confirm
//                     and the name editor's hold still work
// `ok` is the raw level; it gets its own debounce before the state machine.
void LzButtons::okDoubleClick(bool ok, uint32_t now, bool phys[]) {
  if (ok != okRaw_) {
    okRaw_ = ok;
    okEdge_ = now;
  }
  if (okRaw_ != okStable_ && now - okEdge_ >= LZ_DEBOUNCE_MS) okStable_ = okRaw_;
  bool down = okStable_;
  switch (okState_) {
    case OK_IDLE:
      if (down) { okState_ = OK_DOWN1; okT_ = now; }
      break;
    case OK_DOWN1:  // first press, not yet known to be a click or a hold
      if (!down) { okState_ = OK_WAIT2; okT_ = now; }
      else if (now - okT_ >= LZ_DCLICK_MS) okState_ = OK_SELECT;  // a hold
      break;
    case OK_WAIT2:  // released once: a second press makes it BACK
      if (down) okState_ = OK_BACK;
      else if (now - okT_ >= LZ_DCLICK_MS) {
        virtualTap(BTN_SELECT);  // single click confirmed
        okState_ = OK_IDLE;
      }
      break;
    case OK_SELECT:
    case OK_BACK:
      if (!down) okState_ = OK_IDLE;
      break;
  }
  phys[BTN_SELECT] = okState_ == OK_SELECT;
  phys[BTN_BACK] = okState_ == OK_BACK;
}

void LzButtons::poll(uint32_t now) {
  bool phys[BTN_COUNT];
  for (uint8_t i = 0; i < BTN_COUNT; i++)  // active low, pull-up
    phys[i] = PIN_OF[i] != LZ_PIN_NONE && digitalRead(PIN_OF[i]) == LOW;
  if (diag_) {  // raw levels, before any filtering (1 = pressed)
    uint8_t bits = 0;
    for (uint8_t i = 0; i < BTN_COUNT; i++) bits |= (uint8_t)(phys[i] << i);
    if (bits != diagLast_) {
      diagLast_ = bits;
      Serial.printf("[BTN] %lu UP=%d DOWN=%d OK=%d START=%d\n", (unsigned long)now,
                    phys[BTN_UP], phys[BTN_DOWN], phys[BTN_SELECT], phys[BTN_START]);
    }
  }
  if (BACK_IS_DCLICK) okDoubleClick(phys[BTN_SELECT], now, phys);
  for (uint8_t i = 0; i < BTN_COUNT; i++) {
    bool virtualHeld = virtualUntil_[i] != 0 && (int32_t)(now - virtualUntil_[i]) < 0;
    if (virtualUntil_[i] != 0 && !virtualHeld) virtualUntil_[i] = 0;  // expired
    bool r = phys[i] || virtualHeld;
    if (r != raw_[i]) {
      raw_[i] = r;
      lastEdge_[i] = now;
    }
    // timed debounce — accept the raw state once stable for LZ_DEBOUNCE_MS
    if (raw_[i] != stable_[i] && (now - lastEdge_[i]) >= LZ_DEBOUNCE_MS) {
      stable_[i] = raw_[i];
      if (stable_[i]) {
        pressedAt_[i] = now;
        lastRepeat_[i] = now;
        holdFired_[i] = false;
        push((LzBtn)i, EV_PRESS);
      } else {
        push((LzBtn)i, EV_RELEASE);
      }
    }
    if (stable_[i]) {
      uint32_t held = now - pressedAt_[i];
      // UP/DOWN fast-scroll on numeric fields after ~1 s held (spec 1.0)
      if ((i == BTN_UP || i == BTN_DOWN) && held >= LZ_FASTSCROLL_AFTER &&
          (now - lastRepeat_[i]) >= LZ_FASTSCROLL_EVERY) {
        lastRepeat_[i] = now;
        push((LzBtn)i, EV_REPEAT);
      }
      // 1 s hold gesture (hold-to-confirm)
      if (!holdFired_[i] && held >= LZ_HOLD_MS) {
        holdFired_[i] = true;
        push((LzBtn)i, EV_HOLD);
      }
    }
  }
}
