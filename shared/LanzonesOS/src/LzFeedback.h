// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// Buzzer (non-blocking pattern player), status LED (single RGB), battery/
// power monitor.
#pragma once
#include <Adafruit_INA219.h>
#include <Arduino.h>

#include "LzConfig.h"
#include "LzPins.h"
#if LZ_STATUS_LED_RGB
#include <Adafruit_NeoPixel.h>
#endif

// ---------------- Buzzer ----------------
enum LzSound : uint8_t {
  SND_CLICK, SND_CONFIRM, SND_ERROR, SND_MATCH_START, SND_LOWBATT, SND_BOOT
};

class LzBuzzer {
 public:
  void begin();
  void play(LzSound s);
  void tick(uint32_t now);
  void stop();

 private:
  const uint16_t *seq_ = nullptr;  // freq,ms pairs; freq 0 = rest
  uint8_t len_ = 0, idx_ = 0;
  uint32_t stepEnd_ = 0;
  bool active_ = false;
};

// ---------------- Status LEDs (spec 1) ------------
// Two hardware flavours, one state machine:
//  - LZ_STATUS_LED_RGB 1: one WS2812 pixel (STM32 board), colour-coded.
//    NeoPixel .show() bit-bangs ~30us with interrupts briefly disabled —
//    only called when the resolved colour actually changes.
//  - LZ_STATUS_LED_RGB 0: up to three plain GPIO LEDs used as a traffic
//    light, RED / YELLOW / GREEN (ESP32 board). Unwired colours = LZ_PIN_NONE.
// Priority: fault (3 s) > low battery > locked > base state.
enum LzLedState : uint8_t {
  LZLED_READY,      // RGB solid green   | traffic: green solid
  LZLED_ARMED,      // RGB fast green    | traffic: green fast (generic busy)
  LZLED_POSTMATCH,  // RGB slow amber    | traffic: yellow slow
  LZLED_FAULT,      // RGB fast red      | traffic: red fast — OVERLAY that
                    // clears itself after 3 s (never sticks)
  LZLED_OFF,
  LZLED_COUNTDOWN,  // start countdown: see startCountdown()
  LZLED_RUNNING,    // RGB fast green    | traffic: green fast
  LZLED_ESCAPE,     // RGB fast green    | traffic: red solid + green fast
  LZLED_MANUAL,     // RGB solid green   | traffic: yellow solid
  LZLED_STANDBY,    // ARMED, waiting for GO: RGB solid red | traffic: red solid
};

class LzLeds {
 public:
  void begin();
  // LZLED_FAULT is a 3 s overlay; every other state replaces the base state
  void setState(LzLedState s);
  // Countdown light sequence over totalMs (traffic: red blink each second
  // for 5-4, yellow for 3-2, red+yellow fast in the last second).
  void startCountdown(uint32_t totalMs);
  void setLocked(bool l) { locked_ = l; }        // overlay: blue / yellow blip
  void setLowBattery(bool low) { lowBatt_ = low; }  // overlay: red
  // Freeze all colour transitions (WS2812 only): while frozen, tick()
  // never calls .show() — the bit-bang briefly disables interrupts, and
  // that must never happen during the 200Hz control ISR's window (RUN MODE,
  // tied 1:1 to OS::setRunActive). One deterministic write happens when
  // freezing STARTS. Plain GPIO LEDs never freeze (no interrupt masking).
  void setFrozen(bool f);
  void tick(uint32_t now);

 private:
#if LZ_STATUS_LED_RGB
  Adafruit_NeoPixel pixel_{1, LZ_PIN_LED_RGB, NEO_GRB + NEO_KHZ800};
#endif
  uint32_t resolve(uint32_t now, bool forceSolid) const;
  void write(uint32_t c);
  LzLedState state_ = LZLED_READY;
  bool locked_ = false;
  bool lowBatt_ = false;
  bool frozen_ = false;
  uint32_t faultUntil_ = 0;          // 0 = no fault overlay
  uint32_t cdT0_ = 0, cdTotal_ = 0;  // countdown timing
  uint32_t lastColor_ = 0xFFFFFFFF;  // change-driven: only write when it differs
};

// ---------------- Battery / power monitor (INA219, spec 1) ----------------
// Replaces the old voltage-divider ADC read — shares the I2C bus, no pin
// cost, and adds real current draw (used by Traction Control as a stronger
// slip signal than the accelerometer-mismatch proxy alone).
class LzBattery {
 public:
  void begin();
  void tick(uint32_t now);
  bool present() const { return present_; }
  float voltage() const { return volts_; }
  float currentMa() const { return currentMa_; }
  float powerMw() const { return powerMw_; }
  int percent() const;              // -1 until first reading
  void setWarnVoltage(float v) { warnV_ = v; }
  float warnVoltage() const { return warnV_; }
  bool isLow() const { return low_; }

 private:
  Adafruit_INA219 ina_{LZ_INA219_ADDR};
  bool present_ = false;
  float volts_ = -1.0f;
  float currentMa_ = 0, powerMw_ = 0;
  float warnV_ = 7.0f;
  bool low_ = false;
  uint32_t lastSample_ = 0;
};
