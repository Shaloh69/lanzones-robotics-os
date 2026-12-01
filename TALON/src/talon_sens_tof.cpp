// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// STM32 sensor backend: 5x VL53L1X ToF (XSHUT via PCF8574 I2C expander,
// spec 1.2), 2x digital edge sensors + bump switch as expander inputs.
// Reads are non-blocking with short timeouts (VL53L1X timeout 15 ms per
// updated spec 6.1). Edges are event-driven off the PCF8574 /INT line.
#include "pin_config.h"

#if !TALON_SENSORS_ANALOG
#include <LzPlatform.h>
#include <VL53L1X.h>
#include <Wire.h>

#include "talon_hw.h"
#include "talon_model.h"

static bool expanderOk = false;  // PCF8574 #1 responded at boot
static VL53L1X tof[5];
static uint32_t tofLastOk[5] = {};
static uint32_t lastExpanderMs = 0;
// PCF8574 /INT (spec 1.2): the ISR only raises a flag — the actual I2C
// read happens in the main loop (never I2C inside an interrupt).
static volatile bool expanderIntFlag = false;
static void expanderIntIsr() { expanderIntFlag = true; }

static uint8_t expanderShadow = 0xFF;  // quasi-bidirectional: 1 = input/high

static bool expanderWrite(uint8_t val) {
  Wire.beginTransmission(TALON_EXPANDER_ADDR);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool expanderRead(uint8_t &val) {
  if (Wire.requestFrom((int)TALON_EXPANDER_ADDR, 1) != 1) return false;
  val = (uint8_t)Wire.read();
  return true;
}

static void expanderSetXshut(uint8_t idx, bool high) {
  if (high)
    expanderShadow |= (uint8_t)(1 << idx);
  else
    expanderShadow &= (uint8_t)~(1 << idx);
  // keep P5-P7 high (inputs stay readable on a PCF8574 when written 1)
  expanderWrite((uint8_t)(expanderShadow | 0xE0));
}

void sensBegin() {
  uint8_t dummy;
  expanderOk = expanderWrite(0xE0) && expanderRead(dummy);  // all XSHUT low
  if (expanderOk) {
    delay(10);  // boot-time only
    for (uint8_t i = 0; i < 5; i++) {
      lzWdtFeed();
      expanderSetXshut(i, true);
      delay(10);
      tof[i].setTimeout(15);  // short timeout per updated spec 6.1
      if (tof[i].init()) {
        tof[i].setAddress(0x2A + i);
        tof[i].setDistanceMode(VL53L1X::Short);
        tof[i].setMeasurementTimingBudget(20000);
        tof[i].startContinuous(33);
        opp[i].present = true;
      } else {
        opp[i].present = false;
      }
    }
  }
  // no expander: ToF + edge FAIL in Sensor Health, OS still runs
  // /INT is open-drain, active-low; a change on any expander input
  // asserts it until we read the port back.
  pinMode(PIN_EXPANDER_INT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_EXPANDER_INT), expanderIntIsr,
                  FALLING);
}

bool sensEdgeHwOk() { return expanderOk; }
const char *sensKindName() { return "ToF"; }

void sensUpdate(uint32_t now) {
  for (uint8_t i = 0; i < 5; i++) {
    OppSensor &o = opp[i];
    if (!o.present) {
      o.ok = false;
      o.mm = -1;
      continue;
    }
    if (tof[i].dataReady()) {
      uint16_t mm = tof[i].read(false);
      if (mm > 0 && !tof[i].timeoutOccurred()) {
        o.raw = mm;
        int32_t adj = (int32_t)mm + G.cur.tofZeroOffsetMm;
        o.mm = (int16_t)(adj < 0 ? 0 : (adj > 32767 ? 32767 : adj));
        tofLastOk[i] = now;
      }
    }
    o.ok = (now - tofLastOk[i]) < 300 && o.mm > 0;
    if (!o.ok) o.mm = -1;
  }
  // digital edge sensors via expander P5/P6: event-driven off /INT
  // (reading the port also clears the PCF8574's interrupt), plus a slow
  // 100 ms fallback read in case an INT edge was ever missed.
  if (expanderOk && (expanderIntFlag || now - lastExpanderMs >= 100)) {
    expanderIntFlag = false;
    lastExpanderMs = now;
    uint8_t v;
    if (expanderRead(v)) {
      bool rawL = (v & (1 << 5)) != 0;
      bool rawR = (v & (1 << 6)) != 0;
      // Edge Polarity setting (spec Edge Calibration): 0=Active-High
      edgeTripL = G.cur.edgePolarity ? !rawL : rawL;
      edgeTripR = G.cur.edgePolarity ? !rawR : rawR;
      // Bump/contact microswitch (P7) — Bump Polarity setting, same
      // convention as edges: 0=Active-High, 1=Active-Low.
      bool rawBump = (v & (1 << 7)) != 0;
      bumpContact = G.cur.bumpPolarity ? !rawBump : rawBump;
    }
  }
}
#endif
