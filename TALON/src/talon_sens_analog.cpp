// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// ESP32 sensor backend: 5 analog opponent sensors on ADC1 + 2 digital edge
// sensors (and an optional bump switch) on direct GPIO.
//
// Each opponent sensor is sampled every 4 ms into a 5-deep history; the
// CONFIG > Sensors > Filter setting picks a median over the last 1/3/5
// samples (Sharp outputs carry a spike every ~38 ms measurement cycle).
// Millivolts -> mm uses the per-sensor Model setting's curve.
#include "pin_config.h"

#if TALON_SENSORS_ANALOG
#include "talon_hw.h"
#include "talon_model.h"

static const uint8_t HIST = 5;
static uint16_t hist[5][HIST];
static uint8_t histPos = 0, histN = 0;
static uint32_t lastSample = 0;
static uint32_t lastWired[5] = {};

// Power-law fits of the Sharp datasheet curves: cm = k * V^e, valid only
// inside [minCm, maxCm]. Below vMin the output is the no-target floor.
struct SharpCurve {
  float k, e, vMin;
  int16_t minCm, maxCm;
};
static const SharpCurve CURVES[3] = {
    {27.728f, -1.2045f, 0.35f, 10, 80},   // GP2Y0A21
    {60.374f, -1.16f, 0.40f, 20, 150},    // GP2Y0A02
    {12.08f, -1.058f, 0.30f, 4, 30},      // GP2Y0A41
};

static int16_t sharpMm(uint8_t model, uint16_t mv) {
  const SharpCurve &c = CURVES[model < 3 ? model : 0];
  float v = mv / 1000.0f;
  if (v < c.vMin) return -1;
  float cm = c.k * powf(v, c.e);
  if (cm > c.maxCm) return -1;  // beyond the sensor's range: no target
  if (cm < c.minCm) cm = c.minCm;  // inside the fold-back zone: "very close"
  return (int16_t)(cm * 10.0f);
}

static uint16_t medianOf(const uint16_t *v, uint8_t n) {
  uint16_t s[HIST];
  for (uint8_t i = 0; i < n; i++) {  // insertion sort, n <= 5
    uint16_t x = v[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && s[j] > x) {
      s[j + 1] = s[j];
      j--;
    }
    s[j + 1] = x;
  }
  return s[n / 2];
}

void sensBegin() {
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);  // ~0.15-3.1 V full scale
  pinMode(PIN_EDGE_L, INPUT_PULLUP);  // a cut wire reads HIGH, never floats
  pinMode(PIN_EDGE_R, INPUT_PULLUP);
  if (PIN_BUMP != LZ_PIN_NONE) pinMode(PIN_BUMP, INPUT_PULLUP);
}

bool sensEdgeHwOk() { return true; }  // direct GPIO: nothing to enumerate
const char *sensKindName() { return "IR"; }

void sensUpdate(uint32_t now) {
  if (now - lastSample >= 4) {
    lastSample = now;
    for (uint8_t i = 0; i < 5; i++) hist[i][histPos] = analogReadMilliVolts(PIN_OPP[i]);
    histPos = (uint8_t)((histPos + 1) % HIST);
    if (histN < HIST) histN++;

    static const uint8_t TAPS[3] = {1, 3, 5};
    uint8_t n = TAPS[G.cur.sensorFilter < 3 ? G.cur.sensorFilter : 1];
    if (n > histN) n = histN;
    for (uint8_t i = 0; i < 5; i++) {
      uint16_t last[HIST];
      for (uint8_t k = 0; k < n; k++)  // newest n samples
        last[k] = hist[i][(histPos + HIST - 1 - k) % HIST];
      uint16_t mv = medianOf(last, n);
      OppSensor &o = opp[i];
      o.raw = mv;
      uint8_t model = G.cur.sensorModel[i];
      if (model == SM_DIGITAL_LO || model == SM_DIGITAL_HI) {
        bool high = mv > 1650;  // half of 3.3 V
        bool active = (model == SM_DIGITAL_HI) ? high : !high;
        o.present = true;     // a digital output can't be told from a cut wire
        o.mm = active ? 100 : -1;  // "something right there"
        o.ok = active;
        continue;
      }
      // A Sharp idles around 0.3-0.4 V with no target; ~0 V means unplugged.
      if (mv > 80) lastWired[i] = now;
      // Sharp outputs top out around 2.8-3.0 V. A pin pinned at the ADC
      // ceiling (~3.1 V) is a wiring fault (signal wire open or shorted to a
      // supply) — blackbox: Center sat at 3145 mV for a whole match and read
      // as "enemy at 20 cm" every frame, so the robot never searched. Treat
      // it as FAIL (shown in SENSORS) and ignore it.
      bool saturated = mv >= 3100;
      o.present = lastWired[i] != 0 && (now - lastWired[i]) < 500 && !saturated;
      int16_t mm = o.present ? sharpMm(model, mv) : -1;
      // self-reflection guard: only count it if clearly above the clear-view
      // baseline captured in TOOLS > Calibrate > Sensor baseline
      int16_t base = G.cur.baseMv[i];
      if (base > 0 && mv < base + G.cur.baseMarginMv) mm = -1;
      if (mm >= 0) {
        int32_t adj = (int32_t)mm + G.cur.tofZeroOffsetMm;
        mm = (int16_t)(adj < 0 ? 0 : adj);
      }
      o.mm = mm;
      o.ok = mm >= 0;
    }
  }

  // Edge Polarity: 0 = Active-High (module output HIGH on the white line)
  bool rawL = digitalRead(PIN_EDGE_L) == HIGH;
  bool rawR = digitalRead(PIN_EDGE_R) == HIGH;
  edgeTripL = G.cur.edgePolarity ? !rawL : rawL;
  edgeTripR = G.cur.edgePolarity ? !rawR : rawR;
  if (PIN_BUMP != LZ_PIN_NONE) {
    bool rawBump = digitalRead(PIN_BUMP) == HIGH;
    bumpContact = G.cur.bumpPolarity ? !rawBump : rawBump;
  }
}
#endif
