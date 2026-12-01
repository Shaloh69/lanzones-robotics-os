// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
#include "LzFeedback.h"
#include "LzPins.h"

// ---------------- Buzzer ----------------
// freq,ms pairs. freq 0 = rest.
static const uint16_t SEQ_CLICK[]  = {3500, 10};
static const uint16_t SEQ_CONF[]   = {2200, 40, 3000, 70};
static const uint16_t SEQ_ERR[]    = {500, 100, 350, 160};
static const uint16_t SEQ_MATCH[]  = {1800, 90, 0, 120, 1800, 90, 0, 120,
                                      1800, 90, 0, 120, 2800, 350};
static const uint16_t SEQ_LOW[]    = {900, 70, 700, 70, 500, 110};
static const uint16_t SEQ_BOOT[]   = {1400, 60, 1900, 60, 2600, 90};

struct SeqRef { const uint16_t *p; uint8_t pairs; };
static const SeqRef SEQS[] = {
    {SEQ_CLICK, 1}, {SEQ_CONF, 2}, {SEQ_ERR, 2},
    {SEQ_MATCH, 7}, {SEQ_LOW, 3},  {SEQ_BOOT, 3},
};

void LzBuzzer::begin() {
  if (LZ_PIN_BUZZER != LZ_PIN_NONE) pinMode(LZ_PIN_BUZZER, OUTPUT);
}

void LzBuzzer::play(LzSound s) {
  if (LZ_PIN_BUZZER == LZ_PIN_NONE) return;  // board has no buzzer
  if (s >= (uint8_t)(sizeof(SEQS) / sizeof(SEQS[0]))) return;
  seq_ = SEQS[s].p;
  len_ = SEQS[s].pairs;
  idx_ = 0;
  active_ = true;
  stepEnd_ = 0;  // start immediately on next tick
}

void LzBuzzer::stop() {
  active_ = false;
  if (LZ_PIN_BUZZER != LZ_PIN_NONE) noTone(LZ_PIN_BUZZER);
}

void LzBuzzer::tick(uint32_t now) {
  if (!active_) return;
  if (stepEnd_ != 0 && now < stepEnd_) return;
  if (stepEnd_ != 0) idx_++;
  if (idx_ >= len_) {
    stop();
    return;
  }
  uint16_t f = seq_[idx_ * 2], ms = seq_[idx_ * 2 + 1];
  if (f)
    tone(LZ_PIN_BUZZER, f);
  else
    noTone(LZ_PIN_BUZZER);
  stepEnd_ = now + ms;
}

// ---------------- Status LEDs ----------------
// resolve() returns a 0xRRGGBB colour on the RGB board, or a bit set of
// lit traffic-light LEDs (T_RED/T_YEL/T_GRN) on the GPIO board.
static const uint32_t C_RED = 0xFF0000, C_GREEN = 0x00FF00,
                      C_BLUE = 0x0000FF, C_AMBER = 0xFF8C00;
static const uint32_t T_RED = 1, T_YEL = 2, T_GRN = 4;
static const uint32_t FAULT_MS = 3000;

#if !LZ_STATUS_LED_RGB
static const uint8_t TRAFFIC_PINS[3] = {LZ_PIN_LED_RED, LZ_PIN_LED_YELLOW,
                                        LZ_PIN_LED_GREEN};
#endif

void LzLeds::begin() {
#if LZ_STATUS_LED_RGB
  pixel_.begin();
  pixel_.setBrightness(80);  // full 255 is eye-searing at close range
  pixel_.show();             // off
#else
  for (uint8_t p : TRAFFIC_PINS)
    if (p != LZ_PIN_NONE) {
      pinMode(p, OUTPUT);
      digitalWrite(p, LOW);
    }
#endif
}

void LzLeds::setState(LzLedState s) {
  if (s == LZLED_FAULT) {
    faultUntil_ = millis() + FAULT_MS;  // overlay; base state untouched
    if (!faultUntil_) faultUntil_ = 1;
    return;
  }
  state_ = s;
}

void LzLeds::startCountdown(uint32_t totalMs) {
  state_ = LZLED_COUNTDOWN;
  cdT0_ = millis();
  cdTotal_ = totalMs;
}

void LzLeds::write(uint32_t c) {
#if LZ_STATUS_LED_RGB
  pixel_.setPixelColor(0, c);
  pixel_.show();
#else
  for (uint8_t i = 0; i < 3; i++)
    if (TRAFFIC_PINS[i] != LZ_PIN_NONE)
      digitalWrite(TRAFFIC_PINS[i], (c >> i) & 1 ? HIGH : LOW);
#endif
}

// forceSolid collapses blinking to its ON phase — used for the single
// deterministic write when the WS2812 freezes for RUN MODE.
uint32_t LzLeds::resolve(uint32_t now, bool forceSolid) const {
  bool fast = forceSolid || ((now / 120) & 1);
  bool slow = forceSolid || ((now / 400) & 1);
  bool fault = faultUntil_ && (int32_t)(now - faultUntil_) < 0;
#if LZ_STATUS_LED_RGB
  if (fault) return fast ? C_RED : 0;
  if (lowBatt_) return fast ? C_RED : 0;
  if (locked_) return C_BLUE;
  switch (state_) {
    case LZLED_READY:
    case LZLED_MANUAL:    return C_GREEN;
    case LZLED_STANDBY:   return C_RED;
    case LZLED_ARMED:
    case LZLED_COUNTDOWN:
    case LZLED_RUNNING:
    case LZLED_ESCAPE:    return fast ? C_GREEN : 0;
    case LZLED_POSTMATCH: return slow ? C_AMBER : 0;
    default:              return 0;
  }
#else
  if (fault) return fast ? T_RED : 0;  // refused to arm etc. — 3 s only
  uint32_t out = 0;
  switch (state_) {
    case LZLED_READY:     out = T_GRN; break;
    case LZLED_ARMED:
    case LZLED_RUNNING:   out = fast ? T_GRN : 0; break;
    case LZLED_ESCAPE:    out = T_RED | (fast ? T_GRN : 0); break;
    case LZLED_MANUAL:    out = T_YEL; break;
    case LZLED_STANDBY:   out = T_RED; break;  // armed: red solid, motors off
    case LZLED_POSTMATCH: out = slow ? T_YEL : 0; break;
    case LZLED_COUNTDOWN: {
      uint32_t el = now - cdT0_;
      uint32_t rem = el >= cdTotal_ ? 0 : cdTotal_ - el;
      uint32_t sec = (rem + 999) / 1000;      // the number on the OLED
      bool pulse = (rem % 1000) >= 500;       // first half of each second
      if (sec >= 4) out = pulse ? T_RED : 0;
      else if (sec >= 2) out = pulse ? T_YEL : 0;
      else out = fast ? (T_RED | T_YEL) : 0;  // last second: get ready
      return out;  // the countdown owns all three lights
    }
    default: break;
  }
  bool calm = state_ == LZLED_READY || state_ == LZLED_POSTMATCH ||
              state_ == LZLED_MANUAL || state_ == LZLED_OFF;
  if (calm && lowBatt_ && slow) out |= T_RED;
  if (calm && locked_ && state_ == LZLED_READY && (now % 1000) < 120) out |= T_YEL;
  return out;
#endif
}

void LzLeds::setFrozen(bool f) {
#if !LZ_STATUS_LED_RGB
  // A GPIO write never masks interrupts, so plain LEDs keep animating
  // through RUN MODE — the freeze only exists for the WS2812 bit-bang.
  (void)f;
#else
  if (f == frozen_) return;
  frozen_ = f;
  if (!frozen_) return;  // unfreezing: next tick() resumes normal updates
  uint32_t c = resolve(0, true);
  if (c == lastColor_) return;
  lastColor_ = c;
  write(c);
#endif
}

void LzLeds::tick(uint32_t now) {
  if (frozen_) return;  // no transitions during RUN MODE (WS2812 only)
  if (faultUntil_ && (int32_t)(now - faultUntil_) >= 0) faultUntil_ = 0;
  uint32_t c = resolve(now, false);
  if (c == lastColor_) return;  // change-driven: skip redundant writes
  lastColor_ = c;
  write(c);
}

// ---------------- Battery / power monitor (INA219) ----------------
void LzBattery::begin() {
  present_ = ina_.begin();
  if (present_) ina_.setCalibration_32V_2A();  // PLACEHOLDER: match shunt/PCB
}

void LzBattery::tick(uint32_t now) {
  if (!present_ || now - lastSample_ < 100) return;  // 10 Hz sampling
  lastSample_ = now;
  float v = ina_.getBusVoltage_V() + ina_.getShuntVoltage_mV() * 0.001f;
  currentMa_ = ina_.getCurrent_mA();
  powerMw_ = ina_.getPower_mW();
  volts_ = (volts_ < 0) ? v : (volts_ * 0.8f + v * 0.2f);  // EMA smoothing
  // hysteresis so the alarm doesn't chatter at the threshold
  if (!low_ && volts_ < warnV_) low_ = true;
  else if (low_ && volts_ > warnV_ + 0.15f) low_ = false;
}

int LzBattery::percent() const {
  if (volts_ < 0) return -1;
  float p = (volts_ - LZ_VBAT_DEFAULT_MIN) /
            (LZ_VBAT_DEFAULT_MAX - LZ_VBAT_DEFAULT_MIN) * 100.0f;
  if (p < 0) p = 0;
  if (p > 100) p = 100;
  return (int)p;
}
