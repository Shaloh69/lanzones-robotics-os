// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
#include "LzMotor.h"

#include "LzPins.h"

#if defined(ARDUINO_ARCH_ESP32)
// LEDC channels handed out 2 per motor starting at 2 (channels 0/1 stay free
// for tone()). On the 2.x API, channel pairs share a timer, so a motor's two
// channels always share one frequency.
static int8_t nextLedcCh = 2;
#endif

void LzMotor::begin(Mode m, uint8_t pinA, uint8_t pinB, uint32_t pwmFreqHz) {
  if (begun_) stop();
  mode_ = m;
  pinA_ = pinA;
  pinB_ = pinB;
  uint32_t freq = (mode_ == ESC) ? 50 : pwmFreqHz;
  if (freq < 50) freq = 50;
  freq_ = freq;
#if defined(ARDUINO_ARCH_ESP32)
  // 16-bit for the 50 Hz ESC frame (fine pulse-width steps), 10-bit for
  // motor PWM (valid up to ~78 kHz at 80 MHz APB).
  resBits_ = (mode_ == ESC) ? 16 : 10;
  dutyMax_ = (1UL << resBits_) - 1;
  uint8_t pins[2] = {pinA_, (mode_ == DUALPWM) ? pinB_ : LZ_PIN_NONE};
  for (uint8_t i = 0; i < 2; i++) {
    if (pins[i] == LZ_PIN_NONE) continue;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(pins[i]);  // no-op if not attached; allows re-init
    ledcAttach(pins[i], freq, resBits_);
#else
    if (ch_[i] < 0) ch_[i] = nextLedcCh++;
    ledcSetup((uint8_t)ch_[i], freq, resBits_);
    ledcAttachPin(pins[i], (uint8_t)ch_[i]);
#endif
  }
  if (mode_ == HBRIDGE && pinB_ != LZ_PIN_NONE) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(pinB_);  // was a PWM pin if the previous mode was DUALPWM
#else
    if (ch_[1] >= 0) ledcDetachPin(pinB_);
#endif
    pinMode(pinB_, OUTPUT);
    digitalWrite(pinB_, LOW);
  }
#else
  resBits_ = 12;  // 4096 steps: ~4.9 us granularity at 50 Hz
  dutyMax_ = 4095;
  pinMode(pinA_, OUTPUT);
  analogWriteResolution(resBits_);
  analogWriteFrequency(freq);
  if (mode_ == HBRIDGE) {
    pinMode(pinB_, OUTPUT);
    digitalWrite(pinB_, LOW);
  } else if (mode_ == DUALPWM) {
    pinMode(pinB_, OUTPUT);
  }
#endif
  begun_ = true;
  setPercent(0);
}

void LzMotor::setFrequency(uint32_t hz) {
  if (!begun_ || mode_ == ESC) return;  // an ESC frame is fixed at 50 Hz
  if (hz < 100) hz = 100;               // LEDC divider limit at 10-bit
  if (hz == freq_) return;
  freq_ = hz;
#if defined(ARDUINO_ARCH_ESP32)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcChangeFrequency(pinA_, hz, resBits_);
  if (mode_ == DUALPWM) ledcChangeFrequency(pinB_, hz, resBits_);
#else
  if (ch_[0] >= 0) ledcChangeFrequency((uint8_t)ch_[0], hz, resBits_);
  if (mode_ == DUALPWM && ch_[1] >= 0) ledcChangeFrequency((uint8_t)ch_[1], hz, resBits_);
#endif
#else
  analogWriteFrequency(hz);
#endif
}

void LzMotor::writeDuty(uint8_t which, uint32_t duty) {
  uint8_t pin = which ? pinB_ : pinA_;
  if (pin == LZ_PIN_NONE) return;
#if defined(ARDUINO_ARCH_ESP32)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  if (ch_[which] >= 0) ledcWrite((uint8_t)ch_[which], duty);
#endif
#else
  analogWrite(pin, (int)duty);
#endif
}

void LzMotor::setPercent(int16_t pct) {
  if (!begun_) return;
  if (pct > 100) pct = 100;
  if (pct < -100) pct = -100;
  pct_ = pct;
  uint32_t mag = (uint32_t)(pct >= 0 ? pct : -pct) * dutyMax_ / 100UL;
  switch (mode_) {
    case HBRIDGE:
      digitalWrite(pinB_, pct >= 0 ? HIGH : LOW);
      writeDuty(0, mag);
      break;
    case DUALPWM:  // never drive both sides at once (shoot-through safe)
      writeDuty(pct > 0 ? 1 : 0, 0);
      writeDuty(pct > 0 ? 0 : 1, pct == 0 ? 0 : mag);
      break;
    default: {
      // ESC: 1500 us neutral, 1000/2000 us full reverse/forward, 20 ms frame.
      uint32_t us = (uint32_t)(1500 + (int32_t)pct * 5);
      writeDuty(0, us * (dutyMax_ + 1) / 20000UL);
      break;
    }
  }
}

// ---------------- encoder ----------------
LzEncoder *LzEncoder::inst_[2] = {nullptr, nullptr};
uint8_t LzEncoder::nInst_ = 0;

void LzEncoder::isr0() { if (inst_[0]) inst_[0]->handle(); }
void LzEncoder::isr1() { if (inst_[1]) inst_[1]->handle(); }

void LzEncoder::handle() {
  // simple x2 decode: direction from B at A's edge
  bool a = digitalRead(pinA_), b = digitalRead(pinB_);
  count_ += (a == b) ? 1 : -1;
  sawEdge_ = true;
}

void LzEncoder::begin(uint8_t pinA, uint8_t pinB) {
  if (pinA == LZ_PIN_NONE || pinB == LZ_PIN_NONE) return;  // not fitted
  pinA_ = pinA;
  pinB_ = pinB;
  pinMode(pinA_, INPUT_PULLUP);
  pinMode(pinB_, INPUT_PULLUP);
  if (nInst_ < 2) {
    inst_[nInst_] = this;
    attachInterrupt(digitalPinToInterrupt(pinA_),
                    nInst_ == 0 ? isr0 : isr1, CHANGE);
    nInst_++;
  }
}

int32_t LzEncoder::read() {
  noInterrupts();  // brief critical section (spec 6.2)
  int32_t c = count_;
  interrupts();
  return c;
}

int32_t LzEncoder::takeDelta() {
  int32_t c = read();
  int32_t d = c - lastRead_;
  lastRead_ = c;
  return d;
}
