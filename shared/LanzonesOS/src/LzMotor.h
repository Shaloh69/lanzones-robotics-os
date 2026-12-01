// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// Drive motor abstraction (spec 2.3 / 3.3):
//  - ESC mode: single 50 Hz RC-PWM signal (1000-2000 us) per motor
//  - HBRIDGE mode: PWM + direction pin per motor
//  - DUALPWM mode: one PWM pin per direction (BTS7960 RPWM/LPWM, or any
//    IN1/IN2 bridge). Both low = brake (BTS7960 low-side on).
// PWM carrier frequency is adjustable for HBRIDGE/DUALPWM (ESC is fixed at
// 50 Hz). Optional quadrature encoder feedback for closed-loop speed
// control; falls back to open-loop percentage when encoders are absent.
#pragma once
#include <Arduino.h>

class LzMotor {
 public:
  enum Mode : uint8_t { ESC = 0, HBRIDGE = 1, DUALPWM = 2 };

  // pinA: PWM (ESC/HBRIDGE) or forward PWM (DUALPWM)
  // pinB: DIR (HBRIDGE) or reverse PWM (DUALPWM); unused for ESC
  // Safe to call again to change mode/frequency (re-init at runtime).
  void begin(Mode m, uint8_t pinA, uint8_t pinB, uint32_t pwmFreqHz = 20000);
  // pct: -100..100 (negative = reverse). Clamped internally.
  void setPercent(int16_t pct);
  void stop() { setPercent(0); }
  // Change the PWM carrier while running (H-bridge / dual-PWM only). On the
  // ESP32 both pins of a motor share one LEDC timer, so they change together.
  void setFrequency(uint32_t hz);
  uint32_t frequency() const { return freq_; }
  int16_t current() const { return pct_; }

 private:
  void writeDuty(uint8_t which, uint32_t duty);  // which: 0 = pinA, 1 = pinB
  Mode mode_ = HBRIDGE;
  uint8_t pinA_ = 0, pinB_ = 0;
  uint32_t freq_ = 0;
  uint8_t resBits_ = 12;
  uint32_t dutyMax_ = 4095;
  int16_t pct_ = 0;
  bool begun_ = false;
#if defined(ARDUINO_ARCH_ESP32)
  int8_t ch_[2] = {-1, -1};  // LEDC channels (Arduino-ESP32 2.x API)
#endif
};

// ---- quadrature encoder (interrupt-driven; spec 6.2 race-condition rules:
// count is volatile and read under a brief critical section) ----
class LzEncoder {
 public:
  void begin(uint8_t pinA, uint8_t pinB);  // LZ_PIN_NONE = not fitted
  int32_t read();          // total count (atomic snapshot)
  int32_t takeDelta();     // counts since last call (atomic)
  bool present() const { return sawEdge_; }  // any pulses ever seen?

 private:
  static void isr0();
  static void isr1();
  void handle();
  static LzEncoder *inst_[2];
  static uint8_t nInst_;
  uint8_t pinA_ = 0, pinB_ = 0;
  volatile int32_t count_ = 0;
  volatile bool sawEdge_ = false;
  int32_t lastRead_ = 0;
};
