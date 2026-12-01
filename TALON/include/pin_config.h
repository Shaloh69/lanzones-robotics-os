// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON project-specific pins — one block per supported board. The shared
// OS-layer pins (OLED, buttons, status LED, buzzer) live in LzPins.h.
#pragma once
#include <Arduino.h>
#include <LzPins.h>

#if defined(ARDUINO_ARCH_ESP32)
// ===========================================================================
// ESP32 DevKit V1 board (KiCad schematic U2, DEVKIT_V1_ESP32-WROOM-32).
// Opponent sensors are ANALOG (5x ADC1 — still readable with WiFi on), edge
// sensors are DIGITAL on direct GPIO, motors are 2x BTS7960 (one per side,
// each driving that side's 2 motors in parallel) in Dual-PWM mode.
// ===========================================================================
#define TALON_SENSORS_ANALOG 1
#define TALON_DEFAULT_MOTOR_MODE 2    // Dual-PWM (BTS7960 RPWM/LPWM)
// Enemy sensors fitted (same parts as the MEGASUMO build), by array slot:
//   Side-L / Side-R  Cytron Maker Object, digital, output LOW = object
//   Left / Right     Sharp GP2Y0A41SK (4-30 cm), angled
//   Center           Sharp GP2Y0A02YK (20-150 cm)
// Values are SensorModel: 3 = Digital Act-LO, 2 = GP2Y0A41, 1 = GP2Y0A02.
#define TALON_DEFAULT_SENSOR_MODELS {3, 2, 1, 2, 3}
#define TALON_DEFAULT_DETECT_MM 400  // 40 cm: blackbox showed 60 cm reacting to bench clutter
// Edge sensors are fitted (QTR-1A x2): both sides default to Normal.
// (2 = OFF if one is ever removed — SETTINGS > Sensors does it per side.)
#define TALON_DEFAULT_EDGE_MODE 0
#define TALON_CAL_REF_MM 200          // Distance Zero target (in every model's range)

// Motors: A = forward PWM (BTS7960 RPWM), B = reverse PWM (BTS7960 LPWM).
// R_EN/L_EN on both BTS7960s must be tied high (not on the schematic).
// NOTE IO14 outputs a short PWM burst during ESP32 boot — expect a brief
// right-side twitch at power-on unless BTS7960 #2's enables are held low.
static const uint8_t PIN_MOTOR_L_A = 25;  // 1PWMA
static const uint8_t PIN_MOTOR_L_B = 26;  // 1PWMB
static const uint8_t PIN_MOTOR_R_A = 27;  // 2PWMA
static const uint8_t PIN_MOTOR_R_B = 14;  // 2PWMB

// Opponent sensors, array order 0=Side-L 1=Left 2=Center 3=Right 4=Side-R
// (names match the schematic's ADC_SL/L/C/R/SR labels). Read off the
// schematic image — VERIFY in SENSOR HEALTH by waving a hand at each one, and swap
// entries here if a reading shows up under the wrong name.
// IO35 goes to the J10 single-pin header and is unused.
static const uint8_t PIN_OPP[5] = {
    39,  // ADC_SL  (SENSOR_VN) -> Side-L
    32,  // ADC_L               -> Left
    33,  // ADC_C               -> Center
    34,  // ADC_R               -> Right
    36,  // ADC_SR  (SENSOR_VP) -> Side-R
};

// Digital edge sensors — ESP32 pins are NOT 5 V tolerant; a 5 V module
// output needs a divider. Polarity is a CALIBRATE setting.
// Edge sensors are Pololu QTR-1A (CAD v3: set into the scoop underside) —
// ANALOG, LOW over white (~0.05 V) and ~1 V over black — read here on
// digital-only pins, so polarity is Active-Low. The "left reads as right"
// symptom (2026-10-23) was this polarity, not swapped wires: with it
// backwards the sensor over white reads dark and the other reads white.
// HARDWARE NOTE: ~1 V on black sits in the ESP32's undefined input band
// (0.8-2.5 V); the internal pull-up lifts it, but for a solid signal move
// them to ADC1 pins or add a comparator. Edge confirm filters the rest.
static const uint8_t PIN_EDGE_L = 17;  // EDGE_L
static const uint8_t PIN_EDGE_R = 16;  // EDGE_R
#define TALON_DEFAULT_EDGE_POLARITY 1  // Active-Low (QTR-1A)
#define TALON_DEFAULT_EDGE_CONFIRM_MS 5

// Where each enemy sensor looks, degrees, + = left (CAD v3 sumo_common.scad):
// Maker Objects at the sides turned 20 deg toward the front (face ~70 deg),
// GP2Y0A41s splayed OUT 15 deg, GP2Y0A02 straight ahead. Steering aims by
// these real angles.
#define TALON_SENSOR_BEARINGS {70, 15, 0, -15, -70}

// IR remote receiver (HX1838-class, NEC) — the same remote + receiver as
// the MEGASUMO build (SumoBot/src/config.h: PIN_IR_RECV 4). Not on the
// schematic image, so both candidate pins are probed at boot:
//  - PIN_IR       IO4 — MEGASUMO's wiring. Used if a receiver is there (its
//                 output idles HIGH, beating the internal pull-down).
//  - PIN_IR_ALT   IO35 — the J10 single-pin header (input-only, no internal
//                 pulls; HX1838 modules carry their own pull-up).
#define TALON_HAS_IR 1
static const uint8_t PIN_IR = 4;
static const uint8_t PIN_IR_ALT = 35;

// Not fitted on this board (features stay in the menus, read as absent).
static const uint8_t PIN_BUMP = LZ_PIN_NONE;
static const uint8_t PIN_ENC_L_A = LZ_PIN_NONE;
static const uint8_t PIN_ENC_L_B = LZ_PIN_NONE;
static const uint8_t PIN_ENC_R_A = LZ_PIN_NONE;
static const uint8_t PIN_ENC_R_B = LZ_PIN_NONE;

#else
// ======================= !! PLACEHOLDERS — NOT FINAL !! ====================
// STM32F411 Black Pill. Updated per spec 1.2 (2026-07-26): the pin crunch is
// solved with an I2C GPIO expander (PCF8574-class) on the shared I2C1 bus —
// it carries the 5 ToF XSHUT lines (P0-P4), the 2 DIGITAL edge sensor
// outputs (P5/P6), and the front bumper contact microswitch (P7) — exactly
// 8 bits, one full PCF8574. Only the motor + optional encoder pins remain
// direct GPIO. UPDATE pins/address below once the PCB is final.
// ===========================================================================
#define TALON_SENSORS_ANALOG 0
#define TALON_HAS_IR 0                // no IR receiver on the Black Pill PCB
#define TALON_DEFAULT_MOTOR_MODE 1    // H-bridge PWM+DIR
#define TALON_DEFAULT_SENSOR_MODELS {0, 0, 0, 0, 0}  // unused by ToF
#define TALON_DEFAULT_DETECT_MM 800
#define TALON_DEFAULT_EDGE_MODE 0  // Normal
#define TALON_DEFAULT_EDGE_POLARITY 0  // Active-High
#define TALON_DEFAULT_EDGE_CONFIRM_MS 0
#define TALON_SENSOR_BEARINGS {60, 30, 0, -30, -60}  // Wide/Angled ToF layout
#define TALON_CAL_REF_MM 100          // ToF Zero target

// Motor driver (spec 2.3: ESC single-PWM, H-bridge PWM+DIR, or Dual-PWM)
// A = PWM (ESC/H-bridge) or forward PWM; B = DIR or reverse PWM.
static const uint8_t PIN_MOTOR_L_A = PA8;   // PLACEHOLDER — TIM1_CH1
static const uint8_t PIN_MOTOR_L_B = PB4;   // PLACEHOLDER (H-bridge DIR)
static const uint8_t PIN_MOTOR_R_A = PA15;  // PLACEHOLDER — TIM2_CH1
static const uint8_t PIN_MOTOR_R_B = PB5;   // PLACEHOLDER (H-bridge DIR)

// I2C GPIO expander #1 (spec 1.2): XSHUT x5 on P0-P4, edge digital on
// P5/P6, bump/contact microswitch on P7 — a full 8 bits, no room left on
// this chip for anything else.
#define TALON_EXPANDER_ADDR 0x20  // PLACEHOLDER — PCF8574 A2A1A0 = 000
// PCF8574 /INT output -> dedicated GPIO (spec 1.2, REQUIRED): edge changes
// wake an EXTI handler instead of 5 ms polling.
static const uint8_t PIN_EXPANDER_INT = PB1;  // PLACEHOLDER — EXTI1

// Optional quadrature encoders (spec 2.3) — interrupt-capable pins
static const uint8_t PIN_ENC_L_A = PB3;   // PLACEHOLDER
static const uint8_t PIN_ENC_L_B = PB10;  // PLACEHOLDER
static const uint8_t PIN_ENC_R_A = PA2;   // PLACEHOLDER
static const uint8_t PIN_ENC_R_B = PA3;   // PLACEHOLDER

// ---------------------------------------------------------------------------
// Zero-cost PCB additions (spec 1) — no firmware code needed, physical
// header pins only:
//  - SWD debug-fallback header: break out PA13 (SWDIO) / PA14 (SWCLK) to a
//    small header. These are already reserved regardless of this project
//    (see LzPins.h), so this costs nothing but 2 broken-out header pins —
//    a recovery path via STM32CubeProgrammer's debug mode if a board ever
//    gets stuck in a state DFU can't recover from.
//  - Expansion header: break out any pin left over after the assignments
//    above to a small header, even unpopulated, to avoid a PCB re-spin if
//    a future addition is needed. Exact pin depends on final layout.
// ---------------------------------------------------------------------------
#endif

// ---- Shared by both boards (I2C, no pin cost) ----
// I2C GPIO expander #2: physical strategy-select switch (DIP or rotary) on
// P0-P2 as a 3-bit position (0-7), mapped to a saved strategy slot
// (TALON_MAX_STRATEGIES=6 fits in 3 bits). Polled slowly and only sampled
// while RS_IDLE/RS_POSTMATCH — never mid-match. Absent = feature inert.
#define TALON_EXPANDER2_ADDR 0x21  // PLACEHOLDER — PCF8574 A2A1A0 = 001

// IMU (MPU6050-class accelerometer) shares the I2C bus — no pin cost.
// Absent = flip auto-stop / impact / traction simply stay inactive.
static const uint8_t IMU_I2C_ADDR = 0x68;
