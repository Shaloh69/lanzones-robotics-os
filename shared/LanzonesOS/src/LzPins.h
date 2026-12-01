// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// Shared "OS layer" pin assignments — spec section 1.2. One block per
// supported board; the Arduino core picks the right one automatically.
#pragma once
#include <Arduino.h>

// A pin that is not wired on this board. Drivers skip it.
static const uint8_t LZ_PIN_NONE = 0xFF;

#if defined(ARDUINO_ARCH_ESP32)
// ===========================================================================
// ESP32 DevKit V1 (38-pin, ESP32-WROOM-32) — TALON KiCad schematic U2.
//
// REMOTE-ONLY UI: the IR remote is the input device (TALON talon_remote.cpp
// maps its keys onto the five OS buttons). The board buttons are switched
// off: BUTTON UP (IO19) and BUTTON OK (IO23) are shorted together on this
// board (measured 2026-10-16: both lines switch in the same millisecond on
// every press), so they can't be told apart. To bring them back after the
// short is fixed: UP=19, DOWN=18, SELECT=23, START=0 (BOOT); BACK then
// becomes a double-click of OK (see LzButtons).
// The USB-serial virtual buttons (w/s/a/d/x) still work as a 2nd input.
//
// Strapping pins: IO12/IO15/IO5 stay unused; IO0 and IO2 carry the green
// and yellow status LEDs (see the note at the LED pins below).
// ===========================================================================

// OLED — Wire default pins on ESP32 (U8g2 HW I2C uses these). Also carries
// the optional IMU, INA219, 24LC256 EEPROM and the strategy-switch PCF8574.
static const uint8_t LZ_PIN_OLED_SCL = 22;
static const uint8_t LZ_PIN_OLED_SDA = 21;

// Buttons — INPUT_PULLUP, active low (button to GND)
static const uint8_t LZ_PIN_BTN_UP     = LZ_PIN_NONE;  // was 19 (shorted to OK)
static const uint8_t LZ_PIN_BTN_DOWN   = LZ_PIN_NONE;  // was 18
static const uint8_t LZ_PIN_BTN_SELECT = LZ_PIN_NONE;  // was 23 (shorted to UP)
static const uint8_t LZ_PIN_BTN_BACK   = LZ_PIN_NONE;  // remote LEFT
static const uint8_t LZ_PIN_BTN_START  = LZ_PIN_NONE;  // was 0 (BOOT)
#define LZ_REMOTE_UI 1  // hint bar names remote keys (see LzDisplay)

// Feedback
static const uint8_t LZ_PIN_BUZZER     = LZ_PIN_NONE;  // optional: IO4 is free
// Traffic-light status LEDs (active high, LED + resistor to GND).
// IO0 and IO2 are boot-strapping pins: they work for LEDs here because an
// LED to GND keeps IO2 low (required for flashing) and IO0's on-board
// pull-up still wins at reset — but never add a pull-down to either.
static const uint8_t LZ_PIN_LED_RED    = 13;  // STATUS net
static const uint8_t LZ_PIN_LED_YELLOW = 2;   // also the DevKit's blue LED
static const uint8_t LZ_PIN_LED_GREEN  = 0;   // BOOT pin
#define LZ_STATUS_LED_RGB 0                   // GPIO traffic light

#else
// ===========================================================================
// WeAct Black Pill V3.0 (STM32F411CE).
// Deviation, agreed with the team 2026-07-26: the spec listed a single RGB
// status LED on PC0, but that pin does not exist on the Black Pill's 48-pin
// (UFQFPN48) package — only PC13/14/15 of port C are bonded out, all
// reserved. Moved to PB8 (was previously "green LED" before the RGB
// consolidation below).
//
// Hardware consolidation (spec 1.2): the two discrete status LEDs collapsed
// into one WS2812-style addressable RGB LED (PB8, was PB8/PB9 for green/red
// — PB9 is now free), and the voltage-divider battery sense moved to an
// INA219 power monitor on the shared I2C bus, freeing PB0. Net: PB9 and PB0
// are free for project-specific use (2 pins).
//
// Reserved pins (never route): PA9/PA10 (USART1 debug), PA11/PA12 (USB),
// PA13/PA14 (SWD — also broken out to a debug-fallback header per spec 1),
// PB2 (BOOT1), PC13 (onboard LED), PC14/PC15 (oscillator),
// PA4-PA7 (WeAct SPI1 flash footprint).
// ===========================================================================

// OLED — hardware I2C1, default mapping. Also carries: IMU (TALON), INA219
// power monitor, 24LC256 EEPROM, PCF8574 GPIO expander(s) (TALON) — all
// I2C peripherals share this one bus, no extra pins per device.
static const uint8_t LZ_PIN_OLED_SCL = PB6;
static const uint8_t LZ_PIN_OLED_SDA = PB7;

// Buttons — input w/ internal pull-up (active low)
static const uint8_t LZ_PIN_BTN_UP     = PB12;
static const uint8_t LZ_PIN_BTN_DOWN   = PB13;
static const uint8_t LZ_PIN_BTN_SELECT = PB14;
static const uint8_t LZ_PIN_BTN_BACK   = PB15;
static const uint8_t LZ_PIN_BTN_START  = PA0;  // also the WeAct onboard KEY button

// Feedback
static const uint8_t LZ_PIN_BUZZER  = PA1;  // TIM2_CH2-capable
static const uint8_t LZ_PIN_LED_RGB = PB8;  // single WS2812-style data pin
#define LZ_STATUS_LED_RGB 1
#define LZ_REMOTE_UI 0
#endif
