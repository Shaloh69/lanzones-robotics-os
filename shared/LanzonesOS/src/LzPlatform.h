// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// Tiny MCU abstraction so the OS layer builds for both supported boards:
//  - STM32F411 Black Pill (STM32duino core): IWatchdog
//  - ESP32 DevKit (Arduino-ESP32 2.x or 3.x): task watchdog on loopTask
// Everything else in LanzonesOS is plain Arduino API.
#pragma once
#include <Arduino.h>

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_task_wdt.h>

inline void lzWdtBegin(uint32_t timeoutUs) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = timeoutUs / 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  // IDF 4.4: init() on an already-running TWDT just reconfigures it.
  esp_task_wdt_init(timeoutUs / 1000000UL, true);
#endif
  esp_task_wdt_add(NULL);  // subscribe loopTask — it's the one that can hang
}
inline void lzWdtFeed() { esp_task_wdt_reset(); }

#else  // STM32duino
#include <IWatchdog.h>

inline void lzWdtBegin(uint32_t timeoutUs) { IWatchdog.begin(timeoutUs); }
inline void lzWdtFeed() { IWatchdog.reload(); }
#endif
