// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// BLACKBOX flight recorder. Every session (a match, a DRIVE run, a Track
// test) is recorded in RAM — 20 Hz snapshots of everything the robot sees
// and does, plus every event — and saved to flash (LittleFS) right after
// the session ends, so flash writes can never stall a fight. The last
// BB_MAX_LOGS sessions are kept.
//
// Read back: TOOLS > BLACKBOX on the robot (summaries), or over USB with
// TALON/tools/blackbox_pull.py (full CSV per session). Serial keys:
//   $  list sessions      %  dump every session as CSV
// ESP32 only; on the STM32 build everything here is a no-op.
#pragma once
#include <Arduino.h>

enum BbKind : uint8_t { BB_MATCH, BB_DRIVE, BB_TRACK };

// event codes (a/b meaning in brackets)
enum BbEv : uint8_t {
  BB_EV_COUNTDOWN = 1,  // countdown started [a=strategy slot]
  BB_EV_GO,             // match started (motors live)
  BB_EV_PHASE,          // entered phase [a=index, b=type | cause<<8]
  BB_EV_ESCAPE,         // edge escape started [a=1 left 2 right 3 both]
  BB_EV_ESCAPE_END,     // edge escape finished [a=phase resumed]
  BB_EV_GIVEUP,         // give-up retreat started
  BB_EV_GIVEUP_END,     // give-up retreat finished
  BB_EV_BOOST,          // aggression boost [a=phase]
  BB_EV_SLIP,           // traction slip detected
  BB_EV_FLIP,           // flip/tilt auto-stop [b=tilt deg]
  BB_EV_TIMEUP,         // match timer expired
  BB_EV_STOP,           // stopped (abort / exit / remote)
  BB_EV_KEY,            // remote key [a=key code]
  BB_EV_STRATEGY,       // strategy selected [a=slot]
  BB_EV_DRIVE,          // manual drive direction [a=0 stop 1 fwd 2 rev 3 L 4 R]
  BB_EV_BLIND,          // blind test run: enemy sensors ignored this bout
  BB_EV_PUSH,           // push PWM freq [a=1 low/push, 0 normal; b=Hz applied]
  BB_EV_COUNT
};

// phase-change causes (high byte of BB_EV_PHASE b)
enum BbCause : uint8_t {
  BB_C_START, BB_C_TIME, BB_C_OPPONENT, BB_C_EDGE, BB_C_CONTACT, BB_C_LOST,
  BB_C_ESCAPE, BB_C_GIVEUP, BB_C_BOOST
};

void bbInit();                          // mount storage (setup, before OS.begin)
void bbBegin(BbKind kind, uint8_t slot);  // start a session (ends any open one)
void bbEnd(const char *reason);         // finish + queue the flash save
void bbEvent(uint8_t code, uint8_t a = 0, int16_t b = 0);
void bbTick(uint32_t now);              // frames while recording, saves after
bool bbRecording();
void openBlackbox();                    // TOOLS > BLACKBOX screen
void bbSerialKey(char c);               // '$' list, '%' dump
// Why the robot last (re)started; logged to /resets.log and into every
// session's settings block. Returns a warning text for abnormal resets
// (brownout / crash / watchdog), nullptr for a normal power-on.
const char *bbNoteBootReason();
