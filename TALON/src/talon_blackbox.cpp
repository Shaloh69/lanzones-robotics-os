// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// BLACKBOX flight recorder — see talon_blackbox.h for the overview.
//
// File layout (/bb/NNNNN.bin):
//   BbSummary (fixed)  — quick listing without reading the whole file
//   text block         — every setting + the strategy that ran, key=value
//   record stream      — BbFrame (20 Hz) and BbEvent records, in time order
// The record stream lives in RAM while recording (a set of 16 KB chunks,
// allocated once at boot) and is written to LittleFS in 4 KB steps after
// the session, so the control loop never waits on flash during a fight.
#include "talon_blackbox.h"

#include <LzOS.h>
#include <LzPlatform.h>
#include <LzUi.h>

#include "talon_hw.h"
#include "talon_model.h"

#if defined(ARDUINO_ARCH_ESP32)
#include <LittleFS.h>
#include <esp_system.h>

static const char *bootReason = "?";

static const uint8_t BB_MAX_LOGS = 10;
static const uint32_t BB_FRAME_MS = 50;  // 20 Hz snapshots
static const size_t CHUNK = 16384;
static const uint8_t MAX_CHUNKS = 12;    // up to 192 KB per session
static const char *const BB_DIR = "/bb";
static const uint32_t BB_MAGIC = 0x31424254UL;  // "TBB1"

struct __attribute__((packed)) BbFrame {
  uint8_t tag;        // 0xF0
  uint32_t t;         // ms since session start
  uint8_t rs, phase, act;
  int16_t mm[5];      // enemy sensors, mm (-1 none)
  uint16_t raw[5];    // enemy sensors raw (mV analog / mm ToF)
  int8_t cmdL, cmdR;  // what the strategy asked for (PID: base speed)
  int8_t outL, outR;  // what the motors actually got (trim/ramp/min/invert)
  int8_t dirIdx;      // PID steering target sensor (2 = center)
  uint8_t f1;         // edgeRawL edgeRawR edgeL edgeR bump boost slip pid
  uint8_t f2;         // escaping givingUp flipped impact imuPresent
  int8_t tilt;
  uint8_t battDv;     // battery volts x10, 0 = no monitor
  uint16_t remS;      // match seconds left
  int16_t enemyMm;    // nearest enemy within detect range, -1 none
};
struct __attribute__((packed)) BbEventRec {
  uint8_t tag;  // 0xE0
  uint32_t t;
  uint8_t code, a;
  int16_t b;
};
struct BbSummary {
  uint32_t magic;
  uint16_t ver;
  uint8_t kind, slot, truncated, pad;
  char name[LZ_NAME_LEN];
  char reason[20];
  uint32_t seq, durMs, textLen, dataLen;
  uint16_t frames, events, escapes, giveups, boosts, slips, phases, keys;
};

static const char *const KIND_NAMES[3] = {"MATCH", "DRIVE", "TRACK"};
static const char *const EV_NAMES[BB_EV_COUNT] = {
    "?", "COUNTDOWN", "GO", "PHASE", "EDGE_ESCAPE", "ESCAPE_END", "GIVEUP",
    "GIVEUP_END", "BOOST", "SLIP", "FLIP_STOP", "TIME_UP", "STOP", "KEY",
    "STRATEGY", "DRIVE", "BLIND_TEST(enemy sensors ignored)",
    "PUSH_PWM"};
static const char *const CAUSE_NAMES[] = {"start", "time", "opponent seen",
                                          "edge", "contact", "opponent lost",
                                          "after escape", "after give-up",
                                          "boost"};
static const char *const KEY_NAMES[] = {"?", "0", "1", "2", "3", "4", "5", "6",
                                        "7", "8", "9", "OK", "UP", "DOWN",
                                        "LEFT", "RIGHT", "*", "#"};
static const char *const DRIVE_NAMES[] = {"stop", "forward", "reverse",
                                          "spin left", "spin right"};

static bool fsOk = false;
static uint8_t *chunks[MAX_CHUNKS] = {};
static size_t chunkUsed[MAX_CHUNKS] = {};
static uint8_t nChunks = 0, curChunk = 0;

// current session
static bool recording = false;
static BbSummary sum;
static TalonTuning tunSnap;
static Strategy stratSnap;
static uint32_t t0 = 0, lastFrame = 0;
static uint32_t nextSeq = 1;

// save state machine
enum SaveSt : uint8_t { SV_IDLE, SV_DATA };
static SaveSt saveSt = SV_IDLE;
static File saveFile;
static uint8_t saveChunk = 0;
static size_t saveOff = 0;

// ---------------- RAM ring of chunks ----------------
static bool append(const void *rec, size_t len) {
  while (curChunk < nChunks) {
    if (chunkUsed[curChunk] + len <= CHUNK) {
      memcpy(chunks[curChunk] + chunkUsed[curChunk], rec, len);
      chunkUsed[curChunk] += len;
      sum.dataLen += (uint32_t)len;
      return true;
    }
    curChunk++;  // record never straddles chunks; the gap isn't saved
  }
  sum.truncated = 1;  // buffer full: keep what we have (the start)
  return false;
}

// ---------------- settings snapshot as text ----------------
static void configText(String &o) {
  char b[200];
  const TalonTuning &t = tunSnap;
  const Strategy &s = stratSnap;
#define KV(fmt, ...) do { snprintf(b, sizeof(b), fmt "\n", __VA_ARGS__); o += b; } while (0)
  KV("firmware=%s last_boot_reset=%s", LZ_FW_VERSION, bootReason);
  KV("session=%lu kind=%s", (unsigned long)sum.seq, KIND_NAMES[sum.kind]);
  KV("strategy_slot=%d strategy=%s", sum.slot + 1, s.name);
  KV("strategy_phases=%d loop_to=P%d give_up=%d.%ds give_up_retreat=%s",
     s.phaseCount, s.loopTo + 1, s.giveUpDs / 10, s.giveUpDs % 10,
     RETREAT_NAMES[s.giveUpRetreat % 3]);
  KV("edge_escape=%s resume=%s match=%ds boost_last=%ds boost_phase=P%d",
     RETREAT_NAMES[s.escapeManeuver % 3], RESUME_NAMES[s.escapeResume % 3],
     s.matchDurS, s.boostThreshS, s.boostPhase + 1);
  for (uint8_t i = 0; i < s.phaseCount && i < TALON_MAX_PHASES; i++) {
    const Phase &p = s.phases[i];
    KV("P%d=%s trigger=%s dur=%d.%ds ramp=%dms radius=%d crawl=%d%% angle=%d%s "
       "ignore=%dms/0x%02X",
       i + 1, PHASE_TYPE_NAMES[p.type % PH_TYPE_COUNT],
       PHASE_TRIG_NAMES[p.trigger % TR_COUNT], p.durDs / 10, p.durDs % 10,
       p.rampMs, p.searchRadius, p.crawlPct, p.angleDeg, p.angleCW ? "CW" : "CCW",
       p.ignoreMs, p.ignoreMask);
  }
  KV("max_fwd=%d%% max_rev=%d%% search=%d%% turn=%d%% accel=%d%%/s", t.maxFwdPct,
     t.maxRevPct, t.searchPct, t.turnPct, t.accelPctS);
  KV("motor_mode=%d pwm=%dHz min_duty=%d%% trim=%d%% invert_L=%d invert_R=%d",
     t.motorMode, t.pwmFreqHz, t.minDutyPct, t.trimPct, t.invertL, t.invertR);
  KV("push_pwm=%dHz (normal %dHz) push_range=%dmm", t.pushFreqHz, t.pwmFreqHz,
     t.pushDistMm);
  KV("pid_kp=%.2f ki=%.2f kd=%.2f steer_max=%d%%", (double)t.kp, (double)t.ki,
     (double)t.kd, t.steerMaxPct);
  KV("turn90=%dms backup=%dms escape_rev=%d%% escape_angle=%d-%ddeg retreat_turn=%dms countdown=%ds",
     t.turn90Ms, t.backupMs, t.escRevPct, t.escAngleMin, t.escAngleMax, t.escTurnMs,
     t.countdownS);
  KV("detect=%dmm confirm=%dms sensors_on=0x%02X filter=%d offset=%dmm", t.detectMm,
     t.detectConfirmMs, t.sensorEnable, t.sensorFilter, t.tofZeroOffsetMm);
  KV("baseline_mV SL=%d L=%d C=%d R=%d SR=%d margin=%dmV", t.baseMv[0], t.baseMv[1],
     t.baseMv[2], t.baseMv[3], t.baseMv[4], t.baseMarginMv);
  KV("models SL=%s L=%s C=%s R=%s SR=%s", SENSOR_MODEL_NAMES[t.sensorModel[0] % SM_COUNT],
     SENSOR_MODEL_NAMES[t.sensorModel[1] % SM_COUNT],
     SENSOR_MODEL_NAMES[t.sensorModel[2] % SM_COUNT],
     SENSOR_MODEL_NAMES[t.sensorModel[3] % SM_COUNT],
     SENSOR_MODEL_NAMES[t.sensorModel[4] % SM_COUNT]);
  KV("edge_polarity=%d edge_L=%s edge_R=%s edge_confirm=%dms arm_edge_check=%d",
     t.edgePolarity, EDGE_MODE_NAMES[t.edgeModeL % 3], EDGE_MODE_NAMES[t.edgeModeR % 3],
     t.edgeConfirmMs, t.armEdgeCheck);
  KV("traction=%d slip_sense=%d slip_resp=%d flip_stop=%d tilt_limit=%d",
     t.tractionEnable, t.slipSense, t.slipResponse, t.autoStopFlip, t.tiltLimitDeg);
  KV("manual=%d%% manual_turn=%d%% manual_edge_stop=%d", t.manualPct,
     t.manualTurnPct, t.manualEdgeStop);
#undef KV
}

// ---------------- session control ----------------
static void finishSaveBlocking();

void bbInit() {
  fsOk = LittleFS.begin(true);  // formats on first use (fast on LittleFS)
  if (fsOk) {
    if (!LittleFS.exists(BB_DIR)) LittleFS.mkdir(BB_DIR);
    File d = LittleFS.open(BB_DIR);
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
      uint32_t n = (uint32_t)strtoul(f.name(), nullptr, 10);
      if (n >= nextSeq) nextSeq = n + 1;
    }
  }
  // grab RAM up front (one big block often isn't available on the ESP32)
  while (nChunks < MAX_CHUNKS && ESP.getFreeHeap() > CHUNK + 60000) {
    chunks[nChunks] = (uint8_t *)malloc(CHUNK);
    if (!chunks[nChunks]) break;
    nChunks++;
  }
}

bool bbRecording() { return recording; }

void bbBegin(BbKind kind, uint8_t slot) {
  if (recording) bbEnd("RESTART");
  if (saveSt != SV_IDLE) finishSaveBlocking();  // RAM is about to be reused
  if (!nChunks) return;
  memset(&sum, 0, sizeof(sum));
  sum.magic = BB_MAGIC;
  sum.ver = 1;
  sum.kind = kind;
  sum.slot = slot;
  sum.seq = nextSeq++;
  tunSnap = G.cur;
  stratSnap = G.strategies[slot < TALON_MAX_STRATEGIES ? slot : 0];
  snprintf(sum.name, sizeof(sum.name), "%s",
           kind == BB_MATCH ? stratSnap.name : KIND_NAMES[kind]);
  for (uint8_t i = 0; i < nChunks; i++) chunkUsed[i] = 0;
  curChunk = 0;
  t0 = millis();
  lastFrame = 0;
  recording = true;
  Serial.printf("[BB] session %lu %s started\n", (unsigned long)sum.seq, KIND_NAMES[kind]);
}

void bbEvent(uint8_t code, uint8_t a, int16_t b) {
  if (!recording) return;
  BbEventRec e{0xE0, millis() - t0, code, a, b};
  if (!append(&e, sizeof(e))) return;
  sum.events++;
  switch (code) {
    case BB_EV_ESCAPE: sum.escapes++; break;
    case BB_EV_GIVEUP: sum.giveups++; break;
    case BB_EV_BOOST: sum.boosts++; break;
    case BB_EV_SLIP: sum.slips++; break;
    case BB_EV_PHASE: sum.phases++; break;
    case BB_EV_KEY: sum.keys++; break;
    default: break;
  }
}

void bbEnd(const char *reason) {
  if (!recording) return;
  bbEvent(BB_EV_STOP);
  recording = false;
  sum.durMs = millis() - t0;
  snprintf(sum.reason, sizeof(sum.reason), "%s", reason ? reason : "");
  Serial.printf("[BB] session %lu ended after %lu ms: %s (%u frames)\n",
                (unsigned long)sum.seq, (unsigned long)sum.durMs, sum.reason, sum.frames);
  if (!fsOk) return;
  // open the file now; data follows over the next loop ticks
  char path[24];
  snprintf(path, sizeof(path), "%s/%05lu.bin", BB_DIR, (unsigned long)sum.seq);
  saveFile = LittleFS.open(path, FILE_WRITE);
  if (!saveFile) return;
  String text;
  configText(text);
  sum.textLen = text.length();
  saveFile.write((const uint8_t *)&sum, sizeof(sum));
  saveFile.write((const uint8_t *)text.c_str(), text.length());
  saveChunk = 0;
  saveOff = 0;
  saveSt = SV_DATA;
}

// keep only the newest BB_MAX_LOGS sessions
static void rotate() {
  for (;;) {
    File d = LittleFS.open(BB_DIR);
    uint32_t oldest = 0xFFFFFFFF, count = 0;
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
      count++;
      uint32_t n = (uint32_t)strtoul(f.name(), nullptr, 10);
      if (n < oldest) oldest = n;
    }
    if (count <= BB_MAX_LOGS) return;
    char path[24];
    snprintf(path, sizeof(path), "%s/%05lu.bin", BB_DIR, (unsigned long)oldest);
    LittleFS.remove(path);
  }
}

// one bounded step of the background save; true when finished
static bool saveStep() {
  if (saveSt != SV_DATA) return true;
  while (saveChunk < nChunks && saveOff >= chunkUsed[saveChunk]) {
    saveChunk++;
    saveOff = 0;
  }
  if (saveChunk >= nChunks) {
    saveFile.close();
    saveSt = SV_IDLE;
    rotate();
    return true;
  }
  size_t n = chunkUsed[saveChunk] - saveOff;
  if (n > 4096) n = 4096;
  saveFile.write(chunks[saveChunk] + saveOff, n);
  saveOff += n;
  return false;
}

static void finishSaveBlocking() {
  while (!saveStep()) lzWdtFeed();
}

// ---------------- 20 Hz snapshots ----------------
static int8_t clamp8(int v) { return (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v); }

void bbTick(uint32_t now) {
  if (!recording) {
    if (saveSt != SV_IDLE && !OS.runActive()) saveStep();  // never mid-match
    return;
  }
  if (lastFrame && now - lastFrame < BB_FRAME_MS) return;
  lastFrame = now;
  TalonSnap sn;
  talonSnapshot(sn);
  BbFrame f;
  f.tag = 0xF0;
  f.t = now - t0;
  f.rs = sn.rs;
  f.phase = sn.phase;
  f.act = sn.act;
  for (uint8_t i = 0; i < 5; i++) {
    f.mm[i] = opp[i].ok ? opp[i].mm : (opp[i].present ? -1 : -2);
    f.raw[i] = opp[i].raw;
  }
  f.cmdL = clamp8(sn.cmdL);
  f.cmdR = clamp8(sn.cmdR);
  f.outL = clamp8(motorL.current());
  f.outR = clamp8(motorR.current());
  f.dirIdx = sn.dirIdx;
  f.f1 = (uint8_t)((edgeTripL << 0) | (edgeTripR << 1) | (edgeL << 2) | (edgeR << 3) |
                   (bumpContact << 4) | (sn.boosted << 5) | (sn.slip << 6) |
                   (sn.steer << 7));
  f.f2 = (uint8_t)((sn.escaping << 0) | (sn.givingUp << 1) | (imu.flipped << 2) |
                   (imu.impact << 3) | (imu.present << 4) | (sn.push << 5));
  f.tilt = clamp8((int)imu.tiltDeg);
  float v = Battery.present() ? Battery.voltage() : 0;
  f.battDv = (uint8_t)(v > 0 ? (v * 10 > 255 ? 255 : v * 10) : 0);
  f.remS = (uint16_t)(sn.remMs / 1000);
  f.enemyMm = (int16_t)opponentDistMm();
  if (append(&f, sizeof(f))) sum.frames++;
}

// ---------------- reading logs back ----------------
static uint8_t listSeqs(uint32_t *out, uint8_t max) {  // newest first
  uint8_t n = 0;
  if (!fsOk) return 0;
  File d = LittleFS.open(BB_DIR);
  for (File f = d.openNextFile(); f && n < max; f = d.openNextFile())
    out[n++] = (uint32_t)strtoul(f.name(), nullptr, 10);
  for (uint8_t i = 1; i < n; i++)  // insertion sort, descending
    for (uint8_t j = i; j > 0 && out[j] > out[j - 1]; j--) {
      uint32_t t = out[j];
      out[j] = out[j - 1];
      out[j - 1] = t;
    }
  return n;
}

static bool readSummary(uint32_t seq, BbSummary &s) {
  char path[24];
  snprintf(path, sizeof(path), "%s/%05lu.bin", BB_DIR, (unsigned long)seq);
  File f = LittleFS.open(path, FILE_READ);
  if (!f) return false;
  bool ok = f.read((uint8_t *)&s, sizeof(s)) == sizeof(s) && s.magic == BB_MAGIC;
  f.close();
  return ok;
}

static const char *actName(uint8_t a) {
  switch (a) {
    case 100: return "EDGE-ESCAPE";
    case 101: return "GIVE-UP";
    case 102: return "COUNTDOWN";
    case 103: return "IDLE";
    case 104: return "POST-MATCH";
    case 105: return "MANUAL";
    default: return a < PH_TYPE_COUNT ? PHASE_TYPE_NAMES[a] : "?";
  }
}
static const char *const RS_NAMES[4] = {"IDLE", "COUNTDOWN", "RUNNING", "POSTMATCH"};

static void printSummary(const BbSummary &s) {
  Serial.printf("summary: session=%lu kind=%s name=%s duration=%lu.%lus result=%s "
                "frames=%u events=%u phase_changes=%u edge_escapes=%u giveups=%u "
                "boosts=%u slips=%u remote_keys=%u%s\n",
                (unsigned long)s.seq, KIND_NAMES[s.kind % 3], s.name,
                (unsigned long)(s.durMs / 1000), (unsigned long)(s.durMs % 1000 / 100),
                s.reason, s.frames, s.events, s.phases, s.escapes, s.giveups,
                s.boosts, s.slips, s.keys, s.truncated ? " TRUNCATED" : "");
}

static void eventDetail(const BbEventRec &e, char *o, size_t n) {
  switch (e.code) {
    case BB_EV_COUNTDOWN: snprintf(o, n, "strategy slot %d", e.a + 1); break;
    case BB_EV_PHASE:
      snprintf(o, n, "P%d %s (because: %s)", e.a + 1,
               PHASE_TYPE_NAMES[(e.b & 0xFF) % PH_TYPE_COUNT],
               CAUSE_NAMES[((e.b >> 8) & 0xFF) % 9]);
      break;
    case BB_EV_ESCAPE:
      snprintf(o, n, "edge %s - then turn %d deg %s",
               e.a == 3 ? "BOTH" : e.a == 1 ? "LEFT" : "RIGHT", abs(e.b),
               e.b >= 0 ? "right" : "left");
      break;
    case BB_EV_GIVEUP:
      snprintf(o, n, "then turn %d deg %s", abs(e.b), e.b >= 0 ? "right" : "left");
      break;
    case BB_EV_ESCAPE_END: snprintf(o, n, "resume P%d", e.a + 1); break;
    case BB_EV_BOOST: snprintf(o, n, "jump to P%d", e.a + 1); break;
    case BB_EV_PUSH:
      snprintf(o, n, "%s PWM %d Hz", e.a ? "push: low" : "normal", e.b);
      break;
    case BB_EV_FLIP: snprintf(o, n, "tilt %d deg", e.b); break;
    case BB_EV_KEY: snprintf(o, n, "remote %s", KEY_NAMES[e.a % 18]); break;
    case BB_EV_STRATEGY: snprintf(o, n, "slot %d", e.a + 1); break;
    case BB_EV_DRIVE: snprintf(o, n, "%s", DRIVE_NAMES[e.a % 5]); break;
    default: o[0] = 0; break;
  }
}

static void dumpOne(uint32_t seq) {
  char path[24];
  snprintf(path, sizeof(path), "%s/%05lu.bin", BB_DIR, (unsigned long)seq);
  File f = LittleFS.open(path, FILE_READ);
  BbSummary s;
  if (!f || f.read((uint8_t *)&s, sizeof(s)) != sizeof(s) || s.magic != BB_MAGIC) return;
  Serial.printf("===BB_BEGIN %05lu %s %s===\n", (unsigned long)seq,
                KIND_NAMES[s.kind % 3], s.name);
  printSummary(s);
  Serial.println("---config---");
  for (uint32_t i = 0; i < s.textLen; i++) Serial.write((uint8_t)f.read());
  Serial.println("---csv---");
  Serial.println(
      "type,t_ms,state,phase,action,SL_mm,L_mm,C_mm,R_mm,SR_mm,SL_raw,L_raw,"
      "C_raw,R_raw,SR_raw,enemy_mm,steer_sensor,cmd_L,cmd_R,out_L,out_R,"
      "edge_raw_L,edge_raw_R,edge_L,edge_R,bump,boost,slip,pid,escaping,"
      "giving_up,flipped,impact,push_pwm,tilt,batt_V,match_left_s,event,detail");
  uint32_t left = s.dataLen;
  char line[220], det[64];
  while (left) {
    lzWdtFeed();
    int tag = f.peek();
    if (tag == 0xF0 && left >= sizeof(BbFrame)) {
      BbFrame r;
      f.read((uint8_t *)&r, sizeof(r));
      left -= sizeof(r);
      snprintf(line, sizeof(line),
               "F,%lu,%s,P%d,%s,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,"
               "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d.%d,%u,,",
               (unsigned long)r.t, RS_NAMES[r.rs % 4], r.phase + 1, actName(r.act),
               r.mm[0], r.mm[1], r.mm[2], r.mm[3], r.mm[4], r.raw[0], r.raw[1],
               r.raw[2], r.raw[3], r.raw[4], r.enemyMm, r.dirIdx, r.cmdL, r.cmdR,
               r.outL, r.outR, r.f1 & 1, (r.f1 >> 1) & 1, (r.f1 >> 2) & 1,
               (r.f1 >> 3) & 1, (r.f1 >> 4) & 1, (r.f1 >> 5) & 1, (r.f1 >> 6) & 1,
               (r.f1 >> 7) & 1, r.f2 & 1, (r.f2 >> 1) & 1, (r.f2 >> 2) & 1,
               (r.f2 >> 3) & 1, (r.f2 >> 5) & 1, r.tilt, r.battDv / 10, r.battDv % 10, r.remS);
      Serial.println(line);
    } else if (tag == 0xE0 && left >= sizeof(BbEventRec)) {
      BbEventRec e;
      f.read((uint8_t *)&e, sizeof(e));
      left -= sizeof(e);
      eventDetail(e, det, sizeof(det));
      snprintf(line, sizeof(line), "E,%lu,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,%s,%s",
               (unsigned long)e.t, EV_NAMES[e.code % BB_EV_COUNT], det);
      Serial.println(line);
    } else {
      break;  // corrupt / unknown: stop this file
    }
  }
  f.close();
  Serial.printf("===BB_END %05lu===\n", (unsigned long)seq);
}

void bbSerialKey(char c) {
  if (c != '$' && c != '%' && c != '&') return;
  if (OS.runActive() || recording) {
    Serial.println(F("[BB] busy (match/session running) - try after"));
    return;
  }
  if (saveSt != SV_IDLE) finishSaveBlocking();
  uint32_t seqs[BB_MAX_LOGS + 4];
  uint8_t n = listSeqs(seqs, sizeof(seqs) / sizeof(seqs[0]));
  if (c == '$') {
    Serial.printf("[BB] %d session(s), %u chunks x 16KB RAM, last boot: %s\n", n,
                  nChunks, bootReason);
    File r = LittleFS.open("/resets.log", FILE_READ);
    if (r) {
      Serial.println(F("[BB] boot history:"));
      while (r.available()) Serial.write((uint8_t)r.read());
      r.close();
    }
    BbSummary s;
    for (uint8_t i = 0; i < n; i++)
      if (readSummary(seqs[i], s)) printSummary(s);
    return;
  }
  // '&' = same dump at 921600 baud (blackbox_pull.py uses this)
  bool fast = c == '&';
  if (fast) {
    Serial.println(F("[BB] switching to 921600"));
    Serial.flush();
    Serial.updateBaudRate(921600);
    delay(200);
  }
  Serial.printf("===BB_ALL_BEGIN %d===\n", n);
  for (int i = n - 1; i >= 0; i--) dumpOne(seqs[i]);  // oldest first
  Serial.println(F("===BB_ALL_DONE==="));
  if (fast) {
    Serial.flush();
    delay(100);
    Serial.updateBaudRate(115200);
  }
}

// ---------------- reboot detector ----------------
const char *bbNoteBootReason() {
  const char *warn = nullptr;
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: bootReason = "power-on"; break;
    case ESP_RST_EXT: bootReason = "reset pin"; break;
    case ESP_RST_SW: bootReason = "software"; break;
    case ESP_RST_BROWNOUT: bootReason = warn = "BROWNOUT (power dip)"; break;
    case ESP_RST_PANIC: bootReason = warn = "CRASH (panic)"; break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: bootReason = warn = "WATCHDOG (hang)"; break;
    default: bootReason = "other"; break;
  }
  if (fsOk) {
    File f = LittleFS.open("/resets.log", FILE_APPEND);
    if (f) {
      if (f.size() > 4096) {  // keep it small: start over
        f.close();
        f = LittleFS.open("/resets.log", FILE_WRITE);
      }
      f.printf("boot before session %lu: %s\n", (unsigned long)nextSeq, bootReason);
      f.close();
    }
  }
  return warn;
}

// ---------------- TOOLS > BLACKBOX screens ----------------
static uint32_t viewSeqs[BB_MAX_LOGS + 4];
static uint8_t viewN = 0;
static BbSummary viewSum;

class BbDetailScreen : public LzScreen {
 public:
  BbDetailScreen() : LzScreen("LOG") {}
  void draw(U8G2 &g) override {
    char b[32];
    const BbSummary &s = viewSum;
    g.setFont(u8g2_font_6x10_tr);
    snprintf(b, sizeof(b), "#%lu %s %s", (unsigned long)s.seq, KIND_NAMES[s.kind % 3], s.name);
    g.drawStr(0, 20, b);
    g.setFont(u8g2_font_5x7_tr);
    snprintf(b, sizeof(b), "%lu:%02lu  %s", (unsigned long)(s.durMs / 60000),
             (unsigned long)(s.durMs / 1000 % 60), s.reason);
    g.drawStr(0, 30, b);
    snprintf(b, sizeof(b), "Escapes %u  Give-ups %u", s.escapes, s.giveups);
    g.drawStr(0, 39, b);
    snprintf(b, sizeof(b), "Phases %u Boost %u Keys %u", s.phases, s.boosts, s.keys);
    g.drawStr(0, 47, b);
    snprintf(b, sizeof(b), "%u frames%s", s.frames, s.truncated ? " (FULL)" : "");
    g.drawStr(0, 55, b);
  }
  const char *hint() override { return "Full log: USB BK:Back"; }
};
static BbDetailScreen bbDetail;

static void doDeleteAll() {
  if (saveSt != SV_IDLE) finishSaveBlocking();
  uint32_t seqs[BB_MAX_LOGS + 4];
  uint8_t n = listSeqs(seqs, sizeof(seqs) / sizeof(seqs[0]));
  char path[24];
  for (uint8_t i = 0; i < n; i++) {
    snprintf(path, sizeof(path), "%s/%05lu.bin", BB_DIR, (unsigned long)seqs[i]);
    LittleFS.remove(path);
  }
  viewN = 0;
  Message.show("Blackbox cleared");
}

class BbListScreen : public LzScreen {
 public:
  BbListScreen() : LzScreen("BLACKBOX") {}
  void onEnter() override {
    if (saveSt != SV_IDLE) finishSaveBlocking();
    viewN = listSeqs(viewSeqs, sizeof(viewSeqs) / sizeof(viewSeqs[0]));
    sel_ = top_ = 0;
  }
  bool onEvent(const LzEvent &ev) override {
    if (ev.type != EV_PRESS && ev.type != EV_REPEAT) return false;
    uint8_t rows = (uint8_t)(viewN + 1);  // + "Delete all"
    if (ev.btn == BTN_UP) sel_ = (uint8_t)((sel_ + rows - 1) % rows);
    else if (ev.btn == BTN_DOWN) sel_ = (uint8_t)((sel_ + 1) % rows);
    else if (ev.btn == BTN_SELECT && ev.type == EV_PRESS) {
      if (sel_ < viewN) {
        if (readSummary(viewSeqs[sel_], viewSum)) OS.push(&bbDetail);
      } else if (viewN) {
        Confirm.open("Delete all logs", doDeleteAll);
      }
      return true;
    } else {
      return false;
    }
    if (sel_ < top_) top_ = sel_;
    if (sel_ >= (uint8_t)(top_ + 4)) top_ = (uint8_t)(sel_ - 3);
    return true;
  }
  void draw(U8G2 &g) override {
    (void)g;
    if (!fsOk) {
      Display.bodyRow(0, "Storage FAIL", false);
      return;
    }
    char b[26];
    for (uint8_t r = 0; r < 4; r++) {
      uint8_t i = (uint8_t)(top_ + r);
      if (i > viewN) break;
      if (i == viewN) {
        snprintf(b, sizeof(b), viewN ? "Delete all logs" : "(no logs yet)");
      } else {
        BbSummary s;
        if (readSummary(viewSeqs[i], s))
          snprintf(b, sizeof(b), "#%lu %-5s %lu:%02lu %s", (unsigned long)s.seq,
                   KIND_NAMES[s.kind % 3], (unsigned long)(s.durMs / 60000),
                   (unsigned long)(s.durMs / 1000 % 60), s.name);
        else
          snprintf(b, sizeof(b), "#%lu ?", (unsigned long)viewSeqs[i]);
      }
      Display.bodyRow(r, b, i == sel_);
    }
  }
  const char *hint() override { return "SEL:Open BK:Back"; }

 private:
  uint8_t sel_ = 0, top_ = 0;
};
static BbListScreen bbList;
void openBlackbox() { OS.push(&bbList); }

#else  // STM32: no filesystem on this build
void bbInit() {}
void bbBegin(BbKind, uint8_t) {}
void bbEnd(const char *) {}
void bbEvent(uint8_t, uint8_t, int16_t) {}
void bbTick(uint32_t) {}
bool bbRecording() { return false; }
void bbSerialKey(char) {}
const char *bbNoteBootReason() { return nullptr; }
void openBlackbox() { Message.show("Blackbox", "ESP32 board only"); }
#endif
