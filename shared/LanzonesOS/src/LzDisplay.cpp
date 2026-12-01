// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
#include "LzDisplay.h"
#include "LzPins.h"
#include "LzScreen.h"

void LzDisplay::begin() {
  u8g2_.setBusClock(400000);  // 400 kHz: full-frame transfer ~23 ms, not ~90
  u8g2_.begin();
  u8g2_.setFontPosBaseline();
}

void LzDisplay::bodyRow(uint8_t row, const char *text, bool selected) {
  if (row >= BODY_ROWS) return;  // bounds check
  int top = rowTop(row);
  if (selected) {
    u8g2_.setDrawColor(1);
    u8g2_.drawBox(0, top, 128, 10);
    u8g2_.setDrawColor(0);
  } else {
    u8g2_.setDrawColor(1);
  }
  u8g2_.setFont(u8g2_font_6x10_tr);
  u8g2_.drawStr(2, top + 8, text);
  u8g2_.setDrawColor(1);
}

void LzDisplay::bodyRowValue(uint8_t row, const char *label, const char *value,
                             bool selected) {
  if (row >= BODY_ROWS) return;
  int top = rowTop(row);
  if (selected) {
    u8g2_.setDrawColor(1);
    u8g2_.drawBox(0, top, 128, 10);
    u8g2_.setDrawColor(0);
  } else {
    u8g2_.setDrawColor(1);
  }
  u8g2_.setFont(u8g2_font_6x10_tr);
  u8g2_.drawStr(2, top + 8, label);
  int w = u8g2_.getStrWidth(value);
  u8g2_.drawStr(126 - w, top + 8, value);
  u8g2_.setDrawColor(1);
}

void LzDisplay::fullScreenText(const char *l1, const char *l2, const char *l3,
                               const char *l4) {
  const char *ls[4] = {l1, l2, l3, l4};
  for (uint8_t i = 0; i < 4; i++)
    if (ls[i]) bodyRow(i, ls[i], false);
}

bool LzDisplay::render(uint32_t now, LzScreen *top, const char *breadcrumb,
                       int battPct) {
  if (!dirty_ || (now - lastDraw_) < LZ_UI_REDRAW_MS || !top) return false;
  dirty_ = false;
  lastDraw_ = now;

  u8g2_.clearBuffer();
  u8g2_.setDrawColor(1);

  // Row 1: breadcrumb left, battery % right (spec 1.1)
  u8g2_.setFont(u8g2_font_5x7_tr);
  char batt[6];
  if (battPct >= 0)
    snprintf(batt, sizeof(batt), "%d%%", battPct);
  else
    snprintf(batt, sizeof(batt), "--%%");
  int bw = u8g2_.getStrWidth(batt);
  u8g2_.drawStr(128 - bw, 7, batt);

  // Truncate breadcrumb from the LEFT so the current screen stays visible.
  int maxW = 128 - bw - 4;
  const char *bc = breadcrumb;
  while (*bc && u8g2_.getStrWidth(bc) > maxW) bc++;
  u8g2_.drawStr(0, 7, bc);

  u8g2_.drawHLine(0, 9, 128);   // top divider
  top->draw(u8g2_);             // body rows 2-5
  u8g2_.drawHLine(0, 53, 128);  // bottom divider

  // Row 6: hint bar. Hints are written with the button names (UD/SEL/BK/
  // ST); boards driven another way rename them so the bar names real keys:
  //  - remote UI:        UD -> ^v, SEL -> OK, BK -> <, ST -> >
  //  - OK double-click:  BK -> 2xOK
  u8g2_.setFont(u8g2_font_5x7_tr);
  static const char *const FROM[4] = {"UD:", "SEL:", "BK:", "ST:"};
  static const char *const TO_REMOTE[4] = {"^v:", "OK:", "<:", ">:"};
  static const char *const TO_DCLICK[4] = {"UD:", "SEL:", "2xOK:", "ST:"};
  const char *const *to = LZ_REMOTE_UI ? TO_REMOTE
                          : (LZ_PIN_BTN_BACK == LZ_PIN_NONE) ? TO_DCLICK
                                                             : FROM;
  const char *h = top->hint();
  char hb[48];
  size_t n = 0;
  for (const char *p = h; *p && n + 6 < sizeof(hb);) {
    uint8_t k = 0;
    for (; k < 4; k++)
      if (strncmp(p, FROM[k], strlen(FROM[k])) == 0) break;
    if (k < 4) {
      size_t l = strlen(to[k]);
      memcpy(hb + n, to[k], l);
      n += l;
      p += strlen(FROM[k]);
    } else {
      hb[n++] = *p++;
    }
  }
  hb[n] = 0;
  u8g2_.drawStr(0, 63, hb);

  flushChangedTiles();  // partial/dirty-region transfer (spec 6.1)
  return true;
}

void LzDisplay::flushChangedTiles() {
  uint8_t *buf = u8g2_.getBufferPtr();
  if (!prevValid_) {  // first frame: full send
    u8g2_.sendBuffer();
    memcpy(prev_, buf, sizeof(prev_));
    prevValid_ = true;
    return;
  }
  // 8 tile rows of 128 bytes each; send only rows whose pixels changed.
  for (uint8_t t = 0; t < 8; t++) {
    if (memcmp(buf + t * 128, prev_ + t * 128, 128) != 0) {
      u8g2_.updateDisplayArea(0, t, 16, 1);
      memcpy(prev_ + t * 128, buf + t * 128, 128);
    }
  }
}
