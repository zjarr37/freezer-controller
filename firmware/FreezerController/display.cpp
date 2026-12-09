// 1.54" 240x240 ST7789 TFT on the door.
//
// Layout: state pill + time-in-state on top, a big temperature in the middle,
// and one line under it: evap temperature and current normally, or the
// problem (alert, door open, safe mode, test) when there is one.
//
// Temperature colour: green = all good, yellow = something to keep an eye on
// (compressor starts on Watch, door open, running on the backup sensor or the
// learned pattern, safe mode), red and slowly flashing = an alert is active.
//
// No flicker: each area is drawn into a 1-bit off-screen canvas, then sent to
// the screen in one pass with its colours. Nothing is erased first, so there's
// no blank moment between frames.
#include "app.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include "BigDigits.h"
#include <time.h>

#ifndef TFT_ROTATION
#define TFT_ROTATION 0   // 0-3; change if the screen is mounted sideways/upside down
#endif

static Adafruit_ST7789 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static uint32_t wakeUntil = 0;

// Screen areas (y, height)
static const int TOP_Y = 12, TOP_H = 34;     // state pill row
static const int BIG_Y = 64, BIG_H = 104;    // temperature
static const int MID_Y = 194, MID_H = 34;    // evap + amps, or the problem

static GFXcanvas1* cBig = nullptr;   // 240 x BIG_H
static GFXcanvas1* cMid = nullptr;   // 240 x MID_H
static GFXcanvas1* cPill = nullptr;  // pill text
static GFXcanvas1* cDur = nullptr;   // time in state
static uint16_t line[240];           // one row of pixels on its way to the screen

static uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return tft.color565(r, g, b); }
#define C_BG     rgb(8, 18, 28)
#define C_INK    rgb(228, 237, 245)
#define C_MUTED  rgb(140, 160, 180)
#define C_GOOD   rgb(70, 200, 110)
#define C_WATCH  rgb(240, 196, 40)
#define C_BAD    rgb(235, 60, 55)
#define C_BAD_LO rgb(110, 30, 30)

static uint16_t stateColor(fc::State s) {
  switch (s) {
    case fc::ST_COOL: return rgb(47, 127, 214);
    case fc::ST_DEFROST: return rgb(232, 134, 42);
    case fc::ST_DRIP: return rgb(31, 164, 150);
    case fc::ST_TEST: return rgb(154, 92, 198);
    default: return rgb(100, 118, 134);
  }
}

static void setBacklight(uint32_t pct) {
  uint32_t duty = pct * 255 / 100;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_TFT_BL, duty);
#else
  ledcWrite(0, duty);
#endif
}

void displayWake() { wakeUntil = millis() + 60000; }

// Sends a 1-bit canvas to the screen at (x, y): set bits in fg, clear bits in bg.
static void blit(GFXcanvas1* c, int x, int y, uint16_t fg, uint16_t bg) {
  if (!c || !c->getBuffer()) return;  // allocation failed: skip rather than crash
  const int w = c->width(), h = c->height();
  const uint8_t* buf = c->getBuffer();
  const int stride = (w + 7) / 8;
  tft.startWrite();
  tft.setAddrWindow(x, y, w, h);
  for (int r = 0; r < h; r++) {
    const uint8_t* row = buf + r * stride;
    for (int i = 0; i < w; i++) line[i] = (row[i >> 3] & (0x80 >> (i & 7))) ? fg : bg;
    tft.writePixels(line, w);
  }
  tft.endWrite();
}

static int textWidth(Adafruit_GFX& g, const String& s) {
  int16_t x1, y1;
  uint16_t w, h;
  g.getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w + (x1 > 0 ? x1 : 0);
}

void displayBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_TFT_BL, 5000, 8);
#else
  ledcSetup(0, 5000, 8);
  ledcAttachPin(PIN_TFT_BL, 0);
#endif
  setBacklight(net.bright);
  tft.init(240, 240);
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(C_BG);
  tft.setTextWrap(false);
  tft.setFont(&FreeSansBold12pt7b);
  tft.setTextColor(C_INK);
  tft.setCursor(12, 120);
  tft.print("Freezer starting");
  cBig = new GFXcanvas1(240, BIG_H);  // ~3 KB
  cMid = new GFXcanvas1(240, MID_H);  // ~1 KB
  cDur = new GFXcanvas1(64, TOP_H);
  for (GFXcanvas1* c : {cBig, cMid, cDur}) if (c) c->setTextWrap(false);
}

static String fmtTemp(double v) {
  if (isnan(v)) return "--";
  char b[12];
  if (fabs(v) >= 9.95) snprintf(b, sizeof b, "%.0f", v);  // 10 and over: no decimal, so it fits big
  else snprintf(b, sizeof b, "%.1f", v);
  return String(b);
}
static String fmt1(double v) {
  if (isnan(v)) return "--";
  char b[12];
  snprintf(b, sizeof b, "%.1f", v);
  return String(b);
}

void displayUpdate() {
  // Snapshot under the lock, draw outside it.
  fc::State st; uint32_t st_s; fc::Source src; double t, evap, amps, test_h; uint32_t mask;
  bool testing, doorOpen;
  int8_t health;
  {
    Lock l;
    st = ctl.state(); st_s = ctl.stateSeconds(); src = ctl.source();
    testing = ctl.baselineTest();
    t = testing ? live.cab : src == fc::SRC_BACKUP ? live.bak : live.cab;
    evap = live.evap; amps = live.amps; mask = ctl.alertMask();
    test_h = ctl.testStats().elapsed_s / 3600.0;
    doorOpen = ctl.s.door_sensor && live.door == 1;
    health = ctl.s.current_sensor ? startsHealth() : -1;
  }

  // Brightness: set level, dim at night, full for a minute after a button press.
  if (digitalRead(PIN_BUTTON) == LOW) displayWake();
  uint32_t b = net.bright;
  if (net.night_dim && timeValid()) {
    time_t now = time(nullptr);
    struct tm tmv;
    localtime_r(&now, &tmv);
    if (tmv.tm_hour >= 23 || tmv.tm_hour < 6) b = b < 10 ? b : 10;
  }
  if ((int32_t)(wakeUntil - millis()) > 0) b = 100;
  if (mask) b = b < 60 ? 60 : b;  // problems stay readable
  setBacklight(b);

  // ---- Top: state pill + time in state (sized to its text)
  static const char* NAMES[] = {"STARTING", "IDLE", "COOLING", "DEFROST", "DRAINING", "TEST"};
  String top = String(NAMES[st < fc::ST_COUNT ? st : 0]);
  if (simActive) top = "SIM " + top;
  uint32_t m = st_s / 60;
  String dur = m < 60 ? String(m) + "m" : String(m / 60) + "h" + (m % 60 < 10 ? "0" : "") + String(m % 60);
  uint16_t sc = stateColor(st);
  static String lastTop, lastDur;
  static uint16_t lastSc = 0;
  if (top != lastTop || sc != lastSc) {
    // Long names ("SIM DRAINING") use a smaller font so the pill never runs into the time.
    const GFXfont* pf = &FreeSansBold12pt7b;
    tft.setFont(pf);
    int tw = textWidth(tft, top);
    if (tw > 136) { pf = &FreeSansBold9pt7b; tft.setFont(pf); tw = textWidth(tft, top); }
    int pw = tw + 28;                      // padding inside the pill
    if (pw > 164) pw = 164;
    tft.fillRect(0, TOP_Y, 176, TOP_H, C_BG);
    tft.fillRoundRect(6, TOP_Y, pw, TOP_H, TOP_H / 2, sc);
    // pill text drawn with the pill colour as its background (no flicker on change)
    delete cPill;
    cPill = new GFXcanvas1(pw - 24, TOP_H - 8);
    if (cPill) {
      cPill->setFont(pf);
      cPill->fillScreen(0);
      cPill->setCursor(0, pf == &FreeSansBold12pt7b ? 21 : 19);  // vertically centred
      cPill->print(top);
      blit(cPill, 6 + 14, TOP_Y + 4, rgb(255, 255, 255), sc);
    }
    lastTop = top; lastSc = sc;
    lastDur = "";  // pill width may have changed
  }
  if (dur != lastDur && cDur) {
    cDur->setFont(&FreeSans12pt7b);
    cDur->fillScreen(0);
    int w = textWidth(*cDur, dur);
    cDur->setCursor(64 - w - 2, TOP_H - 10);
    cDur->print(dur);
    blit(cDur, 240 - 64 - 4, TOP_Y, C_MUTED, C_BG);
    lastDur = dur;
  }

  // ---- Big temperature, coloured by how things are
  String big = (src == fc::SRC_BASELINE && !testing) ? String("--") : fmtTemp(t);
  bool watch = health == 1 || doorOpen || safeMode || (src != fc::SRC_CAB && !testing);
  static bool blinkOn = true;
  blinkOn = !blinkOn;
  uint16_t tc = mask ? (blinkOn ? C_BAD : C_BAD_LO) : watch ? C_WATCH : C_GOOD;
  static String lastBig;
  static uint16_t lastTc = 0;
  if ((big != lastBig || tc != lastTc) && cBig) {
    cBig->fillScreen(0);
    cBig->setFont(&BigDigits);
    int w = textWidth(*cBig, big);
    bool deg = big != "--";
    int x = (240 - w - (deg ? 24 : 0)) / 2;
    int base = (BIG_H + BIG_DIGITS_CAP) / 2;  // centre the digits vertically
    cBig->setCursor(x, base);
    cBig->print(big);
    if (deg) {  // degree ring
      int cx = x + w + 14, cy = base - BIG_DIGITS_CAP + 9;
      for (int r = 9; r >= 6; r--) cBig->drawCircle(cx, cy, r, 1);
    }
    blit(cBig, 0, BIG_Y, tc, C_BG);
    lastBig = big; lastTc = tc;
  }

  // ---- One line under it: evap + amps, or the problem
  String mid;
  uint16_t mc = C_MUTED;
  if (mask) {
    for (int i = 0; i < fc::AL_COUNT; i++)
      if (mask & (1u << i)) { mid = fc::alertText((fc::Alert)i); break; }
    mc = C_BAD;
  } else if (doorOpen) { mid = "Door open"; mc = C_WATCH; }
  else if (safeMode) { mid = "Safe mode: network off"; mc = C_WATCH; }
  else if (testing) { mid = "Baseline test " + String(test_h, 1) + "h"; mc = rgb(190, 140, 230); }
  else if (health == 1) { mid = "Compressor starts: Watch"; mc = C_WATCH; }
  else mid = "Evap " + fmt1(evap) + "     " + (isnan(amps) ? String("--") : String(amps, 2)) + " A";
  static String lastMid;
  static uint16_t lastMc = 0;
  if ((mid != lastMid || mc != lastMc) && cMid) {
    cMid->fillScreen(0);
    cMid->setFont(&FreeSans12pt7b);
    String s = mid;
    if (textWidth(*cMid, s) > 228) cMid->setFont(&FreeSans9pt7b);  // long message: smaller text
    while (s.length() > 3 && textWidth(*cMid, s) > 228) s.remove(s.length() - 1);  // still too long: trim
    int w = textWidth(*cMid, s);
    cMid->setCursor((240 - w) / 2, MID_H - 10);
    cMid->print(s);
    blit(cMid, 0, MID_Y, mc, C_BG);
    lastMid = mid; lastMc = mc;
  }
}
