// 1.54" 240x240 ST7789 TFT on the door.
//
// Normal screen: just the temperature, as big as it fits, plus a small white
// arrow that steps up or down to show which way it's heading (a dash = steady).
// Detail screen (10 s after a button press, and the whole time an alert is
// active): state pill + time in state, temperature with decimal, evap and amps
// (or the problem), and the next defrost + WiFi.
//
// Temperature colour: green = all good, yellow = something to keep an eye on
// (compressor starts on Watch, door open, running on the backup sensor or the
// learned pattern, safe mode), red and slowly flashing = an alert is active.
//
// No flicker: everything is drawn into one 1-bit off-screen canvas, then each
// area is sent to the screen in one pass with its colours. Nothing is erased
// on screen first, so there's no blank moment between frames.
#include "app.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include "Digits.h"
#include <time.h>

#ifndef TFT_ROTATION
#define TFT_ROTATION 0   // 0-3; change if the screen is mounted sideways/upside down
#endif

static Adafruit_ST7789 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static uint32_t wakeUntil = 0, detailUntil = 0;

static const int DETAIL_MS = 10000;
static const int EDGE = 3;  // border around the big number on the normal screen

// Detail screen areas (y, height)
static const int TOP_Y = 6, TOP_H = 32;      // state pill row
static const int BIG_Y = 44, BIG_H = 104;    // temperature
static const int MID_Y = 154, MID_H = 34;    // evap + amps, or the problem
static const int BOT_Y = 196, BOT_H = 34;    // next defrost + WiFi

static GFXcanvas1* cv = nullptr;  // 240x240, 7.2 KB, shared by everything
static uint16_t line[240];        // one row of pixels on its way to the screen

static uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return tft.color565(r, g, b); }
#define C_BG     rgb(8, 18, 28)
#define C_INK    rgb(228, 237, 245)
#define C_MUTED  rgb(140, 160, 180)
#define C_WHITE  rgb(255, 255, 255)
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

// Called from the main loop whenever a button is down (so quick taps aren't missed).
void displayWake() {
  wakeUntil = millis() + 60000;
  detailUntil = millis() + DETAIL_MS;
}

// ---------------------------------------------------------------- drawing helpers

// Sends part of the canvas to the same place on screen: set bits in fg, clear in bg.
static void blit(int x, int y, int w, int h, uint16_t fg, uint16_t bg) {
  if (!cv || !cv->getBuffer()) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > 240) w = 240 - x;
  if (y + h > 240) h = 240 - y;
  if (w <= 0 || h <= 0) return;
  const uint8_t* buf = cv->getBuffer();
  tft.startWrite();
  tft.setAddrWindow(x, y, w, h);
  for (int r = y; r < y + h; r++) {
    const uint8_t* row = buf + r * 30;
    for (int i = 0; i < w; i++) {
      int px = x + i;
      line[i] = (row[px >> 3] & (0x80 >> (px & 7))) ? fg : bg;
    }
    tft.writePixels(line, w);
  }
  tft.endWrite();
}

static void clearArea(int x, int y, int w, int h) { cv->fillRect(x, y, w, h, 0); }

static int textWidth(Adafruit_GFX& g, const String& s) {
  int16_t x1, y1;
  uint16_t w, h;
  g.getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w + (x1 > 0 ? x1 : 0);
}

// One digit, scaled from the master bitmap to height H, top-left of its advance at (x, y).
static void drawDigit(int d, int x, int y, int H) {
  uint8_t* buf = cv->getBuffer();
  const DigGlyph& g = DIG_G[d];
  const uint8_t* src = DIG_BITS + g.off;
  int x0 = x + (g.x * H + DIG_H / 2) / DIG_H;
  int w = (g.w * H + DIG_H / 2) / DIG_H;
  for (int dy = 0; dy < H; dy++) {
    int py = y + dy;
    if (py < 0 || py >= 240) continue;
    int sy = ((2 * dy + 1) * DIG_H) / (2 * H);
    uint32_t rowBit = (uint32_t)sy * g.w;
    uint8_t* row = buf + py * 30;
    for (int dx = 0; dx < w; dx++) {
      int px = x0 + dx;
      if (px < 0 || px >= 240) continue;
      int sx = ((2 * dx + 1) * g.w) / (2 * w);
      uint32_t b = rowBit + sx;
      if (src[b >> 3] & (0x80 >> (b & 7))) row[px >> 3] |= 0x80 >> (px & 7);
    }
  }
}

// Big-number layout, all in fractions of the digit height H.
static int advPx(int H) { return (DIG_ADV * H + DIG_H / 2) / DIG_H; }
static int signSlot(int H) { return H * 36 / 100; }   // space kept for '-' even when positive
static int dotSlot(int H) { return H * 22 / 100; }
static int arrowGap(int H) { return H * 6 / 100; }
static int arrowW(int H) { int w = H * 16 / 100; return w < 12 ? 12 : w; }
static int numberWidth(const String& s, int H) {
  int w = signSlot(H) + arrowGap(H) + arrowW(H);
  if (s == "--") return w + advPx(H);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    w += c == '.' ? dotSlot(H) : (c >= '0' && c <= '9') ? advPx(H) : 0;
  }
  return w;
}

// Draws the number centred on (cx, cy). The sign sits in its own slot, so a
// minus appearing or going away doesn't move the digits. Returns the x of the
// arrow column (to the right of the digits).
static int drawNumber(const String& s, int cx, int cy, int H) {
  int x = cx - numberWidth(s, H) / 2;
  int top = cy - H / 2;
  bool blank = s == "--";
  bool neg = !blank && s.length() && s[0] == '-';
  int bar = H * 11 / 100;
  if (neg || blank) cv->fillRect(x + H * 3 / 100, cy - bar / 2, H * 28 / 100, bar, 1);
  x += signSlot(H);
  if (blank) {  // no reading: a second dash where the digits go
    cv->fillRect(x + H * 6 / 100, cy - bar / 2, advPx(H) - H * 12 / 100, bar, 1);
    x += advPx(H);
  } else {
    for (unsigned i = 0; i < s.length(); i++) {
      char c = s[i];
      if (c >= '0' && c <= '9') { drawDigit(c - '0', x, top, H); x += advPx(H); }
      else if (c == '.') {
        int d = H * 14 / 100;
        cv->fillRect(x + (dotSlot(H) - d) / 2, top + H - d, d, d, 1);
        x += dotSlot(H);
      }
    }
  }
  return x + arrowGap(H);
}

// Small arrow: steps one position per update across 3 positions spanning half
// the number height, middle one on the number's centreline. dir 0 = steady dash.
static void drawArrow(int x, int cy, int H, int dir, int phase) {
  int aw = arrowW(H);
  int mid = x + aw / 2;
  if (dir == 0) {
    int t = aw / 5 < 2 ? 2 : aw / 5;
    cv->fillRect(x, cy - t / 2, aw, t, 1);
    return;
  }
  int step = H / 4;
  int y = dir > 0 ? cy + step - phase * step : cy - step + phase * step;  // arrow centre
  int ah = aw * 11 / 10, head = aw * 6 / 10, stem = aw * 36 / 100;
  if (stem < 3) stem = 3;
  int tip = y - dir * ah / 2;      // pointy end
  int back = tip + dir * head;     // back edge of the head
  int tail = y + dir * ah / 2;
  cv->fillTriangle(mid, tip, x, back, x + aw - 1, back, 1);
  int ya = back < tail ? back : tail, yb = back < tail ? tail : back;
  cv->fillRect(mid - stem / 2, ya, stem, yb - ya + 1, 1);
}

// ---------------------------------------------------------------- setup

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
  cv = new GFXcanvas1(240, 240);  // allocated early, while memory is plentiful
  if (cv) cv->setTextWrap(false);
}

static String fmtTemp(double v, bool decimals) {
  if (isnan(v)) return "--";
  char b[12];
  if (!decimals || fabs(v) >= 9.95) snprintf(b, sizeof b, "%ld", lround(v));  // lround(-0.3) = 0: no "-0"
  else snprintf(b, sizeof b, "%.1f", v);
  return String(b);
}
static String fmt1(double v) {
  if (isnan(v)) return "--";
  char b[12];
  snprintf(b, sizeof b, "%.1f", v);
  return String(b);
}

// ---------------------------------------------------------------- trend

// Which way the temperature is heading: compares the newest few samples with
// the oldest few over a ~5 minute window (5 sim-minutes... per second in sim).
static int trendDir(double t) {
  static float ring[30];
  static int n = 0, head = 0;
  static uint32_t lastSample = 0;
  static bool lastSim = false;
  if (simActive != lastSim) { n = 0; lastSim = simActive; }
  if (isnan(t)) { n = 0; return 0; }
  uint32_t iv = simActive ? 1000 : 10000;
  if (millis() - lastSample >= iv) {
    lastSample = millis();
    ring[head] = t; head = (head + 1) % 30;
    if (n < 30) n++;
  }
  if (n < 10) return 0;
  auto at = [&](int i) { return ring[(head - n + i + 60) % 30]; };  // 0 = oldest
  double a = 0, b = 0;
  for (int i = 0; i < 5; i++) { a += at(i); b += at(n - 1 - i); }
  double minPerSample = simActive ? net.sim_speed / 60.0 : 10.0 / 60.0;
  double rate = (b - a) / 5.0 / ((n - 5) * minPerSample);  // °F per minute
  return rate > 0.03 ? 1 : rate < -0.03 ? -1 : 0;           // ~1°F per half hour
}

// ---------------------------------------------------------------- update

static String lastNum, lastTop, lastDur, lastMid, lastBot;
static uint16_t lastTc = 0, lastSc = 0, lastMc = 0;
static int lastArrowX = 0;
static void forgetScreen() {
  lastNum = lastTop = lastDur = lastMid = lastBot = "";
  lastTc = lastSc = lastMc = 0;
}

// Prints one line of text centred in a full-width band and sends it.
static void textBand(int y, int h, const String& txt, uint16_t fg) {
  clearArea(0, y, 240, h);
  cv->setFont(&FreeSans12pt7b);
  String s = txt;
  if (textWidth(*cv, s) > 228) cv->setFont(&FreeSans9pt7b);  // long: smaller text
  while (s.length() > 3 && textWidth(*cv, s) > 228) s.remove(s.length() - 1);
  cv->setCursor((240 - textWidth(*cv, s)) / 2, y + h - 10);
  cv->print(s);
  blit(0, y, 240, h, fg, C_BG);
}

// The number + arrow inside band (y, h). Redraws the digits only when they
// change; the arrow column is sent every update so it steps along.
static void tempBand(int y, int h, int H, const String& num, uint16_t tc, int dir, int phase) {
  int cy = y + h / 2;
  int aw = arrowW(H);
  if (num != lastNum || tc != lastTc) {
    clearArea(0, y, 240, h);
    lastArrowX = drawNumber(num, 120, cy, H);
    // send everything except the arrow column, which goes in white below
    blit(0, y, lastArrowX, h, tc, C_BG);
    blit(lastArrowX + aw, y, 240 - lastArrowX - aw, h, tc, C_BG);
    lastNum = num; lastTc = tc;
  }
  clearArea(lastArrowX, y, aw, h);
  drawArrow(lastArrowX, cy, H, dir, phase);
  blit(lastArrowX, y, aw, h, C_WHITE, C_BG);
}

void displayUpdate() {
  if (!cv || !cv->getBuffer()) return;
  // Snapshot under the lock, draw outside it.
  fc::State st; uint32_t st_s; fc::Source src; double t, evap, amps, defh, test_h; uint32_t mask;
  bool testing, doorOpen;
  int8_t health;
  {
    Lock l;
    st = ctl.state(); st_s = ctl.stateSeconds(); src = ctl.source();
    testing = ctl.baselineTest();
    t = testing ? live.cab : src == fc::SRC_BACKUP ? live.bak : live.cab;
    evap = live.evap; amps = live.amps; mask = ctl.alertMask();
    defh = ctl.hoursToDefrost();
    test_h = ctl.testStats().elapsed_s / 3600.0;
    doorOpen = ctl.s.door_sensor && live.door == 1;
    health = ctl.s.current_sensor ? startsHealth() : -1;
  }
  bool noReading = src == fc::SRC_BASELINE && !testing;  // running on the learned pattern

  // Brightness: set level, dim at night, full for a minute after a button press.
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

  // Colour and trend
  bool watch = health == 1 || doorOpen || safeMode || (src != fc::SRC_CAB && !testing);
  static bool blinkOn = true;
  blinkOn = !blinkOn;
  uint16_t tc = mask ? (blinkOn ? C_BAD : C_BAD_LO) : watch ? C_WATCH : C_GOOD;
  int dir = noReading ? 0 : trendDir(t);
  static int phase = 0;
  phase = (phase + 1) % 3;

  // Which screen: details for 10 s after a button press, and while an alert is active.
  bool detail = mask || (int32_t)(detailUntil - millis()) > 0;
  static int8_t lastDetail = -1;
  if (detail != lastDetail) {
    forgetScreen();
    if (detail) tft.fillScreen(C_BG);  // the normal screen repaints all of itself
    lastDetail = detail;
  }

  if (!detail) {
    // ---- Normal screen: one whole number, as big as fits inside the border
    String num = noReading ? String("--") : fmtTemp(t, false);
    int H = 240 - 2 * EDGE;
    int w = numberWidth(num, H);
    if (w > 240 - 2 * EDGE) H = H * (240 - 2 * EDGE) / w;
    tempBand(0, 240, H, num, tc, dir, phase);
    return;
  }

  // ---- Detail screen
  // Top: state pill (sized to its text) + time in state
  static const char* NAMES[] = {"STARTING", "IDLE", "COOLING", "DEFROST", "DRAINING", "TEST"};
  String top = String(NAMES[st < fc::ST_COUNT ? st : 0]);
  if (simActive) top = "SIM " + top;
  uint32_t m = st_s / 60;
  String dur = m < 60 ? String(m) + "m" : String(m / 60) + "h" + (m % 60 < 10 ? "0" : "") + String(m % 60);
  uint16_t sc = stateColor(st);
  if (top != lastTop || sc != lastSc) {
    // Long names ("SIM DRAINING") use a smaller font so the pill never runs into the time.
    const GFXfont* pf = &FreeSansBold12pt7b;
    cv->setFont(pf);
    int tw = textWidth(*cv, top);
    if (tw > 136) { pf = &FreeSansBold9pt7b; cv->setFont(pf); tw = textWidth(*cv, top); }
    int pw = tw + 28;
    if (pw > 164) pw = 164;
    tft.fillRect(0, TOP_Y, 172, TOP_H, C_BG);
    tft.fillRoundRect(6, TOP_Y, pw, TOP_H, TOP_H / 2, sc);
    clearArea(20, TOP_Y + 3, pw - 24, TOP_H - 6);
    cv->setCursor(20, TOP_Y + (pf == &FreeSansBold12pt7b ? 24 : 22));
    cv->print(top);
    blit(20, TOP_Y + 3, pw - 24, TOP_H - 6, C_WHITE, sc);
    lastTop = top; lastSc = sc;
  }
  if (dur != lastDur) {
    clearArea(172, TOP_Y, 68, TOP_H);
    cv->setFont(&FreeSans12pt7b);
    cv->setCursor(236 - textWidth(*cv, dur), TOP_Y + 23);
    cv->print(dur);
    blit(172, TOP_Y, 68, TOP_H, C_MUTED, C_BG);
    lastDur = dur;
  }

  // Temperature, with a decimal under 10°
  tempBand(BIG_Y, BIG_H, 92, noReading ? String("--") : fmtTemp(t, true), tc, dir, phase);

  // Evap + amps, or the problem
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
  if (mid != lastMid || mc != lastMc) { textBand(MID_Y, MID_H, mid, mc); lastMid = mid; lastMc = mc; }

  // Next defrost + network
  String bot = st == fc::ST_DEFROST ? String("Defrosting") : "Defrost in " + String(defh, 1) + "h";
  if (STAGE >= 2) bot += wifiUp ? "   WiFi ok" : apMode ? "   Setup AP" : "   No WiFi";
  if (bot != lastBot) { textBand(BOT_Y, BOT_H, bot, C_MUTED); lastBot = bot; }
}
