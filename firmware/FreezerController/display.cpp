// 1.54" 240x240 ST7789 TFT on the door.
//
// Normal screen: state pill on top, the temperature big underneath, with a
// degree mark and a small white arrow that nudges up or down a few pixels to
// show which way it's heading (blank when steady).
// Detail screen (10 s after a button press, and the whole time an alert is
// active): state pill, temperature, evap and amps (or the problem), and the
// next defrost + WiFi.
//
// Temperature colour: light blue = all good, yellow = something to keep an eye on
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
static const int EDGE = 3;       // side border around the big number
static const int NUDGE = 4;      // how far the trend arrow moves, px

// Screen areas (y, height)
static const int TOP_Y = 6, TOP_H = 32;      // state pill (both screens)
static const int NUM_Y = 44, NUM_H = 196;    // normal screen: temperature fills the rest
static const int BIG_Y = 44, BIG_H = 104;    // detail screen: temperature
static const int MID_Y = 154, MID_H = 34;    // detail: evap + amps, or the problem
static const int BOT_Y = 196, BOT_H = 34;    // detail: next defrost + WiFi
static const int DETAIL_DIGITS = 90;         // digit height on the detail screen

static GFXcanvas1* cv = nullptr;  // 240x240, 7.2 KB, shared by everything
static uint16_t line[240];        // one row of pixels on its way to the screen

static uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return tft.color565(r, g, b); }
#define C_BG     rgb(8, 18, 28)
#define C_INK    rgb(228, 237, 245)
#define C_MUTED  rgb(140, 160, 180)
#define C_WHITE  rgb(255, 255, 255)
#define C_GOOD   rgb(110, 200, 255)  // light blue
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
static int signW(int H) { return H * 36 / 100; }
static int dotSlot(int H) { return H * 22 / 100; }
static int colGap(int H) { return H * 5 / 100; }
static int colW(int H) { int w = H * 17 / 100; return w < 12 ? 12 : w; }  // degree mark + arrow
static int numberWidth(const String& s, int H) {
  if (s == "--") return 2 * advPx(H);
  int w = colGap(H) + colW(H);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    w += c == '-' ? signW(H) : c == '.' ? dotSlot(H) : (c >= '0' && c <= '9') ? advPx(H) : 0;
  }
  return w;
}

// Digit height for the normal screen: the same for every reading, sized so the
// widest likely one ("-8.8") fits between the borders.
static int normalDigitH() {
  int H = (240 - 2 * EDGE) * 100 / numberWidth("-8.8", 100);
  return H > NUM_H - 16 ? NUM_H - 16 : H;
}

// Draws the number (and degree mark) centred as a group on (cx, cy).
// Returns the x of the right-hand column that holds the degree mark and arrow.
static int drawNumber(const String& s, int cx, int cy, int H) {
  int x = cx - numberWidth(s, H) / 2;
  int top = cy - H / 2;
  int bar = H * 11 / 100;
  if (s == "--") {  // no reading
    for (int i = 0; i < 2; i++) cv->fillRect(x + i * advPx(H) + H * 8 / 100, cy - bar / 2, advPx(H) - H * 16 / 100, bar, 1);
    return -1;
  }
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '-') { cv->fillRect(x + H * 3 / 100, cy - bar / 2, H * 28 / 100, bar, 1); x += signW(H); }
    else if (c >= '0' && c <= '9') { drawDigit(c - '0', x, top, H); x += advPx(H); }
    else if (c == '.') {
      int d = H * 14 / 100;
      cv->fillRect(x + (dotSlot(H) - d) / 2, top + H - d, d, d, 1);
      x += dotSlot(H);
    }
  }
  x += colGap(H);
  // degree ring at the top of the column
  int cw = colW(H), r = cw * 42 / 100, th = H * 4 / 100 < 2 ? 2 : H * 4 / 100;
  for (int k = 0; k < th; k++) cv->drawCircle(x + cw / 2, top + r + 1, r - k, 1);
  return x;
}

// Rows the arrow can occupy: centred on the digits' centreline.
static int arrowH(int H) { return colW(H) * 11 / 10; }
static int arrowTop(int cy, int H) { return cy - arrowH(H) / 2 - NUDGE - 1; }
static int arrowRows(int H) { return arrowH(H) + 2 * NUDGE + 2; }

// Small arrow in the column: steps NUDGE px per update across 3 positions in
// the direction the temperature is going. Nothing when steady.
static void drawArrow(int x, int cy, int H, int dir, int phase) {
  if (dir == 0 || x < 0) return;
  int aw = colW(H) * 85 / 100, ax = x + (colW(H) - aw) / 2;
  int y = cy + dir * NUDGE - dir * phase * NUDGE;  // centre: low -> mid -> high when rising
  int ah = arrowH(H), head = aw * 6 / 10, stem = aw * 36 / 100;
  if (stem < 3) stem = 3;
  int mid = ax + aw / 2;
  int tip = y - dir * ah / 2;      // pointy end
  int back = tip + dir * head;     // back edge of the head
  int tail = y + dir * ah / 2;
  cv->fillTriangle(mid, tip, ax, back, ax + aw - 1, back, 1);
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

// Temperature text with hysteresis: one decimal under 10°, whole degrees from
// 10° up. The reading is lightly smoothed (~4 s), and the shown value only
// changes once it's 0.05° past the halfway point to the next value, so it
// doesn't flicker between 0.6 and 0.7, or between 9.9 and 10.
static double quant(double t) {
  double q = fabs(t) < 9.95 ? round(t * 10) / 10 : round(t);
  return fabs(q) < 0.05 ? 0 : q;  // no "-0.0"
}
static String tempText(double t) {
  static double shown = NAN, sm = NAN;
  if (isnan(t)) { shown = sm = NAN; return "--"; }
  if (isnan(sm) || fabs(t - sm) > 2) sm = t;  // start, or a real jump (sensor switch): no lag
  else sm += 0.25 * (t - sm);                 // called once a second
  t = sm;
  double c = quant(t);
  if (isnan(shown)) shown = c;
  else if (c != shown && quant(t - (c > shown ? 0.05 : -0.05)) == c) shown = c;
  char b[12];
  if (fabs(shown) < 9.95) snprintf(b, sizeof b, "%.1f", shown);
  else snprintf(b, sizeof b, "%ld", lround(shown));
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
// the oldest few over a ~5 minute window (sampled faster in sim mode).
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

static String lastNum, lastTop, lastMid, lastBot;
static uint16_t lastTc = 0, lastSc = 0, lastMc = 0;
static int lastColX = -1;
static void forgetScreen() {
  lastNum = lastTop = lastMid = lastBot = "";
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

// The number inside band (y, h). Redraws the digits only when they change;
// the little arrow area is sent every update (in white) so it steps along.
static void tempBand(int y, int h, int H, const String& num, uint16_t tc, int dir, int phase) {
  int cy = y + h / 2;
  int cw = colW(H), ay = arrowTop(cy, H), ah = arrowRows(H);
  if (num != lastNum || tc != lastTc) {
    clearArea(0, y, 240, h);
    lastColX = drawNumber(num, 120, cy, H);
    if (lastColX < 0) { blit(0, y, 240, h, tc, C_BG); lastNum = num; lastTc = tc; return; }
    // send everything except the arrow's little box
    blit(0, y, lastColX, h, tc, C_BG);
    blit(lastColX + cw, y, 240 - lastColX - cw, h, tc, C_BG);
    blit(lastColX, y, cw, ay - y, tc, C_BG);
    blit(lastColX, ay + ah, cw, y + h - ay - ah, tc, C_BG);
    lastNum = num; lastTc = tc;
  }
  if (lastColX < 0) return;
  clearArea(lastColX, ay, cw, ah);
  drawArrow(lastColX, cy, H, dir, phase);
  blit(lastColX, ay, cw, ah, C_WHITE, C_BG);
}

// State pill, centred and sized to its text.
static void pillRow(fc::State st) {
  static const char* NAMES[] = {"STARTING", "IDLE", "COOLING", "DEFROST", "DRAINING", "TEST"};
  String top = String(NAMES[st < fc::ST_COUNT ? st : 0]);
  if (simActive) top = "SIM " + top;
  uint16_t sc = stateColor(st);
  if (top == lastTop && sc == lastSc) return;
  const GFXfont* pf = &FreeSansBold12pt7b;
  cv->setFont(pf);
  int tw = textWidth(*cv, top);
  int pw = tw + 32;
  int px = (240 - pw) / 2;
  tft.fillRect(0, TOP_Y, 240, TOP_H, C_BG);
  tft.fillRoundRect(px, TOP_Y, pw, TOP_H, TOP_H / 2, sc);
  clearArea(px + 14, TOP_Y + 3, tw + 4, TOP_H - 6);
  cv->setCursor(px + 16, TOP_Y + 24);
  cv->print(top);
  blit(px + 14, TOP_Y + 3, tw + 4, TOP_H - 6, C_WHITE, sc);
  lastTop = top; lastSc = sc;
}

void displayUpdate() {
  if (!cv || !cv->getBuffer()) return;
  // Snapshot under the lock, draw outside it.
  fc::State st; fc::Source src; double t, evap, amps, defh, test_h; uint32_t mask;
  bool testing, doorOpen;
  int8_t health;
  {
    Lock l;
    st = ctl.state(); src = ctl.source();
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

  // Number, colour and trend
  String num = tempText(noReading ? NAN : t);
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
    tft.fillScreen(C_BG);
    lastDetail = detail;
  }

  pillRow(st);

  if (!detail) {
    // Normal screen: same digit size whatever the reading; a 3-digit reading
    // (sensor fault territory) shrinks to fit.
    int H = normalDigitH();
    int w = numberWidth(num, H);
    if (w > 240 - 2 * EDGE) H = H * (240 - 2 * EDGE) / w;
    tempBand(NUM_Y, NUM_H, H, num, tc, dir, phase);
    return;
  }

  // ---- Detail screen
  int H = DETAIL_DIGITS;
  int w = numberWidth(num, H);
  if (w > 240 - 2 * EDGE) H = H * (240 - 2 * EDGE) / w;
  tempBand(BIG_Y, BIG_H, H, num, tc, dir, phase);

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
