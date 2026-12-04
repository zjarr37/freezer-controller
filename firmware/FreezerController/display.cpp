// 1.54" 240x240 ST7789 TFT on the door.
#include "app.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include <time.h>

#ifndef TFT_ROTATION
#define TFT_ROTATION 0   // 0-3; change if the screen is mounted sideways/upside down
#endif

static Adafruit_ST7789 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static uint32_t wakeUntil = 0;
static String lastTop, lastBig, lastMid, lastBot;
static uint16_t lastTopCol = 0, lastBotCol = 0;

static uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) { return tft.color565(r, g, b); }
#define C_BG    rgb(8, 18, 28)
#define C_INK   rgb(228, 237, 245)
#define C_MUTED rgb(140, 160, 180)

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
}

static void degree(int x, int y, int r, uint16_t c) {
  tft.drawCircle(x, y, r, c);
  tft.drawCircle(x, y, r - 1, c);
}

static int textWidth(const String& s) {
  int16_t x1, y1;
  uint16_t w, h;
  tft.getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w;
}

static String fmt1(double v) {
  if (isnan(v)) return "--";
  char b[12];
  snprintf(b, sizeof b, "%.1f", v);
  return String(b);
}

void displayUpdate() {
  // Snapshot under the lock, draw outside it.
  fc::State st; uint32_t st_s; fc::Source src; double t, evap, amps, defh, test_h; uint32_t mask;
  bool testing, doorOpen;
  {
    Lock l;
    st = ctl.state(); st_s = ctl.stateSeconds(); src = ctl.source();
    testing = ctl.baselineTest();
    t = testing ? live.cab : src == fc::SRC_BACKUP ? live.bak : live.cab;
    evap = live.evap; amps = live.amps; defh = ctl.hoursToDefrost(); mask = ctl.alertMask();
    test_h = ctl.testStats().elapsed_s / 3600.0;
    doorOpen = ctl.s.door_sensor && live.door == 1;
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

  // Top: state lamp + time in state
  static const char* NAMES[] = {"STARTING", "IDLE", "COOLING", "DEFROST", "DRAINING", "TEST"};
  String top = String(NAMES[st < fc::ST_COUNT ? st : 0]);
  if (simActive) top = "SIM " + top;
  uint32_t m = st_s / 60;
  String dur = m < 60 ? String(m) + "m" : String(m / 60) + "h" + (m % 60 < 10 ? "0" : "") + String(m % 60);
  String topKey = top + "|" + dur;
  uint16_t sc = stateColor(st);
  if (topKey != lastTop || sc != lastTopCol) {
    tft.fillRect(0, 0, 240, 44, C_BG);
    tft.fillRoundRect(8, 8, 172, 30, 15, sc);
    tft.setFont(&FreeSansBold12pt7b);
    tft.setTextColor(rgb(255, 255, 255));
    tft.setCursor(20, 31);
    tft.print(top);
    tft.setFont(&FreeSans12pt7b);
    tft.setTextColor(C_MUTED);
    tft.setCursor(232 - textWidth(dur), 31);
    tft.print(dur);
    lastTop = topKey; lastTopCol = sc;
  }

  // Big temperature
  String big = (src == fc::SRC_BASELINE && !testing) ? String("--") : fmt1(t);
  if (big != lastBig) {
    tft.fillRect(0, 48, 240, 100, C_BG);
    tft.setFont(&FreeSansBold24pt7b);
    tft.setTextSize(2);
    tft.setTextColor(C_INK);
    int w = textWidth(big);
    int x = (240 - w - 30) / 2;
    tft.setCursor(x, 132);
    tft.print(big);
    tft.setTextSize(1);
    if (big != "--") degree(x + w + 14, 66, 7, C_INK);
    lastBig = big;
  }

  // Middle: evap + current
  String mid = "Evap " + fmt1(evap) + "    " + (isnan(amps) ? String("--") : String(amps, 2)) + " A";
  if (mid != lastMid) {
    tft.fillRect(0, 152, 240, 40, C_BG);
    tft.setFont(&FreeSans12pt7b);
    tft.setTextColor(C_MUTED);
    tft.setCursor(12, 180);
    tft.print(mid);
    lastMid = mid;
  }

  // Bottom: first problem, or next defrost + network
  String bot;
  uint16_t bc = C_BG;
  if (mask) {
    for (int i = 0; i < fc::AL_COUNT; i++)
      if (mask & (1u << i)) { bot = fc::alertText((fc::Alert)i); break; }
    bc = rgb(200, 50, 50);
  } else if (doorOpen) {
    bot = "DOOR OPEN";
    bc = rgb(232, 134, 42);
  } else if (safeMode) {
    bot = "SAFE MODE: network off";
    bc = rgb(154, 92, 198);
  } else if (testing) {
    bot = "Baseline test " + String(test_h, 1) + "h";
    bc = rgb(154, 92, 198);
  } else {
    bot = st == fc::ST_DEFROST ? String("Defrosting") : "Defrost in " + String(defh, 1) + "h";
    bot += STAGE >= 2 ? (wifiUp ? "   WiFi ok" : apMode ? "   Setup AP" : "   No WiFi") : "";
  }
  if (bot != lastBot || bc != lastBotCol) {
    tft.fillRect(0, 198, 240, 42, bc);
    tft.setFont(&FreeSans9pt7b);
    tft.setTextColor(bc != C_BG ? rgb(255, 255, 255) : C_MUTED);
    tft.setCursor(10, 224);
    tft.print(bot.substring(0, 30));
    lastBot = bot; lastBotCol = bc;
  }
}
