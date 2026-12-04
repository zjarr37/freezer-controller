// Sensors and relays.
//
// A small sampler task measures current 10 times a second (one mains cycle
// each time) and the 5 V rail, feeding the black box's fast recording. The
// control task gets the per-second average from it.
#include "app.h"
#if USE_DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>
static OneWire oneWire(PIN_DS18B20);
static DallasTemperature ds(&oneWire);
static uint32_t dsRequested = 0;
static double dsLast = NAN;
#endif

static volatile double ampsSec = NAN;   // latest 1-second RMS from the sampler
static volatile double v5Sec = NAN;
static volatile double simAmps = NAN;
static int8_t doorState = -1;

void hwSimAmps(double a) { simAmps = a; }

void hwAllOff() {
  digitalWrite(PIN_RELAY_COMP, LOW);
  digitalWrite(PIN_RELAY_HEAT, LOW);
}

void hwBegin() {
  pinMode(PIN_RELAY_COMP, OUTPUT);
  pinMode(PIN_RELAY_HEAT, OUTPUT);
  hwAllOff();
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_THERM_CAB, ADC_11db);
  analogSetPinAttenuation(PIN_THERM_EVAP, ADC_11db);
  analogSetPinAttenuation(PIN_CURRENT, ADC_11db);
  analogSetPinAttenuation(PIN_HALL, ADC_11db);
  analogSetPinAttenuation(PIN_V5, ADC_11db);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
#if USE_DS18B20
  ds.begin();
  ds.setResolution(11);
  ds.setWaitForConversion(false);
  ds.requestTemperatures();
  dsRequested = millis();
#endif
}

void hwRelays(bool comp, bool heat) {
  if (comp && heat) heat = false;  // belt and braces: the core never asks for both
  digitalWrite(PIN_RELAY_COMP, comp ? HIGH : LOW);
  digitalWrite(PIN_RELAY_HEAT, heat ? HIGH : LOW);
}

static int readMv(int pin, int n = 15) {
  int v[15];
  if (n > 15) n = 15;
  for (int i = 0; i < n; i++) { v[i] = analogReadMilliVolts(pin); delayMicroseconds(200); }
  for (int i = 1; i < n; i++) {
    int x = v[i], j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  return v[n / 2];
}

// One mains cycle of current (34 samples over ~17 ms), RMS around its own average.
static double cycleRms() {
  const int N = 34;
  int buf[N];
  uint32_t t0 = micros();
  for (int i = 0; i < N; i++) {
    buf[i] = analogReadMilliVolts(PIN_CURRENT);
    while (micros() - t0 < (uint32_t)(i + 1) * 490) {}
  }
  double mean = 0;
  for (int i = 0; i < N; i++) mean += buf[i];
  mean /= N;
  if (mean < 1100 || mean > 2300) return NAN;  // sensor unplugged / ribbon broken
  double sq = 0;
  for (int i = 0; i < N; i++) { double d = (buf[i] - mean) * ACS_DIV_RATIO; sq += d * d; }
  return sqrt(sq / N) / ACS_MV_PER_A;
}

static void samplerTask(void*) {
  bbRegisterTask(TK_SAMPLER, xTaskGetCurrentTaskHandle());
  TickType_t last = xTaskGetTickCount();
  double sumSq = 0, sumV = 0;
  int n = 0, bad = 0, nv = 0;
  for (;;) {
    bbBeat(TK_SAMPLER);
    double a;
    if (simActive) a = simAmps;
    else a = ctl.s.current_sensor ? cycleRms() : NAN;
    if (!isnan(a) && a < 0.06) a = 0;  // noise floor
    double v = ctl.s.v5_sensor ? readMv(PIN_V5, 5) * V5_DIV_RATIO / 1000.0 : NAN;
    if (isnan(a)) bad++; else { sumSq += a * a; n++; }
    if (!isnan(v)) { sumV += v; nv++; }
    uint8_t bits = (digitalRead(PIN_RELAY_COMP) ? 1 : 0) | (digitalRead(PIN_RELAY_HEAT) ? 2 : 0);
    bbFast(isnan(a) ? 255 : (uint8_t)(a * 20 > 254 ? 254 : lround(a * 20)),
           isnan(v) ? 0 : (uint8_t)(v / 0.025 > 255 ? 255 : lround(v / 0.025)), bits);
    if (n + bad >= 10) {  // one second's worth
      ampsSec = bad > 5 ? NAN : sqrt(sumSq / (n ? n : 1));
      v5Sec = nv ? sumV / nv : NAN;
      sumSq = sumV = 0;
      n = bad = nv = 0;
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(100));
  }
}

void hwStartSampler() {
  // Core 0 alongside WiFi; it only needs ~17 ms of every 100.
  xTaskCreatePinnedToCore(samplerTask, "sampler", 3072, nullptr, 2, nullptr, 0);
}

static double readTherm(int pin, const fc::ThermCal& c, double& r_out) {
  int mv = readMv(pin);
  r_out = NAN;
  if (mv > THERM_OPEN_MV || mv < THERM_SHORT_MV) return NAN;  // disconnected / shorted
  double r = fc::thermResistance(mv, VREF_MV, net.div_r);
  r_out = r;
  return fc::thermTempF(r, c);
}

// 49E hall sensor: compare against the two calibrated readings, with a gap in
// the middle so it can't flicker. Either magnet pole works.
static int8_t readDoor(double& mv_out) {
  int mv = readMv(PIN_HALL);
  mv_out = mv;
  if (mv < 50 || mv > 3250) return -2;  // unplugged or shorted
  double c = cal.door_closed_mv, o = cal.door_open_mv;
  if (c == 0 || o == 0 || fabs(c - o) < 60) return -1;  // not calibrated yet
  double f = (mv - o) / (c - o);  // 0 = open reading, 1 = closed reading
  if (f < -0.7 || f > 1.7) return -2;  // way outside both: wiring fault
  if (f > 0.65) doorState = 0;
  else if (f < 0.35) doorState = 1;
  else if (doorState < 0) doorState = f >= 0.5 ? 0 : 1;
  return doorState;
}

void hwRead(fc::Inputs& in) {
  double rc, re, hm = NAN;
  in.cab_f = readTherm(PIN_THERM_CAB, cal.cab, rc);
  in.evap_f = readTherm(PIN_THERM_EVAP, cal.evap, re);
  in.amps = ampsSec;
  in.v5 = v5Sec;
  in.door = ctl.s.door_sensor ? readDoor(hm) : -1;
  in.backup_f = NAN;
#if USE_DS18B20
  if (ctl.s.backup_sensor && millis() - dsRequested >= 500) {
    float f = ds.getTempFByIndex(0);
    dsLast = (f < -100 || f > 150) ? NAN : f;  // -196.6 = disconnected
    ds.requestTemperatures();
    dsRequested = millis();
  }
  if (ctl.s.backup_sensor) in.backup_f = dsLast;
#endif
  live.cab_r = rc;
  live.evap_r = re;
  live.hall_mv = ctl.s.door_sensor ? hm : NAN;
}
