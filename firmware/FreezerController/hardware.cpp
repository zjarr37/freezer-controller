// Sensors and relays.
#include "app.h"
#if USE_DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>
static OneWire oneWire(PIN_DS18B20);
static DallasTemperature ds(&oneWire);
static uint32_t dsRequested = 0;
static double dsLast = NAN;
#endif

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

// Median of 15 readings rejects the odd ADC spike.
static int readMv(int pin) {
  int v[15];
  for (int i = 0; i < 15; i++) { v[i] = analogReadMilliVolts(pin); delayMicroseconds(200); }
  for (int i = 1; i < 15; i++) {
    int x = v[i], j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  return v[7];
}

static double readTherm(int pin, const fc::ThermCal& c, double& r_out) {
  int mv = readMv(pin);
  r_out = NAN;
  if (mv > THERM_OPEN_MV || mv < THERM_SHORT_MV) return NAN;  // disconnected / shorted
  double r = fc::thermResistance(mv, VREF_MV, net.div_r);
  r_out = r;
  return fc::thermTempF(r, c);
}

// RMS current from ~6 mains cycles. The AC part is measured around the
// signal's own average, so the sensor's zero point doesn't need calibrating.
static double readAmps() {
  const int N = 200;
  static int buf[N];
  uint32_t t0 = micros();
  for (int i = 0; i < N; i++) {
    buf[i] = analogReadMilliVolts(PIN_CURRENT);
    while (micros() - t0 < (uint32_t)(i + 1) * 500) {}
  }
  double mean = 0;
  for (int i = 0; i < N; i++) mean += buf[i];
  mean /= N;
  // ACS712 idles at 2.5 V -> ~1667 mV at the pin. Far off = unplugged/broken.
  if (mean < 1100 || mean > 2300) return NAN;
  double sq = 0;
  for (int i = 0; i < N; i++) { double d = (buf[i] - mean) * ACS_DIV_RATIO; sq += d * d; }
  double a = sqrt(sq / N) / ACS_MV_PER_A;
  if (a < 0.06) a = 0;  // noise floor
  return a;
}

void hwRead(fc::Inputs& in) {
  double rc, re;
  in.cab_f = readTherm(PIN_THERM_CAB, cal.cab, rc);
  in.evap_f = readTherm(PIN_THERM_EVAP, cal.evap, re);
  in.amps = readAmps();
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
}
