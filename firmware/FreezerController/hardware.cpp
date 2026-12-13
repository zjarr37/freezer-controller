// Sensors and relays.
//
// All analog inputs are on ADC1. With USE_ADC_DMA the ADC runs continuously in
// the background (about 4,000 readings a second per pin) and a sampler task
// picks the readings up:
//   - current: RMS of every mains cycle (60/s) -> compressor start monitor,
//     10/s -> black box, 1/s -> control
//   - thermistors, hall sensor, 5 V rail: averaged, read by the control task
// Without it, the older method runs: a quick burst of readings for one mains
// cycle, 10 times a second, and analogRead for the rest.
#include "app.h"
#include "src/core/door.h"
#if USE_DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>
static OneWire oneWire(PIN_DS18B20);
static DallasTemperature ds(&oneWire);
static uint32_t dsRequested = 0;
static double dsLast = NAN;
#endif

#if USE_ADC_DMA
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#endif

static volatile double ampsSec = NAN;   // latest 1-second RMS from the sampler
static volatile double v5Sec = NAN;
static volatile double simAmps = NAN;
static fc::DoorSensor doorSensor;
static uint32_t doorLastMs = 0;

void hwSimAmps(double a) { simAmps = a; }

void hwAllOff() {
  digitalWrite(PIN_RELAY_COMP, LOW);
  digitalWrite(PIN_RELAY_HEAT, LOW);
}

void hwRelays(bool comp, bool heat) {
  if (comp && heat) heat = false;  // belt and braces: the core never asks for both
  digitalWrite(PIN_RELAY_COMP, comp ? HIGH : LOW);
  digitalWrite(PIN_RELAY_HEAT, heat ? HIGH : LOW);
}

static uint8_t relayBits() { return (digitalRead(PIN_RELAY_COMP) ? 1 : 0) | (digitalRead(PIN_RELAY_HEAT) ? 2 : 0); }
static uint8_t amps20(double a) { return isnan(a) ? 255 : (uint8_t)(a * 20 > 254 ? 254 : lround(a * 20)); }
static uint8_t v25(double v) { return isnan(v) ? 0 : (uint8_t)(v / 0.025 > 255 ? 255 : lround(v / 0.025)); }

// ------------------------------------------------------------------ continuous ADC
#if USE_ADC_DMA
// GPIO -> ADC1 channel on the ESP32
static int chOf(int gpio) {
  switch (gpio) { case 36: return 0; case 37: return 1; case 38: return 2; case 39: return 3;
                  case 32: return 4; case 33: return 5; case 34: return 6; case 35: return 7; }
  return -1;
}
static adc_continuous_handle_t adcH = nullptr;
static adc_cali_handle_t caliH = nullptr;
static volatile double chMv[8] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};  // ~100 ms averages
static bool dmaOk = false;

static bool dmaBegin() {
  const int pins[5] = {PIN_CURRENT, PIN_THERM_CAB, PIN_THERM_EVAP, PIN_HALL, PIN_V5};
  adc_continuous_handle_cfg_t hc = {};
  hc.max_store_buf_size = 2048;  // ~50 ms of readings
  hc.conv_frame_size = 256;
  if (adc_continuous_new_handle(&hc, &adcH) != ESP_OK) return false;
  adc_digi_pattern_config_t pat[5] = {};
  for (int i = 0; i < 5; i++) {
    pat[i].atten = ADC_ATTEN_DB_12;
    pat[i].channel = chOf(pins[i]);
    pat[i].unit = ADC_UNIT_1;
    pat[i].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
  }
  adc_continuous_config_t cfg = {};
  cfg.pattern_num = 5;
  cfg.adc_pattern = pat;
  cfg.sample_freq_hz = 20400;  // ~4,080 per pin, ~68 per mains cycle
  cfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  cfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
  if (adc_continuous_config(adcH, &cfg) != ESP_OK) return false;
  adc_cali_line_fitting_config_t cc = {};
  cc.unit_id = ADC_UNIT_1;
  cc.atten = ADC_ATTEN_DB_12;
  cc.bitwidth = ADC_BITWIDTH_12;
#if CONFIG_IDF_TARGET_ESP32
  cc.default_vref = 1100;
#endif
  if (adc_cali_create_scheme_line_fitting(&cc, &caliH) != ESP_OK) caliH = nullptr;
  return adc_continuous_start(adcH) == ESP_OK;
}

static int rawToMv(int raw) {
  int mv = 0;
  if (caliH && adc_cali_raw_to_voltage(caliH, raw, &mv) == ESP_OK) return mv;
  return raw * 3300 / 4095;  // rough fallback
}
#endif

static int readMvBurst(int pin, int n = 15) {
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

// Averaged reading for the slow inputs, whichever mode is running.
static double readMv(int pin) {
#if USE_ADC_DMA
  if (dmaOk) { int c = chOf(pin); return c >= 0 ? chMv[c] : NAN; }
#endif
  return readMvBurst(pin);
}

// Divider ratios from the resistor settings (sensor mV = pin mV x ratio).
static double acsRatio() { return (net.acs_r_top + net.acs_r_bot) / net.acs_r_bot; }
static double v5Ratio() { return (net.v5_r_top + net.v5_r_bot) / net.v5_r_bot; }

// Current sensor sanity: the ACS712 idles at mid-supply (about 2.5 V at the
// sensor); far off means unplugged, unpowered, or the divider setting is wrong.
static bool acsMeanOk(double meanPinMv) {
  double mv = meanPinMv * acsRatio();
  return mv >= 1650 && mv <= 3450;
}

// ------------------------------------------------------------------ sampler task
struct SecAcc {
  double sumSq = 0, sumV = 0, fastSq = 0;
  int n = 0, bad = 0, nv = 0, fastN = 0;
};

static void perCycle(double a, SecAcc& s, double dt, int cyclesPerSec) {
  if (!isnan(a) && a < 0.06) a = 0;  // noise floor
  bool relay = digitalRead(PIN_RELAY_COMP);
  if (!simActive) startsFeed(ctl.s.current_sensor ? a : NAN, relay, dt);
  if (isnan(a)) s.bad++; else { s.sumSq += a * a; s.n++; s.fastSq += a * a; s.fastN++; }
  // 10 Hz into the black box
  static int fastCount = 0;
  if (++fastCount >= cyclesPerSec / 10) {
    fastCount = 0;
    double fa = s.fastN ? sqrt(s.fastSq / s.fastN) : NAN;
    double v = ctl.s.v5_sensor ? readMv(PIN_V5) * v5Ratio() / 1000.0 : NAN;
    if (!isnan(v)) { s.sumV += v; s.nv++; }
    bbFast(amps20(fa), v25(v), relayBits());
    s.fastSq = 0; s.fastN = 0;
  }
  if (s.n + s.bad >= cyclesPerSec) {  // one second's worth
    ampsSec = s.bad > s.n ? NAN : sqrt(s.sumSq / (s.n ? s.n : 1));
    v5Sec = s.nv ? s.sumV / s.nv : NAN;
    s = SecAcc();
  }
}

#if USE_ADC_DMA
static void samplerDma() {
  static uint8_t buf[256];
  const int cCur = chOf(PIN_CURRENT);
  SecAcc acc;
  // Per-cycle RMS over the current channel. Samples per cycle are measured, not
  // assumed, since the ESP32's DMA rate isn't exact.
  double cyc[96];
  int nc = 0, perCycle_n = 68, rateCount = 0;
  uint32_t rateT0 = millis();
  double slowSum[8] = {0}; int slowN[8] = {0};
  uint32_t slowT0 = millis();
  for (;;) {
    bbBeat(TK_SAMPLER);
    uint32_t got = 0;
    esp_err_t e = adc_continuous_read(adcH, buf, sizeof buf, &got, 100);
    if (e != ESP_OK) continue;  // timeout: try again (heartbeat still beats)
    for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= got; i += SOC_ADC_DIGI_RESULT_BYTES) {
      adc_digi_output_data_t* p = (adc_digi_output_data_t*)&buf[i];
      int ch = p->type1.channel, raw = p->type1.data;
      if (ch < 0 || ch > 7) continue;
      int mv = rawToMv(raw);
      if (ch == cCur) {
        rateCount++;
        if (nc < 96) cyc[nc++] = mv;
        if (nc >= perCycle_n) {
          double mean = 0;
          for (int k = 0; k < nc; k++) mean += cyc[k];
          mean /= nc;
          double a = NAN;
          if (acsMeanOk(mean)) {
            double sq = 0;
            for (int k = 0; k < nc; k++) { double d = (cyc[k] - mean) * acsRatio(); sq += d * d; }
            a = sqrt(sq / nc) / ACS_MV_PER_A;
          }
          if (simActive) a = simAmps;
          perCycle(ctl.s.current_sensor || simActive ? a : NAN, acc, 1.0 / 60, 60);
          nc = 0;
        }
      } else {
        slowSum[ch] += mv; slowN[ch]++;
      }
    }
    uint32_t now = millis();
    if (now - slowT0 >= 100) {
      for (int c = 0; c < 8; c++) { if (slowN[c]) chMv[c] = slowSum[c] / slowN[c]; slowSum[c] = 0; slowN[c] = 0; }
      slowT0 = now;
    }
    if (now - rateT0 >= 2000) {  // re-measure samples per mains cycle
      int pc = (int)lround(rateCount * 1000.0 / (now - rateT0) / 60.0);
      if (pc >= 20 && pc <= 96) perCycle_n = pc;
      rateCount = 0; rateT0 = now;
    }
  }
}
#endif

// One mains cycle of current (34 samples over ~17 ms), RMS around its own average.
static double cycleRmsBurst() {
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
  if (!acsMeanOk(mean)) return NAN;  // sensor unplugged / ribbon broken
  double sq = 0;
  for (int i = 0; i < N; i++) { double d = (buf[i] - mean) * acsRatio(); sq += d * d; }
  return sqrt(sq / N) / ACS_MV_PER_A;
}

static void samplerBurst() {
  TickType_t last = xTaskGetTickCount();
  SecAcc acc;
  for (;;) {
    bbBeat(TK_SAMPLER);
    double a = simActive ? simAmps : (ctl.s.current_sensor ? cycleRmsBurst() : NAN);
    perCycle(a, acc, 0.1, 10);  // one "cycle" every 100 ms; start monitor runs in low-res mode
    vTaskDelayUntil(&last, pdMS_TO_TICKS(100));
  }
}

static void samplerTask(void*) {
  bbRegisterTask(TK_SAMPLER, xTaskGetCurrentTaskHandle());
#if USE_ADC_DMA
  if (dmaOk) samplerDma();
#endif
  samplerBurst();
}

void hwBegin() {
  pinMode(PIN_RELAY_COMP, OUTPUT);
  pinMode(PIN_RELAY_HEAT, OUTPUT);
  hwAllOff();
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(0, INPUT_PULLUP);  // BOOT button, also opens the WiFi setup network when held
#if USE_ADC_DMA
  dmaOk = dmaBegin();
  if (!dmaOk)
#endif
  {
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_THERM_CAB, ADC_11db);
    analogSetPinAttenuation(PIN_THERM_EVAP, ADC_11db);
    analogSetPinAttenuation(PIN_CURRENT, ADC_11db);
    analogSetPinAttenuation(PIN_HALL, ADC_11db);
    analogSetPinAttenuation(PIN_V5, ADC_11db);
  }
#if USE_DS18B20
  ds.begin();
  ds.setResolution(11);
  ds.setWaitForConversion(false);
  ds.requestTemperatures();
  dsRequested = millis();
#endif
}

bool hwFastAdc() {
#if USE_ADC_DMA
  return dmaOk;
#else
  return false;
#endif
}

void hwStartSampler() {
  // Core 0 alongside WiFi. In DMA mode it sleeps waiting for data; in burst
  // mode it only needs ~17 ms of every 100.
  xTaskCreatePinnedToCore(samplerTask, "sampler", 4096, nullptr, 2, nullptr, 0);
}

// Spike filter: median of the last 5 one-second readings. Brief blips (WiFi
// transmit bursts sagging the 3.3 V rail, noise on the ribbon) are dropped
// instead of averaged in; a real change shows up ~2 s later.
struct Median5 {
  double v[5];
  int n = 0, i = 0;
  double add(double x) {
    v[i] = x; i = (i + 1) % 5;
    if (n < 5) n++;
    double t[5];
    for (int k = 0; k < n; k++) t[k] = v[k];
    for (int a = 1; a < n; a++) {  // tiny insertion sort
      double y = t[a]; int b = a - 1;
      while (b >= 0 && t[b] > y) { t[b + 1] = t[b]; b--; }
      t[b + 1] = y;
    }
    return t[n / 2];
  }
  void reset() { n = 0; i = 0; }
};
static Median5 medCab, medEvap;

static double readTherm(int pin, const fc::ThermCal& c, double& r_out, Median5& med) {
  double mv = readMv(pin);
  r_out = NAN;
  if (isnan(mv) || mv > THERM_OPEN_MV || mv < THERM_SHORT_MV) { med.reset(); return NAN; }  // disconnected / shorted: report now
  double r = med.add(fc::thermResistance(mv, VREF_MV, net.div_r));
  r_out = r;
  return fc::thermTempF(r, c);
}

void hwRead(fc::Inputs& in) {
  double rc, re, hm = NAN;
  in.cab_f = readTherm(PIN_THERM_CAB, cal.cab, rc, medCab);
  in.evap_f = readTherm(PIN_THERM_EVAP, cal.evap, re, medEvap);
  // A sensor that's turned off in settings shows as "--" everywhere (screen,
  // app, history) instead of whatever its pin floats to. Resistance is still
  // kept so it can be calibrated before it's turned on.
  if (!ctl.s.cab_sensor) in.cab_f = NAN;
  if (!ctl.s.evap_sensor) in.evap_f = NAN;
  in.amps = ampsSec;
  in.v5 = v5Sec;
  in.door = -1;
  if (ctl.s.door_sensor) {
    hm = readMv(PIN_HALL);
    uint32_t now = millis();
    double dt = doorLastMs ? (now - doorLastMs) / 1000.0 : 1.0;
    doorLastMs = now;
    in.door = (int8_t)doorSensor.update(hm, cal.door_closed_mv, cal.door_ajar_mv, dt);
  }
  in.comp_health = startsHealth();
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
  live.door_frac = ctl.s.door_sensor ? doorSensor.fraction() : NAN;
}
