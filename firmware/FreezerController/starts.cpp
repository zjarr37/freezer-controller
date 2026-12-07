// Compressor start log + health. The start monitor itself (src/core/health.h)
// is fed one current value per mains cycle by the sampler task; this file
// keeps the records, daily summaries for the long-term chart, and saves them.
#include "app.h"
#include <LittleFS.h>

static const uint32_t S_MAGIC = 0x46525331;  // "FRS1"
static const int REC_LEN = 150;   // individual starts (~a week; daily summaries keep the long view)
static const int DAY_LEN = 365;   // daily summaries (a year)

struct DaySum { uint32_t day; uint16_t n, fails, ms_avg, ms_max, peak_ca, run_ca; };
struct DayAcc { uint32_t day = 0, n = 0, fails = 0, ms_max = 0; double ms = 0, peak = 0, run = 0; };

static fc::StartMonitor mon;           // touched only by the feeding task
static fc::HealthLearn learnCopy;      // copy for readers (under Lock)
static double watchCopy = 0;
static volatile int8_t healthCache = -1;
static fc::StartRec* recs = nullptr;
static int rec_head = 0, rec_count = 0;
static DaySum* days = nullptr;
static int day_head = 0, day_count = 0;
static DayAcc dacc;
static bool dirty = false;
// Changes from other tasks are applied by the feeding task, so the monitor is never touched from two places.
static volatile bool resetReq = false, restoreReq = false;
static fc::HealthLearn restoreVal;

bool startsBegin() {
  recs = (fc::StartRec*)calloc(REC_LEN, sizeof(fc::StartRec));
  days = (DaySum*)calloc(DAY_LEN, sizeof(DaySum));
  return recs && days;
}

static void closeDay() {
  if (!dacc.n && !dacc.fails) return;
  DaySum d;
  d.day = dacc.day;
  d.n = dacc.n > 65535 ? 65535 : dacc.n;
  d.fails = dacc.fails > 65535 ? 65535 : dacc.fails;
  d.ms_avg = dacc.n ? (uint16_t)lround(dacc.ms / dacc.n) : 0;
  d.ms_max = dacc.ms_max > 65535 ? 65535 : dacc.ms_max;
  d.peak_ca = dacc.n ? (uint16_t)lround(dacc.peak / dacc.n) : 0;
  d.run_ca = dacc.n ? (uint16_t)lround(dacc.run / dacc.n) : 0;
  days[day_head] = d;
  day_head = (day_head + 1) % DAY_LEN;
  if (day_count < DAY_LEN) day_count++;
}

static void record(fc::StartRec r) {
  Lock l;
  r.t = eventTime();
  recs[rec_head] = r;
  rec_head = (rec_head + 1) % REC_LEN;
  if (rec_count < REC_LEN) rec_count++;
  uint32_t day = timeValid() ? r.t / 86400 : 0;
  if (day && day != dacc.day) { closeDay(); dacc = DayAcc(); dacc.day = day; }
  if (r.flags & fc::SF_FAILED) dacc.fails++;
  else {
    dacc.n++; dacc.ms += r.start_ms; dacc.peak += r.peak_ca; dacc.run += r.run_ca;
    if (r.start_ms > dacc.ms_max) dacc.ms_max = r.start_ms;
  }
  learnCopy = mon.L;
  watchCopy = mon.watchMs();
  dirty = true;
  if (r.flags & fc::SF_FAILED) addEvent(EV_ALERT, "Compressor failed to start (%.1f A for %.1f s)", r.peak_ca / 100.0, r.start_ms / 1000.0);
}

// From the sampler (or the sim loop). dt = seconds per sample.
void startsFeed(double amps, bool relay, double dt) {
  if (!recs) return;
  mon.stall_a = ctl.s.stall_a;
  if (resetReq) { resetReq = false; mon.L = fc::HealthLearn(); Lock l; learnCopy = mon.L; dirty = true; }
  if (restoreReq) {
    restoreReq = false;
    Lock l;
    const fc::HealthLearn& in = restoreVal;
    mon.L.n = in.n; mon.L.base_ms = in.base_ms; mon.L.base_peak = in.base_peak; mon.L.base_run = in.base_run;
    mon.L.base_sd_ms = in.base_sd_ms; mon.L.base_m2 = in.n > 1 ? in.base_sd_ms * in.base_sd_ms * (in.n - 1) : 0;
    mon.L.rec_ms = in.rec_ms; mon.L.rec_peak = in.rec_peak; mon.L.rec_run = in.rec_run;
    learnCopy = mon.L; dirty = true;
  }
  if (!ctl.s.current_sensor) { healthCache = -1; return; }
  if (mon.sample(amps, relay, dt)) record(mon.last());
  healthCache = (int8_t)mon.health();
}

int8_t startsHealth() { return healthCache; }

void startsReset() {
  // e.g. after replacing the start relay: learn "normal" again
  resetReq = true;
  healthCache = -1;
  addEvent(EV_INFO, "Compressor start health reset; relearning");
}

void startsStateJson(JsonOut& o) {
  Lock l;
  const fc::HealthLearn& L = learnCopy;
  int h = healthCache;
  char b[260];
  int n = snprintf(b, sizeof b, "{\"h\":%d,\"n\":%lu,\"learn_n\":%lu,\"base_ms\":%.0f,\"sd_ms\":%.0f,\"watch_ms\":%.0f,\"rec_ms\":%.0f,"
                   "\"base_run\":%.2f,\"rec_run\":%.2f,\"fails\":%lu}",
                   h, (unsigned long)L.n, (unsigned long)fc::StartMonitor::LEARN_N, L.base_ms, L.base_sd_ms, watchCopy, L.rec_ms,
                   L.base_run, L.rec_run, (unsigned long)L.fails);
  o.write(b, n);
}

void startsJson(JsonOut& o) {
  o.str("{\"health\":");
  startsStateJson(o);
  {
    Lock l;
    char b[96];
    int n = snprintf(b, sizeof b, ",\"base_peak\":%.2f,\"rec_peak\":%.2f,\"lowres\":%s", learnCopy.base_peak, learnCopy.rec_peak,
                     USE_ADC_DMA ? "false" : "true");
    o.write(b, n);
  }
  o.str(",\"recent\":[");
  for (int j = 0; j < 100; j += 20) {
    char b[20 * 48];
    int len = 0;
    {
      Lock l;
      int nrec = rec_count < 100 ? rec_count : 100;
      for (int q = j; q < j + 20 && q < nrec; q++) {
        const fc::StartRec& r = recs[(rec_head - nrec + q + 2 * REC_LEN) % REC_LEN];
        len += snprintf(b + len, sizeof b - len, "%s[%lu,%u,%u,%u,%u,%u]", q ? "," : "", (unsigned long)r.t, r.peak_ca,
                        r.start_ms, r.avg_ca, r.run_ca, r.flags);
      }
    }
    o.write(b, len);
  }
  o.str("],\"daily\":[");
  for (int j = 0; j <= DAY_LEN; j += 20) {
    char b[20 * 56];
    int len = 0;
    {
      Lock l;
      int total = day_count + 1;  // + today
      for (int q = j; q < j + 20 && q < total; q++) {
        DaySum d;
        if (q < day_count) d = days[(day_head - day_count + q + 2 * DAY_LEN) % DAY_LEN];
        else {
          if (!dacc.n && !dacc.fails) continue;
          d.day = dacc.day; d.n = dacc.n; d.fails = dacc.fails;
          d.ms_avg = dacc.n ? lround(dacc.ms / dacc.n) : 0; d.ms_max = dacc.ms_max;
          d.peak_ca = dacc.n ? lround(dacc.peak / dacc.n) : 0; d.run_ca = dacc.n ? lround(dacc.run / dacc.n) : 0;
        }
        len += snprintf(b + len, sizeof b - len, "%s[%lu,%u,%u,%u,%u,%u,%u]", q ? "," : "", (unsigned long)d.day, d.n,
                        d.fails, d.ms_avg, d.ms_max, d.peak_ca, d.run_ca);
      }
    }
    if (len) o.write(b, len);
  }
  o.str("]}");
}

// Learned state goes into the backup too.
void startsLearnJson(JsonOut& o) {
  Lock l;
  const fc::HealthLearn& L = learnCopy;
  char b[260];
  int n = snprintf(b, sizeof b,
                   "{\"n\":%lu,\"base_ms\":%.1f,\"base_sd_ms\":%.1f,\"base_peak\":%.3f,\"base_run\":%.3f,\"rec_ms\":%.1f,\"rec_peak\":%.3f,\"rec_run\":%.3f}",
                   (unsigned long)L.n, L.base_ms, L.base_sd_ms, L.base_peak, L.base_run, L.rec_ms, L.rec_peak, L.rec_run);
  o.write(b, n);
}
void startsRestoreLearn(const fc::HealthLearn& in) {
  restoreVal = in;
  restoreReq = true;
}

void startsSave() {
  if (simActive || !recs || !dirty) return;
  File f = LittleFS.open("/starts.bin", "w");
  if (!f) return;
  Lock l;
  int32_t hdr[5] = {(int32_t)S_MAGIC, rec_head, rec_count, day_head, day_count};
  f.write((const uint8_t*)hdr, sizeof hdr);
  f.write((const uint8_t*)&mon.L, sizeof mon.L);
  f.write((const uint8_t*)&dacc, sizeof dacc);
  f.write((const uint8_t*)recs, sizeof(fc::StartRec) * REC_LEN);
  f.write((const uint8_t*)days, sizeof(DaySum) * DAY_LEN);
  f.close();
  dirty = false;
}

void startsLoad() {
  if (!recs) return;
  File f = LittleFS.open("/starts.bin", "r");
  if (!f) return;
  size_t want = 5 * 4 + sizeof(fc::HealthLearn) + sizeof(DayAcc) + sizeof(fc::StartRec) * REC_LEN + sizeof(DaySum) * DAY_LEN;
  int32_t hdr[5];
  if (f.size() == want && f.read((uint8_t*)hdr, sizeof hdr) == sizeof hdr && hdr[0] == (int32_t)S_MAGIC &&
      hdr[1] >= 0 && hdr[1] < REC_LEN && hdr[2] >= 0 && hdr[2] <= REC_LEN && hdr[3] >= 0 && hdr[3] < DAY_LEN &&
      hdr[4] >= 0 && hdr[4] <= DAY_LEN) {
    f.read((uint8_t*)&mon.L, sizeof mon.L);
    f.read((uint8_t*)&dacc, sizeof dacc);
    f.read((uint8_t*)recs, sizeof(fc::StartRec) * REC_LEN);
    f.read((uint8_t*)days, sizeof(DaySum) * DAY_LEN);
    rec_head = hdr[1]; rec_count = hdr[2]; day_head = hdr[3]; day_count = hdr[4];
    mon.L.since_fail_s = 1e9;  // don't stay "Bad" forever across reboots
    learnCopy = mon.L;
    watchCopy = mon.watchMs();
    healthCache = (int8_t)mon.health();
  }
  f.close();
}
