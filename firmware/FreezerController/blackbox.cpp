// Crash black box. Lives in RTC memory, which keeps its contents through a
// crash, watchdog reset or brownout (not a full power loss). After such a
// reset, the recording is copied out and saved to flash so the app can show
// what happened right before. Also counts crashes in a row for safe mode.
#include "app.h"
#include <LittleFS.h>
#include <esp_attr.h>
#include <functional>

static const uint32_t BB_MAGIC = 0xB1ACB0C5;
static const int BB_SEC = 600;   // 10 min at 1 s
static const int BB_FAST = 300;  // 30 s at 10 Hz

struct BBSec { int16_t cab10, evap10; uint8_t amps20, bits; };  // bits: comp, heat, test, door(2), state(3)
struct BBFast { uint8_t amps20, v5, bits; };                      // v5 in 25 mV steps; bits: comp pin, heat pin
struct BBSnap {
  uint32_t uptime_s, epoch, state_s, alerts, heap_min, net_ms, snap_ms;
  uint32_t hb[TK_COUNT];
  uint16_t stack_free[TK_COUNT];
  float def_h;
  uint8_t net_act, state, test;
  int8_t rssi;
};
struct BlackBox {
  uint32_t magic;
  uint8_t streak, recovered, pad1, pad2;
  uint16_t sec_head, sec_count, fast_head, fast_count;
  BBSec s[BB_SEC];
  BBFast f[BB_FAST];
  BBSnap snap;
};

static_assert(sizeof(BlackBox) < 7000, "black box must fit in 8 KB RTC slow memory");
RTC_NOINIT_ATTR static BlackBox bb;   // survives resets; garbage after power-on
static BlackBox* last = nullptr;      // copy of the recording from before the last crash
static char lastReason[12] = "";
static TaskHandle_t tasks[TK_COUNT] = {nullptr, nullptr, nullptr, nullptr};
static bool recoveredOnce = false;

void bbRegisterTask(TaskId t, TaskHandle_t h) { tasks[t] = h; }

static void saveCrash() {
  if (!last) return;
  File f = LittleFS.open("/crash.bin", "w");
  if (!f) return;
  f.write((const uint8_t*)lastReason, sizeof lastReason);
  f.write((const uint8_t*)last, sizeof(BlackBox));
  f.close();
}

static void loadCrash() {
  File f = LittleFS.open("/crash.bin", "r");
  if (!f) return;
  if (f.size() == sizeof lastReason + sizeof(BlackBox)) {
    last = (BlackBox*)malloc(sizeof(BlackBox));
    if (last) {
      f.read((uint8_t*)lastReason, sizeof lastReason);
      f.read((uint8_t*)last, sizeof(BlackBox));
      lastReason[sizeof lastReason - 1] = 0;
      if (last->magic != BB_MAGIC) { free(last); last = nullptr; }
    }
  }
  f.close();
}

void bbBoot(const char* reason) {
  bool valid = bb.magic == BB_MAGIC && bb.sec_count <= BB_SEC && bb.fast_count <= BB_FAST;
  bool bug = !strcmp(reason, "panic") || !strcmp(reason, "watchdog");
  bool crashy = bug || !strcmp(reason, "brownout");
  if (!valid) {
    memset(&bb, 0, sizeof bb);
    bb.magic = BB_MAGIC;
  } else {
    if (crashy && bb.sec_count > 0) {
      last = (BlackBox*)malloc(sizeof(BlackBox));
      if (last) {
        memcpy(last, &bb, sizeof(BlackBox));
        strlcpy(lastReason, reason, sizeof lastReason);
        saveCrash();
      }
    }
    if (bug) bb.streak++;          // brownouts are power problems, not bugs
    recoveredOnce = bb.recovered;
    bb.recovered = 0;
  }
  bb.sec_head = bb.sec_count = bb.fast_head = bb.fast_count = 0;
  memset(&bb.snap, 0, sizeof bb.snap);
  if (!last) loadCrash();          // an older crash record that hasn't been dismissed
}

uint8_t bbStreak() { return bb.streak; }
void bbStable() { bb.streak = 0; }
bool bbRecovered() { bool r = recoveredOnce; recoveredOnce = false; return r; }
void bbLeaveSafeMode() { bb.streak = SAFE_MODE_CRASHES - 1; bb.recovered = 1; }
bool bbHave() { return last != nullptr; }
const char* bbReason() { return last ? lastReason : ""; }

void bbClear() {
  if (last) { free(last); last = nullptr; }
  LittleFS.remove("/crash.bin");
}

void bbSecond(const Sample& s) {
  BBSec p;
  p.cab10 = isnan(s.cab) ? INT16_MIN : (int16_t)lround(s.cab * 10);
  p.evap10 = isnan(s.evap) ? INT16_MIN : (int16_t)lround(s.evap * 10);
  p.amps20 = isnan(s.amps) ? 255 : (uint8_t)(s.amps * 20 > 254 ? 254 : lround(s.amps * 20));
  uint8_t door = s.door == 1 ? 1 : s.door == 0 ? 0 : 2;
  uint8_t st = s.outage ? 7 : (s.st & 7);
  p.bits = (s.comp ? 1 : 0) | (s.heat ? 2 : 0) | (s.test ? 4 : 0) | (door << 3) | (st << 5);
  bb.s[bb.sec_head] = p;
  bb.sec_head = (bb.sec_head + 1) % BB_SEC;
  if (bb.sec_count < BB_SEC) bb.sec_count++;
}

void bbFast(uint8_t amps20, uint8_t v5_25mv, uint8_t bits) {
  bb.f[bb.fast_head] = {amps20, v5_25mv, bits};
  bb.fast_head = (bb.fast_head + 1) % BB_FAST;
  if (bb.fast_count < BB_FAST) bb.fast_count++;
}

void bbBeat(TaskId t) { bb.snap.hb[t] = millis(); }
void bbNet(NetAct a) { bb.snap.net_act = a; bb.snap.net_ms = millis(); }

void bbSnapshot() {
  BBSnap& n = bb.snap;
  n.snap_ms = millis();
  n.uptime_s = (uint32_t)(uptimeMs() / 1000);
  n.epoch = nowEpoch();
  n.state = ctl.state();
  n.state_s = ctl.stateSeconds();
  n.alerts = ctl.alertMask();
  n.def_h = ctl.hoursToDefrost();
  n.test = ctl.baselineTest();
  n.heap_min = ESP.getMinFreeHeap();
  n.rssi = (int8_t)wifiRssi;
  for (int i = 0; i < TK_COUNT; i++)
    n.stack_free[i] = tasks[i] ? (uint16_t)uxTaskGetStackHighWaterMark(tasks[i]) : 0;
}

static void arr(JsonOut& o, const char* k, int n, int head, int len, std::function<String(int)> f, bool comma = true) {
  o.str("\""); o.str(k); o.str("\":[");
  int start = (head - n + len) % len;
  for (int i = 0; i < n; i++) { if (i) o.str(","); o.str(f((start + i) % len).c_str()); }
  o.str("]");
  if (comma) o.str(",");
}

// Streamed in pieces (the 10 minutes of seconds would be ~14 KB as one string).
void bbJson(JsonOut& o) {
  if (!last) { o.str("{\"have\":false}"); return; }
  const BlackBox& b = *last;
  const BBSnap& n = b.snap;
  String h = "{\"have\":true,\"reason\":\"" + String(lastReason) + "\",\"t\":" +
      (n.epoch ? String((double)n.epoch * 1000.0, 0) : String("0")) + ",\"s\":{";
  o.str(h.c_str());
  auto T = [](int16_t v) { return v == INT16_MIN ? String("null") : String(v / 10.0, 1); };
  arr(o, "cab", b.sec_count, b.sec_head, BB_SEC, [&](int i) { return T(b.s[i].cab10); });
  arr(o, "evap", b.sec_count, b.sec_head, BB_SEC, [&](int i) { return T(b.s[i].evap10); });
  arr(o, "amps", b.sec_count, b.sec_head, BB_SEC, [&](int i) { return b.s[i].amps20 == 255 ? String("null") : String(b.s[i].amps20 / 20.0, 2); });
  arr(o, "st", b.sec_count, b.sec_head, BB_SEC, [&](int i) { int st = b.s[i].bits >> 5; return String(st == 7 ? 9 : st); });
  arr(o, "comp", b.sec_count, b.sec_head, BB_SEC, [&](int i) { return String(b.s[i].bits & 1); });
  arr(o, "heat", b.sec_count, b.sec_head, BB_SEC, [&](int i) { return String((b.s[i].bits >> 1) & 1); });
  arr(o, "door", b.sec_count, b.sec_head, BB_SEC, [&](int i) { int d = (b.s[i].bits >> 3) & 3; return String(d == 2 ? -1 : d); }, false);
  o.str("},\"f\":{");
  arr(o, "amps", b.fast_count, b.fast_head, BB_FAST, [&](int i) { return b.f[i].amps20 == 255 ? String("null") : String(b.f[i].amps20 / 20.0, 2); });
  arr(o, "v5", b.fast_count, b.fast_head, BB_FAST, [&](int i) { return b.f[i].v5 ? String(b.f[i].v5 * 0.025, 2) : String("null"); });
  arr(o, "comp", b.fast_count, b.fast_head, BB_FAST, [&](int i) { return String(b.f[i].bits & 1); });
  arr(o, "heat", b.fast_count, b.fast_head, BB_FAST, [&](int i) { return String((b.f[i].bits >> 1) & 1); }, false);
  String s;
  s += "},\"snap\":{";

  static const char* TN[TK_COUNT] = {"control", "network", "web/display", "sampler"};
  int worst = -1;
  uint32_t worstAge = 0;
  for (int i = 0; i < TK_COUNT; i++) {
    if (!n.hb[i]) continue;
    uint32_t age = n.snap_ms - n.hb[i];
    if (age > worstAge) { worstAge = age; worst = i; }
  }
  String lastTask = worst < 0 ? String("--")
                    : String(TN[worst]) + " (quiet for " + String(worstAge / 1000.0, 1) + " s before reset)";
  static const char* NA[] = {"idle", "serving the web app", "sending a phone alert", "checking for phone commands",
                             "heartbeat ping", "WiFi reconnect"};
  String netLast = String(NA[n.net_act < 6 ? n.net_act : 0]) + ", " + String((n.snap_ms - n.net_ms) / 1000.0, 1) + " s before reset";
  s += "\"state\":\"" + String(fc::stateName((fc::State)n.state)) + "\",\"state_s\":" + String(n.state_s) + ",\"alerts\":[";
  bool first = true;
  for (int i = 0; i < fc::AL_COUNT; i++) if (n.alerts & (1u << i)) {
    if (!first) s += ',';
    s += '"'; s += fc::alertCode((fc::Alert)i); s += '"';
    first = false;
  }
  s += "],\"def_h\":" + String(n.def_h, 2) + ",\"uptime_s\":" + String(n.uptime_s) +
       ",\"last_task\":\"" + lastTask + "\",\"net_last\":\"" + netLast + "\",\"heap_min_kb\":" +
       String(n.heap_min / 1024) + ",\"stack_kb\":{\"control\":" + String(n.stack_free[0] / 1024.0, 1) +
       ",\"net\":" + String(n.stack_free[1] / 1024.0, 1) + ",\"loop\":" + String(n.stack_free[2] / 1024.0, 1) +
       ",\"sampler\":" + String(n.stack_free[3] / 1024.0, 1) + "},\"rssi\":" + String(n.rssi) +
       ",\"test\":" + String(n.test ? "true" : "false") + ",\"fw\":\"" FW_VERSION "\"}}";
  o.str(s.c_str());
}
