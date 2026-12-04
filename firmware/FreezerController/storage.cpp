// Settings, persistent counters, history and event log.
#include "app.h"
#include <Preferences.h>
#include <LittleFS.h>
#include <stdarg.h>

static Preferences prefs;
static bool fsOk = false;
static const uint32_t HIST_MAGIC = 0x46524831;  // "FRH1"
static const uint32_t EV_MAGIC = 0x46524531;

struct PersistBlob {
  fc::Persist p;
  uint32_t last_seen;  // epoch of last save, for "power was out N minutes"
};

void storageBegin() {
  prefs.begin("fc", false);
  fsOk = LittleFS.begin(true);  // formats on first use
}

template <typename T>
static bool getBlob(const char* key, T& out) {
  if (prefs.getBytesLength(key) != sizeof(T)) return false;
  return prefs.getBytes(key, &out, sizeof(T)) == sizeof(T);
}

void loadSettings() {
  fc::Settings s;
  if (getBlob("core", s)) ctl.s = s;
  NetSettings n;
  if (getBlob("net", n)) net = n;
  CalData c;
  if (getBlob("cal", c)) cal = c;
}

void saveSettings() {
  prefs.putBytes("core", &ctl.s, sizeof(ctl.s));
  prefs.putBytes("net", &net, sizeof(net));
  prefs.putBytes("cal", &cal, sizeof(cal));
}

void savePersist() {
  PersistBlob b;
  {
    Lock l;
    b.p = ctl.persist();
  }
  b.last_seen = nowEpoch();
  if (simActive) return;  // don't let sim runs overwrite the real counters
  prefs.putBytes("persist", &b, sizeof(b));
}

bool loadPersist(fc::Persist& p, uint32_t& last_seen) {
  PersistBlob b;
  if (!getBlob("persist", b)) return false;
  p = b.p;
  last_seen = b.last_seen;
  return true;
}

void histPush(const HistPt& p) {
  hist[hist_head] = p;
  hist_head = (hist_head + 1) % HIST_LEN;
  if (hist_count < HIST_LEN) hist_count++;
  historyDirty = true;
}

void addEvent(uint8_t kind, const char* fmt, ...) {
  Lock l;
  Event& e = events[ev_head];
  e.t = eventTime();
  e.k = kind;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(e.m, sizeof e.m, fmt, ap);
  va_end(ap);
  ev_head = (ev_head + 1) % EV_LEN;
  if (ev_count < EV_LEN) ev_count++;
  historyDirty = true;
  Serial.printf("[event] %s\n", e.m);
}

// History and events are saved together, at most hourly (flash wear) and
// before a deliberate reboot.
void saveHistory() {
  if (!fsOk || simActive) return;
  File f = LittleFS.open("/hist.bin", "w");
  if (!f) return;
  uint32_t hdr[3];
  {
    Lock l;
    hdr[0] = HIST_MAGIC; hdr[1] = hist_count; hdr[2] = hist_head;
    f.write((const uint8_t*)hdr, sizeof hdr);
    f.write((const uint8_t*)hist, sizeof(HistPt) * HIST_LEN);
  }
  f.close();
  File g = LittleFS.open("/events.bin", "w");
  if (!g) return;
  {
    Lock l;
    hdr[0] = EV_MAGIC; hdr[1] = ev_count; hdr[2] = ev_head;
    g.write((const uint8_t*)hdr, sizeof hdr);
    g.write((const uint8_t*)events, sizeof(Event) * EV_LEN);
  }
  g.close();
  historyDirty = false;
}

void loadHistory() {
  if (!fsOk) return;
  uint32_t hdr[3];
  File f = LittleFS.open("/hist.bin", "r");
  if (f && f.size() == sizeof hdr + sizeof(HistPt) * HIST_LEN) {
    f.read((uint8_t*)hdr, sizeof hdr);
    if (hdr[0] == HIST_MAGIC && hdr[1] <= (uint32_t)HIST_LEN && hdr[2] < (uint32_t)HIST_LEN) {
      f.read((uint8_t*)hist, sizeof(HistPt) * HIST_LEN);
      hist_count = hdr[1];
      hist_head = hdr[2];
    }
  }
  if (f) f.close();
  File g = LittleFS.open("/events.bin", "r");
  if (g && g.size() == sizeof hdr + sizeof(Event) * EV_LEN) {
    g.read((uint8_t*)hdr, sizeof hdr);
    if (hdr[0] == EV_MAGIC && hdr[1] <= (uint32_t)EV_LEN && hdr[2] < (uint32_t)EV_LEN) {
      g.read((uint8_t*)events, sizeof(Event) * EV_LEN);
      ev_count = hdr[1];
      ev_head = hdr[2];
    }
  }
  if (g) g.close();
}
