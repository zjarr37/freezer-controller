// Settings, persistent counters and the event log.
#include "app.h"
#include <Preferences.h>
#include <LittleFS.h>
#include <stdarg.h>

static Preferences prefs;
static bool fsOk = false;
static const uint32_t EV_MAGIC = 0x46524532;

struct PersistBlob {
  fc::Persist p;
  uint32_t last_seen;  // epoch of last save, for "power was out N minutes"
};

void storageBegin() {
  prefs.begin("fc", false);
  // formats on first use; room for 16 open files (history keeps 4 open, plus
  // reads/saves). The default of 10 was too few and opens failed silently.
  fsOk = LittleFS.begin(true, "/littlefs", 16);
}

template <typename T>
static bool getBlob(const char* key, T& out) {
  if (prefs.getBytesLength(key) != sizeof(T)) return false;  // layout changed: use defaults
  return prefs.getBytes(key, &out, sizeof(T)) == sizeof(T);
}

// Settings are stored as JSON by name, so a firmware update that adds a
// setting keeps all the old ones (a raw struct would reset on any change).
void loadSettings() {
  if (prefs.isKey("cfg")) settingsFromJson(prefs.getString("cfg", "{}"));
  else {  // older firmware stored raw structs
    fc::Settings s;
    if (getBlob("core2", s)) ctl.s = s;
  }
  CalData c;
  if (getBlob("cal2", c)) cal = c;
}

void saveSettings() {
  StringOut o;
  settingsToJson(o, true);
  prefs.putString("cfg", o.s);
  prefs.putBytes("cal2", &cal, sizeof(cal));
}

void savePersist() {
  if (simActive) return;  // sim runs never overwrite the real counters
  PersistBlob b;
  {
    Lock l;
    b.p = ctl.persist();
  }
  b.last_seen = nowEpoch();
  prefs.putBytes("persist2", &b, sizeof(b));
}

bool loadPersist(fc::Persist& p, uint32_t& last_seen) {
  PersistBlob b;
  if (!getBlob("persist2", b)) return false;
  p = b.p;
  last_seen = b.last_seen;
  return true;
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

void saveEvents() {
  if (!fsOk || simActive) return;
  File g = LittleFS.open("/events.bin", "w");
  if (!g) return;
  uint32_t hdr[3];
  {
    Lock l;
    hdr[0] = EV_MAGIC; hdr[1] = ev_count; hdr[2] = ev_head;
    g.write((const uint8_t*)hdr, sizeof hdr);
    g.write((const uint8_t*)events, sizeof(Event) * EV_LEN);
  }
  g.close();
}

void loadEvents() {
  if (!fsOk) return;
  uint32_t hdr[3];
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
