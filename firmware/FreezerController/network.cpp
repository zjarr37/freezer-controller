// WiFi, setup portal, web app + API, ntfy alerts/commands, heartbeat.
#include "app.h"
#include "web_ui.h"
#include "src/core/door.h"
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <esp_heap_caps.h>
#include <time.h>

extern uint32_t bootLastSeen;
extern volatile bool simOutageReq;
extern volatile uint32_t simOutageMin;

static WebServer server(80);
static DNSServer dns;
static QueueHandle_t noteQ = nullptr;
static char wifiSsid[33] = "", wifiPass[65] = "";
static uint32_t lastWifiTry = 0;

// ------------------------------------------------------------------ helpers
// Sends a reply in ~1 KB chunks (chunked transfer), so big answers never sit
// in RAM as one string (that slowly fragments memory over weeks).
struct ChunkOut : JsonOut {
  char buf[1024];
  size_t n = 0;
  bool started = false;
  void begin(const char* type = "application/json") {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, type, "");
    started = true;
  }
  void write(const char* s, size_t len) override {
    while (len) {
      size_t k = sizeof buf - n < len ? sizeof buf - n : len;
      memcpy(buf + n, s, k);
      n += k; s += k; len -= k;
      if (n == sizeof buf) flush();
    }
  }
  void flush() { if (n) { server.sendContent(buf, n); n = 0; } }
  void end() { flush(); server.sendContent(""); }
};

static void jnum(String& s, const char* k, double v, int dec = 1, bool comma = true) {
  s += '"'; s += k; s += "\":";
  if (isnan(v) || isinf(v)) s += "null";
  else { char b[24]; snprintf(b, sizeof b, "%.*f", dec, v); s += b; }
  if (comma) s += ',';
}
static void jstr(String& s, const char* k, const char* v, bool comma = true) {
  s += '"'; s += k; s += "\":\"";
  for (const char* p = v; *p; p++) {
    if (*p == '"' || *p == '\\') { s += '\\'; s += *p; }
    else if ((uint8_t)*p < 0x20) s += ' ';
    else s += *p;
  }
  s += '"';
  if (comma) s += ',';
}

// Minimal reader for flat JSON objects: finds "key": value at any depth that
// isn't inside a string. Good enough for our own API and ntfy messages.
static bool jget(const String& body, const char* key, String& out) {
  String pat = String("\"") + key + "\"";
  int from = 0;
  while (true) {
    int i = body.indexOf(pat, from);
    if (i < 0) return false;
    from = i + 1;
    if (i > 0 && body[i - 1] == '\\') continue;
    int c = i + pat.length();
    while (c < (int)body.length() && body[c] == ' ') c++;
    if (c >= (int)body.length() || body[c] != ':') continue;
    c++;
    while (c < (int)body.length() && body[c] == ' ') c++;
    out = "";
    if (body[c] == '"') {
      for (c++; c < (int)body.length() && body[c] != '"'; c++) {
        if (body[c] == '\\' && c + 1 < (int)body.length()) {
          c++;
          char e = body[c];
          out += e == 'n' ? '\n' : e == 't' ? '\t' : e;
        } else out += body[c];
      }
      return true;
    }
    while (c < (int)body.length() && body[c] != ',' && body[c] != '}' && body[c] != ']' && body[c] != '\n') out += body[c++];
    out.trim();
    return true;
  }
}

void notify(const char* title, const char* body, uint8_t prio, const char* tags) {
  if (!noteQ || STAGE < 3 || !net.ntfy_topic[0]) return;
  Note n;
  strlcpy(n.title, title, sizeof n.title);
  strlcpy(n.body, body, sizeof n.body);
  strlcpy(n.tags, tags ? tags : "", sizeof n.tags);
  n.prio = prio;
  xQueueSend(noteQ, &n, 0);  // drop if the queue is full rather than block
}

// ------------------------------------------------------------------ settings
struct Field { const char* k; char t; void* p; double lo, hi; size_t cap; };
static Field FIELDS[] = {
  {"setpoint_f", 'd', &ctl.s.setpoint_f, -20, 20, 0},
  {"diff_f", 'd', &ctl.s.diff_f, 1, 10, 0},
  {"min_off_s", 'u', &ctl.s.min_off_s, 120, 1800, 0},  // never below 2 min: protects the compressor
  {"min_on_s", 'u', &ctl.s.min_on_s, 60, 1800, 0},
  {"startup_delay_s", 'u', &ctl.s.startup_delay_s, 60, 900, 0},
  {"defrost_interval_h", 'd', &ctl.s.defrost_interval_h, 4, 24, 0},
  {"defrost_max_gap_h", 'd', &ctl.s.defrost_max_gap_h, 12, 96, 0},
  {"defrost_end_f", 'd', &ctl.s.defrost_end_f, 35, 70, 0},
  {"defrost_max_min", 'u', &ctl.s.defrost_max_min, 15, 90, 0},
  {"defrost_cont_min", 'u', &ctl.s.defrost_cont_min, 0, 30, 0},
  {"pulse_on_s", 'u', &ctl.s.pulse_on_s, 30, 600, 0},
  {"pulse_off_s", 'u', &ctl.s.pulse_off_s, 0, 600, 0},
  {"drip_min", 'u', &ctl.s.drip_min, 1, 20, 0},
  {"warm_alarm_f", 'd', &ctl.s.warm_alarm_f, 0, 40, 0},
  {"warm_alarm_min", 'u', &ctl.s.warm_alarm_min, 5, 240, 0},
  {"long_run_h", 'd', &ctl.s.long_run_h, 1, 24, 0},
  {"cab_sensor", 'b', &ctl.s.cab_sensor, 0, 1, 0},
  {"evap_sensor", 'b', &ctl.s.evap_sensor, 0, 1, 0},
  {"backup_sensor", 'b', &ctl.s.backup_sensor, 0, 1, 0},
  {"current_sensor", 'b', &ctl.s.current_sensor, 0, 1, 0},
  {"door_sensor", 'b', &ctl.s.door_sensor, 0, 1, 0},
  {"v5_sensor", 'b', &ctl.s.v5_sensor, 0, 1, 0},
  {"door_alarm_min", 'u', &ctl.s.door_alarm_min, 1, 60, 0},
  {"v5_low_v", 'd', &ctl.s.v5_low_v, 4.0, 4.9, 0},
  {"bltest_max_h", 'd', &ctl.s.bltest_max_h, 0, 720, 0},
  {"bltest_hi_f", 'd', &ctl.s.bltest_hi_f, 3, 20, 0},
  {"bltest_lo_f", 'd', &ctl.s.bltest_lo_f, 3, 20, 0},
  {"comp_min_a", 'd', &ctl.s.comp_min_a, 0.1, 3, 0},
  {"comp_max_a", 'd', &ctl.s.comp_max_a, 0.5, 5, 0},
  {"heater_min_a", 'd', &ctl.s.heater_min_a, 0.5, 6, 0},
  {"off_max_a", 'd', &ctl.s.off_max_a, 0.2, 3, 0},
  {"stall_a", 'd', &ctl.s.stall_a, 2, 15, 0},
  {"stall_s", 'u', &ctl.s.stall_s, 1, 20, 0},
  {"fallback_bias", 'd', &ctl.s.fallback_bias, 1, 1.5, 0},
  {"mains_v", 'd', &ctl.s.mains_v, 100, 130, 0},
  {"pf_comp", 'd', &ctl.s.pf_comp, 0.3, 1.0, 0},
  {"kwh_price", 'd', &ctl.s.kwh_price, 0, 2, 0},
  {"ecal_t0", 'd', &ctl.s.ecal_t0, 0, 4.2e9, 0},
  {"ntfy_topic", 's', net.ntfy_topic, 0, 0, sizeof(net.ntfy_topic)},
  {"ntfy_server", 's', net.ntfy_server, 0, 0, sizeof(net.ntfy_server)},
  {"hc_url", 's', net.hc_url, 0, 0, sizeof(net.hc_url)},
  {"bright", 'u', &net.bright, 5, 100, 0},
  {"night_dim", 'b', &net.night_dim, 0, 1, 0},
  {"div_r", 'd', &net.div_r, 1000, 100000, 0},
  {"acs_r_top", 'd', &net.acs_r_top, 0, 200000, 0},
  {"acs_r_bot", 'd', &net.acs_r_bot, 1000, 200000, 0},
  {"v5_r_top", 'd', &net.v5_r_top, 0, 200000, 0},
  {"v5_r_bot", 'd', &net.v5_r_bot, 1000, 200000, 0},
  {"sim_mode", 'b', &net.sim_mode, 0, 1, 0},
  {"sim_speed", 'u', &net.sim_speed, 1, 3600, 0},
  {"backup_ntfy", 'b', &net.backup_ntfy, 0, 1, 0},
  {"use_https", 'b', &net.use_https, 0, 1, 0},
  {"ota_pw", 's', net.ota_pw, 0, 0, sizeof(net.ota_pw)},  // secret: never sent to the app
};
static bool isSecret(const char* k) { return !strcmp(k, "ota_pw"); }
static bool notInBackup(const char* k) { return !strcmp(k, "ota_pw") || !strcmp(k, "ntfy_topic") || !strcmp(k, "hc_url") || !strcmp(k, "sim_mode"); }
static volatile uint32_t settingsChangedMs = 0;

// mode 0: for the app (no secrets, plus "ota_pw_set"); 1: storage (everything); 2: backup (no secrets/topic)
static void fieldsJson(JsonOut& o, int mode) {
  String s = "{";
  Lock l;
  for (auto& f : FIELDS) {
    if (mode == 2 && notInBackup(f.k)) continue;
    if (mode == 0 && isSecret(f.k)) continue;
    switch (f.t) {
      case 'd': jnum(s, f.k, *(double*)f.p, f.p == &ctl.s.ecal_t0 ? 0 : 3); break;
      case 'u': jnum(s, f.k, *(uint32_t*)f.p, 0); break;
      case 'b': s += '"'; s += f.k; s += "\":"; s += *(bool*)f.p ? "true," : "false,"; break;
      case 's': jstr(s, f.k, (const char*)f.p); break;
    }
  }
  if (mode == 0) { s += "\"ota_pw_set\":"; s += net.ota_pw[0] ? "true," : "false,"; }
  s.remove(s.length() - 1);
  s += '}';
  o.str(s.c_str());
}
void settingsToJson(JsonOut& o, bool secrets) { fieldsJson(o, secrets ? 1 : 0); }
static String settingsJson() { StringOut o; fieldsJson(o, 0); return o.s; }

static void setFields(const String& body, bool skipBackupExcluded) {
  Lock l;
  for (auto& f : FIELDS) {
    if (skipBackupExcluded && notInBackup(f.k)) continue;
    String v;
    if (!jget(body, f.k, v)) continue;
    double d = v.toDouble();
    switch (f.t) {
      case 'd': *(double*)f.p = constrain(d, f.lo, f.hi); break;
      case 'u': *(uint32_t*)f.p = (uint32_t)constrain(d, f.lo, f.hi); break;
      case 'b': *(bool*)f.p = (v == "true" || v == "1"); break;
      case 's': strlcpy((char*)f.p, v.c_str(), f.cap); break;
    }
  }
}
void settingsFromJson(const String& body) { setFields(body, false); }

static void applySettings(const String& body) {
  bool simWas = net.sim_mode;
  setFields(body, false);
  saveSettings();
  settingsChangedMs = millis();
  addEvent(EV_INFO, "Settings changed");
  if (net.sim_mode != simWas) {
    addEvent(EV_INFO, net.sim_mode ? "Switching to simulation mode" : "Leaving simulation mode");
    restartReq = true;
  }
}

// ------------------------------------------------------------------ backup
// Settings, calibration, learned baseline and compressor-start "normal".
// Never the WiFi password, ntfy topic, heartbeat URL or update password.
static void backupJson(JsonOut& o) {
  char b[400];
  int n = snprintf(b, sizeof b, "{\"type\":\"freezer-backup\",\"v\":1,\"fw\":\"%s\",\"t\":%lu,\"settings\":", FW_VERSION,
                   (unsigned long)nowEpoch());
  o.write(b, n);
  fieldsJson(o, 2);
  fc::Baseline bl;
  {
    Lock l;
    bl = ctl.baseline();
    n = snprintf(b, sizeof b,
                 ",\"cal\":{\"cab_r25\":%.3f,\"cab_beta\":%.3f,\"evap_r25\":%.3f,\"evap_beta\":%.3f,\"cab_ice_r\":%.3f,"
                 "\"evap_ice_r\":%.3f,\"door_closed_mv\":%.1f,\"door_ajar_mv\":%.1f}",
                 cal.cab.r25, cal.cab.beta, cal.evap.r25, cal.evap.beta, cal.cab_ice_r, cal.evap_ice_r, cal.door_closed_mv, cal.door_ajar_mv);
  }
  o.write(b, n);
  n = snprintf(b, sizeof b, ",\"baseline\":{\"on_s\":%.1f,\"off_s\":%.1f,\"heat_s\":%.1f,\"cycles\":%lu,\"defrosts\":%lu},\"health\":",
               bl.on_s, bl.off_s, bl.heat_s, (unsigned long)bl.cycles, (unsigned long)bl.defrosts);
  o.write(b, n);
  startsLearnJson(o);
  o.str("}");
}

// Returns the substring of the object at "key" (brace matched), or "".
static String jobj(const String& body, const char* key) {
  int i = body.indexOf(String("\"") + key + "\"");
  if (i < 0) return "";
  int a = body.indexOf('{', i);
  if (a < 0) return "";
  int depth = 0;
  bool inStr = false;
  for (int k = a; k < (int)body.length(); k++) {
    char ch = body[k];
    if (inStr) { if (ch == '\\') k++; else if (ch == '"') inStr = false; continue; }
    if (ch == '"') inStr = true;
    else if (ch == '{') depth++;
    else if (ch == '}' && --depth == 0) return body.substring(a, k + 1);
  }
  return "";
}

static bool restoreBackup(const String& body, String& msg) {
  String t;
  if (!jget(body, "type", t) || t != "freezer-backup") { msg = "That isn't a freezer backup file"; return false; }
  String s = jobj(body, "settings"), c = jobj(body, "cal"), bl = jobj(body, "baseline"), h = jobj(body, "health");
  if (s.length()) setFields(s, true);
  auto num = [](const String& src, const char* k, double& out) { String v; if (jget(src, k, v)) { out = v.toDouble(); return true; } return false; };
  int parts = s.length() ? 1 : 0;
  if (c.length()) {
    Lock l;
    double v;
    if (num(c, "cab_r25", v) && v > 100 && v < 1e6) cal.cab.r25 = v;
    if (num(c, "cab_beta", v) && v > 1000 && v < 10000) cal.cab.beta = v;
    if (num(c, "evap_r25", v) && v > 100 && v < 1e6) cal.evap.r25 = v;
    if (num(c, "evap_beta", v) && v > 1000 && v < 10000) cal.evap.beta = v;
    if (num(c, "cab_ice_r", v)) cal.cab_ice_r = v;
    if (num(c, "evap_ice_r", v)) cal.evap_ice_r = v;
    if (num(c, "door_closed_mv", v)) cal.door_closed_mv = v;
    if (num(c, "door_ajar_mv", v)) cal.door_ajar_mv = v;
    parts++;
  }
  if (bl.length()) {
    fc::Baseline b;
    double v;
    if (num(bl, "on_s", v)) b.on_s = v;
    if (num(bl, "off_s", v)) b.off_s = v;
    if (num(bl, "heat_s", v)) b.heat_s = v;
    if (num(bl, "cycles", v)) b.cycles = (uint32_t)v;
    if (num(bl, "defrosts", v)) b.defrosts = (uint32_t)v;
    if (b.on_s > 0 && b.on_s < 20000 && b.off_s >= 0 && b.off_s < 20000) { Lock l; ctl.restoreBaseline(b); parts++; }
  }
  if (h.length()) {
    fc::HealthLearn L;
    double v;
    if (num(h, "n", v)) L.n = (uint32_t)v;
    num(h, "base_ms", L.base_ms); num(h, "base_sd_ms", L.base_sd_ms); num(h, "base_peak", L.base_peak); num(h, "base_run", L.base_run);
    num(h, "rec_ms", L.rec_ms); num(h, "rec_peak", L.rec_peak); num(h, "rec_run", L.rec_run);
    startsRestoreLearn(L);
    parts++;
  }
  saveSettings();
  savePersist();
  addEvent(EV_INFO, "Settings restored from a backup");
  msg = "Restored (settings, calibration, baseline). WiFi, phone topic and passwords were left as they are";
  return parts > 0;
}

// ------------------------------------------------------------------ API
static const char* RESET_NAMES[] = {"poweron", "brownout", "panic", "watchdog", "sw", "other"};

static void handleState() {
  bbNet(NA_WEB);
  String s;
  s.reserve(1400);
  s = "{";
  Lock l;
  jstr(s, "fw", FW_VERSION);
  {
    static uint32_t fwKb = 0, slotKb = 0;  // firmware size vs its slot (room left for WiFi updates)
    if (!slotKb) {
      fwKb = ESP.getSketchSize() / 1024;
      const esp_partition_t* p = esp_ota_get_running_partition();
      slotKb = p ? p->size / 1024 : 0;
    }
    jnum(s, "fw_kb", fwKb, 0); jnum(s, "slot_kb", slotKb, 0);
  }
  s += "\"sim\":"; s += simActive ? "true," : "false,";
  s += "\"demo\":false,\"outage\":false,";
  jnum(s, "speed", net.sim_speed, 0);
  jnum(s, "up", uptimeMs() / 1000.0, 0);
  jnum(s, "time", nowEpoch() * 1000.0, 0);
  if (simActive && timeValid()) {  // history runs on sim time (sim speed x real): give the app a matching clock
    static double base = 0;
    if (!base) base = nowEpoch() - simMs / 1000.0;
    jnum(s, "sim_time", (base + simMs / 1000.0) * 1000.0, 0);
  }
  jstr(s, "st", fc::stateName(ctl.state()));
  jnum(s, "st_s", ctl.stateSeconds(), 0);
  static const char* SRC[] = {"cab", "backup", "baseline"};
  jstr(s, "src", SRC[ctl.source()]);
  jnum(s, "cab", live.cab); jnum(s, "evap", live.evap);
  {  // compressor waits: after-power-up delay and rest after a run
    uint32_t su = ctl.startupLeft(), rest = ctl.compRestLeft();
    jnum(s, "wait_s", su > rest ? su : rest, 0);
    jstr(s, "wait_why", su >= rest ? (su ? "startup" : "") : "rest");
    jnum(s, "rest_s", rest, 0);
  }
  jnum(s, "bak", ctl.s.backup_sensor ? live.bak : NAN);
  jnum(s, "amps", ctl.s.current_sensor ? live.amps : NAN, 2);
  jnum(s, "door", ctl.s.door_sensor ? (double)live.door : NAN, 0);
  jnum(s, "door_opens_24h", ctl.s.door_sensor ? (double)histDoors24h() : NAN, 0);
  jnum(s, "v5", ctl.s.v5_sensor ? live.v5 : NAN, 2);
  jnum(s, "hall_mv", ctl.s.door_sensor ? live.hall_mv : NAN, 0);
  jnum(s, "door_frac", ctl.s.door_sensor ? live.door_frac : NAN, 2);
  s += "\"def_wait\":"; s += ctl.defrostWaiting() ? "true," : "false,";
  s += "\"fast_adc\":"; s += hwFastAdc() ? "true," : "false,";
  s += "\"pf\":"; s += String(ctl.s.pf_comp, 3); s += ",\"mains_v\":"; s += String(ctl.s.mains_v, 0);
  s += ",\"kwh_price\":"; s += String(ctl.s.kwh_price, 3); s += ",\"ecal_t0\":"; s += String(ctl.s.ecal_t0, 0); s += ',';
  if (ctl.s.current_sensor) { StringOut h; startsStateJson(h); s += "\"health\":"; s += h.s; s += ','; }
  else s += "\"health\":null,";
  s += "\"safe\":"; s += safeMode ? "true," : "false,";
  s += "\"bb\":"; s += bbHave() ? "true," : "false,";
  {
    const fc::TestStats& t = ctl.testStats();
    if (!t.active && t.end_reason == fc::TE_NONE) s += "\"test\":null,";
    else {
      static const char* TE[] = {"", "user", "limit", "warm", "cold", "fault", "sensor"};
      s += "\"test\":{\"active\":"; s += t.active ? "true," : "false,";
      jnum(s, "elapsed_s", t.elapsed_s, 0); jnum(s, "limit_s", t.limit_s, 0);
      jnum(s, "avg", t.t_time > 0 ? t.t_sum / t.t_time : NAN);
      jnum(s, "min", t.t_time > 0 ? t.t_min : NAN); jnum(s, "max", t.t_time > 0 ? t.t_max : NAN);
      jnum(s, "out_pct", t.elapsed_s > 0 ? 100 * t.out_band_s / t.elapsed_s : 0, 0);
      jnum(s, "duty_pct", t.elapsed_s > 0 ? 100 * t.comp_on_s / t.elapsed_s : 0, 0);
      jnum(s, "base_duty_pct", 100 * t.base_duty, 0);
      jnum(s, "defrosts", t.defrosts, 0);
      jnum(s, "peak_avg", t.defrosts ? t.def_peak_sum / t.defrosts : NAN, 0);
      jnum(s, "peak_min", t.defrosts ? t.def_peak_min : NAN, 0);
      jstr(s, "end", TE[t.end_reason < 7 ? t.end_reason : 0]);
      jstr(s, "end_alert", t.end_reason == fc::TE_FAULT ? fc::alertCode((fc::Alert)t.end_alert) : "", false);
      s += "},";
    }
  }
  jnum(s, "comp", ctl.outputs().comp, 0); jnum(s, "heat", ctl.outputs().heater, 0);
  jnum(s, "sp", ctl.s.setpoint_f); jnum(s, "diff", ctl.s.diff_f); jnum(s, "warm", ctl.s.warm_alarm_f);
  jnum(s, "def_h", ctl.hoursToDefrost(), 2);
  s += "\"alerts\":[";
  bool first = true;
  for (int i = 0; i < fc::AL_COUNT; i++) {
    if (!ctl.alert((fc::Alert)i)) continue;
    if (!first) s += ',';
    s += '"'; s += fc::alertCode((fc::Alert)i); s += '"';
    first = false;
  }
  s += "],";
  jnum(s, "stalls", ctl.stallCount(), 0);
  const fc::Baseline& b = ctl.baseline();
  s += "\"bl\":{";
  jnum(s, "on", b.on_s / 60); jnum(s, "off", b.off_s / 60); jnum(s, "heat", b.heat_s / 60);
  jnum(s, "n", b.cycles, 0);
  s += "\"ready\":"; s += b.ready() ? "true" : "false";
  s += "},\"net\":{";
  jnum(s, "rssi", wifiUp ? wifiRssi : NAN, 0);
  jstr(s, "ip", ipStr);
  s += "\"ntfy\":"; s += (STAGE >= 3 && net.ntfy_topic[0]) ? "true," : "false,";
  s += "\"hb\":"; s += (STAGE >= 3 && net.hc_url[0]) ? "true" : "false";
  s += "},";
  jstr(s, "reset", resetReason);
  jnum(s, "stage", STAGE, 0, simActive);
  if (simActive) {
    s += "\"model\":{";
    jnum(s, "cab", model.cab_t, 2); jnum(s, "evap", model.evap_t, 2); jnum(s, "frost", model.frost, 2);
    jnum(s, "ambient", model.p.ambient_f, 0); jnum(s, "doors", model.p.doors_per_day, 0, false);
    s += "},\"faults\":{";
    const fc::Faults& f = model.f;
    jnum(s, "cab", f.cab, 0); jnum(s, "evap", f.evap, 0); jnum(s, "backup", f.backup, 0);
    s += "\"backup_present\":"; s += f.backup_present ? "true," : "false,";
    s += "\"current_dead\":"; s += f.current_dead ? "true," : "false,";
    s += "\"heater_open\":"; s += f.heater_open ? "true," : "false,";
    jnum(s, "comp", f.comp, 0);
    s += "\"comp_relay_stuck\":"; s += f.comp_relay_stuck ? "true," : "false,";
    s += "\"heat_relay_stuck\":"; s += f.heat_relay_stuck ? "true," : "false,";
    s += "\"door_stuck_open\":"; s += f.door_stuck_open ? "true," : "false,";
    jnum(s, "door_sensor", f.door_sensor, 0);
    s += "\"v5_sag\":"; s += f.v5_sag ? "true," : "false,";
    jnum(s, "start_slow", f.start_slow, 0, false);
    s += "}";
  }
  s += "}";
  server.send(200, "application/json", s);
}

// /api/history?a=<s ago>&b=<s ago>&n=<points>  (or ?h=<hours> for the last h hours)
static void handleHistory() {
  bbNet(NA_WEB);
  double a = server.hasArg("a") ? server.arg("a").toDouble() : (server.hasArg("h") ? server.arg("h").toDouble() : 24) * 3600;
  double b = server.hasArg("b") ? server.arg("b").toDouble() : 0;
  int n = server.hasArg("n") ? server.arg("n").toInt() : 600;
  ChunkOut o;
  o.begin();
  histQuery(a, b, n, o);
  o.end();
}

static void handleEvents() {
  static const char* K[] = {"info", "state", "alert", "clear"};
  ChunkOut o;
  o.begin();
  o.str("{\"events\":[");
  for (int i = 0; i < EV_LEN; i++) {
    String s;
    {
      Lock l;
      if (i >= ev_count) break;
      const Event& e = events[(ev_head - 1 - i + EV_LEN) % EV_LEN];
      if (i) s += ',';
      s += "{\"t\":";
      s += e.t > 1000000000UL ? String((double)e.t * 1000.0, 0) : String(e.t);
      s += ",\"k\":\""; s += K[e.k < 4 ? e.k : 0]; s += "\",";
      jstr(s, "m", e.m, false);
      s += '}';
    }
    o.str(s.c_str());
  }
  o.str("]}");
  o.end();
}

static void reply(bool ok, const String& msg) {
  String s = "{\"ok\":"; s += ok ? "true," : "false,";
  jstr(s, "msg", msg.c_str(), false);
  s += '}';
  server.send(ok ? 200 : 200, "application/json", s);
}

static bool calibrate(const String& which, int mode, double temp_f, String& msg) {
  fc::ThermCal& c = which == "evap" ? cal.evap : cal.cab;
  double& ice = which == "evap" ? cal.evap_ice_r : cal.cab_ice_r;
  double r = which == "evap" ? live.evap_r : live.cab_r;
  if (mode == 2) { c = fc::ThermCal(); ice = 0; msg = "Calibration reset"; return true; }
  if (simActive) { msg = "Not available in sim mode"; return false; }
  if (isnan(r)) { msg = "Sensor isn't reading"; return false; }
  if (mode == 0) {
    c = fc::thermFitOne(c, r, 32.0);
    ice = r;
    msg = "Set to 32°F. For a second point, compare with a thermometer";
    return true;
  }
  fc::ThermCal two;
  if (ice > 0 && fc::thermFitTwo(ice, 32.0, r, temp_f, two)) { c = two; msg = "Two-point calibration saved"; }
  else { c = fc::thermFitOne(c, r, temp_f); msg = "Offset set (do the ice-water step for a two-point fit)"; }
  return true;
}

static void handleCmd() {
  String body = server.arg("plain"), c, a;
  jget(body, "c", c);
  String msg = "Done";
  bool ok = true;
  auto num = [&](const char* k, double def) { String v; return jget(body, k, v) ? v.toDouble() : def; };
  if (c == "skip_wait") {
    // Ends the startup delay and compressor rest. Second press within 10 s confirms.
    static uint32_t confirmUntil = 0;
    Lock l;
    uint32_t su = ctl.startupLeft(), rest = ctl.compRestLeft();
    if (!su && !rest) { ok = false; msg = "Nothing to skip"; confirmUntil = 0; }
    else if (confirmUntil == 0 || (int32_t)(millis() - confirmUntil) > 0) {
      ok = false;
      msg = String("This skips ") + (su ? "the startup delay" : "") + (su && rest ? " and " : "") + (rest ? "the compressor rest" : "") +
            ". Press again within 10 s to confirm";
      confirmUntil = millis() + 10000;
    } else {
      confirmUntil = 0;
      ctl.cmdSkipWait();
      addEvent(EV_INFO, "Wait skipped from the app");
      msg = "Skipped. The compressor can start whenever it's needed";
    }
  } else if (c == "defrost" || c == "end_defrost" || c == "test_comp" || c == "test_heat" || c == "end_test") {
    Lock l;
    uint32_t secs = (uint32_t)num("s", 10);
    if (c == "defrost") { ok = ctl.cmdDefrost(); msg = ok ? "Defrost starting" : ctl.lastRefusal(); }
    else if (c == "end_defrost") { ok = ctl.cmdEndDefrost(); msg = ok ? "Ending defrost" : ctl.lastRefusal(); }
    else if (c == "test_comp") {
      // Not rested yet: the first press warns, a second press within 10 s runs it anyway.
      static uint32_t confirmUntil = 0;
      uint32_t left = ctl.compRestLeft();
      if (left && (confirmUntil == 0 || (int32_t)(millis() - confirmUntil) > 0)) {
        ok = false;
        msg = "Compressor still needs " + String(left) + " s of rest. Press again within 10 s to start it anyway";
        confirmUntil = millis() + 10000;
      } else {
        confirmUntil = 0;
        ok = ctl.cmdTest(true, false, secs);
        msg = ok ? (left ? "Compressor relay on (rest skipped)" : "Compressor relay on") : ctl.lastRefusal();
      }
    }
    else if (c == "test_heat") { ok = ctl.cmdTest(false, true, secs); msg = ok ? "Heater relay on" : ctl.lastRefusal(); }
    else { ctl.cmdEndTest(); msg = "Test ended"; }
  } else if (c == "bltest_start" || c == "bltest_stop" || c == "bltest_clear") {
    Lock l;
    if (c == "bltest_start") {
      ok = ctl.cmdBaselineTest(true);
      if (ok) {
        msg = String("Baseline test started: ") + (ctl.s.bltest_max_h > 0 ? String(ctl.s.bltest_max_h, 0) + " h" : String("no time limit")) +
              ", ends early if +" + String(ctl.s.bltest_hi_f, 0) + "°F / -" + String(ctl.s.bltest_lo_f, 0) + "°F from target";
      } else msg = ctl.lastRefusal();
    }
    else if (c == "bltest_stop") { ok = ctl.cmdBaselineTest(false); msg = ok ? "Baseline test stopped" : ctl.lastRefusal(); }
    else { ctl.clearTestResult(); msg = "Cleared"; }
  } else if (c == "cal_door_closed" || c == "cal_door_ajar") {
    if (simActive) { ok = false; msg = "Not available in sim mode"; }
    else if (!ctl.s.door_sensor) { ok = false; msg = "Tick 'Door sensor' and save first"; }
    else {
      double mv = live.hall_mv;
      fc::DoorCalCheck r = c == "cal_door_closed" ? fc::DoorSensor::checkClosed(mv) : fc::DoorSensor::checkAjar(cal.door_closed_mv, mv);
      ok = r.ok;
      msg = r.msg;
      if (ok) {
        if (c == "cal_door_closed") cal.door_closed_mv = mv; else cal.door_ajar_mv = mv;
        saveSettings();
        if (cal.door_closed_mv && cal.door_ajar_mv) msg += String(" (") + String(fabs(cal.door_closed_mv - cal.door_ajar_mv), 0) + " mV apart)";
      }
    }
  } else if (c == "health_reset") {
    startsReset(); msg = "Compressor start health will relearn over the next ~30 starts";
  } else if (c == "ecal_start") {
    if (!timeValid() && !simActive) { ok = false; msg = "Needs the clock set (WiFi) first"; }
    else { { Lock l; ctl.s.ecal_t0 = nowEpoch(); } saveSettings(); msg = "Started. Reset the Kill-A-Watt's kWh now, then come back in a day or two"; }
  } else if (c == "ecal_cancel") {
    { Lock l; ctl.s.ecal_t0 = 0; } saveSettings(); msg = "Calibration cancelled";
  } else if (c == "bb_clear") {
    bbClear(); msg = "Black box cleared";
  } else if (c == "crash_test") {
    addEvent(EV_INFO, "Crash test requested");
    reply(true, "Crashing on purpose. Reconnect in about 20 s");
    delay(500);
    hwAllOff();
    abort();  // panic -> reboot -> black box
  } else if (c == "cal_ice" || c == "cal_point" || c == "cal_reset") {
    String which; jget(body, "s", which);
    {
      Lock l;
      ok = calibrate(which, c == "cal_ice" ? 0 : c == "cal_point" ? 1 : 2, num("f", 0), msg);
    }
    if (ok) saveSettings();
  } else if (c == "ntfy_test") {
    ok = net.ntfy_topic[0] && STAGE >= 3;
    if (ok) notify("Freezer", "Test alert. Phone alerts are working.", 3, "white_check_mark");
    msg = ok ? "Test sent" : (STAGE < 3 ? "Phone alerts are off (STAGE < 3)" : "Set a topic first");
  } else if (c == "reboot") {
    restartReq = true; msg = "Rebooting";
  } else if (c.startsWith("sim_")) {
    if (!simActive) { ok = false; msg = "Only in simulation mode"; }
    else {
      Lock l;
      fc::Faults& f = model.f;
      if (c == "sim_speed") { net.sim_speed = constrain((int)num("v", 60), 1, 3600); msg = "Speed set"; }
      else if (c == "sim_door") { model.doorOpen(); msg = "Door opened"; }
      else if (c == "sim_frost") { model.frost += num("v", 0.5); msg = "Frost added"; }
      else if (c == "sim_ambient") { model.p.ambient_f = num("v", 70); msg = "Room temp set"; }
      else if (c == "sim_doors") { model.p.doors_per_day = num("v", 6); msg = "Door openings set"; }
      else if (c == "sim_outage") { simOutageMin = (uint32_t)num("v", 30); simOutageReq = true; msg = "Power cut (simulated)"; }
      else if (c == "sim_clear") { bool bp = f.backup_present; f = fc::Faults(); f.backup_present = bp; msg = "Faults cleared"; }
      else if (c == "sim_reset") { model.reset(); ctl.begin(simMs, nullptr); msg = "Simulation restarted"; }
      else if (c == "sim_fault") {
        String k; jget(body, "k", k);
        int v = (int)num("v", 0);
        if (k == "cab") f.cab = v; else if (k == "evap") f.evap = v; else if (k == "backup") f.backup = v;
        else if (k == "backup_present") { f.backup_present = v; if (v) ctl.s.backup_sensor = true; }
        else if (k == "current_dead") f.current_dead = v; else if (k == "heater_open") f.heater_open = v;
        else if (k == "comp") f.comp = v; else if (k == "comp_relay_stuck") f.comp_relay_stuck = v;
        else if (k == "heat_relay_stuck") f.heat_relay_stuck = v;
        else if (k == "door_stuck_open") f.door_stuck_open = v; else if (k == "door_sensor") f.door_sensor = v;
        else if (k == "v5_sag") f.v5_sag = v; else if (k == "start_slow") f.start_slow = v < 1 ? 1 : v;
        else { ok = false; msg = "Unknown fault"; }
        if (ok) msg = "Fault set";
      } else { ok = false; msg = "Unknown command"; }
    }
  } else { ok = false; msg = "Unknown command"; }
  if (ok && c != "ntfy_test") addEvent(EV_INFO, "Web: %s", c.c_str());
  reply(ok, msg);
}

// ------------------------------------------------------------------ firmware update upload
static bool otaAuth = false;
static String otaErr;
static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaErr = "";
    otaAuth = false;
    if (!net.ota_pw[0]) { otaErr = "Set an update password in Settings first"; return; }
    if (server.arg("pw") != net.ota_pw) { delay(1500); otaErr = "Wrong update password"; return; }  // slow down guessing
    otaAuth = true;
    addEvent(EV_INFO, "Firmware upload started (%s)", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) otaErr = Update.errorString();
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (otaAuth && !otaErr.length() && Update.write(up.buf, up.currentSize) != up.currentSize) otaErr = Update.errorString();
  } else if (up.status == UPLOAD_FILE_END) {
    if (otaAuth && !otaErr.length() && !Update.end(true)) otaErr = Update.errorString();
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    if (otaAuth) Update.abort();
    otaErr = "Upload interrupted";
  }
}

// ------------------------------------------------------------------ WiFi setup portal
static const char SETUP_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>Freezer WiFi</title>
<style>body{font:17px system-ui;margin:0;padding:24px;background:#0a1520;color:#e4edf5}form{max-width:420px;margin:auto}input,button{width:100%;font-size:17px;padding:12px;margin:8px 0 16px;border-radius:10px;border:1px solid #21364b;background:#112131;color:#e4edf5;box-sizing:border-box}button{background:#2f7fd6;border:0;font-weight:600}a{color:#6aa9ec}</style></head>
<body><form method="post" action="/setup"><h2>Freezer WiFi setup</h2><label>Network name<input name="s" autocomplete="off" autocapitalize="off"></label><label>Password<input name="p" type="password"></label><button>Save and connect</button><p>The freezer keeps running while you do this. <a href="/">Open the app</a></p></form></body></html>)HTML";

// The setup network only opens when no home WiFi is saved, or when you hold the
// door-box button (or the board's BOOT button) for 5 s. It closes after 15 min
// once a home network is saved. During a router outage the board just keeps
// retrying your WiFi instead of opening it.
static uint32_t apUntil = 0;
static void startAP() {
  if (apMode) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(SETUP_AP_NAME, SETUP_AP_PASS);
  dns.start(53, "*", WiFi.softAPIP());
  apMode = true;
  addEvent(EV_INFO, "WiFi setup network '%s' started", SETUP_AP_NAME);
}

// ------------------------------------------------------------------ ntfy + heartbeat task
static uint32_t lastPoll = 0, lastBeat = 0;
static String lastId;
static bool bootNoticeSent = false;

// Opens an HTTP(S) request. Plain HTTP by default: each HTTPS connection needs
// ~45 KB of RAM for encryption, which this board can't spare every 20 seconds
// (memory got chopped up until it nearly ran out). The ntfy topic is the only
// secret, and it's low-stakes. 'Use HTTPS' in settings turns encryption back on.
// Also refuses to start if memory is short, rather than risk a crash.
static bool netBegin(HTTPClient& http, WiFiClient& pl, WiFiClientSecure& cl, String url) {
  bool tls = url.startsWith("https://");
  if (tls && !net.use_https) { url = "http://" + url.substring(8); tls = false; }
  size_t big = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  if (big < (tls ? 40000u : 10000u)) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 600000UL) { lastWarn = millis(); addEvent(EV_INFO, "Network send postponed: low memory (%u KB)", (unsigned)(big / 1024)); }
    return false;
  }
  if (tls) { cl.setInsecure(); return http.begin(cl, url); }
  return http.begin(pl, url);
}

static bool postNote(const Note& n) {
  bbNet(NA_NTFY_SEND);
  WiFiClient pl;
  WiFiClientSecure cl;
  HTTPClient http;
  http.setTimeout(6000);
  String url = String(net.ntfy_server) + "/" + net.ntfy_topic;
  if (!netBegin(http, pl, cl, url)) return false;
  http.addHeader("Title", n.title);
  http.addHeader("Priority", String(n.prio));
  if (n.tags[0]) http.addHeader("Tags", n.tags);
  int code = http.POST((uint8_t*)n.body, strlen(n.body));
  http.end();
  bool ok = code >= 200 && code < 300;
  static uint32_t lastErr = 0;
  if (!ok && millis() - lastErr > 300000UL) { lastErr = millis(); addEvent(EV_INFO, "ntfy send failed (HTTP %d)", code); }
  return ok;
}

static String statusText() {
  Lock l;
  char b[200];
  double t = ctl.source() == fc::SRC_BACKUP ? live.bak : live.cab;
  if (ctl.baselineTest()) t = live.cab;
  int n = snprintf(b, sizeof b, "%s for %u min. Cabinet %s°F, evap %.1f°F. Next defrost in %.1f h.",
                   fc::stateName(ctl.state()), (unsigned)(ctl.stateSeconds() / 60),
                   isnan(t) ? "--" : String(t, 1).c_str(), live.evap, ctl.hoursToDefrost());
  String s(b);
  if (ctl.baselineTest()) s += " Baseline test running (" + String(ctl.testStats().elapsed_s / 3600.0, 1) + " h).";
  if (ctl.s.door_sensor && live.door == 1) s += " Door is OPEN.";
  int h = startsHealth();
  if (h >= 1) s += String(" Compressor starts: ") + fc::StartMonitor::healthName(h) + ".";
  uint32_t m = ctl.alertMask();
  if (!m) s += " No problems.";
  else for (int i = 0; i < fc::AL_COUNT; i++) if (m & (1u << i)) { s += " ⚠ "; s += fc::alertText((fc::Alert)i); s += '.'; }
  (void)n;
  return s;
}

static void handlePhoneCommand(String msg) {
  msg.trim();
  msg.toLowerCase();
  String r;
  if (msg == "status" || msg == "?") r = statusText();
  else if (msg == "defrost") { Lock l; r = ctl.cmdDefrost() ? "Defrost starting." : String("Can't: ") + ctl.lastRefusal(); }
  else if (msg == "end defrost") { Lock l; r = ctl.cmdEndDefrost() ? "Ending defrost." : String("Can't: ") + ctl.lastRefusal(); }
  else if (msg == "end test") { Lock l; r = ctl.cmdBaselineTest(false) ? "Baseline test stopped." : String("Can't: ") + ctl.lastRefusal(); }
  else if (msg == "test") { Lock l; const fc::TestStats& t = ctl.testStats(); r = t.active || t.end_reason ? testSummary(t) : String("No baseline test has run."); }
  else if (msg.startsWith("set ")) {
    double v = msg.substring(4).toDouble();
    if (v < -20 || v > 20 || msg.length() < 5) r = "Setpoint must be between -20 and 20°F.";
    else { { Lock l; ctl.s.setpoint_f = v; } saveSettings(); r = "Target set to " + String(v, 1) + "°F."; }
  } else if (msg == "help") r = "Commands: status, defrost, end defrost, set <°F>, test, end test, help";
  else r = "Unknown command. Try: status, defrost, end defrost, set 0, test, end test, help";
  addEvent(EV_INFO, "Phone: %s", msg.c_str());
  notify("Freezer", r.c_str(), 3, "speech_balloon");
}

static void pollCommands() {
  bbNet(NA_NTFY_POLL);
  WiFiClient pl;
  WiFiClientSecure cl;
  HTTPClient http;
  http.setTimeout(6000);
  // Ask for everything since the last message we saw, or (before any has
  // arrived) since our previous check, so nothing sent between checks is missed.
  // Commands sent before the board came online are ignored.
  static uint32_t sinceT = 0;
  uint32_t now = nowEpoch();
  if (!sinceT) sinceT = now ? now - 5 : 0;
  String since = lastId.length() ? lastId : sinceT ? String(sinceT) : String("1m");
  String url = String(net.ntfy_server) + "/" + net.ntfy_topic + "/json?poll=1&since=" + since;
  if (!netBegin(http, pl, cl, url)) return;
  int code = http.GET();
  static bool everOk = false;
  static uint32_t lastErr = 0;
  if (code != 200 && millis() - lastErr > 300000UL) { lastErr = millis(); addEvent(EV_INFO, "ntfy command check failed (HTTP %d)", code); }
  if (code == 200 && !everOk) { everOk = true; addEvent(EV_INFO, "Listening for phone commands"); }
  if (code == 200) {
    String body = http.getString();
    int p = 0;
    while (p < (int)body.length()) {
      int e = body.indexOf('\n', p);
      if (e < 0) e = body.length();
      String line = body.substring(p, e);
      p = e + 1;
      String ev, id, title, m;
      if (!jget(line, "event", ev) || ev != "message") continue;
      if (jget(line, "id", id)) {
        if (id == lastId) continue;  // already handled
        lastId = id;
      }
      if (jget(line, "title", title)) continue;  // our own outgoing messages have titles
      if (jget(line, "message", m)) handlePhoneCommand(m);
    }
    if (!lastId.length() && now) sinceT = now - 2;  // nothing yet: next time, start from this check
  }
  http.end();
}

// Settings backup to the ntfy topic as a file attachment (turn on auto-download
// in the ntfy app to keep it). Weekly, and 10 minutes after settings change.
static bool postBackup() {
  StringOut o;
  backupJson(o);
  WiFiClient pl;
  WiFiClientSecure cl;
  HTTPClient http;
  http.setTimeout(10000);
  String url = String(net.ntfy_server) + "/" + net.ntfy_topic;
  if (!netBegin(http, pl, cl, url)) return false;
  char fn[48];
  time_t t = time(nullptr);
  struct tm tmv;
  localtime_r(&t, &tmv);
  strftime(fn, sizeof fn, "freezer-backup-%Y-%m-%d.json", &tmv);
  http.addHeader("Filename", fn);
  http.addHeader("Title", "Freezer settings backup");
  http.addHeader("Priority", "1");
  http.addHeader("Tags", "floppy_disk");
  int code = http.sendRequest("PUT", (uint8_t*)o.s.c_str(), o.s.length());
  http.end();
  return code >= 200 && code < 300;
}

static void maybeBackup() {
  if (!net.backup_ntfy || !net.ntfy_topic[0] || simActive || !timeValid()) return;
  static uint32_t lastTry = 0;
  if (lastTry && millis() - lastTry < 3600000UL) return;  // at most hourly attempts
  Preferences p;
  p.begin("bk", false);
  uint32_t last = p.getUInt("t", 0);
  uint32_t now = nowEpoch();
  bool changed = settingsChangedMs && millis() - settingsChangedMs > 600000UL;
  bool weekly = now - last > 7 * 86400UL && millis() > 1800000UL;  // not right at boot
  if (changed || weekly) {
    lastTry = millis();
    if (postBackup()) { p.putUInt("t", now); settingsChangedMs = 0; }
  }
  p.end();
}

static void heartbeat() {
  bbNet(NA_HEARTBEAT);
  WiFiClient pl;
  WiFiClientSecure cl;
  HTTPClient http;
  http.setTimeout(6000);
  if (!netBegin(http, pl, cl, net.hc_url)) return;
  http.GET();
  http.end();
}

static void netTask(void*) {
  uint32_t booted = millis();
  bbRegisterTask(TK_NET, xTaskGetCurrentTaskHandle());
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    bbBeat(TK_NET);
    if (!wifiUp) continue;

    if (!bootNoticeSent && (timeValid() || millis() - booted > 90000)) {
      bootNoticeSent = true;
      char b[200];
      uint8_t prio = 2;
      String why = strcmp(resetReason, "poweron") == 0 ? "power on" : resetReason;
      if (strcmp(resetReason, "brownout") == 0 || strcmp(resetReason, "panic") == 0 || strcmp(resetReason, "watchdog") == 0) prio = 4;
      if (bootLastSeen && timeValid()) {
        uint32_t off = (nowEpoch() - bootLastSeen) / 60;
        if (off >= 30) prio = 4;
        snprintf(b, sizeof b, "Controller restarted (%s). Off for about %u min (last check-in was up to 10 min before that).", why.c_str(), (unsigned)off);
      } else snprintf(b, sizeof b, "Controller restarted (%s).", why.c_str());
      addEvent(EV_INFO, "%s", b);
      notify(simActive ? "Freezer (sim)" : "Freezer back online", b, prio, "electric_plug");
      if (bbRecovered()) notify("Freezer recovered", "Left safe mode after repeated crashes. Network features are back. Check the black box in the app.", 4, "warning");
      else if (bbHave() && prio >= 4) notify("Freezer", "A black box recording from before the restart is saved. Open the app to see it.", 3, "mag");
    }

    if (net.ntfy_topic[0]) {
      Note n;
      if (noteQ && xQueuePeek(noteQ, &n, 0) == pdTRUE) {
        if (postNote(n)) xQueueReceive(noteQ, &n, 0);
        else vTaskDelay(pdMS_TO_TICKS(5000));  // try again shortly
      }
      if (millis() - lastPoll > NTFY_POLL_S * 1000UL) { lastPoll = millis(); pollCommands(); }
      maybeBackup();
    }
    if (net.hc_url[0] && !simActive && (lastBeat == 0 || millis() - lastBeat > HEARTBEAT_S * 1000UL)) {
      lastBeat = millis();
      heartbeat();
    }
  }
}

String testSummary(const fc::TestStats& t) {
  static const char* WHY[] = {"", "Stopped by you", "Time limit reached", "Ended: got too warm", "Ended: got too cold",
                              "Ended: a fault came up", "Ended: cabinet sensor lost"};
  String s = t.active ? String("Running") : String(WHY[t.end_reason < 7 ? t.end_reason : 0]);
  if (t.end_reason == fc::TE_FAULT) s += String(" (") + fc::alertText((fc::Alert)t.end_alert) + ")";
  s += ". " + String(t.elapsed_s / 3600.0, 1) + " h on the learned pattern.";
  if (t.t_time > 0)
    s += " Avg " + String(t.t_sum / t.t_time, 1) + "°F, range " + String(t.t_min, 1) + " to " + String(t.t_max, 1) +
         "°F, outside band " + String(t.elapsed_s > 0 ? 100 * t.out_band_s / t.elapsed_s : 0, 0) + "%.";
  s += " Duty " + String(t.elapsed_s > 0 ? 100 * t.comp_on_s / t.elapsed_s : 0, 0) + "% vs normal " +
       String(100 * t.base_duty, 0) + "%. " + String(t.defrosts) + " defrosts";
  if (t.defrosts) s += ", evap peak avg " + String(t.def_peak_sum / t.defrosts, 0) + "°F";
  s += ".";
  return s;
}

// ------------------------------------------------------------------ begin / loop
void netBegin() {
  noteQ = xQueueCreate(12, sizeof(Note));
  if (STAGE < 2) { WiFi.mode(WIFI_OFF); return; }
  Preferences w;
  w.begin("wifi", true);
  strlcpy(wifiSsid, w.getString("s", "").c_str(), sizeof wifiSsid);
  strlcpy(wifiPass, w.getString("p", "").c_str(), sizeof wifiPass);
  w.end();

  WiFi.setHostname(HOSTNAME);
  if (wifiSsid[0]) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(wifiSsid, wifiPass);
    for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) delay(500);
    if (WiFi.status() != WL_CONNECTED)
      addEvent(EV_INFO, "Can't reach WiFi '%s' yet; will keep trying. Hold the button 5 s for the setup network", wifiSsid);
  } else startAP();
  lastWifiTry = millis();

  configTzTime(TZ_STRING, "pool.ntp.org", "time.nist.gov");
  MDNS.begin(HOSTNAME);

  server.on("/", HTTP_GET, [] {
    server.sendHeader("Content-Encoding", "gzip");
    server.send_P(200, "text/html", (const char*)WEB_UI_GZ, WEB_UI_GZ_LEN);
  });
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/api/history", HTTP_GET, handleHistory);
  server.on("/api/events", HTTP_GET, handleEvents);
  server.on("/api/settings", HTTP_GET, [] { server.send(200, "application/json", settingsJson()); });
  server.on("/api/settings", HTTP_POST, [] { applySettings(server.arg("plain")); server.send(200, "application/json", settingsJson()); });
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.on("/api/blackbox", HTTP_GET, [] { bbNet(NA_WEB); ChunkOut o; o.begin(); bbJson(o); o.end(); });
  server.on("/api/starts", HTTP_GET, [] { bbNet(NA_WEB); ChunkOut o; o.begin(); startsJson(o); o.end(); });
  server.on("/api/backup", HTTP_GET, [] {
    server.sendHeader("Content-Disposition", "attachment; filename=\"freezer-backup.json\"");
    ChunkOut o; o.begin(); backupJson(o); o.end();
  });
  server.on("/api/restore", HTTP_POST, [] { String m; bool ok = restoreBackup(server.arg("plain"), m); reply(ok, m); });
  // Firmware update: POST the .bin to /api/ota?pw=<update password>
  server.on("/api/ota", HTTP_POST, [] {
    bool ok = otaAuth && otaErr.length() == 0 && !Update.hasError();
    reply(ok, ok ? String("Update installed. Restarting; it confirms itself after 10 minutes") : (otaErr.length() ? otaErr : String("Update failed")));
    if (ok) { addEvent(EV_INFO, "Firmware update installed"); otaSetPending(); restartReq = true; }
  }, handleOtaUpload);
  server.on("/setup", HTTP_GET, [] { server.send_P(200, "text/html", SETUP_PAGE); });
  server.on("/setup", HTTP_POST, [] {
    Preferences w;
    w.begin("wifi", false);
    w.putString("s", server.arg("s"));
    w.putString("p", server.arg("p"));
    w.end();
    server.send(200, "text/html", "<meta name=viewport content='width=device-width'><body style='font:18px system-ui;padding:24px'>Saved. The freezer will join your WiFi in a few seconds. Then open <b>http://freezer.local</b> (or check your router for its address).</body>");
    restartReq = true;
  });
  server.onNotFound([] {
    if (apMode) { server.sendHeader("Location", "http://192.168.4.1/setup"); server.send(302, "text/plain", ""); }
    else server.send(404, "text/plain", "Not found");
  });
  server.begin();
  addEvent(EV_INFO, "Web app started");

  if (STAGE >= 3) xTaskCreatePinnedToCore(netTask, "net", 10240, nullptr, 1, nullptr, 0);
}

void netLoop() {
  if (STAGE < 2) return;
  server.handleClient();
  if (apMode) dns.processNextRequest();
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck < 1000) return;
  lastCheck = millis();
  // Hold either button 5 s: open the setup network for 15 minutes.
  static uint8_t heldS = 0;
  bool pressed = digitalRead(PIN_BUTTON) == LOW || digitalRead(0) == LOW;  // GPIO0 = BOOT button
  heldS = pressed ? (heldS < 255 ? heldS + 1 : 255) : 0;
  if (heldS == 5) {
    startAP();
    apUntil = millis() + 15 * 60000UL;
    addEvent(EV_INFO, "Setup network open for 15 minutes (button held)");
  }
  if (apMode && wifiSsid[0] && apUntil && (int32_t)(millis() - apUntil) > 0) {
    dns.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); apMode = false; apUntil = 0;
    addEvent(EV_INFO, "Setup network closed");
  }
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wifiUp) {
    strlcpy(ipStr, WiFi.localIP().toString().c_str(), sizeof ipStr);
    addEvent(EV_INFO, "WiFi connected (%s)", ipStr);
    if (apMode && !apUntil) { dns.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); apMode = false; }
  }
  if (!up && wifiUp) addEvent(EV_INFO, "WiFi lost");
  wifiUp = up;
  wifiRssi = up ? WiFi.RSSI() : 0;
  if (!up) {
    if (apMode) strlcpy(ipStr, "192.168.4.1", sizeof ipStr);
    if (wifiSsid[0] && millis() - lastWifiTry > 60000) {  // keep retrying the home network
      lastWifiTry = millis();
      WiFi.begin(wifiSsid, wifiPass);
    }
  }
}
