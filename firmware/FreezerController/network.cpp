// WiFi, setup portal, web app + API, ntfy alerts/commands, heartbeat.
#include "app.h"
#include "web_ui.h"
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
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
  {"ntfy_topic", 's', net.ntfy_topic, 0, 0, sizeof(net.ntfy_topic)},
  {"ntfy_server", 's', net.ntfy_server, 0, 0, sizeof(net.ntfy_server)},
  {"hc_url", 's', net.hc_url, 0, 0, sizeof(net.hc_url)},
  {"bright", 'u', &net.bright, 5, 100, 0},
  {"night_dim", 'b', &net.night_dim, 0, 1, 0},
  {"div_r", 'd', &net.div_r, 1000, 100000, 0},
  {"sim_mode", 'b', &net.sim_mode, 0, 1, 0},
  {"sim_speed", 'u', &net.sim_speed, 1, 3600, 0},
};

static String settingsJson() {
  String s = "{";
  Lock l;
  for (auto& f : FIELDS) {
    switch (f.t) {
      case 'd': jnum(s, f.k, *(double*)f.p, 3); break;
      case 'u': jnum(s, f.k, *(uint32_t*)f.p, 0); break;
      case 'b': s += '"'; s += f.k; s += "\":"; s += *(bool*)f.p ? "true," : "false,"; break;
      case 's': jstr(s, f.k, (const char*)f.p); break;
    }
  }
  s.remove(s.length() - 1);
  s += '}';
  return s;
}

static void applySettings(const String& body) {
  bool simWas = net.sim_mode;
  {
    Lock l;
    for (auto& f : FIELDS) {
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
  saveSettings();
  addEvent(EV_INFO, "Settings changed");
  if (net.sim_mode != simWas) {
    addEvent(EV_INFO, net.sim_mode ? "Switching to simulation mode" : "Leaving simulation mode");
    restartReq = true;
  }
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
  s += "\"sim\":"; s += simActive ? "true," : "false,";
  s += "\"demo\":false,\"outage\":false,";
  jnum(s, "speed", net.sim_speed, 0);
  jnum(s, "up", uptimeMs() / 1000.0, 0);
  jnum(s, "time", nowEpoch() * 1000.0, 0);
  jstr(s, "st", fc::stateName(ctl.state()));
  jnum(s, "st_s", ctl.stateSeconds(), 0);
  static const char* SRC[] = {"cab", "backup", "baseline"};
  jstr(s, "src", SRC[ctl.source()]);
  jnum(s, "cab", live.cab); jnum(s, "evap", live.evap);
  jnum(s, "bak", ctl.s.backup_sensor ? live.bak : NAN);
  jnum(s, "amps", ctl.s.current_sensor ? live.amps : NAN, 2);
  jnum(s, "door", ctl.s.door_sensor ? (double)live.door : NAN, 0);
  jnum(s, "door_opens_24h", ctl.s.door_sensor ? (double)histDoors24h() : NAN, 0);
  jnum(s, "v5", ctl.s.v5_sensor ? live.v5 : NAN, 2);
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
    s += "\"heat_relay_stuck\":"; s += f.heat_relay_stuck ? "true" : "false";
    s += "}";
  }
  s += "}";
  server.send(200, "application/json", s);
}

static void handleHistory() {
  bbNet(NA_WEB);
  double h = server.hasArg("h") ? server.arg("h").toDouble() : 24;
  server.send(200, "application/json", histJson(h));
}

static void handleEvents() {
  static const char* K[] = {"info", "state", "alert", "clear"};
  String s;
  s.reserve(8000);
  s = "{\"events\":[";
  Lock l;
  for (int i = 0; i < ev_count; i++) {
    const Event& e = events[(ev_head - 1 - i + EV_LEN) % EV_LEN];
    if (i) s += ',';
    s += "{\"t\":";
    s += e.t > 1000000000UL ? String((double)e.t * 1000.0, 0) : String(e.t);
    s += ",\"k\":\""; s += K[e.k < 4 ? e.k : 0]; s += "\",";
    jstr(s, "m", e.m, false);
    s += '}';
  }
  s += "]}";
  server.send(200, "application/json", s);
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
  if (c == "defrost" || c == "end_defrost" || c == "test_comp" || c == "test_heat" || c == "end_test") {
    Lock l;
    uint32_t secs = (uint32_t)num("s", 10);
    if (c == "defrost") { ok = ctl.cmdDefrost(); msg = ok ? "Defrost starting" : ctl.lastRefusal(); }
    else if (c == "end_defrost") { ok = ctl.cmdEndDefrost(); msg = ok ? "Ending defrost" : ctl.lastRefusal(); }
    else if (c == "test_comp") { ok = ctl.cmdTest(true, false, secs); msg = ok ? "Compressor relay on" : ctl.lastRefusal(); }
    else if (c == "test_heat") { ok = ctl.cmdTest(false, true, secs); msg = ok ? "Heater relay on" : ctl.lastRefusal(); }
    else { ctl.cmdEndTest(); msg = "Test ended"; }
  } else if (c == "bltest_start" || c == "bltest_stop" || c == "bltest_clear") {
    Lock l;
    if (c == "bltest_start") { ok = ctl.cmdBaselineTest(true); msg = ok ? "Baseline test started" : ctl.lastRefusal(); }
    else if (c == "bltest_stop") { ok = ctl.cmdBaselineTest(false); msg = ok ? "Baseline test stopped" : ctl.lastRefusal(); }
    else { ctl.clearTestResult(); msg = "Cleared"; }
  } else if (c == "cal_door_closed" || c == "cal_door_open") {
    if (simActive) { ok = false; msg = "Not available in sim mode"; }
    else if (!ctl.s.door_sensor) { ok = false; msg = "Tick 'Door sensor' and save first"; }
    else if (isnan(live.hall_mv)) { ok = false; msg = "Door sensor isn't reading"; }
    else {
      if (c == "cal_door_closed") cal.door_closed_mv = live.hall_mv; else cal.door_open_mv = live.hall_mv;
      saveSettings();
      double gap = fabs(cal.door_closed_mv - cal.door_open_mv);
      msg = (cal.door_closed_mv && cal.door_open_mv)
                ? (gap < 60 ? String("Readings too close (") + String(gap, 0) + " mV). Move the magnet closer"
                            : String("Door calibrated (") + String(gap, 0) + " mV apart)")
                : String("Saved. Now do the other position");
    }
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
        else { ok = false; msg = "Unknown fault"; }
        if (ok) msg = "Fault set";
      } else { ok = false; msg = "Unknown command"; }
    }
  } else { ok = false; msg = "Unknown command"; }
  if (ok && c != "ntfy_test") addEvent(EV_INFO, "Web: %s", c.c_str());
  reply(ok, msg);
}

// ------------------------------------------------------------------ WiFi setup portal
static const char SETUP_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>Freezer WiFi</title>
<style>body{font:17px system-ui;margin:0;padding:24px;background:#0a1520;color:#e4edf5}form{max-width:420px;margin:auto}input,button{width:100%;font-size:17px;padding:12px;margin:8px 0 16px;border-radius:10px;border:1px solid #21364b;background:#112131;color:#e4edf5;box-sizing:border-box}button{background:#2f7fd6;border:0;font-weight:600}a{color:#6aa9ec}</style></head>
<body><form method="post" action="/setup"><h2>Freezer WiFi setup</h2><label>Network name<input name="s" autocomplete="off" autocapitalize="off"></label><label>Password<input name="p" type="password"></label><button>Save and connect</button><p>The freezer keeps running while you do this. <a href="/">Open the app</a></p></form></body></html>)HTML";

static void startAP() {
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

static bool postNote(const Note& n) {
  bbNet(NA_NTFY_SEND);
  WiFiClientSecure cl;
  cl.setInsecure();  // ntfy content is low-stakes; skips certificate bundles
  HTTPClient http;
  http.setTimeout(6000);
  String url = String(net.ntfy_server) + "/" + net.ntfy_topic;
  if (!http.begin(cl, url)) return false;
  http.addHeader("Title", n.title);
  http.addHeader("Priority", String(n.prio));
  if (n.tags[0]) http.addHeader("Tags", n.tags);
  int code = http.POST((uint8_t*)n.body, strlen(n.body));
  http.end();
  return code >= 200 && code < 300;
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
  WiFiClientSecure cl;
  cl.setInsecure();
  HTTPClient http;
  http.setTimeout(6000);
  String since = lastId.length() ? lastId : String(nowEpoch() ? nowEpoch() : 0);
  if (since == "0") since = "1m";
  String url = String(net.ntfy_server) + "/" + net.ntfy_topic + "/json?poll=1&since=" + since;
  if (!http.begin(cl, url)) return;
  int code = http.GET();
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
      if (jget(line, "id", id)) lastId = id;
      if (jget(line, "title", title)) continue;  // our own outgoing messages have titles
      if (jget(line, "message", m)) handlePhoneCommand(m);
    }
  }
  http.end();
}

static void heartbeat() {
  bbNet(NA_HEARTBEAT);
  WiFiClientSecure cl;
  cl.setInsecure();
  HTTPClient http;
  http.setTimeout(6000);
  if (!http.begin(cl, net.hc_url)) return;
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
  }
  if (WiFi.status() != WL_CONNECTED) startAP();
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
  server.on("/api/blackbox", HTTP_GET, [] { bbNet(NA_WEB); server.send(200, "application/json", bbJson()); });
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
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wifiUp) {
    strlcpy(ipStr, WiFi.localIP().toString().c_str(), sizeof ipStr);
    addEvent(EV_INFO, "WiFi connected (%s)", ipStr);
    if (apMode) { dns.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); apMode = false; }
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
