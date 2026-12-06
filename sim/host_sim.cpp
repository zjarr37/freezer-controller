// Host simulator: runs the real control core against the freezer model with
// accelerated time and injected faults, checks the results, and writes CSVs
// for plotting.
//
//   ./build.sh   (or see the g++ line inside it)
//   ./host_sim            # all scenarios
//   ./host_sim normal     # one scenario

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <functional>
#include "../firmware/FreezerController/src/core/health.h"
#include "../firmware/FreezerController/src/core/door.h"
#include <string>
#include <vector>

#include "control.h"
#include "model.h"

using namespace fc;

struct Event {
  double at_h;
  std::string label;
  std::function<void(FreezerModel&, Controller&, struct Run&)> fn;
};

struct Run {
  double outage_until_h = -1;
  bool trace = false;
};

struct Result {
  std::vector<std::string> fails;
  void check(bool ok, const std::string& what) {
    if (!ok) fails.push_back(what);
  }
};

struct Stats {
  double first_alert_h[AL_COUNT];
  double last_clear_h[AL_COUNT];
  bool ever[AL_COUNT] = {};
  int defrosts = 0, timeouts = 0, def_from_cool = 0;
  int min_off_violations = 0, interlock_violations = 0;
  double min_cab = 1e9, max_cab = -1e9;      // true cabinet temp, whole run
  double min_cab_after = 1e9, max_cab_after = -1e9;  // after the fault point
  double max_frost = 0;
  int restarts = 0;
  std::vector<double> defrost_wall_min;
  double test_end_h = -1;
  int starts = 0, failed_starts = 0, slow_starts = 0, health_end = -1;
  double watch_first_h = -1, learned_h = -1;
  double first_start_ms = -1, last_start_ms = -1;
  int test_end_reason = 0;
};

struct Scenario {
  std::string name, desc;
  double hours;
  std::function<void(FreezerModel&, Controller&)> setup;
  std::vector<Event> events;
  double fault_h;  // stats "after" window starts here
  std::function<void(const Stats&, const Controller&, const FreezerModel&, Result&)> verify;
};

static int alertIdx(const char* code) {
  for (int i = 0; i < AL_COUNT; i++) if (!strcmp(alertCode((Alert)i), code)) return i;
  return -1;
}

static Stats runScenario(const Scenario& sc, Controller& c, FreezerModel& m, const char* outdir,
                         FILE* trace) {
  Stats st;
  for (int i = 0; i < AL_COUNT; i++) { st.first_alert_h[i] = -1; st.last_clear_h[i] = -1; }
  m.reset(0.0, -5.0, 0.3);
  sc.setup(m, c);
  Settings saved_settings = c.s;
  c.begin(0, nullptr);
  Run run;
  size_t next_ev = 0;
  char path[256];
  snprintf(path, sizeof path, "%s/%s.csv", outdir, sc.name.c_str());
  FILE* csv = fopen(path, "w");
  fprintf(csv, "t_h,cab_true,cab_read,evap_true,frost,amps,comp,heat,state,src,alerts\n");

  Persist saved = c.persist();
  uint32_t prev_mask = 0;
  State prev_state = c.state();
  bool prev_comp = false;
  double comp_off_at = -1e9, comp_on_at = 0;
  uint64_t defrost_start = 0;
  const uint64_t end_ms = (uint64_t)(sc.hours * 3600.0 * 1000.0);
  bool comp = false, heat = false;
  StartMonitor sm;
  double since_on = 0;

  for (uint64_t t = 0; t <= end_ms; t += 1000) {
    double h = t / 3600000.0;
    while (next_ev < sc.events.size() && sc.events[next_ev].at_h <= h) {
      sc.events[next_ev].fn(m, c, run);
      next_ev++;
    }

    bool in_outage = run.outage_until_h > 0 && h < run.outage_until_h;
    if (in_outage) {
      comp = heat = false;
      m.step(1.0, false, false);
    } else {
      if (run.outage_until_h > 0) {  // power just came back: reboot with saved state
        run.outage_until_h = -1;
        c = Controller();
        c.s = saved_settings;
        c.begin(t, &saved);
        sm = StartMonitor();  // (the firmware saves what it learned; sims keep it simple)
        st.restarts++;
        prev_comp = false;
      }
      m.step(1.0, comp, heat);
      Inputs in;
      in.now_ms = t;
      in.cab_f = m.readCab();
      in.evap_f = m.readEvap();
      in.backup_f = m.readBackup();
      in.amps = m.readAmps();
      in.door = m.readDoor();
      in.v5 = m.readV5();
      in.comp_health = (int8_t)sm.health();
      Outputs o = c.step(in);
      if (trace) {
        fprintf(trace, "%llu,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%d,%d,%d,%u,%d\n", (unsigned long long)t,
                in.cab_f, in.evap_f, in.backup_f, in.amps, (int)in.door, in.v5, o.comp, o.heater,
                (int)c.state(), c.alertMask(), c.baselineTest() ? 1 : 0);
        fseek(trace, -1, SEEK_CUR);
        fprintf(trace, ",%d\n", (int)in.comp_health);
      }
      // Start monitor at mains-cycle resolution for the first 31 s of each run.
      if (o.comp && !comp) since_on = 0;
      if (o.comp && since_on < 31) {
        for (int k = 0; k < 60; k++) {
          if (sm.sample(m.startAmps(since_on), true, 1.0 / 60)) {
            const StartRec& r = sm.last();
            st.starts++;
            if (r.flags & SF_FAILED) st.failed_starts++;
            if (r.flags & SF_SLOW) st.slow_starts++;
            if (!(r.flags & SF_FAILED)) { if (st.first_start_ms < 0) st.first_start_ms = r.start_ms; st.last_start_ms = r.start_ms; }
          }
          since_on += 1.0 / 60;
        }
      } else if (!o.comp && comp) {
        if (sm.sample(m.startAmps(since_on), false, 1.0 / 60) && (sm.last().flags & SF_FAILED)) { st.starts++; st.failed_starts++; }
      } else if (o.comp) since_on += 1.0;
      st.health_end = sm.health();
      if (st.health_end == 1 && st.watch_first_h < 0) st.watch_first_h = h;
      if (st.learned_h < 0 && sm.L.n >= StartMonitor::LEARN_N) st.learned_h = h;
      comp = o.comp;
      heat = o.heater;
      if (comp && heat) st.interlock_violations++;
      if (comp && !prev_comp) {
        double off_s = (h - comp_off_at) * 3600.0;
        if (off_s < c.s.min_off_s - 1 && c.state() != ST_TEST) st.min_off_violations++;
      }
      if (!comp && prev_comp) comp_off_at = h;
      if (comp && !prev_comp) comp_on_at = h;
      prev_comp = comp;

      State s = c.state();
      if (s == ST_DEFROST && prev_state != ST_DEFROST) defrost_start = t;
      // Cutting a run short is only allowed once the defrost has waited its full cap.
      if (s == ST_DEFROST && prev_state == ST_COOL && (h - comp_on_at) * 60.0 < c.s.defrost_wait_min - 0.1) {
        st.def_from_cool++;
        if (getenv("DBG")) fprintf(stderr, "defrost cut a run short at %.2f h\n", h);
      }
      if (s == ST_DRIP && prev_state == ST_DEFROST) {
        st.defrosts++;
        double wall_min = (t - defrost_start) / 60000.0;
        st.defrost_wall_min.push_back(wall_min);
        if (wall_min >= c.s.defrost_max_min - 0.05) st.timeouts++;
      }
      prev_state = s;

      uint32_t mask = c.alertMask();
      for (int i = 0; i < AL_COUNT; i++) {
        bool now_on = mask & (1u << i), was_on = prev_mask & (1u << i);
        if (now_on && !was_on) {
          if (st.first_alert_h[i] < 0) st.first_alert_h[i] = h;
          st.ever[i] = true;
        }
        if (!now_on && was_on) st.last_clear_h[i] = h;
      }
      prev_mask = mask;
      if (st.test_end_h < 0 && c.testStats().end_reason != TE_NONE) {
        st.test_end_h = h;
        st.test_end_reason = c.testStats().end_reason;
      }
      if (t % 600000 == 0) saved = c.persist();  // firmware saves every 10 min
    }

    if (m.cab_t < st.min_cab) st.min_cab = m.cab_t;
    if (m.cab_t > st.max_cab) st.max_cab = m.cab_t;
    if (h >= sc.fault_h) {
      if (m.cab_t < st.min_cab_after) st.min_cab_after = m.cab_t;
      if (m.cab_t > st.max_cab_after) st.max_cab_after = m.cab_t;
    }
    if (m.frost > st.max_frost) st.max_frost = m.frost;

    if (t % 60000 == 0) {
      fprintf(csv, "%.4f,%.2f,%.2f,%.2f,%.3f,%.2f,%d,%d,%d,%d,%u\n", h, m.cab_t,
              in_outage ? NAN : m.readCab(), m.evap_t, m.frost, in_outage ? 0.0 : m.readAmps(),
              comp, heat, in_outage ? -1 : (int)c.state(), (int)c.source(), prev_mask);
    }
  }
  fclose(csv);
  return st;
}

static double firstAlert(const Stats& s, const char* code) { return s.first_alert_h[alertIdx(code)]; }
static bool ever(const Stats& s, const char* code) { return s.ever[alertIdx(code)]; }

// Alerts that should never fire in a healthy run.
static void noSpuriousAlerts(const Stats& s, Result& r, std::vector<std::string> allowed) {
  for (int i = 0; i < AL_COUNT; i++) {
    if (!s.ever[i]) continue;
    bool ok = false;
    for (auto& a : allowed) if (a == alertCode((Alert)i)) ok = true;
    if (!ok) r.check(false, std::string("unexpected alert ") + alertCode((Alert)i));
  }
}

static void basics(const Stats& s, Result& r) {
  r.check(s.interlock_violations == 0, "compressor and heater on together");
  r.check(s.min_off_violations == 0, "compressor restarted before min off time");
}

static Event fault(double h, const std::string& label, std::function<void(Faults&)> fn) {
  return {h, label, [fn](FreezerModel& m, Controller&, Run&) { fn(m.f); }};
}
static Event act(double h, const std::string& label, std::function<void(FreezerModel&, Controller&)> fn) {
  return {h, label, [fn](FreezerModel& m, Controller& c, Run&) { fn(m, c); }};
}

// Door detection checks (pure logic; the firmware uses the same class).
static int doorSelfTest() {
  int bad = 0;
  auto chk = [&](bool ok, const char* what) { if (!ok) { printf("door_logic           FAIL  %s\n", what); bad++; } };
  DoorSensor d;
  const double C = 2700, A = 2600;  // closed, barely-ajar calibration (100 mV apart)
  int st = 0;
  for (int i = 0; i < 30; i++) st = d.update(C, C, A, 1);
  chk(st == 0, "closed reading not closed");
  for (int i = 0; i < 6; i++) st = d.update(2645, C, A, 1);
  chk(st == 1, "a gap just past halfway didn't trip");
  for (int i = 0; i < 6; i++) st = d.update(2662, C, A, 1);
  chk(st == 1, "flickered in the hysteresis gap");
  for (int i = 0; i < 6; i++) st = d.update(2680, C, A, 1);
  chk(st == 0, "didn't release when closed again");
  // Slow drift of 15 mV over 6 h while shut: stays closed, zero follows.
  for (int i = 0; i < 6 * 3600; i++) st = d.update(2680 - 15.0 * i / (6 * 3600.0), C, A, 1);
  chk(st == 0 && d.zero() < 2681, "auto-zero didn't follow drift");
  // Same absolute reading that was 'closed-ish' before is now judged against the new zero.
  for (int i = 0; i < 6; i++) st = d.update(2665 - 50, C, A, 1);
  chk(st == 1, "didn't trip after drift");
  // Drift is limited to a quarter of the span.
  for (int i = 0; i < 6; i++) d.update(2700, C, A, 1);
  for (int i = 0; i < 24 * 3600; i++) d.update(2600 + 30, C, A, 1);  // pretend a big shift
  chk(d.zero() >= C - 25 - 0.01, "auto-zero went past its limit");
  chk(d.update(3300, C, A, 1) == -2, "rail reading not a fault");
  chk(d.update(2700, 0, A, 1) == -1, "uncalibrated not reported");
  chk(DoorSensor::checkClosed(3000).msg[0] == 'S' && DoorSensor::checkClosed(3000).ok, "saturation warning missing");
  if (!bad) printf("door_logic           PASS  trip/release, hysteresis, auto-zero + limit, faults\n");
  return bad ? 1 : 0;
}

int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  const char* outdir = "out";
  std::string mk = std::string("mkdir -p ") + outdir;
  if (system(mk.c_str()) != 0) return 1;

  auto noop = [](FreezerModel&, Controller&) {};
  std::vector<Scenario> scs;

  scs.push_back({"normal", "3 days, healthy freezer, 6 door openings a day", 72, noop, {}, 0,
    [](const Stats& s, const Controller& c, const FreezerModel& m, Result& r) {
      basics(s, r);
      noSpuriousAlerts(s, r, {});
      r.check(s.defrosts >= 3, "expected at least 3 defrosts in 3 days");
      r.check(s.timeouts == 0, "a defrost hit the time limit");
      r.check(s.def_from_cool == 0, "a defrost cut a cooling run short");
      r.check(s.max_frost < 1.6, "frost built up too far");
      r.check(s.min_cab > -6 && s.max_cab < 14, "cabinet temp out of the expected band");  // a door opening during defrost can reach ~12°F
    }});

  scs.push_back({"hot_garage", "3 days at 95°F ambient", 72,
    [](FreezerModel& m, Controller&) { m.p.ambient_f = 95; }, {}, 0,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      noSpuriousAlerts(s, r, {});
      r.check(s.max_cab < 14, "cabinet too warm in heat");
    }});

  scs.push_back({"cab_sensor_fail", "7 days to learn the baseline, then the cabinet sensor fails",
    24 * 9, noop, {fault(24 * 7, "cabinet sensor open", [](Faults& f) { f.cab = SF_OPEN; })}, 24 * 7,
    [](const Stats& s, const Controller& c, const FreezerModel& m, Result& r) {
      basics(s, r);
      double a = firstAlert(s, "SENSOR_CAB"), fb = firstAlert(s, "FALLBACK");
      r.check(a >= 24 * 7 && a < 24 * 7 + 0.05, "cabinet sensor alert not raised within 3 min");
      r.check(fb >= 24 * 7 && fb < 24 * 7 + 0.05, "fallback alert not raised");
      r.check(c.baseline().ready(), "baseline wasn't ready after 7 days");
      r.check(s.max_cab_after < 12 && s.min_cab_after > -15,
              "fallback mode didn't hold a safe temperature");
      noSpuriousAlerts(s, r, {"SENSOR_CAB", "FALLBACK"});
    }});

  scs.push_back({"cab_fail_backup", "Backup sensor installed; cabinet sensor fails on day 1", 48,
    [](FreezerModel& m, Controller& c) { m.f.backup_present = true; c.s.backup_sensor = true; },
    {fault(24, "cabinet sensor open", [](Faults& f) { f.cab = SF_OPEN; })}, 24,
    [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(ever(s, "SENSOR_CAB"), "cabinet sensor alert missing");
      r.check(!ever(s, "FALLBACK"), "fell back to baseline even though backup sensor works");
      r.check(c.source() == SRC_BACKUP, "not controlling from backup sensor");
      r.check(s.max_cab_after < 12 && s.min_cab_after > -6, "temp not held on backup sensor");
      noSpuriousAlerts(s, r, {"SENSOR_CAB"});
    }});

  scs.push_back({"cab_drift_backup", "Backup installed; cabinet sensor drifts +10°F on day 1", 48,
    [](FreezerModel& m, Controller& c) { m.f.backup_present = true; c.s.backup_sensor = true; },
    {fault(24, "cabinet sensor reads 10°F high", [](Faults& f) { f.cab = SF_DRIFT; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      double a = firstAlert(s, "SENSOR_MISMATCH");
      r.check(a > 24 && a < 25, "mismatch alert not raised within an hour");
    }});

  scs.push_back({"evap_sensor_fail", "Evap sensor fails on day 1; defrost must continue by time",
    24 * 4, noop, {fault(24, "evap sensor open", [](Faults& f) { f.evap = SF_OPEN; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(ever(s, "SENSOR_EVAP"), "evap sensor alert missing");
      r.check(s.defrosts >= 4, "defrosts stopped without the evap sensor");
      r.check(s.max_frost < 1.6, "frost built up without the evap sensor");
      r.check(s.max_cab_after < 12, "cabinet got warm");
      noSpuriousAlerts(s, r, {"SENSOR_EVAP"});
    }});

  scs.push_back({"heater_open", "Heater burns out on day 1", 24 * 3, noop,
    {fault(24, "heater open", [](Faults& f) { f.heater_open = true; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(ever(s, "HEATER_NO_CURRENT"), "heater no-current alert missing");
      r.check(ever(s, "DEFROST_TIMEOUT"), "defrost timeout alert missing");
    }});

  scs.push_back({"comp_dead", "Compressor dies on day 1", 36, noop,
    {fault(24, "compressor dead", [](Faults& f) { f.comp = CF_DEAD; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      double a = firstAlert(s, "COMP_NO_CURRENT");
      r.check(a > 24 && a < 26, "compressor no-current alert not raised quickly");
      r.check(ever(s, "NOT_COOLING"), "not-cooling alert missing");
      r.check(ever(s, "WARM"), "warm alert missing");
    }});

  scs.push_back({"comp_stall", "Compressor stalls on every start for 2 hours, then recovers", 30,
    noop,
    {fault(24, "compressor stalling", [](Faults& f) { f.comp = CF_STALL; }),
     fault(26, "compressor recovers", [](Faults& f) { f.comp = CF_OK; })}, 24,
    [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(ever(s, "COMP_STALL"), "stall alert missing");
      r.check(!c.alert(AL_COMP_STALL), "stall alert didn't clear after recovery");
      r.check(s.max_cab_after < 16, "cabinet got too warm during the stall");
      r.check(s.failed_starts >= 1 && ever(s, "COMP_START"), "start monitor missed the failed starts");
    }});

  scs.push_back({"hard_start", "Start relay going bad: starts take 5x longer from day 6", 168, noop,
    {fault(120, "hard starting", [](Faults& f) { f.start_slow = 5; })}, 120,
    [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(s.first_start_ms > 200 && s.first_start_ms < 700, "normal start time looks wrong");
      r.check(s.last_start_ms > 1200, "slow starts not measured");
      r.check(ever(s, "COMP_START") && s.health_end == 2, "hard starting not flagged");
      r.check(firstAlert(s, "COMP_START") > 120 && firstAlert(s, "COMP_START") < 130, "hard-start alert timing off");
      noSpuriousAlerts(s, r, {"COMP_START"});
    }});

  scs.push_back({"start_slow_creep", "Starts slow down 10% a day after learning (1.0x to 1.5x)", 264, noop,
    {fault(120, "starts 1.1x", [](Faults& f) { f.start_slow = 1.1; }), fault(144, "1.2x", [](Faults& f) { f.start_slow = 1.2; }),
     fault(168, "1.3x", [](Faults& f) { f.start_slow = 1.3; }), fault(192, "1.4x", [](Faults& f) { f.start_slow = 1.4; }),
     fault(216, "1.5x", [](Faults& f) { f.start_slow = 1.5; })}, 120,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(s.learned_h > 0 && s.learned_h < 120, "learning took too long");
      r.check(s.watch_first_h > 144 && s.watch_first_h < 200, "gradual slowdown not caught by about 1.3x");
      r.check(s.health_end == 1, "should be on Watch at 1.5x (not Bad: no alert for a mild slowdown)");
      noSpuriousAlerts(s, r, {});
    }});

  scs.push_back({"start_health_quiet", "10 normal days: start health must stay Good (no false Watch)", 240, noop, {}, 0,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(s.learned_h > 0, "never finished learning");
      r.check(s.watch_first_h < 0 && s.health_end == 0, "false Watch on a healthy compressor");
      noSpuriousAlerts(s, r, {});
    }});

  scs.push_back({"comp_relay_stuck", "Compressor relay welds shut on day 1", 36, noop,
    {fault(24, "compressor relay stuck on", [](Faults& f) { f.comp_relay_stuck = true; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      r.check(s.interlock_violations == 0, "commanded compressor and heater together");
      double a = firstAlert(s, "COMP_STUCK");
      r.check(a > 24 && a < 26, "stuck compressor alert not raised within 2 h");
    }});

  scs.push_back({"heat_relay_stuck", "Heater relay welds shut on day 1", 30, noop,
    {fault(24, "heater relay stuck on", [](Faults& f) { f.heat_relay_stuck = true; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      double a = firstAlert(s, "HEATER_STUCK");
      r.check(a > 24 && a < 24.5, "stuck heater alert not raised within 30 min");
    }});

  scs.push_back({"current_sensor_dead", "Current sensor dies on day 1; control carries on", 48,
    noop, {fault(24, "current sensor dead", [](Faults& f) { f.current_dead = true; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(ever(s, "CURRENT_SENSOR"), "current sensor alert missing");
      r.check(s.max_cab_after < 12 && s.min_cab_after > -6, "control affected by current sensor");
      noSpuriousAlerts(s, r, {"CURRENT_SENSOR"});
    }});

  {
    Scenario sc{"power_outage", "45 min outage in the middle of a defrost", 48, noop, {}, 0,
      [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
        basics(s, r);
        r.check(s.restarts == 1, "controller didn't restart after the outage");
        r.check(s.max_cab < 16, "cabinet too warm after outage");
        r.check(s.timeouts == 0, "defrost hit time limit after outage");
        noSpuriousAlerts(s, r, {});
      }};
    // Find a defrost start ~20 h in by running the healthy case once.
    sc.events.push_back({0, "", [](FreezerModel&, Controller&, Run&) {}});
    scs.push_back(sc);
  }

  scs.push_back({"no_defrost", "What the old board was doing: defrost never finishes", 24 * 5,
    [](FreezerModel&, Controller& c) { c.s.defrost_interval_h = 1e6; c.s.defrost_max_gap_h = 1e6; },
    {}, 0,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      r.check(ever(s, "LONG_RUN") || ever(s, "WARM") || ever(s, "NOT_COOLING"),
              "no alert as the coil iced over");
    }});

  auto doorOn = [](FreezerModel&, Controller& c) { c.s.door_sensor = true; };

  scs.push_back({"door_left_open", "Door sensor fitted; door left open for an hour on day 1", 30,
    doorOn,
    {fault(24, "door left open", [](Faults& f) { f.door_stuck_open = true; }),
     fault(25, "door closed", [](Faults& f) { f.door_stuck_open = false; })}, 24,
    [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
      basics(s, r);
      double a = firstAlert(s, "DOOR_OPEN");
      r.check(a > 24.08 && a < 24.1, "door alert not raised at ~5 min");
      r.check(!c.alert(AL_DOOR_OPEN), "door alert didn't clear after closing");
      r.check(c.doorOpens() >= 7, "door openings not counted");
    }});

  scs.push_back({"door_sensor_fault", "Door sensor wire breaks on day 1", 30, doorOn,
    {fault(24, "door sensor fault", [](Faults& f) { f.door_sensor = SF_OPEN; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(ever(s, "SENSOR_DOOR"), "door sensor fault alert missing");
      noSpuriousAlerts(s, r, {"SENSOR_DOOR"});
    }});

  scs.push_back({"fallback_door", "On fallback, door left open 15 min", 24 * 8 + 6, doorOn,
    {fault(24 * 8, "cabinet sensor open", [](Faults& f) { f.cab = SF_OPEN; }),
     fault(24 * 8 + 2, "door left open", [](Faults& f) { f.door_stuck_open = true; }),
     fault(24 * 8 + 2.25, "door closed", [](Faults& f) { f.door_stuck_open = false; })}, 24 * 8,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(s.max_cab_after < 14, "fallback didn't recover from the door opening");
    }});

  scs.push_back({"evap_not_fitted", "Evap sensor unchecked (not installed)", 72,
    [](FreezerModel& m, Controller& c) { c.s.evap_sensor = false; m.f.evap = SF_OPEN; }, {}, 0,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      noSpuriousAlerts(s, r, {});
      r.check(s.defrosts >= 3 && s.max_frost < 1.6, "time-based defrost not keeping up");
    }});

  scs.push_back({"supply_sag", "5 V monitor fitted; supply sags on day 1", 26,
    [](FreezerModel&, Controller& c) { c.s.v5_sensor = true; },
    {fault(24, "5 V sag", [](Faults& f) { f.v5_sag = true; })}, 24,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      double a = firstAlert(s, "SUPPLY_LOW");
      r.check(a > 24 && a < 24.01, "supply alert not raised within 30 s");
      noSpuriousAlerts(s, r, {"SUPPLY_LOW"});
    }});

  scs.push_back({"baseline_test_week", "Learn 7 days, then a 7-day baseline test (no limit)", 24 * 14,
    [](FreezerModel&, Controller& c) { c.s.bltest_max_h = 0; },
    {act(24 * 7, "start baseline test", [](FreezerModel&, Controller& c) { c.cmdBaselineTest(true); })}, 24 * 7,
    [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
      basics(s, r);
      const TestStats& t = c.testStats();
      r.check(t.active, "test ended early");
      r.check(t.elapsed_s > 6.9 * 86400, "test didn't run the full week");
      r.check(t.defrosts >= 7, "test ran too few defrosts");
      double avg = t.t_sum / t.t_time;
      r.check(avg > -6 && avg < 2, "test average temp off");
      r.check(t.out_band_s / t.elapsed_s < 0.5, "test spent too long outside the band");  // fallback runs colder by design
      r.check(s.max_frost < 1.8, "frost built up during test");
      noSpuriousAlerts(s, r, {});
      printf("    test: avg %.1f°F, %.1f..%.1f, out of band %.0f%%, duty %.0f%% vs baseline %.0f%%, %u defrosts, evap peak avg %.0f°F\n",
             avg, t.t_min, t.t_max, 100 * t.out_band_s / t.elapsed_s, 100 * t.comp_on_s / t.elapsed_s,
             100 * t.base_duty, t.defrosts, t.def_peak_sum / (t.defrosts ? t.defrosts : 1));
    }});

  scs.push_back({"baseline_test_bailout", "Baseline test, then the room heats to 110°F", 24 * 3,
    noop,
    {act(36, "start baseline test", [](FreezerModel&, Controller& c) { c.cmdBaselineTest(true); }),
     act(40, "room to 110°F", [](FreezerModel& m, Controller&) { m.p.ambient_f = 110; })}, 36,
    [](const Stats& s, const Controller& c, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(!c.baselineTest(), "test still running");
      r.check(s.test_end_reason == TE_WARM || s.test_end_reason == TE_FAULT, "test didn't bail out on temperature");
      r.check(s.test_end_h > 40 && s.test_end_h < 46, "bail-out too slow");
    }});

  scs.push_back({"baseline_test_limit", "Baseline test with a 6 h limit", 48,
    [](FreezerModel&, Controller& c) { c.s.bltest_max_h = 6; },
    {act(30, "start baseline test", [](FreezerModel&, Controller& c) { c.cmdBaselineTest(true); })}, 30,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(s.test_end_reason == TE_LIMIT, "test didn't end on its time limit");
      r.check(s.test_end_h > 35.9 && s.test_end_h < 36.1, "time limit off");
      noSpuriousAlerts(s, r, {});
    }});

  scs.push_back({"baseline_test_extend", "6 h test stretched to 20 h while running; loose warm limit", 60,
    [](FreezerModel&, Controller& c) { c.s.bltest_max_h = 6; c.s.bltest_hi_f = 20; },
    {act(30, "start baseline test", [](FreezerModel&, Controller& c) { c.cmdBaselineTest(true); }),
     act(33, "change length to 20 h", [](FreezerModel&, Controller& c) { c.s.bltest_max_h = 20; })}, 30,
    [](const Stats& s, const Controller&, const FreezerModel&, Result& r) {
      basics(s, r);
      r.check(s.test_end_reason == TE_LIMIT, "test didn't end on its (new) time limit");
      r.check(s.test_end_h > 49.9 && s.test_end_h < 50.1, "new time limit not applied live");
      noSpuriousAlerts(s, r, {});
    }});

  int failed = (only && strcmp(only, "door_logic")) ? 0 : doorSelfTest();
  for (auto& sc : scs) {
    if (only && sc.name != only && strcmp(only, "trace")) continue;
    Controller c;
    FreezerModel m;

    if (sc.name == "power_outage") {
      // Locate the first defrost after 20 h, then rerun with an outage 10 min into it.
      Controller c0; FreezerModel m0; Stats s0;
      m0.reset(0.0, -5.0, 0.3);
      c0.begin(0, nullptr);
      bool comp = false, heat = false;
      double start_h = -1;
      for (uint64_t t = 0; t < 48ull * 3600000; t += 1000) {
        m0.step(1, comp, heat);
        Inputs in;
        in.now_ms = t; in.cab_f = m0.readCab(); in.evap_f = m0.readEvap();
        in.backup_f = m0.readBackup(); in.amps = m0.readAmps(); in.door = m0.readDoor(); in.v5 = m0.readV5();
        Outputs o = c0.step(in);
        comp = o.comp; heat = o.heater;
        if (t > 20ull * 3600000 && c0.state() == ST_DEFROST) { start_h = t / 3600000.0; break; }
      }
      double out_at = start_h + 10.0 / 60.0;
      sc.events.clear();
      sc.events.push_back({out_at, "power out 45 min", [out_at](FreezerModel&, Controller&, Run& r) {
        r.outage_until_h = out_at + 0.75; }});
    }

    FILE* tr = nullptr;
    if (only && !strcmp(only, "trace") && sc.name == "normal") {
      tr = fopen("out/trace_normal.csv", "w");
    } else if (only && !strcmp(only, "trace") && sc.name == "comp_stall") {
      tr = fopen("out/trace_stall.csv", "w");
    } else if (only && !strcmp(only, "trace") && sc.name == "cab_sensor_fail") {
      tr = fopen("out/trace_cabfail.csv", "w");
    } else if (only && !strcmp(only, "trace") && sc.name == "door_left_open") {
      tr = fopen("out/trace_door.csv", "w");
    } else if (only && !strcmp(only, "trace") && sc.name == "baseline_test_bailout") {
      tr = fopen("out/trace_bltest.csv", "w");
    } else if (only && !strcmp(only, "trace") && sc.name == "supply_sag") {
      tr = fopen("out/trace_v5.csv", "w");
    } else if (only && !strcmp(only, "trace")) {
      continue;
    }

    Stats st = runScenario(sc, c, m, outdir, tr);
    if (tr) { fclose(tr); continue; }
    Result r;
    sc.verify(st, c, m, r);

    double avg_def = 0;
    for (double d : st.defrost_wall_min) avg_def += d;
    if (!st.defrost_wall_min.empty()) avg_def /= st.defrost_wall_min.size();
    printf("%-20s %s  defrosts=%d (avg %.0f min) cab %.1f..%.1f°F frost_max=%.2f baseline on=%.0fm off=%.0fm n=%u\n",
           sc.name.c_str(), r.fails.empty() ? "PASS" : "FAIL", st.defrosts, avg_def, st.min_cab,
           st.max_cab, st.max_frost, c.baseline().on_s / 60, c.baseline().off_s / 60,
           c.baseline().cycles);
    if (st.starts) printf("    starts %d (failed %d, slow %d), start time %.0f -> %.0f ms, health %s, learned at %.0f h, first Watch %.1f h\n", st.starts,
                          st.failed_starts, st.slow_starts, st.first_start_ms, st.last_start_ms, StartMonitor::healthName(st.health_end), st.learned_h, st.watch_first_h);
    for (int i = 0; i < AL_COUNT; i++)
      if (st.ever[i]) printf("    alert %-18s first at %.2f h\n", alertCode((Alert)i), st.first_alert_h[i]);
    for (auto& f : r.fails) printf("    !! %s\n", f.c_str());
    if (!r.fails.empty()) failed++;
  }
  if (!(only && !strcmp(only, "trace"))) printf("\n%d scenario(s) failed\n", failed);
  return failed ? 1 : 0;
}
