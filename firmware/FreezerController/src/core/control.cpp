#include "control.h"

namespace fc {

static const char* const STATE_NAMES[ST_COUNT] = {"STARTUP", "IDLE", "COOL",
                                                  "DEFROST", "DRIP", "TEST"};
const char* stateName(State s) { return s < ST_COUNT ? STATE_NAMES[s] : "?"; }

static const char* const ALERT_CODES[AL_COUNT] = {
    "SENSOR_CAB",      "SENSOR_EVAP",    "SENSOR_BACKUP",      "SENSOR_MISMATCH",
    "FALLBACK",        "WARM",           "NOT_COOLING",        "LONG_RUN",
    "DEFROST_TIMEOUT", "HEATER_NO_CURRENT", "HEATER_STUCK",    "COMP_NO_CURRENT",
    "COMP_STUCK",      "COMP_STALL",     "CURRENT_SENSOR",     "DOOR_OPEN",
    "SENSOR_DOOR",     "SUPPLY_LOW",     "COMP_START"};

static const char* const ALERT_TEXT[AL_COUNT] = {
    "Cabinet sensor fault",
    "Evap sensor fault",
    "Backup sensor not reading",
    "Cabinet and backup sensors disagree",
    "Running on baseline pattern (no temp sensor)",
    "Freezer too warm",
    "Compressor running but not cooling",
    "Compressor running nonstop",
    "Defrost keeps hitting time limit",
    "Heater on but drawing no current",
    "Heater on when it should be off",
    "Compressor on but drawing no current",
    "Compressor on when it should be off",
    "Compressor stalling on start",
    "Current sensor not reading",
    "Door left open",
    "Door sensor fault",
    "5 V supply low",
    "Compressor hard starting"};

const char* alertCode(Alert a) { return a < AL_COUNT ? ALERT_CODES[a] : "?"; }
const char* alertText(Alert a) { return a < AL_COUNT ? ALERT_TEXT[a] : "?"; }

bool alertIsCritical(Alert a) {
  switch (a) {
    case AL_WARM: case AL_NOT_COOLING: case AL_FALLBACK: case AL_HEATER_STUCK:
    case AL_COMP_STALL: case AL_COMP_NO_CURRENT: case AL_COMP_STUCK: case AL_DOOR_OPEN:
      return true;
    default:
      return false;
  }
}

static double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

void Controller::begin(uint64_t now_ms, const Persist* restore) {
  p_ = restore ? *restore : Persist();
  now_ = last_ = state_since_ = now_ms;
  comp_off_since_ = heat_off_since_ = now_ms;
  comp_on_since_ = heat_on_since_ = now_ms;
  comp_ = heat_ = false;
  state_ = ST_STARTUP;
  out_ = Outputs();
}

void Controller::enter(State st) {
  state_ = st;
  state_since_ = now_;
  if (st == ST_DEFROST) { heat_on_s_ = 0; due_wait_s_ = 0; }
  if (st == ST_COOL) { run_mark_ = false; nc_checked_ = false; run_start_t_ = NAN; }
  if (st == ST_IDLE) idle_door_s_ = 0;
}

uint32_t Controller::alertMask() const {
  uint32_t m = 0;
  for (int i = 0; i < AL_COUNT; i++) if (alerts_[i]) m |= (1u << i);
  return m;
}

double Controller::hoursToDefrost() const {
  double h = s.defrost_interval_h - p_.run_since_defrost_s / 3600.0;
  double g = s.defrost_max_gap_h - p_.wall_since_defrost_s / 3600.0;
  double r = h < g ? h : g;
  return r < 0 ? 0 : r;
}

bool Controller::defrostDue() const {
  return p_.run_since_defrost_s >= s.defrost_interval_h * 3600.0 ||
         p_.wall_since_defrost_s >= s.defrost_max_gap_h * 3600.0;
}

// Heater pattern from the Whirlpool tech sheet: solid on for the first few
// minutes, then 180 s off / 120 s on until the coil is warm or time runs out.
bool Controller::heaterScheduleOn() const {
  if (state_ != ST_DEFROST) return false;
  uint32_t t = stateSeconds();
  uint32_t cont = s.defrost_cont_min * 60;
  if (t < cont) return true;
  uint32_t period = s.pulse_on_s + s.pulse_off_s;
  if (period == 0 || s.pulse_off_s == 0) return true;
  uint32_t phase = (t - cont) % period;
  return phase >= s.pulse_off_s;
}

// Without the evap sensor, defrost by heater time: learned average plus a
// margin, or 20 minutes if nothing has been learned yet.
double Controller::defrostHeatLimitS() const {
  if (p_.bl.defrosts >= 3 && p_.bl.heat_s > 0) return p_.bl.heat_s * 1.15;
  return 20 * 60;
}

static void ewma(double& avg, double x, uint32_t n) {
  if (avg <= 0 || n == 0) { avg = x; return; }
  double k = n < 200 ? (double)n : 200.0;
  avg += (x - avg) / k;
}

void Controller::recordOnTime(double sec) {
  p_.bl.cycles++;
  ewma(p_.bl.on_s, sec, p_.bl.cycles);
}
void Controller::recordOffTime(double sec) { ewma(p_.bl.off_s, sec, p_.bl.cycles); }
void Controller::recordHeatTime(double sec) {
  p_.bl.defrosts++;
  ewma(p_.bl.heat_s, sec, p_.bl.defrosts);
}

void Controller::updateSensors(const Inputs& in, double dt) {
  // Cabinet: a fault must persist 10 s to count, and the sensor must read
  // sensibly for 30 s before it's trusted again.
  if (s.cab_sensor) {
    bool c = isfinite(in.cab_f) && in.cab_f >= -40 && in.cab_f <= 90;
    if (c) { cab_ = in.cab_f; cab_good_s_ += dt; cab_bad_s_ = 0; }
    else { cab_bad_s_ += dt; cab_good_s_ = 0; }
    if (cab_ok_ && cab_bad_s_ >= 10) cab_ok_ = false;
    if (!cab_ok_ && cab_good_s_ >= 30) cab_ok_ = true;
    if (cab_bad_s_ >= 10) alerts_[AL_SENSOR_CAB] = true;
    if (cab_ok_) alerts_[AL_SENSOR_CAB] = false;
  } else {
    cab_ok_ = false; cab_bad_s_ = cab_good_s_ = 0; alerts_[AL_SENSOR_CAB] = false;
  }

  if (s.evap_sensor) {
    bool e = isfinite(in.evap_f) && in.evap_f >= -50 && in.evap_f <= 110;
    if (e) { evap_ = in.evap_f; evap_good_s_ += dt; evap_bad_s_ = 0; }
    else { evap_bad_s_ += dt; evap_good_s_ = 0; }
    if (evap_ok_ && evap_bad_s_ >= 10) evap_ok_ = false;
    if (!evap_ok_ && evap_good_s_ >= 30) evap_ok_ = true;
    if (evap_bad_s_ >= 10) alerts_[AL_SENSOR_EVAP] = true;
    if (evap_ok_) alerts_[AL_SENSOR_EVAP] = false;
  } else {
    evap_ok_ = false; evap_bad_s_ = evap_good_s_ = 0; alerts_[AL_SENSOR_EVAP] = false;
  }

  if (s.backup_sensor) {
    bool b = isfinite(in.backup_f) && in.backup_f >= -40 && in.backup_f <= 90;
    if (b) { bak_ = in.backup_f; bak_good_s_ += dt; bak_bad_s_ = 0; }
    else { bak_bad_s_ += dt; bak_good_s_ = 0; }
    if (bak_ok_ && bak_bad_s_ >= 10) bak_ok_ = false;
    if (!bak_ok_ && bak_good_s_ >= 30) bak_ok_ = true;
    if (bak_bad_s_ >= 10) alerts_[AL_SENSOR_BACKUP] = true;
    if (bak_ok_) alerts_[AL_SENSOR_BACKUP] = false;
  } else {
    bak_ok_ = false;
    alerts_[AL_SENSOR_BACKUP] = false;
  }

  if (cab_ok_ && bak_ok_ && fabs(cab_ - bak_) > 6.0) mismatch_s_ += dt;
  else mismatch_s_ = 0;
  alerts_[AL_SENSOR_MISMATCH] = mismatch_s_ >= 1800;
}

void Controller::updateCurrent(const Inputs& in, double dt) {
  if (!s.current_sensor) {
    alerts_[AL_CURRENT_SENSOR] = alerts_[AL_COMP_NO_CURRENT] = false;
    alerts_[AL_HEATER_NO_CURRENT] = alerts_[AL_COMP_STALL] = false;
    heat_stuck_i_ = comp_stuck_i_ = false;
    stall_s_ = 0;
    return;
  }
  bool ok = isfinite(in.amps) && in.amps >= 0 && in.amps < 20;
  if (!ok) {
    amps_bad_s_ += dt;
    if (amps_bad_s_ >= 30) alerts_[AL_CURRENT_SENSOR] = true;
    stall_s_ = 0;
    return;
  }
  amps_bad_s_ = 0;
  alerts_[AL_CURRENT_SENSOR] = false;

  const double A = in.amps;
  const bool c = out_.comp, h = out_.heater;  // what was commanded last step
  const double c_on = c ? (now_ - comp_on_since_) / 1000.0 : 0;
  const double c_off = c ? 0 : (now_ - comp_off_since_) / 1000.0;
  const double h_on = h ? (now_ - heat_on_since_) / 1000.0 : 0;
  const double h_off = h ? 0 : (now_ - heat_off_since_) / 1000.0;

  // Stall: sustained high draw while starting/running.
  if (c && A >= s.stall_a) stall_s_ += dt; else stall_s_ = 0;
  if (stall_s_ >= s.stall_s) {
    stalled_ = true;
    stall_s_ = 0;
    stalls_++;
    if (stalls_ >= 3) alerts_[AL_COMP_STALL] = true;
  }
  if (c && c_on >= 300 && A < s.stall_a) { stalls_ = 0; alerts_[AL_COMP_STALL] = false; }

  // Compressor commanded on but nothing drawing current.
  if (c && c_on >= 20) {
    if (A < s.comp_min_a) comp_low_s_ += dt;
    else { comp_low_s_ = 0; alerts_[AL_COMP_NO_CURRENT] = false; }
  }
  if (comp_low_s_ >= 30) alerts_[AL_COMP_NO_CURRENT] = true;

  // Heater commanded on but nothing drawing current.
  if (h && h_on >= 10) {
    if (A < s.heater_min_a) heat_low_s_ += dt;
    else { heat_low_s_ = 0; alerts_[AL_HEATER_NO_CURRENT] = false; }
  }
  if (heat_low_s_ >= 10) alerts_[AL_HEATER_NO_CURRENT] = true;

  // Stuck relays: counters rise while the evidence is there and fall when it
  // isn't, so a brief blip (door light, startup surge) doesn't trigger them.
  const double h_thr = c ? s.comp_max_a + s.heater_min_a : s.heater_min_a;
  bool hs = !h && h_off >= 20 && A > h_thr;
  heat_stuck_s_ = clampd(heat_stuck_s_ + (hs ? dt : -dt), 0, 60);
  if (heat_stuck_s_ >= 30) heat_stuck_i_ = true;
  if (heat_stuck_s_ <= 0) heat_stuck_i_ = false;

  bool cs = !c && !h && c_off >= 120 && h_off >= 20 && A > s.off_max_a && A < s.heater_min_a;
  comp_stuck_s_ = clampd(comp_stuck_s_ + (cs ? dt : -dt), 0, 240);
  if (comp_stuck_s_ >= 120) comp_stuck_i_ = true;
  if (comp_stuck_s_ <= 0) comp_stuck_i_ = false;
}

void Controller::updateTempAlarms(double dt) {
  const bool have_t = isfinite(mon_t_);
  const double hi = s.setpoint_f + s.diff_f / 2, lo = s.setpoint_f - s.diff_f / 2;

  // Too warm for too long (defrost and drip don't count toward the timer).
  if (have_t) {
    if (mon_t_ > s.warm_alarm_f && state_ != ST_DEFROST && state_ != ST_DRIP) warm_s_ += dt;
    else if (mon_t_ < s.warm_alarm_f - 3) { warm_s_ = 0; alerts_[AL_WARM] = false; }
    if (warm_s_ >= s.warm_alarm_min * 60.0) alerts_[AL_WARM] = true;
  }

  // Not cooling: 10 min into a run, note the temp; at 30 min it should be lower.
  if (state_ == ST_COOL && have_t) {
    double on = (now_ - comp_on_since_) / 1000.0;
    if (!run_mark_ && on >= 600) { run_mark_ = true; run_start_t_ = mon_t_; }
    if (run_mark_ && !nc_checked_ && on >= 1800) {
      nc_checked_ = true;
      if (mon_t_ > run_start_t_ - 0.5 && mon_t_ > hi) alerts_[AL_NOT_COOLING] = true;
    }
    alerts_[AL_LONG_RUN] = alerts_[AL_LONG_RUN] || on >= s.long_run_h * 3600.0;
  }

  // Heater stuck (by temperature): coil warm while not defrosting.
  // (A coil merely following a warm cabinet, e.g. dead compressor, doesn't count.)
  bool coil_hot = evap_ok_ && evap_ > 40 && (cab_ok_ ? evap_ > cab_ + 15 : evap_ > 60);
  bool eh = coil_hot && state_ != ST_DEFROST && state_ != ST_DRIP && state_ != ST_TEST;
  evap_hot_s_ = clampd(evap_hot_s_ + (eh ? dt : -dt), 0, 1200);
  if (evap_hot_s_ >= 600) heat_stuck_t_ = true;
  if (evap_hot_s_ <= 0) heat_stuck_t_ = false;

  // Compressor stuck (by temperature): idle for 30+ min yet far below cut-out.
  bool ci = have_t && state_ == ST_IDLE && stateSeconds() >= 1800 && mon_t_ < lo - 8;
  cold_idle_s_ = clampd(cold_idle_s_ + (ci ? dt : -dt), 0, 1200);
  if (cold_idle_s_ >= 600) comp_stuck_t_ = true;
  if (cold_idle_s_ <= 0) comp_stuck_t_ = false;

  alerts_[AL_HEATER_STUCK] = heat_stuck_i_ || heat_stuck_t_;
  alerts_[AL_COMP_STUCK] = comp_stuck_i_ || comp_stuck_t_;
}

void Controller::updateDoorSupply(const Inputs& in, double dt) {
  if (s.door_sensor) {
    int8_t prev = door_;
    door_ = in.door;
    if (door_ == 1 && prev == 0) door_opens_++;
    door_bad_s_ = (door_ == -2) ? door_bad_s_ + dt : 0;
    if (door_bad_s_ >= 10) alerts_[AL_SENSOR_DOOR] = true;
    if (door_ != -2) alerts_[AL_SENSOR_DOOR] = false;
    bool open = door_ == 1;
    door_open_s_ = open ? door_open_s_ + dt : 0;
    if (open && state_ == ST_IDLE) idle_door_s_ += dt;
    if (door_open_s_ >= s.door_alarm_min * 60.0) alerts_[AL_DOOR_OPEN] = true;
    if (!open) alerts_[AL_DOOR_OPEN] = false;
  } else {
    door_ = -1;
    door_open_s_ = door_bad_s_ = idle_door_s_ = 0;
    alerts_[AL_DOOR_OPEN] = alerts_[AL_SENSOR_DOOR] = false;
  }

  if (s.v5_sensor && isfinite(in.v5)) {
    if (in.v5 < s.v5_low_v) { v5_low_s_ += dt; v5_ok_s_ = 0; }
    else if (in.v5 > s.v5_low_v + 0.15) { v5_ok_s_ += dt; v5_low_s_ = 0; }
    if (v5_low_s_ >= 10) alerts_[AL_SUPPLY_LOW] = true;
    if (v5_ok_s_ >= 30) alerts_[AL_SUPPLY_LOW] = false;
  } else {
    v5_low_s_ = v5_ok_s_ = 0;
    alerts_[AL_SUPPLY_LOW] = false;
  }
}

// Baseline test: stats, plus bail-outs if the real temperature drifts too far
// or something is actually broken.
void Controller::updateTest(double dt) {
  TestStats& t = p_.test;
  if (!t.active) return;
  const double hi = s.setpoint_f + s.diff_f / 2, lo = s.setpoint_f - s.diff_f / 2;
  t.elapsed_s += dt;
  t.limit_s = s.bltest_max_h > 0 ? s.bltest_max_h * 3600.0 : 0;  // follows the setting live
  if (cab_ok_) {
    t.t_sum += cab_ * dt;
    t.t_time += dt;
    if (cab_ < t.t_min) t.t_min = cab_;
    if (cab_ > t.t_max) t.t_max = cab_;
    if (cab_ > hi + 1 || cab_ < lo - 1) t.out_band_s += dt;
  }
  if (out_.comp) t.comp_on_s += dt;
  if (state_ == ST_DEFROST && evap_ok_ && evap_ > t.cur_peak) t.cur_peak = evap_;

  if (alerts_[AL_SENSOR_CAB]) { endTest(TE_SENSOR); return; }
  bool defr = state_ == ST_DEFROST || state_ == ST_DRIP ||
              (drip_end_ && (now_ - drip_end_) < s.bltest_grace_min * 60000ULL);  // still recovering
  bt_warm_s_ = (cab_ok_ && !defr && cab_ > s.setpoint_f + s.bltest_hi_f) ? bt_warm_s_ + dt : 0;
  bt_cold_s_ = (cab_ok_ && cab_ < s.setpoint_f - s.bltest_lo_f) ? bt_cold_s_ + dt : 0;
  if (bt_warm_s_ >= 600) { endTest(TE_WARM); return; }
  if (bt_cold_s_ >= 600) { endTest(TE_COLD); return; }
  static const Alert FAULTS[] = {AL_WARM, AL_COMP_STUCK, AL_HEATER_STUCK, AL_COMP_STALL,
                                 AL_HEATER_NO_CURRENT, AL_COMP_NO_CURRENT, AL_NOT_COOLING};
  for (Alert a : FAULTS) if (alerts_[a]) { endTest(TE_FAULT, a); return; }
  if (t.limit_s > 0 && t.elapsed_s >= t.limit_s) endTest(TE_LIMIT);
}

void Controller::endTest(uint8_t reason, uint8_t alert) {
  p_.test.active = false;
  p_.test.end_reason = reason;
  p_.test.end_alert = alert;
  bt_warm_s_ = bt_cold_s_ = 0;
}

bool Controller::cmdBaselineTest(bool on) {
  if (!on) {
    if (!p_.test.active) { refusal_ = "no test running"; return false; }
    endTest(TE_USER);
    return true;
  }
  if (p_.test.active) { refusal_ = "test already running"; return false; }
  if (!p_.bl.ready()) { refusal_ = "baseline still learning"; return false; }
  if (!cab_ok_) { refusal_ = "needs the cabinet sensor to watch the test"; return false; }
  if (state_ == ST_STARTUP || state_ == ST_TEST) { refusal_ = "busy, try again in a minute"; return false; }
  TestStats t;
  t.active = true;
  t.limit_s = s.bltest_max_h > 0 ? s.bltest_max_h * 3600.0 : 0;
  double cyc = p_.bl.on_s + p_.bl.off_s;
  t.base_duty = cyc > 0 ? p_.bl.on_s / cyc : 0;
  p_.test = t;
  bt_warm_s_ = bt_cold_s_ = 0;
  return true;
}

Outputs Controller::step(const Inputs& in) {
  now_ = in.now_ms;
  double dt = (now_ >= last_) ? (now_ - last_) / 1000.0 : 0;
  if (dt > 3600) dt = 0;  // clock jump guard
  last_ = now_;
  p_.wall_since_defrost_s += dt;

  updateSensors(in, dt);

  mon_t_ = cab_ok_ ? cab_ : (s.backup_sensor && bak_ok_ ? bak_ : NAN);
  const bool testing = p_.test.active;
  if (testing) { src_ = SRC_BASELINE; ctrl_t_ = NAN; }
  else if (cab_ok_) { src_ = SRC_CAB; ctrl_t_ = cab_; }
  else if (s.backup_sensor && bak_ok_) { src_ = SRC_BACKUP; ctrl_t_ = bak_; }
  else { src_ = SRC_BASELINE; ctrl_t_ = NAN; }
  alerts_[AL_FALLBACK] = (src_ == SRC_BASELINE) && state_ != ST_STARTUP && !testing;
  const bool use_evap = evap_ok_ && !testing;

  const double hi = s.setpoint_f + s.diff_f / 2, lo = s.setpoint_f - s.diff_f / 2;
  if (src_ != SRC_BASELINE) {
    if (ctrl_t_ >= hi) demand_ = true;
    else if (ctrl_t_ <= lo) demand_ = false;
  }

  updateCurrent(in, dt);
  updateDoorSupply(in, dt);
  alerts_[AL_COMP_START] = s.current_sensor && in.comp_health == 2;
  updateTempAlarms(dt);
  updateTest(dt);

  const uint32_t ss = stateSeconds();
  const double fb_on = (p_.bl.ready() ? p_.bl.on_s : 1200.0) * s.fallback_bias;
  const double fb_off = (p_.bl.ready() && p_.bl.off_s > 0 ? p_.bl.off_s : 1200.0) / s.fallback_bias;

  switch (state_) {
    case ST_TEST:
      if (now_ >= test_end_ || stalled_) cmdEndTest();
      break;

    case ST_STARTUP:
      if (ss >= s.startup_delay_s) enter(ST_IDLE);
      break;

    case ST_IDLE: {
      if (force_defrost_ || defrostDue()) { count_next_off_ = false; enter(ST_DEFROST); break; }
      double off = skip_rest_ ? 1e9 : (now_ - comp_off_since_) / 1000.0;  // skipped: treat as fully rested
      // On the baseline pattern, a long door opening cuts the rest short.
      bool want = (src_ != SRC_BASELINE) ? demand_ : (off >= fb_off || idle_door_s_ >= 60);
      if (want && off >= s.min_off_s) enter(ST_COOL);
      break;
    }

    case ST_COOL: {
      double on = (now_ - comp_on_since_) / 1000.0;
      p_.run_since_defrost_s += dt;
      if (stalled_) { stalled_ = false; count_next_off_ = false; enter(ST_IDLE); break; }
      if (force_defrost_) { count_next_off_ = false; enter(ST_DEFROST); break; }
      // Due mid-run: let the run finish normally (cabinet is coldest right after),
      // then IDLE starts the defrost. Cap the wait in case the run never ends.
      if (defrostDue()) {
        due_wait_s_ += dt;
        if (due_wait_s_ >= s.defrost_wait_min * 60.0) { count_next_off_ = false; enter(ST_DEFROST); break; }
      }
      bool stop = (src_ != SRC_BASELINE) ? !demand_ : (on >= fb_on);
      if (stop && on >= s.min_on_s) {
        if (src_ != SRC_BASELINE) {
          recordOnTime(on);
          alerts_[AL_NOT_COOLING] = false;
          alerts_[AL_LONG_RUN] = false;
        }
        count_next_off_ = (src_ != SRC_BASELINE) && !defrostDue();
        enter(ST_IDLE);
      }
      break;
    }

    case ST_DEFROST: {
      if (out_.heater) heat_on_s_ += dt;
      bool done = false, timeout = false;
      if (end_defrost_) done = true;
      else if (use_evap && evap_ >= s.defrost_end_f) done = true;
      else if (!use_evap && heat_on_s_ >= defrostHeatLimitS()) done = true;
      if (!done && ss >= s.defrost_max_min * 60) { done = true; timeout = true; }
      if (done) {
        if (p_.test.active) {
          TestStats& t = p_.test;
          t.defrosts++;
          if (t.cur_peak > -1e8) {
            t.def_peak_sum += t.cur_peak;
            if (t.cur_peak < t.def_peak_min) t.def_peak_min = t.cur_peak;
          }
          t.cur_peak = -1e9;
        }
        if (!timeout && !end_defrost_ && use_evap) {
          recordHeatTime(heat_on_s_);
          timeouts_ = 0;
          alerts_[AL_DEFROST_TIMEOUT] = false;
        }
        if (timeout && use_evap && ++timeouts_ >= 2) alerts_[AL_DEFROST_TIMEOUT] = true;
        p_.run_since_defrost_s = 0;
        p_.wall_since_defrost_s = 0;
        force_defrost_ = end_defrost_ = false;
        enter(ST_DRIP);
      }
      break;
    }

    case ST_DRIP:
      if (ss >= s.drip_min * 60) { drip_end_ = now_; enter(ST_IDLE); }
      break;

    default:
      enter(ST_IDLE);
      break;
  }
  stalled_ = false;

  Outputs o;
  if (state_ == ST_TEST) { o.comp = test_comp_; o.heater = test_heat_; }
  else { o.comp = (state_ == ST_COOL); o.heater = heaterScheduleOn(); }
  if (o.comp && o.heater) o.heater = false;  // never both

  if (o.comp && !comp_) {
    if (count_next_off_ && state_ == ST_COOL) recordOffTime((now_ - comp_off_since_) / 1000.0);
    count_next_off_ = false;
    comp_on_since_ = now_;
    skip_rest_ = false;
  }
  if (!o.comp && comp_) { comp_off_since_ = now_; skip_rest_ = false; }
  if (o.heater && !heat_) heat_on_since_ = now_;
  if (!o.heater && heat_) heat_off_since_ = now_;
  comp_ = o.comp;
  heat_ = o.heater;
  out_ = o;
  return o;
}

bool Controller::cmdDefrost() {
  if (state_ == ST_STARTUP) { refusal_ = "still starting up"; return false; }
  if (state_ == ST_TEST) { refusal_ = "relay test running"; return false; }
  if (state_ == ST_DEFROST || state_ == ST_DRIP) { refusal_ = "already defrosting"; return false; }
  force_defrost_ = true;
  return true;
}

bool Controller::cmdEndDefrost() {
  if (state_ != ST_DEFROST) { refusal_ = "not defrosting"; return false; }
  end_defrost_ = true;
  return true;
}

bool Controller::cmdTest(bool comp, bool heater, uint32_t seconds) {
  if (comp && heater) { refusal_ = "one relay at a time"; return false; }
  if (!comp && !heater) { refusal_ = "nothing selected"; return false; }
  // No rest-time check here: the app asks for a second press first (see
  // network.cpp). The normal controller still waits min_off_s after a test.
  if (seconds < 1) seconds = 1;
  if (seconds > 120) seconds = 120;
  if (heater && seconds > 60) seconds = 60;
  test_comp_ = comp;
  test_heat_ = heater;
  test_end_ = now_ + (uint64_t)seconds * 1000;
  count_next_off_ = false;
  force_defrost_ = end_defrost_ = false;
  enter(ST_TEST);
  return true;
}

void Controller::cmdSkipWait() {
  skip_rest_ = true;
  if (state_ == ST_STARTUP) enter(ST_IDLE);
}

void Controller::cmdEndTest() {
  test_comp_ = test_heat_ = false;
  if (state_ == ST_TEST) enter(ST_IDLE);
}

}  // namespace fc
