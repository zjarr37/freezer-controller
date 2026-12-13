// JavaScript port of the control core (control.cpp) and freezer model
// (model.cpp), line for line, used by the playable demo. sim/crosscheck.js
// replays traces from the C++ simulator through this file and confirms the
// outputs match exactly, so the demo behaves like the real firmware.
(function (root) {
  'use strict';
  const ST = { STARTUP: 0, IDLE: 1, COOL: 2, DEFROST: 3, DRIP: 4, TEST: 5 };
  const STATE_NAMES = ['STARTUP', 'IDLE', 'COOL', 'DEFROST', 'DRIP', 'TEST'];
  const SRC = { CAB: 0, BACKUP: 1, BASELINE: 2 };
  const SRC_NAMES = ['cab', 'backup', 'baseline'];
  const ALERT_CODES = ['SENSOR_CAB', 'SENSOR_EVAP', 'SENSOR_BACKUP', 'SENSOR_MISMATCH', 'FALLBACK',
    'WARM', 'NOT_COOLING', 'LONG_RUN', 'DEFROST_TIMEOUT', 'HEATER_NO_CURRENT', 'HEATER_STUCK',
    'COMP_NO_CURRENT', 'COMP_STUCK', 'COMP_STALL', 'CURRENT_SENSOR', 'DOOR_OPEN', 'SENSOR_DOOR', 'SUPPLY_LOW', 'COMP_START'];
  const ALERT_TEXT = ['Cabinet sensor fault', 'Evap sensor fault', 'Backup sensor not reading',
    'Cabinet and backup sensors disagree', 'Running on baseline pattern (no temp sensor)',
    'Freezer too warm', 'Compressor running but not cooling', 'Compressor running nonstop',
    'Defrost keeps hitting time limit', 'Heater on but drawing no current',
    'Heater on when it should be off', 'Compressor on but drawing no current',
    'Compressor on when it should be off', 'Compressor stalling on start', 'Current sensor not reading',
    'Door left open', 'Door sensor fault', '5 V supply low', 'Compressor hard starting'];
  const CRITICAL = new Set(['WARM', 'NOT_COOLING', 'FALLBACK', 'HEATER_STUCK', 'COMP_STALL',
    'COMP_NO_CURRENT', 'COMP_STUCK', 'DOOR_OPEN']);
  const AL = {}; ALERT_CODES.forEach((c, i) => { AL[c] = i; });
  const AL_COUNT = ALERT_CODES.length;

  function defaultSettings() {
    return {
      setpoint_f: 0.0, diff_f: 4.0, min_off_s: 300, min_on_s: 120, startup_delay_s: 180,
      defrost_interval_h: 8.0, defrost_max_gap_h: 48.0, defrost_end_f: 50.0, defrost_max_min: 55,
      defrost_cont_min: 5, pulse_on_s: 120, pulse_off_s: 180, drip_min: 5,
      warm_alarm_f: 15.0, warm_alarm_min: 45, long_run_h: 6.0,
      cab_sensor: true, evap_sensor: true, backup_sensor: false, current_sensor: true,
      door_sensor: false, v5_sensor: false, door_alarm_min: 5, v5_low_v: 4.6,
      bltest_max_h: 24, bltest_hi_f: 8, bltest_lo_f: 10,
      comp_min_a: 0.4, comp_max_a: 2.2, heater_min_a: 1.8, off_max_a: 0.8, stall_a: 4.5, stall_s: 4,
      fallback_bias: 1.15, defrost_wait_min: 60, bltest_grace_min: 30,
      mains_v: 120, pf_comp: 0.80, kwh_price: 0.15, ecal_t0: 0,
    };
  }
  function newBaseline() { return { on_s: 0, off_s: 0, heat_s: 0, cycles: 0, defrosts: 0 }; }
  const blReady = (b) => b.cycles >= 20;
  const TE = { NONE: 0, USER: 1, LIMIT: 2, WARM: 3, COLD: 4, FAULT: 5, SENSOR: 6 };
  function newTest() {
    return { active: false, end_reason: 0, end_alert: 0, elapsed_s: 0, limit_s: 0, t_sum: 0, t_time: 0,
      t_min: 1e9, t_max: -1e9, out_band_s: 0, comp_on_s: 0, defrosts: 0, def_peak_sum: 0, def_peak_min: 1e9,
      cur_peak: -1e9, base_duty: 0 };
  }
  function newPersist() { return { run_since_defrost_s: 0, wall_since_defrost_s: 0, bl: newBaseline(), test: newTest() }; }
  const clone = (o) => JSON.parse(JSON.stringify(o));
  const fin = (v) => typeof v === 'number' && isFinite(v);
  const clampd = (v, lo, hi) => (v < lo ? lo : (v > hi ? hi : v));
  const idiv = (a, b) => Math.floor(a / b);

  class Controller {
    constructor() { this.s = defaultSettings(); this._reset(); }
    _reset() {
      this.p = newPersist();
      this.state_ = ST.STARTUP; this.now = 0; this.last = 0; this.state_since = 0;
      this.comp_on_since = 0; this.comp_off_since = 0; this.comp_ = false; this.count_next_off = false;
      this.out_ = { comp: false, heater: false };
      this.alerts = new Array(AL_COUNT).fill(false);
      this.cab_ = NaN; this.evap_ = NaN; this.bak_ = NaN; this.ctrl_t = NaN;
      this.cab_ok = false; this.evap_ok = false; this.bak_ok = false;
      this.cab_bad_s = 0; this.cab_good_s = 0; this.evap_bad_s = 0; this.evap_good_s = 0;
      this.bak_bad_s = 0; this.bak_good_s = 0; this.mismatch_s = 0;
      this.src = SRC.CAB; this.demand = false; this.mon_t = NaN;
      this.door_ = -1; this.door_opens = 0; this.door_open_s = 0; this.door_bad_s = 0; this.idle_door_s = 0;
      this.v5_low_s = 0; this.v5_ok_s = 0; this.bt_warm_s = 0; this.bt_cold_s = 0;
      this.force_defrost = false; this.end_defrost = false; this.heat_on_s = 0; this.timeouts = 0; this.due_wait_s = 0; this.drip_end = 0;
      this.heat_on_since = 0; this.heat_off_since = 0; this.heat_ = false;
      this.comp_low_s = 0; this.heat_low_s = 0; this.heat_stuck_s = 0; this.comp_stuck_s = 0;
      this.stall_s = 0; this.amps_bad_s = 0; this.heat_stuck_i = false; this.comp_stuck_i = false;
      this.stalls = 0; this.stalled = false;
      this.warm_s = 0; this.evap_hot_s = 0; this.cold_idle_s = 0;
      this.heat_stuck_t = false; this.comp_stuck_t = false;
      this.run_start_t = NaN; this.run_mark = false; this.nc_checked = false;
      this.test_comp = false; this.test_heat = false; this.test_end = 0; this.refusal = ''; this.skip_rest = false;
    }
    begin(now_ms, restore) {
      const s = this.s; this._reset(); this.s = s;
      this.p = restore ? clone(restore) : newPersist();
      if (!this.p.test) this.p.test = newTest();
      this.now = this.last = this.state_since = now_ms;
      this.comp_off_since = this.heat_off_since = now_ms;
      this.comp_on_since = this.heat_on_since = now_ms;
      this.comp_ = this.heat_ = false;
      this.state_ = ST.STARTUP;
      this.out_ = { comp: false, heater: false };
    }
    enter(st) {
      this.state_ = st; this.state_since = this.now;
      if (st === ST.DEFROST) { this.heat_on_s = 0; this.due_wait_s = 0; }
      if (st === ST.COOL) { this.run_mark = false; this.nc_checked = false; this.run_start_t = NaN; }
      if (st === ST.IDLE) this.idle_door_s = 0;
    }
    stateSeconds() { return idiv(this.now - this.state_since, 1000); }
    alertMask() { let m = 0; for (let i = 0; i < AL_COUNT; i++) if (this.alerts[i]) m |= (1 << i); return m >>> 0; }
    hoursToDefrost() {
      const s = this.s, p = this.p;
      const h = s.defrost_interval_h - p.run_since_defrost_s / 3600.0;
      const g = s.defrost_max_gap_h - p.wall_since_defrost_s / 3600.0;
      const r = h < g ? h : g; return r < 0 ? 0 : r;
    }
    restoreBaseline(b) { this.p.bl = Object.assign(newBaseline(), b); }
    defrostWaiting() { return this.due_wait_s > 0; }
    defrostDue() {
      return this.p.run_since_defrost_s >= this.s.defrost_interval_h * 3600.0 ||
        this.p.wall_since_defrost_s >= this.s.defrost_max_gap_h * 3600.0;
    }
    heaterScheduleOn() {
      const s = this.s;
      if (this.state_ !== ST.DEFROST) return false;
      const t = this.stateSeconds(), cont = s.defrost_cont_min * 60;
      if (t < cont) return true;
      const period = s.pulse_on_s + s.pulse_off_s;
      if (period === 0 || s.pulse_off_s === 0) return true;
      return ((t - cont) % period) >= s.pulse_off_s;
    }
    defrostHeatLimitS() {
      const b = this.p.bl;
      if (b.defrosts >= 3 && b.heat_s > 0) return b.heat_s * 1.15;
      return 20 * 60;
    }
    static ewma(obj, key, x, n) {
      if (obj[key] <= 0 || n === 0) { obj[key] = x; return; }
      const k = n < 200 ? n : 200.0; obj[key] += (x - obj[key]) / k;
    }
    recordOnTime(sec) { this.p.bl.cycles++; Controller.ewma(this.p.bl, 'on_s', sec, this.p.bl.cycles); }
    recordOffTime(sec) { Controller.ewma(this.p.bl, 'off_s', sec, this.p.bl.cycles); }
    recordHeatTime(sec) { this.p.bl.defrosts++; Controller.ewma(this.p.bl, 'heat_s', sec, this.p.bl.defrosts); }

    updateSensors(inp, dt) {
      const s = this.s, A = this.alerts;
      if (s.cab_sensor) {
        const c = fin(inp.cab_f) && inp.cab_f >= -40 && inp.cab_f <= 90;
        if (c) { this.cab_ = inp.cab_f; this.cab_good_s += dt; this.cab_bad_s = 0; } else { this.cab_bad_s += dt; this.cab_good_s = 0; }
        if (this.cab_ok && this.cab_bad_s >= 10) this.cab_ok = false;
        if (!this.cab_ok && this.cab_good_s >= 30) this.cab_ok = true;
        if (this.cab_bad_s >= 10) A[AL.SENSOR_CAB] = true;
        if (this.cab_ok) A[AL.SENSOR_CAB] = false;
      } else { this.cab_ok = false; this.cab_bad_s = this.cab_good_s = 0; A[AL.SENSOR_CAB] = false; }

      if (s.evap_sensor) {
        const e = fin(inp.evap_f) && inp.evap_f >= -50 && inp.evap_f <= 110;
        if (e) { this.evap_ = inp.evap_f; this.evap_good_s += dt; this.evap_bad_s = 0; } else { this.evap_bad_s += dt; this.evap_good_s = 0; }
        if (this.evap_ok && this.evap_bad_s >= 10) this.evap_ok = false;
        if (!this.evap_ok && this.evap_good_s >= 30) this.evap_ok = true;
        if (this.evap_bad_s >= 10) A[AL.SENSOR_EVAP] = true;
        if (this.evap_ok) A[AL.SENSOR_EVAP] = false;
      } else { this.evap_ok = false; this.evap_bad_s = this.evap_good_s = 0; A[AL.SENSOR_EVAP] = false; }

      if (s.backup_sensor) {
        const b = fin(inp.backup_f) && inp.backup_f >= -40 && inp.backup_f <= 90;
        if (b) { this.bak_ = inp.backup_f; this.bak_good_s += dt; this.bak_bad_s = 0; } else { this.bak_bad_s += dt; this.bak_good_s = 0; }
        if (this.bak_ok && this.bak_bad_s >= 10) this.bak_ok = false;
        if (!this.bak_ok && this.bak_good_s >= 30) this.bak_ok = true;
        if (this.bak_bad_s >= 10) A[AL.SENSOR_BACKUP] = true;
        if (this.bak_ok) A[AL.SENSOR_BACKUP] = false;
      } else { this.bak_ok = false; A[AL.SENSOR_BACKUP] = false; }

      if (this.cab_ok && this.bak_ok && Math.abs(this.cab_ - this.bak_) > 6.0) this.mismatch_s += dt; else this.mismatch_s = 0;
      A[AL.SENSOR_MISMATCH] = this.mismatch_s >= 1800;
    }

    updateCurrent(inp, dt) {
      const s = this.s, AA = this.alerts;
      if (!s.current_sensor) {
        AA[AL.CURRENT_SENSOR] = AA[AL.COMP_NO_CURRENT] = false;
        AA[AL.HEATER_NO_CURRENT] = AA[AL.COMP_STALL] = false;
        this.heat_stuck_i = this.comp_stuck_i = false; this.stall_s = 0; return;
      }
      const ok = fin(inp.amps) && inp.amps >= 0 && inp.amps < 20;
      if (!ok) {
        this.amps_bad_s += dt;
        if (this.amps_bad_s >= 30) AA[AL.CURRENT_SENSOR] = true;
        this.stall_s = 0; return;
      }
      this.amps_bad_s = 0; AA[AL.CURRENT_SENSOR] = false;
      const A = inp.amps, c = this.out_.comp, h = this.out_.heater, now = this.now;
      const c_on = c ? (now - this.comp_on_since) / 1000.0 : 0;
      const c_off = c ? 0 : (now - this.comp_off_since) / 1000.0;
      const h_on = h ? (now - this.heat_on_since) / 1000.0 : 0;
      const h_off = h ? 0 : (now - this.heat_off_since) / 1000.0;

      if (c && A >= s.stall_a) this.stall_s += dt; else this.stall_s = 0;
      if (this.stall_s >= s.stall_s) {
        this.stalled = true; this.stall_s = 0; this.stalls++;
        if (this.stalls >= 3) AA[AL.COMP_STALL] = true;
      }
      if (c && c_on >= 300 && A < s.stall_a) { this.stalls = 0; AA[AL.COMP_STALL] = false; }

      if (c && c_on >= 20) {
        if (A < s.comp_min_a) this.comp_low_s += dt; else { this.comp_low_s = 0; AA[AL.COMP_NO_CURRENT] = false; }
      }
      if (this.comp_low_s >= 30) AA[AL.COMP_NO_CURRENT] = true;

      if (h && h_on >= 10) {
        if (A < s.heater_min_a) this.heat_low_s += dt; else { this.heat_low_s = 0; AA[AL.HEATER_NO_CURRENT] = false; }
      }
      if (this.heat_low_s >= 10) AA[AL.HEATER_NO_CURRENT] = true;

      const h_thr = c ? s.comp_max_a + s.heater_min_a : s.heater_min_a;
      const hs = !h && h_off >= 20 && A > h_thr;
      this.heat_stuck_s = clampd(this.heat_stuck_s + (hs ? dt : -dt), 0, 60);
      if (this.heat_stuck_s >= 30) this.heat_stuck_i = true;
      if (this.heat_stuck_s <= 0) this.heat_stuck_i = false;

      const cs = !c && !h && c_off >= 120 && h_off >= 20 && A > s.off_max_a && A < s.heater_min_a;
      this.comp_stuck_s = clampd(this.comp_stuck_s + (cs ? dt : -dt), 0, 240);
      if (this.comp_stuck_s >= 120) this.comp_stuck_i = true;
      if (this.comp_stuck_s <= 0) this.comp_stuck_i = false;
    }

    updateTempAlarms(dt) {
      const s = this.s, A = this.alerts;
      const have_t = fin(this.mon_t);
      const hi = s.setpoint_f + s.diff_f / 2, lo = s.setpoint_f - s.diff_f / 2;
      if (have_t) {
        if (this.mon_t > s.warm_alarm_f && this.state_ !== ST.DEFROST && this.state_ !== ST.DRIP) this.warm_s += dt;
        else if (this.mon_t < s.warm_alarm_f - 3) { this.warm_s = 0; A[AL.WARM] = false; }
        if (this.warm_s >= s.warm_alarm_min * 60.0) A[AL.WARM] = true;
      }
      if (this.state_ === ST.COOL && have_t) {
        const on = (this.now - this.comp_on_since) / 1000.0;
        if (!this.run_mark && on >= 600) { this.run_mark = true; this.run_start_t = this.mon_t; }
        if (this.run_mark && !this.nc_checked && on >= 1800) {
          this.nc_checked = true;
          if (this.mon_t > this.run_start_t - 0.5 && this.mon_t > hi) A[AL.NOT_COOLING] = true;
        }
        A[AL.LONG_RUN] = A[AL.LONG_RUN] || on >= s.long_run_h * 3600.0;
      }
      const coil_hot = this.evap_ok && this.evap_ > 40 && (this.cab_ok ? this.evap_ > this.cab_ + 15 : this.evap_ > 60);
      const eh = coil_hot && this.state_ !== ST.DEFROST && this.state_ !== ST.DRIP && this.state_ !== ST.TEST;
      this.evap_hot_s = clampd(this.evap_hot_s + (eh ? dt : -dt), 0, 1200);
      if (this.evap_hot_s >= 600) this.heat_stuck_t = true;
      if (this.evap_hot_s <= 0) this.heat_stuck_t = false;
      const ci = have_t && this.state_ === ST.IDLE && this.stateSeconds() >= 1800 && this.mon_t < lo - 8;
      this.cold_idle_s = clampd(this.cold_idle_s + (ci ? dt : -dt), 0, 1200);
      if (this.cold_idle_s >= 600) this.comp_stuck_t = true;
      if (this.cold_idle_s <= 0) this.comp_stuck_t = false;
      A[AL.HEATER_STUCK] = this.heat_stuck_i || this.heat_stuck_t;
      A[AL.COMP_STUCK] = this.comp_stuck_i || this.comp_stuck_t;
    }

    updateDoorSupply(inp, dt) {
      const s = this.s, A = this.alerts;
      const door = inp.door == null ? -1 : inp.door;
      if (s.door_sensor) {
        const prev = this.door_;
        this.door_ = door;
        if (this.door_ === 1 && prev === 0) this.door_opens++;
        this.door_bad_s = (this.door_ === -2) ? this.door_bad_s + dt : 0;
        if (this.door_bad_s >= 10) A[AL.SENSOR_DOOR] = true;
        if (this.door_ !== -2) A[AL.SENSOR_DOOR] = false;
        const open = this.door_ === 1;
        this.door_open_s = open ? this.door_open_s + dt : 0;
        if (open && this.state_ === ST.IDLE) this.idle_door_s += dt;
        if (this.door_open_s >= s.door_alarm_min * 60.0) A[AL.DOOR_OPEN] = true;
        if (!open) A[AL.DOOR_OPEN] = false;
      } else {
        this.door_ = -1; this.door_open_s = this.door_bad_s = this.idle_door_s = 0;
        A[AL.DOOR_OPEN] = A[AL.SENSOR_DOOR] = false;
      }
      if (s.v5_sensor && fin(inp.v5)) {
        if (inp.v5 < s.v5_low_v) { this.v5_low_s += dt; this.v5_ok_s = 0; }
        else if (inp.v5 > s.v5_low_v + 0.15) { this.v5_ok_s += dt; this.v5_low_s = 0; }
        if (this.v5_low_s >= 10) A[AL.SUPPLY_LOW] = true;
        if (this.v5_ok_s >= 30) A[AL.SUPPLY_LOW] = false;
      } else { this.v5_low_s = this.v5_ok_s = 0; A[AL.SUPPLY_LOW] = false; }
    }
    updateTest(dt) {
      const s = this.s, t = this.p.test, A = this.alerts;
      if (!t.active) return;
      const hi = s.setpoint_f + s.diff_f / 2, lo = s.setpoint_f - s.diff_f / 2;
      t.elapsed_s += dt; t.limit_s = s.bltest_max_h > 0 ? s.bltest_max_h * 3600.0 : 0;
      if (this.cab_ok) {
        t.t_sum += this.cab_ * dt; t.t_time += dt;
        if (this.cab_ < t.t_min) t.t_min = this.cab_;
        if (this.cab_ > t.t_max) t.t_max = this.cab_;
        if (this.cab_ > hi + 1 || this.cab_ < lo - 1) t.out_band_s += dt;
      }
      if (this.out_.comp) t.comp_on_s += dt;
      if (this.state_ === ST.DEFROST && this.evap_ok && this.evap_ > t.cur_peak) t.cur_peak = this.evap_;
      if (A[AL.SENSOR_CAB]) { this.endTest(TE.SENSOR); return; }
      const defr = this.state_ === ST.DEFROST || this.state_ === ST.DRIP ||
        (this.drip_end && (this.now - this.drip_end) < s.bltest_grace_min * 60000);
      this.bt_warm_s = (this.cab_ok && !defr && this.cab_ > s.setpoint_f + s.bltest_hi_f) ? this.bt_warm_s + dt : 0;
      this.bt_cold_s = (this.cab_ok && this.cab_ < s.setpoint_f - s.bltest_lo_f) ? this.bt_cold_s + dt : 0;
      if (this.bt_warm_s >= 600) { this.endTest(TE.WARM); return; }
      if (this.bt_cold_s >= 600) { this.endTest(TE.COLD); return; }
      for (const a of [AL.WARM, AL.COMP_STUCK, AL.HEATER_STUCK, AL.COMP_STALL, AL.HEATER_NO_CURRENT, AL.COMP_NO_CURRENT, AL.NOT_COOLING]) {
        if (A[a]) { this.endTest(TE.FAULT, a); return; }
      }
      if (t.limit_s > 0 && t.elapsed_s >= t.limit_s) this.endTest(TE.LIMIT);
    }
    endTest(reason, alert = 0) {
      const t = this.p.test; t.active = false; t.end_reason = reason; t.end_alert = alert;
      this.bt_warm_s = this.bt_cold_s = 0;
    }
    cmdBaselineTest(on) {
      const p = this.p;
      if (!on) {
        if (!p.test.active) { this.refusal = 'no test running'; return false; }
        this.endTest(TE.USER); return true;
      }
      if (p.test.active) { this.refusal = 'test already running'; return false; }
      if (!blReady(p.bl)) { this.refusal = 'baseline still learning'; return false; }
      if (!this.cab_ok) { this.refusal = 'needs the cabinet sensor to watch the test'; return false; }
      if (this.state_ === ST.STARTUP || this.state_ === ST.TEST) { this.refusal = 'busy, try again in a minute'; return false; }
      const t = newTest();
      t.active = true;
      t.limit_s = this.s.bltest_max_h > 0 ? this.s.bltest_max_h * 3600.0 : 0;
      const cyc = p.bl.on_s + p.bl.off_s;
      t.base_duty = cyc > 0 ? p.bl.on_s / cyc : 0;
      p.test = t; this.bt_warm_s = this.bt_cold_s = 0;
      return true;
    }

    step(inp) {
      const s = this.s, p = this.p, A = this.alerts;
      this.now = inp.now_ms;
      let dt = (this.now >= this.last) ? (this.now - this.last) / 1000.0 : 0;
      if (dt > 3600) dt = 0;
      this.last = this.now;
      p.wall_since_defrost_s += dt;
      this.updateSensors(inp, dt);
      this.mon_t = this.cab_ok ? this.cab_ : (s.backup_sensor && this.bak_ok ? this.bak_ : NaN);
      const testing = p.test.active;
      if (testing) { this.src = SRC.BASELINE; this.ctrl_t = NaN; }
      else if (this.cab_ok) { this.src = SRC.CAB; this.ctrl_t = this.cab_; }
      else if (s.backup_sensor && this.bak_ok) { this.src = SRC.BACKUP; this.ctrl_t = this.bak_; }
      else { this.src = SRC.BASELINE; this.ctrl_t = NaN; }
      A[AL.FALLBACK] = (this.src === SRC.BASELINE) && this.state_ !== ST.STARTUP && !testing;
      const use_evap = this.evap_ok && !testing;
      const hi = s.setpoint_f + s.diff_f / 2, lo = s.setpoint_f - s.diff_f / 2;
      if (this.src !== SRC.BASELINE) {
        if (this.ctrl_t >= hi) this.demand = true; else if (this.ctrl_t <= lo) this.demand = false;
      }
      this.updateCurrent(inp, dt);
      this.updateDoorSupply(inp, dt);
      A[AL.COMP_START] = !!s.current_sensor && inp.comp_health === 2;
      this.updateTempAlarms(dt);
      this.updateTest(dt);

      const ss = this.stateSeconds();
      const fb_on = (blReady(p.bl) ? p.bl.on_s : 1200.0) * s.fallback_bias;
      const fb_off = (blReady(p.bl) && p.bl.off_s > 0 ? p.bl.off_s : 1200.0) / s.fallback_bias;
      switch (this.state_) {
        case ST.TEST:
          if (this.now >= this.test_end || this.stalled) this.cmdEndTest();
          break;
        case ST.STARTUP:
          if (ss >= s.startup_delay_s) this.enter(ST.IDLE);
          break;
        case ST.IDLE: {
          if (this.force_defrost || this.defrostDue()) { this.count_next_off = false; this.enter(ST.DEFROST); break; }
          const off = this.skip_rest ? 1e9 : (this.now - this.comp_off_since) / 1000.0;
          const want = (this.src !== SRC.BASELINE) ? this.demand : (off >= fb_off || this.idle_door_s >= 60);
          if (want && off >= s.min_off_s) this.enter(ST.COOL);
          break;
        }
        case ST.COOL: {
          const on = (this.now - this.comp_on_since) / 1000.0;
          p.run_since_defrost_s += dt;
          if (this.stalled) { this.stalled = false; this.count_next_off = false; this.enter(ST.IDLE); break; }
          if (this.force_defrost) { this.count_next_off = false; this.enter(ST.DEFROST); break; }
          if (this.defrostDue()) {
            this.due_wait_s += dt;
            if (this.due_wait_s >= s.defrost_wait_min * 60.0) { this.count_next_off = false; this.enter(ST.DEFROST); break; }
          }
          const stop = (this.src !== SRC.BASELINE) ? !this.demand : (on >= fb_on);
          if (stop && on >= s.min_on_s) {
            if (this.src !== SRC.BASELINE) { this.recordOnTime(on); A[AL.NOT_COOLING] = false; A[AL.LONG_RUN] = false; }
            this.count_next_off = (this.src !== SRC.BASELINE) && !this.defrostDue();
            this.enter(ST.IDLE);
          }
          break;
        }
        case ST.DEFROST: {
          if (this.out_.heater) this.heat_on_s += dt;
          let done = false, timeout = false;
          if (this.end_defrost) done = true;
          else if (use_evap && this.evap_ >= s.defrost_end_f) done = true;
          else if (!use_evap && this.heat_on_s >= this.defrostHeatLimitS()) done = true;
          if (!done && ss >= s.defrost_max_min * 60) { done = true; timeout = true; }
          if (done) {
            if (p.test.active) {
              const t = p.test; t.defrosts++;
              if (t.cur_peak > -1e8) { t.def_peak_sum += t.cur_peak; if (t.cur_peak < t.def_peak_min) t.def_peak_min = t.cur_peak; }
              t.cur_peak = -1e9;
            }
            if (!timeout && !this.end_defrost && use_evap) { this.recordHeatTime(this.heat_on_s); this.timeouts = 0; A[AL.DEFROST_TIMEOUT] = false; }
            if (timeout && use_evap && ++this.timeouts >= 2) A[AL.DEFROST_TIMEOUT] = true;
            p.run_since_defrost_s = 0; p.wall_since_defrost_s = 0;
            this.force_defrost = this.end_defrost = false;
            this.enter(ST.DRIP);
          }
          break;
        }
        case ST.DRIP:
          if (ss >= s.drip_min * 60) { this.drip_end = this.now; this.enter(ST.IDLE); }
          break;
        default: this.enter(ST.IDLE);
      }
      this.stalled = false;
      const o = { comp: false, heater: false };
      if (this.state_ === ST.TEST) { o.comp = this.test_comp; o.heater = this.test_heat; }
      else { o.comp = this.state_ === ST.COOL; o.heater = this.heaterScheduleOn(); }
      if (o.comp && o.heater) o.heater = false;
      if (o.comp && !this.comp_) {
        if (this.count_next_off && this.state_ === ST.COOL) this.recordOffTime((this.now - this.comp_off_since) / 1000.0);
        this.count_next_off = false; this.comp_on_since = this.now; this.skip_rest = false;
      }
      if (!o.comp && this.comp_) { this.comp_off_since = this.now; this.skip_rest = false; }
      if (o.heater && !this.heat_) this.heat_on_since = this.now;
      if (!o.heater && this.heat_) this.heat_off_since = this.now;
      this.comp_ = o.comp; this.heat_ = o.heater; this.out_ = o;
      return o;
    }

    cmdDefrost() {
      if (this.state_ === ST.STARTUP) { this.refusal = 'still starting up'; return false; }
      if (this.state_ === ST.TEST) { this.refusal = 'relay test running'; return false; }
      if (this.state_ === ST.DEFROST || this.state_ === ST.DRIP) { this.refusal = 'already defrosting'; return false; }
      this.force_defrost = true; return true;
    }
    cmdEndDefrost() {
      if (this.state_ !== ST.DEFROST) { this.refusal = 'not defrosting'; return false; }
      this.end_defrost = true; return true;
    }
    startupLeft() {
      if (this.state_ !== ST.STARTUP) return 0;
      const ss = this.stateSeconds();
      return ss >= this.s.startup_delay_s ? 0 : this.s.startup_delay_s - ss;
    }
    cmdSkipWait() { this.skip_rest = true; if (this.state_ === ST.STARTUP) this.enter(ST.IDLE); }
    compRestLeft() {
      if (this.comp_ || this.skip_rest) return 0;
      const off = idiv(this.now - this.comp_off_since, 1000);
      return off >= this.s.min_off_s ? 0 : this.s.min_off_s - off;
    }
    cmdTest(comp, heater, seconds) {
      if (comp && heater) { this.refusal = 'one relay at a time'; return false; }
      if (!comp && !heater) { this.refusal = 'nothing selected'; return false; }
      // no rest-time check: a manual test is deliberate (matches control.cpp)
      if (seconds < 1) seconds = 1; if (seconds > 120) seconds = 120; if (heater && seconds > 60) seconds = 60;
      this.test_comp = comp; this.test_heat = heater; this.test_end = this.now + seconds * 1000;
      this.count_next_off = false; this.force_defrost = this.end_defrost = false;
      this.enter(ST.TEST); return true;
    }
    cmdEndTest() { this.test_comp = this.test_heat = false; if (this.state_ === ST.TEST) this.enter(ST.IDLE); }
  }

  // ---------------------------------------------------------------- model
  const SF = { OK: 0, OPEN: 1, SHORT: 2, DRIFT: 3, STUCK: 4 };
  const CF = { OK: 0, DEAD: 1, STALL: 2 };
  function defaultFaults() {
    return { cab: SF.OK, cab_drift_f: 10.0, evap: SF.OK, backup: SF.OK, backup_present: false,
      current_dead: false, heater_open: false, comp: CF.OK, comp_relay_stuck: false, heat_relay_stuck: false,
      door_sensor: SF.OK, door_stuck_open: false, v5_sag: false, start_slow: 1.0 };
  }
  class FreezerModel {
    constructor() { this.p = { ambient_f: 70.0, doors_per_day: 6.0, humidity: 1.0 }; this.f = defaultFaults(); this.reset(); }
    noise(amp) {
      this.rng = (Math.imul(this.rng, 1664525) + 1013904223) >>> 0;
      return ((this.rng >>> 8) / 16777216.0 - 0.5) * 2.0 * amp;
    }
    startAmps(t) {
      const f = this.f;
      if (f.current_dead) return NaN;
      let a = 0.15;
      if (f.comp === CF.STALL) a += 6.0;
      else if (f.comp === CF.OK) {
        if (t <= 0) {
          this.rng2 = (Math.imul(this.rng2, 1664525) + 1013904223) >>> 0;
          this.start_var = 1.0 + 0.1 * ((this.rng2 >>> 8) / 8388608.0 - 1.0);
        }
        a += 1.0 + 4.35 * Math.exp(-t / (0.12 * f.start_slow * (this.start_var || 1)));
      }
      if (this.door_s > 0 || f.door_stuck_open) a += 0.3;
      this.rng2 = (Math.imul(this.rng2, 1664525) + 1013904223) >>> 0;
      a += 0.02 * ((this.rng2 >>> 8) / 8388608.0 - 1.0);
      return a < 0 ? 0 : a;
    }
    reset(cab = 0.0, evap = -5.0, frost0 = 0.3) {
      this.cab_t = cab; this.evap_t = evap; this.frost = frost0; this.rng = 12345; this.rng2 = 777;
      this.comp_run = false; this.heat_on = false; this.comp_run_s = 0; this.door_s = 0;
      this.next_door_s = this.p.doors_per_day > 0 ? 86400.0 / this.p.doors_per_day : 1e12;
      this.stuck_set = false; this.stuck_cab = 0;
      this.r_cab = cab; this.r_evap = evap; this.r_bak = NaN; this.r_amps = 0; this.r_v5 = 5.05; this.r_door = 0;
    }
    doorIsOpen() { return this.door_s > 0 || this.f.door_stuck_open; }
    doorOpen() { this.cab_t += 1.5; this.frost += 0.02 * this.p.humidity; this.door_s = 30; }
    step(dt_total, relay_comp, relay_heat) {
      const f = this.f, p = this.p;
      while (dt_total > 0) {
        const dt = dt_total > 1.0 ? 1.0 : dt_total;
        dt_total -= dt;
        const comp_power = relay_comp || f.comp_relay_stuck;
        const heat_power = relay_heat || f.heat_relay_stuck;
        const fan = comp_power;
        this.comp_run = comp_power && f.comp === CF.OK;
        this.heat_on = heat_power && !f.heater_open;
        this.comp_run_s = comp_power ? this.comp_run_s + dt : 0;
        if (p.doors_per_day > 0) {
          this.next_door_s -= dt;
          if (this.next_door_s <= 0) { this.doorOpen(); this.next_door_s = 86400.0 / p.doors_per_day; }
        }
        if (this.door_s > 0) this.door_s -= dt;
        const door_open = this.door_s > 0 || f.door_stuck_open;
        const eff = 1.0 / (1.0 + this.frost * 0.8);
        let de = 0;
        if (this.comp_run) de += 0.01 * (-25.0 - this.evap_t);
        if (fan) de += 0.004 * eff * (this.cab_t - this.evap_t); else de += 0.0005 * (this.cab_t - this.evap_t);
        if (this.heat_on) de += 0.15;
        let new_e = this.evap_t + de * dt;
        if (this.heat_on && this.frost > 0 && new_e >= 32.0) {
          const melt = dt / 480.0;
          this.frost = this.frost > melt ? this.frost - melt : 0;
          if (this.frost > 0) new_e = 32.0;
        }
        if (this.comp_run && this.evap_t < 32.0) this.frost += dt / (8.0 * 3600.0) * p.humidity;
        if (new_e > 80) new_e = 80;
        let dc = (p.ambient_f - this.cab_t) / 36000.0;
        if (fan) dc -= 0.0003 * eff * (this.cab_t - this.evap_t); else dc -= 0.00002 * (this.cab_t - this.evap_t);
        if (this.heat_on) dc += 0.0004;
        if (door_open) { dc += 0.002; this.frost += dt / 3600.0 * 0.3 * p.humidity; }
        this.cab_t += dc * dt;
        this.evap_t = new_e;
      }
      if (f.cab !== SF.STUCK) this.stuck_set = false;
      switch (f.cab) {
        case SF.OPEN: case SF.SHORT: this.r_cab = NaN; break;
        case SF.DRIFT: this.r_cab = this.cab_t + f.cab_drift_f + this.noise(0.1); break;
        case SF.STUCK:
          if (!this.stuck_set) { this.stuck_cab = this.r_cab; this.stuck_set = true; }
          this.r_cab = this.stuck_cab; break;
        default: this.r_cab = this.cab_t + this.noise(0.1);
      }
      this.r_evap = (f.evap === SF.OK) ? this.evap_t + this.noise(0.1) : NaN;
      if (!f.backup_present) this.r_bak = NaN;
      else this.r_bak = (f.backup === SF.OK) ? this.cab_t + 0.5 + this.noise(0.1) : NaN;
      let a = 0;
      const comp_power = relay_comp || f.comp_relay_stuck;
      if (comp_power) {
        a += 0.15;
        if (f.comp === CF.STALL) a += 6.0;
        else if (f.comp === CF.OK) a += (this.comp_run_s <= 1.0) ? 5.5 : 1.0;
      }
      if (this.heat_on) a += 3.3;
      const door_open = this.door_s > 0 || f.door_stuck_open;
      if (door_open) a += 0.3;
      a += this.noise(0.02);
      if (a < 0) a = 0;
      this.r_amps = f.current_dead ? NaN : a;
      this.r_door = f.door_sensor !== SF.OK ? -2 : (door_open ? 1 : 0);
      this.r_v5 = (f.v5_sag ? 4.30 : 5.05) - 0.01 * a + this.noise(0.01);
    }
  }

  // ---- Compressor start monitor (port of src/core/health.h) ----
  const STF = { FAILED: 1, SLOW: 2, LOWRES: 4 };
  function newLearn() { return { n: 0, base_ms: 0, base_m2: 0, base_sd_ms: 0, base_peak: 0, base_run: 0, rec_ms: 0, rec_peak: 0, rec_run: 0, slow_streak: 0, good_since_fail: 0, fails: 0, since_fail_s: 1e9 }; }
  class StartMonitor {
    constructor() {
      this.L = newLearn(); this.stall_a = 4.5;
      this.prev_relay = false; this.cap = false; this.t = 0; this.peak = 0; this.sum = 0; this.run = 0; this.settle_t = 0; this.dt = 0.1;
      this.nsum = 0; this.win = new Array(40).fill(0); this.wn = 5; this.wi = 0; this.wfill = 0; this.rec = null;
    }
    sample(amps, relay, dt) {
      const L = this.L; L.since_fail_s += dt;
      let done = false;
      if (relay && !this.prev_relay) this._begin(dt);
      else if (!relay && this.prev_relay && this.cap) {
        if (this.t >= 2.0 && this.peak > 1.0) { this._finish(true); done = true; }
        this.cap = false;
      }
      this.prev_relay = relay;
      if (!this.cap || !relay) return done;
      if (Number.isNaN(amps)) { this.cap = false; return false; }
      this.t += dt;
      if (this.t < 0.05) return false;
      if (amps > this.peak) this.peak = amps;
      this.sum += amps; this.nsum++;
      this.win[this.wi] = amps; this.wi = (this.wi + 1) % this.wn; if (this.wfill < this.wn) this.wfill++;
      if (this.t > 0.5 && amps < 0.15 && this.peak > 1.0) { this._finish(true); return true; }
      if (this.wfill === this.wn) {
        let mn = 1e9, mx = -1e9, s = 0;
        for (let i = 0; i < this.wn; i++) { const v = this.win[i]; s += v; if (v < mn) mn = v; if (v > mx) mx = v; }
        const mean = s / this.wn;
        if (mean > 0.2 && mean < this.stall_a && mx - mn <= 0.12 * mean + 0.05) {
          this.settle_t = this.t - this.wn * this.dt;
          let tail = 0, nt = 0;
          for (let k = 0; k < Math.floor((this.wn + 1) / 2); k++) { tail += this.win[(this.wi - 1 - k + 2 * this.wn) % this.wn]; nt++; }
          this.run = tail / nt;
          this._finish(false);
          return true;
        }
      }
      if (this.t >= 30.0) {
        if (this.peak > 1.0) { this._finish(true); return true; }
        this.cap = false;
      }
      return false;
    }
    health() {
      const L = this.L;
      if (L.fails && L.since_fail_s < 86400 && L.good_since_fail < 20) return 2;
      if (L.slow_streak >= 5) return 2;
      if (L.n < StartMonitor.LEARN_N) return -1;
      if (L.rec_ms > this.watchMs()) return 1;
      if (L.base_peak > 0 && Math.abs(L.rec_peak / L.base_peak - 1) > 0.3) return 1;
      if (L.base_run > 0 && L.rec_run > 1.25 * L.base_run) return 1;
      return 0;
    }
    watchMs() {
      const L = this.L, res = this.dt > 0.05 ? this.dt * 500 : 8.3;
      let sd = Math.max(L.base_sd_ms, res, 0.03 * L.base_ms);
      const se = sd * Math.sqrt(StartMonitor.REC_A / (2 - StartMonitor.REC_A));
      return Math.max(L.base_ms + 4 * se, 1.2 * L.base_ms);
    }
    _begin(dt) {
      this.cap = true; this.t = 0; this.peak = 0; this.sum = 0; this.nsum = 0; this.run = 0; this.settle_t = 0;
      this.dt = dt > 0 ? dt : 0.1;
      this.wn = Math.min(40, Math.max(3, Math.round(0.5 / this.dt))); this.wi = 0; this.wfill = 0;
    }
    _finish(failed) {
      const L = this.L; this.cap = false;
      const ca = (a) => Math.max(0, Math.min(65535, Math.round(a * 100)));
      const sms = (failed ? this.t : this.settle_t) * 1000;
      const r = { t: 0, peak_ca: ca(this.peak), start_ms: Math.min(65535, Math.max(0, Math.round(sms))),
        avg_ca: ca(this.nsum ? this.sum / this.nsum : 0), run_ca: failed ? 0 : ca(this.run),
        flags: (failed ? STF.FAILED : 0) | (this.dt > 0.05 ? STF.LOWRES : 0) };
      if (failed) { L.fails++; L.since_fail_s = 0; L.good_since_fail = 0; }
      else {
        const ms = r.start_ms, pk = this.peak, run = this.run;
        L.good_since_fail++;
        if (L.n < StartMonitor.LEARN_N) {
          L.n++;
          const d = ms - L.base_ms;
          L.base_ms += d / L.n;
          L.base_m2 += d * (ms - L.base_ms);
          L.base_sd_ms = L.n > 1 ? Math.sqrt(L.base_m2 / (L.n - 1)) : 0;
          L.base_peak += (pk - L.base_peak) / L.n; L.base_run += (run - L.base_run) / L.n;
          L.rec_ms = L.base_ms; L.rec_peak = L.base_peak; L.rec_run = L.base_run;
        } else {
          L.n++;
          const b = StartMonitor.REC_A;
          L.rec_ms += b * (ms - L.rec_ms); L.rec_peak += b * (pk - L.rec_peak); L.rec_run += b * (run - L.rec_run);
        }
        const slow = L.n > StartMonitor.LEARN_N && ms > 2.0 * L.base_ms + 150;
        if (slow) { r.flags |= STF.SLOW; L.slow_streak++; } else L.slow_streak = 0;
      }
      this.rec = r;
    }
  }
  StartMonitor.LEARN_N = 80; StartMonitor.REC_A = 0.1;
  const HEALTH_NAMES = { '-1': 'Learning', 0: 'Good', 1: 'Watch', 2: 'Bad' };

  const FC = { ST, STATE_NAMES, SRC, SRC_NAMES, ALERT_CODES, ALERT_TEXT, CRITICAL, AL, SF, CF, TE,
    defaultSettings, defaultFaults, newPersist, newTest, blReady, Controller, FreezerModel, StartMonitor, STF, HEALTH_NAMES };
  if (typeof module !== 'undefined' && module.exports) module.exports = FC; else root.FC = FC;
})(typeof window !== 'undefined' ? window : globalThis);
