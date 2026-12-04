// Demo backend: runs the freezer model + control core in the browser and
// answers the same API calls the ESP32 answers, so the real web app can be
// played with before any hardware exists. History tiers, the black box and
// the baseline test mirror the firmware.
(function () {
  'use strict';
  const FC = window.FC;
  const TE_NAMES = ['', 'user', 'limit', 'warm', 'cold', 'fault', 'sensor'];
  // Tier layout matches the firmware (history.cpp).
  const TIERS = [
    { name: 'min', period: 60, len: 2 * 24 * 60, minmax: false },
    { name: '10m', period: 600, len: 8 * 24 * 6, minmax: true },
    { name: 'hour', period: 3600, len: 92 * 24, minmax: true },
    { name: 'day', period: 86400, len: 730, minmax: true },
  ];
  const SEC_LEN = 3600;

  function newAcc() {
    return { n: 0, cab: 0, cabn: 0, cmin: Infinity, cmax: -Infinity, evap: 0, evapn: 0, emax: -Infinity,
      amps: -1, comp: 0, doors: 0, flags: 0, st: 0 };
  }

  class History {
    constructor() { this.sec = []; this.tiers = TIERS.map((t) => ({ ...t, pts: [], acc: newAcc(), t: 0 })); }
    add(x) {  // one sample per simulated second
      this.sec.push(x);
      if (this.sec.length > SEC_LEN) this.sec.shift();
      for (const T of this.tiers) {
        const a = T.acc;
        a.n++;
        if (x.cab != null) { a.cab += x.cab; a.cabn++; a.cmin = Math.min(a.cmin, x.cab); a.cmax = Math.max(a.cmax, x.cab); }
        if (x.evap != null) { a.evap += x.evap; a.evapn++; a.emax = Math.max(a.emax, x.evap); }
        if (x.amps != null) a.amps = Math.max(a.amps, x.amps);
        if (x.comp) a.comp++;
        a.doors += x.doorEdge || 0;
        a.flags |= (x.st === FC.ST.DEFROST ? 1 : 0) | (x.outage ? 2 : 0) | (x.test ? 4 : 0) | (x.door === 1 ? 8 : 0);
        a.st = x.outage ? 9 : x.st;
        if (++T.t >= T.period) {
          T.t = 0;
          const r2 = (v) => Math.round(v * 100) / 100;
          T.pts.push({
            cab: a.cabn ? r2(a.cab / a.cabn) : null, cab_min: a.cabn ? r2(a.cmin) : null, cab_max: a.cabn ? r2(a.cmax) : null,
            evap: a.evapn ? r2(a.evap / a.evapn) : null, evap_max: a.evapn ? r2(a.emax) : null,
            amps: a.amps >= 0 ? r2(a.amps) : null, duty: Math.round(100 * a.comp / a.n), doors: a.doors, flags: a.flags, st: a.st,
          });
          if (T.pts.length > T.len) T.pts.shift();
          T.acc = newAcc();
        }
      }
    }
    // Same answer shape as the firmware's /api/history: pick a tier, merge to <= 600 points.
    query(h) {
      if (h <= 1) {
        const src = this.sec;
        const step = Math.max(1, Math.ceil(src.length / 600));
        const out = { tier: 'sec', step, cab: [], cab_min: null, cab_max: null, evap: [], evap_max: null, amps: [], duty: [], doors: [], flags: [], st: [] };
        for (let i = 0; i < src.length; i += step) {
          const x = src[i];
          out.cab.push(x.cab); out.evap.push(x.evap); out.amps.push(x.amps); out.duty.push(x.comp ? 100 : 0);
          out.doors.push(x.doorEdge || 0); out.flags.push((x.test ? 4 : 0) | (x.door === 1 ? 8 : 0) | (x.outage ? 2 : 0)); out.st.push(x.outage ? 9 : x.st);
        }
        return out;
      }
      const T = h <= 48 ? this.tiers[0] : h <= 192 ? this.tiers[1] : h <= 2208 ? this.tiers[2] : this.tiers[3];
      const want = Math.min(T.pts.length, Math.ceil(h * 3600 / T.period));
      const src = T.pts.slice(T.pts.length - want);
      const step = Math.max(1, Math.ceil(src.length / 600));
      const out = { tier: T.name, step: step * T.period, cab: [], cab_min: T.minmax ? [] : null, cab_max: T.minmax ? [] : null,
        evap: [], evap_max: T.minmax ? [] : null, amps: [], duty: [], doors: [], flags: [], st: [] };
      for (let i = 0; i < src.length; i += step) {
        const seg = src.slice(i, i + step);
        const vals = (k) => seg.map((x) => x[k]).filter((v) => v != null);
        const avg = (k) => { const v = vals(k); return v.length ? Math.round(v.reduce((a, b) => a + b, 0) / v.length * 100) / 100 : null; };
        const mx = (k) => { const v = vals(k); return v.length ? Math.max(...v) : null; };
        const mn = (k) => { const v = vals(k); return v.length ? Math.min(...v) : null; };
        out.cab.push(avg('cab')); out.evap.push(avg('evap')); out.amps.push(mx('amps')); out.duty.push(avg('duty'));
        if (T.minmax) { out.cab_min.push(mn('cab_min')); out.cab_max.push(mx('cab_max')); out.evap_max.push(mx('evap_max')); }
        out.doors.push(seg.reduce((a, x) => a + x.doors, 0)); out.flags.push(seg.reduce((a, x) => a | x.flags, 0));
        out.st.push(seg[seg.length - 1].st);
      }
      return out;
    }
    doors24h() { const T = this.tiers[0]; return T.pts.slice(-1440).reduce((a, x) => a + x.doors, 0) + T.acc.doors; }
  }

  function testSummary(t) {
    const why = { 1: 'stopped by you', 2: 'time limit reached', 3: 'too warm, back to normal control', 4: 'too cold, back to normal control', 5: 'a fault came up', 6: 'cabinet sensor lost' }[t.end_reason] || '';
    const avg = t.t_time ? (t.t_sum / t.t_time).toFixed(1) : '--';
    return `${why}. ${(t.elapsed_s / 3600).toFixed(1)} h, avg ${avg}°F, ${t.defrosts} defrosts.`;
  }

  class SimRunner {
    constructor() {
      this.settings = FC.defaultSettings();
      Object.assign(this.settings, { door_sensor: true, v5_sensor: true });
      this.reset();
    }

    reset() {
      this.m = new FC.FreezerModel();
      this.m.reset(0.0, -5.0, 0.3);
      this.c = new FC.Controller();
      Object.assign(this.c.s, this.settings);
      this.c.begin(0, null);
      this.t = 0; this.bootT = 0; this.speed = 60; this.comp = false; this.heat = false;
      this.hist = new History(); this.events = []; this.prevMask = 0; this.prevState = FC.ST.STARTUP;
      this.prevTest = false; this.prevDoorOpens = 0; this.bb = null; this.resetReason = 'poweron';
      this.outageUntil = -1; this.saved = JSON.parse(JSON.stringify(this.c.p));
      this.epoch0 = Date.now() - 3 * 86400 * 1000;
      this.log('info', 'Simulated freezer powered on');
      for (let i = 0; i < 3 * 86400; i++) this.stepOnce();  // 3 days of history, baseline learned
      this.log('info', 'Demo ready: 3 days of simulated history');
    }

    now() { return this.epoch0 + this.t; }
    log(k, m) { this.events.unshift({ t: this.now(), k, m }); if (this.events.length > 150) this.events.pop(); }

    tick(realMs) {
      this._frac = (this._frac || 0) + this.speed * realMs / 1000;
      let steps = Math.floor(this._frac);
      this._frac -= steps;
      steps = Math.min(steps, 20000);
      for (let i = 0; i < steps; i++) this.stepOnce();
    }

    reboot(reason) {
      this.c = new FC.Controller();
      Object.assign(this.c.s, this.settings);
      this.c.begin(this.t, this.saved);
      this.prevState = FC.ST.STARTUP; this.prevMask = 0; this.prevDoorOpens = 0;
      this.prevTest = this.c.p.test.active;
      this.resetReason = reason; this.bootT = this.t;
    }

    stepOnce() {
      this.t += 1000;
      const m = this.m;
      if (this.outageUntil > 0 && this.t < this.outageUntil) {
        this.comp = this.heat = false;
        m.step(1.0, false, false);
        this.hist.add({ cab: null, evap: null, amps: null, st: 0, comp: 0, outage: true });
        return;
      }
      if (this.outageUntil > 0) {
        const mins = Math.round((this.t - this.outageStart) / 60000);
        this.outageUntil = -1;
        this.reboot(this.pendingReason || 'poweron');
        if (this.pendingReason) this.log('info', `Restarted after a crash (${this.pendingReason}). Black box saved.`);
        else this.log('info', `Power restored after ${mins} min (controller rebooted, settings and baseline kept)`);
        this.pendingReason = null;
      }
      m.step(1.0, this.comp, this.heat);
      const o = this.c.step({ now_ms: this.t, cab_f: m.r_cab, evap_f: m.r_evap, backup_f: m.r_bak, amps: m.r_amps, door: m.r_door, v5: m.r_v5 });
      this.comp = o.comp; this.heat = o.heater;
      const c = this.c, st = c.state_;
      if (st !== this.prevState) {
        if (st === FC.ST.DEFROST) { this.log('state', 'Defrost started'); this._defStart = this.t; }
        else if (this.prevState === FC.ST.DEFROST) this.log('state', `Defrost ended after ${Math.round((this.t - this._defStart) / 60000)} min`);
        else if (st === FC.ST.TEST) this.log('state', 'Relay test');
        else if (st === FC.ST.IDLE && this.prevState === FC.ST.STARTUP) this.log('state', 'Startup delay over, control running');
        this.prevState = st;
      }
      const mask = c.alertMask();
      if (mask !== this.prevMask) {
        for (let i = 0; i < FC.ALERT_CODES.length; i++) {
          const on = (mask >>> i) & 1, was = (this.prevMask >>> i) & 1;
          if (on && !was) this.log('alert', FC.ALERT_TEXT[i]);
          if (!on && was) this.log('clear', 'Cleared: ' + FC.ALERT_TEXT[i]);
        }
        this.prevMask = mask;
      }
      if (this.prevTest && !c.p.test.active) this.log('info', 'Baseline test ended: ' + testSummary(c.p.test));
      this.prevTest = c.p.test.active;
      const edge = c.door_opens - this.prevDoorOpens;
      this.prevDoorOpens = c.door_opens;
      if (this.t % 600000 === 0) this.saved = JSON.parse(JSON.stringify(c.p));
      const r2 = (v) => (isFinite(v) ? Math.round(v * 100) / 100 : null);
      this.hist.add({
        cab: c.s.cab_sensor ? r2(m.r_cab) : null, evap: c.s.evap_sensor ? r2(m.r_evap) : null,
        amps: c.s.current_sensor ? r2(m.r_amps) : null, st, comp: o.comp ? 1 : 0, heat: o.heater ? 1 : 0,
        door: c.s.door_sensor ? m.r_door : -1, doorEdge: edge, test: c.p.test.active, v5: m.r_v5,
      });
    }

    outage(min, reason) {
      if (this.outageUntil > 0) return 'already out';
      this.saved = JSON.parse(JSON.stringify(this.c.p));
      this.outageStart = this.t;
      this.outageUntil = this.t + min * 60000;
      this.pendingReason = reason || null;
      if (!reason) this.log('info', `Power cut for ${min} min (simulated)`);
      return `power cut for ${min} min`;
    }

    crash() {
      // Freeze the last 10 min (1 s) and last 30 s (10 Hz) like the firmware's black box.
      const s = this.hist.sec.slice(-600);
      const f = { amps: [], v5: [], comp: [], heat: [] };
      for (const x of this.hist.sec.slice(-30)) for (let k = 0; k < 10; k++) {
        f.amps.push(x.amps == null ? null : Math.max(0, Math.round((x.amps + (Math.random() - 0.5) * 0.04) * 100) / 100));
        f.v5.push(Math.round(((x.v5 || 5.05) + (Math.random() - 0.5) * 0.02) * 100) / 100);
        f.comp.push(x.comp); f.heat.push(x.heat);
      }
      const c = this.c;
      this.bb = {
        have: true, demo: true, reason: 'panic', t: this.now(),
        s: { cab: s.map((x) => x.cab), evap: s.map((x) => x.evap), amps: s.map((x) => x.amps), st: s.map((x) => x.st), comp: s.map((x) => x.comp), heat: s.map((x) => x.heat), door: s.map((x) => x.door) },
        f,
        snap: {
          state: FC.STATE_NAMES[c.state_], state_s: c.stateSeconds(), alerts: FC.ALERT_CODES.filter((_, i) => c.alerts[i]),
          def_h: Math.round(c.hoursToDefrost() * 100) / 100, uptime_s: Math.floor((this.t - this.bootT) / 1000),
          last_task: 'network (stopped checking in 6.2 s before reset)', heap_min_kb: 41,
          stack_kb: { control: 3.1, net: 1.9, loop: 4.4, sampler: 1.2 }, rssi: -58, net_last: 'ntfy poll, 6.4 s before reset', fw: '1.1.0-demo',
        },
      };
      this.log('alert', 'Controller crashed (simulated)');
      return this.outage(0.1, 'panic');
    }
  }

  const sim = new SimRunner();
  let last = performance.now();
  setInterval(() => { const n = performance.now(); sim.tick(Math.min(n - last, 1000)); last = n; }, 100);

  const r1 = (v, d = 1) => (v == null || !isFinite(v) ? null : Math.round(v * 10 ** d) / 10 ** d);

  function testJson(c) {
    const t = c.p.test;
    if (!t.active && !t.end_reason) return null;
    return {
      active: t.active, elapsed_s: Math.round(t.elapsed_s), limit_s: t.limit_s,
      avg: t.t_time ? r1(t.t_sum / t.t_time) : null, min: t.t_time ? r1(t.t_min) : null, max: t.t_time ? r1(t.t_max) : null,
      out_pct: t.elapsed_s ? Math.round(100 * t.out_band_s / t.elapsed_s) : 0,
      duty_pct: t.elapsed_s ? Math.round(100 * t.comp_on_s / t.elapsed_s) : 0, base_duty_pct: Math.round(100 * t.base_duty),
      defrosts: t.defrosts, peak_avg: t.defrosts ? r1(t.def_peak_sum / t.defrosts, 0) : null, peak_min: t.defrosts ? r1(t.def_peak_min, 0) : null,
      end: TE_NAMES[t.end_reason] || '', end_alert: t.end_reason === 5 ? FC.ALERT_CODES[t.end_alert] : '',
    };
  }

  function state() {
    const c = sim.c, m = sim.m, bl = c.p.bl, out = sim.outageUntil > 0, S = c.s;
    const alerts = [];
    FC.ALERT_CODES.forEach((code, i) => { if (c.alerts[i]) alerts.push(code); });
    return {
      fw: '1.1.0-demo', sim: true, demo: true, speed: sim.speed, up: Math.floor((sim.t - sim.bootT) / 1000),
      time: sim.now(), outage: out,
      st: out ? 'POWER OUT' : FC.STATE_NAMES[c.state_], st_s: c.stateSeconds(),
      src: FC.SRC_NAMES[c.src], test: testJson(c),
      cab: out || !S.cab_sensor ? null : r1(m.r_cab), evap: out || !S.evap_sensor ? null : r1(m.r_evap),
      bak: out || !S.backup_sensor ? null : r1(m.r_bak),
      amps: out || !S.current_sensor ? null : r1(m.r_amps, 2),
      door: out || !S.door_sensor ? null : m.r_door, door_opens_24h: S.door_sensor ? sim.hist.doors24h() : null,
      v5: out || !S.v5_sensor ? null : r1(m.r_v5, 2),
      comp: sim.comp ? 1 : 0, heat: sim.heat ? 1 : 0,
      sp: S.setpoint_f, diff: S.diff_f, warm: S.warm_alarm_f,
      def_h: r1(c.hoursToDefrost(), 2),
      alerts, stalls: c.stalls,
      bl: { on: r1(bl.on_s / 60), off: r1(bl.off_s / 60), heat: r1(bl.heat_s / 60), n: bl.cycles, ready: FC.blReady(bl) },
      net: { rssi: -58, ip: 'demo', ntfy: !!sim.settings.ntfy_topic, hb: !!sim.settings.hc_url },
      reset: sim.resetReason, stage: 3, safe: false, bb: !!sim.bb,
      model: { cab: r1(m.cab_t, 2), evap: r1(m.evap_t, 2), frost: r1(m.frost, 2), ambient: m.p.ambient_f, doors: m.p.doors_per_day },
      faults: m.f,
    };
  }

  const NET_DEFAULTS = { ntfy_topic: '', ntfy_server: 'https://ntfy.sh', hc_url: '', bright: 70, night_dim: true, div_r: 22000, sim_mode: true, sim_speed: 60 };
  Object.assign(sim.settings, NET_DEFAULTS);

  function settings() { return Object.assign({}, sim.settings); }
  function saveSettings(obj) {
    Object.assign(sim.settings, obj);
    const core = FC.defaultSettings();
    for (const k in core) if (k in sim.settings) sim.c.s[k] = sim.settings[k];
    if (sim.settings.backup_sensor) sim.m.f.backup_present = true;
    sim.log('info', 'Settings saved');
    return settings();
  }

  function cmd(c, a = {}) {
    const ctl = sim.c, m = sim.m;
    const res = (ok, msg) => ({ ok, msg });
    switch (c) {
      case 'defrost': return ctl.cmdDefrost() ? (sim.log('info', 'Manual defrost requested'), res(true, 'Defrost starting')) : res(false, ctl.refusal);
      case 'end_defrost': return ctl.cmdEndDefrost() ? res(true, 'Ending defrost') : res(false, ctl.refusal);
      case 'test_comp': return ctl.cmdTest(true, false, a.s || 10) ? res(true, 'Compressor relay on') : res(false, ctl.refusal);
      case 'test_heat': return ctl.cmdTest(false, true, a.s || 10) ? res(true, 'Heater relay on') : res(false, ctl.refusal);
      case 'end_test': ctl.cmdEndTest(); return res(true, 'Test ended');
      case 'bltest_start': return ctl.cmdBaselineTest(true) ? (sim.prevTest = true, sim.log('info', 'Baseline test started'), res(true, 'Baseline test started')) : res(false, ctl.refusal);
      case 'bltest_stop': return ctl.cmdBaselineTest(false) ? res(true, 'Baseline test stopped') : res(false, ctl.refusal);
      case 'bltest_clear': if (!ctl.p.test.active) ctl.p.test = FC.newTest(); return res(true, 'Cleared');
      case 'cal_ice': case 'cal_point': case 'cal_reset': return res(true, 'Calibration is simulated in the demo (sensors are perfect here)');
      case 'cal_door_closed': case 'cal_door_open': return res(true, 'Door calibration is simulated in the demo');
      case 'bb_clear': sim.bb = null; return res(true, 'Black box cleared');
      case 'crash_test': case 'sim_crash': sim.crash(); return res(true, 'Crashed on purpose. Watch it reboot, then open the black box');
      case 'ntfy_test': return res(!!sim.settings.ntfy_topic, sim.settings.ntfy_topic ? 'Demo: a test notification would be sent now' : 'Set a topic first');
      case 'reboot': sim.outage(0.05); return res(true, 'Rebooting');
      case 'sim_speed': sim.speed = Math.max(1, Math.min(3600, Number(a.v) || 1)); return res(true, `Speed ${sim.speed}×`);
      case 'sim_door': m.doorOpen(); sim.log('info', 'Door opened briefly (simulated)'); return res(true, 'Door opened');
      case 'sim_frost': m.frost += Number(a.v) || 0.5; sim.log('info', 'Added frost to the evap'); return res(true, 'Frost added');
      case 'sim_ambient': m.p.ambient_f = Number(a.v); return res(true, `Room ${m.p.ambient_f}°F`);
      case 'sim_doors': m.p.doors_per_day = Number(a.v); return res(true, `${m.p.doors_per_day} openings/day`);
      case 'sim_outage': return res(true, sim.outage(Number(a.v) || 30));
      case 'sim_fault': {
        const k = a.k, v = a.v;
        if (!(k in m.f)) return res(false, 'unknown fault');
        m.f[k] = typeof m.f[k] === 'boolean' ? !!v : Number(v);
        if (k === 'backup_present' && v) { sim.settings.backup_sensor = true; ctl.s.backup_sensor = true; }
        sim.log('info', `Fault injected: ${k} = ${v}`);
        return res(true, 'Fault set');
      }
      case 'sim_clear': {
        const keepBackup = m.f.backup_present;
        m.f = FC.defaultFaults(); m.f.backup_present = keepBackup;
        sim.log('info', 'All faults cleared'); return res(true, 'Faults cleared');
      }
      case 'sim_reset': sim.reset(); return res(true, 'Simulation restarted');
      default: return res(false, 'unknown command');
    }
  }

  window.FC_API = {
    state: async () => state(),
    history: async (h) => sim.hist.query(h),
    events: async () => ({ events: sim.events.slice(0, 100) }),
    settings: async () => settings(),
    saveSettings: async (o) => saveSettings(o),
    cmd: async (c, a) => cmd(c, a),
    blackbox: async () => sim.bb || { have: false },
  };
})();
