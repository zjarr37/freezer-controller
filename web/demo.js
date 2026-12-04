// Demo backend: runs the freezer model + control core in the browser and
// answers the same API calls the ESP32 answers, so the real web app can be
// played with before any hardware exists.
(function () {
  'use strict';
  const FC = window.FC;
  const MAX_HIST = 7 * 24 * 60;

  class SimRunner {
    constructor() { this.settings = FC.defaultSettings(); this.reset(); }

    reset() {
      this.m = new FC.FreezerModel();
      this.m.reset(0.0, -5.0, 0.3);
      this.c = new FC.Controller();
      Object.assign(this.c.s, this.settings);
      this.c.begin(0, null);
      this.t = 0; this.speed = 60; this.comp = false; this.heat = false;
      this.hist = []; this.events = []; this.prevMask = 0; this.prevState = FC.ST.STARTUP;
      this.outageUntil = -1; this.saved = JSON.parse(JSON.stringify(this.c.p));
      this.epoch0 = Date.now() - 30 * 3600 * 1000;
      this.minuteAcc = null;
      this.log('info', 'Simulated freezer powered on');
      // Pre-run 30 simulated hours so there's history and a learned baseline.
      for (let i = 0; i < 30 * 3600; i++) this.stepOnce();
      this.log('info', 'Demo ready: 30 h of simulated history');
    }

    now() { return this.epoch0 + this.t; }
    log(k, m) { this.events.unshift({ t: this.now(), k, m }); if (this.events.length > 150) this.events.pop(); }

    tick(realMs) {
      let steps = Math.round(this.speed * realMs / 1000);
      steps = Math.min(steps, 20000);
      this._frac = (this._frac || 0) + (this.speed * realMs / 1000 - Math.round(this.speed * realMs / 1000));
      if (this._frac >= 1) { steps++; this._frac -= 1; }
      for (let i = 0; i < steps; i++) this.stepOnce();
    }

    stepOnce() {
      this.t += 1000;
      const m = this.m;
      if (this.outageUntil > 0 && this.t < this.outageUntil) {
        this.comp = this.heat = false;
        m.step(1.0, false, false);
        this.sample(true);
        return;
      }
      if (this.outageUntil > 0) {
        const mins = Math.round((this.t - this.outageStart) / 60000);
        this.outageUntil = -1;
        this.c = new FC.Controller();
        Object.assign(this.c.s, this.settings);
        this.c.begin(this.t, this.saved);
        this.prevState = FC.ST.STARTUP; this.prevMask = 0;
        this.log('info', `Power restored after ${mins} min (controller rebooted, settings and baseline kept)`);
      }
      m.step(1.0, this.comp, this.heat);
      const o = this.c.step({ now_ms: this.t, cab_f: m.r_cab, evap_f: m.r_evap, backup_f: m.r_bak, amps: m.r_amps });
      this.comp = o.comp; this.heat = o.heater;
      const st = this.c.state_;
      if (st !== this.prevState) {
        if (st === FC.ST.DEFROST) this.log('state', 'Defrost started');
        else if (this.prevState === FC.ST.DEFROST) this.log('state', `Defrost ended after ${Math.round((this.t - this._defStart) / 60000)} min`);
        else if (st === FC.ST.TEST) this.log('state', 'Relay test');
        else if (st === FC.ST.IDLE && this.prevState === FC.ST.STARTUP) this.log('state', 'Startup delay over, control running');
        if (st === FC.ST.DEFROST) this._defStart = this.t;
        this.prevState = st;
      }
      const mask = this.c.alertMask();
      if (mask !== this.prevMask) {
        for (let i = 0; i < FC.ALERT_CODES.length; i++) {
          const on = (mask >>> i) & 1, was = (this.prevMask >>> i) & 1;
          if (on && !was) this.log('alert', FC.ALERT_TEXT[i]);
          if (!on && was) this.log('clear', 'Cleared: ' + FC.ALERT_TEXT[i]);
        }
        this.prevMask = mask;
      }
      if (this.t % 600000 === 0) this.saved = JSON.parse(JSON.stringify(this.c.p));
      this.sample(false);
    }

    sample(outage) {
      const m = this.m;
      let a = this.minuteAcc;
      if (!a) a = this.minuteAcc = { n: 0, cab: 0, cabn: 0, evap: 0, evapn: 0, amps: 0, st: 0 };
      a.n++;
      if (!outage && isFinite(m.r_cab)) { a.cab += m.r_cab; a.cabn++; }
      if (!outage && isFinite(m.r_evap)) { a.evap += m.r_evap; a.evapn++; }
      if (!outage && isFinite(m.r_amps)) a.amps = Math.max(a.amps, m.r_amps);
      a.st = outage ? 9 : this.c.state_;
      if (this.t % 60000 === 0) {
        this.hist.push({
          cab: a.cabn ? a.cab / a.cabn : null, evap: a.evapn ? a.evap / a.evapn : null,
          amps: outage || this.m.f.current_dead ? null : a.amps, st: a.st,
        });
        if (this.hist.length > MAX_HIST) this.hist.shift();
        this.minuteAcc = null;
      }
    }

    outage(min) {
      if (this.outageUntil > 0) return 'already out';
      this.saved = JSON.parse(JSON.stringify(this.c.p));
      this.outageStart = this.t;
      this.outageUntil = this.t + min * 60000;
      this.log('info', `Power cut for ${min} min (simulated)`);
      return `power cut for ${min} min`;
    }
  }

  const sim = new SimRunner();
  let last = performance.now();
  setInterval(() => { const n = performance.now(); sim.tick(Math.min(n - last, 1000)); last = n; }, 100);

  const r1 = (v, d = 1) => (v == null || !isFinite(v) ? null : Math.round(v * 10 ** d) / 10 ** d);

  function state() {
    const c = sim.c, m = sim.m, bl = c.p.bl, out = sim.outageUntil > 0;
    const alerts = [];
    FC.ALERT_CODES.forEach((code, i) => { if (c.alerts[i]) alerts.push(code); });
    return {
      fw: '1.0.0-demo', sim: true, demo: true, speed: sim.speed, up: Math.floor(sim.t / 1000),
      time: sim.now(), outage: out,
      st: out ? 'POWER OUT' : FC.STATE_NAMES[c.state_], st_s: c.stateSeconds(),
      src: FC.SRC_NAMES[c.src],
      cab: out ? null : r1(m.r_cab), evap: out ? null : r1(m.r_evap),
      bak: out || !sim.settings.backup_sensor ? null : r1(m.r_bak),
      amps: out || !sim.settings.current_sensor ? null : r1(m.r_amps, 2),
      comp: sim.comp ? 1 : 0, heat: sim.heat ? 1 : 0,
      sp: c.s.setpoint_f, diff: c.s.diff_f, warm: c.s.warm_alarm_f,
      def_h: r1(c.hoursToDefrost(), 2),
      alerts, stalls: c.stalls,
      bl: { on: r1(bl.on_s / 60), off: r1(bl.off_s / 60), heat: r1(bl.heat_s / 60), n: bl.cycles, ready: FC.blReady(bl) },
      net: { rssi: -58, ip: 'demo', ntfy: !!sim.settings.ntfy_topic, hb: !!sim.settings.hc_url },
      reset: 'poweron', stage: 3,
      model: { cab: r1(m.cab_t, 2), evap: r1(m.evap_t, 2), frost: r1(m.frost, 2), ambient: m.p.ambient_f, doors: m.p.doors_per_day },
      faults: m.f,
    };
  }

  function history(h) {
    const want = Math.min(Math.round(h * 60), sim.hist.length);
    const src = sim.hist.slice(sim.hist.length - want);
    const step = Math.max(1, Math.ceil(src.length / 600));
    const out = { step: step * 60, end: sim.now(), cab: [], evap: [], amps: [], st: [] };
    for (let i = 0; i < src.length; i += step) {
      const seg = src.slice(i, i + step);
      const avg = (k) => { const v = seg.map((x) => x[k]).filter((x) => x != null); return v.length ? r1(v.reduce((a, b) => a + b, 0) / v.length, 2) : null; };
      const amps = seg.map((x) => x.amps).filter((x) => x != null);
      out.cab.push(avg('cab')); out.evap.push(avg('evap'));
      out.amps.push(amps.length ? r1(Math.max(...amps), 2) : null);
      out.st.push(seg[seg.length - 1].st);
    }
    return out;
  }

  const NET_DEFAULTS = { ntfy_topic: '', ntfy_server: 'https://ntfy.sh', hc_url: '', bright: 70, night_dim: true, div_r: 22000 };
  Object.assign(sim.settings, NET_DEFAULTS);

  function settings() { return Object.assign({}, sim.settings); }
  function saveSettings(obj) {
    Object.assign(sim.settings, obj);
    const core = FC.defaultSettings();
    for (const k in core) if (k in sim.settings) sim.c.s[k] = sim.settings[k];
    sim.m.f.backup_present = !!sim.settings.backup_sensor || sim.m.f.backup_present;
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
      case 'cal_ice': case 'cal_point': case 'cal_reset': return res(true, 'Calibration is simulated in the demo (sensors are perfect here)');
      case 'ntfy_test': return res(!!sim.settings.ntfy_topic, sim.settings.ntfy_topic ? 'Demo: a test notification would be sent now' : 'Set a topic first');
      case 'reboot': sim.outage(0.05); return res(true, 'Rebooting');
      case 'sim_speed': sim.speed = Math.max(1, Math.min(3600, Number(a.v) || 1)); return res(true, `Speed ${sim.speed}×`);
      case 'sim_door': m.doorOpen(); sim.log('info', 'Door opened (simulated)'); return res(true, 'Door opened');
      case 'sim_frost': m.frost += Number(a.v) || 0.5; sim.log('info', 'Added frost to the coil'); return res(true, 'Frost added');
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
    history: async (h) => history(h),
    events: async () => ({ events: sim.events.slice(0, 100) }),
    settings: async () => settings(),
    saveSettings: async (o) => saveSettings(o),
    cmd: async (c, a) => cmd(c, a),
  };
})();
