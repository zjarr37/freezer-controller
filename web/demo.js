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
    { name: 'min', period: 60, len: 24 * 60, minmax: false },
    { name: '10m', period: 600, len: 8 * 24 * 6, minmax: true },
    { name: 'hour', period: 3600, len: 92 * 24, minmax: true },
    { name: 'day', period: 86400, len: 730, minmax: true },
  ];
  const SEC_LEN = 900;

  function newAcc() {
    return { n: 0, cab: 0, cabn: 0, cmin: Infinity, cmax: -Infinity, evap: 0, evapn: 0, emax: -Infinity,
      amps: -1, an: 0, ac: 0, ah: 0, comp: 0, doors: 0, flags: 0, st: 0, v5: 0, v5n: 0, v5min: Infinity };
  }
  const r2 = (v) => Math.round(v * 100) / 100;
  const r3 = (v) => Math.round(v * 1000) / 1000;

  // Point form shared by all tiers (same fields the firmware merges).
  function secPoint(x, prev) {
    const out = x.outage;
    return { cab: x.cab, cab_min: x.cab, cab_max: x.cab, evap: x.evap, evap_max: x.evap, amps: x.amps,
      duty: x.comp ? 100 : 0, doors: (x.door === 1 && !(prev && prev.door === 1)) ? 1 : 0,
      flags: (x.test ? 4 : 0) | (x.door === 1 ? 8 : 0) | (out ? 2 : 0) | (x.st === FC.ST.DEFROST ? 1 : 0),
      st: out ? 9 : x.st, ac: x.amps == null ? null : (x.comp ? x.amps : 0), ah: x.amps == null ? null : (x.heat ? x.amps : 0),
      v5: x.v5 == null ? null : x.v5, v5_min: x.v5 == null ? null : x.v5 };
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
        if (x.amps != null) { a.amps = Math.max(a.amps, x.amps); a.an++; if (x.comp) a.ac += x.amps; if (x.heat) a.ah += x.amps; }
        if (x.v5 != null) { a.v5 += x.v5; a.v5n++; a.v5min = Math.min(a.v5min, x.v5); }
        if (x.comp) a.comp++;
        a.doors += x.doorEdge || 0;
        a.flags |= (x.st === FC.ST.DEFROST ? 1 : 0) | (x.outage ? 2 : 0) | (x.test ? 4 : 0) | (x.door === 1 ? 8 : 0);
        a.st = x.outage ? 9 : x.st;
        if (++T.t >= T.period) {
          T.t = 0;
          T.pts.push({
            cab: a.cabn ? r2(a.cab / a.cabn) : null, cab_min: a.cabn ? r2(a.cmin) : null, cab_max: a.cabn ? r2(a.cmax) : null,
            evap: a.evapn ? r2(a.evap / a.evapn) : null, evap_max: a.evapn ? r2(a.emax) : null,
            amps: a.amps >= 0 ? r2(a.amps) : null, duty: Math.round(100 * a.comp / a.n), doors: a.doors, flags: a.flags,
            st: T.minmax ? ((a.flags & 2) ? 9 : (a.flags & 1) ? 3 : 1) : a.st,
            ac: a.an ? Math.round(a.ac / a.an * 50) / 50 : null, ah: a.an ? Math.round(a.ah / a.an * 50) / 50 : null,
            v5: a.v5n ? r2(a.v5 / a.v5n) : null, v5_min: a.v5n ? r2(a.v5min) : null,
          });
          if (T.pts.length > T.len) T.pts.shift();
          T.acc = newAcc();
        }
      }
    }
    // Same answer as the firmware's /api/history?a=&b=&n=: window in seconds ago,
    // finest tier that reaches back to a, merged to <= n points.
    query(a, b = 0, n = 600) {
      n = Math.max(10, Math.min(2000, n)); b = Math.max(0, b); a = Math.max(a, b + 1);
      const tiers = [{ name: 'sec', period: 1, phase: 0, pts: this.sec, isSec: true }].concat(this.tiers.map((T) => ({ name: T.name, period: T.period, phase: T.t, pts: T.pts, minmax: T.minmax })));
      let T = null, best = tiers[0], bestSpan = -1;
      for (const t of tiers) {
        const span = t.pts.length ? t.phase + t.pts.length * t.period : 0;
        if (t.pts.length && span >= a) { T = t; break; }
        if (span > bestSpan) { bestSpan = span; best = t; }
      }
      T = T || best;
      const cnt0 = T.pts.length, P = T.period;
      let iOld = 0, iNew = -1;
      if (cnt0) {
        iOld = Math.max(0, cnt0 - 1 - Math.floor((a - T.phase) / P));
        iNew = Math.min(cnt0 - 1, cnt0 - 1 - Math.floor(Math.max(0, b - T.phase) / P));
      }
      const cnt = Math.max(0, iNew - iOld + 1);
      const k = cnt > n ? Math.ceil(cnt / n) : 1, nb = cnt ? Math.ceil(cnt / k) : 0;
      const mm = !!T.minmax || k > 1;
      const out = { tier: T.name, step: k * P, ago: T.phase + (cnt0 - 1 - iOld - (k - 1) / 2 + 0.5) * P, n: nb,
        cab: [], cab_min: mm ? [] : null, cab_max: mm ? [] : null, evap: [], evap_max: mm ? [] : null,
        amps: [], duty: [], doors: [], flags: [], st: [], ac: [], ah: [], v5: [], v5_min: mm ? [] : null };
      const pt = (i) => T.isSec ? secPoint(T.pts[i], T.pts[i - 1]) : T.pts[i];
      for (let j = 0; j < nb; j++) {
        const s0 = iOld + j * k, s1 = Math.min(iNew + 1, s0 + k);
        let sc = 0, nc = 0, mn = Infinity, mx = -Infinity, se = 0, ne = 0, ex = -Infinity, am = -1, sd = 0, nd = 0, dr = 0, fl = 0, st = 1, sac = 0, sah = 0, na = 0, sv = 0, nv = 0, vmn = Infinity;
        for (let i = s0; i < s1; i++) {
          const p = pt(i);
          if (p.cab != null) { sc += p.cab; nc++; mn = Math.min(mn, p.cab_min != null ? p.cab_min : p.cab); mx = Math.max(mx, p.cab_max != null ? p.cab_max : p.cab); }
          if (p.evap != null) { se += p.evap; ne++; ex = Math.max(ex, p.evap_max != null ? p.evap_max : p.evap); }
          if (p.amps != null && p.amps > am) am = p.amps;
          if (p.ac != null) { sac += p.ac; sah += p.ah || 0; na++; }
          if (p.v5 != null) { sv += p.v5; nv++; vmn = Math.min(vmn, p.v5_min != null ? p.v5_min : p.v5); }
          sd += p.duty; nd++; dr += p.doors; fl |= p.flags; st = p.st;
        }
        out.cab.push(nc ? r2(sc / nc) : null); out.evap.push(ne ? r2(se / ne) : null);
        if (mm) { out.cab_min.push(nc ? r2(mn) : null); out.cab_max.push(nc ? r2(mx) : null); out.evap_max.push(ne ? r2(ex) : null); }
        out.amps.push(am >= 0 ? r2(am) : null); out.duty.push(nd ? Math.round(sd / nd) : 0);
        out.doors.push(dr); out.flags.push(fl); out.st.push(st);
        out.ac.push(na ? r3(sac / na) : null); out.ah.push(na ? r3(sah / na) : null);
        out.v5.push(nv ? r2(sv / nv) : null); if (mm) out.v5_min.push(nv ? r2(vmn) : null);
      }
      return out;
    }
    doors24h() { const T = this.tiers[0]; return T.pts.slice(-1440).reduce((a, x) => a + x.doors, 0) + T.acc.doors; }
  }

  // Compressor start log (mirrors starts.cpp)
  class StartLog {
    constructor() { this.mon = new FC.StartMonitor(); this.recs = []; this.days = []; this.dacc = null; }
    record(r, epochS) {
      r.t = Math.floor(epochS);
      this.recs.push(r); if (this.recs.length > 150) this.recs.shift();
      const day = Math.floor(epochS / 86400);
      if (!this.dacc || this.dacc.day !== day) { if (this.dacc) this.closeDay(); this.dacc = { day, n: 0, fails: 0, ms: 0, ms_max: 0, peak: 0, run: 0 }; }
      const d = this.dacc;
      if (r.flags & FC.STF.FAILED) d.fails++;
      else { d.n++; d.ms += r.start_ms; d.peak += r.peak_ca; d.run += r.run_ca; d.ms_max = Math.max(d.ms_max, r.start_ms); }
    }
    dayRow(d) { return [d.day, d.n, d.fails, d.n ? Math.round(d.ms / d.n) : 0, d.ms_max, d.n ? Math.round(d.peak / d.n) : 0, d.n ? Math.round(d.run / d.n) : 0]; }
    closeDay() { this.days.push(this.dayRow(this.dacc)); if (this.days.length > 365) this.days.shift(); }
    stateJson() {
      const L = this.mon.L;
      return { h: this.mon.health(), n: L.n, learn_n: FC.StartMonitor.LEARN_N, base_ms: Math.round(L.base_ms), sd_ms: Math.round(L.base_sd_ms), watch_ms: Math.round(this.mon.watchMs()), rec_ms: Math.round(L.rec_ms), base_run: r2(L.base_run), rec_run: r2(L.rec_run), fails: L.fails };
    }
    json() {
      const L = this.mon.L;
      return { health: this.stateJson(), base_peak: r2(L.base_peak), rec_peak: r2(L.rec_peak), lowres: false,
        recent: this.recs.slice(-100).map((r) => [r.t, r.peak_ca, r.start_ms, r.avg_ca, r.run_ca, r.flags]),
        daily: this.days.concat(this.dacc && (this.dacc.n || this.dacc.fails) ? [this.dayRow(this.dacc)] : []) };
    }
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
      this.hist = new History(); this.starts = new StartLog(); this.sinceOn = 99; this.events = []; this.prevMask = 0; this.prevState = FC.ST.STARTUP;
      this.prevTest = false; this.prevDoorOpens = 0; this.bb = null; this.resetReason = 'poweron';
      this.outageUntil = -1; this.saved = JSON.parse(JSON.stringify(this.c.p));
      this.epoch0 = Date.now() - 5 * 86400 * 1000;
      this.log('info', 'Simulated freezer powered on');
      for (let i = 0; i < 5 * 86400; i++) this.stepOnce();  // 5 days of history: baseline and start health learned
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
      // Start monitor at mains-cycle resolution (as the board's sampler feeds it)
      const sl = this.starts, wasOn = this.comp;
      if (this.comp && this.c.s.current_sensor) {
        if (this.sinceOn < 31) {
          for (let k = 0; k < 60; k++) {
            if (sl.mon.sample(m.startAmps(this.sinceOn), true, 1 / 60)) this._startDone(sl.mon.rec);
            this.sinceOn += 1 / 60;
          }
        } else this.sinceOn += 1;
      }
      const o = this.c.step({ now_ms: this.t, cab_f: m.r_cab, evap_f: m.r_evap, backup_f: m.r_bak, amps: m.r_amps, door: m.r_door, v5: m.r_v5, comp_health: this.c.s.current_sensor ? sl.mon.health() : -1 });
      if (o.comp && !wasOn) this.sinceOn = 0;
      if (!o.comp && wasOn && sl.mon.sample(m.startAmps(this.sinceOn), false, 1 / 60)) this._startDone(sl.mon.rec);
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
        door: c.s.door_sensor ? m.r_door : -1, doorEdge: edge, test: c.p.test.active, v5: c.s.v5_sensor ? r2(m.r_v5) : null,
      });
    }

    _startDone(r) {
      this.starts.record(r, this.now() / 1000);
      if (r.flags & FC.STF.FAILED) this.log('alert', `Compressor failed to start (${(r.peak_ca / 100).toFixed(1)} A for ${(r.start_ms / 1000).toFixed(1)} s)`);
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
      fw: '1.2.0-demo', sim: true, demo: true, speed: sim.speed, up: Math.floor((sim.t - sim.bootT) / 1000),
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
      ...(() => { const su = out ? 0 : c.startupLeft(), rest = out ? 0 : c.compRestLeft();
        return { wait_s: Math.max(su, rest), wait_why: su >= rest ? (su ? 'startup' : '') : 'rest', rest_s: rest }; })(),
      alerts, stalls: c.stalls,
      bl: { on: r1(bl.on_s / 60), off: r1(bl.off_s / 60), heat: r1(bl.heat_s / 60), n: bl.cycles, ready: FC.blReady(bl) },
      net: { rssi: -58, ip: 'demo', ntfy: !!sim.settings.ntfy_topic, hb: !!sim.settings.hc_url },
      hall_mv: S.door_sensor && !out ? (m.r_door === 1 ? 2490 : 2712) : null, door_frac: S.door_sensor && !out ? (m.r_door === 1 ? 2.2 : 0.04) : null,
      def_wait: c.defrostWaiting(), fast_adc: true, pf: S.pf_comp, mains_v: S.mains_v, kwh_price: S.kwh_price, ecal_t0: S.ecal_t0,
      health: S.current_sensor ? sim.starts.stateJson() : null,
      reset: sim.resetReason, stage: 3, safe: false, bb: !!sim.bb,
      model: { cab: r1(m.cab_t, 2), evap: r1(m.evap_t, 2), frost: r1(m.frost, 2), ambient: m.p.ambient_f, doors: m.p.doors_per_day },
      faults: m.f,
    };
  }

  const NET_DEFAULTS = { ntfy_topic: '', ntfy_server: 'https://ntfy.sh', hc_url: '', bright: 70, night_dim: true, div_r: 22000, acs_r_top: 10000, acs_r_bot: 20000, v5_r_top: 10000, v5_r_bot: 10000, sim_mode: true, sim_speed: 60, backup_ntfy: true, ota_pw: '', use_https: false };
  Object.assign(sim.settings, NET_DEFAULTS);

  function settings() { const o = Object.assign({}, sim.settings); o.ota_pw_set = !!o.ota_pw; delete o.ota_pw; return o; }
  function saveSettings(obj) {
    Object.assign(sim.settings, obj);
    const core = FC.defaultSettings();
    for (const k in core) if (k in sim.settings) sim.c.s[k] = sim.settings[k];
    if (sim.settings.backup_sensor) sim.m.f.backup_present = true;
    sim.log('info', 'Settings saved');
    return settings();
  }

  let demoConfirm = 0, demoSkip = 0;  // two-press windows (compressor test, skip wait)
  function cmd(c, a = {}) {
    const ctl = sim.c, m = sim.m;
    const res = (ok, msg) => ({ ok, msg });
    switch (c) {
      case 'defrost': return ctl.cmdDefrost() ? (sim.log('info', 'Manual defrost requested'), res(true, 'Defrost starting')) : res(false, ctl.refusal);
      case 'end_defrost': return ctl.cmdEndDefrost() ? res(true, 'Ending defrost') : res(false, ctl.refusal);
      case 'test_comp': {  // same two-press rule as the firmware
        const left = ctl.compRestLeft();
        if (left && !(demoConfirm && Date.now() < demoConfirm)) {
          demoConfirm = Date.now() + 10000;
          return res(false, `Compressor still needs ${left} s of rest. Press again within 10 s to start it anyway`);
        }
        demoConfirm = 0;
        return ctl.cmdTest(true, false, a.s || 10) ? res(true, left ? 'Compressor relay on (rest skipped)' : 'Compressor relay on') : res(false, ctl.refusal);
      }
      case 'skip_wait': {  // same two-press rule as the firmware
        const su = ctl.startupLeft(), rest = ctl.compRestLeft();
        if (!su && !rest) { demoSkip = 0; return res(false, 'Nothing to skip'); }
        if (!(demoSkip && Date.now() < demoSkip)) {
          demoSkip = Date.now() + 10000;
          return res(false, `This skips ${[su && 'the startup delay', rest && 'the compressor rest'].filter(Boolean).join(' and ')}. Press again within 10 s to confirm`);
        }
        demoSkip = 0; ctl.cmdSkipWait(); sim.log('info', 'Wait skipped from the app');
        return res(true, "Skipped. The compressor can start whenever it's needed");
      }
      case 'test_heat': return ctl.cmdTest(false, true, a.s || 10) ? res(true, 'Heater relay on') : res(false, ctl.refusal);
      case 'end_test': ctl.cmdEndTest(); return res(true, 'Test ended');
      case 'bltest_start': {
        if (!ctl.cmdBaselineTest(true)) return res(false, ctl.refusal);
        sim.prevTest = true; sim.log('info', 'Baseline test started');
        const S = ctl.s;
        return res(true, `Baseline test started: ${S.bltest_max_h > 0 ? S.bltest_max_h + ' h' : 'no time limit'}, ends early if +${S.bltest_hi_f}°F / −${S.bltest_lo_f}°F from target`);
      }
      case 'health_reset': sim.starts.mon.L = new FC.StartMonitor().L; sim.log('info', 'Compressor start health reset; relearning'); return res(true, 'Compressor start health will relearn over the next ~30 starts');
      case 'ecal_start': sim.settings.ecal_t0 = ctl.s.ecal_t0 = Math.floor(sim.now() / 1000); return res(true, 'Started. Reset the Kill-A-Watt\'s kWh now, then come back in a day or two');
      case 'ecal_cancel': sim.settings.ecal_t0 = ctl.s.ecal_t0 = 0; return res(true, 'Calibration cancelled');
      case 'bltest_stop': return ctl.cmdBaselineTest(false) ? res(true, 'Baseline test stopped') : res(false, ctl.refusal);
      case 'bltest_clear': if (!ctl.p.test.active) ctl.p.test = FC.newTest(); return res(true, 'Cleared');
      case 'cal_ice': case 'cal_point': case 'cal_reset': return res(true, 'Calibration is simulated in the demo (sensors are perfect here)');
      case 'cal_door_closed': case 'cal_door_ajar': return res(true, 'Door calibration is simulated in the demo');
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

  const SECRET = ['ntfy_topic', 'hc_url', 'ota_pw', 'sim_mode'];
  function backup() {
    const st = {};
    for (const k in sim.settings) if (!SECRET.includes(k)) st[k] = sim.settings[k];
    const L = sim.starts.mon.L;
    return { type: 'freezer-backup', v: 1, fw: '1.2.0-demo', t: Math.floor(sim.now() / 1000), settings: st,
      cal: { cab_r25: 2700, cab_beta: 3950, evap_r25: 2700, evap_beta: 3950, cab_ice_r: 0, evap_ice_r: 0, door_closed_mv: 2712, door_ajar_mv: 2610 },
      baseline: Object.assign({}, sim.c.p.bl),
      health: { n: L.n, base_ms: L.base_ms, base_sd_ms: L.base_sd_ms, base_peak: L.base_peak, base_run: L.base_run, rec_ms: L.rec_ms, rec_peak: L.rec_peak, rec_run: L.rec_run } };
  }
  function restore(o) {
    if (!o || o.type !== 'freezer-backup') return { ok: false, msg: "That isn't a freezer backup file" };
    const st = {};
    for (const k in (o.settings || {})) if (!SECRET.includes(k) && k in sim.settings) st[k] = o.settings[k];
    saveSettings(st);
    if (o.baseline && o.baseline.on_s > 0) sim.c.restoreBaseline(o.baseline);
    if (o.health) { const L = Object.assign(sim.starts.mon.L, o.health); L.base_m2 = L.n > 1 ? (L.base_sd_ms || 0) ** 2 * (L.n - 1) : 0; }
    sim.log('info', 'Settings restored from a backup');
    return { ok: true, msg: 'Restored (settings, calibration, baseline). WiFi, phone topic and passwords were left as they are' };
  }

  window.FC_API = {
    state: async () => state(),
    history: async (a, b, n) => sim.hist.query(a, b, n),
    starts: async () => sim.starts.json(),
    backup: async () => backup(),
    restore: async (o) => restore(o),
    ota: async (file, pw, onProgress) => {
      if (!file) return { ok: false, msg: 'Pick a firmware file first' };
      for (let p = 0; p <= 100; p += 20) { onProgress && onProgress(p); await new Promise((r) => setTimeout(r, 150)); }
      return { ok: true, msg: 'Demo: a real board would install this and restart (it confirms itself after 10 minutes)' };
    },
    events: async () => ({ events: sim.events.slice(0, 100) }),
    settings: async () => settings(),
    saveSettings: async (o) => saveSettings(o),
    cmd: async (c, a) => cmd(c, a),
    blackbox: async () => sim.bb || { have: false },
  };
})();
