// Confirms web/engine.js (the demo) behaves exactly like the C++ core.
//  1) Replays sensor traces recorded by the C++ simulator through the JS
//     controller and compares every output, every second.
//  2) Runs the JS model + controller closed-loop for 3 days and compares
//     with the C++ run minute by minute.
// Run: ./host_sim trace && ./host_sim normal && node crosscheck.js
const fs = require('fs');
const FC = require('../web/engine.js');
let failures = 0;

function num(s) { return s === 'nan' || s === '-nan' ? NaN : Number(s); }

const TRACES = {
  trace_normal: {}, trace_stall: {}, trace_cabfail: {},
  trace_door: { setup: (c) => { c.s.door_sensor = true; } },
  trace_v5: { setup: (c) => { c.s.v5_sensor = true; } },
  trace_bltest: { at: [[36 * 3600000, (c) => c.cmdBaselineTest(true)]] },
};
for (const [name, cfg] of Object.entries(TRACES)) {
  const path = `out/${name}.csv`;
  if (!fs.existsSync(path)) { console.log(`skip ${name} (run ./host_sim trace)`); continue; }
  const lines = fs.readFileSync(path, 'utf8').trim().split('\n');
  const c = new FC.Controller();
  if (cfg.setup) cfg.setup(c);
  c.begin(0, null);
  const at = (cfg.at || []).slice();
  let bad = 0, firstBad = null;
  for (const ln of lines) {
    const [t, cab, evap, bak, amps, door, v5, comp, heat, st, mask, test, ch] = ln.split(",");
    while (at.length && at[0][0] <= Number(t)) at.shift()[1](c);
    const o = c.step({ now_ms: Number(t), cab_f: num(cab), evap_f: num(evap), backup_f: num(bak), amps: num(amps), door: Number(door), v5: num(v5), comp_health: ch === undefined ? -1 : Number(ch) });
    const ok = (o.comp ? 1 : 0) === Number(comp) && (o.heater ? 1 : 0) === Number(heat) &&
      c.state_ === Number(st) && c.alertMask() === Number(mask) && (c.p.test.active ? 1 : 0) === Number(test);
    if (!ok) { bad++; if (!firstBad) firstBad = { t, want: [comp, heat, st, mask, test], got: [o.comp, o.heater, c.state_, c.alertMask(), c.p.test.active] }; }
  }
  console.log(`${name}: ${lines.length} steps, ${bad} mismatches` + (firstBad ? ` first ${JSON.stringify(firstBad)}` : ''));
  if (bad) failures++;
}

// Closed loop
{
  const ref = fs.readFileSync('out/normal.csv', 'utf8').trim().split('\n').slice(1).map((l) => l.split(','));
  const m = new FC.FreezerModel(), c = new FC.Controller();
  m.reset(0.0, -5.0, 0.3);
  c.begin(0, null);
  let comp = false, heat = false, row = 0, bad = 0, maxdT = 0, first = null;
  for (let t = 0; t <= 72 * 3600000; t += 1000) {
    m.step(1.0, comp, heat);
    const o = c.step({ now_ms: t, cab_f: m.r_cab, evap_f: m.r_evap, backup_f: m.r_bak, amps: m.r_amps, door: m.r_door, v5: m.r_v5 });
    comp = o.comp; heat = o.heater;
    if (t % 60000 === 0) {
      const r = ref[row++];
      const dT = Math.max(Math.abs(m.cab_t - Number(r[1])), Math.abs(m.evap_t - Number(r[3])));
      maxdT = Math.max(maxdT, dT);
      const same = (comp ? 1 : 0) === Number(r[6]) && (heat ? 1 : 0) === Number(r[7]) &&
        c.state_ === Number(r[8]) && c.alertMask() === Number(r[10]) && dT < 0.006;
      if (!same) { bad++; if (!first) first = { min: row - 1, ref: r, js: [m.cab_t, m.evap_t, comp, heat, c.state_] }; }
    }
  }
  console.log(`closed loop 72h: ${row} minutes compared, ${bad} mismatches, max temp diff ${maxdT.toExponential(2)}` +
    (first ? ` first ${JSON.stringify(first)}` : ''));
  if (bad) failures++;
}
console.log(failures ? 'CROSSCHECK FAILED' : 'CROSSCHECK OK');
process.exit(failures ? 1 : 0);
