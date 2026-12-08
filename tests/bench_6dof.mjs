// Time per 240 Hz step of the 6dof model: the coefficient evaluation, the
// rigid body's loads, and a whole KiteSim step (loads, the 20-segment XPBD
// tether with the rigid body on 10 substeps x 2 iterations, bookkeeping).
// Target < 1 ms per step; the real-time budget is 1/240 s = 4.17 ms.
//
//   node tests/bench_6dof.mjs [--data web/kite_data.js] [--seconds 60]
import { loadPhysics, kiteDataPath, argValue } from "./lib.mjs";

const TARGET_MS = 1.0, BUDGET_MS = 1000 / 240;
const { KitePhysics: K, KITE_DATA } = loadPhysics({ seed: 1 });
if (!KITE_DATA || !KITE_DATA.coeffs6dof) { console.log(`SKIP: ${kiteDataPath()} has no coeffs6dof`); process.exit(0); }
const seconds = +argValue("--seconds", 60);
const now = () => Number(process.hrtime.bigint()) / 1e6;

function time(label, n, fn) {
  for (let i = 0; i < Math.min(n, 2000); i++) fn(i);   // warm-up
  const t0 = now();
  for (let i = 0; i < n; i++) fn(i);
  const ms = (now() - t0) / n;
  console.log(`${label.padEnd(34)} ${(1000 * ms).toFixed(2).padStart(8)} us`);
  return ms;
}

const co = K.makeCoeffs6dof(KITE_DATA.coeffs6dof);
const ax = co.axis, span = (g, f) => g[0] + f * (g[g.length - 1] - g[0]);
let sink = 0;
time("evaluate (static + rates)", 200000, (i) => {
  const f = (i % 997) / 997;
  sink += co.evaluate(span(ax.alpha, f), span(ax.beta, 1 - f), span(ax.u_p, f), span(ax.u_s, f), span(ax.v_a, 1 - f), 0.01, -0.02, 0.03).C[2];
});

const mk = (model) => {
  const sim = new K.KiteSim(KITE_DATA, { model, windRef: 8, tetherLength: 200, elevationDeg: 30, speed: 20, depower: 1.5, headingUp: true });
  sim.cmd.vWinch = 0;
  return sim;
};
const s6 = mk("6dof");
time("RigidKite.loads", 100000, () => { sink += s6.rb.loads(s6.env6dof()).alpha; });

const steps = Math.round(seconds * 240);
const results = {};
for (const model of ["rom", "6dof"]) {
  const sim = mk(model);
  results[model] = time(`KiteSim.step ${model} (${seconds} s flown)`, steps, (i) => {
    // gentle steering so the kite keeps flying; restart if it lands
    sim.cmd.us = 0.03 * Math.sin(i / 240);
    sim.step(1 / 240);
    if (sim.crashed) { const c = sim.cmd; sim.reset({ windRef: 8, tetherLength: 200, elevationDeg: 30, speed: 20, depower: 1.5, headingUp: true }); sim.cmd = c; }
  });
}
const ms = results["6dof"];
console.log(`6dof step: ${ms.toFixed(3)} ms (target < ${TARGET_MS} ms, budget ${BUDGET_MS.toFixed(2)} ms); rom ${results.rom.toFixed(3)} ms` + (sink === 42 ? "" : ""));
if (ms > BUDGET_MS) { console.log("FAIL: over the real-time budget"); process.exit(1); }
console.log(ms < TARGET_MS ? "PASS" : "PASS (over the 1 ms target, within the budget)");
