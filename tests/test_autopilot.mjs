// The V3 autopilot (web/autopilot.js): the Riccati solver against scipy's
// solve_continuous_are, and a closed-loop flight of AWETrim's optimal cycle at
// 8 m/s on the 6-DOF kite (no crash, path held, cycles closed, power).
//
//   node tests/test_autopilot.mjs [--data web/kite_data.js] [--seconds 150]
import { loadPhysics, argValue, report, fmt } from "./lib.mjs";

const { KitePhysics: K, KITE_DATA, KiteAutopilot: AP } = loadPhysics({ seed: 1 });
const failures = [];
const check = (ok, msg) => { if (!ok) failures.push(msg); };

// --- LQR gains of the path-error dynamics (scipy.linalg.solve_continuous_are) ---
const ref = { 0.02: [15.58445203, 23.42944553, 2.96202818], 0.1: [15.58445203, 23.64038849, 2.97796846], 0.3: [15.58445203, 24.16681915, 3.01747327] };
for (const [a1, Kref] of Object.entries(ref)) {
  const Kg = AP.lqrGain(+a1, AP.DEFAULTS);
  console.log(`LQR v_t/l = ${a1}: K = [${Kg.map((x) => fmt(x, 6)).join(", ")}]`);
  check(Kg.every((x, i) => Math.abs(x - Kref[i]) < 1e-6 * Math.abs(Kref[i])), `LQR gain at v_t/l = ${a1} differs from scipy's`);
}

// --- closed loop: the optimal cycle at 8 m/s, 6-DOF ---
const O = KITE_DATA.optimum;
if (O && O.ghost && KITE_DATA.coeffs6dof) {
  const wind = 8, T = +argValue("--seconds", 150), dt = 1 / 240;
  const k = O.wind.indexOf(wind), g = O.ghost[k];
  const sim = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: wind });
  sim.cmd.winchMode = "auto"; sim.cmd.autoDepower = true; sim.cmd.pump.autoSwitch = false;
  const p = g.xyz.slice(0, 3), q = g.xyz.slice(3, 6);
  sim.reset({ windRef: wind, startPos: p, startVel: q.map((x, i) => (x - p[i]) / g.dt), depower: g.depower[0],
              vWinch: sim.optimum.at("reel_out_speed", wind), tension: sim.optimum.at("reel_out_tension", wind) });
  const ap = new AP.V3Autopilot(sim, g);
  let y2 = 0, n = 0, yMax = 0;
  for (let i = 0; i < T / dt && !sim.crashed && !sim.collapsed; i++) {
    const L = ap.update(); sim.step(dt);
    if (L && sim.t > 10) { y2 += L.yE ** 2; n++; yMax = Math.max(yMax, Math.abs(L.yE)); }
  }
  const cy = sim.cycle, rms = Math.sqrt(y2 / Math.max(n, 1)) * 180 / Math.PI, P = cy.validTime ? cy.energyValid / cy.validTime : 0;
  console.log(`autopilot 6dof ${wind} m/s, ${fmt(sim.t, 0)} s: crashed ${sim.crashed}, collapsed ${sim.collapsed}, cross-track RMS ${fmt(rms, 2)} deg, ` +
              `max ${fmt(yMax * 180 / Math.PI, 2)} deg, cycles ${cy.count}/${cy.closed}, power ${fmt(P / 1000, 2)} kW (optimum ${fmt(O.power[k] / 1000, 2)})`);
  check(!sim.crashed && !sim.collapsed, "autopilot: the kite crashed or collapsed");
  check(rms < 1 && yMax < 3 * Math.PI / 180, "autopilot: the path was not held (cross-track RMS < 1 deg, max < 3 deg)");
  check(cy.count >= 1, "autopilot: no valid cycle closed");
  check(P > 0.8 * O.power[k], "autopilot: mean power below 80 % of the optimum");
} else console.log("autopilot flight: SKIP (no optimum or coeffs6dof in the kite data)");

report(failures);
