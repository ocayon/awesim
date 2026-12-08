// Shared test cases between awes-dynamics' rigid-body 6-DOF model and this
// port (format "awe-kite-6dof-shared-cases" v1, tests/shared_cases/).
//
// The cases are in awes-dynamics frames (inertial: origin at the ground
// anchor, y along the wind, z down; body FRD); they are mapped to the world
// frame here by KitePhysics.AD_TO_WORLD (X = y_ad, Y = x_ad, Z = -z_ad).
//
//  * tier 0: coefficients (inputs -> C) and applied loads at fixed states
//    (aero + gravity + KCU drag, body axes, about the CoM): abs error <= tol,
//    for forces and moments tol x max(1, |expected|);
//  * tier 1: the bridle point on a rigid massless link (no tether drag), 10 s:
//    one zero-compliance XPBD distance constraint between a fixed anchor at
//    the origin and the bridle point, 240 Hz steps, 10 substeps x 2
//    iterations (the game's tether solver), loads once per step. Bridle-point
//    position, attitude and body rates against the reference trajectory.
//
// The cases belong to one coefficient file: their coeffs.sha256 must match
// KITE_DATA.coeffs6dof.source.sha256 (--allow-sha-mismatch to only warn).
//
//   node tests/run_shared_cases.mjs [--cases FILE] [--data web/kite_data.js] [--verbose]
import fs from "node:fs";
import path from "node:path";
import { ROOT, argValue, loadPhysics, kiteDataPath, stepLink, report, fmt } from "./lib.mjs";

const casesPath = path.resolve(argValue("--cases", path.join(ROOT, "tests", "shared_cases", "shared_cases_v1.json")));
const verbose = process.argv.includes("--verbose");
if (!fs.existsSync(casesPath)) { console.log(`SKIP: no shared cases at ${casesPath}`); process.exit(0); }
const { KitePhysics: K, KITE_DATA } = loadPhysics();
const cd = KITE_DATA && KITE_DATA.coeffs6dof;
if (!cd) { console.log(`SKIP: ${kiteDataPath()} has no coeffs6dof`); process.exit(0); }

const S = JSON.parse(fs.readFileSync(casesPath, "utf8"));
const failures = [];
if (S.format !== "awe-kite-6dof-shared-cases" || S.version !== 1) {
  console.log(`not an awe-kite-6dof-shared-cases v1 file: ${S.format} v${S.version}`); process.exit(1);
}
if (S.frame_map !== "AWESim X=y_ad, Y=x_ad, Z=-z_ad") failures.push(`unexpected frame_map '${S.frame_map}'`);
const shaCases = S.coeffs && S.coeffs.sha256, shaData = cd.source && cd.source.sha256;
if (shaCases !== shaData) {
  const msg = `coefficient file mismatch: cases ${String(shaCases).slice(0, 12)} (${S.coeffs && S.coeffs.source}), kite data ${String(shaData).slice(0, 12)} (${cd.source && cd.source.file})`;
  if (process.argv.includes("--allow-sha-mismatch")) console.log("WARNING: " + msg); else { console.log("FAIL: " + msg); process.exit(1); }
}

const { mat3vec, mat3Tvec, mat3mul } = K.mat;
const { sub, norm } = K.vec;
const M = K.AD_TO_WORLD;
const co = K.makeCoeffs6dof(cd);
const D = 180 / Math.PI;

// wind along +y_ad = world +x, h = -z_ad = world z
function windLaw(w) {
  if (w.law === "power") return (h) => w.w0 * Math.pow(Math.max(h, 0) / w.h0, w.z0);          // Malz Eq. 10
  if (w.law === "log") return (h) => (h > w.z0 ? w.w0 * Math.log(h / w.z0) / Math.log(w.h0 / w.z0) : 0);
  throw new Error(`unknown wind law '${w.law}'`);
}
function envOf(c, up, us) {
  const ws = windLaw(c.wind);
  return { wind: (p) => [ws(p[2]), 0, 0], rho: c.rho_air, g: c.g, up, us, collapsed: false };
}
// body state from awes-dynamics frames (p_cg or p_bridle)
function place(rb, s) {
  rb.setState({ R: mat3mul(M, s.R), v: mat3vec(M, s.v_cg), omega: s.omega });
  rb.p = s.p_cg ? mat3vec(M, s.p_cg) : sub(mat3vec(M, s.p_bridle), rb.bodyToWorld(rb.rB));
}
const angleBetween = (A, B) => {          // rotation angle of A^T B (row-major)
  let tr = 0; for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) tr += A[3 * k + i] * B[3 * k + i];
  return Math.acos(Math.min(1, Math.max(-1, (tr - 1) / 2)));
};

// ---- tier 0 ----
let n0 = 0, worst0 = 0;
const tier0Err = (name, got, exp, tol, scaled) => {
  const g = Array.isArray(got) ? got : [got], e = Array.isArray(exp) ? exp : [exp];
  g.forEach((x, i) => {
    const err = Math.abs(x - e[i]), lim = scaled ? tol * Math.max(1, Math.abs(e[i])) : tol;
    worst0 = Math.max(worst0, scaled ? err / Math.max(1, Math.abs(e[i])) : err);
    if (!(err <= lim)) failures.push(`${name}[${i}]: ${x} vs ${e[i]} (|err| ${err.toExponential(2)} > ${lim.toExponential(2)})`);
  });
};
for (const c of S.cases.filter((c) => c.tier === 0)) {
  n0++;
  const tol = c.tolerance ?? 1e-9, ex = c.expected;
  if (c.inputs) {
    const i = c.inputs;
    const ev = co.evaluate(i.alpha, i.beta, i.u_p, i.u_s, i.v_a, i.p_hat ?? 0, i.q_hat ?? 0, i.r_hat ?? 0);
    tier0Err(`${c.name} C`, ev.C, ex.C, tol, false);
    if ("clamped" in ex && ev.clamped !== ex.clamped) failures.push(`${c.name}: clamped ${ev.clamped} vs ${ex.clamped}`);
  } else {
    const s = c.state, rb = new K.RigidKite(co);
    place(rb, s);
    const L = rb.loads(envOf(c, s.u_p, s.u_s));
    if ("alpha" in ex) tier0Err(`${c.name} alpha`, L.alpha, ex.alpha, tol, false);
    if ("beta" in ex) tier0Err(`${c.name} beta`, L.beta, ex.beta, tol, false);
    if ("va" in ex) tier0Err(`${c.name} va`, L.va, ex.va, tol, true);
    if (ex.C) tier0Err(`${c.name} C`, L.C, ex.C, tol, false);
    if (ex.F_body) tier0Err(`${c.name} F_body`, L.Fbody, ex.F_body, tol, true);
    if (ex.M_cg_body) tier0Err(`${c.name} M_cg_body`, L.Mcg, ex.M_cg_body, tol, true);
    if ("clamped" in ex && L.clamped !== ex.clamped) failures.push(`${c.name}: clamped ${L.clamped} vs ${ex.clamped}`);
  }
}
console.log(`tier 0: ${n0} cases, max error ${worst0.toExponential(2)} (forces/moments relative to max(1, |x|))`);

// ---- tier 1 ----
const DT = 1 / 240;
for (const c of S.cases.filter((c) => c.tier === 1)) {
  const tr = c.trajectory, tol = c.tolerance;
  if (!c.tether || c.tether.model !== "rigid_massless_link") { failures.push(`${c.name}: tether model ${c.tether && c.tether.model} not supported`); continue; }
  const rb = new K.RigidKite(co);
  place(rb, c.initial);
  const ctrl = c.controls.slice().sort((a, b) => a.t - b.t);
  const controlsAt = (t) => { let u = ctrl[0]; for (const x of ctrl) if (x.t <= t + 1e-12) u = x; return u; };
  const perOut = Math.round(c.dt_out / DT), nSteps = Math.round(c.t_end / DT);
  const worst = { pos: [0, 0], att: [0, 0], om: [0, 0], alpha: [0, 0], beta: [0, 0], T: [0, 0] };
  const upd = (k, v, t) => { if (v > worst[k][0]) worst[k] = [v, t]; };
  let T = NaN, clampSim = 0, clampRef = 0;
  for (let k = 0; k <= nSteps; k++) {
    const t = k / 240, u = controlsAt(t), env = envOf(c, u.u_p, u.u_s);
    if (k % perOut === 0) {
      const j = k / perOut;
      if (j < tr.t.length) {
        if (Math.abs(tr.t[j] - t) > 1e-9) { failures.push(`${c.name}: trajectory time ${tr.t[j]} vs ${t}`); break; }
        const L = rb.loads(env);
        upd("pos", norm(sub(rb.bridlePoint(), mat3vec(M, tr.p_bridle[j]))), t);
        upd("att", angleBetween(rb.R(), mat3mul(M, tr.R[j])) * D, t);
        upd("om", norm(sub(rb.omega, tr.omega[j])), t);
        if (tr.alpha) upd("alpha", Math.abs(L.alpha - tr.alpha[j]) * D, t);
        if (tr.beta) upd("beta", Math.abs(L.beta - tr.beta[j]) * D, t);
        if (tr.tension && k > 0) upd("T", Math.abs(T - tr.tension[j]) / Math.max(Math.abs(tr.tension[j]), 1), t);
        if (L.clamped) clampSim++;
        if (tr.clamped && tr.clamped[j]) clampRef++;
        if (verbose && j % 20 === 0)
          console.log(`  ${c.name} t ${t.toFixed(2)}: |dp| ${fmt(norm(sub(rb.bridlePoint(), mat3vec(M, tr.p_bridle[j]))))} m, alpha ${fmt(L.alpha * D, 2)} (ref ${fmt(tr.alpha[j] * D, 2)}) deg, T ${fmt(T, 0)} (ref ${fmt(tr.tension[j], 0)}) N`);
      }
    }
    if (k === nSteps) break;
    T = stepLink(rb, env, DT, [0, 0, 0], c.tether.length, { substeps: K.SUBSTEPS, iterations: K.ITERATIONS });
    if (!Number.isFinite(T) || !rb.p.every(Number.isFinite)) { failures.push(`${c.name}: not finite at t = ${t}`); break; }
  }
  const ok = worst.pos[0] <= tol.position_m && worst.att[0] <= tol.attitude_deg && worst.om[0] <= tol.omega_rad_s;
  console.log(`tier 1 ${c.name}: ${ok ? "ok  " : "FAIL"} max |dp| ${fmt(worst.pos[0])} m (t ${worst.pos[1].toFixed(2)}), ` +
    `attitude ${fmt(worst.att[0])} deg (t ${worst.att[1].toFixed(2)}), |d omega| ${fmt(worst.om[0])} rad/s (t ${worst.om[1].toFixed(2)}); ` +
    `alpha ${fmt(worst.alpha[0])} deg, beta ${fmt(worst.beta[0])} deg, tension ${fmt(100 * worst.T[0], 2)} %; clamped samples ${clampSim} (ref ${clampRef})`);
  if (!ok) failures.push(`${c.name}: over tolerance (position ${tol.position_m} m, attitude ${tol.attitude_deg} deg, omega ${tol.omega_rad_s} rad/s)`);
}

report(failures);
