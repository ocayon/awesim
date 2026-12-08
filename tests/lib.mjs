// Shared helpers of the headless tests (plain Node, no npm dependencies).
// The game's scripts are plain browser scripts (no modules): they are run in
// a vm context, as the browser runs them, and read back from its globals.
//
// Kite data: web/kites/v3.js, or the file named by --data PATH or the
// AWESIM_KITE_DATA environment variable (e.g. a local export with a trial
// coefficient file that is not committed).
import fs from "node:fs";
import path from "node:path";
import vm from "node:vm";
import { fileURLToPath } from "node:url";

export const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");

export function argValue(name, fallback = null) {
  const i = process.argv.indexOf(name);
  return i >= 0 && i + 1 < process.argv.length ? process.argv[i + 1] : fallback;
}

export function kiteDataPath() {
  return path.resolve(argValue("--data", process.env.AWESIM_KITE_DATA || path.join(ROOT, "web", "kites", "v3.js")));
}

// { KitePhysics, KITE_DATA, KiteAutopilot } from a fresh vm context. seed: a deterministic
// Math.random, else the engine's (the physics draws no random numbers now).
export function loadPhysics({ data = kiteDataPath(), seed = null } = {}) {
  const ctx = { console };
  vm.createContext(ctx);
  if (seed !== null)
    vm.runInContext(`(function(){let s=${seed >>> 0};Math.random=function(){s=(Math.imul(s,1103515245)+12345)>>>0;return s/4294967296;};})();`, ctx);
  if (data) vm.runInContext(fs.readFileSync(data, "utf8"), ctx, { filename: data });
  vm.runInContext(fs.readFileSync(path.join(ROOT, "web", "physics.js"), "utf8"), ctx, { filename: "physics.js" });
  vm.runInContext(fs.readFileSync(path.join(ROOT, "web", "autopilot.js"), "utf8"), ctx, { filename: "autopilot.js" });
  return { KitePhysics: ctx.KitePhysics, KITE_DATA: ctx.KITE_DATA, KiteAutopilot: ctx.KiteAutopilot };
}

// A small coefficient file (format "awe-kite-6dof-coeffs" v1) with constant
// coefficients C (6) and no rate terms, for tests that need no real tables.
export function constantCoeffs({ C = [0, 0, 0, 0, 0, 0], mass = 30, cg = [0, 0, -4], inertia = [[900, 0, -10], [0, 800, 0], [-10, 0, 120]],
  kcu = { cd_area_axial: 0, cd_area_broadside: 0 } } = {}) {
  // alpha over the whole circle: past the top of the alpha grid the loads blend into
  // stalled-canopy drag, which a constant (e.g. zero-aero) test kite must not get
  const axes = { alpha: [-Math.PI, Math.PI], beta: [-1, 1], u_p: [0, 3], u_s: [-1, 1], v_a: [0, 100] };
  const nS = 32, nR = 16;
  const values = {}, rates = {};
  ["CX", "CY", "CZ", "Cl", "Cm", "Cn"].forEach((k, i) => { values[k] = new Array(nS).fill(C[i]); });
  for (const k of ["Cl_p", "Cm_q", "Cn_r"]) rates[k] = new Array(nR).fill(0);
  return {
    format: "awe-kite-6dof-coeffs", version: 1,
    reference: { S_ref: 20, b_ref: 8, c_ref: 2.5, frame: "FRD", origin: "bridle_point", moment_reference_point: [0, 0, 0], angle_reference_point: cg },
    rigid_body: { mass, center_of_mass: cg, inertia_cg: inertia, kcu_drag: kcu },
    tables: {
      static: { order: ["alpha", "beta", "u_p", "u_s", "v_a"], axes, values },
      rates: { order: ["alpha", "u_p", "u_s", "v_a"], axes: { alpha: axes.alpha, u_p: axes.u_p, u_s: axes.u_s, v_a: axes.v_a }, values: rates },
    },
    validity: {}, check_points: [],
  };
}

// One step of dt of a RigidKite whose bridle point hangs on a fixed-length
// link to a fixed anchor: loads once, then `substeps` XPBD substeps with
// `iterations` sweeps of the (zero-compliance) distance constraint, as the
// game's tether. Returns the substep-averaged link tension [N].
export function stepLink(rb, env, dt, anchor, length, { substeps = 10, iterations = 2, tensionOnly = false } = {}) {
  rb.loads(env);
  const hs = dt / substeps;
  let T = 0;
  for (let s = 0; s < substeps; s++) {
    rb.integrate(hs);
    let lam = 0;
    for (let it = 0; it < iterations; it++) lam += rb.solveDistance(anchor, 0, length, lam, 0, tensionOnly);
    rb.updateVelocities(hs);
    T += -lam / (hs * hs);
  }
  return T / substeps;
}

export const fmt = (x, d = 3) => (Math.abs(x) >= 1e4 || (Math.abs(x) < 1e-3 && x !== 0) ? x.toExponential(2) : x.toFixed(d));

export function report(failures) {
  if (failures.length) {
    console.log(`FAIL (${failures.length})`);
    failures.forEach((f) => console.log("  - " + f));
    process.exit(1);
  }
  console.log("PASS");
}
