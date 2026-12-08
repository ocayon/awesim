// RigidKite (web/physics.js) without the real coefficient file: the frame map
// from awes-dynamics, quaternion helpers, the XPBD rigid-body constraint, a
// pendulum on a rigid link (energy, constraint, static tension); with the
// file (KITE_DATA.coeffs6dof): a short KiteSim flight and tether breaks (weak
// link, rupture).
//
//   node tests/test_rigid6dof.mjs [--data web/kite_data.js]
import { loadPhysics, constantCoeffs, stepLink, report, fmt } from "./lib.mjs";

const { KitePhysics: K, KITE_DATA } = loadPhysics({ seed: 1 });
const { mat3vec, mat3Tvec, mat3mul, quatToMat, matToQuat, quatNormalize } = K.mat;
const { dot, cross, norm, sub, add, mul } = K.vec;
const failures = [];
const check = (ok, msg) => { if (!ok) failures.push(msg); };
const G = 9.81;

// --- frame map: X = y_ad, Y = x_ad, Z = -z_ad, a proper rotation ---
const M = K.AD_TO_WORLD;
const MtM = mat3mul([M[0], M[3], M[6], M[1], M[4], M[7], M[2], M[5], M[8]], M);
check(MtM.every((x, i) => Math.abs(x - [1, 0, 0, 0, 1, 0, 0, 0, 1][i]) < 1e-15), "AD_TO_WORLD is not orthonormal");
const det = M[0] * (M[4] * M[8] - M[5] * M[7]) - M[1] * (M[3] * M[8] - M[5] * M[6]) + M[2] * (M[3] * M[7] - M[4] * M[6]);
check(det === 1, `AD_TO_WORLD: det ${det}, not a proper rotation`);
const eq = (a, b) => a.every((x, i) => Math.abs(x - b[i]) < 1e-15);
check(eq(mat3vec(M, [0, 1, 0]), [1, 0, 0]), "the wind (y_ad) must map to world +x (downwind)");
check(eq(mat3vec(M, [0, 0, 1]), [0, 0, -1]), "down (z_ad) must map to world -z");
check(eq(mat3vec(M, [1, 0, 0]), [0, 1, 0]), "x_ad must map to world +y");
check(eq(cross(mat3vec(M, [1, 0, 0]), mat3vec(M, [0, 1, 0])), mat3vec(M, [0, 0, 1])), "the map must keep handedness");

// --- quaternions ---
for (let k = 0; k < 20; k++) {
  const q = quatNormalize([Math.cos(k), Math.sin(2 * k), Math.cos(3 * k + 1), Math.sin(k + 2)]);
  const q2 = matToQuat(quatToMat(q)), s = Math.sign(q[0]) || 1;
  check(q.every((x, i) => Math.abs(s * x - q2[i]) < 1e-12), `quaternion round trip ${k}`);
  const R = quatToMat(q), RtR = mat3mul([R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]], R);
  check(RtR.every((x, i) => Math.abs(x - [1, 0, 0, 0, 1, 0, 0, 0, 1][i]) < 1e-12), "quatToMat not orthonormal");
}

// --- loads are frame-invariant: a state given in awes-dynamics frames, mapped
//     to the world, gives the body loads computed in awes-dynamics frames ---
{
  const C = [-0.1, 0.05, -0.9, 0.01, 0.02, -0.005];
  const cg = [-0.07, 0, -3.59];
  const co = K.makeCoeffs6dof(constantCoeffs({ C, cg, kcu: { cd_area_axial: 0.2, cd_area_broadside: 0.5 } }));
  const rb = new K.RigidKite(co);
  const ang = 0.3, Rad = [Math.cos(ang), -Math.sin(ang), 0, Math.sin(ang), Math.cos(ang), 0, 0, 0, 1];   // body -> ad
  const pAd = [10, 150, -100], vAd = [20, -3, 2], omega = [0, 0, 0];
  const wAd = [0, 9, 0];                                         // uniform wind along y_ad
  rb.setState({ p: mat3vec(M, pAd), v: mat3vec(M, vAd), R: mat3mul(M, Rad), omega });
  const env = { wind: () => mat3vec(M, wAd), rho: 1.2, g: G, up: 1.5, us: 0, collapsed: false };
  const L = rb.loads(env);
  // expected, in awes-dynamics frames (z down, gravity +z)
  const vab = mat3Tvec(Rad, sub(vAd, wAd)), va = norm(vab), qS = 0.5 * 1.2 * va * va * 20;
  const Fg = mat3Tvec(Rad, [0, 0, rb.m * G]);
  const vAx = [0, 0, vab[2]], vPerp = [vab[0], vab[1], 0];
  const Fk = mul(add(mul(vAx, 0.2 * Math.abs(vab[2])), mul(vPerp, 0.5 * norm(vPerp))), -0.6);
  const Fexp = add(add(mul(C.slice(0, 3), qS), Fg), Fk);
  const rB = mul(cg, -1);
  const Mexp = add(add([qS * 8 * C[3], qS * 2.5 * C[4], qS * 8 * C[5]], cross(rB, mul(C.slice(0, 3), qS))), cross(rB, Fk));
  const eF = norm(sub(L.Fbody, Fexp)), eM = norm(sub(L.Mcg, Mexp));
  check(eF < 1e-9 && eM < 1e-9, `frame-invariant loads: |dF| ${eF}, |dM| ${eM}`);
  check(Math.abs(L.alpha - Math.atan2(vab[2], vab[0])) < 1e-14 && Math.abs(L.va - va) < 1e-12, "alpha / v_a in body axes");
}

// --- XPBD rigid-body correction: a small push dP at the bridle point moves
//     it along n by w |dP| (generalized inverse mass) ---
{
  const co = K.makeCoeffs6dof(constantCoeffs());
  const rb = new K.RigidKite(co);
  rb.setState({ p: [0, 0, 100], v: [0, 0, 0], R: quatToMat(quatNormalize([0.9, 0.1, -0.2, 0.3])), omega: [0, 0, 0] });
  const n = [0.6, 0, 0.8], eps = 1e-6;
  const w = rb.inverseMassAt(n), x0 = rb.bridlePoint();
  rb.applyBridleCorrection(mul(n, eps));
  const moved = dot(sub(rb.bridlePoint(), x0), n) / eps;
  check(Math.abs(moved - w) < 1e-5 * w, `generalized inverse mass: moved ${moved} vs w ${w}`);
}

// --- pendulum on a rigid link (no aerodynamics, no wind) ---
function pendulum(T, substeps, iterations) {
  const co = K.makeCoeffs6dof(constantCoeffs());
  const rb = new K.RigidKite(co);
  const Lk = 60, anchor = [0, 0, 0];
  // bridle point level with the anchor, body z toward the anchor (the wing
  // outside), x up: columns x_b = (0,0,1), y_b = (0,1,0), z_b = (-1,0,0)
  const Rb = [0, 0, -1, 0, 1, 0, 1, 0, 0];
  rb.setState({ R: Rb, v: [0, 0, 0], omega: [0, 0.2, 0] });
  rb.p = sub([Lk, 0, 0], rb.bodyToWorld(rb.rB));
  const env = { wind: () => [0, 0, 0], rho: 1.225, g: G, up: 1.5, us: 0, collapsed: false };
  const energy = () => 0.5 * rb.m * dot(rb.v, rb.v) + 0.5 * dot(rb.omega, mat3vec(rb.I, rb.omega)) + rb.m * G * rb.p[2];
  const E0 = energy();
  let worstC = 0, Tsum = 0, n = 0;
  const dt = 1 / 240;
  for (let k = 0; k < T * 240; k++) {
    const t = stepLink(rb, env, dt, anchor, Lk, { substeps, iterations });
    worstC = Math.max(worstC, Math.abs(norm(rb.bridlePoint()) - Lk));
    Tsum += t; n++;
  }
  return { dE: (energy() - E0) / (rb.m * G * Lk), worstC, rb };
}
{
  const r = pendulum(10, 10, 2);
  console.log(`pendulum 10 s: energy change ${fmt(100 * r.dE, 3)} % of m g L, max |C| ${fmt(r.worstC)} m`);
  check(Math.abs(r.dE) < 0.01, `pendulum energy drift ${r.dE}`);
  check(r.worstC < 1e-6, `pendulum constraint error ${r.worstC} m`);
}
// hanging at rest: tension = m g, CoM below the bridle point
{
  const co = K.makeCoeffs6dof(constantCoeffs());
  const rb = new K.RigidKite(co);
  rb.setState({ R: [1, 0, 0, 0, -1, 0, 0, 0, -1], v: [0, 0, 0], omega: [0, 0, 0] });   // body z up: CoM (z_b = -4) below
  rb.p = sub([0, 0, -30], rb.bodyToWorld(rb.rB));
  const env = { wind: () => [0, 0, 0], rho: 1.225, g: G, up: 1.5, us: 0, collapsed: false };
  let T = 0;
  for (let k = 0; k < 240; k++) T = stepLink(rb, env, 1 / 240, [0, 0, 0], 30, { tensionOnly: true });
  check(Math.abs(T - rb.m * G) < 1e-6 * rb.m * G, `hanging tension ${T} vs m g ${rb.m * G}`);
  check(norm(rb.omega) < 1e-9 && norm(rb.v) < 1e-9, "hanging body does not stay at rest");
}

// --- KiteSim with the coefficient file: a short flight, heading up ---
if (KITE_DATA && KITE_DATA.coeffs6dof) {
  const sim = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: 8, tetherLength: 200, elevationDeg: 30, speed: 20, depower: 1.5, headingUp: true });
  sim.cmd.turbulence = 0; sim.cmd.vWinch = 0;
  let ok = true;
  for (let k = 0; k < 10 * 240 && ok; k++) {
    sim.step(1 / 240);
    const o = sim.out;
    ok = Number.isFinite(o.alphaDeg) && Number.isFinite(o.T) && !o.crashed && !o.collapsed;
  }
  const o = sim.out;
  console.log(`6dof flight 10 s: h ${fmt(o.height, 1)} m, alpha ${fmt(o.alphaDeg, 2)} deg, v_a ${fmt(o.va, 1)} m/s, T ${fmt(o.T, 0)} N, |q| ${fmt(Math.hypot(...o.q), 12)}`);
  check(ok, "6dof flight: crashed, collapsed or not finite within 10 s");
  check(o.height > 100 && Math.abs(o.betaDeg) < 1, "6dof flight heading up: should climb and stay symmetric");
  for (const k of ["t", "height", "r", "L", "elevation", "azimuth", "vTau", "vr", "va", "vw", "T", "Tground", "power", "energy", "alphaDeg", "CL", "CD", "rollDeg", "turnRate",
    "us", "up", "vWinch", "betaDeg", "sag", "va_vec", "Fbridle", "er", "heading", "q", "omega", "cycle", "collapsed", "crashed", "taut", "alphaValid", "stalled", "overload", "saturated"])
    check(k in o, `6dof out lacks '${k}'`);
} else console.log("6dof flight: SKIP (no coeffs6dof in the kite data)");

// --- tether break with the rigid body: fly 10 s (auto winch), break, 15 s more.
//     Weak link (top segment): the body flies free (no tether force, no tether
//     drag on it), node N follows its bridle point; rupture lower down: the
//     body drags the piece above the break. All: finite, the drum trips, the
//     kite ends on or above the ground without running away and does not
//     collapse (it stalls, dives and glides on the tables: qualitative). Also a
//     weak link 2 s into a crosswind start, which yaws out into sideslip at once.
//     usAfter: steering from 8 s after the break on, the ground-track turn ---
function breakFlight(seg, { tBreak = 10, cross = false, wind = 8, us = 0, usAfter = null } = {}) {
  const sim = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: wind, tetherLength: 200, elevationDeg: 30, speed: 20, depower: 1.5, headingUp: !cross });
  sim.cmd.turbulence = 0; sim.cmd.winchMode = "auto"; sim.startReelOut();
  const rb = sim.rb, N = K.N_SEG, addBridle = rb.addBridleForce.bind(rb);
  let bridleDrag = 0;
  rb.addBridleForce = (F) => { bridleDrag++; addBridle(F); };
  const r = { finite: true, maxTafter: 0, maxVaAfter: 0, maxNodeGap: 0, minNodeZ: Infinity, collapse: null, lBefore: 0, lCut: 0, track0: null, turn: 0 };
  const track = () => Math.atan2(rb.v[1], rb.v[0]);
  for (let k = 0; k < (tBreak + 15) * 240 && !sim.crashed; k++) {
    if (k === tBreak * 240) { r.lBefore = sim.L; sim.breakTether(seg); r.lCut = sim.L; bridleDrag = 0; }
    const steer = usAfter !== null && k >= (tBreak + 8) * 240;
    if (steer && r.track0 === null) r.track0 = track();
    if (steer) r.turn = Math.max(r.turn, Math.abs(Math.atan2(Math.sin(track() - r.track0), Math.cos(track() - r.track0))));
    sim.cmd.us = steer ? usAfter : us;
    sim.step(1 / 240);
    const o = sim.out;
    if (![o.height, o.alphaDeg, o.betaDeg, o.va, o.T, o.Tground, ...o.q, ...o.omega, ...sim.nodes.flat(), ...sim.v.flat()].every(Number.isFinite)) { r.finite = false; break; }
    if (sim.broken !== null) {
      r.maxTafter = Math.max(r.maxTafter, o.T); r.maxVaAfter = Math.max(r.maxVaAfter, o.va);
      r.maxNodeGap = Math.max(r.maxNodeGap, norm(sub(sim.nodes[N], rb.bridlePoint())));
      for (let i = 1; i < N; i++) r.minNodeZ = Math.min(r.minNodeZ, sim.nodes[i][2]);
      if (o.collapsed && r.collapse === null) r.collapse = `${(o.t - tBreak).toFixed(2)} s after (${o.collapseReason})`;
    }
  }
  return { ...r, sim, o: sim.out, bridleDrag };
}
if (KITE_DATA && KITE_DATA.coeffs6dof) {
  const N = K.N_SEG;
  for (const [seg, opt] of [[N - 1, {}], [10, {}], [N - 1, { tBreak: 2, cross: true, wind: 6, us: 0.05 }]]) {
    const weak = seg === N - 1, name = (weak ? "weak link" : `rupture at segment ${seg}`) + (opt.cross ? " (crosswind, 2 s)" : "");
    const { finite, maxTafter, maxVaAfter, maxNodeGap, minNodeZ, collapse, lBefore, lCut, sim, o, bridleDrag } = breakFlight(seg, opt);
    console.log(`6dof ${name}: t ${fmt(o.t, 2)} s, h ${fmt(o.height, 1)} m, max T after ${fmt(maxTafter, 0)} N, max v_a after ${fmt(maxVaAfter, 1)} m/s, tripped ${o.tripped}, drum stopped ${o.winchStopTime === null ? "never" : fmt(o.winchStopTime, 2) + " s"} after, collapse ${collapse}, crashed ${o.crashed}`);
    check(finite, `6dof ${name}: not finite`);
    check(o.broken === seg && o.sinceBreak > 0, `6dof ${name}: out.broken ${o.broken}`);
    check(o.tripped && o.winchStopTime !== null && Math.abs(o.vWinch) < 0.05, `6dof ${name}: the drum did not trip / stop`);
    check(Math.abs(lCut - lBefore * seg / N) < 1e-9 * lBefore, `6dof ${name}: the drum's piece is ${lCut} m, not ${lBefore * seg / N} m`);
    check(o.crashed ? o.height > 1 && o.landing !== null : o.height >= 1.5, `6dof ${name}: the kite ends at ${o.height} m (crashed ${o.crashed}, landing ${!!o.landing})`);
    check(maxVaAfter < 60, `6dof ${name}: the free kite ran away (v_a up to ${maxVaAfter} m/s)`);
    check(minNodeZ >= 0.02 - 1e-12, `6dof ${name}: a tether node went below the grass (${minNodeZ} m)`);
    check(maxNodeGap < 1e-9, `6dof ${name}: node N left the bridle point (${maxNodeGap} m)`);
    check(collapse === null, `6dof ${name}: the free kite collapsed (${collapse})`);
    if (weak) {
      check(maxTafter === 0, `6dof weak link: tether force on the free body (${maxTafter} N)`);
      check(bridleDrag === 0, `6dof weak link: tether drag applied to the free body (${bridleDrag} steps)`);
    } else {
      check(maxTafter > 0, "6dof rupture: the body carries no line (no tether force)");
      check(bridleDrag > 0, "6dof rupture: no drag of the carried line on the body");
    }
  }
  // the free kite steers: 7 s of u_s 0.2 from 8 s after a weak-link release turn its ground track
  const st = breakFlight(N - 1, { usAfter: 0.2 });
  console.log(`6dof free kite steering: ground track turned ${fmt(st.turn * 180 / Math.PI, 0)} deg, collapse ${st.collapse}`);
  check(st.finite && st.turn > 15 * Math.PI / 180, `6dof free kite steering: ground track turned only ${st.turn * 180 / Math.PI} deg`);
} else console.log("6dof tether break: SKIP (no coeffs6dof in the kite data)");

// --- Hard: the auto winch with manual depower. The winch switches phase and
//     reels, but never touches the depower command: the pilot's setting stays
//     through the phase switches (Easy's auto depower sets it at each switch) ---
if (KITE_DATA && KITE_DATA.coeffs6dof) {
  const fly = (autoDepower) => {
    const sim = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: 8, tetherLength: 200, elevationDeg: 30, speed: 20, depower: 1.5, headingUp: true });
    sim.cmd.turbulence = 0; sim.cmd.winchMode = "auto"; sim.cmd.autoDepower = autoDepower; sim.cmd.up = 1.7;
    sim.startReelOut();
    const ups = [sim.cmd.up];
    let finite = true, vMax = -Infinity;
    for (let k = 0; k < 20 * 240 && !sim.crashed; k++) {
      if (k === 10 * 240) { sim.setPhase("in"); ups.push(sim.cmd.up); }
      sim.step(1 / 240);
      if (![sim.out.T, sim.out.vWinch, sim.out.height].every(Number.isFinite)) { finite = false; break; }
      if (k < 10 * 240) vMax = Math.max(vMax, sim.out.vWinch);
    }
    ups.push(sim.cmd.up);
    return { sim, ups, finite, vMax };
  };
  const hard = fly(false), easy = fly(true), pc = easy.sim.cmd.pump;
  console.log(`6dof manual depower: cmd.up ${hard.ups.map((u) => fmt(u, 2)).join(" -> ")} (auto: ${easy.ups.map((u) => fmt(u, 2)).join(" -> ")}), reel-out up to ${fmt(hard.vMax, 1)} m/s, phase ${hard.sim.phase}`);
  check(hard.finite && easy.finite, "6dof manual depower: not finite");
  check(hard.ups.every((u) => u === 1.7), `6dof manual depower: the auto winch changed the depower command (${hard.ups})`);
  check(hard.vMax > 0.5, `6dof manual depower: the auto winch did not reel out (${hard.vMax} m/s)`);
  check(hard.sim.phase === "in", "6dof manual depower: the phase switch did not take");
  check(Math.abs(easy.ups[1] - pc.upIn) < 1e-12, `6dof auto depower: reel-in depower ${easy.ups[1]}, not the optimum's ${pc.upIn}`);
} else console.log("6dof manual depower: SKIP (no coeffs6dof in the kite data)");

// --- reel-in strategies: constant speed reels in at the optimum's mean reel-in
//     speed (x scaleIn); the winch law's reel-out curve is the one the drum follows ---
if (KITE_DATA && KITE_DATA.coeffs6dof) {
  const sim = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: 8, tetherLength: 250, elevationDeg: 50, speed: 15, depower: 2.6, headingUp: true });
  sim.cmd.turbulence = 0; sim.cmd.winchMode = "auto"; sim.cmd.pump.autoSwitch = false;
  sim.cmd.pump.inMode = "speed"; sim.cmd.pump.scaleIn = 1.1;
  sim.startReelOut(); sim.setPhase("in");
  for (let k = 0; k < 8 * 240 && !sim.crashed; k++) sim.step(1 / 240);
  const law = sim.winchLaw(), want = -law.speedIn;
  console.log(`6dof constant-speed reel-in: drum ${fmt(sim.vWinch, 2)} m/s, set ${fmt(want, 2)} m/s (optimum ${fmt(law.optIn ? law.optIn[0] : NaN, 2)} m/s x 1.1)`);
  check(!sim.crashed && Math.abs(sim.vWinch - want) < 0.05, `6dof constant-speed reel-in: drum at ${sim.vWinch} m/s, set ${want} m/s`);
  check(law.optIn && Math.abs(want - 1.1 * law.optIn[0]) < 1e-9, "6dof constant-speed reel-in: not the optimum's reel-in speed x scaleIn");
  const T = 5000;
  check(Math.abs(law.outTension(law.out(T)) - T) < 1e-6 || law.out(T) === KITE_DATA.winch.speed_max || law.out(T) === 0,
    "winch law: the reel-out curve and its inverse disagree");
} else console.log("6dof reel-in strategies: SKIP (no coeffs6dof in the kite data)");

// --- tether-length limits (the kite's hardware): paid out to tether.length_max
//     the tether runs off the drum and snaps there (a break at segment 0, the
//     drum trips); reeled in, the drum stops at tether.length_min (0 by default)
//     and stays finite on the way ---
if (KITE_DATA && KITE_DATA.coeffs6dof) {
  const Lmax = KITE_DATA.tether.length_max, Lmin = KITE_DATA.tether.length_min ?? 0;
  const out = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: 10, tetherLength: Lmax - 15, elevationDeg: 30, speed: 20, depower: 1.5, headingUp: true });
  // a set reel-out speed (heading up, the force curve would stop the drum at the zenith);
  // the auto winch only to trip the drum after the snap
  out.cmd.turbulence = 0; out.cmd.winchMode = "speed"; out.cmd.vWinch = 2;
  let Lpeak = 0;
  for (let k = 0; k < 40 * 240 && !out.crashed && out.broken === null; k++) { out.step(1 / 240); Lpeak = Math.max(Lpeak, out.L); }
  out.cmd.winchMode = "auto";
  for (let k = 0; k < 2 * 240 && !out.crashed; k++) out.step(1 / 240);
  console.log(`6dof max length: broken ${out.broken} (${out.out.breakCause}) at ${fmt(Lpeak, 1)} m, tripped ${out.tripped}, drum ${fmt(out.vWinch, 2)} m/s`);
  check(out.broken === 0 && out.out.breakCause === "max length", `6dof max length: no snap at the drum (broken ${out.broken}, cause ${out.out.breakCause})`);
  check(Lpeak <= Lmax + 1e-9, `6dof max length: the tether went past ${Lmax} m (${Lpeak} m)`);
  check(out.tripped && Math.abs(out.vWinch) < 0.05, "6dof max length: the drum did not trip");

  const inn = new K.KiteSim(KITE_DATA, { model: "6dof", windRef: 8, tetherLength: 60, elevationDeg: 60, speed: 10, depower: 2.6, headingUp: true });
  inn.cmd.turbulence = 0; inn.cmd.winchMode = "auto"; inn.cmd.pump.autoSwitch = false; inn.startReelOut(); inn.setPhase("in");
  let Lmin2 = Infinity, finite = true;
  for (let k = 0; k < 60 * 240 && !inn.crashed; k++) {
    inn.step(1 / 240); Lmin2 = Math.min(Lmin2, inn.L);
    if (![inn.L, inn.out.T, inn.out.height, ...inn.nodes.flat()].every(Number.isFinite)) { finite = false; break; }
  }
  console.log(`6dof min length: shortest ${fmt(Lmin2, 2)} m, crashed ${inn.crashed}, finite ${finite}`);
  check(finite, "6dof min length: not finite");
  check(Lmin2 >= Lmin - 1e-9, `6dof min length: the tether went below ${Lmin} m (${Lmin2} m)`);
} else console.log("6dof tether limits: SKIP (no coeffs6dof in the kite data)");

report(failures);
