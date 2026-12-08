// Autopilot: path following of AWETrim's optimal pumping cycle (the ghost),
// after awes-dynamics' V3 path-following controller (src/awes_dynamics/
// v3_path_following.py, gain-scheduled LQR around the path; there flown on a
// Lissajous figure-eight, here on the optimum's whole cycle: the reel-out
// figure-eights and the reel-in). Plain script, exposes globalThis.KiteAutopilot.
//
// Ported from awes-dynamics (same structure, same names):
//  * the reference: a closed path on the unit tether sphere (here the optimum's
//    positions, one point per 0.25 s, with its speed v_t, tether length l,
//    phase and depower); per point the travel frame (q, t_hat, n_hat = q x t_hat)
//    and the geodesic curvature kappa (positive turning toward n_hat);
//  * the errors: cross-track angle y_e = asin(p . n_hat) at the closest path
//    point (tracked continuously along the path) and the course error chi_e
//    between the travel tangent and the kite's tangential velocity;
//  * the frozen error dynamics per point, x = [y_e, chi_e, du],
//        y_e'   = (v_t / l) chi_e
//        chi_e' = du                   (the course-rate offset of the steering)
//        du'    = (u - du) / tau
//    and its LQR state feedback (awes-dynamics' fly_lissajous runs gamma = inf,
//    i.e. LQR), Bryson weights from its budgets; scheduled on v_t / l;
//  * the curvature feedforward chi_dot_ff = kappa v_t / l (measured v_t, l),
//    clipped at ff_max_frac of the steering range so feedback stays in reserve.
//
// Changed for AWESim (not in awes-dynamics):
//  * the plant input is the course rate about the tether direction [rad/s],
//    so the gains do not depend on the kite; the kite's own turn law maps it
//    to the steering input. For the V3 that is AWETrim's ROM turn-rate law (the
//    one the ROM model flies; in awes-dynamics the flight-identified
//    chi_dot = g_k v_a u_s), inverted with its gravity terms (awes-dynamics'
//    gravity_ff, for the 6-DOF plant). awes-dynamics' budgets in u_s units are
//    converted with its g_k v_a at the nominal speed (0.062 x 16.4 = 1.0 rad/s per unit);
//  * the reference is 3D and not periodic in the reel-out (the loops grow
//    with the tether): the closest point is searched in a short window ahead
//    of the last one, so the tracker does not jump to the other branch of a
//    figure-eight where they cross;
//  * the pumping phase follows the reference point's (reel-out / reel-in);
//    the winch and the depower are Easy's (the optimum's force-speed line,
//    overspeed depower) on the reel-out. The dynamic kite does not fly the
//    path in the optimum's time, so the cycle is closed by the tether length:
//    the reel-out ends near the optimum's reel-out length by flying one
//    figure-eight more or less (to within half a loop), and the reel-in speed
//    follows the optimum along the path: the drum holds the optimum's tension
//    at the reference point, never below its minimum reel-in force; the KCU its
//    depower. (Where the reel-in ends is not regulated: on the final descent the
//    kite pulls less than that minimum, so the drum reels in to hold it and the
//    next reel-out starts ~5-20 % short of the optimum's reel-in length.)
(function () {
  "use strict";
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => Math.sqrt(dot(a, a));
  const unit = (a) => { const n = norm(a); return n > 1e-12 ? mul(a, 1 / n) : [0, 0, 0]; };
  const perp = (a, e) => sub(a, mul(e, dot(a, e)));
  const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
  const lerp3 = (a, b, s) => [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s];

  // awes-dynamics PathFollowingConfig (and fly_lissajous CONFIG where it overrides)
  const DEFAULTS = {
    tau: 0.3,                          // [s] steering servo / inner-loop lag (tau_us)
    yMax: 1.5 * Math.PI / 180,         // [rad] cross-track budget (y_max)
    chiMax: 1.0 * Math.PI / 180,       // [rad] course-error budget (fly_lissajous chi_max_deg = 1)
    duMax: 0.5 * 1.02,                 // [rad/s] steering-offset budget (dus_max 0.5 x g_k v_a)
    uMax: 0.4 * 1.02,                  // [rad/s] feedback authority (u_max 0.4 x g_k v_a)
    ffMaxFrac: 0.8,                    // feedforward clip, fraction of the steering range
    window: [-3, 6],                   // closest-point search, grid points around the last one
    phaseDwell: 5,                     // [s] at least this long in a pumping phase (AWESim's choice)
  };

  // ---------- small dense linear algebra (row-major arrays of rows) ----------
  const matMul = (A, B) => A.map((r) => B[0].map((_, j) => r.reduce((s, x, k) => s + x * B[k][j], 0)));
  const matT = (A) => A[0].map((_, j) => A.map((r) => r[j]));
  const matAdd = (A, B, s = 1) => A.map((r, i) => r.map((x, j) => x + s * B[i][j]));
  const eye = (n) => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => +(i === j)));
  function matInv(A) {
    const n = A.length, M = A.map((r, i) => [...r, ...eye(n)[i]]);
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      const d = M[c][c];
      if (Math.abs(d) < 1e-300) throw new Error("singular matrix");
      for (let j = 0; j < 2 * n; j++) M[c][j] /= d;
      for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c]; if (f) for (let j = 0; j < 2 * n; j++) M[r][j] -= f * M[c][j]; }
    }
    return M.map((r) => r.slice(n));
  }
  function matDet(A) {
    const n = A.length, M = A.map((r) => r.slice());
    let det = 1;
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      if (p !== c) { [M[c], M[p]] = [M[p], M[c]]; det = -det; }
      const d = M[c][c];
      if (d === 0) return 0;
      det *= d;
      for (let r = c + 1; r < n; r++) { const f = M[r][c] / d; for (let j = c; j < n; j++) M[r][j] -= f * M[c][j]; }
    }
    return det;
  }

  // Continuous algebraic Riccati equation A'P + PA - P B R^-1 B' P + Q = 0 by
  // the matrix sign function of the Hamiltonian (Roberts 1971 / Byers 1987,
  // determinant scaling); P from its stable invariant subspace.
  function care(A, B, Q, R) {
    const n = A.length, G = matMul(matMul(B, matInv(R)), matT(B));
    let Z = [...A.map((r, i) => [...r, ...G[i].map((x) => -x)]), ...Q.map((r, i) => [...r.map((x) => -x), ...matT(A)[i].map((x) => -x)])];
    for (let k = 0; k < 100; k++) {
      const c = Math.pow(Math.abs(matDet(Z)), 1 / (2 * n)) || 1;
      const Zn = matAdd(Z.map((r) => r.map((x) => x / c)), matInv(Z).map((r) => r.map((x) => x * c))).map((r) => r.map((x) => 0.5 * x));
      const diff = Math.max(...Zn.flat().map((x, i) => Math.abs(x - Z.flat()[i]))), size = Math.max(...Zn.flat().map(Math.abs));
      Z = Zn;
      if (diff <= 1e-12 * size) break;
    }
    // [W12; W22 + I] P = -[W11 + I; W21], least squares
    const W11 = Z.slice(0, n).map((r) => r.slice(0, n)), W12 = Z.slice(0, n).map((r) => r.slice(n));
    const W21 = Z.slice(n).map((r) => r.slice(0, n)), W22 = Z.slice(n).map((r) => r.slice(n));
    const M = [...W12, ...matAdd(W22, eye(n))], N = [...matAdd(W11, eye(n)), ...W21].map((r) => r.map((x) => -x));
    const P = matMul(matInv(matMul(matT(M), M)), matMul(matT(M), N));
    return matAdd(P, matT(P)).map((r) => r.map((x) => 0.5 * x));
  }

  // awes-dynamics error_dynamics with the course rate as the input (b_chi = 1)
  function errorDynamics(a1, tau) {
    return { A: [[0, a1, 0], [0, 0, 1], [0, 0, -1 / tau]], B: [[0], [0], [1 / tau]] };
  }
  // LQR gain K (1 x 3) of the path-error dynamics at v_t / l = a1
  function lqrGain(a1, cfg) {
    const { A, B } = errorDynamics(a1, cfg.tau);
    const Q = [[1 / cfg.yMax ** 2, 0, 0], [0, 1 / cfg.chiMax ** 2, 0], [0, 0, 1 / cfg.duMax ** 2]], R = [[1 / cfg.uMax ** 2]];
    const P = care(A, B, Q, R);
    return matMul(matMul(matInv(R), matT(B)), P)[0];
  }

  // ---------- the reference: a closed 3D path (the optimum's cycle) ----------
  // g: { dt, xyz: [x0, y0, z0, x1, ...], out: [bool], depower: [...] } in the
  // simulator's frame. Per point: q, t_hat, n_hat, kappa (unit sphere), v_t, l.
  class PathReference {
    constructor(g) {
      const n = this.n = g.xyz.length / 3, dt = this.dt = g.dt;
      const X = [...Array(n)].map((_, i) => g.xyz.slice(3 * i, 3 * i + 3));
      this.X = X; this.out = g.out.map(Boolean); this.depower = g.depower || null; this.tension = g.tension || null;
      this.l = X.map(norm);
      this.q = X.map(unit);
      const w = (i) => ((i % n) + n) % n;
      this.vt = []; this.t = [];
      for (let i = 0; i < n; i++) {
        const v = mul(sub(X[w(i + 1)], X[w(i - 1)]), 0.5 / dt);
        const vt = perp(v, this.q[i]);
        this.vt.push(norm(vt)); this.t.push(unit(vt));
      }
      this.nn = this.q.map((q, i) => cross(q, this.t[i]));
      // geodesic curvature: (d t_hat / ds) . n_hat, s the arc length on the unit sphere
      this.kappa = [];
      for (let i = 0; i < n; i++) {
        const ds = 0.5 * norm(sub(this.q[w(i + 1)], this.q[w(i - 1)]));
        const dT = mul(sub(this.t[w(i + 1)], this.t[w(i - 1)]), 0.5);
        this.kappa.push(ds > 1e-9 ? dot(dT, this.nn[i]) / ds : 0);
      }
      this.wrap = w;
      // Repeating the figure-eight (the reel-out continues until the tether
      // reaches the reel-out length): the loop period from the azimuth's
      // crossings of its reel-out mean; per reel-out point the same place one
      // loop earlier (the nearest point 0.7-1.4 periods back flying the same
      // way).
      this.outEnd = -1;
      for (let i = 0; i < n; i++) if (this.out[i] && !this.out[w(i + 1)]) this.outEnd = i;
      const az = X.map((x) => Math.atan2(x[1], x[0])), outIdx = [...Array(n).keys()].filter((i) => this.out[i]);
      const azMean = outIdx.reduce((s, i) => s + az[i], 0) / outIdx.length;
      let crossings = 0;
      for (let k = 1; k < outIdx.length; k++) if (outIdx[k] === outIdx[k - 1] + 1 && Math.sign(az[outIdx[k]] - azMean) !== Math.sign(az[outIdx[k - 1]] - azMean)) crossings++;
      this.loopPeriod = crossings >= 2 ? 2 * outIdx.length * dt / crossings : null;
      this.loopBack = new Array(n).fill(null);
      this.loopTrigger = null;
      if (this.loopPeriod) {
        const g0 = Math.round(0.7 * this.loopPeriod / dt), g1 = Math.round(1.4 * this.loopPeriod / dt);
        for (let i = 0; i < n; i++) {
          if (!this.out[i]) continue;
          let best = null, bd = -2;
          for (let j = i - g0; j >= Math.max(i - g1, 0); j--) {
            if (!this.out[j] || dot(this.t[j], this.t[i]) < Math.cos(35 * Math.PI / 180)) continue;
            const d = dot(this.q[j], this.q[i]);
            if (d > bd) { bd = d; best = j; }
          }
          this.loopBack[i] = best;
        }
        // the trigger: in the reel-out's last loop, the point whose loop-back
        // matches best (position and direction; the pattern drifts up from loop
        // to loop at high wind, so the match is not exact)
        let bestErr = Infinity;
        for (let i = Math.max(this.outEnd - Math.round(this.loopPeriod / dt), 0); i <= this.outEnd; i++) {
          const j = this.loopBack[i];
          if (j === null) continue;
          const err = Math.acos(clamp(dot(this.q[j], this.q[i]), -1, 1)) + 0.2 * Math.acos(clamp(dot(this.t[j], this.t[i]), -1, 1));
          if (err < bestErr) { bestErr = err; this.loopTrigger = i; }
        }
        this.loopTriggerErr = bestErr;
      }
    }
    // the last reel-out point at or before index s
    lastOut(s) {
      let i = Math.floor(s);
      for (let k = 0; k < this.n && !this.out[this.wrap(i)]; k++) i--;
      return this.wrap(i);
    }
    // the frame at fractional index s
    at(s) {
      const n = this.n, i = Math.floor(s), f = s - i, a = this.wrap(i), b = this.wrap(i + 1);
      const q = unit(lerp3(this.q[a], this.q[b], f));
      const t = unit(perp(lerp3(this.t[a], this.t[b], f), q));
      const L = (arr) => arr[a] + (arr[b] - arr[a]) * f;
      return { s: ((s % n) + n) % n, q, t, nn: cross(q, t), kappa: L(this.kappa), vt: L(this.vt), l: L(this.l),
               out: f < 0.5 ? this.out[a] : this.out[b], depower: this.depower ? L(this.depower) : null,
               tension: this.tension ? L(this.tension) : null,
               pos: lerp3(this.X[a], this.X[b], f) };
    }
    // the closest point on the unit sphere among the points s0 + window, the
    // fraction from the projection on the neighbouring segment
    closest(pHat, s0, window) {
      const i0 = Math.round(s0);
      let best = i0, bd = -2;
      for (let k = window[0]; k <= window[1]; k++) { const d = dot(this.q[this.wrap(i0 + k)], pHat); if (d > bd) { bd = d; best = i0 + k; } }
      // refine on the segment toward the nearer neighbour
      const qa = this.q[this.wrap(best)];
      for (const nb of [best + 1, best - 1]) {
        const qb = this.q[this.wrap(nb)], e = sub(qb, qa), ee = dot(e, e);
        const f = ee > 1e-16 ? dot(sub(pHat, qa), e) / ee : 0;
        if (f > 0) return nb > best ? best + Math.min(f, 1) : best - Math.min(f, 1);
      }
      return best;
    }
  }

  // ---------- the path follower: course-rate command about the tether direction ----------
  class PathFollower {
    constructor(ref, cfg = {}) {
      this.ref = ref;
      this.cfg = { ...DEFAULTS, ...cfg };
      // the gain schedule over a1 = v_t / l (log grid), precomputed
      this.a1 = []; this.K = [];
      for (let k = 0; k <= 48; k++) { const a1 = 0.005 * Math.pow(100, k / 48); this.a1.push(a1); this.K.push(lqrGain(a1, this.cfg)); }
      this.s = null;
    }
    gain(a1) {
      const x = Math.log(clamp(a1, this.a1[0], this.a1[this.a1.length - 1]) / this.a1[0]) / Math.log(100) * 48;
      const i = Math.min(Math.floor(x), 47), f = x - i;
      return [0, 1, 2].map((j) => this.K[i][j] * (1 - f) + this.K[i + 1][j] * f);
    }
    // start the tracking at the closest point of the whole path
    locate(p) {
      const pHat = unit(p), r = norm(p);
      let best = 0, bd = Infinity;
      for (let i = 0; i < this.ref.n; i++) {
        const d = norm(sub(mul(this.ref.q[i], r), p)) + Math.abs(this.ref.l[i] - r);   // the position and the tether length
        if (d < bd) { bd = d; best = i; }
      }
      this.s = this.ref.closest(pHat, best, [-1, 1]);
    }
    // path errors at kite position p, velocity v (the simulator's frame)
    errors(p, v) {
      if (this.s === null) this.locate(p);
      const pHat = unit(p), l = Math.max(norm(p), 1);
      this.s = this.ref.closest(pHat, this.s, this.cfg.window);
      const r = this.ref.at(this.s);
      const yE = Math.asin(clamp(dot(pHat, r.nn), -1, 1));
      const vTan = perp(v, pHat), vt = norm(vTan), tProj = unit(perp(r.t, pHat));
      const chiE = vt > 1e-6 ? Math.atan2(dot(cross(tProj, vTan), pHat), dot(tProj, vTan)) : 0;
      return { ref: r, yE, chiE, vt, l, pHat, chiFF: r.kappa * vt / l };
    }
    // the course-rate command [rad/s, about +p_hat]: chi_ff - K [y_e, chi_e, du],
    // du the steering's present course-rate offset from the feedforward
    command(e, du) {
      const K = this.gain(e.ref.vt / Math.max(e.ref.l, 1));
      const fb = -(K[0] * e.yE + K[1] * e.chiE + K[2] * du);
      return { fb, K };
    }
  }

  // ---------- V3: the course rate through AWETrim's ROM turn-rate law ----------
  // ROM law (physics.js): w (v_a + b m v_tau) + b F_g,n + c5 F_g,h + c6 F_g,t = a v_a^2 u_s
  // (densities scaled), heading turning at -w about the wing's up axis. The
  // course rate about +p_hat is chi_dot = -w, so
  //   u_s = (G - chi_dot D) / (a v_a^2),  D = v_a + b m v_tau,
  //   G = b F_g . e_n + ds (c5 F_g . h + c6 F_g . e_t).
  function v3TurnLaw(sim, p, v) {
    const rom = sim.rom, z = p[2], va = norm(sub(sim.wind(z), v));
    const rho = 1.225 * Math.exp(-Math.max(z, 0) / 8550);
    const et = unit(p), h = unit(perp(v, et)), en = cross(et, h);
    const Fg = [0, 0, -sim.m * 9.81];
    const a = rom.turnGain(sim.up, 0), b = rom.turnInertia(sim.up, rho), ds = rom.densityRef / rho;
    const D = Math.max(va + b * sim.m * Math.max(dot(v, h), 0), 1);
    const G = b * dot(Fg, en) + ds * (rom.c5 * dot(Fg, h) + rom.c6 * dot(Fg, et));
    const k = a * va * va;
    return {
      va,
      chiDot: (us) => -(k * us - G) / D,           // course rate of a steering input
      steer: (chiDot) => (G - chiDot * D) / k,     // the steering for a course rate
      gain: -k / D,                                 // d chi_dot / d u_s
    };
  }

  // The V3 autopilot: steering from the path follower, the pumping phase from
  // the reference point. Call before each sim.step(dt).
  class V3Autopilot {
    constructor(sim, ghost, cfg = {}) {
      this.sim = sim;
      this.ref = new PathReference(ghost);
      this.pf = new PathFollower(this.ref, cfg);
      this.log = null;
    }
    reset() { this.pf.s = null; }
    update() {
      const sim = this.sim, c = sim.data.controls, p = sim.pos, v = sim.v[sim.v.length - 1];
      if (sim.crashed || sim.collapsed) return null;
      const e = this.pf.errors(p, v);
      const law = v3TurnLaw(sim, p, v);
      const usMax = Math.min(-c.steering_range[0], c.steering_range[1]);
      const ffLim = this.pf.cfg.ffMaxFrac * usMax;
      const usFF = clamp(law.steer(e.chiFF), -ffLim, ffLim);
      const du = law.gain * (sim.us - usFF);                 // the steering's course-rate offset
      const { fb, K } = this.pf.command(e, du);
      const usCmd = clamp(usFF + fb / law.gain, c.steering_range[0], c.steering_range[1]);
      sim.cmd.us = usCmd;
      if (!sim.launching && sim.broken === null) {
        // the pumping phase follows the reference point's; the switch lengths
        // are the optimum's (the auto winch's lengthIn / lengthOut)
        const lOut = sim.switchLengths()[1], r = this.ref;
        const trig = r.loopTrigger, back = trig !== null ? r.loopBack[trig] : null, sPrev = this.sPrev ?? e.ref.s;
        this.sPrev = e.ref.s;
        const crossed = (k) => k !== null && sPrev < k && e.ref.s >= k && e.ref.s - sPrev < r.n / 2;
        // the reel-out's length, to within half a figure-eight: where the
        // optimum's last loop ends (trig) the tether would end the reel-out more
        // than half a loop's reel-out short of the optimum's reel-out length: one
        // more loop (from the same place one loop back); one loop earlier (back)
        // it would end more than half a loop's reel-out long: skip that loop
        const vW = Math.max(sim.vWinch, 0.1), half = 0.5 * vW * (r.loopPeriod || 0);
        if (sim.phase === "out" && crossed(trig) && lOut - (sim.L + vW * (r.outEnd - trig) * r.dt) > half) {
          this.pf.s = back + (e.ref.s - trig);
          this.sPrev = this.pf.s;
          this.loopsAdded = (this.loopsAdded || 0) + 1;
        } else if (sim.phase === "out" && crossed(back) && sim.L + vW * (r.outEnd - back) * r.dt - lOut > half) {
          this.pf.s = trig + (e.ref.s - back);
          this.sPrev = this.pf.s;
          this.loopsSkipped = (this.loopsSkipped || 0) + 1;
        } else {
          // (a minimum time in each phase: the tracked point jitters about the
          // switch points)
          const want = e.ref.out ? "out" : "in";
          if (sim.phase !== want && sim.t - (this.tPhase ?? -Infinity) > this.pf.cfg.phaseDwell) { sim.setPhase(want); this.tPhase = sim.t; }
        }
        // the reel-in follows the optimum along the path: the drum holds the
        // optimum's tension at the reference point (force control, never below
        // the optimum's minimum reel-in force; the reel speed follows from how
        // the kite flies, as the optimum's free reeling), and the KCU its depower.
        // The reel-out: Easy's force-speed line and depower (overspeed protection).
        const pc = sim.cmd.pump;
        pc.inMode = "force";
        if (sim.phase === "in") {
          pc.forceReelIn = Math.max(e.ref.tension ?? 0, pc.forceMin);
          sim.cmd.autoDepower = false;
          if (e.ref.depower !== null) sim.cmd.up = e.ref.depower;
        } else {
          delete pc.forceReelIn;
          sim.cmd.autoDepower = true;
        }
      }
      this.last = { t: sim.t, s: e.ref.s, yE: e.yE, chiE: e.chiE, chiFF: e.chiFF, usFF, usCmd, us: sim.us, K, out: e.ref.out,
                    refPos: e.ref.pos, refL: e.ref.l };
      return this.last;
    }
  }

  globalThis.KiteAutopilot = { care, lqrGain, errorDynamics, PathReference, PathFollower, v3TurnLaw, V3Autopilot, DEFAULTS };
})();
