// Kite flight physics: point-mass kite on a dynamic lumped-mass tether, AWETrim
// ROM forces and turn-rate law. Plain script (no modules) so it runs in the
// browser from file:// and headless in any JS engine. Exposes
// globalThis.KitePhysics.
//
// Frames: world x downwind, y to the pilot's left, z up; ground station at the
// origin.
//
// Tether: N segments between N+1 nodes; node 0 at the drum (fixed), node N is
// the kite. Each inner node carries one segment's mass, its weight and half the
// cross-flow drag (C_d = 1.1, local wind) of the segments on either side. The
// segments are stiff ropes (EA from E = 132 GPa, AWETrim's value) that only
// pull, solved with XPBD on substeps so the stiff line stays stable. The winch
// pays line out or in by changing the segments' rest length.
//
// Kite: e_t is the wing's up axis, along the bridle: it swings (pendulum-like)
// toward the opposite of what hangs on the bridle point, the tether force plus
// the KCU's weight and drag. Taut that is the tether direction; with a slack
// tether the KCU hangs below and the kite glides. The heading h (where the wing points, e_n = e_t x h) is a state of its
// own, turned only by the turn-rate law. The lift's roll keeps the tangential
// airflow lined up with h; when the lift cannot (low tension at the window
// edge, falling back), sideslip builds up. Past a sideslip limit, too little
// airspeed or a front collapse, the kite COLLAPSES: no lift, tumbling drag, no steering. It falls; no recovery.
// (6-DOF: only a front collapse or no airspeed collapses the tethered kite; it falls
// KCU first, drag at the canopy, and re-inflates once the flow comes from the front
// again. The free kite after a break does not collapse: it stalls, dives and glides
// on the tables and the flat-plate / drag blends past them.)
//
// Per step:
//  * apparent wind v_a = v_w(z) - v_kite; ROM C_L, C_D at (alpha, u_p, u_s);
//  * alpha from the bridle pitch (paper Eq. 1, alpha = alpha_b - theta_b(u_p)),
//    alpha_b from the bridle resultant (lift + drag + wing weight), relaxed
//    with a short pitch time constant;
//  * turn rate w from the ROM turn-rate law; the lift's roll about v_a is
//    whatever gives the lateral force that turn needs, capped by the lift;
//  * kite and tether nodes integrated together, tether constraints by XPBD.
//
// Model "6dof" (KiteSim opts.model, default "rom"): the kite is one rigid body
// (wing + bridle + KCU, RigidKite) with AWETrim's 6-DOF coefficient tables
// (KITE_DATA.coeffs6dof), quaternion attitude, no added mass. Loads (tables,
// KCU drag, gravity) once per step; the body is integrated on the tether's
// substeps and the top tether segment pulls on its bridle point through an
// XPBD rigid-body constraint (Mueller et al. 2020, generalized inverse mass).
(function () {
  "use strict";
  const G = 9.81;
  const TAU_SIDESLIP = 0.25;              // [s] the roll removes sideslip this fast (when lift allows)
  const SIDESLIP_LIMIT = 60 * Math.PI / 180;
  const SLACK_TENSION = 30;               // [N] below this the tether counts as slack
  const VA_MIN = 3.0;                     // [m/s] below this airspeed ...
  const VA_MIN_TIME = 1.0;                // [s] ... for this long, the kite collapses
  const CD_COLLAPSED = 0.8;               // tumbling, on the reference area
  const N_SEG = 20;                       // tether segments
  const SUBSTEPS = 10;                    // tether substeps per step
  const ITERATIONS = 2;                   // constraint sweeps per substep
  const E_TETHER = 132e9;                 // [Pa] AWETrim's default
  const CD_TETHER = 1.1;                  // cross-flow drag coefficient
  const MU_GROUND = 0.5;                  // friction of the line on the grass (a guess)
  // Ground station, automatic winch (generic controllers, no drivetrain model).
  // Reel-out: three force regions. Below the minimum force F_min the drum reels
  // in to hold it (PI); above it, it follows the force-speed curve (the kite
  // pulls harder, the drum pays out faster); at the rating it holds the rating
  // and reels out as fast as that takes (PI, to the drive's top speed).
  // Reel-in: constant force (a PI holds F_min x scaleIn) or constant speed.
  // Both stay within the winch's speed and acceleration envelope.
  const WINCH_FORCE_GAIN = 1000;          // [N/(m/s)] PI: 1 m/s per kN of error
  const WINCH_INTEGRAL_TIME = 1.5;        // [s] PI integral action
  const WINCH_TENSION_FILTER = 0.1;       // [s] low-pass on the measured ground tension
  // The automatic winch flies AWETrim's optimal cycles (kite data "optimum":
  // one optimal cycle per wind, free reeling speed). From each wind's optimum,
  // per phase: the mean reel speed, tension and depower. Across the winds
  // these give the force-speed curves (tension -> reel speed) of reel-out and
  // reel-in; the depower and the phase lengths follow the set wind.
  // Reel-out winds whose optimum rides the tether rating stay off the curve:
  // there the winch holds the rating (integral control), as the optimum does.
  const CAP_FRACTION = 0.97;              // a wind's mean reel-out tension above this x rating: at the cap
  // The drum: a speed-controlled drive, torque-limited at the tether rating,
  // with the drum + drive inertia at the tether (kite data winch.inertia_mass,
  // the GS1 drivetrain). Within the limit it tracks the command (acceleration
  // limited); at the limit the tension accelerates the drum: m dv/dt = T - F_max,
  // so above the rating it pays out past the nominal top reel-out speed (a
  // conservative limit with a drive margin for gusts, system.yaml) up to this:
  const V_DRIVE_MAX = 8;                  // [m/s] the drive's top speed (its reel-in capability)
  // Auto depower (Easy): in overspeed the KCU depowers (a PI controller on the drum speed,
  // not physics; the optimum keeps within the envelope by its path and depower).
  const OVERSPEED_DEPOWER_P = 0.3;        // [m of power tape per m/s above the top reel-out speed]
  const OVERSPEED_DEPOWER_I = 0.4;        // [m per (m/s) s] integral action
  const OVERSPEED_DEPOWER_LEAK = 4;       // [s] the integral relaxes once well below the limit
  const OVERLOAD_AS_SPEED = 1000;         // [N per m/s] tension above the rating counts as this much overspeed
  // Without an optimum table: a guessed T ~ v^2 curve and fixed setpoints.
  // F_min (forceMin) is the optimum's lowest reel-in tension at the wind (its
  // reel-in near the zenith; forceIn, its mean, includes the transition after
  // the reel-out). Reel-in strategy (inMode): "force" holds F_min, "speed" reels
  // in at speedIn (the optimum's mean reel-in speed); scaleIn scales either,
  // scaleOut the reel-out curve's tension.
  const PUMP_DEFAULTS = { curveK: 6000 / 3.5 ** 2, forceIn: 2500, forceMin: 900, speedIn: 4, inMode: "force", upOut: 1.95, upIn: 2.6,
    autoSwitch: true, lengthOut: 350, lengthIn: 200, scaleOut: 1, scaleIn: 1 };

  function buildOptimumLaws(data) {
    const o = data.optimum;
    if (!o || !o.wind || o.wind.length < 1) return null;
    // Per wind (clamped to the table's range). Reel-out: T = k v^2 through the
    // optimum's mean (T, v); reel-in: hold the optimum's mean tension. Both
    // close the loop on the tension with negative feedback (a (T, v) curve
    // across winds used as a reel-in law runs away: faster reel-in, more tension).
    const at = (key, wind) => o.wind.length === 1 ? o[key][0] : interpClamped(o.wind, o[key], wind);
    return {
      at,
      // reel-out: v = a T + b, the straight line through the optimal reel-out
      // at the wind (near the rating it is steep: force control at the rating)
      fit: o.reel_out_fit_a ? (wind) => [at("reel_out_fit_a", wind), at("reel_out_fit_b", wind)] : null,
      curveK: (wind) => at("reel_out_tension", wind) / Math.max(at("reel_out_speed", wind), 0.3) ** 2,
      forceIn: (wind) => at("reel_in_tension", wind),
      power: (wind) => (wind < o.wind[0] - 1e-9 || wind > o.wind[o.wind.length - 1] + 1e-9) ? null : interp(o.wind, o.power, wind),
    };
  }
  // A pumping cycle: from one start of reel-out to the next, through a reel-in.
  // It scores only with a real stroke that the reel-in paid back.
  const CYCLE_MIN_STROKE = 50;            // [m] reeled out within the cycle
  const CYCLE_RETURN_TOL = 10;            // [m] tether back within this of the cycle's start
  const CYCLE_PHASE_SPEED = 0.2;          // [m/s] manual winch: |v| that marks reel-out / reel-in
  const BRIDLE_LENGTH = 10.35;            // [m] KCU to the wing's CG (system.yaml), the axis pendulum's length
  const ALPHA_PAST_STALL = 8 * Math.PI / 180;   // alpha cap past the ROM's stall angle
  const START_HOLD_TIME = 1.5;            // [s] in-flight start: reel speed held while the tether settles
  // The tether-length limits are the kite's hardware (kite data tether.length_min,
  // default 0, and tether.length_max, the length on the drum). Reeled in to the
  // minimum, the drum stops; paid out to the maximum, the tether runs off the drum
  // and snaps there (a break at the ground station).
  const LAUNCH_TETHER = 100;              // [m] tether out at launch
const LAUNCH_TOW_TENSION = 500;         // [N] 6dof launch: the drum reels in to hold the lines at least this loaded
const LAUNCH_TOW_GAIN = 0.05;           // [m/s per N] ... reel-in speed per newton short of it (on top of LAUNCH_PULL_SPEED)
const LAUNCH_TE_CLEARANCE = 0.0;        // [m] 6dof launch: the canopy's trailing edge on the grass
  const LAUNCH_HEIGHT = 2;                // [m] KCU height at launch
  const LAUNCH_PULL_SPEED = -2;           // [m/s] the winch pulls the kite off the ground ...
  const LAUNCH_PULL_TIME = 1.5;           // [s] ... for this long
  const LAUNCH_SPEED_FACTOR = 0.6;        // minimum speed near the ground: x local wind, + 1 m/s
  const LAUNCH_CLEAR = 12;                // [m] the launch ends above this height ...
  const LAUNCH_MAX_TIME = 10;             // [s] ... or after this long
  const COLLAPSE_CLAMP_TIME = 0.25;       // [s] 6dof: below the alpha grid / lift lost this long: front collapse
  const SIDESLIP_BLEND = 10 * Math.PI / 180;         // [rad] 6dof: past the beta grid, tables -> tumbling drag over this
const DEEP_STALL_BLEND = 10 * Math.PI / 180;       // [rad] 6dof: past the top of the alpha grid, tables -> flat plate over this
// 6dof front collapse: the canopy's normal load reversed -- its aerodynamic force pushing it
// onto the bridle (body C_Z above this, FRD: C_Z < 0 pulls on the bridle) for COLLAPSE_CLAMP_TIME;
// the tubes and bridle ride out a brief, slight reversal (a modelling margin, tune here)
const FRONT_COLLAPSE_CZ = 0.05;
// 6dof re-inflation after a collapse: the flow from the front again, the wing's own alpha
// in this range [rad], with airspeed (tethered: some tension) for REINFLATE_TIME
const REINFLATE_ALPHA = [-2 * Math.PI / 180, 12 * Math.PI / 180];
const REINFLATE_TIME = 1.0;            // [s]
  // Tether break (training): one segment's constraint is removed. The kite
  // flies on with the piece above the break (none for the weak link at the
  // KCU), the drum keeps the piece below. The free kite is the slack-tether
  // glide of the same model: the ROM outside its identification (tension
  // below min_tether_force_n, the turn law from tethered flight), so its
  // flight after the break is qualitative. 6dof: the rigid body flies on
  // under its aerodynamics, gravity and KCU drag; it leaves the coefficient
  // grids (clamped, then collapsed), qualitative too.
  const BREAK_DETECT_TIME = 0.5;          // [s] auto winch: the ground station detects the lost line and trips the drum

  // ---------- small vector helpers ----------
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = (a) => Math.sqrt(dot(a, a));
  const unit = (a) => { const n = norm(a); return n > 1e-12 ? mul(a, 1 / n) : [0, 0, 0]; };
  const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
  const approach = (x, target, maxStep) => x + clamp(target - x, -maxStep, maxStep);
  const perp = (a, e) => sub(a, mul(e, dot(a, e)));

  // ---------- ROM ----------
  function makeRom(data) {
    const p = data.rom.params;
    function poly(terms, vars) {
      let s = 0;
      for (const t of terms) {
        let v = 1;
        for (const k in t.vars) v *= Math.pow(vars[k], t.vars[k]);
        s += t.coef * (t.abs ? Math.abs(v) : v);
      }
      return s;
    }
    function gain(k0, kDep, kSq, up, us) {
      let g = k0;
      (kDep || []).forEach((c, i) => { g += c * Math.pow(up, i + 1); });
      (kSq || []).forEach((c, i) => { g += c * Math.pow(up, i) * us * us; });
      return g;
    }
    return {
      coefficients(alpha, up, us) {
        const stall = 0.5 * (1 + Math.tanh((alpha - p.angle_of_attack_stall) / p.width_stall));
        const vars = { alpha, u_p: up, u_s: us, stall, alpha_squared: alpha * alpha };
        return [(p.CL0 || 0) + poly(data.rom.CL, vars), (p.CD0 || 0) + poly(data.rom.CD, vars)];
      },
      thetaB: (up) => p.angle_pitch_tether_0 + p.slope_angle_pitch_tether_depower * up,
      turnGain: (up, us) => gain(p.gain_turn_steering, p.gain_turn_steering_depower, p.gain_turn_steering_squared, up, us),
      turnInertia(up, rho) {
        let b = p.turn_inertia_coefficient;
        (p.turn_inertia_coefficient_depower || []).forEach((c, i) => { b += c * Math.pow(up, i + 1); });
        return b * (p.turn_density_reference || rho) / rho;
      },
      c5: p.turn_gravity_course_coefficient || 0,
      c6: p.turn_gravity_radial_coefficient || 0,
      densityRef: p.turn_density_reference || 1.225,
    };
  }

  // ---------- environment ----------
  // Wind profile: AWETrim's cycle profile (profile_laws.explog_law,
  // 2 log - power law), so the game's wind is the optimum table's wind.
  // Replaced from the kite data's "wind" block when the simulator is built.
  let WIND = { model: "log", height_ref: 10, z0: 0.1, alpha: 0 };
  function windSpeed(vRef, z) {
    const zz = Math.max(z, 5 * WIND.z0, 0.5);
    const log = Math.log(zz / WIND.z0) / Math.log(WIND.height_ref / WIND.z0);
    return WIND.model === "explog" ? vRef * (2 * log - Math.pow(zz / WIND.height_ref, WIND.alpha)) : vRef * log;
  }
  // isothermal atmosphere, AWETrim's scale height (profile_laws.air_density)
  function airDensity(z) { return 1.225 * Math.exp(-Math.max(z, 0) / 8550); }
  // piecewise-linear interpolation, linear extrapolation past the ends
  function interp(xs, ys, x) {
    const n = xs.length;
    if (n === 1) return ys[0];
    let i = 0; while (i < n - 2 && x > xs[i + 1]) i++;
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]);
  }
  // held at the end values outside the table
  function interpClamped(xs, ys, x) { return interp(xs, ys, Math.min(Math.max(x, xs[0]), xs[xs.length - 1])); }

  // ---------- rigid-body 6-DOF kite: coefficient tables ----------
  // AWETrim's coefficient file (kite_6dof_coeffs.json, "awe-kite-6dof-coeffs"
  // v1, AWETrim docs/identification/kite_6dof_coefficients.md), exported into
  // KITE_DATA.coeffs6dof. Body axes FRD (x forward, y starboard, z down), origin
  // at the bridle point (the KCU). Built from aerostructural simulations only.
  //   C = static(alpha, beta, u_p, u_s, v_a) + sum_k rates_k(alpha, u_p, u_s, v_a) k_hat,
  //   p_hat = b p / 2v_a,  q_hat = c q / 2v_a,  r_hat = b r / 2v_a,
  //   F = q S [CX, CY, CZ],  M_bridle = q S [b Cl, c Cm, b Cn],  q = rho v_a^2 / 2,
  // with alpha = atan2(w, u), beta = asin(v / |v_a|) of the air-relative
  // velocity of the angle reference point (the CoM) and the rates about it.
  // u_p: power-tape length [m]; u_s: steering-tape half-difference / 1.4 m,
  // u_s > 0 turns right. Multilinear interpolation only, clamped to the grids
  // and flagged; written index by index like the reference evaluator
  // (coeffs_6dof.evaluate / multilinear / _bracket) so both reproduce the
  // file's check_points to 1e-9.
  const COEFF_NAMES = ["CX", "CY", "CZ", "Cl", "Cm", "Cn"];
  const STATIC_AXES = ["alpha", "beta", "u_p", "u_s", "v_a"];
  const RATE_AXES = ["alpha", "u_p", "u_s", "v_a"];
  const RATE_NAMES = ["p", "q", "r"];

  function makeTable(t, axisNames) {
    const order = t.order || axisNames;
    if (order.join() !== axisNames.join()) throw new Error(`table axes ${order} != expected ${axisNames}`);
    const axes = order.map((k) => Float64Array.from(t.axes[k]));
    axes.forEach((a, d) => {
      if (a.length < 1) throw new Error(`axis '${order[d]}' is empty`);
      for (let i = 1; i < a.length; i++) if (!(a[i] > a[i - 1])) throw new Error(`axis '${order[d]}' must be strictly ascending`);
    });
    const shape = axes.map((a) => a.length), k = shape.length;
    const strides = new Array(k);
    let size = 1;
    for (let d = k - 1; d >= 0; d--) { strides[d] = size; size *= shape[d]; }   // row-major (C order)
    const values = {};
    for (const name in t.values) {
      if (t.values[name].length !== size) throw new Error(`table '${name}': ${t.values[name].length} values, grid has ${size}`);
      values[name] = Float64Array.from(t.values[name]);
    }
    return { axes, shape, strides, values, bi: new Int32Array(k), bt: new Float64Array(k) };
  }

  // Lower index i and weight t in [0, 1] of x on a strictly ascending axis
  // (x ~ axis[i] + t (axis[i+1] - axis[i])), clamped outside it; returns
  // whether it clamped. Binary search (coeffs_6dof._bracket).
  function bracketAxis(axis, x, tab, d) {
    const n = axis.length;
    if (n === 1) { tab.bi[d] = 0; tab.bt[d] = 0; return x !== axis[0]; }
    if (x <= axis[0]) { tab.bi[d] = 0; tab.bt[d] = 0; return x < axis[0]; }
    if (x >= axis[n - 1]) { tab.bi[d] = n - 2; tab.bt[d] = 1; return x > axis[n - 1]; }
    let lo = 0, hi = n - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (axis[mid] <= x) lo = mid; else hi = mid;
    }
    tab.bi[d] = lo; tab.bt[d] = (x - axis[lo]) / (axis[lo + 1] - axis[lo]);
    return false;
  }

  // Interpolate the columns `cols` (value arrays of one table) at `point` (one
  // value per axis, in axis order) into out; returns a bit mask of the axes
  // that clamped (bit d: axis d), 0 = inside the grid (coeffs_6dof.multilinear).
  function multilinear(tab, point, cols, out) {
    const { axes, shape, strides, bi, bt } = tab, k = shape.length;
    let mask = 0;
    for (let d = 0; d < k; d++) if (bracketAxis(axes[d], point[d], tab, d)) mask |= 1 << d;
    for (let j = 0; j < cols.length; j++) out[j] = 0;
    for (let corner = 0; corner < (1 << k); corner++) {
      let w = 1, flat = 0;
      for (let d = 0; d < k; d++) {
        const upper = (corner >> d) & 1;
        if (shape[d] === 1) {
          if (upper) { w = 0; break; }
          continue;                                   // index 0
        }
        w *= upper ? bt[d] : 1 - bt[d];
        flat += (bi[d] + upper) * strides[d];
      }
      if (w === 0) continue;
      for (let j = 0; j < cols.length; j++) out[j] += w * cols[j][flat];
    }
    return mask;
  }

  function makeCoeffs6dof(d) {
    if (d.format !== "awe-kite-6dof-coeffs") throw new Error(`not an awe-kite-6dof-coeffs file (format ${d.format})`);
    if (+d.version !== 1) throw new Error(`unsupported coefficient file version ${d.version}`);
    if ((d.reference.frame || "FRD") !== "FRD") throw new Error("only FRD body axes are supported");
    const st = makeTable(d.tables.static, STATIC_AXES);
    const rt = makeTable(d.tables.rates, RATE_AXES);
    const missing = COEFF_NAMES.filter((n) => !(n in st.values));
    if (missing.length) throw new Error(`static table lacks ${missing}`);
    const staticCols = COEFF_NAMES.map((n) => st.values[n]);
    // rate terms present, in the reference evaluator's order (coefficient, then rate)
    const rateKeys = [], rateCoeff = [], rateIdx = [];
    COEFF_NAMES.forEach((n, i) => RATE_NAMES.forEach((r, k) => {
      if (`${n}_${r}` in rt.values) { rateKeys.push(`${n}_${r}`); rateCoeff.push(i); rateIdx.push(k); }
    }));
    const rateCols = rateKeys.map((key) => rt.values[key]);
    const sOut = new Float64Array(6), rOut = new Float64Array(rateKeys.length);
    const hats = [0, 0, 0];
    return {
      data: d, static: st, rates: rt, rateKeys,
      // axis grids by name (for clamping and collapse checks)
      axis: Object.fromEntries(STATIC_AXES.map((k, i) => [k, st.axes[i]])),
      validity: d.validity || {},
      // Body-axis coefficients at one state: CF = [CX, CY, CZ], CM = [Cl, Cm, Cn]
      // about the moment reference point; clamped if any table input lay
      // outside its grid (the clamped-edge value is returned). staticMask /
      // rateMask: which axes clamped (bits in STATIC_AXES / RATE_AXES order).
      evaluate(alpha, beta, up, us, va, ph = 0, qh = 0, rh = 0) {
        const staticMask = multilinear(st, [alpha, beta, up, us, va], staticCols, sOut);
        const C = Array.from(sOut);
        let rateMask = 0;
        if (rateKeys.length && (ph !== 0 || qh !== 0 || rh !== 0)) {
          rateMask = multilinear(rt, [alpha, up, us, va], rateCols, rOut);
          hats[0] = ph; hats[1] = qh; hats[2] = rh;
          for (let j = 0; j < rateKeys.length; j++) C[rateCoeff[j]] += rOut[j] * hats[rateIdx[j]];
        }
        return { CF: C.slice(0, 3), CM: C.slice(3, 6), C, clamped: (staticMask | rateMask) !== 0, staticMask, rateMask };
      },
    };
  }

  // ---------- Ampyx AP2 rigid wing (experimental, model "ap2") ----------
  // Malz et al. 2019 polynomial aerodynamics (AP2_DATA, kites/ap2.js) behind the
  // coefficient tables' interface: evaluate(alpha, beta, up, us, va, ph, qh, rh,
  // surf), surf = [aileron, elevator, rudder] in rad (u_p, u_s ignored). The
  // tether attaches at the CoM (the paper's model): no bridle, no KCU. The
  // "axes" only bound the deep-stall and sideslip blends of RigidKite.loads.
  const AP2_KEYS = { "0": -1, beta: -2, p: 0, q: 1, r: 2, da: 3, de: 4, dr: 5 };
  function makeCoeffsAP2(a) {
    const poly = (c, x) => (c[0] * x + c[1]) * x + c[2];
    const tabs = COEFF_NAMES.map((n) => Object.entries(a.coefficients[n] || {}).map(([k, c]) => [AP2_KEYS[k], c]));
    const coeff = (alpha, beta, x) => tabs.map((t) => t.reduce((s, [k, c]) => s + poly(c, alpha) * (k === -1 ? 1 : k === -2 ? beta : x[k]), 0));
    return {
      data: {
        reference: { S_ref: a.S, b_ref: a.b, c_ref: a.c, moment_reference_point: [0, 0, 0] },
        rigid_body: { mass: a.mass, inertia_cg: a.inertia, center_of_mass: [0, 0, 0] },
      },
      plane: a,
      axis: { alpha: [-0.2, 0.35], beta: [-0.35, 0.35] },   // [rad]: past these the blends of RigidKite.loads
      validity: {},
      stallAlpha: 0.3,                                     // [rad] HUD "stalled" (CZ(alpha) flattens towards 0.44 rad)
      evaluate(alpha, beta, up, us, va, ph = 0, qh = 0, rh = 0, surf = [0, 0, 0]) {
        const C = coeff(alpha, beta, [ph, qh, rh, surf[0], surf[1], surf[2]]);
        return { CF: C.slice(0, 3), CM: C.slice(3, 6), C, clamped: false, staticMask: 0, rateMask: 0 };
      },
    };
  }

  // ---------- MegAWES DE2019 (experimental, model "megawes") ----------
  // The aerodynamic model of MegAWES V3 (simL0_multiPath.slx, "aerodynamic
  // forces", TU Delft, Apache-2.0), ported as is, on MEGAWES_DATA
  // (kites/megawes.js, export_megawes_data.py). Three components about the CoM,
  // each on the dynamic pressure of the body-x airspeed u (q = rho u^2 / 2):
  //  * main wing: C_L, C_D, C_m tables at alpha; F = (-D cos a + L sin a, 0,
  //    -L cos a); roll moment from the ailerons only, C_roll = act / act_max x
  //    maxCRoll (no roll damping); M_y = C_m q S c - L (c/4 + x_cog);
  //  * horizontal stabilizer (all moving): alpha_el = alpha0 + alpha +
  //    atan(l_el q / u) + delta_e, its lift through the arm l_el = arm + c_el/4 + x_cog;
  //  * vertical stabilizer (all moving, x2): alpha_vs = beta - atan(l_vs r / u) +
  //    delta_r, F_y = -L cos(beta), M_z = L l_vs.
  // alpha = atan2(w, u), beta = atan2(v, u) (MegAWES's); tables clamped at their
  // ends. Surfaces: aileron normalised (+-1), elevator and rudder in rad.
  // Returned as coefficients on 0.5 rho v_a^2 S (b, c for the moments).
  function makeCoeffsMegAWES(a) {
    const tab = (t) => ({ ...t, n: t.cL.length });
    const T = { main: tab(a.tables.main), el: tab(a.tables.elevator), vs: tab(a.tables.rudder) };
    const D2R = Math.PI / 180;
    function look(t, deg, key) {
      const x = clamp((deg - t.alpha0) / t.step, 0, t.n - 1), i = Math.min(Math.floor(x), t.n - 2), f = x - i;
      return t[key][i] * (1 - f) + t[key][i + 1] * f;
    }
    const xc = a.cog[0], mw = a.mainWing, el = a.elevator, vs = a.rudder;
    const lEl = el.momentArm + 0.25 * el.chord + xc, lVs = vs.momentArm + 0.25 * vs.chord + xc;
    return {
      data: {
        reference: { S_ref: a.S, b_ref: a.b, c_ref: a.c, moment_reference_point: [0, 0, 0] },
        rigid_body: { mass: a.mass, inertia_cg: a.inertia, center_of_mass: [0, 0, 0] },
      },
      plane: a,
      axis: { alpha: [-25 * D2R, 24.6 * D2R], beta: [-0.4, 0.4] },   // the main table's range; beta: the blend
      validity: {},
      // MainWing.alphaMax: the main table's C_L peaks there (1.75) and MegAWES holds the
      // tables flat above it: the end of its data, not a modelled stall (no stall flag)
      stallAlpha: null, alphaMaxData: 3.6 * D2R,
      evaluate(alpha, beta, up, us, va, ph = 0, qh = 0, rh = 0, surf = [0, 0, 0]) {
        const cb = Math.cos(beta), u = va * cb * Math.cos(alpha), v = va * Math.sin(beta);
        const uu = Math.max(Math.abs(u), 1e-6);
        const p = 2 * va * ph / a.b, q = 2 * va * qh / a.c, r = 2 * va * rh / a.b;
        const bm = Math.atan2(v, u), ca = Math.cos(alpha), sa = Math.sin(alpha), cbm = Math.cos(bm);
        const u2 = u * u;                                           // q = 0.5 rho u^2: rho cancels in the coefficients
        // main wing
        const am = (mw.alpha0 + alpha) / D2R;
        const L = look(T.main, am, "cL") * u2 * a.S, Dm = look(T.main, am, "cD") * u2 * a.S;
        let Fx = -Dm * ca + L * sa, Fy = 0, Fz = -L * ca;
        const act = clamp(surf[0], -1, 1);
        let Mx = act * mw.maxCRoll * u2 * a.S * a.b;
        let My = look(T.main, am, "cM") * u2 * a.S * a.c - L * (0.25 * a.c + xc), Mz = 0;
        // horizontal stabilizer (pitch damping through the arm)
        const ae = (el.alpha0 + alpha + Math.atan2(lEl * q, uu) + surf[1]) / D2R;
        const Le = look(T.el, ae, "cL") * u2 * el.areaSurface, De = look(T.el, ae, "cD") * u2 * el.areaSurface;
        Fx += -De * ca * cbm + Le * sa * cbm; Fz += -Le * ca; My += -Le * lEl;
        // vertical stabilizer (yaw damping through the arm)
        const av = (vs.alpha0 - Math.atan2(lVs * r, uu) + bm + surf[2]) / D2R;
        const Lv = 2 * look(T.vs, av, "cL") * u2 * vs.areaSurface, Dv = 2 * look(T.vs, av, "cD") * u2 * vs.areaSurface;
        Fx += -Dv * ca * cbm; Fy += -Lv * cbm; Mz += Lv * lVs;
        const n = Math.max(va * va, 1e-9) * a.S;
        const CF = [Fx / n, Fy / n, Fz / n], CM = [Mx / (n * a.b), My / (n * a.c), Mz / (n * a.b)];
        return { CF, CM, C: [...CF, ...CM], clamped: false, staticMask: 0, rateMask: 0 };
      },
    };
  }

  // the rigid-wing aircraft's evaluator, by its data's aero model
  function makePlaneCoeffs(a) {
    if (a.aero === "megawes") return makeCoeffsMegAWES(a);
    if (!a.aero || a.aero === "malz2019") return makeCoeffsAP2(a);
    throw new Error(`unknown aircraft aero model '${a.aero}'`);
  }
  // elevator [rad] that zeroes the pitching moment at alpha (no rates, other
  // surfaces neutral): bisection within its limits
  function trimElevator(co, alpha, lim) {
    const cm = (de) => co.evaluate(alpha, 0, 0, 0, 30, 0, 0, 0, [0, de, 0]).CM[1];
    let lo = -lim, hi = lim, flo = cm(lo);
    if (flo * cm(hi) > 0) return Math.abs(flo) < Math.abs(cm(hi)) ? lo : hi;
    for (let k = 0; k < 40; k++) { const mid = 0.5 * (lo + hi), f = cm(mid); if (f * flo > 0) { lo = mid; flo = f; } else hi = mid; }
    return 0.5 * (lo + hi);
  }
  // Attitude assist (after awes-dynamics controller.py CircleController, without
  // its guidance): hold the course, pitch to alpha_set against the inflow, roll
  // the lift vector by mu about the flight direction (mu > 0: lift to starboard).
  // Geometric attitude error e_R = 1/2 (R_d^T R - R^T R_d)^vee. The surfaces
  // follow by moment inversion on the aircraft's own aerodynamic model: the
  // angular acceleration -wn^2 e_R - 2 zeta wn omega_err needs the moment
  // M = I a + omega x I omega; per axis the surface makes up M - M_aero(0) over
  // its effectiveness dM/d delta at the present state (assist.wn, assist.zeta:
  // the aircraft's data). Trim and the aerodynamic damping are thereby included.
  const PLANE_SIN_MU_MAX = Math.sin(60 * Math.PI / 180);   // the assist's roll limit

  // ---------- rigid-body 6-DOF kite: dynamics ----------
  // Frames. World: AWESim's (x downwind, y to the pilot's left, z up, origin at
  // the ground station). Body: the coefficient file's FRD axes. The attitude is
  // a unit quaternion q = [w, x, y, z] taking body to world vectors
  // (v_world = R(q) v_body); omega is in body axes.
  // awes-dynamics' frames (inertial y along the wind, z down; body FRD) map to
  // the world by X = y_ad, Y = x_ad, Z = -z_ad (AD_TO_WORLD, a proper
  // rotation), the body axes are the same: R_world = AD_TO_WORLD R_ad.
  const AD_TO_WORLD = [0, 1, 0, 1, 0, 0, 0, 0, -1];   // row-major
  const mat3vec = (M, a) => [M[0] * a[0] + M[1] * a[1] + M[2] * a[2], M[3] * a[0] + M[4] * a[1] + M[5] * a[2], M[6] * a[0] + M[7] * a[1] + M[8] * a[2]];
  const mat3Tvec = (M, a) => [M[0] * a[0] + M[3] * a[1] + M[6] * a[2], M[1] * a[0] + M[4] * a[1] + M[7] * a[2], M[2] * a[0] + M[5] * a[1] + M[8] * a[2]];
  function mat3mul(A, B) {
    const C = new Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    return C;
  }
  function mat3inv(M) {
    const [a, b, c, d, e, f, g, h, i] = M;
    const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
    const det = a * A + b * B + c * C;
    if (!(Math.abs(det) > 0)) throw new Error("singular 3x3 matrix");
    return [A / det, -(b * i - c * h) / det, (b * f - c * e) / det,
            B / det, (a * i - c * g) / det, -(a * f - c * d) / det,
            C / det, -(a * h - b * g) / det, (a * e - b * d) / det];
  }
  const quatMul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  function quatNormalize(q) { const n = Math.hypot(q[0], q[1], q[2], q[3]); return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]; }
  // rotation matrix (row-major, body -> world) of a unit quaternion
  function quatToMat(q) {
    const [w, x, y, z] = q;
    return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
  }
  // unit quaternion of a rotation matrix (row-major), w >= 0 (Shepperd)
  function matToQuat(R) {
    const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = R;
    const tr = m00 + m11 + m22;
    let q;
    if (tr > 0) { const s = 2 * Math.sqrt(tr + 1); q = [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s]; }
    else if (m00 > m11 && m00 > m22) { const s = 2 * Math.sqrt(1 + m00 - m11 - m22); q = [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]; }
    else if (m11 > m22) { const s = 2 * Math.sqrt(1 + m11 - m00 - m22); q = [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]; }
    else { const s = 2 * Math.sqrt(1 + m22 - m00 - m11); q = [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s]; }
    if (q[0] < 0) q = q.map((x) => -x);
    return quatNormalize(q);
  }
  const CD_COLLAPSED_6DOF_DAMPING = -0.5;   // collapsed: rate damping per unit p_hat, q_hat, r_hat (Cl, Cm, Cn)

  // One rigid body (wing + bridle + KCU) from the coefficient file: mass,
  // inertia about the CoM, bridle point and KCU drag. No added mass (plain
  // rigid body: inverse mass 1/m, inverse inertia I^-1). The tether attaches
  // at the bridle point through XPBD constraints (solveDistance).
  class RigidKite {
    constructor(coeffs) {
      const d = coeffs.data, ref = d.reference, rb = d.rigid_body;
      this.coeffs = coeffs;
      this.S = ref.S_ref; this.b = ref.b_ref; this.c = ref.c_ref;
      this.m = rb.mass;
      this.I = rb.inertia_cg.flat();
      this.Iinv = mat3inv(this.I);
      const cg = rb.center_of_mass, mref = ref.moment_reference_point || [0, 0, 0];
      const aref = ref.angle_reference_point || mref;
      this.rB = mul(cg, -1);                 // CoM -> bridle point (body); the file's origin
      this.rRef = sub(mref, cg);             // CoM -> moment reference point
      this.rAng = sub(aref, cg);             // CoM -> angle reference point
      // CoM -> the canopy (the wing nodes' centroid, the added-mass point): a
      // collapsed canopy's drag acts there, above the CoM, so the kite falls
      // KCU first (shuttlecock); without it, at the CoM (no moment)
      const canopy = (rb.added_mass || {}).point_body;
      this.rCanopy = Array.isArray(canopy) ? sub(canopy, cg) : [0, 0, 0];
      const kcu = rb.kcu_drag || {};
      this.cdaAxial = kcu.cd_area_axial || 0;
      this.cdaBroadside = kcu.cd_area_broadside || 0;
      this.p = [0, 0, 0]; this.v = [0, 0, 0];  // CoM position, velocity (world)
      this.q = [1, 0, 0, 0]; this.omega = [0, 0, 0];
      this.F = [0, 0, 0];                    // applied force (world), held over a step
      this.M = [0, 0, 0];                    // applied moment about the CoM (body), held over a step
      this.nC = [0, 0, 0];
      this._R = null;
    }

    R() { return this._R || (this._R = quatToMat(this.q)); }
    setAttitude(q) { this.q = quatNormalize(q); this._R = null; }
    setState({ p, v, q, R, omega }) {
      if (p) this.p = p.slice();
      if (v) this.v = v.slice();
      if (q) this.setAttitude(q); else if (R) this.setAttitude(matToQuat(R));
      if (omega) this.omega = omega.slice();
    }
    bodyToWorld(a) { return mat3vec(this.R(), a); }
    worldToBody(a) { return mat3Tvec(this.R(), a); }
    bridlePoint() { return add(this.p, this.bodyToWorld(this.rB)); }
    bridleVelocity() { return add(this.v, this.bodyToWorld(cross(this.omega, this.rB))); }

    // Applied loads, once per step (rigid6dof.loads): aerodynamics from the
    // tables (alpha, beta, v_a and the rate scaling at the angle reference
    // point, the CoM; the moment about the moment reference point, the bridle
    // point, moved to the CoM), gravity, and the KCU's bluff-body drag at the
    // bridle point, F = -rho/2 (CdA_ax |v_ax| v_ax + CdA_br |v_perp| v_perp)
    // about the body z axis (AWETrim's KCU drag law). No tether drag here: the
    // tether's own drag comes with it (addBridleForce).
    // env: { wind(pWorld) -> [3], rho, g, up, us, collapsed }.
    loads(env) {
      const R = this.R(), om = this.omega, co = this.coeffs;
      const pAng = add(this.p, mat3vec(R, this.rAng));
      const wAng = env.wind(pAng);
      const vaW = sub(add(this.v, mat3vec(R, cross(om, this.rAng))), wAng);   // velocity relative to the air
      const vab = mat3Tvec(R, vaW);
      const va = norm(vab);
      const alpha = Math.atan2(vab[2], vab[0]);
      const beta = va > 1e-9 ? Math.asin(clamp(vab[1] / va, -1, 1)) : 0;
      const twoVa = 2 * Math.max(va, 1e-9);
      const ph = this.b * om[0] / twoVa, qh = this.c * om[1] / twoVa, rh = this.b * om[2] / twoVa;
      const ev = co.evaluate(alpha, beta, env.up, env.us, va, ph, qh, rh, env.surf);
      const qS = 0.5 * env.rho * va * va * this.S;
      // collapsed canopy: tumbling drag at the CoM, rate damping, no lift
      const Fdrag = mul(vab, -qS * CD_COLLAPSED / Math.max(va, 1e-9));
      const Mdamp = mul([this.b * ph, this.c * qh, this.b * rh], qS * CD_COLLAPSED_6DOF_DAMPING);
      let Faero, Maero;
      if (env.collapsed) {
        // collapsed canopy: no lift, its tumbling drag at the canopy (from the
        // air velocity there) plus rate damping; the KCU's weight and the
        // tether hang below, so it falls KCU first
        const pC = add(this.p, mat3vec(R, this.rCanopy));
        const vabC = mat3Tvec(R, sub(add(this.v, mat3vec(R, cross(om, this.rCanopy))), env.wind(pC)));
        const vaC = norm(vabC);
        const FdragC = mul(vabC, -0.5 * env.rho * this.S * CD_COLLAPSED * vaC);
        Faero = FdragC; Maero = add(Mdamp, cross(this.rCanopy, FdragC));
      } else {
        Faero = mul(ev.CF, qS);
        Maero = add([qS * this.b * ev.CM[0], qS * this.c * ev.CM[1], qS * this.b * ev.CM[2]], cross(this.rRef, Faero));
        // past the beta grid the tables are held at its edge, where their
        // body-axis coefficients can push the kite along its airflow and spin
        // it up (a runaway within a second). Blend into the collapsed
        // canopy's drag and damping over SIDESLIP_BLEND past the edge; back
        // inside the grid the tables take over again (no collapse).
        const bAx = co.axis.beta, bEx = Math.max(bAx[0] - beta, beta - bAx[bAx.length - 1], 0);
        // past the top of the alpha grid (a deep, back stall): a flat plate. The
        // force is normal to the canopy (body z) and grows as sin(alpha), and the
        // centre of pressure stays where the table's edge has it, so the edge's
        // CZ and Cm scale by sin(alpha) / sin(alpha_edge), and the body-x force
        // (which held at the edge turns into negative drag) fades out. The nose-
        // down moment stays: the tethered kite can recover; only a front collapse
        // ends the flight.
        const aAx = co.axis.alpha, aTop = aAx[aAx.length - 1];
        if (alpha > aTop) {
          const wA = Math.min(1, (alpha - aTop) / DEEP_STALL_BLEND);
          const s = Math.max(Math.sin(alpha), 0) / Math.sin(aTop);
          const CF = [ev.CF[0] * (1 - wA), ev.CF[1], ev.CF[2] * (1 - wA + wA * s)];
          const CM = [ev.CM[0], ev.CM[1] * (1 - wA + wA * s), ev.CM[2]];
          Faero = mul(CF, qS);
          Maero = add([qS * this.b * CM[0], qS * this.c * CM[1], qS * this.b * CM[2]], cross(this.rRef, Faero));
        }
        const w = Math.min(1, bEx / SIDESLIP_BLEND);
        if (w > 0) {
          Faero = add(mul(Faero, 1 - w), mul(Fdrag, w));
          Maero = add(mul(Maero, 1 - w), mul(Mdamp, w));
        }
      }
      const Fg = mat3Tvec(R, [0, 0, -this.m * env.g]);
      // KCU drag at the bridle point (axis: body z)
      const rb = this.rB;
      const pB = add(this.p, mat3vec(R, rb));
      const same = rb[0] === this.rAng[0] && rb[1] === this.rAng[1] && rb[2] === this.rAng[2];
      const wB = same ? wAng : env.wind(pB);
      const vabB = mat3Tvec(R, sub(add(this.v, mat3vec(R, cross(om, rb))), wB));
      const vAx = [0, 0, vabB[2]], vPerp = [vabB[0], vabB[1], 0];
      const Fkcu = mul(add(mul(vAx, this.cdaAxial * Math.abs(vabB[2])), mul(vPerp, this.cdaBroadside * norm(vPerp))), -0.5 * env.rho);
      const Fb = add(add(Faero, Fg), Fkcu);
      const Mcg = add(Maero, cross(rb, Fkcu));
      this.F = mat3vec(R, Fb);
      this.M = Mcg;
      return this.info = { alpha, beta, va, vaW, ph, qh, rh, CF: ev.CF, CM: ev.CM, C: ev.C, clamped: ev.clamped,
        staticMask: ev.staticMask, rateMask: ev.rateMask, Faero, Fkcu, Fg, Fbody: Fb, Mcg, qS };
    }

    // an extra force (world) at the bridle point for this step, e.g. tether drag
    addBridleForce(Fw) {
      this.F = add(this.F, Fw);
      this.M = add(this.M, cross(this.rB, this.worldToBody(Fw)));
    }

    // Unconstrained substep (semi-implicit Euler, Mueller et al. 2020, Alg. 2):
    // v += h F/m, p += h v; omega += h I^-1 (M - omega x I omega);
    // q += h/2 q (0, omega), normalised. Keeps p, q for updateVelocities.
    integrate(h) {
      this.pPrev = this.p; this.qPrev = this.q;
      this.v = add(this.v, mul(this.F, h / this.m));
      this.p = add(this.p, mul(this.v, h));
      const om = this.omega;
      const gyro = cross(om, mat3vec(this.I, om));
      this.omega = add(om, mul(mat3vec(this.Iinv, sub(this.M, gyro)), h));
      const w = this.omega, dq = quatMul(this.q, [0, w[0], w[1], w[2]]);
      this.setAttitude([this.q[0] + 0.5 * h * dq[0], this.q[1] + 0.5 * h * dq[1], this.q[2] + 0.5 * h * dq[2], this.q[3] + 0.5 * h * dq[3]]);
    }

    // generalized inverse mass of the bridle point along the world direction n:
    // w = 1/m + (r x n_b)^T I^-1 (r x n_b), r = rB, n_b = R^T n
    inverseMassAt(n) {
      const rn = cross(this.rB, this.worldToBody(n));
      return 1 / this.m + dot(rn, mat3vec(this.Iinv, rn));
    }

    // Positional correction dP (world) at the bridle point (Mueller et al. 2020,
    // Eqs. 6-9): p += dP/m; q += 1/2 q (0, I^-1 (r x R^T dP)), normalised.
    applyBridleCorrection(dP) {
      this.p = add(this.p, mul(dP, 1 / this.m));
      const th = mat3vec(this.Iinv, cross(this.rB, this.worldToBody(dP)));
      const dq = quatMul(this.q, [0, th[0], th[1], th[2]]);
      this.setAttitude([this.q[0] + 0.5 * dq[0], this.q[1] + 0.5 * dq[1], this.q[2] + 0.5 * dq[2], this.q[3] + 0.5 * dq[3]]);
    }

    // Ground contact at the bridle point: z >= zMin (one-sided, rigid; no
    // friction). Moves the body up by the shortfall through the bridle point.
    solveGround(zMin) {
      const C = this.bridlePoint()[2] - zMin;
      if (C >= 0) return;
      const n = [0, 0, 1];
      this.applyBridleCorrection(mul(n, -C / this.inverseMassAt(n)));
    }

    // One XPBD distance constraint |x_bridle - xa| = l0 between a particle at
    // xa (inverse mass wa; 0 = fixed) and the bridle point:
    //   C = |x_b - xa| - l0,  n = (x_b - xa)/|x_b - xa|,
    //   dl = (-C - alphaT lam) / (wa + w_b + alphaT),  w_b = inverseMassAt(n),
    // tension only: lambda <= 0 (a rope). Moves the body by +n dl at the bridle
    // point and returns dl; the caller adds it to lambda and moves the
    // particle by -n dl wa (n is left in this.nC).
    solveDistance(xa, wa, l0, lam, alphaT, tensionOnly = true) {
      const xb = this.bridlePoint(), dvec = sub(xb, xa), len = norm(dvec);
      if (len < 1e-9) return 0;
      const Cc = len - l0;
      if (tensionOnly && Cc <= 0 && lam === 0) return 0;   // rope: no push
      const n = mul(dvec, 1 / len);
      let dl = (-Cc - alphaT * lam) / (wa + this.inverseMassAt(n) + alphaT);
      if (tensionOnly && lam + dl > 0) dl = -lam;           // tension only (lambda <= 0)
      this.nC = n;
      if (dl !== 0) this.applyBridleCorrection(mul(n, dl));
      return dl;
    }

    // velocities from the substep's positions: v = (p - p_prev)/h,
    // omega = 2 vec(q_prev^-1 q) / h (sign of the shorter rotation)
    updateVelocities(h) {
      this.v = mul(sub(this.p, this.pPrev), 1 / h);
      const qp = this.qPrev, dq = quatMul([qp[0], -qp[1], -qp[2], -qp[3]], this.q);
      const s = dq[0] < 0 ? -2 / h : 2 / h;
      this.omega = [s * dq[1], s * dq[2], s * dq[3]];
    }
  }

  // ---------- simulator ----------
  class KiteSim {
    constructor(data, opts = {}) {
      this.data = data;
      if (data.wind) WIND = data.wind;
      this.rom = makeRom(data);
      this.optimum = buildOptimumLaws(data);
      this.S = data.rom.reference_area;
      this.mWing = data.mass.wing;
      this.mKcu = data.mass.kcu;
      this.m = this.mWing + this.mKcu;
      this.mRed = this.mWing * this.mKcu / this.m;   // wing-KCU reduced mass, for the bridle pendulum
      this.areaTether = Math.PI * Math.pow(data.tether.diameter / 2, 2);
      this.tetherMassPerM = data.tether.density * this.areaTether;
      this.EA = E_TETHER * this.areaTether;
      this.pitchTau = 0.05;   // [s] bridle pitch relaxation
      // the kite model: "rom" (point mass, ROM forces, turn-rate law) or "6dof"
      // (rigid body from the coefficient file, RigidKite)
      this.model = opts.model || "rom";
      if (this.model === "ap2" || this.model === "megawes") {
        // a rigid-wing aircraft (AP2_DATA, MEGAWES_DATA) with its own tether and
        // ground station, no optimum (AWETrim's is the V3's); only the wind
        // profile is shared
        const a = opts.plane || (this.model === "ap2" ? globalThis.AP2_DATA : globalThis.MEGAWES_DATA);
        if (!a) throw new Error(`model '${this.model}' needs its data (kites/${this.model}.js)`);
        const area = Math.PI * Math.pow(a.tether.diameter / 2, 2);
        const { linear_density, ...teth } = a.tether;
        this.data = data = { ...data, tether: { ...teth, density: linear_density / area }, winch: { ...a.winch }, optimum: null };
        this.optimum = null;
        this.areaTether = area;
        this.tetherMassPerM = a.tether.linear_density;
        this.EA = (a.tether.E ?? E_TETHER) * area;
        this.mWing = a.mass; this.mKcu = 0; this.m = a.mass;
        this.plane = a;
        this.coeffs6 = makePlaneCoeffs(a);
        this.rb = new RigidKite(this.coeffs6);
      } else if (this.model === "6dof") {
        if (!data.coeffs6dof) throw new Error("model '6dof' needs KITE_DATA.coeffs6dof (export_kite_data.py --coeffs6dof)");
        this.coeffs6 = makeCoeffs6dof(data.coeffs6dof);
        this.rb = new RigidKite(this.coeffs6);
      } else if (this.model !== "rom") throw new Error(`unknown kite model '${this.model}'`);
      this.reset(opts);
    }

    reset(opts = {}) {
      // launch: KCU 2 m above the grass at the window centre, at rest, nose up
      // the aircraft have no ground launch here: they start in flight
      if (this.plane && opts.launch) opts = { ...this.plane.start, ...opts, launch: false, speed: opts.speed ?? this.plane.start.speed ?? 25 };
      this.launching = !!opts.launch;
      if (this.launching) opts = { ...opts, headingUp: true, speed: 0, azimuthDeg: 0 };
      // or in flight at a given KCU position and velocity (startPos, startVel:
      // the optimal cycle's start of reel-out)
      let pos, r;
      if (opts.startPos) { pos = opts.startPos.slice(); r = norm(pos); }
      else {
        r = opts.tetherLength ?? (this.launching ? LAUNCH_TETHER : 200);
        const el = this.launching ? Math.asin(LAUNCH_HEIGHT / r) : (opts.elevationDeg ?? 35) * Math.PI / 180;
        const az = (opts.azimuthDeg ?? 0) * Math.PI / 180;
        pos = [r * Math.cos(el) * Math.cos(az), r * Math.cos(el) * Math.sin(az), r * Math.sin(el)];
      }
      const er = unit(pos);
      let vKite;
      if (opts.startVel) { vKite = opts.startVel.slice(); this.h = unit(perp(vKite, er)); }
      else {
        // start crosswind to the pilot's left, or heading up
        const dir = opts.headingUp ? [0, 0, 1] : [0, 1, 0];
        this.h = unit(perp(dir, er));
        vKite = mul(this.h, opts.speed ?? 20);
      }
      // tether: straight, rotating rigidly with the kite
      this.L = r;
      this.x = []; this.v = [];
      for (let i = 0; i <= N_SEG; i++) { const s = i / N_SEG; this.x.push(mul(pos, s)); this.v.push(mul(vKite, s)); }
      const T0 = opts.tension ?? 1000;  // in flight: the optimum's reel-out tension
      // in flight, Easy holds the start reel speed while the tether settles (it
      // starts straight and unloaded) before the force-speed line takes over
      this.holdUntil = opts.startVel ? START_HOLD_TIME : 0;
      this.Ftether = mul(er, -T0);     // tether force on the kite, last step
      this.FkcuDrag = [0, 0, 0];
      this.aKite = [0, 0, 0];          // kite acceleration (filtered), for the KCU inertia
      this.axis = er.slice();          // the wing's up axis (state)
      this.axisTarget = null;
      this.T = T0; this.Tground = T0;
      this.vWinch = opts.vWinch ?? (opts.startVel ? Math.max(dot(vKite, er), 0) : 0);   // in flight: reeling out already
      // launches are flown depowered
      this.us = 0; this.up = opts.depower ?? (this.launching ? this.data.controls.depowered : 1.95);
      this.alpha = 0.1;
      this.t = 0; this.energy = 0;
      this.crashed = false;
      this.collapsed = false; this.collapseReason = ""; this.slackTime = 0;
      const prev = this.cmd || {};
      this.cmd = { us: 0, up: this.up, vWinch: 0, windRef: opts.windRef ?? prev.windRef ?? 8, rateScale: prev.rateScale ?? 1,
        winchMode: prev.winchMode ?? "speed",           // "speed": vWinch set (manual); "auto": pumping phases
        autoDepower: prev.autoDepower ?? true,          // auto winch: it sets the depower too (Easy), or the pilot does (Hard)
        pump: { ...PUMP_DEFAULTS, ...(this.plane ? this.plane.pump : {}), ...(prev.pump || {}) },
        // aircraft: assist on (turn or mu, alphaSet) or the surfaces direct (surf)
        assist: prev.assist ?? true, turn: 0, mu: 0, alphaSet: this.plane ? this.plane.assist.alphaOut : 0, surf: [0, 0, 0] };
      if (this.plane) {
        // the assist's memory: eased turn, last track and bank, measured rates
        this.turnF = 0; this.muPrev = undefined; this.muDot = 0;
        this.surf = [0, trimElevator(this.coeffs6, this.plane.assist.alphaOut, this.plane.surfaces.max[1]), 0];
        this.cmd.surf = this.surf.slice();
      }
      this.Tfilt = this.Tground;
      this.vInt = 0; this.vIntHi = 0;
      this.upOver = 0;                                // auto depower: overspeed depower (integral)
      this.phase = "out";                             // pumping phase (auto winch)
      this.cycle = { phase: null, open: false, tStart: 0, eStart: 0, Lstart: 0, Lpeak: 0, eOut: 0, eIn: 0,
        last: null, count: 0, closed: 0, energyValid: 0, validTime: 0, bestPower: 0 };
      // tether break: the cut segment, per-segment rest lengths from then on,
      // the drum trip, the touchdown
      this.broken = null; this.lens = null; this.tBreak = 0; this.tripped = false; this.breakCause = null;
      this.winchStopTime = null; this.landing = null;
      if (this.rb) this.reset6dof(pos, vKite);
      this.out = {};
      if (opts.startVel && this.cmd.winchMode === "auto") this.startReelOut();
    }

    get pos() { return this.x[N_SEG]; }

    // The wing's up axis e_t: from the bridle point (KCU) to the wing. It points
    // opposite to what hangs on the bridle point: the tether force and the KCU's
    // weight, drag and inertia (AWETrim's force_bridle_for). Taut, that is about
    // the tether direction; slack, the KCU hangs below the wing and the kite glides.
    // The axis is a state, a pendulum of the wing and KCU on the bridle
    // (reduced mass, wing CG BRIDLE_LENGTH above the KCU) with rate
    // omega = sqrt(|hang| / (m_red l)): it follows rotations of the bridle
    // resultant up to omega and closes any offset at omega. Slow turns are
    // tracked without lag (the ROM's pitch equilibrium); sudden changes, a slack
    // tether, swing over in ~1 s instead of flipping in a step.
    updateAxis(dt) {
      const mk = this.mKcu, A = this.aKite;
      const hang = add(add(this.Ftether, this.FkcuDrag), [-mk * A[0], -mk * A[1], -mk * (G + A[2])]);
      const hn = norm(hang);
      let a = this.axis;
      if (hn > 1e-6) {
        const target = mul(hang, -1 / hn);
        const omega = Math.sqrt(hn / (this.mRed * BRIDLE_LENGTH));   // pendulum rate [rad/s]
        const prev = this.axisTarget || target;
        // follow the target's rotation since the last step, at most omega
        const k = cross(prev, target), sn = norm(k);
        if (sn > 1e-12) {
          const kh = mul(k, 1 / sn), ang = Math.min(Math.atan2(sn, dot(prev, target)), omega * dt);
          a = add(add(mul(a, Math.cos(ang)), mul(cross(kh, a), Math.sin(ang))), mul(kh, dot(kh, a) * (1 - Math.cos(ang))));
        }
        a = add(a, mul(sub(target, a), Math.min(1, omega * dt)));   // close the offset
        this.axisTarget = target;
      }
      this.axis = unit(a);
      return this.axis;
    }
    get nodes() { return this.x; }

    // Break the tether at segment `seg` (0: at the drum, N_SEG - 1: the weak
    // link at the KCU). The rest lengths freeze; from then on the drum reels
    // only the piece below the break, and this.L is that piece's length.
    breakTether(seg = N_SEG - 1, cause = "break") {
      if (this.broken !== null || this.crashed) return;
      this.breakCause = cause;                       // "break" (training), "max length" (ran off the drum)
      const j = clamp(Math.round(seg), 0, N_SEG - 1), l0 = this.L / N_SEG;
      this.lens = new Float64Array(N_SEG).fill(l0);
      this.broken = j; this.tBreak = this.t;
      this.L = j * l0;
      this.Lfloor = Math.min(this.lengthMin(), this.L);   // a short drum piece may already be under the drum's stop
    }
    // the kite's shortest tether [m]: the drum stops reeling in there
    lengthMin() { return this.data.tether.length_min ?? 0; }
    // rest length of segment j
    segLength(j) {
      if (this.broken === null) return this.L / N_SEG;
      return j < this.broken ? this.L / this.broken : this.lens[j];
    }

    // Pumping (auto winch): switch phase and, with auto depower, (de)power the kite.
    setPhase(phase) {
      this.upOver = 0;
      if (phase === this.phase) return;
      this.phase = phase;
      if (this.cmd.autoDepower) this.cmd.up = phase === "out" ? this.cmd.pump.upOut : this.cmd.pump.upIn;
      this.vInt = this.vWinch; this.vIntHi = this.vWinch;
      if (phase === "in") this.vInt = Math.min(this.vWinch, 0);   // reel-in starts from a stop, not from the reel-out speed
    }
    // the auto winch's first reel-out, after the launch (preparation, not a cycle)
    startReelOut() {
      this.phase = "in"; this.setPhase("out");
    }

    // The auto winch's laws at the set wind, for the controller and the plot:
    // out(T) the reel-out curve's speed at ground tension T (scaled; 0 at the
    // bottom, its speed at the rating above it), outTension(v) its inverse,
    // outOpt(T) the optimum's (unscaled) curve; the minimum force and the rating
    // (the reel-out's lower and upper force limits); the reel-in setpoint (inMode,
    // force or speed); the optimum's mean operating points [v, T].
    winchLaw() {
      const d = this.data, pc = this.cmd.pump, opt = this.optimum, w = this.cmd.windRef, vmax = d.winch.speed_max;
      const cap = Math.min(d.tether.force_max, pc.forceMaxOut ?? Infinity), lin0 = pc.lineOut;   // lineOut [T0, slope]: v = (T - T0) / slope (no optimum)
      const fit = opt && opt.fit ? opt.fit(w) : lin0 ? [1 / lin0[1], -lin0[0] / lin0[1]] : null, lin = fit && fit[0] > 0;
      const curve = (scale) => lin ? (T) => clamp(fit[0] * Math.min(T, cap) / scale + fit[1], 0, vmax)
                                   : (T) => Math.min(Math.sqrt(Math.max(Math.min(T, cap), 0) / (pc.curveK * scale)), vmax);
      const inverse = (scale) => lin ? (v) => (v - fit[1]) / fit[0] * scale : (v) => pc.curveK * v * v * scale;
      return {
        out: curve(pc.scaleOut), outTension: inverse(pc.scaleOut), outOpt: curve(1),
        forceMin: pc.forceMin, forceMax: cap, vDriveMax: d.winch.drive_speed_max ?? V_DRIVE_MAX,
        inMode: pc.inMode, forceIn: (pc.forceReelIn ?? pc.forceMin) * pc.scaleIn, speedIn: pc.speedIn * pc.scaleIn,
        optOut: opt ? [opt.at("reel_out_speed", w), opt.at("reel_out_tension", w)] : null,
        optIn: opt ? [opt.at("reel_in_speed", w), opt.at("reel_in_tension", w)] : null,
      };
    }

    // Tether lengths [m] where reel-out starts and ends: the optimum's at the
    // set wind, or the auto winch's fallback.
    switchLengths() {
      const o = this.optimum, p = this.cmd.pump;
      return o ? [o.at("length_min", this.cmd.windRef), o.at("length_max", this.cmd.windRef)] : [p.lengthIn, p.lengthOut];
    }

    // Cycle bookkeeping, both winch modes. The phase is the auto winch's, or
    // the manual winch's direction (with a dead band). A cycle closes at the
    // next start of reel-out after a reel-in.
    updateCycle(power, dt) {
      const cy = this.cycle;
      if (this.launching || this.broken !== null) return;
      const v = this.vWinch;
      const p = this.cmd.winchMode === "auto" ? this.phase
        : v > CYCLE_PHASE_SPEED ? "out" : v < -CYCLE_PHASE_SPEED ? "in" : cy.phase;
      if (cy.phase === "in" && p === "out") {
        if (cy.open) {
          const E = this.energy - cy.eStart, T = this.t - cy.tStart, stroke = cy.Lpeak - cy.Lstart;
          const valid = stroke >= CYCLE_MIN_STROKE && this.L <= cy.Lstart + CYCLE_RETURN_TOL;
          cy.last = { energy: E, time: T, power: E / Math.max(T, 1e-6), stroke, valid,
            reelInCost: cy.eOut > 0 ? -cy.eIn / cy.eOut : 0,
            why: valid ? "" : stroke < CYCLE_MIN_STROKE ? `stroke ${stroke.toFixed(0)} m < ${CYCLE_MIN_STROKE} m` : "tether not reeled back in" };
          cy.closed++;
          if (valid) { cy.count++; cy.energyValid += E; cy.validTime += T; cy.bestPower = Math.max(cy.bestPower, cy.last.power); }
        }
        Object.assign(cy, { open: true, tStart: this.t, eStart: this.energy, Lstart: this.L, Lpeak: this.L, eOut: 0, eIn: 0 });
      }
      // the first cycle opens in the first reel-out after the launch, once the
      // tether passes the reel-out start length (the climb to it is preparation)
      if (!cy.open && cy.closed === 0 && p === "out" && cy.phase !== "in" && this.L >= this.switchLengths()[0] - 1)
        Object.assign(cy, { open: true, tStart: this.t, eStart: this.energy, Lstart: this.L, Lpeak: this.L, eOut: 0, eIn: 0 });
      cy.phase = p;
      if (cy.open) {
        cy.Lpeak = Math.max(cy.Lpeak, this.L);
        if (power > 0) cy.eOut += power * dt; else cy.eIn += power * dt;
      }
    }

    // steady wind along x, the profile only (no turbulence model for now)
    wind(z) { return [windSpeed(this.cmd.windRef, z), 0, 0]; }

    // one step of dt [s]: kite forces once, then the kite + tether on substeps
    step(dt) {
      if (this.crashed) return;
      const d = this.data, rom = this.rom, c = d.controls, cmd = this.cmd;

      // --- launch: a short tether pull, then free flight once clear of the ground ---
      if (this.launching && (this.pos[2] > LAUNCH_CLEAR || this.t > LAUNCH_MAX_TIME)) {
        this.launching = false;
        if (cmd.winchMode === "auto") this.startReelOut();   // the auto winch powers up and reels out
      }
      const pull = this.launching && this.t < LAUNCH_PULL_TIME;

      // --- actuators (KCU slew rates, winch acceleration) ---
      this.us = approach(this.us, clamp(cmd.us, c.steering_range[0], c.steering_range[1]), c.steering_rate * cmd.rateScale * dt);
      this.up = approach(this.up, clamp(cmd.up, c.depower_range[0], c.depower_range[1]), c.depower_rate * cmd.rateScale * dt);
      let vSet = pull && cmd.vWinch === 0 ? LAUNCH_PULL_SPEED : cmd.vWinch;
      // 6dof launch: towed up -- the drum reels in as fast as needed (to its
      // limit) to keep the lines loaded at LAUNCH_TOW_TENSION, so the kite never
      // hangs on a slack tether; it never reels out while launching
      // (a base reel-in all through the launch, so the drum is already moving when
      // the kite swings up off the grass and the lines would go slack)
      if (this.launching && this.rb && cmd.vWinch === 0)
        vSet = clamp(LAUNCH_PULL_SPEED - LAUNCH_TOW_GAIN * Math.max(LAUNCH_TOW_TENSION - this.Tground, 0),
                     d.winch.speed_min, 0);
      this.forceActive = null;
      // after a break the auto winch trips once it has detected the lost line:
      // the drum brakes to a stop and the depower is the pilot's
      if (this.broken !== null && cmd.winchMode === "auto" && this.t - this.tBreak >= BREAK_DETECT_TIME) this.tripped = true;
      if (this.tripped) vSet = 0;
      else if (!this.launching && cmd.winchMode === "auto") {
        const pc = cmd.pump;
        if (pc.autoSwitch) {
          if (this.phase === "out" && this.L >= pc.lengthOut) this.setPhase("in");
          else if (this.phase === "in" && this.L <= pc.lengthIn) this.setPhase("out");
        }
        // the reel-out's top force: the tether rating, or the winch law's own cap (MegAWES: 1 MN)
        const opt = this.optimum, cap = Math.min(d.tether.force_max, cmd.pump.forceMaxOut ?? Infinity);
        // force-loop gain and integral time: the winch's (aircraft), else the V3-sized defaults
        const kF = d.winch.force_gain ?? WINCH_FORCE_GAIN, tI = d.winch.integral_time ?? WINCH_INTEGRAL_TIME;
        if (opt) {
          // phase lengths and depower of the optimum at the set wind
          pc.lengthIn = opt.at("length_min", cmd.windRef); pc.lengthOut = opt.at("length_max", cmd.windRef);
          pc.upOut = opt.at("reel_out_depower", cmd.windRef); pc.upIn = opt.at("reel_in_depower", cmd.windRef);
          pc.curveK = opt.curveK(cmd.windRef); pc.forceIn = opt.forceIn(cmd.windRef);
          pc.speedIn = -opt.at("reel_in_speed", cmd.windRef);
          pc.forceMin = this.data.optimum.reel_in_tension_min ? opt.at("reel_in_tension_min", cmd.windRef) : pc.forceIn;
        }
        if (this.phase === "out") {
          // the curve (W/S scale its tension) between the minimum force and the
          // rating; min / max selectors with anti-windup make the switches bumpless
          const law = this.winchLaw(), T = this.Tfilt, vMid = law.out(T);
          const eLo = (T - law.forceMin) / kF;          // below F_min: reel in to hold it
          this.vInt = clamp(this.vInt + eLo / tI * dt, d.winch.speed_min - eLo, vMid - eLo);
          const vLo = this.vInt + eLo;
          const eHi = (T - cap) / kF;                   // at the rating: reel out to hold it
          this.vIntHi = clamp(this.vIntHi + eHi / tI * dt, vLo - eHi, (d.winch.drive_speed_max ?? V_DRIVE_MAX) - eHi);
          const vOut = this.vIntHi + eHi;
          this.forceActive = vOut < vMid - 1e-6 ? law.forceMin : vOut > vMid + 1e-6 ? cap : Math.min(law.outTension(vMid), cap);
          vSet = this.t < this.holdUntil ? this.vWinch : vOut;
          // in overspeed or overload the KCU depowers what the drive cannot take (PI);
          // with manual depower (Hard) that is the pilot's job
          if (cmd.autoDepower) {
            const over = Math.max(this.vWinch - d.winch.speed_max, (this.Tfilt - cap) / OVERLOAD_AS_SPEED);
            if (over > -0.3) this.upOver = clamp(this.upOver + OVERSPEED_DEPOWER_I * over * dt, 0, 1);
            else this.upOver *= 1 - dt / OVERSPEED_DEPOWER_LEAK;
            cmd.up = clamp(pc.upOut + OVERSPEED_DEPOWER_P * Math.max(over, 0) + this.upOver, pc.upOut, d.controls.depower_range[1]);
          }
        } else if (pc.inMode === "speed") {
          // constant reel-in speed (W/S scale it); the tension follows
          if (cmd.autoDepower) cmd.up = pc.upIn;
          vSet = -pc.speedIn * pc.scaleIn;
          this.vInt = this.vWinch;                        // a bumpless switch to force control
        } else {
          if (cmd.autoDepower) cmd.up = pc.upIn;
          this.forceActive = (pc.forceReelIn ?? pc.forceMin) * pc.scaleIn;   // forceReelIn: set from outside (the autopilot) or the aircraft's data, else F_min
          const err = (this.Tfilt - this.forceActive) / kF;
          // reel-in: brake and reel in only, never pay out. Above the set force
          // (just after the switch, while the kite depowers) the drum stops at
          // once instead of reeling out until the tension has fallen; the drive
          // holds up to the rating, above it the drum yields. Integrator clamped
          // to [speed_min, 0] (no wind-up).
          this.vInt = clamp(this.vInt + err / tI * dt, d.winch.speed_min - err, -err);
          vSet = Math.min(this.vInt + err, 0);
        }
      }
      // the drum: tracks the command within the drive's torque limit
      const vWinchCmd = clamp(vSet, d.winch.speed_min, d.winch.speed_max);
      const mDrum = d.winch.inertia_mass ?? 300, Fmax = d.tether.force_max, accMax = d.winch.acceleration_max;
      const aCmd = clamp((vWinchCmd - this.vWinch) / dt, -accMax, accMax);
      const Fdrive = this.Tground - mDrum * aCmd;          // drive force for aCmd at the tether (m dv/dt = T - F)
      const aDrum = Fdrive > Fmax ? (this.Tground - Fmax) / mDrum : Fdrive < -Fmax ? (this.Tground + Fmax) / mDrum : aCmd;
      this.vWinch = clamp(this.vWinch + aDrum * dt, d.winch.speed_min, d.winch.drive_speed_max ?? V_DRIVE_MAX);
      this.driveSaturated = Fdrive > Fmax;
      if (this.rb) { this.step6dof(dt); return; }

      // --- kite state ---
      const pos = this.pos;
      const et = this.updateAxis(dt);                      // the wing's up axis (bridle direction)
      const z = pos[2];
      if (this.launching) {
        // near the ground the kite moves along its heading at least this fast
        // (from rest the flow meets the wing face-on, outside the ROM)
        const hL = unit(perp(this.h, et));
        const vMin = LAUNCH_SPEED_FACTOR * windSpeed(cmd.windRef, Math.max(z, 1)) + 1;
        const vAlong = dot(this.v[N_SEG], hL);
        if (vAlong < vMin) this.v[N_SEG] = add(this.v[N_SEG], mul(hL, vMin - vAlong));
      }
      const vel = this.v[N_SEG];
      const rho = airDensity(z);
      const vw = this.wind(z);
      const va = sub(vw, vel);
      const vaN = Math.max(norm(va), 0.1);
      const dHat = mul(va, 1 / vaN);                      // drag direction (with the air)
      const e1 = unit(perp(et, dHat));                     // lift at zero roll
      const e2 = cross(dHat, e1);
      // --- angle of attack: the airflow against the wing, whose chord sits at
      //     theta_b(u_p) to its axis (paper Eq. 1, alpha = alpha_b - theta_b). With the
      //     axis along the bridle resultant this is the ROM's pitch equilibrium; when
      //     the kite accelerates the axis lags and the airflow sets alpha.
      const alphaB = Math.atan2(dot(et, dHat), dot(et, e1));
      this.alpha += (alphaB - rom.thetaB(this.up) - this.alpha) * Math.min(1, dt / this.pitchTau);
      const aLo = (((d.rom.validity || {}).angle_of_attack_deg || [-7])[0] - 5) * Math.PI / 180;
      const alphaRom = clamp(this.alpha, aLo, d.rom.params.angle_of_attack_stall + ALPHA_PAST_STALL);
      // heading h (state) and the direction the tangential airflow comes from
      const vaTan = perp(va, et);
      const vaT = norm(vaTan);
      const h = unit(perp(this.h, et));
      const hAir = vaT > 0.05 ? mul(vaTan, -1 / vaT) : h;
      const beta = Math.atan2(dot(cross(h, hAir), et), dot(h, hAir));   // sideslip [rad]
      const en = cross(et, h), enAir = cross(et, hAir);
      const vTau = Math.max(dot(vel, h), 0);                // speed along the heading

      const FgKite = [0, 0, -this.m * G];
      const FgWing = [0, 0, -this.mWing * G];

      // --- aerodynamics ---
      const q = 0.5 * rho * vaN * vaN;
      let [CL, CD] = rom.coefficients(alphaRom, this.up, this.us);
      CL = Math.max(CL, 0);
      if (this.collapsed) { CL = 0; CD = CD_COLLAPSED; }
      const Lmag = q * this.S * CL, Dmag = q * this.S * CD;
      const Fdrag = mul(dHat, Dmag);
      // KCU drag, axis along the tether
      const vaAx = mul(et, dot(va, et)), vaPerp = sub(va, vaAx);
      const k = d.kcu;
      const Fkcu = mul(add(mul(vaAx, k.cd_area_axial * norm(vaAx)), mul(vaPerp, k.cd_area_broadside * norm(vaPerp))), 0.5 * rho);

      // --- turn-rate law: w (v_a + b m v_tau) + b F_g,n + c5 F_g,chi + c6 F_g,r = a v_a^2 u_s ---
      const a = rom.turnGain(this.up, this.us);
      const b = rom.turnInertia(this.up, rho);
      const ds = rom.densityRef / rho;
      const num = a * vaN * vaN * this.us - b * dot(FgKite, en) - ds * (rom.c5 * dot(FgKite, h) + rom.c6 * dot(FgKite, et));
      const w = this.collapsed ? 0 : num / Math.max(vaN + b * this.m * vTau, 1);
      // heading rotation about e_t: the turn law flying, loose weathervaning collapsed
      const omegaH = this.collapsed ? beta / 0.5 : -w;

      // --- roll of the lift that turns the airflow with the heading and
      //     removes sideslip: a_n = omega_air |v_a,tan| (= -w v_tau crosswind) ---
      const omegaAir = omegaH - beta / TAU_SIDESLIP;
      const Fother = add(add(Fdrag, Fkcu), add(FgKite, this.Ftether));
      const A = Lmag * dot(e1, enAir), B = Lmag * dot(e2, enAir);
      const C = this.m * omegaAir * vaT - dot(Fother, enAir);
      const R = Math.hypot(A, B);
      let psi = 0, saturated = false;
      if (R > 1e-6) {
        let s = C / R;
        if (Math.abs(s) > 1) { saturated = true; s = Math.sign(s); }
        const phi0 = Math.atan2(B, A), dpsi = Math.acos(s);
        const wrap = (x) => Math.atan2(Math.sin(x), Math.cos(x));
        const p1 = wrap(phi0 + dpsi), p2 = wrap(phi0 - dpsi);
        psi = Math.abs(p1) < Math.abs(p2) ? p1 : p2;
      }
      const Flift = add(mul(e1, Lmag * Math.cos(psi)), mul(e2, Lmag * Math.sin(psi)));
      const Faero = add(Flift, Fdrag);
      const FkiteExt = add(add(Faero, Fkcu), FgKite);      // everything but the tether
      this.FkcuDrag = Fkcu;

      const Fb = mul(add(Faero, FgWing), -1);              // bridle load on the wing (output)

      // --- tether + kite on substeps ---
      this.reelTether(dt);
      const vBefore = this.v[N_SEG].slice();
      this.simulateTether(dt, FkiteExt);
      const aRaw = mul(sub(this.v[N_SEG], vBefore), 1 / dt);
      this.aKite = add(this.aKite, mul(sub(aRaw, this.aKite), Math.min(1, dt / 0.03)));

      // --- heading: rotate about the (new) tether direction ---
      const etNew = this.axis;
      const hT = unit(perp(h, etNew));
      const ang = omegaH * dt;
      this.h = unit(add(mul(hT, Math.cos(ang)), mul(cross(etNew, hT), Math.sin(ang))));

      this.t += dt;
      const power = this.Tground * this.vWinch;
      this.energy += power * dt;
      this.updateCycle(power, dt);
      this.checkTouchdown(vaN);

      // --- loss of flight ---
      this.slackTime = this.T > SLACK_TENSION ? 0 : this.slackTime + dt;
      this.lowAirspeedTime = vaN < VA_MIN ? (this.lowAirspeedTime || 0) + dt : 0;
      if (!this.collapsed && !this.launching) {
        const aMin = ((d.rom.validity || {}).angle_of_attack_deg || [-7])[0] - 3;
        const reason =
          Math.abs(beta) > SIDESLIP_LIMIT ? "flew out of the window (sideslip)" :
          this.lowAirspeedTime > VA_MIN_TIME ? "no airspeed" :
          this.alpha * 180 / Math.PI < aMin ? "front collapse (alpha too low)" : "";
        if (reason) { this.collapsed = true; this.collapseReason = reason; }
      }

      // --- outputs for HUD / rendering ---
      const posN = this.pos, rN = norm(posN), erN = mul(posN, 1 / rN);
      const v = d.rom.validity || {};
      const aDeg = this.alpha * 180 / Math.PI;
      const aRange = v.angle_of_attack_deg || [-90, 90];
      this.out = {
        t: this.t, height: posN[2], r: rN, L: this.L,
        elevation: Math.asin(clamp(erN[2], -1, 1)) * 180 / Math.PI,
        azimuth: Math.atan2(erN[1], erN[0]) * 180 / Math.PI,
        vTau: norm(perp(this.v[N_SEG], erN)), vr: dot(this.v[N_SEG], erN),
        va: vaN, vw: vw[0], T: this.T, Tground: this.Tground, power, energy: this.energy,
        alphaDeg: aDeg, CL, CD, rollDeg: psi * 180 / Math.PI, turnRate: w,
        Lmin: this.lengthMin(), Lmax: d.tether.length_max,
        winchMode: cmd.winchMode, forceSet: this.forceActive, overspeed: this.vWinch > d.winch.speed_max + 0.05,
        phase: cmd.winchMode === "auto" ? this.phase : null, cycle: this.cycle,
        us: this.us, up: this.up, vWinch: this.vWinch, taut: this.T > SLACK_TENSION, launching: this.launching,
        saturated, crashed: this.crashed, collapsed: this.collapsed, collapseReason: this.collapseReason,
        betaDeg: beta * 180 / Math.PI, sag: this.L - rN,
        alphaValid: aDeg >= aRange[0] && aDeg <= aRange[1],
        stalled: this.alpha > d.rom.params.angle_of_attack_stall,
        overload: this.T > d.tether.force_max,
        va_vec: va, Fbridle: Fb, er: etNew, heading: this.h,
        ...this.breakOut(),
      };
    }

    // ---------- bookkeeping shared by both kite models ----------
    // The drum reels the tether (after a break only the piece below it; none
    // if cut at the drum) and stops at the shortest tether; paid out to the
    // longest, the tether runs off the drum and snaps there. After a break,
    // when the drum came to a stop.
    reelTether(dt) {
      const d = this.data;
      const Lmin = this.broken === null ? this.lengthMin() : this.Lfloor;
      if (this.broken !== 0) this.L = clamp(this.L + this.vWinch * dt, Lmin, d.tether.length_max);
      if (this.broken === null && !this.launching && this.L >= d.tether.length_max && this.vWinch > 0) this.breakTether(0, "max length");
      // the drum stops at the tether-length limits
      if ((this.L >= d.tether.length_max && this.vWinch > 0) || (this.L <= Lmin && this.vWinch < 0)) { this.vWinch = 0; this.vInt = 0; }
      if (this.broken !== null && this.winchStopTime === null && Math.abs(this.vWinch) < 0.05) this.winchStopTime = this.t - this.tBreak;
    }
    // The kite (bridle point) below 1.5 m ends the flight (while launching,
    // resting on the grass, only below 0.2 m); after a break, where and how it
    // came down (airspeed: the model's).
    checkTouchdown(airspeed) {
      if (this.pos[2] < (this.launching ? 0.2 : 1.5)) {
        this.crashed = true;
        if (this.broken !== null) {
          const vk = this.v[N_SEG];
          this.landing = { speed: norm(vk), airspeed, sink: -vk[2], distance: Math.hypot(this.pos[0], this.pos[1]),
                           x: this.pos[0], y: this.pos[1], time: this.t - this.tBreak };
        }
      }
    }
    // the tether-break fields of out
    breakOut() {
      return { broken: this.broken, breakCause: this.breakCause, tripped: this.tripped, sinceBreak: this.broken === null ? null : this.t - this.tBreak,
        winchStopTime: this.winchStopTime, landing: this.landing };
    }

    // ---------- 6dof: the rigid-body kite ----------
    env6dof() {
      return { wind: (pW) => this.wind(pW[2]), rho: airDensity(this.rb.p[2]), g: G, up: this.up, us: this.us, collapsed: this.collapsed,
               surf: this.surf };
    }

    // aircraft: the surface commands (assist or direct), then the servos (first
    // order, rate and deflection limited)
    planeSurfaces(dt) {
      const a = this.plane, cmd = this.cmd, rb = this.rb, co = this.coeffs6, lim = a.surfaces.max;
      let target = cmd.surf;
      if (cmd.assist) {
        const R = rb.R(), pHat = unit(rb.p);
        // nose along the tangential airflow (no sideslip), pitched against the
        // actual inflow (reel-out / -in included: it tilts it)
        const vaPred = sub(rb.v, this.wind(rb.p[2]));
        let vT = perp(vaPred, pHat);
        if (norm(vT) < 1) vT = perp([R[0], R[3], R[6]], pHat);   // slow: the nose's direction
        const x0 = unit(vT), z0 = mul(pHat, -1);
        const pitch = cmd.alphaSet - Math.atan2(dot(vaPred, z0), dot(vaPred, x0));
        const cp = Math.cos(pitch), sp = Math.sin(pitch);
        const x1 = sub(mul(x0, cp), mul(z0, sp)), z1 = add(mul(z0, cp), mul(x0, sp));
        // the roll for the commanded course rate cmd.turn (about the outward
        // radial; > 0: right turn as seen by the pilot) with gravity's share
        // taken out: chi_dot = -(a_lift / v_t) sin(mu) - g e_z.(p x v) / v_t
        // (ap2_path_following.py); 0 = a great circle on the sphere
        const vt = Math.max(norm(perp(rb.v, pHat)), 1), va = Math.max(norm(vaPred), 1);
        const CZ = this.coeffs6.evaluate(cmd.alphaSet, 0, 0, 0, va).CF[2];
        const aLift = 0.5 * airDensity(rb.p[2]) * va * va * a.S * Math.max(-CZ, 0.1) / a.mass;
        const track = norm(perp(rb.v, pHat)) > 1 ? unit(perp(rb.v, pHat)) : x0;
        const chiG = -G * cross(pHat, track)[2] / vt;
        // the turn command eased in over the roll's time (assist.turnTau): a step
        // asked the yaw to turn before the wing had banked (rudder saturated, sideslip)
        const tauT = a.assist.turnTau ?? 0;
        const sinMuMax = a.assist.muMax !== undefined ? Math.sin(a.assist.muMax) : PLANE_SIN_MU_MAX;   // the bank limit
        this.turnF = cmd.turn === null ? 0 : (this.turnF ?? 0) + (cmd.turn - (this.turnF ?? 0)) * (tauT > 0 ? Math.min(dt / tauT, 1) : 1);
        const muCmd = cmd.turn === null ? cmd.mu
          : Math.asin(clamp(-(this.turnF - chiG) * vt / aLift, -sinMuMax, sinMuMax));
        // the bank moves no faster than the aircraft rolls (assist.muRate [rad/s]:
        // MegAWES's ailerons need ~2 s for a reversal)
        const muRate = a.assist.muRate ?? Infinity, mu0 = this.muPrev ?? muCmd;
        const mu = mu0 + clamp(muCmd - mu0, -muRate * dt, muRate * dt);
        this.mu = mu;
        const z2 =add(mul(z1, Math.cos(mu)), mul(cross(x1, z1), Math.sin(mu))), y2 = cross(z2, x1);
        const Rd = [x1[0], y2[0], z2[0], x1[1], y2[1], z2[1], x1[2], y2[2], z2[2]];
        // M = R_d^T R
        const M = new Array(9);
        for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) M[3 * i + j] = Rd[i] * R[j] + Rd[3 + i] * R[3 + j] + Rd[6 + i] * R[6 + j];
        const eR = [0.5 * (M[7] - M[5]), 0.5 * (M[2] - M[6]), 0.5 * (M[3] - M[1])];
        // damp the rate error only: the desired frame turns at the commanded
        // course rate about the radial and drifts over the sphere at v_t / l
        // (damping the whole rate fought every turn: rudder against it, sideslip)
        // the course rate this bank gives (the clipped one, not the command: yawing
        // faster than the aircraft turns is sideslip)
        // the course rate commanded (eased), or with a bank-rate limit the one
        // the present bank gives; measuring the course rate instead dropped the
        // yaw damping in reversals (seeded tests)
        const chiDot = isFinite(muRate) ? chiG - aLift * Math.sin(mu) / vt : this.turnF;
        // ... and rolls at the bank's rate about the flight direction (without it the
        // damping held every reversal back: MegAWES rolled out too late and slipped)
        const muDotRaw = this.muPrev === undefined ? 0 : (mu - this.muPrev) / Math.max(dt, 1e-6);
        this.muPrev = mu;
        this.muDot = (this.muDot ?? 0) + (muDotRaw - (this.muDot ?? 0)) * Math.min(dt / 0.1, 1);
        const omDes = mat3Tvec(R, add(add(mul(pHat, chiDot), mul(cross(pHat, track), vt / Math.max(norm(rb.p), 1))), mul(x1, this.muDot)));
        const omErr = sub(rb.omega, omDes);
        // moment inversion on the present state (last step's loads)
        const inf = this.info6, wn = a.assist.wn, zeta = a.assist.zeta;
        const accDes = [0, 1, 2].map((k) => -wn[k] * wn[k] * eR[k] - 2 * zeta * wn[k] * omErr[k]);
        const om = rb.omega, Mreq = add(mat3vec(rb.I, accDes), cross(om, mat3vec(rb.I, om)));
        const moment = (sv) => {
          const e = co.evaluate(inf.alpha, inf.beta, 0, 0, inf.va, inf.ph, inf.qh, inf.rh, sv).CM;
          return [inf.qS * a.b * e[0], inf.qS * a.c * e[1], inf.qS * a.b * e[2]];
        };
        // per axis the deflection whose moment comes closest to M_req, searched over
        // the whole range on the model (not extrapolated from the slope: an
        // all-moving fin stalls past ~20 deg of sideslip + rudder, and pushing on
        // lost every yaw moment): 16 samples, the linear guess, then refined
        const M0 = moment([0, 0, 0]);
        target = [0, 1, 2].map((k) => {
          const err = (d) => { const sv = [0, 0, 0]; sv[k] = d; return Math.abs(moment(sv)[k] - Mreq[k]); };
          const h = 0.05 * lim[k], sv = [0, 0, 0]; sv[k] = h;
          const B = (moment(sv)[k] - M0[k]) / h;
          const cand = [this.surf[k]];
          if (Math.abs(B) > 1e-9) cand.push(clamp((Mreq[k] - M0[k]) / B, -lim[k], lim[k]));
          for (let i = 0; i <= 16; i++) cand.push(-lim[k] + 2 * lim[k] * i / 16);
          let best = cand[0], eBest = err(best);
          for (const d of cand) { const e = err(d); if (e < eBest - 1e-9 * (1 + eBest)) { best = d; eBest = e; } }
          for (let step = lim[k] / 16; step > lim[k] / 512; step /= 2)
            for (const d of [best - step, best + step]) { const dc = clamp(d, -lim[k], lim[k]), e = err(dc); if (e < eBest) { best = dc; eBest = e; } }
          return best;
        });
        this.eR = eR;
      }
      const tau = 0.05;
      this.surf = this.surf.map((s, k) => {
        const tgt = clamp(target[k], -lim[k], lim[k]);
        return s + clamp((tgt - s) / tau, -a.surfaces.rate[k], a.surfaces.rate[k]) * dt;
      });
    }

    // Start: the bridle point at pos with velocity vKite, body z toward the
    // ground station (along the straight tether), x along the heading, pitched
    // about body y into the pitch equilibrium about the bridle point (aero,
    // gravity, KCU drag; the nearest stable one), omega = 0.
    reset6dof(pos, vKite) {
      const rb = this.rb, er = unit(pos);
      // the wing's up axis along the tether, the nose on the heading (at launch:
      // up -- the leading edge up, the trailing edge to the ground, at the
      // window's centre; lowered below onto the grass)
      const zb = mul(er, -1), xb = unit(perp(this.h, er));
      const yb = cross(zb, xb);
      const R0 = [xb[0], yb[0], zb[0], xb[1], yb[1], zb[1], xb[2], yb[2], zb[2]];
      const place = (th) => {
        const c = Math.cos(th), s = Math.sin(th);
        rb.setState({ R: mat3mul(R0, [c, 0, s, 0, 1, 0, -s, 0, c]), v: vKite, omega: [0, 0, 0] });   // nose up by th
        rb.p = sub(pos, rb.bodyToWorld(rb.rB));
      };
      const moment = (th) => { place(th); const L = rb.loads(this.env6dof()); return L.Mcg[1] - cross(rb.rB, L.Fbody)[1]; };
      // stable roots (dM/dth < 0) on a 2 deg scan, the nearest to th = 0
      let best = null;
      const step = 2 * Math.PI / 180;
      let a = -30 * step, Ma = moment(a);
      for (let b = a + step; b <= 30 * step + 1e-9; b += step) {
        const Mb = moment(b);
        if (Ma > 0 && Mb <= 0) {
          let lo = a, hi = b;
          for (let k = 0; k < 40; k++) { const mid = 0.5 * (lo + hi); if (moment(mid) > 0) lo = mid; else hi = mid; }
          const th = 0.5 * (lo + hi);
          if (best === null || Math.abs(th) < Math.abs(best)) best = th;
        }
        a = b; Ma = Mb;
      }
      place(best ?? 0);
      if (this.launching) {
        // on the ground: the whole kite lowered (or raised) until the trailing
        // edge of the canopy is LAUNCH_TE_CLEARANCE above the grass; the tether
        // straight from the drum to the bridle point, unloaded
        const R = rb.R(), te = sub(this.rb.rCanopy, [0.5 * rb.c, 0, 0]);      // canopy centre -> trailing edge
        const zTE = rb.p[2] + mat3vec(R, te)[2];
        rb.p = add(rb.p, [0, 0, LAUNCH_TE_CLEARANCE - zTE]);
        const bp = rb.bridlePoint();
        this.L = norm(bp);
        for (let i = 0; i <= N_SEG; i++) { this.x[i] = mul(bp, i / N_SEG); this.v[i] = [0, 0, 0]; }
        this.T = 0; this.Tground = 0; this.Tfilt = 0; this.Ftether = [0, 0, 0];
        this.kcuGround = rb.bridlePoint()[2];            // the KCU rests on the grass at this height
      } else this.kcuGround = undefined;
      this.x[N_SEG] = rb.bridlePoint(); this.v[N_SEG] = rb.bridleVelocity();
      this.alphaLowTime = 0; this.alphaHighTime = 0; this.betaOutTime = 0; this.lowAirspeedTime = 0;
      this.info6 = rb.loads(this.env6dof());
    }

    // one step of the rigid-body kite: loads once, then the body and the tether
    // on the substeps (simulateTether), then the same bookkeeping as the ROM
    step6dof(dt) {
      const d = this.data, cmd = this.cmd, rb = this.rb, co = this.coeffs6;
      const R = rb.R();
      // (no launch speed push, unlike the ROM: the kite rests on the grass and
      // is towed up -- simulateTether, step -- which keeps the lines loaded; a
      // forced climb outran its own lift and slackened them)
      if (this.plane) this.planeSurfaces(dt);
      const info = this.info6 = rb.loads(this.env6dof());
      const FaW = mat3vec(R, info.Faero);

      // --- tether + body on substeps ---
      this.reelTether(dt);
      this.simulateTether(dt, null, rb);

      this.t += dt;
      const power = this.Tground * this.vWinch;
      this.energy += power * dt;
      this.updateCycle(power, dt);
      this.checkTouchdown(info.va);

      // --- loss of flight: airspeed and the front collapse. Below the alpha
      //     grid (or the canopy's lift lost) for COLLAPSE_CLAMP_TIME the tethered
      //     kite collapses. The free kite after a break does not: released, it
      //     stalls (little airspeed, alpha through the top of the grid), dives
      //     (below the grid, the canopy load reversed) and settles into a glide
      //     on the tables, steerable; collapsing it there left it uncontrollable
      //     for good (no re-inflation from the KCU-first fall). Above the alpha grid (deep stall) and
      //     past the beta grid (sideslip): warnings only, the loads continue as
      //     a flat plate / blend into drag (RigidKite.loads), nothing runs away.
      //     u_p, u_s, v_a outside the grids: clamped and flagged only.
      const ax = co.axis, nb = ax.beta.length, na = ax.alpha.length;
      this.slackTime = this.T > SLACK_TENSION ? 0 : this.slackTime + dt;
      this.lowAirspeedTime = info.va < VA_MIN ? (this.lowAirspeedTime || 0) + dt : 0;
      this.alphaLowTime = info.alpha < ax.alpha[0] ? (this.alphaLowTime || 0) + dt : 0;
      this.alphaHighTime = info.alpha > ax.alpha[na - 1] ? (this.alphaHighTime || 0) + dt : 0;
      this.betaOutTime = info.beta < ax.beta[0] || info.beta > ax.beta[nb - 1] ? (this.betaOutTime || 0) + dt : 0;
      // front collapse also when the canopy's normal load reverses: its
      // aerodynamic force pushes it onto the bridle (body C_Z > FRONT_COLLAPSE_CZ,
      // FRD) for COLLAPSE_CLAMP_TIME, the bridle unloads and the leading edge folds
      // (inside the beta grid and below the top of the alpha grid only: past
      // them the tables are held at the edge and blended, and say nothing)
      const loadReversed = info.CF ? info.CF[2] > FRONT_COLLAPSE_CZ : false;
      this.negLiftTime = loadReversed && this.betaOutTime === 0 && this.alphaHighTime === 0
        ? (this.negLiftTime || 0) + dt : 0;
      const wa0 = co.data.reference.wing_alpha;
      const alphaWingNow = wa0 ? info.alpha - interpClamped(wa0.u_p, wa0.offset, this.up) : info.alpha;
      if (this.plane) {
        // a rigid wing does not collapse: it stalls, spins or hits the ground
      } else if (!this.collapsed && !this.launching && this.broken === null) {
        // sideslip past the beta grid and a deep (back) stall past the top of
        // the alpha grid are warnings only (out.sideslip, out.deepStall), free
        // kite included: past the grids the loads blend into drag (sideslip) or
        // continue as a flat plate (deep stall), so nothing runs away, and the
        // kite can recover. A kite collapses only on a front collapse (alpha
        // below the grid, or the canopy's lift lost) or with no airspeed.
        const reason =
          this.lowAirspeedTime > VA_MIN_TIME ? "no airspeed" :
          this.alphaLowTime > COLLAPSE_CLAMP_TIME ? "front collapse (alpha too low)" :
          this.negLiftTime > COLLAPSE_CLAMP_TIME ? "front collapse (canopy load reversed)" : "";
        if (reason) { this.collapsed = true; this.collapseReason = reason; this.reinflateTime = 0; }
      } else if (this.collapsed && !this.crashed) {
        // re-inflation: an LEI canopy refills once the flow comes from the front
        // again -- the wing's own alpha back in REINFLATE_ALPHA, with airspeed
        // (tethered: the bridle loaded) -- for REINFLATE_TIME; the tables take over
        const ok = alphaWingNow > REINFLATE_ALPHA[0] && alphaWingNow < REINFLATE_ALPHA[1]
          && info.va > VA_MIN + 2 && (this.broken !== null || this.T > SLACK_TENSION);
        this.reinflateTime = ok ? (this.reinflateTime || 0) + dt : 0;
        if (this.reinflateTime > REINFLATE_TIME) {
          this.collapsed = false; this.collapseReason = ""; this.reinflated = (this.reinflated || 0) + 1;
          this.reinflateTime = 0; this.alphaLowTime = 0; this.negLiftTime = 0; this.lowAirspeedTime = 0;
        }
      }

      // --- outputs (the ROM's fields, plus q, omega and the clamp flags) ---
      const Rn = rb.R();
      const posN = this.pos, rN = norm(posN), erN = mul(posN, 1 / rN), vB = this.v[N_SEG];
      const et = [-Rn[2], -Rn[5], -Rn[8]], ex = [Rn[0], Rn[3], Rn[6]], ey = [Rn[1], Rn[4], Rn[7]];
      const vaVec = mul(info.vaW, -1);                   // the air relative to the kite (CoM)
      const dHat = unit(vaVec), qS = Math.max(info.qS, 1e-9);
      const Dm = dot(FaW, dHat), Lm = norm(sub(FaW, mul(dHat, Dm)));
      const aDeg = info.alpha * 180 / Math.PI;
      // the wing's own angle of attack (the ROM's; its stall angle is on it): the tables'
      // alpha is the rigid body's in the powered trim's frame, and depowering rotates the
      // wing inside the body (u_p 2.5: ~12.5 deg there where the wing flies at ~0 deg)
      const wa = co.data.reference.wing_alpha;
      const alphaWing = wa ? info.alpha - interpClamped(wa.u_p, wa.offset, this.up) : info.alpha;
      const aBox = co.validity.alpha || [ax.alpha[0], ax.alpha[ax.alpha.length - 1]];
      const mWingNodes = ((co.data.rigid_body.mass_breakdown || {}).wing_nodes) ?? this.mWing;
      this.out = {
        t: this.t, height: posN[2], r: rN, L: this.L,
        elevation: Math.asin(clamp(erN[2], -1, 1)) * 180 / Math.PI,
        azimuth: Math.atan2(erN[1], erN[0]) * 180 / Math.PI,
        vTau: norm(perp(vB, erN)), vr: dot(vB, erN),
        va: info.va, vw: this.wind(rb.p[2])[0], T: this.T, Tground: this.Tground, power, energy: this.energy,
        alphaDeg: aDeg, CL: Lm / qS, CD: Dm / qS,
        rollDeg: Math.asin(clamp(dot(ey, erN), -1, 1)) * 180 / Math.PI,   // span axis out of the tangent plane
        turnRate: -dot(rb.bodyToWorld(rb.omega), et),       // yaw rate about the wing's up axis (+: right turn, as the ROM's w)
        Lmin: this.lengthMin(), Lmax: d.tether.length_max,
        winchMode: cmd.winchMode, forceSet: this.forceActive, overspeed: this.vWinch > d.winch.speed_max + 0.05,
        phase: cmd.winchMode === "auto" ? this.phase : null, cycle: this.cycle,
        us: this.us, up: this.up, vWinch: this.vWinch, taut: this.T > SLACK_TENSION, launching: this.launching,
        saturated: false, crashed: this.crashed, collapsed: this.collapsed, collapseReason: this.collapseReason,
        betaDeg: info.beta * 180 / Math.PI, sag: this.L - rN,
        sideslip: this.betaOutTime > 0,                   // past the beta grid (tethered: warning only)
        deepStall: this.alphaHighTime > 0,                // past the top of the alpha grid (warning only)
        reinflated: this.reinflated || 0,                 // collapses recovered so far
        alphaValid: info.alpha >= aBox[0] && info.alpha <= aBox[1] && !(co.alphaMaxData && alphaWing > co.alphaMaxData),
        pastData: !!(co.alphaMaxData && alphaWing > co.alphaMaxData),   // past the aircraft's aero data (tables held flat)
        alphaWingDeg: alphaWing * 180 / Math.PI,
        stalled: co.stallAlpha !== null && alphaWing > (co.stallAlpha ?? d.rom.params.angle_of_attack_stall),
        overload: this.T > d.tether.force_max,
        va_vec: vaVec, Fbridle: mul(add(FaW, [0, 0, -mWingNodes * G]), -1), er: et, heading: unit(perp(ex, et)),
        model: this.model, q: rb.q.slice(), omega: rb.omega.slice(), surf: this.surf ? this.surf.slice() : null,
        clamped: info.clamped, clampedAxes: STATIC_AXES.filter((_, i) => info.staticMask & (1 << i)),
        ...this.breakOut(),
      };
    }

    // XPBD: inner nodes with weight and drag, kite with its own forces,
    // segments that only pull; node 0 pinned at the drum.
    // 6dof: node N is the rigid body's bridle point, not a particle; the top
    // segment is an XPBD rigid-body constraint (RigidKite.solveDistance). After
    // a break the cut segment's constraint is skipped: cut at the top (the weak
    // link), the body flies free and node N only follows its bridle point.
    simulateTether(dt, FkiteExt, rb = null) {
      const N = N_SEG, x = this.x, v = this.v, cut = this.broken;
      const l0 = []; for (let j = 0; j < N; j++) l0.push(this.segLength(j));
      // each node carries half of the segments on either side (the cut one's
      // halves stay with its two ends)
      const mNode = [0]; for (let i = 1; i < N; i++) mNode.push(this.tetherMassPerM * (l0[i - 1] + l0[i]) / 2);
      // segment drag (cross-flow, local wind), half to each end node; fixed over the step
      const Fn = []; for (let i = 0; i <= N; i++) Fn.push([0, 0, 0]);
      for (let j = 0; j < N; j++) {
        if (j === cut) continue;
        const xa = x[j], xb = x[j + 1];
        const seg = sub(xb, xa), len = norm(seg), e = len > 1e-9 ? mul(seg, 1 / len) : [0, 0, 1];
        const mid = mul(add(xa, xb), 0.5), vmid = mul(add(v[j], v[j + 1]), 0.5);
        const vaS = perp(sub(this.wind(mid[2]), vmid), e);
        const f = mul(vaS, 0.5 * airDensity(mid[2]) * CD_TETHER * this.data.tether.diameter * l0[j] * norm(vaS));
        Fn[j] = add(Fn[j], mul(f, 0.5)); Fn[j + 1] = add(Fn[j + 1], mul(f, 0.5));
      }
      // ROM: node N is the kite with the top half-segment; 6dof: the body (no particle mass)
      const mKite = this.m + this.tetherMassPerM * l0[N - 1] / 2;
      const invM = [0]; for (let i = 1; i < N; i++) invM.push(1 / mNode[i]); invM.push(rb ? 0 : 1 / mKite);
      const acc = [[0, 0, 0]];
      for (let i = 1; i <= N; i++) {
        const F = i === N ? (rb ? [0, 0, 0] : add(FkiteExt, Fn[N])) : add(Fn[i], [0, 0, -mNode[i] * G]);
        acc.push(mul(F, invM[i]));
      }
      // the top half-segment's drag, at the bridle point (none once the top segment is cut)
      if (rb && cut !== N - 1) rb.addBridleForce(Fn[N]);
      const nFree = rb ? N - 1 : N;                        // particles integrated here
      const hs = dt / SUBSTEPS;
      const alphaT = l0.map((l) => (l / this.EA) / (hs * hs));   // XPBD compliance / h^2
      let fTop = [0, 0, 0], tBot = 0;
      const lam = new Float64Array(N);
      for (let s = 0; s < SUBSTEPS; s++) {
        const prev = x.map((p) => p.slice());
        for (let i = 1; i <= nFree; i++) {
          v[i] = add(v[i], mul(acc[i], hs));
          x[i] = add(x[i], mul(v[i], hs));
        }
        if (rb) { rb.integrate(hs); x[N] = rb.bridlePoint(); }
        lam.fill(0);
        for (let it = 0; it < ITERATIONS; it++) {
          const down = it % 2 === 0;   // alternate sweep direction
          for (let jj = 0; jj < N; jj++) {
            const j = down ? N - 1 - jj : jj;
            if (j === cut) continue;                         // broken
            const ia = j, ib = j + 1;
            if (rb && ib === N) {
              const dl = rb.solveDistance(x[ia], invM[ia], l0[j], lam[j], alphaT[j], true);
              if (dl !== 0) { lam[j] += dl; x[ia] = sub(x[ia], mul(rb.nC, dl * invM[ia])); x[N] = rb.bridlePoint(); }
              continue;
            }
            const dvec = sub(x[ib], x[ia]), len = norm(dvec);
            if (len < 1e-9) continue;
            const Cc = len - l0[j];
            if (Cc <= 0 && lam[j] === 0) continue;           // rope: no push
            const n = mul(dvec, 1 / len);
            let dl = (-Cc - alphaT[j] * lam[j]) / (invM[ia] + invM[ib] + alphaT[j]);
            if (lam[j] + dl > 0) dl = -lam[j];               // tension only (lambda <= 0)
            lam[j] += dl;
            x[ia] = sub(x[ia], mul(n, dl * invM[ia]));
            x[ib] = add(x[ib], mul(n, dl * invM[ib]));
          }
        }
        // ground: the line lies on the grass
        for (let i = 1; i < N; i++) if (x[i][2] < 0.02) x[i][2] = 0.02;
        // launching: the KCU rests on the grass (the bridle point no lower than
        // its start), so the canopy fills and loads the lines before it lifts off
        if (rb && this.launching && this.kcuGround !== undefined) { rb.solveGround(this.kcuGround); x[N] = rb.bridlePoint(); }
        for (let i = 1; i <= nFree; i++) v[i] = mul(sub(x[i], prev[i]), 1 / hs);
        if (rb) { rb.updateVelocities(hs); x[N] = rb.bridlePoint(); v[N] = rb.bridleVelocity(); }
        // on the grass: Coulomb friction on the line's weight (sticks when
        // slow; a line dragged along the ground slides instead of anchoring)
        const dvFric = MU_GROUND * G * hs;
        for (let i = 1; i < N; i++) if (x[i][2] <= 0.02) {
          const vh = Math.hypot(v[i][0], v[i][1]), f = vh > dvFric ? 1 - dvFric / vh : 0;
          v[i] = [v[i][0] * f, v[i][1] * f, Math.max(v[i][2], 0)];
        }
        // tensions: -lambda / h^2 along the segment
        const nTop = unit(sub(x[N - 1], x[N]));
        fTop = add(fTop, mul(nTop, -lam[N - 1] / (hs * hs)));
        tBot += -lam[0] / (hs * hs);
      }
      this.Ftether = mul(fTop, 1 / SUBSTEPS);
      this.T = norm(this.Ftether);
      this.Tground = tBot / SUBSTEPS;
      this.Tfilt += (this.Tground - this.Tfilt) * Math.min(1, dt / WINCH_TENSION_FILTER);
    }
  }


  globalThis.KitePhysics = { interp, KiteSim, makeRom, windSpeed, airDensity, N_SEG, vec: { add, sub, mul, dot, cross, norm, unit },
    makeCoeffs6dof, makeCoeffsAP2, makeCoeffsMegAWES, makePlaneCoeffs, trimElevator, RigidKite, AD_TO_WORLD, SUBSTEPS, ITERATIONS,
    mat: { mat3vec, mat3Tvec, mat3mul, mat3inv, quatMul, quatToMat, matToQuat, quatNormalize } };
})();
