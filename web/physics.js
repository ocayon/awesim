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
//
// Per step:
//  * apparent wind v_a = v_w(z) - v_kite; ROM C_L, C_D at (alpha, u_p, u_s);
//  * alpha from the bridle pitch (paper Eq. 1, alpha = alpha_b - theta_b(u_p)),
//    alpha_b from the bridle resultant (lift + drag + wing weight), relaxed
//    with a short pitch time constant;
//  * turn rate w from the ROM turn-rate law; the lift's roll about v_a is
//    whatever gives the lateral force that turn needs, capped by the lift;
//  * kite and tether nodes integrated together, tether constraints by XPBD.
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
  // Ground station, automatic winch (generic controllers, no drivetrain model):
  //  * reel-out: force-speed curve v = sqrt(T_ground / k): the kite pulls
  //    harder, the drum pays out faster. T ~ v^2 is the shape of the
  //    constant-wind optimum (reel-out at a third of the wind speed);
  //  * reel-in: a PI controller holds the tension at F_in.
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
  // Easy: in overspeed the KCU depowers (a PI controller on the drum speed,
  // not physics; the optimum keeps within the envelope by its path and depower).
  const OVERSPEED_DEPOWER_P = 0.3;        // [m of power tape per m/s above the top reel-out speed]
  const OVERSPEED_DEPOWER_I = 0.4;        // [m per (m/s) s] integral action
  const OVERSPEED_DEPOWER_LEAK = 4;       // [s] the integral relaxes once well below the limit
  const OVERLOAD_AS_SPEED = 1000;         // [N per m/s] tension above the rating counts as this much overspeed
  // Without an optimum table: a guessed T ~ v^2 curve and fixed setpoints.
  const PUMP_DEFAULTS = { curveK: 6000 / 3.5 ** 2, forceIn: 2500, upOut: 1.95, upIn: 2.6,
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
  const TETHER_MIN = 20;                  // [m] the drum stops reeling in here
  const LAUNCH_TETHER = 100;              // [m] tether out at launch
  const LAUNCH_HEIGHT = 2;                // [m] KCU height at launch
  const LAUNCH_PULL_SPEED = -2;           // [m/s] the winch pulls the kite off the ground ...
  const LAUNCH_PULL_TIME = 1.5;           // [s] ... for this long
  const LAUNCH_SPEED_FACTOR = 0.6;        // minimum speed near the ground: x local wind, + 1 m/s
  const LAUNCH_CLEAR = 12;                // [m] the launch ends above this height ...
  const LAUNCH_MAX_TIME = 10;             // [s] ... or after this long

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
      this.reset(opts);
    }

    reset(opts = {}) {
      // launch: KCU 2 m above the grass at the window centre, at rest, nose up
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
        pump: { ...PUMP_DEFAULTS, ...(prev.pump || {}) } };
      this.Tfilt = this.Tground;
      this.vInt = 0;
      this.upOver = 0;                                // Easy: overspeed depower (integral)
      this.phase = "out";                             // pumping phase (auto winch)
      this.cycle = { phase: null, open: false, tStart: 0, eStart: 0, Lstart: 0, Lpeak: 0, eOut: 0, eIn: 0,
        last: null, count: 0, closed: 0, energyValid: 0, validTime: 0, bestPower: 0 };
      this.gust = 0;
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

    // Pumping (auto winch): switch phase and (de)power the kite.
    setPhase(phase) {
      this.upOver = 0;
      if (phase === this.phase) return;
      this.phase = phase;
      this.cmd.up = phase === "out" ? this.cmd.pump.upOut : this.cmd.pump.upIn;
      this.vInt = this.vWinch;
    }
    // the auto winch's first reel-out, after the launch (preparation, not a cycle)
    startReelOut() {
      this.phase = "in"; this.setPhase("out");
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
      if (this.launching) return;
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

    wind(z) { return [windSpeed(this.cmd.windRef, z) + this.gust, 0, 0]; }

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
      this.forceActive = null;
      if (!this.launching && cmd.winchMode === "auto") {
        const pc = cmd.pump;
        if (pc.autoSwitch) {
          if (this.phase === "out" && this.L >= pc.lengthOut) this.setPhase("in");
          else if (this.phase === "in" && this.L <= pc.lengthIn) this.setPhase("out");
        }
        const opt = this.optimum, cap = d.tether.force_max;
        if (opt) {
          // phase lengths and depower of the optimum at the set wind
          pc.lengthIn = opt.at("length_min", cmd.windRef); pc.lengthOut = opt.at("length_max", cmd.windRef);
          pc.upOut = opt.at("reel_out_depower", cmd.windRef); pc.upIn = opt.at("reel_in_depower", cmd.windRef);
          pc.curveK = opt.curveK(cmd.windRef); pc.forceIn = opt.forceIn(cmd.windRef);
        }
        if (this.phase === "out") {
          // the curve (W/S scale its tension); the rating is the drive's torque limit below
          const Tc = this.Tfilt / pc.scaleOut, fit = opt && opt.fit ? opt.fit(cmd.windRef) : null;
          let vCurve;
          if (fit && fit[0] > 0) {
            vCurve = clamp(fit[0] * Tc + fit[1], 0, d.winch.speed_max);
            this.forceActive = Math.min((vCurve - fit[1]) / fit[0] * pc.scaleOut, cap);
          } else {
            vCurve = Math.sqrt(Math.max(Tc, 0) / pc.curveK);
            this.forceActive = Math.min(pc.curveK * vCurve * vCurve * pc.scaleOut, cap);
          }
          vSet = this.t < this.holdUntil ? this.vWinch : vCurve;
          this.vInt = this.vWinch;
          // in overspeed or overload the KCU depowers what the drive cannot take (PI)
          const over = Math.max(this.vWinch - d.winch.speed_max, (this.Tfilt - cap) / OVERLOAD_AS_SPEED);
          if (over > -0.3) this.upOver = clamp(this.upOver + OVERSPEED_DEPOWER_I * over * dt, 0, 1);
          else this.upOver *= 1 - dt / OVERSPEED_DEPOWER_LEAK;
          cmd.up = clamp(pc.upOut + OVERSPEED_DEPOWER_P * Math.max(over, 0) + this.upOver, pc.upOut, d.controls.depower_range[1]);
        } else {
          cmd.up = pc.upIn;
          this.forceActive = pc.forceIn * pc.scaleIn;
          const err = (this.Tfilt - this.forceActive) / WINCH_FORCE_GAIN;
          // integrator clamped to the envelope (no wind-up)
          this.vInt = clamp(this.vInt + err / WINCH_INTEGRAL_TIME * dt, d.winch.speed_min - err, d.winch.speed_max - err);
          vSet = this.vInt + err;
        }
      }
      // the drum: tracks the command within the drive's torque limit
      const vWinchCmd = clamp(vSet, d.winch.speed_min, d.winch.speed_max);
      const mDrum = d.winch.inertia_mass ?? 300, Fmax = d.tether.force_max, accMax = d.winch.acceleration_max;
      const aCmd = clamp((vWinchCmd - this.vWinch) / dt, -accMax, accMax);
      const Fdrive = this.Tground - mDrum * aCmd;          // drive force for aCmd at the tether (m dv/dt = T - F)
      const aDrum = Fdrive > Fmax ? (this.Tground - Fmax) / mDrum : Fdrive < -Fmax ? (this.Tground + Fmax) / mDrum : aCmd;
      this.vWinch = clamp(this.vWinch + aDrum * dt, d.winch.speed_min, V_DRIVE_MAX);
      this.driveSaturated = Fdrive > Fmax;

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
      // gusts: Ornstein-Uhlenbeck, ~10 % turbulence, 3 s correlation
      const sigma = (cmd.turbulence ?? 0.1) * cmd.windRef, tauG = 3;
      this.gust += -this.gust / tauG * dt + sigma * Math.sqrt(2 * dt / tauG) * gaussian();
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
      this.L = clamp(this.L + this.vWinch * dt, TETHER_MIN, d.tether.length_max);
      // the drum stops at the tether-length limits
      if ((this.L >= d.tether.length_max && this.vWinch > 0) || (this.L <= TETHER_MIN && this.vWinch < 0)) { this.vWinch = 0; this.vInt = 0; }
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
      if (this.pos[2] < 1.5) this.crashed = true;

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
        Lmin: TETHER_MIN, Lmax: d.tether.length_max,
        winchMode: cmd.winchMode, forceSet: this.forceActive, overspeed: this.vWinch > d.winch.speed_max + 0.05,
        phase: cmd.winchMode === "auto" ? this.phase : null, cycle: this.cycle,
        us: this.us, up: this.up, vWinch: this.vWinch, taut: this.T > SLACK_TENSION, launching: this.launching,
        saturated, crashed: this.crashed, collapsed: this.collapsed, collapseReason: this.collapseReason,
        betaDeg: beta * 180 / Math.PI, sag: this.L - rN,
        alphaValid: aDeg >= aRange[0] && aDeg <= aRange[1],
        stalled: this.alpha > d.rom.params.angle_of_attack_stall,
        overload: this.T > d.tether.force_max,
        va_vec: va, Fbridle: Fb, er: etNew, heading: this.h,
      };
    }

    // XPBD: inner nodes with weight and drag, kite with its own forces,
    // segments that only pull; node 0 pinned at the drum.
    simulateTether(dt, FkiteExt) {
      const N = N_SEG, x = this.x, v = this.v;
      const l0 = this.L / N;
      const mNode = this.tetherMassPerM * l0;
      // segment drag (cross-flow, local wind), half to each end node; fixed over the step
      const Fn = []; for (let i = 0; i <= N; i++) Fn.push([0, 0, 0]);
      for (let j = 0; j < N; j++) {
        const xa = x[j], xb = x[j + 1];
        const seg = sub(xb, xa), len = norm(seg), e = len > 1e-9 ? mul(seg, 1 / len) : [0, 0, 1];
        const mid = mul(add(xa, xb), 0.5), vmid = mul(add(v[j], v[j + 1]), 0.5);
        const vaS = perp(sub(this.wind(mid[2]), vmid), e);
        const f = mul(vaS, 0.5 * airDensity(mid[2]) * CD_TETHER * this.data.tether.diameter * l0 * norm(vaS));
        Fn[j] = add(Fn[j], mul(f, 0.5)); Fn[j + 1] = add(Fn[j + 1], mul(f, 0.5));
      }
      const mKite = this.m + mNode / 2;
      const invM = [0]; for (let i = 1; i < N; i++) invM.push(1 / mNode); invM.push(1 / mKite);
      const acc = [[0, 0, 0]];
      for (let i = 1; i <= N; i++) {
        const F = i === N ? add(FkiteExt, Fn[N]) : add(Fn[i], [0, 0, -mNode * G]);
        acc.push(mul(F, invM[i]));
      }
      const hs = dt / SUBSTEPS;
      const alphaT = (l0 / this.EA) / (hs * hs);           // XPBD compliance / h^2
      let fTop = [0, 0, 0], tBot = 0;
      const lam = new Float64Array(N);
      for (let s = 0; s < SUBSTEPS; s++) {
        const prev = x.map((p) => p.slice());
        for (let i = 1; i <= N; i++) {
          v[i] = add(v[i], mul(acc[i], hs));
          x[i] = add(x[i], mul(v[i], hs));
        }
        lam.fill(0);
        for (let it = 0; it < ITERATIONS; it++) {
          const down = it % 2 === 0;   // alternate sweep direction
          for (let jj = 0; jj < N; jj++) {
            const j = down ? N - 1 - jj : jj;
            const ia = j, ib = j + 1;
            const dvec = sub(x[ib], x[ia]), len = norm(dvec);
            if (len < 1e-9) continue;
            const Cc = len - l0;
            if (Cc <= 0 && lam[j] === 0) continue;           // rope: no push
            const n = mul(dvec, 1 / len);
            let dl = (-Cc - alphaT * lam[j]) / (invM[ia] + invM[ib] + alphaT);
            if (lam[j] + dl > 0) dl = -lam[j];               // tension only (lambda <= 0)
            lam[j] += dl;
            x[ia] = sub(x[ia], mul(n, dl * invM[ia]));
            x[ib] = add(x[ib], mul(n, dl * invM[ib]));
          }
        }
        // ground: the line lies on the grass
        for (let i = 1; i < N; i++) if (x[i][2] < 0.02) x[i][2] = 0.02;
        for (let i = 1; i <= N; i++) v[i] = mul(sub(x[i], prev[i]), 1 / hs);
        for (let i = 1; i < N; i++) if (x[i][2] <= 0.02) v[i] = [0, 0, Math.max(v[i][2], 0)];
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

  let spare = null;
  function gaussian() {
    if (spare !== null) { const s = spare; spare = null; return s; }
    let u, v, s;
    do { u = Math.random() * 2 - 1; v = Math.random() * 2 - 1; s = u * u + v * v; } while (s >= 1 || s === 0);
    const f = Math.sqrt(-2 * Math.log(s) / s);
    spare = v * f; return u * f;
  }

  globalThis.KitePhysics = { interp, KiteSim, makeRom, windSpeed, airDensity, N_SEG, vec: { add, sub, mul, dot, cross, norm, unit } };
})();
