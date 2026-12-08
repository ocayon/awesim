// Ampyx AP2 rigid wing (experimental, ?kite=ap2): the public reference model of
// Malz, Koenemann, Sieberling, Gros, "A reference model for airborne wind
// energy systems for optimization and control", Renewable Energy 140 (2019),
// Tables 1-2, as in awes-dynamics data/system_AP2_config.yaml.
// Body axes FRD (x forward, y starboard, z down), the tether at the CoM.
// Every coefficient entry is an alpha polynomial [c2, c1, c0] (alpha in rad):
//   C = C_0(a) + C_beta(a) beta + C_p(a) p_hat + C_q(a) q_hat + C_r(a) r_hat
//       + C_da(a) da + C_de(a) de + C_dr(a) dr,
//   p_hat = b p / 2 v_a, q_hat = c q / 2 v_a, r_hat = b r / 2 v_a (Eqs. 15-19).
globalThis.AP2_DATA = {
  model: "ap2", aero: "malz2019",
  name: "Ampyx AP2 (Malz et al. 2019 reference model)",
  source: "Malz, Koenemann, Sieberling, Gros, Renewable Energy 140 (2019), Tables 1-2",
  mass: 36.8,                                  // [kg]
  inertia: [[25.0, 0.0, -0.47], [0.0, 32.0, 0.0], [-0.47, 0.0, 56.0]],   // [kg m^2] about the CoM, FRD
  S: 3.0, b: 5.5, c: 0.55,                     // [m^2], [m], [m]
  // Tether: Table 1 (polyethylene, Sec. 3.1.1). Neither Malz 2019 nor Licitra et
  // al. 2019 (Optim Control Appl Meth 40) specify the ground station; the values
  // below are read off the flown pumping cycle (Malz Figs. 3, 8, 9: reel-out up to
  // ~10 m/s at 1.5-2.2 kN, reel-in down to ~-13 m/s at 0.1-0.3 kN, ~140 m stroke
  // at ~400 m, elevation ~28 deg) or estimated (marked "est.").
  tether: { diameter: 0.0025, linear_density: 0.0046,
            force_max: 3000,      // [N] est.: the "30 kW system" at the 10 m/s reel-out
            length_min: 0, length_max: 500 },   // [m] est.: above the flown ~450 m
  winch: { speed_min: -13, speed_max: 10,      // [m/s] Fig. 8 (reel-in, reel-out peaks)
           drive_speed_max: 11,                 // [m/s] est.: a little margin above speed_max
           acceleration_max: 10,                // [m/s^2] est.: Fig. 8, ~13 m/s within ~1.5 s at the switch
           inertia_mass: 100,                   // [kg] est. (drum + generator inertia at the tether)
           // force loops (below the reel-out floor, at the rating, reel-in at force):
           // as stiff as the flown reel-out line, 1 m/s per 110 N (est.)
           force_gain: 110, integral_time: 0.5 },   // [N/(m/s)], [s]
  // automatic winch (not an optimum: none is known for the AP2). Reel-out: the
  // flown cycle's line (Fig. 8: 2.5 m/s at 1.2 kN ... 9-10 m/s at 1.9-2.2 kN),
  // v = (T - 900 N) / 110 N s/m; below its 0.9 kN floor the drum reels in to hold
  // it (climbing kite). Reel-in at the flown ~8 m/s (V: at its ~0.2 kN instead),
  // between Figs. 3/8's lengths (est.)
  pump: { lineOut: [900, 110], forceMin: 900, forceReelIn: 200, forceIn: 200, speedIn: 8, inMode: "speed",
          lengthIn: 300, lengthOut: 440, scaleOut: 1, scaleIn: 1 },
  start: { tetherLength: 320, elevationDeg: 28, speed: 25 },   // Fig. 3
  // surface limits [rad] and rates [rad/s] (awes-dynamics AP2 controllers): aileron, elevator, rudder
  surfaces: { max: [20, 30, 30].map((d) => d * Math.PI / 180), rate: [2, 2, 2] },
  // AWESim's attitude assist (Easy): alpha_set on the reel-out and the reel-in (Fig. 6:
  // about 5-7 deg and -3...0 deg), the attitude loop's bandwidths (roll, pitch, yaw)
  // [rad/s] and damping, the turn rate the arrow keys command [rad/s]
  assist: { alphaOut: 6 * Math.PI / 180, alphaIn: -2 * Math.PI / 180, wn: [6, 5, 3], zeta: 0.7, turnRate: 1.2 },
  coefficients: {
    CX: { "0": [2.5549, 0.4784, -0.0293], q: [0.0, 4.4124, -0.6029], de: [0.0, 0.1115, -0.0106] },
    CY: { beta: [0.0936, -0.0299, -0.1855], p: [0.0496, -0.0140, -0.1022], r: [0.0, 0.1368, 0.1694],
          da: [0.0579, -0.0024, -0.0514], dr: [-0.1036, 0.0268, 0.10325] },
    CZ: { "0": [5.7736, -5.0676, -0.5526], q: [6.1486, 0.1251, -7.5560], de: [0.2923, -0.0013, -0.315] },
    Cl: { beta: [0.0312, -0.0003, -0.0630], p: [0.2813, -0.0247, -0.5632], r: [0.0, 0.6448, 0.1811],
          da: [0.2383, -0.0087, -0.2489], dr: [0.0, -0.0013, 0.00436] },
    Cm: { "0": [0.0, -0.6027, -0.0307], q: [5.2885, -0.0026, -11.3022], de: [0.9974, -0.0061, -1.0427],
          dr: [0.0, 0.0, -0.0015] },
    Cn: { beta: [0.0, -0.0849, 0.0577], p: [0.0, -0.9137, -0.0565], r: [0.02570, 0.0290, -0.0553],
          da: [0.0, -0.1147, 0.01903], dr: [0.04089, -0.0117, -0.0404] },
  },
};
