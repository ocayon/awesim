# AWESim: methods and sources

AWESim is a game, but it should be possible to trace every model in it. For each
model, this document gives three things:

- **Source:** where the method comes from (paper, repository, file).
- **Ported:** what AWESim takes from that source unchanged.
- **AWESim's choices:** what AWESim estimated or invented, with no source behind it.

The code points the same way: comments in `web/physics.js`, `web/autopilot.js` and
`web/kites/*.js`, and `est.` marks in the data files. The changelog records when each
choice was made.

One source is **not public**: awes-dynamics, the TU Delft repository that holds the
V3 path-following controller and the AP2 controllers AWESim draws on. The parts AWESim
uses are therefore written out in full below (Autopilot, Attitude assist).

Public sources:

| Short name | Reference |
|---|---|
| AWETrim | O. Cayon, AWETrim (TU Delft, Apache-2.0), [github.com/awegroup/AWETrim](https://github.com/awegroup/AWETrim) |
| ROM paper | O. Cayon, V. van Deursen, R. Schmehl, *Translational dynamics of bridled kites: a reduced-order model in the course reference frame*, Wind Energ. Sci. 11, 1097–1121, 2026, [doi:10.5194/wes-11-1097-2026](https://doi.org/10.5194/wes-11-1097-2026) |
| ROM identification | AWETrim [`docs/identification/rom_aerostructural.pdf`](https://github.com/awegroup/AWETrim/blob/main/docs/identification/rom_aerostructural.pdf) |
| 6-DOF coefficients | AWETrim [`docs/identification/kite_6dof_coefficients.md`](https://github.com/awegroup/AWETrim/blob/develop/docs/identification/kite_6dof_coefficients.md) (branch `develop`) |
| Cycle optimisation | AWETrim [`docs/cycle_optimisation/cycle_optimisation.pdf`](https://github.com/awegroup/AWETrim/blob/main/docs/cycle_optimisation/cycle_optimisation.pdf) |
| Malz 2019 | E. Malz, J. Koenemann, S. Sieberling, S. Gros, *A reference model for airborne wind energy systems for optimization and control*, Renewable Energy 140, 2019 |
| MegAWES | D. Eijkelhof et al., MegAWES (TU Delft, Apache-2.0), [github.com/awegroup/MegAWES](https://github.com/awegroup/MegAWES), branch `newVersion`; D. Eijkelhof, S. Rapp, U. Fasel, M. Gaunaa, R. Schmehl, J. Phys.: Conf. Ser. 1618 032020, 2020, [doi:10.1088/1742-6596/1618/3/032020](https://doi.org/10.1088/1742-6596/1618/3/032020) |
| Fechner 2016 | U. Fechner, *A Methodology for the Design of Kite-Power Control Systems*, PhD thesis, TU Delft, 2016 |
| Müller 2020 | M. Müller, M. Macklin, N. Chentanez, S. Jeschke, T.-Y. Kim, *Detailed rigid body simulation with extended position based dynamics*, Computer Graphics Forum 39(8), 2020 |

## Frames and time step

- **Frames.** The world frame has x downwind, y to the pilot's left, z up, and the
  ground station at the origin. The kites' body axes are FRD.
- **Time step.** The game steps at 1/240 s. The tether runs 10 substeps per step with
  2 constraint sweeps each (`SUBSTEPS`, `ITERATIONS`).
- **AWESim's choices:** the step, substep and sweep counts were chosen for stability
  at the stiffest tether; they come from no source.

## Atmosphere and wind

- **Ported** from AWETrim's cycle wind profile (`cycle_profile.yaml`, exported into
  `web/kites/v3.js`): the log–power ("explog") profile set by its speed at 6 m, and the
  isothermal air density ρ = 1.225 e^(−z/8550) (`profile_laws.air_density`).
- **AWESim's choices:** the wind is steady and along x. There is no turbulence and no
  gusts: v1.2.2 removed an undocumented gust model, and none will return until a
  documented one replaces it.

## Tether

- **Model:** 20 lumped-mass segments, solved with XPBD distance constraints; the
  segments only pull.
  - Each inner node carries one segment's mass and weight, plus half the cross-flow
    drag of the two segments beside it, evaluated in the local wind.
  - Ropes are stiff, EA from E = 132 GPa (AWETrim's value; MegAWES uses its own 116 GPa).
  - The top segment pulls on the kite's bridle point through an XPBD rigid-body
    constraint (Müller 2020, generalised inverse mass).
- **Source:** XPBD as in Müller 2020. Tether diameter, density and rating come from
  each kite's data.
- **AWESim's choices:**
  - cross-flow drag coefficient C_d = 1.1;
  - friction on the grass μ = 0.5 (a guess);
  - slack below 30 N;
  - the segment and substep counts.

## Ground station

- **Model:** a speed-controlled drum, torque-limited at the tether rating. The drum
  and drive inertia are lumped at the tether (`winch.inertia_mass`).
  - Below the rating the drum tracks its command within the speed and acceleration
    envelope.
  - At the rating, m dv/dt = T − F_max: the drum is pulled faster than commanded, up to
    the drive's top speed.
- **Source:**
  - V3: TU Delft GS1 drivetrain inertia, 300.7 kg at the tether (Fechner 2016,
    Tab. 4.1, as AWETrim's `system.yaml` documents it). Speed and acceleration
    limits: `system.yaml`.
  - No drivetrain losses are modelled.
- **Automatic winch:**
  - Reel-out: three force regions.
    - Below F_min the drum reels in to hold F_min (PI).
    - Above it, the force–speed line built from AWETrim's optimal cycles: per wind, the
      mean reel-out speed and tension.
    - At the rating it holds the rating.
  - Reel-in: constant force (F_min, or a setpoint from outside) or constant speed (the
    optimum's mean).
- **AWESim's choices:**
  - the PI gains (1 m/s per kN, integral time 1.5 s);
  - the 0.1 s tension filter;
  - the 0.97 × rating threshold for "at the cap";
  - the auto-depower PI in overspeed (Easy);
  - the drive's 8 m/s top speed.

## LEI-V3 kite, rigid body (default, `?model=6dof`)

- **Model:** wing, bridle and KCU as one rigid body (6 DOF, quaternion attitude, no
  added mass), loaded by AWETrim's force and moment tables, the KCU's drag, gravity
  and the tether at the bridle point.
- **Source:** the 6-DOF coefficients doc.
  - The tables were identified from the aerostructural sweep only (VSM on the deformed
    wireframe kite, frozen-shape perturbations), with no flight data.
  - The stability derivatives follow the style of Malz 2019.
  - The tables are AWETrim's identification of 2026-12-13
    (`results/LEI-V3-KITE/identification/wireframe/rom_6dof/kite_6dof_coeffs.json`,
    AWETrim b77d6ed), with its trim correction (a smooth increment on the u_p / u_s
    nodes fitted to the residual at the sweep's 421 trims), re-massed to `system.yaml`
    (8.4 kg KCU) by AWETrim's `examples/3_rom_identification/remass_6dof_coefficients.py`.
    The file is awes-dynamics' `data/v3_kite_6dof_coeffs_system.json`, the one its shared
    test cases are built on. `&rigid=flown2019` flies the same tables with the 2019
    flights' 22 kg KCU.
  - KCU drag areas: AWETrim's `kcu_drag`.
- **AWESim's choices:**
  - **outside the tables:**
    - past the top of the α grid, a blend to a flat plate over 10°;
    - past the β grid, a blend to tumbling drag over 10°;
    - the HUD flags both: their flight is qualitative;
  - **collapse and recovery:**
    - front collapse when the body C_Z stops pulling on the bridle
      (C_Z > 0.05 for 0.25 s);
    - collapsed canopy: C_D = 0.8 tumbling drag and rate damping −0.5;
    - re-inflation when α is within −2…12° with airspeed for 1 s;
  - **launch:** tow tension 500 N, the pull schedule and the 100 m of line out.

## LEI-V3 kite, reduced-order (`?model=rom`)

- **Model:** AWETrim's ROM on a point mass (wing + KCU).
  - Lift and drag polynomials in (α, u_p, u_s).
  - Bridle pitch law α = α_b − θ_b(u_p) (ROM paper, Eq. 1).
  - Turn-rate law:
    ω (v_a + b m v_τ) + b F_g·e_n + (ρ₀/ρ)(c₅ F_g·h + c₆ F_g·e_t) = a v_a² u_s.
- **Source:** the ROM paper and the ROM identification doc. The coefficients come from
  `rom_config_aerostructural.yaml`, exported by `export_kite_data.py`.
- **AWESim's choices:**
  - the wing's up axis as a bridle pendulum toward the resultant on the bridle point
    (10.35 m from `system.yaml`), with a short pitch relaxation;
  - the lift's roll is whatever gives the turn its lateral force, removing sideslip
    with τ = 0.25 s while the lift allows;
  - collapse past 60° sideslip, or below 3 m/s airspeed for 1 s (no recovery);
  - the HUD's stall flag at the ROM's `angle_of_attack_stall`.

## Kite shape (visual only)

The deformed wing and bridle come from AWETrim's identification sweep (wireframe
states at 6 m/s wind, 1–12 kN), on a grid of 6 power tapes × 6 steering
half-differences. The game interpolates them over the depower and steering. They do
not affect the physics.

## Optimum (the ghost)

AWETrim's quasi-steady full-cycle trajectory optimisation (cycle optimisation doc),
4–12 m/s:

- free reeling speed within the winch envelope and the tension band;
- the current ROM;
- the cycle wind profile.

Only the optimal trajectories are exported: position, tension, depower and the phase,
every 0.25 s. The optimum is quasi-steady and the game is dynamic, so the optimum is a
ceiling, not a target the game can match exactly.

## Autopilot (V3, `?mode=auto`)

The V3 flies the optimum's cycle by itself. awes-dynamics' controller is not public,
so the whole method is given here; the code is `web/autopilot.js`.

**Reference.** The optimum's positions, projected on the unit sphere, give per point:

- q, the point on the sphere;
- t̂, the travel tangent;
- n̂ = q × t̂;
- κ, the geodesic curvature (positive turning toward n̂);
- v_t, the tangential speed, and l, the tether length.

**Errors on the sphere** (angles only, not the kite's distance). With p̂ the kite's
direction and v_tan its tangential velocity:

    y_e  = asin(p̂ · n̂)                                  (cross-track angle)
    χ_e  = atan2((t̂ × v_tan) · p̂, t̂ · v_tan)            (course error)

The closest path point is tracked along the path. It is searched from 3 points back
to 6 ahead of the last one, so it does not jump branches where the figure-eight
crosses (AWESim's choice).

**Error dynamics and gains**, frozen at each path point. The input u is the course
rate [rad/s]:

    x = [y_e, χ_e, δu],   ẏ_e = (v_t / l) χ_e,   χ̇_e = δu,   δu̇ = (u − δu) / τ

The gain is the LQR K = R⁻¹Bᵀ P, from the continuous algebraic Riccati equation. P
is solved in the page by the matrix sign function and checked against scipy in
`tests/test_autopilot.mjs`. The weights follow Bryson's rule:

    Q = diag(1/y_max², 1/χ_max², 1/δu_max²),   R = 1/u_max²

The gains are tabulated over v_t/l ∈ [0.005, 0.5] s⁻¹ (49 log-spaced points) and
interpolated: a gain schedule.

**Command:**

    χ̇_cmd = κ v_t / l  (feedforward, clipped at 0.8 of the steering range)  − K x

**Kite-specific inversion.** The ROM turn-rate law (above) is solved for the steering
u_s that gives χ̇_cmd. It is linear in u_s:

    χ̇ = −(a v_a² u_s − G) / D
    D = v_a + b m max(v·h, 0)
    G = b F_g·e_n + (ρ₀/ρ)(c₅ F_g·h + c₆ F_g·e_t)

The offset δu in the state is the course-rate equivalent of the actual steering minus
the feedforward's.

| Parameter | Value | Origin |
|---|---|---|
| τ (steering lag) | 0.3 s | awes-dynamics `PathFollowingConfig` |
| y_max | 1.5° | awes-dynamics |
| χ_max | 1.0° | awes-dynamics `fly_lissajous` (overrides the default) |
| δu_max, u_max | 0.5, 0.4 steering units → × 1.02 rad/s | awes-dynamics; converted by AWESim with its flight-identified g_k v_a = 0.062 × 16.4 |
| feedforward clip | 0.8 × steering range | awes-dynamics |
| γ = ∞ (LQR, not H∞) | — | awes-dynamics `fly_lissajous` |
| course rate as plant input, ROM-law inversion | — | **AWESim's choice**: gains independent of the kite |
| search window −3…+6 points | — | **AWESim's choice** |

**Pumping phase and winch** (all **AWESim's choices**):

- **Phase:** follows the tracked path point, with at least 5 s per phase (the point
  jitters about the switches).
- **Reel-out:** the automatic winch's force–speed line and Easy's depower. The dynamic
  kite does not fly the loops in the optimum's time, so the autopilot adds or skips one
  figure-eight when that brings the end of the reel-out more than half a loop's
  reel-out closer to the optimum's reel-out length.
  - The loop period is taken from the path's azimuth crossings.
  - The jump point is the place one loop back that matches by position and direction.
- **Reel-in:** the drum holds the optimum's tension at the tracked point, never below
  its minimum reel-in force, and the KCU takes the optimum's depower.
  - Constant speed was rejected: it let the line go nearly slack over the top.
  - Constant force was rejected too: the depowered kite could park at the zenith.
- **Known limit:** where the reel-in ends is not regulated, so each reel-out starts
  5–20 % short of the optimum's reel-in length.

**Checked:**

- headless, 500 s per wind (5, 8, 10, 12 m/s), ROM and 6-DOF: no crash, cross-track
  RMS 0.2–1.0°, 90–98 % of the optimum's power;
- CI (`tests/test_autopilot.mjs`): the LQR gains against scipy, and 150 s at 8 m/s on
  the 6-DOF kite.

## Ampyx AP2 (experimental, `?kite=ap2`)

- **Model:** a rigid body with the polynomial aerodynamics of Malz 2019 (Tables 1–2,
  Eqs. 15–19, as in awes-dynamics' `system_AP2_config.yaml`). Every coefficient is
  quadratic in α:
  - C₀ plus β, p̂, q̂, r̂, aileron, elevator and rudder terms;
  - mass, inertia and geometry from the paper;
  - the tether attached at the CoM (the paper's model: no bridle, no KCU).
- **Source:** Malz 2019. The ground station isn't published in Malz 2019 or in Licitra
  et al. 2019. Its values are read off the flown cycle (Malz Figs. 3, 8, 9) or
  estimated; `web/kites/ap2.js` marks every estimate `est.`. Estimated:
  - the 3 kN rating;
  - the 500 m drum;
  - the 11 m/s drive;
  - 10 m/s² acceleration;
  - 100 kg drum inertia;
  - the force-loop gains;
  - the reel lengths.
- **Surface limits and rates:** awes-dynamics' AP2 controllers.

## MegAWES (experimental, `?kite=megawes`)

- **Model:** MegAWES V3's aerodynamic model (`simL0_multiPath.slx`, "aerodynamic
  forces"), ported as MegAWES has it. Three components act about the CoM, each on the
  dynamic pressure of the body-x airspeed:
  - **main wing:** C_L, C_D and C_m tables in α. Roll moment from the ailerons only,
    with no roll damping.
  - **horizontal stabiliser:** all moving, with its own pitch-rate inflow.
  - **two vertical stabilisers:** all moving, with yaw-rate inflow.
- **Source:** the MegAWES repository, `Lib/MegAWESkite.yaml` and
  `Lib/circle_simInput.yaml`, converted by `export_megawes_data.py`:
  - tables resampled from MATLAB's not-a-knot spline;
  - mesh scaled to the span;
  - tether sized as MegAWES does, for 0.9 × the wing's maximum lift;
  - winch limits, inertia and traction law F = 4C v² clipped to 0.5–1.0 MN.
- **How MegAWES derived its tables:** see the MegAWES references (Eijkelhof 2019 MSc
  thesis; Eijkelhof et al. 2020). AWESim does not re-derive them.
- **Data range:** above α = 3.6° (`MainWing.alphaMax`) the tables hold C_L flat at its
  peak. That is the end of MegAWES's data, not a modelled stall. The HUD says
  "past the data" there, not "stall".
- **AWESim's choices** (marked `est.` in the exporter):
  - the 1050 m drum;
  - the start (500 m, 30°, 60 m/s);
  - the force-loop gain 3 × 10⁵ N/(m/s);
  - the whole attitude assist (below).
- **Known limit:** it flies circles but crashes in fast reversals.

## Attitude assist (rigid wings, Easy)

An AWESim controller, not MegAWES's and not Malz's. The arrow keys command a course
rate on the sphere.

- **Commanded bank** for that course rate, with gravity's share removed:

      χ̇ = −(a_lift / v_t) sin μ − g e_z·(p × v) / v_t

  This relation is from awes-dynamics' `ap2_path_following.py`. AWESim then:
  - eases the turn command in over `turnTau`;
  - limits the bank (`muMax`) and its rate.
- **Attitude loop:** a second-order attitude controller holds the nose along the
  tangential airflow (no sideslip) and α at α_set (reel-out or reel-in). It is built
  from bandwidths `wn` (roll, pitch, yaw) and damping ζ.
- **Surface allocation:** a range search on the aircraft's own model, then first-order
  servos with deflection and rate limits.
- **Values:** α_set, bandwidths, damping, turn rate, bank limit and rate are all
  estimates. They are listed in `web/kites/ap2.js` and `export_megawes_data.py`.

## Tether break (training)

- **Releases** (*Winch* tab, settings): *At kite* releases the weak link at the KCU.
  *Along it* ruptures the tether at a random point; the kite carries the piece above
  the break.
- **Ground station:** detects the lost line after 0.5 s and trips the drum.
- **Free flight:** the free kite flies the same rigid body under its aerodynamics,
  gravity and KCU drag. It passes outside the tables' grids, so this flight is
  qualitative. With `?model=rom` it is the ROM outside its identification: tension
  below its validity, turn law from tethered flight.

## What is tested

The `tests/` folder and CI (`.github/workflows/tests.yml`) cover:

- the 6-DOF tables are read exactly at their grid nodes;
- the rigid body and tether limits (minimum length, crash detection);
- the autopilot (above);
- a cross-check of the 6-DOF port against awes-dynamics' rigid-body model
  (`tests/run_shared_cases.mjs`): loads at fixed states and a 10 s flight on a rigid
  link. The case file is generated by awes-dynamics and is not in this repository,
  so CI skips this check.

They do not test the models against flight data. That is AWETrim's job (the ROM paper
and the identification doc); AWESim only flies the models.
