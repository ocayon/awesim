# Changelog

## v1.4.1

- **6-DOF kite: AWETrim's 2026-12-13 tables.** The trim-corrected identification
  (AWETrim b77d6ed: a smooth increment on the u_p / u_s nodes, fitted to the residual
  at the sweep's 421 trims; static CZ moves by up to 0.09, Cm by up to 0.16), re-massed
  to system.yaml by AWETrim's `remass_6dof_coefficients.py`. The rigid bodies are
  unchanged: system.yaml's 8.4 kg KCU by default, the 2019 flights' 22 kg with
  `&rigid=flown2019`. Coefficient file sha256 71b6aed9c842.
- **Shared test cases committed** (`tests/shared_cases/shared_cases_v1.json`, from
  awes-dynamics on the same file), so CI compares the port instead of skipping: 60
  load and coefficient cases (agree to 1e-13) and three 10 s flights on a rigid link
  (b straight crosswind, c steering step, d depower step; within 0.4 m and 0.7 deg).
  Every case lies inside the coefficient tables: outside them AWESim blends to a flat
  plate / tumbling drag on purpose, and awes-dynamics holds the edge value, so there
  is nothing to compare. The windless pendulum case is gone (it left the tables), and
  the flights fly in 4.5 m/s wind (at 6 m/s the drag-free kite passed the airspeed
  axis). The tether is not compared (a rigid massless link on both sides).
- Autopilot on the new tables (test, 8 m/s, 150 s): cross-track RMS 0.40 deg, both
  cycles closed, 11.95 kW against the optimum's 12.92.

## v1.4.0

- **Kites folder and kite choice.** The kites' data live in `web/kites/` (`v3.js`,
  the former `kite_data.js`; `ap2.js`; `megawes.js`), and the start screen picks the
  kite. Experimental rigid wings: the Ampyx AP2 (Malz et al. 2019) and MegAWES (TU
  Delft, Apache-2.0, `export_megawes_data.py`), each with an attitude assist (Easy)
  or direct surfaces (Hard).
  - MegAWES's model, ported as MegAWES has it: main-wing tables, all-moving
    stabilizers with their damping terms, aileron roll moment (tables resampled from
    MATLAB's not-a-knot spline). Estimated (AWESim's, marked in the data): the drum's
    length (1050 m), the start (500 m, 30 deg, 60 m/s), the winch force-loop gain, and
    the whole attitude assist (Easy: alpha setpoints, loop bandwidths, turn rate,
    45 deg bank limit, surface allocation by a range search on the aircraft's model).
  - Known limits: MegAWES flies circles but crashes in fast reversals (every 5-8 s).
  - MegAWES shows no stall: its tables hold C_L flat at the peak above 3.6 deg
    (MainWing.alphaMax), the end of its data, not a modelled stall. Past it the HUD says
    the angle of attack is past the aircraft's data (it said STALL before).
- The autopilot (v1.3.0) is for the V3 only.
- Licence: MIT, with TU Delft's disclaimer of copyright interest (README); third-party
  notices for MegAWES (Apache-2.0) and the AP2 model's source.
- Tests and tools point at `web/kites/v3.js`.
- `docs/methods.md`: every model traced to its source (paper, repository, file), with
  what AWESim estimated or invented on top; the autopilot's method written out in full
  (its awes-dynamics source is not public). Linked from the README.

## v1.3.0

- **Autopilot** (menu: *Autopilot · watch*, `?mode=auto`): the V3 flies AWETrim's
  optimal cycle at the wind (the ghost) by itself, from the start of its reel-out;
  holding `←/→` takes over the steering. New file `web/autopilot.js`.
  - **Ported from awes-dynamics** (`src/awes_dynamics/v3_path_following.py`, flown there
    on a Lissajous figure-eight): the closest path point tracked along the path, the
    cross-track angle and course error on the tether sphere, the frozen path-error
    dynamics x = [y_e, chi_e, du] with a steering lag of 0.3 s, LQR state feedback
    (`fly_lissajous.py` runs gamma = inf) with its budgets (cross-track 1.5 deg,
    course 1 deg, steering offset 0.5, authority 0.4), scheduled on v_t/l, and the
    curvature feedforward kappa v_t / l clipped at 0.8 of the steering range.
  - **From AWETrim**: the turn-rate law (the ROM's, with its gravity terms) turns the
    commanded course rate into the steering input; the reference path, tension and
    depower are the optimum's.
  - **AWESim's choices (estimated or invented, not from either source):**
    - the plant input is the course rate, so the gains are kite-independent;
      awes-dynamics' budgets in steering units are converted with its own g_k v_a at
      the nominal speed (0.062 x 16.4 = 1.0 rad/s per unit);
    - the Riccati equation is solved in the page (matrix sign function), checked
      against scipy (`tests/test_autopilot.mjs`);
    - the closest point is searched 3 points back to 6 ahead of the last one (0.25 s
      grid), so it does not jump to the other branch where a figure-eight crosses;
    - the pumping phase follows the tracked path point, at least 5 s per phase (the
      point jitters about the switches);
    - reel-out: Easy's force-speed line and depower. The dynamic kite does not fly the
      loops in the optimum's time, so where the optimum's last loop ends it flies one
      figure-eight more, and one loop earlier it skips one, whenever that ends the
      reel-out more than half a loop's reel-out nearer the optimum's reel-out length
      (the loop period from the path's azimuth crossings, the same place one loop back
      matched by position and direction);
    - reel-in: the drum holds the optimum's tension at the tracked point (never below
      its minimum reel-in force) and the KCU its depower. Constant speed (the
      optimum's mean) let the line go nearly slack over the top, and at constant force
      the depowered kite could park at the zenith.
  - **Known limits:** where the reel-in ends is not regulated. On the final descent
    the kite pulls less than the optimum's minimum force, so the drum reels in to hold
    it and the next reel-out starts 5-20 % short of the optimum's reel-in length.
    Headless, 500 s per wind (5, 8, 10, 12 m/s), ROM and 6-DOF: no crash, cross-track
    RMS 0.2-1.0 deg, 90-98 % of the optimum's power, cycles repeating.
- Reel-in at constant force: the force setpoint can be set from outside
  (`pump.forceReelIn`, the autopilot's); otherwise the minimum force as before.
- Test `tests/test_autopilot.mjs` (CI): LQR gains against scipy, and the optimal cycle
  at 8 m/s on the 6-DOF kite for 150 s (no crash, cross-track RMS < 1 deg, a cycle
  closed, power above 80 % of the optimum).

## v1.2.3

- **Power plot**, bottom right (`E` hides it): the drum's power now over the time since
  the cycle started, from one start of reel-out to the next, as the cycles are counted.
  The reel-out is green, the reel-in blue (below zero), with a marker at the switch; the
  trace starts over at each reel-out, with the previous cycle faint behind it. Lines:
  the cycle's net mean power so far and AWETrim's optimum at the wind.
- The winch plot (`F`) is off at the start, so the screen is less crowded.

## v1.2.2

- **Gust model removed.** Until now the wind carried an undocumented gust term in
  every mode: one Ornstein-Uhlenbeck speed (10 % of the 6 m reference wind, 3 s
  correlation) added to the downwind wind everywhere at once, not based on any
  data. The wind is now the steady profile only; a documented turbulence model will
  replace it.

## v1.2.1

- **Faster reel-in at constant force.** When the reel-in starts, the drum now stops at
  once and reels in as soon as the tension allows. Before, the force controller saw
  the reel-out tension above its setpoint and kept paying out (about 1-2 m/s for ~3 s,
  ~4 m of line) until the kite had depowered. What remains is the KCU's depower
  (about 4 s at its tape speed; `K` speeds it up); constant-speed reel-in (`V`) turns
  around at once but pulls against the still-powered kite.

## v1.2.0

- **The free kite stays steerable after a tether break.** The collapse checks are for
  the tethered kite only. Released, the kite stalls, dives and settles into a glide
  that the KCU steers; before, the stall or the dive collapsed it ("no airspeed",
  "canopy load reversed") and it never re-inflated.
- **Winch plot** (#18): tension over reel speed, bottom right (`F` hides it). The
  reel-out curve (scaled by `W/S`) over the optimum's (dashed), the reel-in setpoint,
  the optimum's mean operating points (rings), and the drum's path over the last 20 s
  with its operating point now.
- **Winch force limits** (#18): on the reel-out, below the minimum force the drum
  reels in to hold it (before, it stood still), and at the tether rating it holds the
  rating and reels out as fast as that takes (before, its command stopped at the top
  reel-out speed). The minimum force is the optimum's lowest reel-in tension at the
  wind (about 0.9-1.2 kN).
- **Reel-in strategies** (#18): constant force, at the minimum force (before: the
  optimum's mean reel-in tension, 2.1 kN at 8 m/s, which a kite near the zenith
  cannot pull) or constant speed (the optimum's mean reel-in speed); `V` switches,
  `W/S` scale either.

## v1.1.0

- **Hard mode: automatic winch, manual depower.** The winch is automatic in both
  modes: it follows the optimum's force–speed line on the reel-out, holds its tension
  on the reel-in, and trips the drum after a tether break. In *Hard* the depower is
  yours (`↑/↓`): power up for the reel-out, depower for the reel-in and in gusts. The
  phase pill prompts you toward the optimum's settings. The manual winch keys (`W/S`
  speed, `X` stop) are gone; `W/S` scale the winch force in both modes, and `P`
  pauses. Hard records from v1.0.0 were flown with the manual winch. The menu row
  is now *Mode* (Easy · auto depower, Hard · you depower).
- **Hold `Space` to reel in** (#12), release it to reel out; the phase no longer
  switches by itself.
- **Tether lengths are the kite's hardware limits**: from `tether.length_min` (0 by
  default) to `tether.length_max` (415 m). Paid out to the end, the tether runs off the
  drum and snaps there (a break at the ground station; the drum trips); a warning
  comes 40 m before (#13, snapping instead of braking).
- **Recommended tether span** (the optimum's reel-in and reel-out lengths): a band on
  the HUD's tether bar with its numbers when chasing the optimum, with prompts to reel
  in and out at its ends; none in free flight, where the bar shows the whole tether.
- **Wind streaks** all through the wind window, carried by the local wind instead of
  moving with the kite (#11).
- **Struts as tubes** under the canopy (seen from the ground), tapering to the trailing
  edge (#5).

## v1.0.0

The first release.

- **Rigid-body kite (the default).** Wing, bridle and KCU as one rigid body
  (6 DOF, quaternion attitude) on the dynamic tether, attached at the bridle point,
  with AWETrim's 6-DOF force and moment tables for the LEI-V3
  (`data/LEI-V3-KITE/kite_6dof_coeffs.json`): stability derivatives identified from
  the aerostructural model, starting from Malz et al.'s (2019) structure (AWETrim's
  `docs/identification/kite_6dof_model_structure.md`). The masses are system.yaml's
  (8.4 kg KCU), as the ROM's and the optimum's; `&rigid=flown2019` flies the 2019
  flights' 22 kg KCU. `?model=rom` flies AWETrim's reduced-order model as before.
- **Stall and collapse.** Stall warnings use the wing's own angle of attack (depower
  rotates the wing inside the body). A back (deep) stall and sideslip past the
  tables are warnings: past the alpha tables the loads continue as a flat plate, past
  the sideslip tables they blend into drag. Only a front collapse (negative canopy
  load, or alpha below the tables) ends a tethered flight; the collapsed canopy falls
  KCU first under its drag and re-inflates when the flow comes from the front again.
- **Launch** from the grass at the centre of the wind window, towed up by the drum so
  that the lines stay loaded.
- **Tether break (training)**: `B` releases the weak link at the KCU, `Shift+B`
  ruptures the tether along its length. The ground station trips the drum (*Easy*) or
  you stop it (*Hard*, `X`); steer the free kite down clear of people.
- **Tests**: headless Node.js tests (frames, quaternions, the rigid-body tether link,
  the coefficient tables' check points, a benchmark, cases shared with awes-dynamics)
  on every push.
- `export_kite_data.py --rigid-variant NAME=FILE`: mass variants of the 6-DOF kite.

Earlier, unreleased versions: the playable simulator on AWETrim's ROM, GitHub Pages,
HUD bars, the in-flight start of *Chase the optimum*.
