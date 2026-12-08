# Changelog

## Unreleased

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
- The V3 autopilot of v1.3.0 (main) is here too (`web/autopilot.js`, V3 only); main's
  v1.2.3 (power plot) is not merged yet.
- Tests and tools point at `web/kites/v3.js`.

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
