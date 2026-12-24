# AWESim

A real-time, playable simulator of the TU Delft LEI-V3 pumping kite: a rigid-body
kite with forces and moments identified by AWETrim from its aerostructural model, or
AWETrim's reduced-order model (ROM).
Two rigid-wing aircraft can be flown too (experimental): the Ampyx AP2 (Malz et al.
2019 reference model, `?kite=ap2`) and MegAWES (TU Delft's 3 MW reference aircraft,
`?kite=megawes`), picked on the start screen.

## Play

**Online: https://ocayon.github.io/awesim/**

Or download [`dist/awesim.html`](dist/awesim.html) and open it in a browser (double-click).
It is one self-contained file: no install, no server, works offline.
A keyboard is needed.

From a clone, `play.bat` serves `web/` locally and opens it (Python 3).

**Modes**

- **Chase the optimum**: a 5-minute scored run. You start in flight beside AWETrim's
  optimal pumping cycle at the set wind (its path, `O`, and the ghost, `G`). Score: the mean power of
  the complete pumping cycles as a % of the optimum's; the cycle in progress at 0:00 may
  still be finished.
- **Free flight**: launch from the ground and fly as long as you like, no score.

**Modes**: the winch is automatic in both (the optimal cycle's force–speed line on the
reel-out, its tension on the reel-in). Hold `Space` to reel in, release it to reel out. The power plot (`I`, Detailed, *Cycle* tab) traces the drum's power over
the cycle: the reel-out in green, the reel-in in blue, the previous cycle faint behind it,
the cycle's net mean so far and the optimum. The winch plot (`I`, Detailed, *Winch* tab) shows
the reel-out curve (scaled in the tab's settings) against the optimum's and the reel-in setpoint:
constant force or constant speed (also in the settings).
*Easy*: the depower is automatic too; you steer. *Hard*: the depower is yours (`↑/↓`):
power up for the reel-out, depower for the reel-in. Chasing the optimum,
the HUD shows the recommended tether span (the optimum's) and counts down to its ends.
The tether can be reeled in to nothing and out to its full length (415 m for the
LEI-V3); paid out to the end, it runs off the drum and snaps there.

Steer with `←/→` or `A/D`, as seen in the picture (in the *Chase* view: from the kite). `C` camera, `B` ground station view, `O` optimum path,
`G` ghost, `I` info (standard, detailed, minimal), `X` break the tether, `P` pause, `Esc` menu, `H` help. Everything else has a button.

**Scene** (Flight setup): day, dusk or a clear moonlit night, with the station, the kite and
the land lit. Only the look changes, not the wind or the physics.

**Autopilot** (menu, *Autopilot · watch*): the kite flies AWETrim's optimal cycle at the
wind (the ghost's path) by itself, starting in flight; `←/→` correct the steering (the autopilot keeps the phase, winch and depower). Ported
from awes-dynamics' V3 path-following controller (`v3_path_following.py`): cross-track
and course errors on the tether sphere, LQR gains scheduled on v_t/l, curvature
feedforward; the course rate becomes steering through AWETrim's turn-rate law. Reel-out:
Easy's winch and depower, with one figure-eight more or less so it ends near the
optimum's reel-out length. Reel-in: the drum holds the optimum's tension along the path
(at least its minimum reel-in force), the KCU its depower. AWESim's own choices (marked
in `web/autopilot.js`): see the changelog, v1.3.0.

**Tether break (training)**, in the *Winch* tab's settings: *At kite* (or `X`) releases the weak link at the KCU, *Along it* ruptures
the tether somewhere along its length (the kite carries the piece above the break).
The ground station trips the drum and the depower is yours. Steer the free kite down clear of people; the run
ends at touchdown with where, how fast and how quickly the drum was stopped. The free
kite is the rigid body under its aerodynamics, gravity and KCU drag alone (and the
piece of line it carries): released, it stalls, dives and settles into a steerable
glide. It does not collapse, but it passes outside the coefficient tables' grids on
the way, so its flight is qualitative. With `?model=rom`
it is the ROM gliding without a tether, outside its identification (tension below its
validity, turn-rate law from tethered flight): qualitative too.

## What is simulated

- **Kite (default)**: wing, bridle and KCU as one rigid body (6 DOF, quaternion
  attitude) with AWETrim's 6-DOF force and moment tables (`kite_6dof_coeffs.json`,
  from the aerostructural sweep, stability derivatives in the style of Malz et al.
  2019), the KCU's drag and the tether attached at the bridle point. The masses are
  system.yaml's (8.4 kg KCU), as the ROM's and the optimum's; `&rigid=flown2019` flies
  the same tables with the 2019 flights' 22 kg KCU.
- **Kite, reduced-order (`?model=rom`)**: AWETrim's ROM of the LEI-V3 (lift and drag
  polynomials, depower and steering laws, turn-rate law) on a point mass (wing + KCU)
  with the wing's attitude as a bridle pendulum (KCU inertia included); stall and loss
  of tension end the flight.
- **Rigid wings (experimental)**: the AP2 on Malz et al. 2019's polynomial
  aerodynamics, MegAWES on its own aerodynamic model and tables, each with an attitude
  assist in Easy (AWESim's) or the control surfaces direct in Hard.
- **Tether**: a dynamic lumped-mass tether (XPBD), sagging and going slack, with
  friction where it lies on the grass; it can break (weak link or rupture).
- **Ground station**: a speed-controlled drum, torque-limited at the 8.4 kN tether
  rating, with the TU Delft GS1 drivetrain inertia (300.7 kg at the tether,
  Fechner 2016): above the rating the drum is pulled faster than commanded.
- **Wind**: AWETrim's cycle wind profile (log–power blend), set by its speed at 6 m.
- **Kite shape**: deformed shapes from AWETrim's aerostructural identification sweep,
  interpolated over depower and steering.
- **Optimum**: AWETrim's quasi-steady full-cycle trajectory optimisation, free
  reeling speed, 4–12 m/s. The game is dynamic, so the optimum is a ceiling.

**Methods and sources**: [`docs/methods.md`](docs/methods.md) traces every model to its
source (paper, repository, file) and lists what AWESim estimated or invented on top:
the kites' aerodynamics, the tether, the ground station, the wind, the optimum, the
autopilot (written out in full, as its awes-dynamics source is not public) and the
rigid wings' attitude assist.

## Build

1. Export the kite data from an AWETrim checkout (its venv has the dependencies):

       python export_kite_data.py --awetrim ../AWETrim

   This writes `web/kites/v3.js` (ROM, limits, shapes, wind profile, optimum table
   and ghost paths from `results/LEI-V3-KITE/optimization/power_curve_awesim`), and,
   if AWETrim has it, the 6-DOF coefficient file `data/LEI-V3-KITE/kite_6dof_coeffs.json`
   as `KITE_DATA.coeffs6dof`. `--rigid-variant NAME=FILE` adds another coefficient
   file's rigid body as a mass variant (`&rigid=NAME`). To refresh only the 6-DOF
   blocks (plain Python, no AWETrim environment):
   `python export_kite_data.py --coeffs6dof-only --coeffs6dof FILE [--rigid-variant ...]`.
   The release data (v1.4.1) is awes-dynamics' pair, the 2026-12-13 tables with two
   rigid bodies: `--coeffs6dof <awes-dynamics>/data/v3_kite_6dof_coeffs_system.json
   --rigid-variant flown2019=<awes-dynamics>/data/v3_kite_6dof_coeffs.json`; the
   shared test cases (`tests/shared_cases/`) come from awes-dynamics'
   `scripts/v3/export_shared_cases.py` on the same file.

2. Build the single file:

       python build_single.py

   This inlines the data, the code and three.js (`vendor/`) into `dist/awesim.html`.

Debug URL options: `?mode=easy|hard|auto&run=0|300&wind=8&warm=SECONDS&cam=0..4&model=rom|6dof&rigid=flown2019&quality=normal|high&tod=day|dusk|night`;
`&brk=SECONDS` breaks the tether during the warm-up (the weak link; `-SECONDS`: a rupture).

## Tests

Headless, plain Node.js (LTS, no npm packages): the scripts load `web/kites/v3.js`,
`web/physics.js` and `web/autopilot.js` into a `vm` context, as the browser runs them.

    node tests/test_rigid6dof.mjs      # frames, quaternions, XPBD rigid-body link, pendulum, tether break
    node tests/check_coeffs6dof.mjs    # 6-DOF tables reproduce the file's check_points (1e-9)
    node tests/run_shared_cases.mjs    # shared cases with awes-dynamics (tests/shared_cases/)
    node tests/test_autopilot.mjs      # LQR gains vs scipy, optimal-cycle flight at 8 m/s (6-DOF)
    node tests/bench_6dof.mjs          # time per 240 Hz step (target < 1 ms, budget 4.17 ms)

`--data FILE` (or `AWESIM_KITE_DATA`) points them at another kite data file. Without
`KITE_DATA.coeffs6dof` the 6-DOF checks are skipped. GitHub Actions runs them on every
push (`.github/workflows/tests.yml`).

## Changes

See [CHANGELOG.md](CHANGELOG.md).

## License

Technische Universiteit Delft hereby disclaims all copyright interest in the program “AWESim” (a real-time simulator of pumping Airborne Wind Energy kites) written by the Author(s).

Prof. H.G.C. (Henri) Werij, Dean of Aerospace Engineering

Copyright © 2026 Oriol Cayon, Delft University of Technology.

Licensed under the **MIT License**: you may use, copy, modify, merge, publish,
distribute, sublicense and sell copies, provided the copyright notice and the
permission notice are included; the software is provided "as is", without warranty.
See the [`LICENSE`](LICENSE) file for the full text.

## Third-party

three.js r170 (`vendor/three-0.170.0`), MIT licence, (c) the three.js authors.

The sky photo (`web/scenery/sky_day.jpg`) is Poly Haven's
[kloofendal_48d_partly_cloudy_puresky](https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky),
CC0, its horizon blended into the haze. The other images in `web/scenery/` are made for AWESim.

MegAWES (`web/kites/megawes.js`, generated by `export_megawes_data.py` from
[github.com/awegroup/MegAWES](https://github.com/awegroup/MegAWES), branch `newVersion`):
Copyright 2021 Delft University of Technology, Apache License 2.0. Converted (tables
resampled, mesh scaled to the span); the notice is kept at the top of the file.

AP2 (`web/kites/ap2.js`): the published reference model of Malz et al. (2019), with its
source cited in the file.
