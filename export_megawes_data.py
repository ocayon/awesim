"""Convert the public MegAWES reference aircraft into web/kites/megawes.js.

MegAWES (https://github.com/awegroup/MegAWES, branch newVersion, "MegAWES V3"),
Copyright 2021 Delft University of Technology, Apache License 2.0. Read from a
local clone: Lib/MegAWESkite.yaml (aircraft, aerodynamic tables), Lib/circle_simInput.yaml
(tether, winch, actuators), Lib/plane_image.mat (the aircraft mesh). The winch
force law is the one hard-coded in simL0_multiPath.slx (Traction winch controller,
after Zgraggen 2016). The aerodynamic model (simL0_multiPath.slx, "aerodynamic
forces": main wing look-up table, all-moving horizontal and vertical stabilizers) is
ported to physics.js (makeCoeffsMegAWES).

MATLAB evaluates the tables with interp1(..., 'spline') (not-a-knot cubic spline);
scipy's CubicSpline (not-a-knot by default) is the same spline. It is resampled
here on a fine uniform grid, so physics.js interpolates linearly.

    python export_megawes_data.py PATH/TO/MegAWES   (a checkout of newVersion)
"""

import json
import sys
from pathlib import Path

import numpy as np
import scipy.io as sio
import yaml
from scipy.interpolate import CubicSpline

STEP_DEG = 0.05      # resampling step of the tables [deg]
OUT = Path(__file__).parent / "web" / "kites" / "megawes.js"


class Loader(yaml.SafeLoader):
    """YAML 1.2 floats: PyYAML (YAML 1.1) reads 1.8499e6, 1e4, 116e9 as strings."""


Loader.add_implicit_resolver(
    "tag:yaml.org,2002:float",
    __import__("re").compile(r"^[-+]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][-+]?[0-9]+)$"),
    list("-+0123456789."))


def flat(x):
    return np.asarray(x, dtype=float).ravel()


def resample(alpha, values):
    """MATLAB interp1(alpha, values, a, 'spline') on a uniform grid [deg]."""
    a = flat(alpha)
    grid = np.arange(a[0], a[-1] + 1e-9, STEP_DEG)
    out = {"alpha0": float(grid[0]), "step": STEP_DEG}
    for k, v in values.items():
        out[k] = [round(float(x), 6) for x in CubicSpline(a, flat(v))(grid)]
    return out


def main(repo):
    repo = Path(repo)
    kite = yaml.load((repo / "Lib" / "MegAWESkite.yaml").read_text(), Loader=Loader)
    sim = yaml.load((repo / "Lib" / "circle_simInput.yaml").read_text(), Loader=Loader)
    ae = kite["aero"]
    tp, wp, act = sim["tetherParams"], sim["winchParameter"], sim["actuatorLimit"]

    # tether as in MegAWES: sized for 0.9 x the wing's maximum lift (initAllSimParams)
    F_T_max = 0.9 * kite["max_lift"]
    d = float(np.sqrt(F_T_max / (tp["ultimateStrength"] / (4 / np.pi * tp["safetyFactor"]))))
    area = np.pi / 4 * d**2

    # mesh: plane_image.mat (body axes x forward, y starboard, z down), scaled to the span
    m = sio.loadmat(repo / "Lib" / "plane_image.mat")
    V, F = m["Verti"].astype(float), m["F"].astype(int) - 1
    scale = kite["MainWing"]["span"] / (V[:, 1].max() - V[:, 1].min())
    Vs = np.round(V * scale, 3)
    uniq, inv = np.unique(Vs, axis=0, return_inverse=True)
    faces = inv.ravel()[F]

    C = 7.7008e3      # Traction winch controller: F_ref = 4 C v^2, clipped to [0.5, 1.0] MN
    data = {
        "model": "megawes",
        "name": "MegAWES (DE2019, 3 MW reference aircraft)",
        "source": "MegAWES V3 (TU Delft, Apache-2.0), github.com/awegroup/MegAWES newVersion",
        "aero": "megawes",
        "mass": kite["mass_aircraft"],
        "inertia": [[float(x) for x in row] for row in kite["I_aircraft"]],
        "cog": [float(x) for x in flat(kite["cog"])],
        "S": kite["MainWing"]["areaSurface"], "b": kite["MainWing"]["span"], "c": kite["MainWing"]["MAC"],
        "mainWing": {"alpha0": kite["MainWing"]["alpha0"], "maxCRoll": kite["MainWing"]["main_max_c_Roll"]},
        "elevator": {k: kite["elevator"][k] for k in ("areaSurface", "chord", "momentArm", "alpha0")},
        "rudder": {k: kite["rudder"][k] for k in ("areaSurface", "chord", "momentArm", "alpha0")},
        "tables": {
            "main": resample(ae["mainwing"]["alpha"], {"cL": ae["mainwing"]["main_cL"], "cD": ae["mainwing"]["main_cD"], "cM": ae["mainwing"]["main_cM"]}),
            "elevator": resample(ae["elevator"]["alpha"], {"cL": ae["elevator"]["cL"], "cD": ae["elevator"]["cD"]}),
            "rudder": resample(ae["rudder"]["alpha"], {"cL": ae["rudder"]["cL"], "cD": ae["rudder"]["cD"]}),
        },
        "tether": {"diameter": round(d, 5), "linear_density": round(tp["densityMaterial"] * area, 4),
                   "E": tp["modulusE"], "force_max": round(F_T_max), "length_min": 0,
                   "length_max": 1050},                        # [m] est.: the drum, past MegAWES's 998 m reel-out end
        "winch": {"speed_min": wp["v_min"], "speed_max": wp["v_max"], "drive_speed_max": wp["v_max"],
                  "acceleration_max": wp["a_max"],
                  "inertia_mass": round(float(wp["inertia"]) / wp["radius"] ** 2),   # drum inertia at the tether
                  "force_gain": 3.0e5, "integral_time": 0.5},  # est.: the force law's slope dF/dv at ~5 m/s
        "pump": {"curveK": 4 * C, "forceMin": 0.5e6, "forceMaxOut": 1.0e6,
                 "forceReelIn": wp["ftether_retrac"], "forceIn": wp["ftether_retrac"], "inMode": "force", "speedIn": 10,
                 "lengthIn": round(tp["minLength"] * tp["maxLength"]), "lengthOut": round(tp["maxLength"]),
                 "scaleOut": 1, "scaleIn": 1},
        "start": {"tetherLength": 500, "elevationDeg": 30, "speed": 60},   # est.: a 220 m circle (pathparam) clears the ground from 500 m
        # surfaces: aileron normalised (+-1, MegAWES's units), elevator and rudder [rad], all moving
        "surfaces": {"max": [act["deflectionAileron"], np.radians(act["deflectionElevator"]), np.radians(act["deflectionRudder"])],
                     "rate": [act["rateAileron"], np.radians(act["rateElevator"]), np.radians(act["rateElevator"])],
                     "aileronUnit": "normalised"},
        # AWESim's attitude assist (Easy; est., not MegAWES's controller): alpha_set on the
        # reel-out (the C_L table tops out at ~3 deg) and the reel-in, the attitude loop's
        # bandwidths (roll, pitch, yaw) [rad/s] and damping, the arrow keys' turn rate [rad/s], eased in over turnTau [s]
        "assist": {"alphaOut": float(np.radians(2.5)), "alphaIn": float(np.radians(-6)),
                   "wn": [1.5, 2.0, 1.2], "zeta": 0.8, "turnRate": 0.7, "turnTau": 0.8,
                   "muMax": float(np.radians(45))},   # the bank limit: the ailerons cannot hold 60 deg,
        "mesh": {"v": [float(x) for x in uniq.ravel()], "f": [int(x) for x in faces.ravel()]},
    }
    head = ("// Generated by export_megawes_data.py from MegAWES (github.com/awegroup/MegAWES, branch\n"
            "// newVersion). MegAWES: Copyright 2021 Delft University of Technology, licensed under the\n"
            "// Apache License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0). Converted:\n"
            "// tables resampled, mesh scaled to the span; see export_megawes_data.py.\n")
    OUT.write_text(head + "globalThis.MEGAWES_DATA = " + json.dumps(data, separators=(",", ":")) + ";\n", encoding="utf-8")
    t = data["tables"]
    print(f"wrote {OUT} ({OUT.stat().st_size / 1e3:.0f} kB): tether d {d * 1000:.1f} mm, "
          f"mesh {len(uniq)} vertices / {len(F)} faces, scale {scale:.3f}; alpha ranges "
          + ", ".join(f"{k} {v['alpha0']:.1f}..{v['alpha0'] + v['step'] * (len(v['cL']) - 1):.1f}" for k, v in t.items()))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
