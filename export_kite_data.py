"""Export the LEI-V3 kite model from AWETrim into web/kite_data.js.

The game reads everything it knows about the kite from that one file: the
ROM (lift/drag polynomials, bridle pitch, turn-rate law), masses, KCU drag
areas, tether, control limits and the deformed kite (wing and bridle) on a
grid of depower and steering, from the ROM identification sweep the ROM was
fitted on (coupled VSM + wireframe states).
Re-run this script after the ROM or the geometry changes in AWETrim:

    <awetrim>/venv/Scripts/python.exe export_kite_data.py [--awetrim PATH]

Only LEI-V3 data goes in. The winch block is the generic drive envelope of
system.yaml (speed and acceleration limits); no ground-station drivetrain.

The rigid-body 6-DOF model reads AWETrim's coefficient file
(data/LEI-V3-KITE/kite_6dof_coeffs.json, built from the aerostructural sweep
only) as KITE_DATA.coeffs6dof (export_coeffs_6dof). To refresh only that block
of an existing kite_data.js (no h5py / AWETrim imports needed):

    python export_kite_data.py --coeffs6dof-only [--coeffs6dof FILE] [--out web/kite_data.js]
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

try:  # the full export; --coeffs6dof-only needs none of these
    import h5py
    import numpy as np
    import yaml

    from awetrim.aerodynamics.kcu_drag import cd_area_axial_kcu, cd_area_broadside_kcu
except ImportError as _missing:
    _IMPORT_ERROR = _missing
else:
    _IMPORT_ERROR = None

HERE = Path(__file__).resolve().parent
DEFAULT_AWETRIM = HERE.parent / "awetrim"

KITE = "LEI-V3-KITE"
ROM_FILE = "rom_config_aerostructural.yaml"
#: The deformed shapes: the identification sweep's states at this wind speed
#: (its highest, 1-12 kN of tether force, nearest the flown loads), on its
#: steering chains' power tapes and these steering half-differences [m].
SWEEP = Path("results") / KITE / "identification" / "wireframe"
SHAPE_WIND = 6.0
SHAPE_TAPES = [1.40, 1.50, 1.70, 1.95, 2.10, 2.40]
SHAPE_HALF_DIFFERENCES = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5]
#: The optimal pumping cycles over wind (run_cycle_power_curve.py, free reeling
#: speed within the winch envelope and tension band), with the current ROM, in
#: the cycle profile's wind (cycle_profile.yaml). Only the optimal trajectories
#: are read: the flight-regressed winch law in those configs is NOT exported.
POWER_CURVE = Path("results") / KITE / "optimization" / "power_curve_awesim"
#: The rigid-body 6-DOF coefficient file (format "awe-kite-6dof-coeffs" v1).
COEFFS_6DOF = Path("data") / KITE / "kite_6dof_coeffs.json"
#: Its blocks the game reads; "fits", "coverage" and the per-anchor provenance
#: (identification records, no runtime use) stay in AWETrim.
COEFFS_6DOF_KEEP = ("format", "version", "reference", "body_frame", "controls", "rigid_body",
                    "tables", "validity", "assumptions", "check_points")
COEFFS_6DOF_PREFIX = "globalThis.KITE_DATA.coeffs6dof = "
VARIANTS_PREFIX = "globalThis.KITE_DATA.rigid_body_variants = "


def load_yaml(path: Path) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def rom_terms(terms: list[dict]) -> list[dict]:
    """ROM monomials as {coef, vars: {name: power}, abs}."""
    out = []
    for t in terms:
        powers = dict(t["vars"]) if "vars" in t else {t["var"]: t.get("power", 1)}
        out.append({"coef": float(t["coef"]), "vars": powers, "abs": bool(t.get("abs", False))})
    return out


def _vec(row: dict, name: str) -> np.ndarray:
    return np.array([float(row[f"{name}_{c}"]) for c in "xyz"])


def deformed_shapes(awetrim: Path, steering_per_us: float) -> dict:
    """The deformed wireframe on a (u_p, u_s) grid, in the game's kite frame.

    Frame of every state: origin at the KCU (node 0), z along the bridle
    resultant (opposite to the tether force), y toward the side the kite turns
    to for u_s > 0 (the side whose steering tape is pulled), x = y x z (leading
    to trailing edge). The sweep steers one way only: u_s < 0 is the mirror.
    A state missing in the sweep (a chain that stopped early) takes the
    largest steering of its tape that converged.
    """
    sweep = awetrim / SWEEP / "sweep"
    struct = load_yaml(awetrim / SWEEP / "geometry" / "structure_wireframe.yml")
    names = [p[0] for p in struct["points"]["data"]]
    rest = np.array([p[3] for p in struct["points"]["data"]], dtype=float)
    kcu = names.index(str(struct["awetrim"]["kcu_point"]))
    ribs = [[names.index(a), names.index(b)] for _, _, (a, b) in struct["spanwise_stations"]["data"]]
    if any(rest[le, 0] > rest[te, 0] for le, te in ribs):
        raise SystemExit("spanwise stations are not [LE, TE]")
    seg_head = struct["segments"]["headers"]
    lines = [[names.index(a), names.index(b)] for r in struct["segments"]["data"]
             for a, b in [r[seg_head.index("points")]] if r[seg_head.index("line")] is not None]
    # mirror permutation: node i <-> the node at its reflection in the rest geometry
    refl = rest * [1, -1, 1]
    mirror = [int(np.argmin(np.linalg.norm(rest - q, axis=1))) for q in refl]
    if sorted(mirror) != list(range(len(names))):
        raise SystemExit("wireframe is not symmetric")

    rows = [r for r in csv.DictReader(open(sweep / "trims.csv", encoding="utf-8"))
            if float(r["wind_speed"]) == SHAPE_WIND and r["converged"] == "True" and r["success_physical"] == "True"]

    def state(tape, hd):
        cands = [r for r in rows if abs(float(r["power_tape_length"]) - tape) < 2e-3
                 and float(r["steering_half_difference"]) <= hd + 1e-6]
        if not cands:
            raise SystemExit(f"no converged state at tape {tape}")
        r = max(cands, key=lambda r: float(r["steering_half_difference"]))
        chain, step = r["anchor"].split("/")
        with h5py.File(sweep / chain / f"step_{step}" / "sim_output.h5", "r") as f:
            nodes = np.array(f["tracking/positions"][-1], dtype=float)
        z = _vec(r, "force_aero") + _vec(r, "force_kcu") + _vec(r, "force_inertial")
        return nodes - nodes[kcu], z / np.linalg.norm(z), float(r["steering_half_difference"])

    # which wing tip is on the pulled side: its trailing edge sits nearer the KCU
    nodes, _, _ = state(1.95, 0.3)
    tip_a, tip_b = ribs[0], ribs[-1]
    pulled, other = (tip_a, tip_b) if np.linalg.norm(nodes[tip_a[1]]) < np.linalg.norm(nodes[tip_b[1]]) else (tip_b, tip_a)

    def in_kite_frame(nodes, z):
        y = nodes[pulled].mean(0) - nodes[other].mean(0)
        y -= z * (y @ z)
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
        mid = ribs[len(ribs) // 2]
        if x @ (nodes[mid[1]] - nodes[mid[0]]) <= 0:
            raise SystemExit("kite frame: x does not run from leading to trailing edge")
        return nodes @ np.column_stack([x, y, z])

    grid, used = {}, {}
    for tape in SHAPE_TAPES:
        for hd in SHAPE_HALF_DIFFERENCES:
            nodes, z, hd_used = state(tape, hd)
            k = in_kite_frame(nodes, z)
            grid[(tape, hd)] = k
            grid[(tape, -hd)] = (k * [1, -1, 1])[mirror]
            used[(tape, hd)] = hd_used
    us_levels = sorted({round(s * hd / steering_per_us, 6) for hd in SHAPE_HALF_DIFFERENCES for s in (1, -1)})
    hd_of = {round(s * hd / steering_per_us, 6): s * hd for hd in SHAPE_HALF_DIFFERENCES for s in (1, -1)}
    short = [f"{t:.2f} m: {h:.1f}->{used[(t, h)]:.2f}" for t in SHAPE_TAPES for h in SHAPE_HALF_DIFFERENCES
             if used[(t, h)] < h - 1e-6]
    if short:
        print("steering beyond the sweep, held at the last converged state:", ", ".join(short))
    return {
        "source": f"AWETrim {SWEEP.as_posix()}/sweep, wind {SHAPE_WIND} m/s, gravity off; u_s < 0 mirrored",
        "u_p": SHAPE_TAPES,
        "u_s": us_levels,
        "nodes": [[np.round(grid[(t, hd_of[u])], 4).ravel().tolist() for u in us_levels] for t in SHAPE_TAPES],
        "ribs": ribs,
        "lines": lines,
        "kcu": kcu,
    }


def _phase_stats(csv_path: Path) -> dict:
    """Time-weighted reel-out / reel-in means of one optimal cycle."""
    d = list(csv.DictReader(open(csv_path, encoding="utf-8")))
    col = lambda k: np.array([float(r[k]) for r in d])
    s, sd, v, T, up = col("s"), col("s_dot"), col("speed_radial"), col("tension_tether_ground"), col("input_depower")
    r = col("distance_radial")
    mid = lambda a: 0.5 * (a[:-1] + a[1:])
    dt = np.diff(s) / mid(sd)
    vm, Tm, um = mid(v), mid(T), mid(up)
    out = {"duration": float(dt.sum()), "power": float(np.sum(Tm * vm * dt) / dt.sum()),
           "length_min": float(r.min()), "length_max": float(r.max())}
    for name, m in (("reel_out", vm > 0), ("reel_in", vm < 0)):
        w = dt[m] / dt[m].sum()
        out[name] = {"duration": float(dt[m].sum()), "speed": float(w @ vm[m]), "tension": float(w @ Tm[m]),
                     "tension_min": float(Tm[m].min()), "tension_max": float(Tm[m].max()), "depower": float(w @ um[m])}
        # time-weighted straight-line fit v = fit_a T + fit_b through the phase
        A = np.c_[Tm[m], np.ones(m.sum())] * np.sqrt(w)[:, None]
        out[name]["fit_a"], out[name]["fit_b"] = (float(x) for x in np.linalg.lstsq(A, vm[m] * np.sqrt(w), rcond=None)[0])
    return out


GHOST_DT = 0.25   # [s] sampling of the optimal cycle's replay


def _ghost_path(csv_path: Path, config_path: Path) -> dict:
    """The optimal cycle flown in time: KCU position (AWETrim's spline path at
    the trajectory's tether length), sampled every GHOST_DT, starting at the
    start of reel-out (shortest tether)."""
    from awetrim.kinematics.parametrized_patterns import create_pattern_from_dict

    cfg = load_yaml(config_path)["reelout"]
    pattern = create_pattern_from_dict(cfg["pattern_type"], cfg["path_parameters"])
    d = list(csv.DictReader(open(csv_path, encoding="utf-8")))
    col = lambda k: np.array([float(r[k]) for r in d])
    s, sd, r, v = col("s"), col("s_dot"), col("distance_radial"), col("speed_radial")
    T, up = col("tension_tether_ground"), col("input_depower")
    t = np.concatenate([[0.0], np.cumsum(np.diff(s) / (0.5 * (sd[:-1] + sd[1:])))])
    az = np.array([float(pattern.azimuth(ri, si)) for ri, si in zip(r, s)])
    el = np.array([float(pattern.elevation(ri, si)) for ri, si in zip(r, s)])
    period = float(t[-1])
    t0 = float(t[np.argmin(r)])                       # start of reel-out
    tq = (t0 + np.arange(0.0, period, GHOST_DT)) % period
    f = lambda a: np.interp(tq, t, a)
    rq, azq, elq = f(r), f(az), f(el)
    xyz = np.stack([rq * np.cos(azq) * np.cos(elq), rq * np.sin(azq) * np.cos(elq), rq * np.sin(elq)], axis=1)
    return {"dt": GHOST_DT, "period": round(period, 3),
            "xyz": [round(float(x), 2) for x in xyz.ravel()],
            "out": [int(x > 0) for x in f(v)],
            "tension": [round(float(x)) for x in f(T)],
            "depower": [round(float(x), 3) for x in f(up)]}


def _height_band(config_path: Path) -> list:
    """The height limits [m] the optimizer enforced on the path."""
    from awetrim.utils.defaults import DEFAULT_OPTI_LIMITS

    override = (load_yaml(config_path)["reelout"].get("sim_parameters", {}).get("opti_limits_override") or {})
    return [float(x) for x in (override.get("height") or DEFAULT_OPTI_LIMITS["height"])]


def optimum_table(awetrim: Path) -> dict | None:
    """Per wind (at the cycle profile's reference height): the optimal cycle
    power and each phase's mean reel speed, tension and depower."""
    state = awetrim / POWER_CURVE / "power_curve.json"
    if not state.exists():
        print(f"no optimum table: {state} missing")
        return None
    rows = sorted((r for r in json.loads(state.read_text(encoding="utf-8")).values() if r.get("ok")),
                  key=lambda r: r["wind"])
    winds, stats, ghosts, bands = [], [], [], []
    for r in rows:
        trajectory = Path(r["config"]).with_suffix(".csv")
        if not trajectory.is_absolute():
            trajectory = awetrim / trajectory
        if not trajectory.exists():
            print(f"optimum {r['wind']:g} m/s: no trajectory {trajectory}")
            continue
        winds.append(float(r["wind"]))
        stats.append(_phase_stats(trajectory))
        ghosts.append(_ghost_path(trajectory, trajectory.with_suffix(".yaml")))
        bands.append(_height_band(trajectory.with_suffix(".yaml")))
    if not winds:
        return None
    pick = lambda phase, key: [round(st[phase][key], 4) for st in stats]
    return {
        "source": f"AWETrim {POWER_CURVE.as_posix()} (free reeling speed, current ROM)",
        "wind": winds,
        "power": [round(st["power"], 1) for st in stats],
        "cycle_time": [round(st["duration"], 2) for st in stats],
        "length_min": [round(st["length_min"], 1) for st in stats],
        "length_max": [round(st["length_max"], 1) for st in stats],
        **{f"{ph}_{k}": pick(ph, k) for ph in ("reel_out", "reel_in")
           for k in ("speed", "tension", "tension_min", "tension_max", "depower", "duration")},
        "reel_out_fit_a": [st["reel_out"]["fit_a"] for st in stats],   # [m/s per N]
        "reel_out_fit_b": [st["reel_out"]["fit_b"] for st in stats],   # [m/s]
        "ghost": ghosts,
        # the optimizer's height band [m] (AWETrim DEFAULT_OPTI_LIMITS["height"]
        # unless the config overrides it), the same for every wind here
        "height_band": bands[0] if all(b == bands[0] for b in bands) else bands,
    }


def export_coeffs_6dof(path: Path) -> dict:
    """KITE_DATA.coeffs6dof: AWETrim's rigid-body 6-DOF coefficient file as is
    (the blocks in COEFFS_6DOF_KEEP, values not rounded), with the file's name
    and sha256 so the tests can match shared cases to it."""
    raw = Path(path).read_bytes()
    d = json.loads(raw)
    if d.get("format") != "awe-kite-6dof-coeffs" or int(d.get("version", -1)) != 1:
        raise SystemExit(f"{path}: not an awe-kite-6dof-coeffs v1 file")
    prov = d.get("provenance", {})
    out = {k: d[k] for k in COEFFS_6DOF_KEEP if k in d}
    out["provenance"] = {k: v for k, v in prov.items() if isinstance(v, (str, int, float, bool))}
    out["source"] = {"file": Path(path).name, "sha256": hashlib.sha256(raw).hexdigest(),
                     "bytes": len(raw), "partial_sweep": bool(prov.get("partial_sweep", False))}
    return out


def coeffs_6dof_line(coeffs6dof: dict) -> str:
    # compact, on one line: the tables are most of the file
    return COEFFS_6DOF_PREFIX + json.dumps(coeffs6dof, separators=(",", ":")) + ";\n"


def write_kite_data(out: Path, data: dict, coeffs6dof: dict | None) -> None:
    """kite_data.js: the kite data (indented), then the 6-DOF coefficients."""
    text = ("// GENERATED by export_kite_data.py from AWETrim. Do not edit by hand.\n"
            f"globalThis.KITE_DATA = {json.dumps(data, indent=1)};\n")
    if coeffs6dof is not None:
        text += coeffs_6dof_line(coeffs6dof)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")


def rigid_variants(specs) -> dict:
    """``{name: rigid_body}`` from ``NAME=FILE`` specs: other mass sets of the
    same tables (a coefficient file whose ``rigid_body`` the game swaps in with
    ``&rigid=NAME``)."""
    out = {}
    for spec in specs or []:
        name, _, path = spec.partition("=")
        if not name or not path:
            raise SystemExit(f"--rigid-variant wants NAME=FILE, got {spec!r}")
        out[name] = json.loads(Path(path).read_text(encoding="utf-8"))["rigid_body"]
    return out


def write_variants(out: Path, variants: dict) -> None:
    """Swap (or add) the rigid_body_variants line of an existing kite_data.js."""
    lines = [ln for ln in out.read_text(encoding="utf-8").splitlines(keepends=True)
             if not ln.startswith(VARIANTS_PREFIX)]
    if variants:
        lines.append(VARIANTS_PREFIX + json.dumps(variants, separators=(",", ":")) + ";\n")
    out.write_text("".join(lines), encoding="utf-8")


def replace_coeffs_6dof(out: Path, coeffs6dof: dict) -> None:
    """Swap (or add) the coeffs6dof line of an existing kite_data.js."""
    lines = [ln for ln in out.read_text(encoding="utf-8").splitlines(keepends=True)
             if not ln.startswith(COEFFS_6DOF_PREFIX) and not ln.startswith(VARIANTS_PREFIX)]
    out.write_text("".join(lines) + coeffs_6dof_line(coeffs6dof), encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--awetrim", type=Path, default=DEFAULT_AWETRIM)
    ap.add_argument("--out", type=Path, default=HERE / "web" / "kite_data.js")
    ap.add_argument("--coeffs6dof", type=Path, default=None,
                    help=f"6-DOF coefficient file (default: <awetrim>/{COEFFS_6DOF.as_posix()})")
    ap.add_argument("--coeffs6dof-only", action="store_true",
                    help="only replace KITE_DATA.coeffs6dof in the existing --out file")
    ap.add_argument("--rigid-variant", action="append", metavar="NAME=FILE",
                    help="a mass variant of the 6-DOF kite: FILE's rigid_body as "
                         "KITE_DATA.rigid_body_variants[NAME] (the game's &rigid=NAME); repeatable")
    args = ap.parse_args()
    variants = rigid_variants(args.rigid_variant)
    coeffs_path = args.coeffs6dof or args.awetrim / COEFFS_6DOF
    if args.coeffs6dof_only:
        coeffs = export_coeffs_6dof(coeffs_path)
        replace_coeffs_6dof(args.out, coeffs)
        write_variants(args.out, variants)
        print(f"wrote {args.out}: coeffs6dof from {coeffs_path} ({coeffs['source']['bytes'] / 1e6:.2f} MB"
              f"{', PARTIAL sweep: a trial file, do not commit' if coeffs['source']['partial_sweep'] else ''})")
        return
    if _IMPORT_ERROR is not None:
        raise SystemExit(f"the full export needs AWETrim's environment: {_IMPORT_ERROR}")

    kdir = args.awetrim / "data" / KITE
    rom = load_yaml(kdir / ROM_FILE)
    system = load_yaml(kdir / "system.yaml")
    comp = system["components"]
    kite = comp["kites"][0]
    kcu = kite["control_system"]["structure"]
    tether = comp["tethers"][0]["structure"]
    drum = comp["ground_station"]["drums"][0]

    aero = rom["aerodynamics"]
    if aero["model"] != "coeffs" or aero.get("steering_law") != "turn_rate":
        raise SystemExit("the game flies a 'coeffs' ROM with the turn_rate steering law")

    ident = load_yaml(kdir / "identification.yaml")
    profile = load_yaml(kdir / "cycle_profile.yaml")["wind"]
    if profile["model_type"] != "explog":
        raise SystemExit("the game implements the cycle profile's explog wind law only")
    optimum = optimum_table(args.awetrim)
    shapes = deformed_shapes(args.awetrim, float(ident["fit"]["steering_tape_per_unit_us"]))

    data = {
        "kite": KITE,
        "source": f"AWETrim data/{KITE}: {ROM_FILE}, system.yaml; shapes: {shapes['source']}",
        "rom": {
            "reference_area": float(aero["reference_area"]),
            "params": {k: v for k, v in aero["params"].items()},
            "CL": rom_terms(aero["coefficients"]["CL"]),
            "CD": rom_terms(aero["coefficients"]["CD"]),
            "validity": rom.get("validity", {}),
        },
        "mass": {
            # the ROM's mass_wing is wing + bridle (system.factory)
            "wing": float(kite["wing"]["structure"]["mass"]) + float(kite["bridle"]["structure"]["mass"]),
            "kcu": float(kcu["mass"]),
        },
        "kcu": {
            "length": float(kcu["length"]),
            "diameter": float(kcu["diameter"]),
            "cd_area_axial": cd_area_axial_kcu(kcu["length"], kcu["diameter"]),
            "cd_area_broadside": cd_area_broadside_kcu(kcu["length"], kcu["diameter"]),
        },
        "controls": {
            "steering_range": kcu["steering"]["range"],
            "steering_rate": kcu["steering"]["rate"][1],
            "depower_range": kcu["depower"]["range"],
            "depower_rate": kcu["depower"]["rate"][1],
            "powered": rom["controls"]["input_depower"]["powered"],
            "depowered": rom["controls"]["input_depower"]["depowered"],
        },
        "tether": {
            "diameter": float(tether["diameter"]),
            "density": float(tether["density"]),
            "length_min": float(tether.get("length_min", 0.0)),   # the kite's hardware limits
            "length_max": float(tether["length"]),
            "force_max": float(tether["max_tether_force"]),
        },
        "winch": {
            "speed_min": float(drum["min_tether_speed"]),
            "speed_max": float(drum["max_tether_speed"]),
            "acceleration_max": float(drum["max_winch_acceleration"]),
            # tether-referred drum + drive inertia: the TU Delft GS1 drivetrain
            # (Fechner 2016, Tab. 4.1), as system.yaml documents
            "inertia_mass": float(drum["inertia_equivalent_mass"]),
        },
        "shapes": shapes,
        # the wind the optimal cycles were computed in (AWETrim profile_laws.explog_law)
        "wind": {"model": "explog", "height_ref": float(profile["height_ref"]),
                 "z0": float(profile["z0"]), "alpha": float(profile["alpha"])},
        "optimum": optimum,
    }
    coeffs = None
    if coeffs_path.exists():
        coeffs = export_coeffs_6dof(coeffs_path)
    else:
        print(f"no 6-DOF coefficients: {coeffs_path} missing (model '6dof' unavailable)")
    write_kite_data(args.out, data, coeffs)
    write_variants(args.out, variants)
    print(f"wrote {args.out} ({len(shapes['u_p'])} x {len(shapes['u_s'])} deformed shapes, "
          f"{len(shapes['ribs'])} ribs, {len(shapes['lines'])} bridle segments)")


if __name__ == "__main__":
    main()
