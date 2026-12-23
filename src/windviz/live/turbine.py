"""
windviz.live.turbine -- the turbine the live view draws: its outer geometry as plain data.

Two kinds of turbine:
  published   the course's reference turbines (NREL 5-MW, IEA 15-MW) from their published windIO
              descriptions, exported by tools/export_turbines.py into data/turbines/<name>.json:
              blade planform (chord, twist, section offset, prebend, relative thickness) and its
              airfoils, hub diameter and precone, shaft tilt, overhang, tower (and monopile) diameters
  your rotor  the blade you designed in family B (windpower/blade.json) on the rotor of the B version
              it meets (blade count, radius, hub radius, airfoil shapes).  B designs only a rotor, so
              its tower, hub and nacelle are GENERIC: scaled from the rotor radius by the rules below
              (labeled as such in the view).

The data dict (keys used by windviz.live.mesh):
  name, title, source, offshore (bool), B, hub_height_m,
  hub {diameter_m, cone_deg, tilt_deg, overhang_m, tt_hub_m, drivetrain},
  blade {s, z_m, chord_m, twist_deg, offset_m, prebend_m, rthick, airfoils [[s, name], ...]},
  airfoils {name: {xc, yu, yl, rthick}}  (x/c from the leading edge; suction and pressure y/c),
  tower {z_m, D_m}, optional monopile {z_m, D_m}, operation {rated_rpm, rated_power_W}, notes [...]
Units: m, deg, rpm, W.  Packages: numpy.
"""

import json
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[1] / "data" / "turbines"
N_SIDE = 41                 # outline points per airfoil surface (the same as the exported turbines)

# Generic support structure for a rotor that has none (family B designs only the rotor).  Ratios
# typical of three-bladed upwind turbines (from the two reference turbines above: hub height /
# rotor radius 1.24-1.43, tower base diameter / radius 0.083-0.095): illustrative, not a design.
GENERIC = {"hub_height_over_R": 1.4, "tower_base_D_over_R": 0.09, "tower_top_D_over_R": 0.055,
           "hub_D_over_R": 0.065, "cone_deg": 2.5, "tilt_deg": 5.0, "overhang_over_R": 0.08,
           "tt_hub_over_R": 0.035}


# ---------------------------------------------------------------------------
# 1. Published turbines
# ---------------------------------------------------------------------------
def available():
    """Names of the published turbines shipped with windviz."""
    return sorted(p.stem for p in DATA.glob("*.json"))


def load(name):
    """The published turbine `name` (e.g. 'IEA15MW'), as the data dict of the module header."""
    p = DATA / ("%s.json" % name)
    if not p.exists():
        raise KeyError("no turbine %r in windviz (have: %s)" % (name, ", ".join(available())))
    d = json.loads(p.read_text(encoding="utf-8"))
    d["notes"] = ["Blade, tower and hub size: published (%s)." % d["source"],
                  "Hub and nacelle SHAPES are illustrative (the descriptions give only their sizes)."]
    return d


def tip_radius(d):
    """Rotor tip radius in the rotor plane (m): hub radius + blade length, times cos(precone)."""
    return (d["hub"]["diameter_m"] / 2 + d["blade"]["z_m"][-1]) * np.cos(np.radians(d["hub"]["cone_deg"]))


# ---------------------------------------------------------------------------
# 2. A student's rotor (family B) on a generic support structure
# ---------------------------------------------------------------------------
def resample_outline(x, y):
    """Outline (x/c, y/c) given as one loop (trailing edge -> one surface -> leading edge -> the
    other surface -> trailing edge), resampled at N_SIDE cosine-spaced x/c per side.  Returns
    x/c and the suction-side and pressure-side y/c, from the leading edge to the trailing edge."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    i_le = int(np.argmin(x))
    a_x, a_y = x[:i_le + 1][::-1], y[:i_le + 1][::-1]
    b_x, b_y = x[i_le:], y[i_le:]
    if np.mean(a_y) < np.mean(b_y):                   # suction side = the side with positive y
        a_x, a_y, b_x, b_y = b_x, b_y, a_x, a_y
    xc = 0.5 * (1.0 - np.cos(np.linspace(0.0, np.pi, N_SIDE)))
    oa, ob = np.argsort(a_x), np.argsort(b_x)
    return xc, np.interp(xc, a_x[oa], a_y[oa]), np.interp(xc, b_x[ob], b_y[ob])


def from_design(blade, design, version):
    """The data dict of a student's rotor: blade = the contents of windpower/blade.json
    (r_m, chord_m, twist_deg, airfoil), design = windviz.cases.design(version) (the version's rules,
    rotor and airfoil shapes).  Tower, hub and nacelle generic (GENERIC above)."""
    spec = design["design"]
    R, r_hub, B = float(spec["R_m"]), float(spec["r_hub_m"]), int(spec["B"])
    r = np.asarray(blade["r_m"], float)
    names = list(blade["airfoil"])
    # stations from the hub to the tip: the first and last sections repeated at the hub and the tip
    r_all = np.concatenate([[r_hub], r, [R]])
    chord = np.concatenate([[blade["chord_m"][0]], blade["chord_m"], [blade["chord_m"][-1]]])
    twist = np.concatenate([[blade["twist_deg"][0]], blade["twist_deg"], [blade["twist_deg"][-1]]])
    names = [names[0]] + names + [names[-1]]
    foils = {}
    for n in sorted(set(names)):
        c = design["airfoil_coords"][n]
        xc, yu, yl = resample_outline(c["xc"], c["yc"])
        foils[n] = {"xc": list(xc), "yu": list(yu), "yl": list(yl), "rthick": float(np.max(yu - yl))}
    L = r_all - r_hub
    s = L / L[-1]
    g = GENERIC
    z_top = g["hub_height_over_R"] * R - g["tt_hub_over_R"] * R
    return {"name": "your_rotor", "title": "your blade (%s) on a generic tower" % version,
            "source": "your windpower/blade.json and the %s rotor" % version, "offshore": False,
            "B": B, "hub_height_m": g["hub_height_over_R"] * R,
            "hub": {"diameter_m": 2 * r_hub, "cone_deg": g["cone_deg"], "tilt_deg": g["tilt_deg"],
                    "overhang_m": g["overhang_over_R"] * R, "tt_hub_m": g["tt_hub_over_R"] * R,
                    "drivetrain": "generic"},
            "blade": {"s": list(s), "z_m": list(L), "chord_m": list(chord), "twist_deg": list(twist),
                      "offset_m": list(0.25 * chord),        # pitch axis at the quarter chord
                      "prebend_m": [0.0] * len(s),
                      "rthick": [foils[n]["rthick"] for n in names],
                      "airfoils": [[float(si), n] for si, n in zip(s, names)]},
            "airfoils": foils,
            "tower": {"z_m": [0.0, z_top], "D_m": [g["tower_base_D_over_R"] * R, g["tower_top_D_over_R"] * R]},
            "operation": {"rated_rpm": None, "rated_power_W": None},
            "notes": ["Blade: your blade.json on the %s rotor (%d blades, R = %.2f m)." % (version, B, R),
                      "Tower, hub and nacelle are GENERIC, scaled from the rotor radius (B designs only a rotor)."]}
