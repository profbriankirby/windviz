"""
export_turbines.py -- (instructor tool) write the published outer geometry of the course's turbines
into windviz, so the live view (windviz.live) can draw each turbine to scale with its real blade.

Method: read each turbine's windIO 2.0 description (the published ontology files kept in
turbine_dynamics/data) and keep only what a drawing needs, resampled onto a few fixed grids:
  blade   chord c(s), aerodynamic twist theta(s), section offset (leading edge to the reference
          axis, along the chord), prebend x_ref(s), relative thickness t/c(s), on the span
          fraction s of the reference axis; and the airfoils named along the span (name, position s)
  airfoils outlines (x/c, y/c) from the trailing edge over the suction side to the leading edge and
          back along the pressure side, resampled to N_SIDE points per side (cosine spacing, dense at
          the leading edge); relative thickness
  hub     diameter, precone; drivetrain uptilt, overhang, tower top to hub height
  tower   outer diameter D(z) at heights z above mean sea level (or ground); the monopile too
  operation rated rotor speed and rated electrical power, from the course's turbine data sheets
No structural, aerodynamic-polar or controller data are kept: the file is a drawing, not a model.

Sources (published, Apache-2.0):
  IEA 15-MW: IEA Wind TCP Task 37, IEA-15-240-RWT, WT_Ontology/IEA-15-240-RWT.yaml (Gaertner et al.
    2020, NREL/TP-5000-75698)
  NREL 5-MW: WISDEM examples, nrel5mw.yaml (Jonkman et al. 2009, NREL/TP-500-38060)
  rated speeds and powers: turbine_courseware 3_support/package/windpower/data/turbines/<name>.json
Outputs: src/windviz/data/turbines/<name>.json.  Usage: python tools/export_turbines.py.
Units: m, deg, rpm, W.  Packages: numpy, pyyaml (instructor side only).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TDYN_DATA = "../turbine_dynamics/data"          # where the windIO files are kept
SHEETS = "../turbine_courseware/3_support/package/windpower/data/turbines"
TURBINES = {   # name: (windIO file, title, offshore?, source text)
    "IEA15MW": ("IEA15MW/windio/IEA-15-240-RWT.yaml", "IEA 15-MW reference turbine (monopile)", True,
                "IEA Wind TCP Task 37, IEA-15-240-RWT windIO ontology (Apache-2.0); Gaertner et al. 2020, NREL/TP-5000-75698"),
    "NREL5MW": ("NREL5MW/windio/nrel5mw.yaml", "NREL 5-MW reference turbine (land-based)", False,
                "WISDEM example nrel5mw.yaml (Apache-2.0); Jonkman et al. 2009, NREL/TP-500-38060"),
}
N_SPAN = 61          # span stations kept (denser near the root and the tip)
N_SIDE = 41          # outline points per airfoil surface (leading edge to trailing edge)

# ---------------------------------------------------------------------------
# 1. Helpers
# ---------------------------------------------------------------------------
import json                  # noqa: E402
from pathlib import Path     # noqa: E402

import numpy as np           # noqa: E402
import yaml                  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "src" / "windviz" / "data" / "turbines"


def on_grid(entry, s):
    """A windIO {grid, values} entry interpolated linearly at the fractions s."""
    return np.interp(s, entry["grid"], entry["values"])


def span_grid(n):
    """Span fractions 0..1, half-cosine spaced so the root and the tip are resolved."""
    return 0.5 * (1.0 - np.cos(np.linspace(0.0, np.pi, n)))


def resample_outline(x, y):
    """Outline (x/c, y/c) given TE -> suction side -> LE -> pressure side -> TE, resampled to
    N_SIDE points per side at cosine-spaced x/c (dense at the leading edge).  Returns the upper
    (suction) and lower (pressure) y/c at the common x/c, from the leading edge to the trailing edge."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    i_le = int(np.argmin(x))                         # leading edge: the smallest x/c
    up_x, up_y = x[:i_le + 1][::-1], y[:i_le + 1][::-1]      # LE -> TE along the first surface
    lo_x, lo_y = x[i_le:], y[i_le:]                          # LE -> TE along the second surface
    if np.mean(up_y) < np.mean(lo_y):                # make "upper" the suction (positive y) side
        up_x, up_y, lo_x, lo_y = lo_x, lo_y, up_x, up_y
    xc = 0.5 * (1.0 - np.cos(np.linspace(0.0, np.pi, N_SIDE)))
    o_u, o_l = np.argsort(up_x), np.argsort(lo_x)
    yu = np.interp(xc, up_x[o_u], up_y[o_u])
    yl = np.interp(xc, lo_x[o_l], lo_y[o_l])
    return xc, yu, yl


def r6(a):
    """A list rounded to 6 significant decimals (keeps the JSON small)."""
    return [round(float(v), 6) for v in np.atleast_1d(a)]


# ---------------------------------------------------------------------------
# 2. Export each turbine
# ---------------------------------------------------------------------------
for name, (rel, title, offshore, source) in TURBINES.items():
    wio = yaml.safe_load((REPO / TDYN_DATA / rel).read_text(encoding="utf-8"))
    comp, asm = wio["components"], wio["assembly"]
    bl, sh = comp["blade"], comp["blade"]["outer_shape"]
    s = span_grid(N_SPAN)
    z_ref = on_grid(bl["reference_axis"]["z"], s)                # blade length along its axis (m)
    blade = {"s": r6(s), "z_m": r6(z_ref - z_ref[0]),
             "chord_m": r6(on_grid(sh["chord"], s)),
             "twist_deg": r6(on_grid(sh["twist"], s)),          # windIO 2.0 gives degrees
             "offset_m": r6(on_grid(sh["section_offset_y"], s)),  # leading edge to reference axis
             "prebend_m": r6(on_grid(bl["reference_axis"]["x"], s)),   # + downwind (toward the tower)
             "rthick": r6(on_grid(sh["rthick"], s)),
             "airfoils": [[round(a["spanwise_position"], 6), a["name"]] for a in sh["airfoils"]]}
    foils = {}
    for a in wio["airfoils"]:
        xc, yu, yl = resample_outline(a["coordinates"]["x"], a["coordinates"]["y"])
        foils[a["name"]] = {"xc": r6(xc), "yu": r6(yu), "yl": r6(yl), "rthick": float(a["rthick"])}
    dt = comp["drivetrain"]["outer_shape"]
    tw = comp["tower"]
    tower = {"z_m": r6(on_grid(tw["reference_axis"]["z"], np.linspace(0, 1, 41))),
             "D_m": r6(on_grid(tw["outer_shape"]["outer_diameter"], np.linspace(0, 1, 41)))}
    out = {"name": name, "title": title, "source": source, "offshore": offshore,
           "B": int(asm["number_of_blades"]), "hub_height_m": float(asm["hub_height"]),
           "hub": {"diameter_m": float(comp["hub"]["diameter"]), "cone_deg": float(comp["hub"]["cone_angle"]),
                   "tilt_deg": float(dt["uptilt"]), "overhang_m": float(dt["overhang"]),
                   "tt_hub_m": float(dt["distance_tt_hub"]),
                   "drivetrain": asm.get("drivetrain", "")},
           "blade": blade, "airfoils": foils, "tower": tower}
    if "monopile" in comp:
        mp = comp["monopile"]
        out["monopile"] = {"z_m": r6(on_grid(mp["reference_axis"]["z"], np.linspace(0, 1, 21))),
                           "D_m": r6(on_grid(mp["outer_shape"]["outer_diameter"], np.linspace(0, 1, 21)))}
    op = json.loads((REPO / SHEETS / ("%s.json" % name)).read_text(encoding="utf-8"))["operation"]
    out["operation"] = {"rated_rpm": round(op["rotor_speed_ref_rad_s"] * 30.0 / np.pi, 4),
                        "rated_power_W": float(op["rated_power_W"])}
    R = out["hub"]["diameter_m"] / 2 + blade["z_m"][-1]
    (OUT / ("%s.json" % name)).write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print("%-8s blade %.1f m (tip radius about %.1f m), %d airfoils, tower top %.1f m, hub %.1f m, %.2f rpm rated"
          % (name, blade["z_m"][-1], R, len(foils), tower["z_m"][-1], out["hub_height_m"], out["operation"]["rated_rpm"]))
print("Wrote", OUT)
