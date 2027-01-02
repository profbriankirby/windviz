"""
export_senvion_turbines.py -- (instructor tool) write the Senvion MM92 (Kelmarsh) and MM82
(Penmanshiel) into windviz: a drawing of each turbine for the live view, and the calibrated
steady performance its level-11 day replay needs.

Method: read each turbine's SCADA-calibrated blade file from turbine_aerodynamics (step 8,
decision 18: a Glauert-optimum blade fitted to the turbine's SCADA -- the MM92 to its
C_P(lambda, beta) cells, the MM82 to its operating curves; a performance model, not the real
geometry) and keep:
  drawing      (data/turbines/<name>.json, the format of export_turbines.py)
    blade      chord c(s), twist theta(s), pitch-axis offset (0.5 c in the root cylinder, 0.4 c
               outboard, as the NREL 5-MW's), no prebend, relative thickness t/c(s) from the
               airfoil layout, on the span fraction s from the root (r_hub) to the tip (R); the
               section values are the fit's section mid-points, extended to the root (the
               cylinder chord) and the tip (the last two sections extrapolated, at least 0.3 m)
    airfoils   outlines of the layout's airfoils (the DU/NACA family the calibration used), copied
               from windviz's NREL 5-MW drawing (same airfoils)
    hub        diameter 2 r_hub (r_hub = R - published blade length); cone 0 deg, tilt 5 deg,
               overhang 3.5 m, tower top to hub 1.8 m: typical of 2-MW geared turbines, not Senvion
               data (assumptions, stated in the file)
    tower      a tubular steel tower to the hub height (Kelmarsh 78.5 m, Penmanshiel 59 m, from the
               SCADA turbine tables), diameter 4.3 m at the base to 3.0 m at the top (typical of
               2-MW towers; assumption)
    operation  rated rotor speed (the SCADA's held speed) and rated power (2050 kW)
  performance  (data/performance/<name>.json) the blade file's aerodynamic C_P and C_T tables over
               lambda x pitch, the controller limits the turbine used (rotor-speed range, design
               tip-speed ratio, rated power, drivetrain efficiency), the calibration method and its
               checks, and the sources
Sources: C. Plumley, Kelmarsh and Penmanshiel wind farm data, Cubico, Zenodo (CC BY 4.0), for the
SCADA behind the calibration; published specifications (thewindpower.net, wind-turbine-models.com,
REpower MM82 brochure); airfoil outlines and polars of the NREL 5-MW (Jonkman et al. 2009; Apache-2.0).
Outputs: src/windviz/data/turbines/MM92.json, MM82.json; src/windviz/data/performance/MM92.json,
MM82.json.  Usage: python tools/export_senvion_turbines.py.
Units: m, deg, rpm, W.  Packages: numpy.
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TAERO_DATA = "../turbine_aerodynamics/data"      # the step-8 blade files (data/<name>/<name>_blade.json)
TURBINES = {   # name: title, farm, hub height (m)
    "MM92": ("Senvion MM92 (Kelmarsh; SCADA-calibrated blade)", "Kelmarsh", 78.5),
    "MM82": ("Senvion MM82 (Penmanshiel; SCADA-calibrated blade)", "Penmanshiel", 59.0),
}
TOWER_D = (4.3, 3.0)        # tower diameter at base and top (m) -- assumption, typical 2-MW tower
HUB = {"cone_deg": 0.0, "tilt_deg": 5.0, "overhang_m": 3.5, "tt_hub_m": 1.8, "drivetrain": "Geared"}   # assumptions
N_SPAN = 41                 # span stations kept

# ---------------------------------------------------------------------------
# 1. Set-up
# ---------------------------------------------------------------------------
import json                  # noqa: E402
from pathlib import Path     # noqa: E402

import numpy as np           # noqa: E402

REPO = Path(__file__).resolve().parents[1]
OUT_T = REPO / "src" / "windviz" / "data" / "turbines"
OUT_P = REPO / "src" / "windviz" / "data" / "performance"
THICK = {"Cylinder1": 1.0, "Cylinder2": 1.0, "DU40_A17": 0.40, "DU35_A17": 0.35, "DU30_A17": 0.30,
         "DU25_A17": 0.25, "DU21_A17": 0.21, "NACA64_A17": 0.18}


# ---------------------------------------------------------------------------
# 2. One turbine
# ---------------------------------------------------------------------------
def export(name, title, farm, hub_height):
    bf = json.loads((REPO / TAERO_DATA / name / ("%s_blade.json" % name)).read_text(encoding="utf-8"))
    bl, tb = bf["blade"], bf["turbine"]
    R, r_hub = float(bl["R"]), float(bl["r_hub"])
    r = np.asarray(bl["r_m"], float)
    c, tw = np.asarray(bl["chord_m"], float), np.asarray(bl["twist_deg"], float)
    # extend to the root (the cylinder's chord and twist) and the tip (extrapolated, >= 0.3 m)
    c_tip = max(0.3, c[-1] + (c[-1] - c[-2]) / (r[-1] - r[-2]) * (R - r[-1]))
    rr = np.r_[r_hub, r, R]
    cc = np.r_[c[0], c, c_tip]
    tt = np.r_[tw[0], tw, tw[-1]]
    s = np.linspace(0.0, 1.0, N_SPAN)                                   # span fraction from the root
    rs = r_hub + s * (R - r_hub)
    chord = np.interp(rs, rr, cc)
    twist = np.interp(rs, rr, tt)
    # the airfoil layout [(r/R limit, airfoil)] of the calibration: the airfoil of each station
    layout = bf["blade"].get("layout") or [[0.08, "Cylinder1"], [0.20, "DU40_A17"], [0.30, "DU35_A17"],
                                           [0.40, "DU30_A17"], [0.55, "DU25_A17"], [0.70, "DU21_A17"],
                                           [1.00, "NACA64_A17"]]
    lim = np.array([float(x[0]) for x in layout])
    af = [layout[int(np.argmax(lim >= x / R - 1e-12))][1] for x in rs]
    rthick = np.array([THICK[a] for a in af])
    # smooth the thickness steps over a short transition (a drawing, not a model)
    k = np.ones(5) / 5.0
    rthick = np.convolve(np.r_[rthick[0], rthick[0], rthick, rthick[-1], rthick[-1]], k, mode="valid")
    frac = np.where(rthick > 0.9, 0.5, 0.4)                             # pitch-axis offset / chord
    # airfoil positions along the span (first station of each airfoil)
    names, pos = [], []
    for j, a in enumerate(af):
        if not names or names[-1] != a:
            names.append(a)
            pos.append(float(s[j]))
    airfoils_span = [[p, a] for p, a in zip(pos, names)] + [[1.0, names[-1]]]
    nrel = json.loads((OUT_T / "NREL5MW.json").read_text(encoding="utf-8"))
    zt = np.linspace(0.0, hub_height - HUB["tt_hub_m"], 21)
    drawing = {
        "name": name, "title": title,
        "source": "turbine_aerodynamics step 8 (SCADA-calibrated blade: %s); airfoil outlines of the NREL 5-MW "
                  "(Apache-2.0); hub and tower sizes assumed (typical 2-MW), not Senvion data" % bf["method"],
        "offshore": False, "B": int(bl["B"]), "hub_height_m": hub_height,
        "hub": dict(HUB, diameter_m=2.0 * r_hub),
        "blade": {"s": s.tolist(), "z_m": (s * (R - r_hub)).tolist(), "chord_m": chord.tolist(),
                  "twist_deg": twist.tolist(), "offset_m": (frac * chord).tolist(),
                  "prebend_m": [0.0] * N_SPAN, "rthick": rthick.tolist(), "airfoils": airfoils_span},
        "airfoils": {a: nrel["airfoils"][a] for a in dict.fromkeys(names)},
        "tower": {"z_m": zt.tolist(), "D_m": np.interp(zt, [0.0, zt[-1]], TOWER_D).tolist()},
        "operation": {"rated_rpm": float(tb["rotor_speed_rpm"][1]), "rated_power_W": float(tb["rated_power_W"])},
        "assumptions": "hub cone/tilt/overhang, tower diameters: typical 2-MW values, not Senvion data; blade: a "
                       "performance model fitted to SCADA, not the real geometry"}
    perf = {"name": name, "farm": farm, "method": bf["method"], "note": bf["note"],
            "R_m": R, "rated_power_W": float(tb["rated_power_W"]), "generator_efficiency": float(tb["generator_efficiency"]),
            "rotor_speed_rpm": [float(x) for x in tb["rotor_speed_rpm"]], "design_TSR": float(tb["design_TSR"]),
            "nacelle_wind_factor": float(tb["nacelle_wind_factor"]),
            "table": bf["table"], "checks": bf["checks"], "sources": bf["sources"]}
    OUT_T.mkdir(parents=True, exist_ok=True)
    OUT_P.mkdir(parents=True, exist_ok=True)
    (OUT_T / ("%s.json" % name)).write_text(json.dumps(drawing, indent=1), encoding="utf-8")
    (OUT_P / ("%s.json" % name)).write_text(json.dumps(perf, indent=1), encoding="utf-8")
    cp = np.asarray(bf["table"]["Cp"], float)
    print("  %s: rotor %.1f m (hub radius %.2f m), chord %.2f-%.2f m, twist %.1f to %.1f deg, hub height %g m, "
          "peak C_P (aero) %.3f; %s." % (name, 2 * R, r_hub, chord.min(), chord.max(), twist.min(), twist.max(),
                                         hub_height, cp.max(), bf["method"]))


# ---------------------------------------------------------------------------
# 3. Run
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    print("Writing the Senvion turbines into windviz (drawings and calibrated steady performance):")
    for n, (title, farm, hh) in TURBINES.items():
        export(n, title, farm, hh)
    print("Wrote %s/MM92.json, MM82.json and %s/MM92.json, MM82.json." % (OUT_T, OUT_P))
