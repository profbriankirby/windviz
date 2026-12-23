"""
windviz.live.homework -- call YOUR homework functions for the live view, once, at start-up.

The live view never needs the course's answers: it runs the functions in your windpower package on
the turbine data that ships with it (windpower/data, the same files your homework reads) and the
public visible cases (windviz.cases).  A function that passes its family's visible cases is
general (the hidden cases change the turbine), so a C or T function that passed on one turbine is
run here on either published turbine.

Functions (each returns (result, None) or (None, why); none of them raises):
  steady_schedule(pkg, turbine, U)    family C, operating_points(U_m_s, turbine): the IDEAL steady
                                      operating point at each wind speed U (m/s) -- pitch (deg),
                                      rotor speed (rad/s), electrical power (W), region, brake,
                                      Cp -- plus the turbine dict it was given (R_m, rho, ...)
  ct_table(pkg, turbine, lam, pitch)  family T, performance_tables(rotor, lambda_, pitch_deg,
                                      U_ref_m_s): your C_P and C_T on a grid of tip-speed ratio
                                      lambda = Omega R / U and pitch (deg)
  given_cp_table(pkg, turbine)        the performance table that ships with the package
                                      (windpower/data/tables/<turbine>.json: given data, the table
                                      family C's operating_points reads)
Units: SI, angles in deg, rotor speed in rad/s.  Packages: numpy.
"""

import json
from pathlib import Path

import numpy as np

TURBINES = ("NREL5MW", "IEA15MW")


def _ref_name(ref):
    """'NREL5MW' from {"$package": "data/tables/NREL5MW.json"} (or None)."""
    if isinstance(ref, dict) and "$package" in ref:
        return ref["$package"].rsplit("/", 1)[-1].split(".")[0]
    return None


def _case(letter, function, key, turbine):
    """The first visible case of family `letter` whose input `key` refers to `turbine`'s data file."""
    from windviz import cases
    for v in cases.families()[letter]["versions"]:
        for c in cases.visible(v):
            if c["function"] != function:
                continue
            ref = c["inputs"].get(key)
            if key == "turbine":
                ref = ref.get("cp_table") if isinstance(ref, dict) else None
            if _ref_name(ref) == turbine:
                return c
    return None


def _module(pkg, letter):
    from windviz import cases, student
    return student.load(pkg, cases.families()[letter]["file"])


def steady_schedule(pkg, turbine, U):
    """Your operating_points (family C) at the wind speeds U (m/s) for a published turbine."""
    from windviz import grading
    try:
        if turbine not in TURBINES:
            return None, "the steady operating point needs a published turbine's data (rated power, speed limits)"
        case = _case("C", "operating_points", "turbine", turbine)
        if case is None:
            return None, "no visible case of family C uses the %s" % turbine
        mod = _module(pkg, "C")
        if mod is None:
            return None, "no %s in your windpower folder" % "operating_point.py"
        U = np.asarray(U, float)
        ok, out = grading.call(mod, "operating_points", dict(case["inputs"], U_m_s=U.tolist()), case["output_names"])
        if not ok:
            return None, "your operating_points failed on the %s: %s" % (turbine, out)
        res = {k: np.asarray(out[k], float) for k in case["output_names"]}
        if any(v.shape != U.shape for v in res.values()):
            return None, "your operating_points returned lists of the wrong length"
        res["U_m_s"] = U
        res["turbine"] = {k: v for k, v in case["inputs"]["turbine"].items() if k != "cp_table"}
        return res, None
    except Exception as e:                              # never stop the view
        return None, "could not run your operating_points (%s: %s)" % (type(e).__name__, e)


def ct_table(pkg, turbine, lam, pitch):
    """Your performance_tables (family T) on the grid lam x pitch for a published turbine's rotor:
    {"lambda", "pitch_deg", "Cp", "CT"} with Cp, CT of shape (len(lam), len(pitch))."""
    from windviz import grading
    try:
        case = _case("T", "performance_tables", "rotor", turbine)
        if case is None:
            return None, "no visible case of family T uses the %s rotor" % turbine
        mod = _module(pkg, "T")
        if mod is None:
            return None, "no tables.py in your windpower folder"
        lam, pitch = np.asarray(lam, float), np.asarray(pitch, float)
        ok, out = grading.call(mod, "performance_tables",
                               dict(case["inputs"], lambda_=lam.tolist(), pitch_deg=pitch.tolist()), ["Cp", "CQ", "CT"])
        if not ok:
            return None, "your performance_tables failed on the %s: %s" % (turbine, out)
        Cp, CT = np.asarray(out["Cp"], float), np.asarray(out["CT"], float)
        if CT.shape == (pitch.size, lam.size):           # accept the transposed layout too
            Cp, CT = Cp.T, CT.T
        if CT.shape != (lam.size, pitch.size):
            return None, "your performance_tables returned tables of shape %s" % (CT.shape,)
        return {"lambda": lam, "pitch_deg": pitch, "Cp": Cp, "CT": CT}, None
    except Exception as e:
        return None, "could not run your performance_tables (%s: %s)" % (type(e).__name__, e)


def given_cp_table(pkg, turbine):
    """The package's own performance table for `turbine` (given data), or None."""
    try:
        d = json.loads((Path(pkg) / "data" / "tables" / ("%s.json" % turbine)).read_text(encoding="utf-8"))
        return {"lambda": np.asarray(d["lambda"], float), "pitch_deg": np.asarray(d["pitch_deg"], float),
                "Cp": np.asarray(d["Cp"], float)}, None
    except Exception as e:
        return None, "no performance table for the %s in your package (%s)" % (turbine, e)


def bilinear(tab, key, lam, pitch):
    """tab[key] at (lam, pitch) by bilinear interpolation on the table's grid (clipped to its edges)."""
    L, P, Z = tab["lambda"], tab["pitch_deg"], tab[key]
    x = np.clip(lam, L[0], L[-1])
    y = np.clip(pitch, P[0], P[-1])
    i = int(np.clip(np.searchsorted(L, x) - 1, 0, L.size - 2))
    j = int(np.clip(np.searchsorted(P, y) - 1, 0, P.size - 2))
    tx = (x - L[i]) / (L[i + 1] - L[i])
    ty = (y - P[j]) / (P[j + 1] - P[j])
    return float((1 - tx) * (1 - ty) * Z[i, j] + tx * (1 - ty) * Z[i + 1, j]
                 + (1 - tx) * ty * Z[i, j + 1] + tx * ty * Z[i + 1, j + 1])
