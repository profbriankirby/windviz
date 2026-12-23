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
                                      family C's operating_points reads): Cp, and CQ, CT
  turbine_sheet(pkg, turbine)         the package's turbine data sheet (windpower/data/turbines):
                                      inertia, torque-law constants, generator efficiency, ...
  torque_stepper(pkg, sheet)          family E, torque_step(state, Omega_meas_rad_s, pitch_deg,
                                      dt_s, params): your sampled torque controller, checked on a
                                      short speed ramp; returned with the sheet's torque-law params
  generator_curve(pkg, params, Om)    family E, generator_torque: your static torque law at pitch 0
                                      on rotor speeds Om (rad/s), for the torque-speed chart
  turbulence_bank(turbine)            rotor-averaged turbulent winds from the public visible cases of
                                      the course's capstone (control H), normalized (see there)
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
        tab = {"lambda": np.asarray(d["lambda"], float), "pitch_deg": np.asarray(d["pitch_deg"], float)}
        for k in ("Cp", "CQ", "CT"):
            if k in d:
                tab[k] = np.asarray(d[k], float)
        return tab, None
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


def turbine_sheet(pkg, turbine):
    """The package's turbine data sheet for `turbine` (given data), or None."""
    try:
        return json.loads((Path(pkg) / "data" / "turbines" / ("%s.json" % turbine)).read_text(encoding="utf-8")), None
    except Exception as e:
        return None, "no turbine data sheet for the %s in your package (%s)" % (turbine, e)


def torque_stepper(pkg, sheet):
    """Your family-E torque_step and the sheet's torque-law params, after a short check: 40 samples
    of a speed ramp from below cut-in to above rated must give finite, non-positive torques
    (Q_gen <= 0: the generator brakes the rotor) and carry the state from sample to sample."""
    try:
        mod = _module(pkg, "E")
        if mod is None:
            return None, "no torque_law.py in your windpower folder"
        fn = getattr(mod, "torque_step", None)
        if not callable(fn):
            return None, "your torque_law.py has no torque_step (the live loop calls it once per step)"
        params = dict(sheet["torque_law"])
        state = None
        for Om in np.linspace(0.3, 1.3, 40) * params["Omega_rated_rad_s"]:
            out, state = fn(state, float(Om), 0.0, 0.05, params)
            q = float(out["Q_gen_Nm"])
            if not np.isfinite(q) or q > 1e-6 * params["Q_max_Nm"]:
                return None, "your torque_step returned Q_gen_Nm = %r on a speed ramp (it must be <= 0)" % q
        return (fn, params), None
    except Exception as e:
        return None, "could not run your torque_step (%s: %s)" % (type(e).__name__, e)


def generator_curve(pkg, params, Om):
    """Your generator_torque (family E) at pitch 0 on rotor speeds Om (rad/s): (Q_gen_Nm, region)."""
    try:
        mod = _module(pkg, "E")
        out = mod.generator_torque([float(x) for x in Om], [0.0] * len(Om), params)
        return (np.asarray(out["Q_gen_Nm"], float), np.asarray(out["region"], float)), None
    except Exception as e:
        return None, "could not run your generator_torque (%s: %s)" % (type(e).__name__, e)


def sigma_iec(U, I_ref=0.14):
    """Standard deviation of the hub-height wind (m/s) in the IEC normal turbulence model:
    sigma_1 = I_ref (0.75 U + 5.6 m/s), I_ref = 0.14 for turbulence class B (IEC 61400-1 ed. 3,
    6.3.1.3)."""
    return I_ref * (0.75 * np.asarray(U, float) + 5.6)


def turbulence_bank(turbine):
    """Turbulent rotor-averaged winds for the live loop, taken from the public visible cases of the
    capstone (control H: 'turbulence, mean X m/s', 5 min each at 0.05 s) for `turbine` (or the
    other published turbine if it has none).  Each wind U(t) with mean Ubar is normalized as
        f(t) = (U(t) - Ubar) / sigma_1(Ubar)       (sigma_1: sigma_iec)
    so the live loop can rebuild a wind at any mean speed U and turbulence scale s,
        U(t) = U + s sigma_1(U) f(t),
    keeping the case's own rotor averaging (the rotor-averaged wind varies less than the hub point).
    The last 10 s are cross-faded into the first 10 s, so each record loops without a jump.
    Returns ({"dt_s", "means": [Ubar...], "f": [array...]}, None) or (None, why)."""
    try:
        from windviz import cases
        found = {}
        for want in (turbine,) + tuple(x for x in TURBINES if x != turbine):
            for v in cases.families().get("H", {}).get("versions", []):
                for c in cases.visible(v):
                    if c["function"] != "controller_step" or "turbulence, mean" not in c.get("name", ""):
                        continue
                    if _ref_name(c["inputs"].get("sheet")) != want:
                        continue
                    U = np.asarray(c["inputs"]["U_rotor"], float)
                    found[round(float(U.mean()), 1)] = (U, float(c["inputs"]["dt_s"]))
            if found:
                break
        if not found:
            return None, "no turbulent winds among the visible cases (family H): the wind is steady"
        means, fs, dt = [], [], None
        for Ubar in sorted(found):
            U, dt = found[Ubar]
            f = (U - Ubar) / sigma_iec(Ubar)
            N = int(round(10.0 / dt))
            w = np.linspace(0.0, 1.0, N)
            g = f[:f.size - N].copy()
            g[:N] = w * f[:N] + (1.0 - w) * f[f.size - N:]
            means.append(Ubar)
            fs.append(g)
        return {"dt_s": dt, "means": means, "f": fs}, None
    except Exception as e:
        return None, "could not read the turbulent winds (%s: %s)" % (type(e).__name__, e)
