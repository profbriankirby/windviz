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
  turbulence_bank(turbine)            rotor-averaged and hub-point (nacelle) turbulent winds from the
                                      public visible cases of the capstone (control H), normalized
  section_tables(pkg, turbine, frac)  family T, bem_sections(rotor, U_m_s, Omega_rad_s, pitch_deg): YOUR
                                      BEM at the blade section nearest frac R, tabulated over tip-speed
                                      ratio and pitch, for the page's section inset
  controller(pkg, sheet, table)       family H, controller_params(sheet, table) and
                                      controller_step(state, meas, params): your whole controller
                                      (your E, F and G inside), checked on a few steps at rest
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
    The nacelle (hub-point) wind of the same case, which the controller measures, is normalized
    the same way ("f_nacelle"; same Ubar and sigma_1).
    Returns ({"dt_s", "means": [Ubar...], "f": [array...], "f_nacelle": [array...]}, None) or
    (None, why)."""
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
                    Un = np.asarray(c["inputs"].get("U_nacelle", U), float)
                    found[round(float(U.mean()), 1)] = (U, Un, float(c["inputs"]["dt_s"]))
            if found:
                break
        if not found:
            return None, "no turbulent winds among the visible cases (family H): the wind is steady"
        means, fs, fns, dt = [], [], [], None

        def loop(f, N):
            w = np.linspace(0.0, 1.0, N)
            g = f[:f.size - N].copy()
            g[:N] = w * f[:N] + (1.0 - w) * f[f.size - N:]
            return g
        for Ubar in sorted(found):
            U, Un, dt = found[Ubar]
            N = int(round(10.0 / dt))
            means.append(Ubar)
            fs.append(loop((U - Ubar) / sigma_iec(Ubar), N))
            fns.append(loop((Un - Ubar) / sigma_iec(Ubar), N))
        return {"dt_s": dt, "means": means, "f": fs, "f_nacelle": fns}, None
    except Exception as e:
        return None, "could not read the turbulent winds (%s: %s)" % (type(e).__name__, e)


def raw_table(pkg, turbine):
    """The package's performance table as it is stored (plain lists): what controller_params gets."""
    try:
        return json.loads((Path(pkg) / "data" / "tables" / ("%s.json" % turbine)).read_text(encoding="utf-8")), None
    except Exception as e:
        return None, "no performance table for the %s in your package (%s)" % (turbine, e)


def controller(pkg, sheet, table):
    """Your family-H controller: (controller_step, params) with params = your
    controller_params(sheet, table), after a check of 20 steps with the rotor parked in an 8 m/s
    wind (the commands must be finite numbers; Q_gen_Nm <= 0)."""
    try:
        mod = _module(pkg, "H")
        if mod is None:
            return None, "no controller.py in your windpower folder"
        for name in ("controller_params", "controller_step"):
            if not callable(getattr(mod, name, None)):
                return None, "your controller.py has no %s" % name
        params = mod.controller_params(sheet, table)
        state = None
        for k in range(20):
            meas = {"t_s": 0.05 * k, "dt_s": 0.05, "Omega_rad_s": 0.0,
                    "pitch_deg": float(sheet["operation"].get("feather_deg", 90.0)), "U_m_s": 8.0}
            cmd, state = mod.controller_step(state, meas, params)
            q, dem = float(cmd["Q_gen_Nm"]), float(cmd["pitch_dem_deg"])
            if not (np.isfinite(q) and np.isfinite(dem)) or q > 1e-6:
                return None, "your controller_step returned Q_gen_Nm = %r, pitch_dem_deg = %r at rest" % (q, dem)
        return (mod.controller_step, params), None
    except Exception as e:
        return None, "could not run your controller (%s: %s)" % (type(e).__name__, e)


def section_tables(pkg, turbine, frac=2.0 / 3.0, lam=None, pitch=None, U_ref=10.0):
    """Your BEM (family T, bem_sections) at the blade section nearest frac R, tabulated for the live
    view's section inset: bem_sections is run once per (lambda, beta) on the grid, at U_ref with
    Omega = lambda U_ref / R, and the section's values are kept.  The flow angles and inductions
    depend on lambda and beta only (Reynolds-number effects neglected), and the loads scale with
    U^2, so the inset rebuilds any operating point:
        a, a', phi, alpha, C_L, C_D:  bilinear in (lambda, beta)
        Fn'(U) = fn U^2,  Ft'(U) = ft U^2,   fn = Fn'(U_ref) / U_ref^2   (N/m per (m/s)^2)
    Returns ({"r_m", "lambda", "pitch_deg", "a", "ap", "phi_deg", "alpha_deg", "cl", "cd", "fn", "ft"},
    None) or (None, why)."""
    from windviz import grading
    try:
        case = _case("T", "bem_sections", "rotor", turbine)
        if case is None:
            return None, "no visible case of family T runs bem_sections on the %s rotor" % turbine
        mod = _module(pkg, "T")
        if mod is None or not callable(getattr(mod, "bem_sections", None)):
            return None, "no bem_sections in your windpower folder"
        rot = json.loads((Path(pkg) / case["inputs"]["rotor"]["$package"]).read_text(encoding="utf-8"))
        bl = rot.get("blade", rot)
        R, r = float(bl["R"]), np.asarray(bl["r_m"], float)
        k = int(np.argmin(np.abs(r - frac * R)))
        # 15 x 12 = 180 calls of your bem_sections (about 10 s; each call solves every section)
        lam = np.arange(1.0, 22.01, 1.5) if lam is None else np.asarray(lam, float)
        pitch = np.arange(-2.0, 31.01, 3.0) if pitch is None else np.asarray(pitch, float)
        keys = ("a", "ap", "phi_deg", "alpha_deg", "cl", "cd", "Fn_N_m", "Ft_N_m")
        out = {q: np.zeros((lam.size, pitch.size)) for q in keys}
        base = grading.resolve_inputs(dict(case["inputs"]), mod)     # the rotor (with its polars) read once
        for i, L in enumerate(lam):
            for j, b in enumerate(pitch):
                try:
                    res = mod.bem_sections(**dict(base, U_m_s=U_ref, Omega_rad_s=float(L * U_ref / R), pitch_deg=float(b)))
                except Exception as e:
                    return None, "your bem_sections failed at lambda %g, pitch %g deg: %s: %s" % (L, b, type(e).__name__, e)
                for q in keys:
                    out[q][i, j] = float(res[q][k])
        return {"r_m": float(r[k]), "lambda": lam, "pitch_deg": pitch, "a": out["a"], "ap": out["ap"],
                "phi_deg": out["phi_deg"], "alpha_deg": out["alpha_deg"], "cl": out["cl"], "cd": out["cd"],
                "fn": out["Fn_N_m"] / U_ref ** 2, "ft": out["Ft_N_m"] / U_ref ** 2}, None
    except Exception as e:
        return None, "could not run your bem_sections (%s: %s)" % (type(e).__name__, e)
