"""
windviz.live.homework -- call YOUR homework functions for the live view, once, at start-up.

The live view never needs the course's answers: it runs the functions in your windpower package on
the turbine data that ships with it (windpower/data, the same files your homework reads) and the
public visible cases (windviz.cases).  A function that passes its family's visible cases is
general (the hidden cases change the turbine), so a C or T function that passed on one turbine is
run here on either published turbine.

Functions (each returns (result, None) or (None, why); none of them raises):
  steady_schedule(pkg, turbine, U)    module C, operating_points(U_m_s, turbine): the IDEAL steady
                                      operating point at each wind speed U (m/s) -- pitch (deg),
                                      rotor speed (rad/s), electrical power (W), region, brake,
                                      Cp -- plus the turbine dict it was given (R_m, rho, ...)
  ct_table(pkg, turbine, lam, pitch)  module T, performance_tables(rotor, lambda_, pitch_deg,
                                      U_ref_m_s): your C_P and C_T on a grid of tip-speed ratio
                                      lambda = Omega R / U and pitch (deg)
  given_cp_table(pkg, turbine)        the performance table that ships with the package
                                      (windpower/data/tables/<turbine>.json: given data, the table
                                      module C's operating_points reads): Cp, and CQ, CT
  turbine_sheet(pkg, turbine)         the package's turbine data sheet (windpower/data/turbines):
                                      inertia, torque-law constants, generator efficiency, ...
  torque_stepper(pkg, sheet)          module E, torque_step(state, Omega_meas_rad_s, pitch_deg,
                                      dt_s, params): your sampled torque controller, checked on a
                                      short speed ramp; returned with the sheet's torque-law params
  generator_curve(pkg, params, Om)    module E, generator_torque: your static torque law at pitch 0
                                      on rotor speeds Om (rad/s), for the torque-speed chart
  turbulence_bank(turbine)            rotor-averaged and hub-point (nacelle) turbulent winds from the
                                      public visible cases of the capstone (control H), normalized
  section_tables(pkg, turbine, frac)  module T, bem_sections(rotor, U_m_s, Omega_rad_s, pitch_deg): YOUR
                                      BEM at the blade section nearest frac R, tabulated over tip-speed
                                      ratio and pitch, for the page's section inset
  blade_structure(turbine)            the published blade's structure from the public visible cases of
                                      modules J and N: EI(s), cap depth h and modulus E, m(r), the
                                      blade-and-tower geometry, cap strengths and safety factors
  blade_functions(pkg, struct)        modules I, J, N: your flap_moment, tip_deflection,
                                      tip_clearance, fatigue_del and blade_modes, checked once
  support_structure(turbine)          the published drivetrain and tower (public K, L, M cases)
  support_functions(pkg, struct)      modules K, L, M for level 06 (see its docstring)
  campbell(pkg, turbine, parts)       modules O and P for level 07: the Campbell diagram -- your
                                      support_modes and soft_stiff_window (tower lines, window),
                                      blade_campbell over a sweep of rotor speeds (flap and edge
                                      lines), coleman at each speed (whirl seen from the nacelle),
                                      nP_crossings of every line with the rotor orders
  yaw_data(pkg, turbine)              module U for level 09: your fit_cos_exponent on the visible
                                      yawed-BEM tables (p, q), industrial_step, pi_step and
                                      yaw_metrics checked once, the visible controller settings and
                                      the nacelle wind-direction history
  controller(pkg, sheet, table)       module H, controller_params(sheet, table) and
                                      controller_step(state, meas, params): your whole controller
                                      (your E, F and G inside), checked on a few steps at rest
Units: SI, angles in deg, rotor speed in rad/s.  Packages: numpy.
"""

import json
import math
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
    """Your operating_points (module C) at the wind speeds U (m/s) for a published turbine."""
    from windviz import grading
    try:
        if turbine not in TURBINES:
            return None, "the steady operating point needs a published turbine's data (rated power, speed limits)"
        case = _case("C", "operating_points", "turbine", turbine)
        if case is None:
            return None, "no visible case of module C uses the %s" % turbine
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
    """Your performance_tables (module T) on the grid lam x pitch for a published turbine's rotor:
    {"lambda", "pitch_deg", "Cp", "CT"} with Cp, CT of shape (len(lam), len(pitch))."""
    from windviz import grading
    try:
        case = _case("T", "performance_tables", "rotor", turbine)
        if case is None:
            return None, "no visible case of module T uses the %s rotor" % turbine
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


def turbine_sheet(pkg, turbine, changes=None):
    """The package's turbine data sheet for `turbine` (given data), or None.  changes: None, or
    {"section.key": value} to replace given values before anything uses them -- a what-if on
    the DATA your functions read (level 08's resonance scenes: a faster pitch loop, a
    higher rated rotor speed); your functions themselves are untouched.  An unknown section or
    key raises KeyError, so a typo cannot silently change nothing."""
    try:
        sheet = json.loads((Path(pkg) / "data" / "turbines" / ("%s.json" % turbine)).read_text(encoding="utf-8"))
    except Exception as e:
        return None, "no turbine data sheet for the %s in your package (%s)" % (turbine, e)
    for path, value in (changes or {}).items():
        sec, key = path.split(".", 1)
        if key not in sheet[sec]:
            raise KeyError("turbine sheet has no %s" % path)
        sheet[sec][key] = value
    return sheet, None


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
    """Your generator_torque (module E) at pitch 0 on rotor speeds Om (rad/s): (Q_gen_Nm, region)."""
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
            return None, "no turbulent winds among the visible cases (module H): the wind is steady"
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
    """Your BEM (module T, bem_sections) at the blade section nearest frac R, tabulated for the live
    view's section inset: bem_sections is run once per (lambda, beta) on the grid, at U_ref with
    Omega = lambda U_ref / R, and the section's values are kept.  The flow angles and inductions
    depend on lambda and beta only (Reynolds-number effects neglected), and the loads scale with
    U^2, so the inset rebuilds any operating point:
        a, a', phi, alpha, C_L, C_D:  bilinear in (lambda, beta)
        Fn'(U) = fn U^2,  Ft'(U) = ft U^2,   fn = Fn'(U_ref) / U_ref^2   (N/m per (m/s)^2)
    Returns ({"r_m", "lambda", "pitch_deg", "a", "ap", "phi_deg", "alpha_deg", "cl", "cd", "fn", "ft",
    and for every section "r_all_m", "r_hub_m", "fn_all", "ft_all", "a_all", "ap_all", "phi_all",
    "alpha_all" of shape (lambda, pitch, section)}, None) or (None, why)."""
    from windviz import grading
    try:
        case = _case("T", "bem_sections", "rotor", turbine)
        if case is None:
            return None, "no visible case of module T runs bem_sections on the %s rotor" % turbine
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
        # every section (levels 05 and 09b): the same runs, kept for each section instead of only the inset's
        alls = {q: np.zeros((lam.size, pitch.size, r.size)) for q in ("Fn_N_m", "Ft_N_m", "a", "ap", "phi_deg", "alpha_deg")}
        base = grading.resolve_inputs(dict(case["inputs"]), mod)     # the rotor (with its polars) read once
        for i, L in enumerate(lam):
            for j, b in enumerate(pitch):
                try:
                    res = mod.bem_sections(**dict(base, U_m_s=U_ref, Omega_rad_s=float(L * U_ref / R), pitch_deg=float(b)))
                except Exception as e:
                    return None, "your bem_sections failed at lambda %g, pitch %g deg: %s: %s" % (L, b, type(e).__name__, e)
                for q in keys:
                    out[q][i, j] = float(res[q][k])
                for q in alls:
                    alls[q][i, j, :] = np.asarray(res[q], float)
        return {"r_m": float(r[k]), "lambda": lam, "pitch_deg": pitch, "a": out["a"], "ap": out["ap"],
                "phi_deg": out["phi_deg"], "alpha_deg": out["alpha_deg"], "cl": out["cl"], "cd": out["cd"],
                "fn": out["Fn_N_m"] / U_ref ** 2, "ft": out["Ft_N_m"] / U_ref ** 2,
                # every section (level 05): r (m), r_hub (m), Fn'/U_ref^2 of shape (lambda, pitch, section)
                "r_all_m": r.tolist(), "r_hub_m": float(bl.get("r_hub", r[0])), "fn_all": alls["Fn_N_m"] / U_ref ** 2,
                # every section's Ft'/U_ref^2 (N/m per (m/s)^2), inductions and flow angles (deg), level 09b
                "ft_all": alls["Ft_N_m"] / U_ref ** 2, "a_all": alls["a"], "ap_all": alls["ap"],
                "phi_all": alls["phi_deg"], "alpha_all": alls["alpha_deg"]}, None
    except Exception as e:
        return None, "could not run your bem_sections (%s: %s)" % (type(e).__name__, e)


def _case_inputs(letter, function, name_has):
    """Inputs of the first visible case of family `letter` running `function` whose name contains
    name_has (e.g. "IEA 15-MW"), or None."""
    from windviz import cases
    for v in cases.families()[letter]["versions"]:
        for c in cases.visible(v):
            if c["function"] == function and name_has in c.get("name", ""):
                return c["inputs"]
    return None


def blade_structure(turbine):
    """The published blade's structure for level 05, from the PUBLIC visible cases (no answers):
      J tip_deflection   s (m from the root), EI (N m^2)
      J stiffness_factor h (cap depth, m) at the same stations, E of the cap material (Pa)
      J cap_thickness    cap strengths Xc, Xt (Pa), partial factor gamma_m, S-N slope m
      J tip_clearance    blade length, hub radius, cone, tilt, overhang, prebend, hub height, tower
      N blade_modes      r, m (kg/m), EI_flap, EI_edge (N m^2)
      N section_properties  the laminate density (the densest material of the sample section)
    Returns (dict, None) or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "blade loads need a published turbine"
        td = _case_inputs("J", "tip_deflection", who)
        sf = _case_inputs("J", "stiffness_factor", who)
        ct = _case_inputs("J", "cap_thickness", who)
        tc = _case_inputs("J", "tip_clearance", who)
        bm = _case_inputs("N", "blade_modes", ": the " + who + "'s blade")   # not "a uniform beam as long as the ..."
        if not all((td, sf, ct, tc, bm)):
            return None, "the visible cases of J and N lack the %s's blade data" % who
        # laminate density for the axial (centrifugal + gravity) stress: the densest material of the
        # blade's sample section (N section_properties: the glass laminate, about 1850-1920 kg/m^3);
        # 1900 kg/m^3 if that case is missing
        sp = _case_inputs("N", "section_properties", who)
        rho = float(max(sp["rho_kg_m3"])) if sp and sp.get("rho_kg_m3") else 1900.0
        # mass per length at the structural stations (the N case is on its own stations s = r_m)
        m_s = np.interp(td["s_m"], bm["r_m"], bm["m_kg_m"]).tolist()
        return {"s_m": td["s_m"], "EI_Nm2": td["EI_Nm2"], "h_m": sf["h_m"], "E_Pa": sf["E_Pa"],
                "Xc_Pa": ct["Xc_Pa"], "Xt_Pa": ct["Xt_Pa"], "gamma_m": ct["gamma_m"], "m_SN": 10.0,
                "m_kg_m": m_s, "rho_lam_kg_m3": rho,
                "clearance_inputs": tc, "modes_inputs": bm}, None
    except Exception as e:
        return None, "could not read the blade data (%s: %s)" % (type(e).__name__, e)


def blade_functions(pkg, struct):
    """Your functions for level 05, each checked once on the published blade:
      J flap_moment(r_m, Fn_N_m, r_hub_m) -> M_Nm      J tip_deflection(s_m, EI_Nm2, M_Nm) -> delta_m
      J tip_clearance(**geometry) -> clearance_m       I fatigue_del(histories, repeats, m, n_eq) -> DEL
      N blade_modes(r_m, m_kg_m, EI_flap_Nm2, EI_edge_Nm2, n_modes) -> f_flap_Hz, f_edge_Hz
    Returns ({"flap_moment", "tip_deflection", "fatigue_del", "clearance0_m", "f_flap_Hz",
    "f_edge_Hz", "blade_mass_kg"}, None) or (None, why)."""
    try:
        J, I, N = _module(pkg, "J"), _module(pkg, "I"), _module(pkg, "N")
        for mod, name, fn in ((J, "J", "flap_moment"), (J, "J", "tip_deflection"), (J, "J", "tip_clearance"),
                              (I, "I", "fatigue_del"), (N, "N", "blade_modes")):
            if mod is None or not callable(getattr(mod, fn, None)):
                return None, "no %s (family %s) in your windpower folder" % (fn, name)
        c0 = J.tip_clearance(**struct["clearance_inputs"])
        md = N.blade_modes(**dict(struct["modes_inputs"], n_modes=2))
        return {"flap_moment": J.flap_moment, "tip_deflection": J.tip_deflection, "fatigue_del": I.fatigue_del,
                "clearance0_m": float(np.ravel(c0["clearance_m"])[0]),
                "f_flap_Hz": [float(x) for x in md["f_flap_Hz"]], "f_edge_Hz": [float(x) for x in md["f_edge_Hz"]],
                "blade_mass_kg": float(md["mass_kg"])}, None
    except Exception as e:
        return None, "could not run your blade functions (%s: %s)" % (type(e).__name__, e)


# ---------------------------------------------------------------------------------------------
# Level 06: the drivetrain and the tower (modules K, L, M)
# ---------------------------------------------------------------------------------------------
def support_structure(turbine):
    """The published drivetrain and tower for level 06, from the PUBLIC visible cases (no answers):
      K shaft_stresses   main-shaft outer diameter d (m) and hollow ratio k
      K shaft_check      yield strength S_y (Pa) and material factor gamma_m (the allowable S_y/gamma_m)
      K hub_moment       rotor weight W (N), rotor center to front bearing L1 (m), the mean
                         aerodynamic tilt and yaw moments of each wind bin (N m; from the published
                         turbine's simulations in sheared wind), their design values, gamma_f
      K gear_stages      rated generator and rotor speeds (rpm), largest stage ratio
      L tower_top_moments  wind bins U (m/s) and their thrust T (N) and torque Q (N m), shaft height
                         above the tower top h_s, rotor and nacelle masses and positions (m)
      L shell_buckling   tower stations' outer diameter D and wall t (m), E, f_y (Pa), Q, segment length
      L wall_thickness   partial factor gamma_M1 of buckling
      L tower_frequency  station heights z (m), EI (N m^2), m (kg/m), top mass, speed range (rpm)
      M tower_modes      the same tower for your finite elements, with the top inertia (kg m^2)
    Returns (dict, None) or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "drivetrain and tower loads need a published turbine"
        need = {k: _case_inputs(f, fn, who) for k, (f, fn) in {
            "shaft": ("K", "shaft_stresses"), "check": ("K", "shaft_check"), "hub": ("K", "hub_moment"),
            "gear": ("K", "gear_stages"), "top": ("L", "tower_top_moments"), "shell": ("L", "shell_buckling"),
            "wall": ("L", "wall_thickness"), "freq": ("L", "tower_frequency"), "modes": ("M", "tower_modes")}.items()}
        missing = [k for k, v in need.items() if not v]
        if missing:
            return None, "the visible cases of K, L and M lack the %s's data (%s)" % (who, ", ".join(missing))
        return need, None
    except Exception as e:
        return None, "could not read the drivetrain and tower data (%s: %s)" % (type(e).__name__, e)


def support_functions(pkg, struct):
    """Your functions for level 06, the fixed parts run once on the published turbine:
      K hub_moment, shaft_stresses       live (every update)
      K gear_stages                      once: overall ratio G and the number of stages
      L tower_top_moments                live
      L shell_buckling                   once: the buckling reduction factor chi of every station,
                                         so the resistance sigma_Rd = chi f_y / gamma_M1
      L tower_frequency                  once: f1 (Rayleigh) and the soft-stiff window
      M eb_element, assemble             once: the tower's stiffness K on the L stations; with the
                                         base clamped (w = theta = 0), K u = F solved for a unit
                                         force and a unit moment at the top gives the static
                                         deflection shapes (influence vectors)
      M tower_modes                      once: f1, f2 of the tower with its rotor and nacelle
    Returns (dict, None) or (None, why)."""
    try:
        K, L, M = _module(pkg, "K"), _module(pkg, "L"), _module(pkg, "M")
        for mod, name, fn in ((K, "K", "hub_moment"), (K, "K", "shaft_stresses"), (K, "K", "gear_stages"),
                              (L, "L", "tower_top_moments"), (L, "L", "shell_buckling"), (L, "L", "tower_frequency"),
                              (M, "M", "eb_element"), (M, "M", "assemble"), (M, "M", "tower_modes")):
            if mod is None or not callable(getattr(mod, fn, None)):
                return None, "no %s (family %s) in your windpower folder" % (fn, name)
        gs = K.gear_stages(**struct["gear"])
        sh = struct["shell"]
        bk = L.shell_buckling(**sh)
        chi = np.ravel(np.asarray(bk["chi"], float))
        sig_Rd = chi * float(sh["f_y_Pa"]) / float(struct["wall"]["gamma_M1"])        # Pa
        fr = L.tower_frequency(**struct["freq"])
        md = M.tower_modes(**struct["modes"])
        # the tower's static stiffness from your elements, on the L stations (one element each)
        z = np.asarray(struct["freq"]["z_m"], float)
        EI = np.asarray(struct["freq"]["EI_Nm2"], float)
        mm = np.asarray(struct["freq"]["m_kg_m"], float)
        Ke, Me = [], []
        for e in range(z.size - 1):
            el = M.eb_element(EI_Nm2=0.5 * (EI[e] + EI[e + 1]), m_kg_m=0.5 * (mm[e] + mm[e + 1]), L_m=z[e + 1] - z[e])
            Ke.append(np.asarray(el["K"], float).tolist()); Me.append(np.asarray(el["M"], float).tolist())
        G = M.assemble(K_elements=Ke, M_elements=Me)
        Kg = np.asarray(G["K"], float)
        free = np.arange(2, Kg.shape[0])                                  # base clamped: dofs 0, 1
        F = np.zeros((Kg.shape[0], 2)); F[-2, 0] = 1.0; F[-1, 1] = 1.0  # unit top force, unit top moment
        u = np.zeros_like(F)
        u[free] = np.linalg.solve(Kg[np.ix_(free, free)], F[free])
        return {"hub_moment": K.hub_moment, "shaft_stresses": K.shaft_stresses,
                "tower_top_moments": L.tower_top_moments,
                "G": float(np.ravel(gs["G"])[0]), "stages": int(round(float(np.ravel(gs["stages"])[0]))),
                "sig_Rd_Pa": sig_Rd.tolist(), "chi": chi.tolist(),
                "f1_rayleigh_Hz": float(np.ravel(fr["f1_Hz"])[0]),
                "window_Hz": [float(np.ravel(fr["window_lo_Hz"])[0]), float(np.ravel(fr["window_hi_Hz"])[0])],
                "f_tower_Hz": [float(x) for x in np.ravel(md["f_Hz"])],
                "w_force_m_per_N": u[0::2, 0].tolist(), "w_moment_m_per_Nm": u[0::2, 1].tolist()}, None
    except Exception as e:
        return None, "could not run your drivetrain and tower functions (%s: %s)" % (type(e).__name__, e)


def support_hub_height(turbine):
    """Hub height (m) of a published turbine from the J tip_clearance case (None if missing)."""
    who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
    c = _case_inputs("J", "tip_clearance", who) if who else None
    return float(c["z_hub_m"]) if c else None


def _case_named(letter, function, *parts):
    """Inputs of the first visible case of `letter` running `function` whose name contains every
    string in parts, or None."""
    from windviz import cases
    for v in cases.families()[letter]["versions"]:
        for c in cases.visible(v):
            name = c.get("name", "")
            if c["function"] == function and all(s in name for s in parts):
                return c["inputs"]
    return None


def campbell(pkg, turbine, parts=("tower", "blades")):
    """Level 07: the Campbell diagram of a published turbine from YOUR O and P functions, run once.

    A Campbell diagram plots each natural frequency against the rotor speed n (rpm) together with the
    rotor orders hP, the lines f = h n / 60 (Hz) at which the turning rotor can excite a structure:
    1P from a mass or pitch imbalance, 3P (and 6P, 9P) from each blade passing the tower or sweeping
    through sheared wind.  A crossing of a frequency line with an hP line inside the operating speed
    range is a resonance the controller must pass quickly or avoid.

      tower  (module O)  support_modes on the published support structure WITH its foundation
                         springs (the "on its footing / monopile" case; clamped if none): the first
                         fore-aft and side-side frequencies (Hz), constant in n.  soft_stiff_window
                         with f1 = your fore-aft frequency: the 1P and NP bands, the regime
                         ("soft-stiff" ...) and the clearance to the nearer band.
      blades (module P)  blade_campbell on the published blade over 0..1.15 n_max: the first two
                         flap and the first edge frequencies, stiffened by the centrifugal tension
                         (f^2 = f0^2 + S Omega^2, Southwell) and the edge one softened by spin.
                         coleman at each speed: the five frequencies of the rotor on its tilting and
                         yawing mount seen from the nacelle (collective flap, the backward and
                         forward whirl near f_flap -/+ n/60, tilt and yaw); its blade modal
                         stiffness k_q scales with your flap frequency, k_q(n) = k_q,case (f1(n) /
                         f1(n_case))^2, so it equals the visible case's at its speed.
                         nP_crossings of every line with 1P, 3P, 6P, 9P inside the operating range.
    Only the published turbines' visible cases are read (no answers).
    Returns (dict, None) or (None, why); the dict lists what it could compute and why not the rest."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "the Campbell diagram needs a published turbine"
        out = {"curves": [], "whirl": None, "crossings": [], "window": None, "notes": [],
               "harmonics": [1, 3, 6, 9]}
        nPc = _case_named("P", "nP_crossings", who)
        ssw = _case_named("O", "soft_stiff_window", who)
        rng = nPc or ssw
        if rng is None:
            return None, "the visible cases of O and P lack the %s's speed range" % who
        n_min = float(rng.get("rpm_min", rng.get("n_min_rpm")))
        n_max = float(rng.get("rpm_max", rng.get("n_max_rpm")))
        rpm = np.linspace(0.02 * n_max, 1.15 * n_max, 47)                # rotor speeds of the sweep (rpm)
        out.update(rpm=rpm.tolist(), range_rpm=[n_min, n_max])
        # ---- tower (O) ----
        if "tower" in parts:
            O = _module(pkg, "O")
            sm = _case_named("O", "support_modes", who, "on its") or _case_named("O", "support_modes", who)
            if O is None or not callable(getattr(O, "support_modes", None)) or sm is None:
                out["notes"].append("no support_modes (module O): no tower lines")
            else:
                r = O.support_modes(**sm)
                fa, ss = float(np.ravel(r["f_fore_aft_Hz"])[0]), float(np.ravel(r["f_side_side_Hz"])[0])
                base = "on its foundation" if sm.get("K6_base") is not None else "base clamped"
                out["curves"] += [{"label": "tower fore-aft", "kind": "tower", "f": [fa] * rpm.size},
                                  {"label": "tower side-side", "kind": "tower2", "f": [ss] * rpm.size}]
                out["tower_base"] = base
                if callable(getattr(O, "soft_stiff_window", None)) and ssw is not None:
                    w = O.soft_stiff_window(**dict(ssw, f1_Hz=fa))
                    out["window"] = {"f_1P_Hz": [float(x) for x in np.ravel(w["f_1P_Hz"])],
                                     "f_NP_Hz": [float(x) for x in np.ravel(w["f_NP_Hz"])],
                                     "regime": str(w["regime"]), "clearance": float(np.ravel(w["clearance"])[0]),
                                     "ok": bool(np.ravel(w["ok"])[0]), "margin": float(ssw["margin"])}
                else:
                    out["notes"].append("no soft_stiff_window (module O): no window verdict")
        # ---- blades (P) ----
        if "blades" in parts:
            P = _module(pkg, "P")
            bc = _case_named("P", "blade_campbell", who, "speed range")
            if P is None or not callable(getattr(P, "blade_campbell", None)) or bc is None:
                out["notes"].append("no blade_campbell (module P): no blade lines")
            else:
                r = P.blade_campbell(**dict(bc, rpm=rpm.tolist(), n_modes=2))
                ff, fe = np.asarray(r["f_flap_Hz"], float), np.asarray(r["f_edge_Hz"], float)
                out["curves"] += [{"label": "1st flap", "kind": "flap", "f": ff[:, 0].tolist()},
                                  {"label": "1st edge", "kind": "edge", "f": fe[:, 0].tolist()},
                                  {"label": "2nd flap", "kind": "flap2", "f": ff[:, 1].tolist()}]
                cm = _case_named("P", "coleman", who, "tower top")
                if callable(getattr(P, "coleman", None)) and cm is not None:
                    n_case = float(cm["Omega_rad_s"]) * 30.0 / np.pi
                    f1c = float(np.interp(n_case, rpm, ff[:, 0]))
                    wh = []
                    for n, f1 in zip(rpm, ff[:, 0]):
                        kq = float(cm["k_q_N_m"]) * (f1 / f1c) ** 2              # N/m
                        res = P.coleman(**dict(cm, k_q_N_m=kq, Omega_rad_s=float(n) * np.pi / 30.0))
                        wh.append(sorted(float(x) for x in np.ravel(res["f_Hz"])))
                    out["whirl"] = wh
                else:
                    out["notes"].append("no coleman (module P): no whirl lines")
                if callable(getattr(P, "nP_crossings", None)):
                    F = np.array([c["f"] for c in out["curves"]]).T              # rpm x curves
                    x = P.nP_crossings(rpm=rpm.tolist(), f_Hz=F.tolist(), harmonics=out["harmonics"],
                                       rpm_min=n_min, rpm_max=n_max)
                    out["crossings"] = [{"rpm": float(a), "curve": int(c), "harmonic": int(h)}
                                        for a, c, h in zip(np.ravel(x["rpm"]), np.ravel(x["curve"]), np.ravel(x["harmonic"]))]
                else:
                    out["notes"].append("no nP_crossings (module P): crossings not marked")
        if not out["curves"]:
            return None, "; ".join(out["notes"]) or "nothing to draw"
        return out, None
    except Exception as e:
        return None, "could not run your Campbell functions (%s: %s)" % (type(e).__name__, e)



def dynamics_data(pkg, turbine, cb, blade_m, blade_r_m, chord_m, R_m):
    """Level 07b: what the vibrating turbine needs, from YOUR functions and the public visible cases.

      module Q    newmark_modal (the time integration, every step), aero_damping (the fore-aft
                  mode's aerodynamic damping), pitch_imbalance (the 1P thrust of a mis-pitched
                  blade), imbalance_response (the predicted 1P side-side amplitude of a mass
                  imbalance), dynamic_amplification (the running DAF of the tower-base moment)
      modal data  tower fore-aft and side-side modal masses (kg, tower-top deflection as the
                  coordinate) and their structural damping ratio: Q's visible cases of
                  aero_damping and imbalance_response on this turbine; their frequencies: YOUR
                  support_modes (O) in the Campbell diagram cb.  Blade flap modal mass m_q (kg,
                  tip deflection as the coordinate): P's coleman case; its frequency against the
                  rotor speed: YOUR blade_campbell (P) in cb.
      imbalance   a blade's first mass moment S_b = integral of m(r) r dr (kg m; blade_m (kg/m) at
                  the radii blade_r_m (m)), so that the slider's % is of S_b; and the ice case of the
                  GL 2010 guideline (Germanischer Lloyd, Guideline for the Certification of Wind
                  Turbines, sec. 4.5.4.6 -- from training data, NOT checked against the guideline):
                  all blades iced but one, ice mass per length
                      mu_E = rho_E k c_min (c_min + c_max),  rho_E = 700 kg/m^3,
                      k = 0.00675 + 0.3 exp(-0.32 R / 1 m),
                  rising linearly from 0 at the axis to mu_E at R/2, constant to the tip, so the
                  missing ice of the clean blade is a first moment S_ice = mu_E R^2 (1/12 + 3/8).
      lever arms  how the rotor's loads drive the tower modes, from the turbine sheet's tower block
                  in R's visible tower_rhs case (the same numbers module R uses):
                      F_fa = phi_hub T          (phi_hub: the fore-aft mode shape at the hub, 1 at the
                                                 tower top)
                      F_ss = phi_roll (-Q_gen)  (phi_roll, rad/m: the top's roll per m of side-side
                                                 deflection; the generator's reaction torque rolls it)
                  without that case: phi_hub = 1, phi_roll = -1.5 / H (the slope of a cubic shape).
    Returns (dict, None) or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "the vibrating turbine needs a published turbine"
        Q = _module(pkg, "Q")
        need = ("newmark_modal", "aero_damping", "pitch_imbalance", "imbalance_response", "dynamic_amplification")
        if Q is None or any(not callable(getattr(Q, f, None)) for f in need):
            return None, "no %s (module Q) in your windpower folder" % ", ".join(need)
        ad = _case_named("Q", "aero_damping", who)
        ir = _case_named("Q", "imbalance_response", who)
        cm = _case_named("P", "coleman", who, "tower top")
        if ad is None or ir is None or cm is None:
            return None, "the visible cases of P and Q lack the %s's modal data" % who
        curves = {c["kind"]: c for c in (cb or {}).get("curves", [])}
        if not all(k in curves for k in ("tower", "tower2", "flap")):
            return None, "the Campbell diagram lacks the tower or flap lines (your O and P)"
        r = np.asarray(blade_r_m, float)
        m = np.asarray(blade_m, float)
        S_b = float(np.sum(0.5 * (m[1:] * r[1:] + m[:-1] * r[:-1]) * np.diff(r)))   # first mass moment (kg m), trapezoids
        c = np.asarray(chord_m, float)
        tw = _case_named("R", "tower_rhs", who)
        tw = tw["tower"] if tw is not None else None
        k_ice = 0.00675 + 0.3 * math.exp(-0.32 * R_m)
        mu = 700.0 * k_ice * c[-1] * (c[-1] + c.max())                  # kg/m
        S_ice = mu * R_m ** 2 * (1.0 / 12.0 + 3.0 / 8.0)                 # kg m
        return {"Q": Q, "rpm": cb["rpm"],
                "f_fa_Hz": float(curves["tower"]["f"][0]), "f_ss_Hz": float(curves["tower2"]["f"][0]),
                "f_flap_Hz": list(curves["flap"]["f"]),
                "m_fa_kg": float(ad["m_modal_kg"]), "m_ss_kg": float(ir["m_modal_kg"]),
                "zeta_tower": float(ir["zeta"]), "m_q_kg": float(cm["m_q_kg"]),
                "S_blade_kgm": S_b, "S_ice_kgm": float(S_ice), "mu_ice_kg_m": float(mu),
                "residual_pct": 100.0 * float(ir["dS_kgm"]) / S_b,
                "phi_hub": float(tw["fore_aft"]["phi_hub"]) if tw else 1.0,
                "phi_roll_rad_m": float(tw["side_side"]["phi_roll_rad_m"]) if tw else None,
                "tower_block": tw}, None
    except Exception as e:
        return None, "could not prepare the vibrating turbine (%s: %s)" % (type(e).__name__, e)


def damping_data(pkg, turbine):
    """Level 08: what active tower damping needs, from YOUR family-R functions and R's public visible
    cases of this turbine (no course solution: your functions do the physics).

      your functions  thrust_slope (dT/dbeta along the rated-power line, run once here on the visible
                      case's wind speeds, pitches and table), damper_gains (the gains for a target
                      added damping, run again whenever a target slider moves), notch_step,
                      fa_damper_step and ss_damper_step (every plant step), tower_rhs (the
                      tower-top accelerations the dampers measure)
      settings        from R's visible cases (the values your homework gives): the fore-aft
                      damper's on-pitch on_deg (it acts only above rated) and leaky-integrator
                      corner; the side-side damper's torque limit and corner; the notch frequency
                      (the fore-aft tower frequency); the turbine sheet's tower block
    Returns (dict, None) or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "active tower damping needs a published turbine"
        R = _module(pkg, "R")
        need = ("tower_rhs", "thrust_slope", "damper_gains", "notch_step", "fa_damper_step", "ss_damper_step")
        if R is None or any(not callable(getattr(R, f, None)) for f in need):
            return None, "no %s (module R) in your windpower folder" % ", ".join(need)
        from windviz import cases
        ver = None
        for v in cases.families()["R"]["versions"]:
            if any(c["function"] == "thrust_slope" and who in c.get("name", "") for c in cases.visible(v)):
                ver = v
        if ver is None:
            return None, "R's visible cases have no %s" % who
        got = {}
        for c in cases.visible(ver):
            got.setdefault(c["function"], c["inputs"])
        if not all(k in got for k in ("thrust_slope", "fa_damper", "ss_damper", "notch_filter", "tower_rhs")):
            return None, "R's visible cases lack the %s's damper settings" % who
        from windviz import grading
        ts = grading.resolve_inputs(got["thrust_slope"], R)            # the table: your package's file
        s = R.thrust_slope(**ts)
        slopes = [float(x) for x in np.ravel(s["dT_dbeta_N_rad"])]
        if len(slopes) != len(ts["pitch_deg"]) or not all(math.isfinite(x) for x in slopes):
            return None, "your thrust_slope returned %d values for %d wind speeds" % (len(slopes), len(ts["pitch_deg"]))
        fa, ss = got["fa_damper"]["params"], got["ss_damper"]["params"]
        return {"R": R, "tower": got["tower_rhs"]["tower"], "U_line": list(ts["U_m_s"]),
                "pitch_line": list(ts["pitch_deg"]), "slopes": slopes,
                "on_deg": float(fa["on_deg"]), "corner_fa": float(fa["corner_rad_s"]),
                "limit_Nm": float(ss["limit_Nm"]), "corner_ss": float(ss["corner_rad_s"]),
                "omega_notch": float(got["notch_filter"]["omega_n_rad_s"])}, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-R functions failed (%s: %s)" % (type(e).__name__, e)


def wave_shape(pkg, turbine):
    """Level 08's wave preset: the side-side shape phi(z) of an OFFSHORE turbine's monopile and tower
    from YOUR family-M elements (eb_element, assemble), on the published support structure of the
    family-O visible case "on its" foundation (mudline below the sea, foundation springs).

    The static deflection under a unit side force at the tower top, scaled to 1 there, stands in for
    the first side-side mode shape (they differ by a few percent for a tower with a heavy top mass;
    Rayleigh's method uses the same substitution).  Thin-walled tube, per element of the published
    stations (simple section geometry, Young 2002 Roark's Formulas):
        EI = E pi/8 D^3 t       (N m^2),     m = rho pi D t outfitting  (kg/m; unused for K)
    Foundation: the lateral and rocking springs of K6_base on the base node's (w, theta).
    Returns ({z_m, phi, depth_m, D_m}, None), or (None, why) for an onshore turbine or missing data."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        o = _case_named("O", "support_modes", who, "on its") if who else None
        if o is None:
            return None, "no published support structure for this turbine"
        z_all = np.asarray(o["z_m"], float)
        if z_all[0] >= 0.0:
            return None, "the %s stands on land: no waves" % who
        M = _module(pkg, "M")
        if M is None or not all(callable(getattr(M, f, None)) for f in ("eb_element", "assemble")):
            return None, "no eb_element and assemble (module M) in your windpower folder"
        D_all, t_all = np.asarray(o["D_m"], float), np.asarray(o["t_m"], float)
        E, rho, out = float(o["E_Pa"]), float(o["rho_kg_m3"]), float(o["outfitting"])
        # the published stations come in pairs at piece boundaries: one element per positive length
        idx = [i for i in range(z_all.size - 1) if z_all[i + 1] - z_all[i] > 1e-9]
        Ke, Me, z = [], [], [z_all[idx[0]]]
        for i in idx:
            D, t = 0.5 * (D_all[i] + D_all[i + 1]), 0.5 * (t_all[i] + t_all[i + 1])
            el = M.eb_element(EI_Nm2=E * math.pi / 8.0 * D ** 3 * t, m_kg_m=rho * math.pi * D * t * out,
                              L_m=z_all[i + 1] - z_all[i])
            Ke.append(np.asarray(el["K"], float).tolist())
            Me.append(np.asarray(el["M"], float).tolist())
            z.append(z_all[i + 1])
        Kg = np.asarray(M.assemble(K_elements=Ke, M_elements=Me)["K"], float)
        K6 = o.get("K6_base")
        if K6 is not None:                                            # side-side: y translation, x rocking
            Kg[0, 0] += float(K6[1][1])
            Kg[1, 1] += float(K6[3][3])
            free = np.arange(Kg.shape[0])
        else:
            free = np.arange(2, Kg.shape[0])                          # clamped base
        F = np.zeros(Kg.shape[0]); F[-2] = 1.0                        # unit force at the top
        u = np.zeros_like(F)
        u[free] = np.linalg.solve(Kg[np.ix_(free, free)], F[free])
        w = u[0::2]
        if not np.all(np.isfinite(w)) or abs(w[-1]) < 1e-30:
            return None, "your tower model gave no deflection at the top"
        D_wl = float(np.interp(0.0, z_all, D_all))
        return {"z_m": list(map(float, z)), "phi": (w / w[-1]).tolist(), "depth_m": float(-z_all[0]),
                "D_m": D_wl}, None
    except Exception as e:
        return None, "could not build the support's shape (%s: %s)" % (type(e).__name__, e)


def yaw_data(pkg, turbine):
    """Level 09: what yaw control needs, from YOUR family-U functions and U's public visible cases of
    this turbine (no course solution: your functions do the physics).

      your functions  fit_cos_exponent (run here on the visible yawed-BEM tables: p for the power,
                      q for the thrust), industrial_step and pi_step (checked on a few samples here,
                      then called every 0.5 s), yaw_metrics (the running score)
      settings        from U's visible yaw_run cases: the industrial and PI controllers' settings,
                      the sample interval, and the 20-min nacelle wind-direction history (8 m/s)
    Returns ({"p", "q", "industrial", "pi", "dt_s", "direction", "industrial_step", "pi_step",
    "yaw_metrics"}, None) or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "yaw control needs a published turbine"
        U = _module(pkg, "U")
        need = ("fit_cos_exponent", "industrial_step", "pi_step", "yaw_metrics")
        if U is None or any(not callable(getattr(U, f, None)) for f in need):
            return None, "no %s (module U) in your windpower folder" % ", ".join(need)
        from windviz import cases
        got = None
        for v in cases.families()["U"]["versions"]:
            cs = cases.visible(v)
            if any(c["function"] == "fit_cos_exponent" and who in c.get("name", "") for c in cs):
                got = cs
        if got is None:
            return None, "U's visible cases have no %s" % who
        fits = [c["inputs"] for c in got if c["function"] == "fit_cos_exponent"]
        runs = [c["inputs"] for c in got if c["function"] == "yaw_run" and float(c["inputs"].get("yaw0_deg", 0.0)) == 0.0]
        ind = next((r for r in runs if r["controller"] == "industrial"), None)
        pi = next((r for r in runs if r["controller"] == "pi"), None)
        if len(fits) < 2 or ind is None or pi is None:
            return None, "U's visible cases lack the %s's yaw tables or controller settings" % who
        pq = []
        for f in fits[:2]:                                     # the power table, then the thrust table
            x = float(U.fit_cos_exponent(**f)["p"])
            if not (math.isfinite(x) and 0.0 < x < 10.0):
                return None, "your fit_cos_exponent returned p = %r" % x
            pq.append(x)
        dt = float(ind["dt_s"])
        for name, r in (("industrial_step", ind), ("pi_step", pi)):
            s = None
            for k in range(4):                                 # a few samples with a 20 deg error
                out, s = getattr(U, name)(s, 20.0, 0.0, dt, dict(r["params"]))
                if not math.isfinite(float(out["rate_deg_s"])) or not math.isfinite(float(out["error_f_deg"])):
                    return None, "your %s returned %r" % (name, out)
        m = U.yaw_metrics([10.0, 5.0, 0.0, -5.0], [0.3, 0.3, 0.0, 0.0], dt, pq[0])
        if not math.isfinite(float(m["power_ratio_mean"])):
            return None, "your yaw_metrics returned %r" % m
        return {"p": pq[0], "q": pq[1], "industrial": dict(ind["params"]), "pi": dict(pi["params"]), "dt_s": dt,
                "direction": [float(x) for x in ind["theta_deg"]], "industrial_step": U.industrial_step,
                "pi_step": U.pi_step, "yaw_metrics": U.yaw_metrics}, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-U functions failed (%s: %s)" % (type(e).__name__, e)


# ---------------------------------------------------------------------------------------------
# Level 09b: individual pitch control (module S)
# ---------------------------------------------------------------------------------------------
def ipc_data(pkg, turbine):
    """Level 09b: what individual pitch control needs, from YOUR family-S functions and S's public
    visible cases of this turbine (no course solution: your functions do the control).

      your functions  coleman (tilt and yaw moments of the three blades' flap moments),
                      flap_sensitivity (dM/dbeta of one blade about its root), ipc_gains (the
                      integral gain and low-pass corner from dM/dbeta and Omega), ipc_step (one
                      controller sample: the three pitch offsets), load_1p (the 1P amplitude and
                      DEL of a moment history); each checked once here on a small example
      settings        from S's visible cases: bandwidth and low-pass fractions of 1P (ipc_gains
                      case), offset limit, rate limit and azimuth offset (ipc_controller case),
                      controller interval dt
      DEL count       n_eq per second of history from S's visible load_1p case (600 cycles for 120 s),
                      so the DEL readouts compare with module S's published values
    Returns ({"coleman", "flap_sensitivity", "ipc_gains", "ipc_step", "load_1p", "bandwidth_fraction",
    "lowpass_fraction", "dbeta_max_deg", "rate_max_deg_s", "psi_off_rad", "dt_s", "m_slope",
    "n_eq_per_s"}, None)
    or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "individual pitch control needs a published turbine"
        S = _module(pkg, "S")
        need = ("coleman", "flap_sensitivity", "ipc_gains", "ipc_step", "load_1p")
        if S is None or any(not callable(getattr(S, f, None)) for f in need):
            return None, "no %s (module S) in your windpower folder" % ", ".join(need)
        from windviz import cases
        got = None
        for v in cases.families()["S"]["versions"]:
            cs = cases.visible(v)
            if any(c["function"] == "flap_sensitivity" and who in c.get("name", "") for c in cs):
                got = cs
        if got is None:
            return None, "S's visible cases have no %s" % who
        gains = next(c["inputs"] for c in got if c["function"] == "ipc_gains")
        ctl = next(c["inputs"] for c in got if c["function"] == "ipc_controller")
        l1p = next(c["inputs"] for c in got if c["function"] == "load_1p")
        prm = dict(ctl["params"])
        # small checks: a tilted load (more on the blade at the top) and one controller sample
        psi = 0.3
        flap = [[1.0e6 * (1.0 + 0.2 * math.cos(psi + 2.0 * math.pi * i / 3.0)) for i in range(3)]]
        c = S.coleman(flap, [psi])
        mt = float(np.ravel(c["M_tilt"])[0])
        if not math.isfinite(mt):
            return None, "your coleman returned %r" % c
        g = S.ipc_gains(-1.0e8, 1.0, float(gains["bandwidth_fraction"]), float(gains["lowpass_fraction"]))
        if not (math.isfinite(float(g["Ki_rad_per_Nms"])) and float(g["Ki_rad_per_Nms"]) > 0.0):
            return None, "your ipc_gains returned Ki = %r for a negative dM/dbeta (expected a positive gain)" % g
        out, st = S.ipc_step(None, flap[0], psi, float(ctl["dt_s"]), dict(prm, Ki_rad_per_Nms=float(g["Ki_rad_per_Nms"]),
                                                                           omega_lp_rad_s=float(g["omega_lp_rad_s"])))
        if len(out["dbeta_deg"]) != 3 or not all(math.isfinite(float(x)) for x in out["dbeta_deg"]):
            return None, "your ipc_step returned %r" % out
        t = np.arange(200) * 0.1
        r1 = S.load_1p(t.tolist(), (1.0e6 + 1.0e5 * np.cos(t)).tolist(), 1.0, float(l1p["m_slope"]), 20.0)
        if not math.isfinite(float(r1["amp_1P_Nm"])):
            return None, "your load_1p returned %r" % r1
        return {"coleman": S.coleman, "flap_sensitivity": S.flap_sensitivity, "ipc_gains": S.ipc_gains,
                "ipc_step": S.ipc_step, "load_1p": S.load_1p,
                "bandwidth_fraction": float(gains["bandwidth_fraction"]),
                "lowpass_fraction": float(gains["lowpass_fraction"]),
                "dbeta_max_deg": float(prm["dbeta_max_deg"]), "rate_max_deg_s": float(prm["rate_max_deg_s"]),
                "psi_off_rad": float(prm["psi_off_rad"]), "dt_s": float(ctl["dt_s"]),
                "m_slope": float(l1p["m_slope"]),
                "n_eq_per_s": float(l1p["n_eq"]) / (float(l1p["t_s"][-1]) - float(l1p["t_s"][0]) + float(ctl["dt_s"]))}, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-S functions failed (%s: %s)" % (type(e).__name__, e)


def fatigue_data(pkg, turbine):
    """Level 10: what the running fatigue life needs, from YOUR module-I and module-Q functions and
    the public visible cases of this turbine (no course solution: your functions count the cycles
    and sum the damage).

      your functions  fatigue_del (I: rainflow count and damage-equivalent load of a history),
                      rayleigh_bins (I: probability of each wind bin at the site's mean wind),
                      lifetime_recheck (Q: Miner damage of the welded tower-base section over the
                      design life from the DEL of each wind bin); each checked once here
      settings        from Q's visible lifetime_recheck case of this turbine: section modulus W,
                      detail category dsigma_C, S-N slope m, partial factors, design life and the
                      600 equivalent cycles per 10 minutes; from I's visible cases: the wind bins
                      (edges), the site's mean wind V_ave and the blade's S-N slope (m = 10)
    Returns ({"fatigue_del", "rayleigh_bins", "lifetime_recheck", "W_m3", "dsigma_C_Pa", "m_weld",
    "gamma_F", "gamma_M", "life_years", "n_eq_10min", "edges_m_s", "V_ave_m_s", "m_blade",
    "p_bins"}, None) or (None, why)."""
    try:
        who = {"NREL5MW": "NREL 5-MW", "IEA15MW": "IEA 15-MW"}.get(turbine)
        if who is None:
            return None, "the running fatigue life needs a published turbine"
        I, Q = _module(pkg, "I"), _module(pkg, "Q")
        if I is None or any(not callable(getattr(I, f, None)) for f in ("fatigue_del", "rayleigh_bins")):
            return None, "no fatigue_del, rayleigh_bins (module I) in your windpower folder"
        if Q is None or not callable(getattr(Q, "lifetime_recheck", None)):
            return None, "no lifetime_recheck (module Q) in your windpower folder"
        from windviz import cases

        def first(letter, fn, need_who=True):
            for v in cases.families()[letter]["versions"]:
                for c in cases.visible(v):
                    if c["function"] == fn and (not need_who or who in c.get("name", "")):
                        return c["inputs"]
            return None
        lr, rb = first("Q", "lifetime_recheck"), first("I", "rayleigh_bins")
        fd = None
        for v in cases.families()["I"]["versions"]:
            for c in cases.visible(v):
                if c["function"] == "fatigue_del" and who in c.get("name", ""):
                    fd = c["inputs"]
        if lr is None or rb is None or fd is None:
            return None, "the visible cases of modules I and Q have no %s" % who
        out = {"fatigue_del": I.fatigue_del, "rayleigh_bins": I.rayleigh_bins, "lifetime_recheck": Q.lifetime_recheck,
               "W_m3": float(lr["W_m3"]), "dsigma_C_Pa": float(lr["dsigma_C_Pa"]), "m_weld": float(lr["m"]),
               "gamma_F": float(lr["gamma_F"]), "gamma_M": float(lr["gamma_M"]), "life_years": float(lr["life_years"]),
               "n_eq_10min": float(lr["n_eq_10min"]), "edges_m_s": [float(x) for x in rb["edges_m_s"]],
               "V_ave_m_s": float(rb["V_ave_m_s"]), "m_blade": float(fd["m"])}
        # small checks: the ASTM E1049 history, the bins, one damage sum
        r = I.fatigue_del(histories=[[-2.0, 1.0, -3.0, 5.0, -1.0, 3.0, -4.0, 4.0, -2.0]], repeats=[1.0], m=3.0, n_eq=1.0)
        if not math.isfinite(float(np.ravel(r["DEL"])[0])):
            return None, "your fatigue_del returned %r" % r
        p = [float(x) for x in np.ravel(I.rayleigh_bins(edges_m_s=out["edges_m_s"], V_ave_m_s=out["V_ave_m_s"])["p"])]
        if len(p) != len(out["edges_m_s"]) - 1 or not all(math.isfinite(x) and x >= 0.0 for x in p):
            return None, "your rayleigh_bins returned %r" % p
        out["p_bins"] = p
        d = Q.lifetime_recheck(DEL_bins_Nm=[1.0e7], probs=[1.0], n_eq_10min=out["n_eq_10min"], life_years=out["life_years"],
                               W_m3=out["W_m3"], dsigma_C_Pa=out["dsigma_C_Pa"], m=out["m_weld"],
                               gamma_F=out["gamma_F"], gamma_M=out["gamma_M"])
        if not math.isfinite(float(np.ravel(d["damage"])[0])):
            return None, "your lifetime_recheck returned %r" % d
        return out, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-I or module-Q functions failed (%s: %s)" % (type(e).__name__, e)


def cost_data(pkg, turbine, site=None):
    """Level 10b: what the cost of energy needs, from YOUR module-AA functions and the public visible
    cases of one of module AA's sites (no course solution: your functions price the turbine and the
    energy).

      your functions  turbine_cost (the turbine's capital cost by component, NREL cost and scaling
                      model 2015), power_curve (a generic power curve from D, rating, C_P and eta),
                      aep (the annual energy at the site from its Weibull wind rose, with shear,
                      wake and other losses), plant_lcoe (capital cost, annual cost and LCOE) and
                      uncertainty (P90 energy, LCOE at P50 and P90, the tornado); each called once
      site            a module-AA version: farm_AA5 (He Dreiht, offshore) for the IEA 15-MW and
                      farm_AA1 (Kelmarsh, onshore) for the land-based NREL 5-MW by default; any of
                      farm_AA1..AA5 may be given.  From its visible cases: the calibration factor
                      (times the offshore factor offshore), C_P, eta, cut-in and cut-out of the
                      generic power curve, the wind rose and its height, the shear exponent and the
                      losses, the plant's unit costs, fixed charge rate and OpEx, and the energy
                      uncertainties
      the turbine     the IEA 15-MW at He Dreiht uses module AA5's own turbine_cost inputs; any other
                      pairing uses the turbine's rotor diameter D = hub diameter + 2 x blade length,
                      its rating, hub height, rated rotor torque Q = P_r / Omega_r and blade count
      one turbine     plant_lcoe with N = 1: the array cable per turbine scales with D (spacing in
                      rotor diameters) and the lease area with D^2, from the site farm's totals
    Returns ({"components", "cost_usd", "mass_kg", "turbine_usd", "rotor_usd", "nacelle_usd",
    "tower_usd", "net_MWh", "gross_MWh", "CF", "capex_usd", "annual_cost_usd", "lcoe_usd_MWh",
    "lcoe_P50", "lcoe_P90", "P90_MWh", "sigma", "tornado_low", "tornado_high", "tornado_names",
    "delta", "life_years", "site", "site_name", "P_kW", "D_m", "H_m", "fcr", "opex_usd_yr",
    "own_case"}, None) or (None, why)."""
    from windviz import cases
    try:
        if turbine not in ("NREL5MW", "IEA15MW"):
            return None, "the cost of energy needs a published turbine"
        A = _module(pkg, "AA")
        names = ("turbine_cost", "power_curve", "aep", "plant_lcoe", "uncertainty")
        if A is None or any(not callable(getattr(A, f, None)) for f in names):
            return None, "no %s (module AA) in your windpower folder" % ", ".join(names)
        site = site or ("farm_AA5" if turbine == "IEA15MW" else "farm_AA1")
        fam = cases.families()["AA"]["versions"]
        if site not in fam:
            return None, "module AA has no version %s" % site
        site_name = fam[site].split(": ")[-1].rstrip(")")
        vis = cases.visible(site)

        def first(fn):
            return next((c["inputs"] for c in vis if c["function"] == fn), None)
        tc, pc, ae, pl, un = (first(f) for f in names)
        if None in (tc, pc, ae, pl, un):
            return None, "the visible cases of %s lack one of %s" % (site, ", ".join(names))
        # 1. the turbine's inputs (see "the turbine" above)
        from windviz.live import build as _build
        d = _build(turbine, None)[0]
        own = turbine == "IEA15MW" and site == "farm_AA5"
        if own:
            tin = dict(tc)
        else:
            D = float(d["hub"]["diameter_m"]) + 2.0 * float(d["blade"]["z_m"][-1])    # rotor diameter (m)
            P_W = float(d["operation"]["rated_power_W"])                            # rating (W)
            Om = float(d["operation"]["rated_rpm"]) * math.pi / 30.0               # rated rotor speed (rad/s)
            tin = {"D_m": D, "P_kW": P_W / 1e3, "H_m": float(d["hub_height_m"]), "Q_Nm": P_W / Om,
                   "n_blades": int(d["B"]), "direct_drive": False, "factor": float(tc["factor"])}
        tcost = A.turbine_cost(**tin)
        cost = [float(x) for x in np.ravel(tcost["cost_usd"])]
        mass = [float(x) for x in np.ravel(tcost["mass_kg"])]
        if len(cost) != 19 or not all(math.isfinite(x) and x >= 0 for x in cost):
            return None, "your turbine_cost returned cost_usd %r" % (cost[:4],)
        D, P_kW, H = float(tin["D_m"]), float(tin["P_kW"]), float(tin["H_m"])
        # 2. the power curve (your power_curve, generic) and the annual energy at the site (your aep)
        U = [0.5 * k for k in range(61)]                                              # 0-30 m/s (m/s)
        pw = A.power_curve(U_m_s=U, D_m=D, P_kW=P_kW, Cp=pc["Cp"], eta=pc["eta"], U_in_m_s=pc["U_in_m_s"],
                           U_out_m_s=pc["U_out_m_s"], rho=pc["rho"])
        PkW = [float(x) for x in np.ravel(pw["P_kW"])]
        en = A.aep(power_U_m_s=U, power_kW=PkW, rose_f=ae["rose_f"], rose_A=ae["rose_A"], rose_k=ae["rose_k"],
                   H_m=H, H_ref_m=ae["H_ref_m"], alpha=ae["alpha"], wake_loss=ae["wake_loss"],
                   other_loss=ae["other_loss"], du_m_s=ae["du_m_s"])
        net = float(np.ravel(en["net_MWh"])[0])
        if not (math.isfinite(net) and net > 0):
            return None, "your aep returned net_MWh %r" % (en.get("net_MWh"),)
        # 3. one turbine's share of the site's plant (your plant_lcoe, N = 1)
        D_site = float(tc["D_m"])                                                    # the site's own turbine (m)
        Ns = float(pl["N"])
        lc = A.plant_lcoe(N=1, P_kW=P_kW, turbine_usd=float(tcost["turbine_usd"]), bos_per_kW=pl["bos_per_kW"],
                          soft_per_kW=pl["soft_per_kW"], cable_m=pl["cable_m"] / Ns * D / D_site,
                          cable_usd_per_m=pl["cable_usd_per_m"], area_km2=pl["area_km2"] / Ns * (D / D_site) ** 2,
                          area_usd_per_km2=pl["area_usd_per_km2"], fcr=pl["fcr"], opex_per_kW_yr=pl["opex_per_kW_yr"],
                          net_MWh_per_turbine=net)
        lcoe = float(np.ravel(lc["lcoe_usd_MWh"])[0])
        if not (math.isfinite(lcoe) and lcoe > 0):
            return None, "your plant_lcoe returned lcoe_usd_MWh %r" % (lc.get("lcoe_usd_MWh"),)
        # 4. uncertainty: the P90 energy and the tornado (your uncertainty)
        opex = float(pl["opex_per_kW_yr"]) * P_kW                                     # OpEx (USD per year)
        uq = A.uncertainty(net_MWh=net, sigmas=un["sigmas"], capex_usd=float(lc["capex_usd"]), fcr=pl["fcr"],
                           opex_usd_yr=opex, delta=un["delta"])
        life = 25.0 if turbine == "IEA15MW" else 20.0                                # design life (years)
        return {"components": ["blades", "hub", "pitch system", "spinner", "low-speed shaft", "main bearings", "gearbox",
                               "brake", "high-speed shaft", "generator", "bedplate", "yaw system", "cooling", "transformer",
                               "nacelle cover", "platforms", "tower", "electrical connections", "controls"],
                "cost_usd": cost, "mass_kg": mass,
                "turbine_usd": float(tcost["turbine_usd"]), "rotor_usd": float(tcost["rotor_usd"]),
                "nacelle_usd": float(tcost["nacelle_usd"]), "tower_usd": float(tcost["tower_usd"]),
                "net_MWh": net, "gross_MWh": float(np.ravel(en["gross_MWh"])[0]), "CF": float(np.ravel(en["CF"])[0]),
                "capex_usd": float(lc["capex_usd"]), "annual_cost_usd": float(lc["annual_cost_usd"]),
                "lcoe_usd_MWh": lcoe, "lcoe_P50": float(uq["lcoe_P50"]), "lcoe_P90": float(uq["lcoe_P90"]),
                "P90_MWh": float(uq["P90_MWh"]), "sigma": float(uq["sigma"]),
                "tornado_low": [float(x) for x in np.ravel(uq["tornado_low"])],
                "tornado_high": [float(x) for x in np.ravel(uq["tornado_high"])],
                "tornado_names": ["CapEx", "FCR", "OpEx", "energy"],
                "delta": float(un["delta"]), "life_years": life, "site": site, "site_name": site_name,
                "P_kW": P_kW, "D_m": D, "H_m": H, "fcr": float(pl["fcr"]), "opex_usd_yr": opex,
                "own_case": own}, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-AA functions failed (%s: %s)" % (type(e).__name__, e)


# ---------------------------------------------------------------------------
# Level 11: a historical day of SCADA data at steady state (modules V, C, U)
# ---------------------------------------------------------------------------
FARMS = {"farm_V1": ("Kelmarsh", "MM92", 2019, 1), "farm_V2": ("Penmanshiel", "MM82", 2019, 4)}   # month of V's visible case
# the farms' turbine numbers in the order of module V's columns (the turbine tables of the Zenodo data;
# Penmanshiel has no turbine 3; checked against the layouts 2027-01-01: positions agree to 0.0 m)
TURBINE_NUMBERS = {"farm_V1": [1, 2, 3, 4, 5, 6], "farm_V2": [1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15]}


def day_data(pkg, version, day):
    """Level 11: a day of 10-minute SCADA records of a farm, read through YOUR module-V functions,
    with the Senvion turbine's steady operating points from YOUR module-C operating_points (run on
    its SCADA-calibrated performance table) and, if module U passes, YOUR fit_cos_exponent for the
    power lost to yaw error.

      data          module V's PUBLIC visible case of the farm (a month of records: power, avail-
                    ability, nacelle heading, wind, temperature of every turbine; the layout)
      your V        operating -> op;  relative_offsets -> the yaw sensors' offsets and the farm's
                    consensus direction;  air_density -> rho;  normalized_wind -> U_n (the wind at
                    1.225 kg/m^3);  free_stream -> which turbines see undisturbed wind;  bin_curve
                    -> the month's measured power curve (operating, free-stream records)
      north         the consensus direction is relative (the sensors' common zero is unknown); its
                    offset to true north is taken from the case's own free-stream directions
                    (wd_deg), the circular mean of wd - consensus over the records where both exist
      your C        operating_points on a grid of normalized winds 0-30 m/s, with the Senvion's
                    calibrated C_P table (windviz data/performance), its rated power, drivetrain
                    efficiency and the rotor-speed range the turbine used (rho 1.225: the wind is
                    normalized)
      your U        fit_cos_exponent on module U's visible table of power under yaw: p of cos^p
    Returns ({"farm", "turbine", "day", "date", "t_h" (hours of the day, 144), per record T x N:
    "P_kW", "op", "Un", "rho", "free", "nac_true" (calibrated nacelle headings, deg from north);
    per record: "wd" (farm direction, deg from north); "x_m", "y_m", "D_m"; "curve" (U_bin, P_bin);
    "schedule" (U grid, pitch, Omega, P_elec, Cp, region, brake); "p_cos" (or None); "north_deg";
    "offsets_deg"}, None) or (None, why)."""
    from windviz import cases, grading
    try:
        if version not in FARMS:
            return None, "a historical day of SCADA data needs module V's Kelmarsh or Penmanshiel version"
        farm, tname, year, month = FARMS[version]
        V, C = _module(pkg, "V"), _module(pkg, "C")
        if V is None:
            return None, "no module-V file (scada.py) in your windpower folder"
        if C is None:
            return None, "no module-C file (operating_point.py) in your windpower folder"
        vis = {c["function"]: c for c in cases.visible(version)}

        def run(mod, fn, inputs, outs):
            ok, out = grading.call(mod, fn, inputs, outs)
            if not ok:
                raise RuntimeError("your %s failed: %s" % (fn, out))
            return out
        I = {k: vis[k]["inputs"] for k in ("operating", "relative_offsets", "free_stream", "air_density",
                                          "normalized_wind")}
        op = np.asarray(run(V, "operating", I["operating"], ["op"])["op"], float)
        ro = run(V, "relative_offsets", dict(I["relative_offsets"], op=op.astype(int).tolist()),
                 ["offsets_deg", "consensus_deg"])
        cons = np.asarray(ro["consensus_deg"], float)
        wd_case = np.asarray(I["free_stream"]["wd_deg"], float)
        both = np.isfinite(cons) & np.isfinite(wd_case)
        north = float(np.degrees(np.angle(np.mean(np.exp(1j * np.radians(wd_case[both] - cons[both]))))))
        wd = (cons + north) % 360.0
        rho = np.asarray(run(V, "air_density", I["air_density"], ["rho"])["rho"], float)
        Un = np.asarray(run(V, "normalized_wind", dict(I["normalized_wind"], rho=rho.tolist()), ["Un_m_s"])["Un_m_s"], float)
        wd_fill = np.where(np.isfinite(wd), wd, 0.0)
        free = np.asarray(run(V, "free_stream", dict(I["free_stream"], wd_deg=wd_fill.tolist()), ["free"])["free"], float)
        free[~np.isfinite(wd)] = 0.0
        P = np.asarray(I["operating"]["P_kW"], float)
        use = (op > 0.5) & (free > 0.5) & np.isfinite(Un) & np.isfinite(P)
        bc = vis["bin_curve"]["inputs"]
        curve = run(V, "bin_curve", {"U_m_s": Un[use].tolist(), "P_kW": P[use].tolist(), "edges": bc["edges"],
                                     "min_pts": bc["min_pts"]}, ["U_bin_m_s", "P_bin_kW", "n"])
        # the calibrated nacelle headings: each sensor's offset for its week removed, then north added
        offs = np.asarray(ro["offsets_deg"], float)                     # periods x turbines
        per = np.asarray(I["relative_offsets"]["period"], int)
        pi = np.clip(per - per.min(), 0, offs.shape[0] - 1)
        nac = np.asarray(I["operating"]["nac_deg"], float)
        nac_true = (nac - offs[pi] + north) % 360.0
        # the steady schedule of YOUR operating_points on the Senvion's calibrated performance
        import json
        from pathlib import Path
        perf = json.loads((Path(__file__).resolve().parents[1] / "data" / "performance" / ("%s.json" % tname))
                          .read_text(encoding="utf-8"))
        tab = perf["table"]
        tb = {"R_m": perf["R_m"], "rho_kg_m3": 1.225, "rated_power_W": perf["rated_power_W"],
              "generator_efficiency": perf["generator_efficiency"],
              "rotor_speed_min_rad_s": perf["rotor_speed_rpm"][0] * np.pi / 30.0,
              "rotor_speed_rated_rad_s": perf["rotor_speed_rpm"][1] * np.pi / 30.0,
              "cut_in_m_s": 3.0, "cut_out_m_s": 25.0, "pitch_min_deg": 0.0,     # the fine pitch the SCADA shows
              "pitch_max_deg": 90.0, "feather_deg": 88.0,
              "cp_table": {"lambda": tab["lambda"], "pitch_deg": tab["pitch_deg"], "Cp": tab["Cp"]}}
        Ug = np.round(np.arange(0.0, 30.01, 0.2), 2)
        outs = ["pitch_deg", "Omega_rad_s", "P_elec_W", "brake_on", "region", "Cp"]
        sch = run(C, "operating_points", {"U_m_s": Ug.tolist(), "turbine": tb}, outs)
        sch = {k: np.asarray(sch[k], float) for k in outs}
        sch["U_m_s"], sch["turbine"] = Ug, {k: v for k, v in tb.items() if k != "cp_table"}
        # yaw loss: YOUR fit_cos_exponent (module U), if it passes
        p_cos = None
        U_ = _module(pkg, "U")
        fc = _case_named("U", "fit_cos_exponent", "power")
        if U_ is not None and fc is not None:
            try:
                p_cos = float(np.ravel(run(U_, "fit_cos_exponent", fc, ["p"])["p"])[0])
            except Exception:                            # noqa: BLE001 (any student error)
                p_cos = None
        s = slice(144 * (day - 1), 144 * day)
        if s.stop > P.shape[0]:
            return None, "the month of %s has no day %d" % (farm, day)
        out = {"farm": farm, "turbine": tname, "version": version, "day": int(day),
               "names": TURBINE_NUMBERS[version],
               "date": "%04d-%02d-%02d" % (year, month, day), "t_h": (np.arange(144) / 6.0).tolist(),
               "P_kW": P[s], "op": op[s], "Un": Un[s], "rho": rho[s], "free": free[s], "nac_true": nac_true[s],
               "wd": wd[s], "x_m": list(I["free_stream"]["x_m"]), "y_m": list(I["free_stream"]["y_m"]),
               "D_m": float(I["free_stream"]["D_m"]),
               "curve": {"U": np.asarray(curve["U_bin_m_s"], float), "P": np.asarray(curve["P_bin_kW"], float)},
               "schedule": sch, "p_cos": p_cos, "north_deg": north, "perf": perf}
        return out, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-V or module-C functions failed (%s: %s)" % (type(e).__name__, e)


# ---------------------------------------------------------------------------
# Level 12: the farm's wakes on the SCADA day (modules V, C, X, Y; U)
# ---------------------------------------------------------------------------
LOW_WIND_BAND = 2.0     # m/s above cut-in in which a stopped turbine is taken to be waiting to restart


def stop_reasons(version, day, dd):
    """Why each turbine was stopped on the day: the farm's logged stops, and a reason from the wind for
    a record your operating marks not running with no logged stop.

      logged stops   windviz data/scada/<version>_stops.json (tools/export_scada_stops.py, from the
                     farms' status logs): [turbine number, start h, end h, code, message] with hours
                     from the first of the month; kept where they overlap the day, as
                     [column j, start, end, code, message] in hours of the day
      from the wind  a record not running (your operating) that no logged stop overlaps: the turbine's
                     normalized wind U (your normalized_wind) against the calibrated Senvion's cut-in
                     and cut-out (the ends of its running range in your C schedule):
                       U < cut-in  -> "below cut-in (U m/s)";  U > cut-out -> "above cut-out (U m/s)";
                       cut-in <= U < cut-in + LOW_WIND_BAND -> "low wind, not restarted (U m/s)" (a
                       turbine restarts only after the wind has stayed above cut-in for a while);
                       otherwise   -> "no reason logged"
    Returns (stops, why_off): why_off[k][j] = the reason for record k and turbine j, "" if running or
    explained by a logged stop.  With no stops file: no logged stops (the reasons from the wind only).
    """
    nums = TURBINE_NUMBERS[version]
    col = {n: j for j, n in enumerate(nums)}
    path = Path(__file__).resolve().parents[1] / "data" / "scada" / ("%s_stops.json" % version)
    raw = json.loads(path.read_text(encoding="utf-8"))["stops"] if path.exists() else []
    h_day = 24.0 * (day - 1)
    stops = [[col[n], round(a - h_day, 4), round(b - h_day, 4), code, msg] for n, a, b, code, msg in raw
             if n in col and b > h_day and a < h_day + 24.0]
    S = dd["schedule"]
    U_s, brk = np.asarray(S["U_m_s"], float), np.asarray(S["brake_on"], float)
    runs = U_s[brk < 0.5]
    cut_in, cut_out = (float(runs.min()), float(runs.max())) if runs.size else (3.0, 25.0)
    t_h = np.asarray(dd["t_h"], float)
    op, Un = np.asarray(dd["op"], float) > 0.5, np.asarray(dd["Un"], float)
    why = []
    for k in range(t_h.size):
        row = []
        for j in range(len(nums)):
            if op[k, j] or any(s[0] == j and s[1] < t_h[k] + 1.0 / 6.0 and s[2] > t_h[k] for s in stops):
                row.append("")
            elif np.isfinite(Un[k, j]) and Un[k, j] < cut_in:
                row.append("below cut-in (measured %.1f m/s)" % Un[k, j])
            elif np.isfinite(Un[k, j]) and Un[k, j] < cut_in + LOW_WIND_BAND:
                row.append("low wind, not restarted (measured %.1f m/s)" % Un[k, j])
            elif np.isfinite(Un[k, j]) and Un[k, j] > cut_out:
                row.append("above cut-out (measured %.1f m/s)" % Un[k, j])
            else:
                row.append("no reason logged")
        why.append(row)
    return stops, why


def near_wake_ramp(gauss, xd, rr, D, CT, TI, delta):
    """The map's deficit in the near wake of one turbine, where the Gaussian wake model does not apply.

    The Bastankhah & Porte-Agel Gaussian wake, delta = 1 - sqrt(1 - C_T / (8 (sigma/D)^2)) exp(-r^2 /
    (2 sigma^2)), holds only beyond the end of the near wake (the potential core), at (Bastankhah &
    Porte-Agel 2016, J. Fluid Mech. 806, eq. 7, unyawed)

        x0 / D = (1 + sqrt(1 - C_T)) / ( sqrt(2) (alpha* TI + beta* (1 - sqrt(1 - C_T))) ),
        alpha* = 2.32, beta* = 0.154.

    Closer than x0 the formula is undefined (its square root goes negative) or, just past that, far too
    large.  There the map draws a linear ramp on the wake axis, from the axial induction at the rotor,
    a = (1 - sqrt(1 - C_T)) / 2 (actuator-disk momentum theory), to the model's own value at x0:

        delta(x, r) = delta_model(x0, r) * (a + (delta_model(x0, 0) - a) x / x0) / delta_model(x0, 0)

    i.e. the model's radial profile at x0, scaled so the centerline deficit grows from a at the rotor
    to the model's value at x0 (the wind keeps slowing behind a real rotor as the pressure recovers),
    then decays as your model says.  Only the map uses this: turbines are far beyond x0 from each other.

    gauss(x_m, r_m) -> deficits of your gaussian; xd, rr: each grid point's downstream distance and
    distance from the wake axis (m); D rotor diameter (m); C_T, TI; delta: your gaussian's deficits at
    (xd, rr), replaced in the near wake.  Returns the new deficits.
    """
    ct = min(max(float(CT), 1e-3), 0.96)
    s = math.sqrt(1.0 - ct)
    x0 = D * (1.0 + s) / (math.sqrt(2.0) * (2.32 * max(float(TI), 0.01) + 0.154 * (1.0 - s)))
    near = (xd > 0) & (xd < x0)
    if not near.any():
        return delta
    dc0 = float(gauss([x0], [0.0])[0])
    while not np.isfinite(dc0) and x0 < 20.0 * D:                  # the model still undefined at x0
        x0 *= 1.25
        near = (xd > 0) & (xd < x0)
        dc0 = float(gauss([x0], [0.0])[0])
    if not np.isfinite(dc0) or dc0 <= 0.0:
        return delta
    a = 0.5 * (1.0 - s)                                            # axial induction at the rotor
    prof = gauss(np.full(int(near.sum()), x0), rr[near])           # the model's radial profile at x0
    out = np.array(delta, float)
    out[near] = prof * (a + (dc0 - a) * xd[near] / x0) / dc0
    return out


def farm_data(pkg, version, day, model="gaussian", k_w=0.04, superposition="linear", n_grid=128):
    """Level 12: level 11's day (day_data: your V, C, U) and, at every 10-minute record, the WHOLE farm
    by YOUR module-Y farm_flow with YOUR module-X wake model, and the hub-height wind field on a grid.

      free stream   (as the instructor's BEM_pywake.py day mode) wind U_free = the mean normalized wind
                    of the turbines your free_stream marks free AND your operating marks running
                    (if none: of the running turbines); turbulence intensity TI = the mean sigma_U/U of
                    the same turbines (windviz data/scada, from the Zenodo records; none: 0.10);
                    direction theta_w = level 11's (your relative_offsets + north)
      thrust        C_T(U) of the Senvion's calibrated blade at your C operating points:
                    C_T = table(lambda = Omega R / U, beta) (0.05 when parked)
      your Y        farm_flow(x, y, D, U_free, theta_w, power table = your C schedule, C_T table,
                    model, param = TI (gaussian) or k_w (jensen), superposition) -> each turbine's
                    wind U_i and power P_i, and the farm's wake loss
      yaw loss      each turbine's P_i x cos^p(gamma_i) with its measured yaw error (your U's p, as
                    level 11; farm_flow itself is unyawed)
      field         on an n_grid x n_grid grid over the farm (3 D beyond the outermost turbines): for
                    each turbine j, the point's distance downstream x and from the wake axis r (the
                    wake axis along the wind from turbine j), the deficit by your jensen or gaussian
                    at turbine j's C_T (at its wind U_j) -- upstream 0; for your gaussian, the near
                    wake (closer than x0) is drawn by near_wake_ramp (below) -- then combined by
                    your superpose:  U(x, y) = U_free (1 - delta); a turbine your
                    operating marks stopped casts no wake, in the field or in the powers: your
                    farm_flow is given only the running turbines of each record (its interface takes
                    one thrust curve for all of them); a stopped turbine's power is 0 and its wind
                    the field's at its position
    Returns ({"day": day_data's result, "U_free", "TI", "wd" (per record), "U_i", "P_i" (records x
    turbines, kW, with the yaw loss), "wake_loss" (per record), "grid": {"x_m", "y_m"}, "field"
    (records x n_grid x n_grid, m/s, rounded to 0.05), "CT_table", "model", "param_name"}, None)
    or (None, why)."""
    import json
    from pathlib import Path
    from windviz import grading
    dd, why = day_data(pkg, version, day)
    if dd is None:
        return None, why
    try:
        X, Y = _module(pkg, "X"), _module(pkg, "Y")
        if X is None or Y is None:
            return None, "no module-X (wake.py) or module-Y (farm.py) file in your windpower folder"

        def run(mod, fn, inputs, outs):
            ok, out = grading.call(mod, fn, inputs, outs)
            if not ok:
                raise RuntimeError("your %s failed: %s" % (fn, out))
            return out
        tif = json.loads((Path(__file__).resolve().parents[1] / "data" / "scada" / ("%s_ti.json" % version))
                         .read_text(encoding="utf-8"))
        TI_all = np.array([[np.nan if x is None else x for x in row] for row in tif["TI"]], float)
        s = slice(144 * (day - 1), 144 * day)
        TI_day = TI_all[s]
        S, perf = dd["schedule"], dd["perf"]
        tab = {"lambda": np.asarray(perf["table"]["lambda"], float), "pitch_deg": np.asarray(perf["table"]["pitch_deg"], float),
               "CT": np.asarray(perf["table"]["CT"], float)}
        R = float(perf["R_m"])
        Ug = S["U_m_s"]
        CT = np.array([bilinear(tab, "CT", om * R / u, b) if (u > 0.5 and om > 0 and br < 0.5) else 0.05
                       for u, om, b, br in zip(Ug, S["Omega_rad_s"], S["pitch_deg"], S["brake_on"])])
        CT = np.clip(CT, 0.0, 1.2)
        x, y, D = np.asarray(dd["x_m"], float), np.asarray(dd["y_m"], float), float(dd["D_m"])
        N = x.size
        pad = 3.0 * D
        gx = np.linspace(x.min() - pad, x.max() + pad, n_grid)
        gy = np.linspace(y.min() - pad, y.max() + pad, n_grid)
        GX, GY = np.meshgrid(gx, gy)                                   # rows: north, columns: east
        Un, op, free, wd = dd["Un"], dd["op"] > 0.5, dd["free"] > 0.5, np.asarray(dd["wd"], float)
        p = dd["p_cos"] or 0.0
        T = Un.shape[0]
        U_free, TIf, wl = np.full(T, np.nan), np.full(T, 0.1), np.full(T, np.nan)
        U_i, P_i = np.full((T, N), np.nan), np.full((T, N), np.nan)
        field = np.full((T, n_grid, n_grid), np.nan)
        pname = "TI" if model == "gaussian" else "k_w"
        for k in range(T):
            use = free[k] & op[k] & np.isfinite(Un[k])
            if not use.any():
                use = op[k] & np.isfinite(Un[k])
            if not use.any() or not np.isfinite(wd[k]):
                continue
            U_free[k] = float(np.mean(Un[k][use]))
            ti = TI_day[k][use]
            TIf[k] = float(np.nanmean(ti)) if np.any(np.isfinite(ti)) else 0.1
            par = TIf[k] if model == "gaussian" else float(k_w)
            # your farm_flow on the RUNNING turbines only: its interface takes one thrust curve for all the
            # turbines it is given, so a stopped turbine left in would wake the turbines behind it
            on = op[k]
            ff = run(Y, "farm_flow", {"x_m": x[on].tolist(), "y_m": y[on].tolist(), "D_m": D, "U_m_s": U_free[k],
                                      "theta_deg": float(wd[k]), "power_U_m_s": Ug.tolist(),
                                      "power_kW": (S["P_elec_W"] / 1e3).tolist(), "ct_U_m_s": Ug.tolist(),
                                      "CT_tab": CT.tolist(), "model": model, "param": par,
                                      "superposition": superposition}, ["U_m_s", "P_kW", "wake_loss"])
            Uk, Pk = np.full(N, U_free[k]), np.zeros(N)                 # stopped: no power (wind set below)
            Uk[on], Pk[on] = np.asarray(ff["U_m_s"], float), np.asarray(ff["P_kW"], float)
            g = np.radians(((wd[k] - np.asarray(dd["nac_true"][k], float) + 180.0) % 360.0) - 180.0)
            kp = np.where(np.isfinite(g), np.maximum(np.cos(g), 0.0) ** p, 1.0)
            U_i[k], P_i[k], wl[k] = Uk, Pk * kp, float(np.ravel(ff["wake_loss"])[0])
            # the field: each turbine's wake on the grid (flow direction: toward theta_w + 180 deg)
            th = np.radians(wd[k])
            ex, ey = -np.sin(th), -np.cos(th)                           # unit vector along the flow
            dl = []
            for j in range(N):
                if not op[k][j]:                                        # a stopped turbine casts no wake
                    dl.append(np.zeros(GX.size))
                    continue
                dx, dy = GX.ravel() - x[j], GY.ravel() - y[j]
                xd = dx * ex + dy * ey                                  # downstream distance (m)
                rr = np.abs(-dx * ey + dy * ex)                         # distance from the wake axis (m)
                ctj = float(np.interp(Uk[j], Ug, CT))
                inp = {"x_m": np.maximum(xd, 0.0).tolist(), "r_m": rr.tolist(), "D_m": D, "CT": ctj}
                inp.update({"TI": TIf[k]} if model == "gaussian" else {"k_w": float(k_w)})
                dj = np.asarray(run(X, model, inp, ["delta"])["delta"], float)
                if model == "gaussian":                                 # the near wake: outside the model
                    def at(xm, rm, _i=inp):
                        return np.asarray(run(X, "gaussian", dict(_i, x_m=list(xm), r_m=list(rm)), ["delta"])["delta"], float)
                    dj = near_wake_ramp(at, xd, rr, D, ctj, TIf[k], dj)
                dj[(xd <= 0) | ~np.isfinite(dj)] = 0.0
                dl.append(dj)
            dsum = np.asarray(run(Y, "superpose", {"delta_ij": np.array(dl).T.tolist(), "method": superposition},
                                  ["delta"])["delta"], float)
            field[k] = np.round(U_free[k] * (1.0 - dsum).reshape(n_grid, n_grid) / 0.05) * 0.05
            # a stopped turbine's wind: the field at its position (the running turbines' wakes), nearest point
            for j in np.where(~on)[0]:
                U_i[k, j] = float(field[k][int(np.argmin(np.abs(gy - y[j]))), int(np.argmin(np.abs(gx - x[j])))])
        stops, why_off = stop_reasons(version, day, dd)
        return {"day": dd, "U_free": U_free, "TI": TIf, "wd": wd, "U_i": U_i, "P_i": P_i, "wake_loss": wl,
                "stops": stops, "why_off": why_off,
                "grid": {"x_m": gx.tolist(), "y_m": gy.tolist()}, "field": field, "CT_table": CT.tolist(),
                "model": model, "param_name": pname, "superposition": superposition}, None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your module-X or module-Y functions failed (%s: %s)" % (type(e).__name__, e)
