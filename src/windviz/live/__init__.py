"""
windviz.live -- a live view of a whole turbine in your browser: drawn to scale with its real blade,
turning in real time, with the signals you choose beside it.  It grows with your homework: each
capability switches on when the course families it needs pass (windviz.live.capabilities).

Pieces (each usable alone):
  turbine       the turbine's outer geometry as plain data (published turbines; your B rotor)
  mesh          triangle meshes and the scene the page draws
  sources       what moves the turbine (step 01: a constant rotor speed; step 02: your steady
                operating point at a wind speed you set)
  homework      calls YOUR family functions once at start-up (C's schedule, T's C_T table)
  engine        runs a source against the wall clock; survives a failing source
  capabilities  what your functions unlock
  server        the local web server and the page (static/)

Quick use:
  from windviz import live
  live.run(turbine="IEA15MW")                  # the published 15-MW turning at its rated speed
  live.run(turbine="your_rotor", package="path/to/folder with windpower")
Packages: numpy (and the standard library).
"""

import re

from windviz.live import capabilities, engine, homework, mesh, sources, turbine   # noqa: F401


def build(turbine_name="IEA15MW", package=None, fresh=False):
    """Everything a run needs, without serving it: (turbine data, scene, capabilities, notes).
    turbine_name 'your_rotor' uses your blade.json when family B passes, else falls back to the
    IEA 15-MW and says why in notes.  Never raises for a missing or broken windpower folder."""
    from pathlib import Path
    import json
    notes = []
    pkg = None
    if package is not None:
        try:
            from windviz import student
            pkg = student.find(package)
        except Exception:
            notes.append("no windpower package found at %s: showing what needs no homework" % package)
    caps = capabilities.detect(pkg, fresh=fresh)
    if caps["message"] and (package is None or pkg is not None):
        notes.append(caps["message"])
    d = None
    if turbine_name == "your_rotor":
        if "your_rotor" in caps["on"]:
            from windviz import cases
            v = caps["versions"]["B"]
            bl = json.loads((Path(pkg) / cases.families()["B"]["file"]).read_text(encoding="utf-8"))
            d = turbine.from_design(bl, cases.design(v), v)
        else:
            why = caps["why"].get("B")
            notes.append("your rotor is not unlocked yet (family B must pass%s): showing the IEA 15-MW"
                         % ("; B: " + why if why else ""))
            turbine_name = "IEA15MW"
    if d is None:
        d = turbine.load(turbine_name)
    return d, mesh.scene(d), caps, notes


def make_source(d, sc, caps, package=None, rpm=None, U=8.0, yaw_deg=225.0, log=None, step=None,
                sheet_changes=None, base_step=None):
    """make_source_ (below), remembering your package and families on the source (for serve's
    section inset, which uses your BEM when family T passes).  sheet_changes: None, or
    {"section.key": value} given to homework.turbine_sheet: a what-if on the turbine sheet your
    torque law and controller read (steps 03-08).  base_step (steps 09 on): the highest earlier
    step stacked under the new layer (e.g. 6: loads but no vibration or twin, for speed); None: all."""
    top_all = 99 if step is None else float(step)
    lim = top_all if base_step is None else min(top_all, float(base_step))
    out = make_source_(d, sc, caps, package, rpm, U, yaw_deg, log, None if lim >= 99 else lim, sheet_changes)
    try:
        from windviz import student
        out[0].package_path = student.find(package)
    except Exception:
        out[0].package_path = None
    top = lim                                          # 7.5 is step 07b
    if (top >= 5 and "blade_loads" in caps["on"] and out[0].package_path is not None
            and isinstance(out[0], (sources.TorqueLoop, sources.SupervisedTurbine))):
        wrapped, why = _blade_loads(out[0], d, log or (lambda s: None))
        if wrapped is None:
            out[2].append(why + ": blade loads not shown")
        else:
            out = (wrapped, out[1], out[2], out[3].replace("(build-up step 04)", "with your blade loads (build-up step 05)")
                   .replace("(build-up step 03)", "with your blade loads (build-up step 05)"))
    if (top >= 6 and "support_loads" in caps["on"] and out[0].package_path is not None
            and "thrust_kN" in out[0].channels and "Q_aero" in out[0].channels):
        wrapped, why = _support_loads(out[0], d)
        if wrapped is None:
            out[2].append(why + ": drivetrain and tower loads not shown")
        else:
            lab = out[3]
            if "with your blade loads" in lab:
                lab = lab.replace("with your blade loads (build-up step 05)", "with your blade, drivetrain and tower loads (build-up step 06)")
            else:
                lab = lab.replace("(build-up step 04)", "with your drivetrain and tower loads (build-up step 06)") \
                         .replace("(build-up step 03)", "with your drivetrain and tower loads (build-up step 06)")
            out = (wrapped, out[1], out[2], lab)
    # step 07: the Campbell diagram (no new source: a fixed diagram the page marks with the
    # current rotor speed), with the lines your O and P functions allow
    parts = [k for k, cap in (("tower", "campbell_tower"), ("blades", "campbell_blades")) if cap in caps["on"]]
    if top >= 7 and parts and out[0].package_path is not None:
        (log or (lambda s: None))("running your support_modes (O) and blade_campbell, coleman, nP_crossings (P) "
                                  "over the rotor speeds for the Campbell diagram")
        cb, why = homework.campbell(out[0].package_path, d["name"], parts)
        if cb is None:
            out[2].append(why + ": no Campbell diagram")
        else:
            out[0].campbell = cb
            out[2].extend(n + " in the Campbell diagram" for n in cb["notes"])
            out = (out[0], out[1], out[2], re.sub(r" ?\(build-up step 0\d\)$", " and the Campbell diagram (build-up step 07)", out[3]))
    # step 07b: the turbine vibrating (your Q), on the step-05/06 loads and the step-07 frequencies
    if (top >= 7.5 and "dynamics" in caps["on"] and getattr(out[0], "campbell", None) is not None
            and layer(out[0], sources.SupportLoads) is not None and layer(out[0], sources.BladeLoads) is not None):
        wrapped, why = _dynamics(out[0], d, sc, log or (lambda s: None))
        if wrapped is None:
            out[2].append(why + ": the turbine is not shown vibrating")
        else:
            out = (wrapped, out[1], out[2], out[3].replace("and the Campbell diagram (build-up step 07)",
                                                           "and the Campbell diagram, vibrating (build-up step 07b)"))
    # step 08: active tower damping (your R) on the vibrating turbine, beside an undamped twin
    from windviz.live import dynamics as _dyn
    if top >= 8 and "tower_damping" in caps["on"] and layer(out[0], _dyn.TurbineDynamics) is not None:
        wrapped, why = _damping(out[0], d, log or (lambda s: None))
        if wrapped is None:
            out[2].append(why + ": no active tower damping")
        else:
            out = (wrapped, out[1], out[2], out[3].replace(", vibrating (build-up step 07b)",
                                                           ", vibrating, with active tower damping (build-up step 08)"))
    # step 09: yaw control (your U) on whatever turbine is below (steps 04-08)
    if top_all >= 9 and "yaw" in caps["on"] and out[0].package_path is not None:
        if layer(out[0], sources.SupervisedTurbine) is None:
            out[2].append("yaw control needs your whole controller (step 04): no yaw control")
        else:
            from windviz.live import yaw as _yaw
            (log or (lambda s: None))("preparing yaw control: your fit_cos_exponent on the yawed-BEM tables, "
                                      "then industrial_step / pi_step every 0.5 s and yaw_metrics every 10 s (family U)")
            yd, why = homework.yaw_data(out[0].package_path, d["name"])
            if yd is None:
                out[2].append(why + ": no yaw control")
            else:
                pkg_path = out[0].package_path
                out = (_yaw.YawControl(out[0], yd, theta0=yaw_deg), out[1], out[2],
                       re.sub(r" ?\(build-up step 0[0-9]b?\)$", "", out[3]) + ", with your yaw control (build-up step 09)")
                out[0].package_path = pkg_path
    # step 09b: individual pitch control (your S) on the turbine with blade loads (steps 05-09)
    if top_all >= 9.5 and "ipc" in caps["on"] and out[0].package_path is not None:
        if layer(out[0], sources.SupervisedTurbine) is None or layer(out[0], sources.BladeLoads) is None:
            out[2].append("individual pitch control needs your whole controller (step 04) and blade loads "
                          "(step 05): no individual pitch control")
        else:
            from windviz.live import ipc as _ipc
            (log or (lambda s: None))("preparing individual pitch control: the wind over the rotor (shear, yaw, "
                                      "turbulence gradients), your coleman, flap_sensitivity, ipc_gains, ipc_step "
                                      "every 0.1 s and load_1p every 5 s (family S)")
            idata, why = homework.ipc_data(out[0].package_path, d["name"])
            if idata is None:
                out[2].append(why + ": no individual pitch control")
            else:
                pkg_path = out[0].package_path
                out = (_ipc.IndividualPitch(out[0], idata, d["hub_height_m"]), out[1], out[2],
                       re.sub(r" ?\(build-up step 0[0-9]b?\)$", "", out[3])
                       + ", with your individual pitch control (build-up step 09b)")
                out[0].package_path = pkg_path
    out[0].passed = list(caps.get("passed", []))
    out[0].turbine_name = d["name"]
    return out


def _made(obj, cls, args, kwargs=None):
    """Remember how a source layer was made (damping.twin_of rebuilds the chain from it)."""
    obj.__dict__["_ctor"] = (cls, tuple(args), dict(kwargs or {}))
    return obj


def _damping(src, d, say):
    """Step 08: wrap the step-07b source with active tower damping (damping.TowerDamping) and build
    its undamped twin."""
    from windviz.live import damping
    say("preparing active tower damping: your thrust_slope along the rated-power line, then damper_gains, "
        "and tower_rhs, notch_step, fa_damper_step, ss_damper_step every step (family R)")
    dd, why = homework.damping_data(src.package_path, d["name"])
    if dd is None:
        return None, why
    wave, why_w = homework.wave_shape(src.package_path, d["name"])
    if wave is not None:
        say("offshore: the monopile's side-side shape from your eb_element and assemble (family M) on the "
            "published support, %.0f m of water, %.1f m pile; waves at 90 deg to the wind available"
            % (wave["depth_m"], wave["D_m"]))
    say("building the undamped twin of the whole turbine (your controller, loads and Newmark again)")
    try:
        twin = damping.twin_of(src)
        return damping.TowerDamping(src, dd, twin, wave=wave), None
    except Exception as e:                                             # noqa: BLE001 (any student error)
        return None, "your family-R functions failed (%s: %s)" % (type(e).__name__, e)


def layer(src, cls):
    """The source layer of class cls inside src (step 06 wraps step 05 wraps a turbine), or None."""
    while src is not None:
        if isinstance(src, cls):
            return src
        src = src.__dict__.get("inner")
    return None


def _dynamics(src, d, sc, say):
    """Step 07b: wrap the step-06 source with the vibrating turbine (dynamics.TurbineDynamics)."""
    import numpy as np
    from windviz.live import dynamics
    say("preparing the vibrating turbine: your newmark_modal, aero_damping, pitch_imbalance, "
        "imbalance_response, dynamic_amplification (family Q)")
    bl, sl = layer(src, sources.BladeLoads), layer(src, sources.SupportLoads)
    r = bl.r_hub + np.asarray(bl.s, float)                       # blade radii of the structural stations (m)
    dyn, why = homework.dynamics_data(src.package_path, d["name"], src.campbell, bl.m.tolist(), r.tolist(),
                                      d["blade"]["chord_m"], sc["R_m"])
    if dyn is None:
        return None, why
    H = float(sl.z[-1] - sl.z[0])
    return _made(dynamics.TurbineDynamics(src, dyn, H_m=H), dynamics.TurbineDynamics, (dyn,), {"H_m": H}), None


def _support_loads(src, d):
    """Step 06: wrap a running source with your drivetrain and tower loads (sources.SupportLoads)."""
    struct, why = homework.support_structure(d["name"])
    if struct is None:
        return None, why
    fns, why = homework.support_functions(src.package_path, struct)
    if fns is None:
        return None, why
    return _made(sources.SupportLoads(src, struct, fns), sources.SupportLoads, (struct, fns)), None


def _blade_loads(src, d, say):
    """Step 05: wrap a running source with your blade loads (sources.BladeLoads), or (None, why)."""
    pkg = src.package_path
    struct, why = homework.blade_structure(d["name"])
    if struct is None:
        return None, why
    fns, why = homework.blade_functions(pkg, struct)
    if fns is None:
        return None, why
    say("running your bem_sections (family T) on a grid of tip-speed ratio and pitch, every section")
    bem, why = homework.section_tables(pkg, d["name"])
    if bem is None:
        return None, why
    return _made(sources.BladeLoads(src, struct, fns, bem), sources.BladeLoads, (struct, fns, bem)), None


def make_source_(d, sc, caps, package=None, rpm=None, U=8.0, yaw_deg=225.0, log=None, step=None,
                 sheet_changes=None):
    """The richest source your unlocked capabilities allow (up to build-up step `step`; None: all),
    never failing:
      start_stop (E, F, G, H) on a published turbine  -> sources.SupervisedTurbine: your whole
                                                         controller (H) in the course plant (step 04)
      torque_control (C and E) on a published turbine -> sources.TorqueLoop: your torque_step
                                                         flying the rotor in turbulence (step 03)
      steady_point (family C) on a published turbine  -> sources.SteadyOperation, with your C_T and
                                                         thrust when rotor_thrust (C and T) is on
      otherwise                                       -> sources.ConstantSpeed
    Returns (source, x-y chart specs, notes, label).  log(text) receives progress lines."""
    import numpy as np
    say = log or (lambda s: None)
    notes = []
    R, B = sc["R_m"], d["B"]
    top = 99 if step is None else int(step)
    if "start_stop" in caps["on"] and top >= 4 and d["name"] in homework.TURBINES:
        pkg = None
        try:
            from windviz import student
            pkg = student.find(package)
        except Exception:
            pass
        if pkg is not None:
            res, why = _supervised(pkg, d, R, B, caps, U, yaw_deg, say, sheet_changes)
            if res is not None:
                return res + (notes, "your whole controller: start, run, stop (build-up step 04)")
            notes.append(why + ": showing an earlier step instead")
    if "steady_point" in caps["on"] and top >= 2:
        pkg = None
        try:
            from windviz import student
            pkg = student.find(package)
        except Exception:
            pass
        if d["name"] not in homework.TURBINES:
            notes.append("the steady operating point needs a published turbine (its rated power and speed limits): "
                         "showing your rotor at a constant speed")
        elif pkg is not None:
            say("running your operating_points (family C) on the %s from 0 to 30 m/s" % d["name"])
            # grid: 0.2 m/s steps plus both sides of cut-in and cut-out, where the schedule jumps
            S, why = homework.steady_schedule(pkg, d["name"], [0.0])
            if S is not None:
                tb = S["turbine"]
                cut = [tb["cut_in_m_s"], tb["cut_out_m_s"]]
                Ug = np.unique(np.concatenate([np.arange(0.0, 30.0001, 0.2),
                                               [c + e for c in cut for e in (-1e-6, 0.0, 1e-6)]]))
                S, why = homework.steady_schedule(pkg, d["name"], Ug)
            if S is None:
                notes.append(why + ": showing a constant rotor speed")
            else:
                ct = None
                if "rotor_thrust" in caps["on"]:
                    say("running your performance_tables (family T) on the %s rotor for C_T" % d["name"])
                    ct, why = homework.ct_table(pkg, d["name"], np.arange(1.0, 24.01, 1.0), np.arange(-2.0, 32.01, 2.0))
                    if ct is None:
                        notes.append(why + ": thrust not shown")
                cp, _ = homework.given_cp_table(pkg, d["name"])
                if "torque_control" in caps["on"] and top >= 3:
                    loop, why = _torque_loop(pkg, d, R, B, S, cp, ct, U, yaw_deg, say, sheet_changes)
                    if loop is not None:
                        return loop + (notes, "your torque law in turbulence (build-up step 03)")
                    notes.append(why + ": showing the steady operating point instead")
                src = sources.SteadyOperation(R, B, S, ct=ct, U0=U, yaw_deg=yaw_deg)
                return src, src.xy(cp), notes, "steady operating point (build-up step 02)"
    if rpm is None:                        # rated speed, or a tip speed of 70 m/s for your rotor
        rated = d["operation"].get("rated_rpm")
        rpm = rated if rated else 70.0 / R * 30.0 / 3.141592653589793
    src = sources.ConstantSpeed(R, B, rpm, rpm_max=2.0 * rpm, yaw_deg=yaw_deg)
    return src, [], notes, "constant rotor speed (build-up step 01)"


def _torque_loop(pkg, d, R, B, S, table, ct, U, yaw_deg, say, changes=None):
    """Step 03's source, or (None, why): your torque_step (E) on the package's turbine sheet and
    table, the turbulent winds of the visible capstone cases, your C schedule for the stand-in pitch."""
    import numpy as np
    sheet, why = homework.turbine_sheet(pkg, d["name"], changes)
    if sheet is None:
        return None, why
    if table is None or "CQ" not in table:
        return None, "the package's performance table has no C_Q (the rotor needs its torque)"
    say("checking your torque_step (family E) on a speed ramp")
    stepper, why = homework.torque_stepper(pkg, sheet)
    if stepper is None:
        return None, why
    bank, why = homework.turbulence_bank(d["name"])
    if bank is None:
        say(why)
    Om = np.linspace(0.0, 1.25, 126) * stepper[1]["Omega_rated_rad_s"]
    gen, why = homework.generator_curve(pkg, stepper[1], Om)
    if gen is None:
        say(why)
    src = sources.TorqueLoop(R, B, sheet, table, S, stepper, bank=bank, ct=ct, U0=U, yaw_deg=yaw_deg)
    return (src, src.xy((Om, gen[0]) if gen is not None else None)), None


def _schedule(pkg, d, say):
    """Your C schedule on step 02's wind grid (0.2 m/s steps plus both sides of cut-in and
    cut-out), or (None, why)."""
    import numpy as np
    say("running your operating_points (family C) on the %s from 0 to 30 m/s" % d["name"])
    S, why = homework.steady_schedule(pkg, d["name"], [0.0])
    if S is None:
        return None, why
    tb = S["turbine"]
    cut = [tb["cut_in_m_s"], tb["cut_out_m_s"]]
    Ug = np.unique(np.concatenate([np.arange(0.0, 30.0001, 0.2), [c + e for c in cut for e in (-1e-6, 0.0, 1e-6)]]))
    return homework.steady_schedule(pkg, d["name"], Ug)


def _region_fn(pkg, sheet):
    """f(Omega, beta) -> your torque law's region (family E generator_torque) at that speed and pitch."""
    mod = homework._module(pkg, "E")
    law = dict(sheet["torque_law"])

    def region(Om, beta):
        return float(mod.generator_torque([float(Om)], [float(beta)], law)["region"][0])
    return region


def _supervised(pkg, d, R, B, caps, U, yaw_deg, say, changes=None):
    """Step 04's source, or (None, why): your controller (H) on the package's turbine sheet and
    table, in the turbulent winds of the visible capstone cases.  Your C schedule, T tables and E
    torque law, when they pass, only add chart curves and the thrust."""
    import numpy as np
    sheet, why = homework.turbine_sheet(pkg, d["name"], changes)
    if sheet is None:
        return None, why
    raw, why = homework.raw_table(pkg, d["name"])
    if raw is None:
        return None, why
    table, why = homework.given_cp_table(pkg, d["name"])
    say("starting your controller (family H: controller_params, then controller_step at rest)")
    ctl, why = homework.controller(pkg, sheet, raw)
    if ctl is None:
        return None, why
    bank, why = homework.turbulence_bank(d["name"])
    if bank is None:
        say(why)
    S = None
    if "steady_point" in caps["on"]:
        S, why = _schedule(pkg, d, say)
        if S is None:
            say(why)
    ct = None
    if "rotor_thrust" in caps["on"]:
        say("running your performance_tables (family T) on the %s rotor for C_T" % d["name"])
        ct, why = homework.ct_table(pkg, d["name"], np.arange(1.0, 24.01, 1.0), np.arange(-2.0, 32.01, 2.0))
    gen = None
    if "E" in caps.get("passed", []):
        Om = np.linspace(0.0, 1.25, 126) * sheet["torque_law"]["Omega_rated_rad_s"]
        g, _ = homework.generator_curve(pkg, sheet["torque_law"], Om)
        gen = (Om, g[0]) if g is not None else None
    region_fn = _region_fn(pkg, sheet) if gen is not None else None   # your E's region, per step
    kw = dict(bank=bank, ct=ct, schedule=S, U0=U, yaw_deg=yaw_deg, region_fn=region_fn)
    src = _made(sources.SupervisedTurbine(R, B, sheet, table, ctl, **kw), sources.SupervisedTurbine,
                (R, B, sheet, table, ctl), kw)
    # a what-if on the pitch loop while running (step 08's slider): your controller_params again on
    # the sheet with a new natural frequency w_n of the pitch loop (family F's gains
    # Kp = 2 zeta w_n k, Ki = w_n^2 k follow from it in YOUR code); returns (step, params) or (None, why)
    wn0 = sheet.get("pitch_control", {}).get("wn_rad_s")
    if wn0 is None:                                   # a sheet without w_n: no slider
        return (src, src.xy(gen)), None
    src.pitch_wn = float(wn0)

    def remake(wn, _base=dict(changes or {})):
        sh2, why = homework.turbine_sheet(pkg, d["name"], dict(_base, **{"pitch_control.wn_rad_s": float(wn)}))
        return homework.controller(pkg, sh2, raw) if sh2 is not None else (None, why)
    src.remake_controller = remake
    return (src, src.xy(gen)), None


FAMILY_LABELS = {"": "kinematics and the plant", "C": "your operating point (family C)",
                 "E": "your torque law (family E)", "H": "your controller (family H: E, F, G inside)",
                 "I": "your design loads (family I)", "J": "your blade sizing (family J)",
                 "K": "your drivetrain (family K)", "L": "your tower sizing (family L)",
                 "M": "your tower finite elements (family M)", "N": "your blade modes (family N)",
                 "T": "your performance tables (family T)", "Q": "your forced response (family Q)",
                 "R": "your active tower damping (family R)"}


def serve(sc, caps, src, xy=(), label="", speed=1.0, port=8765, open_browser=True, ready=None):
    """Serve the live view of a built scene and source until Ctrl+C (what run() ends with; a
    build-up script calls build, make_source, prints its narrative, then serve)."""
    from windviz.live import server
    if sc.get("section") and "U" in src.channels and not getattr(src, "section", None):
        src.section = sc["section"]            # the blade section of the page's inset (2/3 R)
        bem = None
        pkg = getattr(src, "package_path", None)
        if pkg is not None and "T" in getattr(src, "passed", []) and getattr(src, "turbine_name", None) in homework.TURBINES:
            bem = getattr(src, "bem_tables", None)            # step 05 has run them already
            if bem is None:
                print("Running your bem_sections (family T) on a grid of tip-speed ratio and pitch for the section inset ...")
                bem, why = homework.section_tables(pkg, src.turbine_name)
            if bem is None:
                print("Note: %s; the inset uses the momentum estimate." % why)
        sources.add_section(src, bem)
    eng = engine.Engine(src, speed=speed)
    # the time charts' first signals (the page fills up to 8 from the rest)
    order = ("U", "power_MW", "rpm", "pitch", "Cp", "thrust_kN", "lambda", "region", "mode")
    if layer(src, sources.BladeLoads):         # step 05: the blade loads first
        order = ("U", "power_MW", "rpm", "pitch", "M_root", "tip_defl", "clearance", "eps_cap", "DEL_root")
    if layer(src, sources.SupportLoads):       # step 06: the drivetrain and tower
        order = ("U", "power_MW", "thrust_kN", "M_root", "shaft_vm", "M_fa_top", "M_base", "util", "tower_defl")
    from windviz.live import dynamics
    if layer(src, dynamics.TurbineDynamics):   # step 07b: the vibrating turbine
        order = ("U", "power_MW", "x_fa", "a_fa", "M_base_dyn", "tip_dyn", "x_ss", "DAF", "zeta_fa")
    from windviz.live import damping
    if layer(src, damping.TowerDamping):       # step 08: the dampers beside the undamped twin
        order = ("U", "power_MW", "x_fa", "x_ss", "pitch", "dQ", "M_base_dyn", "DEL_fa")
        sea = getattr(layer(src, damping.TowerDamping), "sea", None)
        if sea is not None and sea.Hs > 0:     # opening on a sea: its surface and the side-side DEL
            order = ("U", "power_MW", "eta", "x_ss", "F_wave", "dQ", "x_fa", "DEL_ss")
    from windviz.live import yaw as _yaw
    if layer(src, _yaw.YawControl):            # step 09: the wind direction and the nacelle
        order = ("theta", "yaw_err", "yaw_rate", "power_MW", "cos_p", "U", "yaw_travel", "yaw_starts")
    from windviz.live import ipc as _ipc
    if layer(src, _ipc.IndividualPitch):       # step 09b: each blade's moment and pitch
        order = ("M1", "M_tilt", "M_yaw", "db1", "amp_1P", "DEL_1", "U", "pitch")
    first = [k for k in order if k in src.channels]

    def setup():
        return {"channels": src.channels, "inputs": src.inputs, "capabilities": caps, "xy": list(xy),
                "families": FAMILY_LABELS, "source": label, "yaw0_deg": src.yaw0, "plot_first": first,
                "groups": getattr(src, "groups", {}),
                "bend": (dict(src.bend_setup(), fracs=src.DISP, root_m=sc["blade_root_m"], length_m=sc["blade_length_m"])
                         if layer(src, sources.BladeLoads) else None),
                "tower": (dict(src.tower_setup(), z_hub_m=homework.support_hub_height(getattr(src, "turbine_name", None)))
                          if layer(src, sources.SupportLoads) else None),
                "campbell": getattr(src, "campbell", None),
                "ipc": layer(src, _ipc.IndividualPitch).ipc_setup() if layer(src, _ipc.IndividualPitch) else None,
                "section": dict(src.section, **getattr(src, "section_refs", {})) if getattr(src, "section", None) else None}
    return server.serve(sc, setup, eng, port=port, open_browser=open_browser, ready=ready)


def run(turbine="IEA15MW", package=None, rpm=None, speed=1.0, port=8765, open_browser=True,
        ready=None, yaw_deg=225.0, U=8.0, log=None, steady=True, step=None):
    """Build the turbine and serve the live view until Ctrl+C (module header).  step: the highest
    build-up step to show (None: everything your package unlocks); steady=False is step=1, step
    01's constant rotor speed even when family C is unlocked."""
    d, sc, caps, notes = build(turbine, package)
    if not steady:
        step = 1
    if step is not None and step < 2:
        caps = dict(caps, on=[k for k in caps["on"] if k not in ("steady_point", "rotor_thrust", "torque_control", "start_stop")])
    src, xy, more, label = make_source(d, sc, caps, package, rpm=rpm, U=U, yaw_deg=yaw_deg, log=log, step=step)
    sc["notes"] = sc["notes"] + notes + more
    return serve(sc, caps, src, xy, label, speed=speed, port=port, open_browser=open_browser, ready=ready)
