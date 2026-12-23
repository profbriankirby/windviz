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


def make_source(d, sc, caps, package=None, rpm=None, U=8.0, yaw_deg=225.0, log=None):
    """The richest source your unlocked capabilities allow, never failing:
      steady_point (family C) on a published turbine -> sources.SteadyOperation, with your C_T and
                                                        thrust when rotor_thrust (C and T) is on
      otherwise                                      -> sources.ConstantSpeed
    Returns (source, x-y chart specs, notes, label).  log(text) receives progress lines."""
    import numpy as np
    say = log or (lambda s: None)
    notes = []
    R, B = sc["R_m"], d["B"]
    if "steady_point" in caps["on"]:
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
                src = sources.SteadyOperation(R, B, S, ct=ct, U0=U, yaw_deg=yaw_deg)
                return src, src.xy(cp), notes, "steady operating point (build-up step 02)"
    if rpm is None:                        # rated speed, or a tip speed of 70 m/s for your rotor
        rated = d["operation"].get("rated_rpm")
        rpm = rated if rated else 70.0 / R * 30.0 / 3.141592653589793
    src = sources.ConstantSpeed(R, B, rpm, rpm_max=2.0 * rpm, yaw_deg=yaw_deg)
    return src, [], notes, "constant rotor speed (build-up step 01)"


FAMILY_LABELS = {"": "kinematics", "C": "your operating point (family C)", "T": "your performance tables (family T)"}


def serve(sc, caps, src, xy=(), label="", speed=1.0, port=8765, open_browser=True, ready=None):
    """Serve the live view of a built scene and source until Ctrl+C (what run() ends with; a
    build-up script calls build, make_source, prints its narrative, then serve)."""
    from windviz.live import server
    eng = engine.Engine(src, speed=speed)
    # the time charts' first signals (the page fills up to 8 from the rest)
    first = [k for k in ("U", "power_MW", "rpm", "pitch", "Cp", "thrust_kN", "lambda", "region")
             if k in src.channels]

    def setup():
        return {"channels": src.channels, "inputs": src.inputs, "capabilities": caps, "xy": list(xy),
                "families": FAMILY_LABELS, "source": label, "yaw0_deg": src.yaw0, "plot_first": first}
    return server.serve(sc, setup, eng, port=port, open_browser=open_browser, ready=ready)


def run(turbine="IEA15MW", package=None, rpm=None, speed=1.0, port=8765, open_browser=True,
        ready=None, yaw_deg=225.0, U=8.0, log=None, steady=True):
    """Build the turbine and serve the live view until Ctrl+C (module header).  steady=False keeps
    step 01's constant rotor speed even when family C is unlocked."""
    d, sc, caps, notes = build(turbine, package)
    if not steady:
        caps = dict(caps, on=[k for k in caps["on"] if k not in ("steady_point", "rotor_thrust")])
    src, xy, more, label = make_source(d, sc, caps, package, rpm=rpm, U=U, yaw_deg=yaw_deg, log=log)
    sc["notes"] = sc["notes"] + notes + more
    return serve(sc, caps, src, xy, label, speed=speed, port=port, open_browser=open_browser, ready=ready)
