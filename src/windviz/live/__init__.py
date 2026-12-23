"""
windviz.live -- a live view of a whole turbine in your browser: drawn to scale with its real blade,
turning in real time, with the signals you choose beside it.  It grows with your homework: each
capability switches on when the course families it needs pass (windviz.live.capabilities).

Pieces (each usable alone):
  turbine       the turbine's outer geometry as plain data (published turbines; your B rotor)
  mesh          triangle meshes and the scene the page draws
  sources       what moves the turbine (step 01: a constant rotor speed)
  engine        runs a source against the wall clock; survives a failing source
  capabilities  what your functions unlock
  server        the local web server and the page (static/)

Quick use:
  from windviz import live
  live.run(turbine="IEA15MW")                  # the published 15-MW turning at its rated speed
  live.run(turbine="your_rotor", package="path/to/folder with windpower")
Packages: numpy (and the standard library).
"""

from windviz.live import capabilities, engine, mesh, sources, turbine   # noqa: F401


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


def run(turbine="IEA15MW", package=None, rpm=None, speed=1.0, port=8765, open_browser=True,
        ready=None, yaw_deg=225.0):
    """Build the turbine and serve the live view until Ctrl+C (module header)."""
    from windviz.live import server
    d, sc, caps, notes = build(turbine, package)
    sc["notes"] = sc["notes"] + notes
    rated = d["operation"].get("rated_rpm")
    R = sc["R_m"]
    if rpm is None:                        # rated speed, or a tip speed of 70 m/s for your rotor
        rpm = rated if rated else 70.0 / R * 30.0 / 3.141592653589793
    src = sources.ConstantSpeed(R, d["B"], rpm, rpm_max=2.0 * rpm, yaw_deg=yaw_deg)   # nacelle position (deg from north)
    eng = engine.Engine(src, speed=speed)

    def setup():
        return {"channels": src.channels, "inputs": src.inputs, "capabilities": caps,
                "source": "constant rotor speed (build-up step 01)", "yaw0_deg": src.yaw0,
                "plot_first": ["rpm"]}
    return server.serve(sc, setup, eng, port=port, open_browser=open_browser, ready=ready)
