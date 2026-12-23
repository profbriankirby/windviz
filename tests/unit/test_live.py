"""
test_live.py -- tests of the live view's Python side (windviz.live): no browser needed.

Checks: the published turbines' sizes against their reports; the blade mesh (tip radius, chord and
thickness of a section); the constant-speed kinematics (azimuth, tip speed, blade passing); the
engine surviving a failing source and a NaN signal; capabilities with no, a broken and a passing
windpower folder; the server's endpoints on a free local port.
Packages: pytest, numpy, standard library.
"""

import json
import threading
import time
import urllib.request

import numpy as np
import pytest

from windviz import live
from windviz.live import capabilities, engine, mesh, server, sources, turbine


# ---------------------------------------------------------------------------
# 1. Turbines and meshes
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("name, R, H", [("IEA15MW", 120.97, 150.0), ("NREL5MW", 63.0, 90.0)])
def test_published_sizes(name, R, H):
    """Tip radius along the blade (hub radius + blade length) and hub height as published
    (Gaertner et al. 2020: 120.97 m, 150 m; Jonkman et al. 2009: 63 m, 90 m)."""
    d = turbine.load(name)
    assert d["hub"]["diameter_m"] / 2 + d["blade"]["z_m"][-1] == pytest.approx(R, abs=0.05)
    assert d["hub_height_m"] == pytest.approx(H)
    # tower top + tower-top-to-hub height: within 0.15 m of the hub height (the 5-MW's published
    # 87.6 m + 2.3 m = 89.9 m; the rest is the shaft's rise over the overhang at its 5-deg tilt)
    assert d["tower"]["z_m"][-1] + d["hub"]["tt_hub_m"] == pytest.approx(H, abs=0.15)


def test_blade_mesh_geometry():
    """The mesh reaches the tip radius, and a mid-span section has the planform's chord and t/c."""
    d = turbine.load("NREL5MW")
    V = np.array(mesh.blade_mesh(d)["v"]).reshape(-1, 3)
    assert V[:, 2].max() == pytest.approx(63.0, abs=0.01)
    i = len(d["blade"]["s"]) // 2
    x, y = mesh.section_outline(d, i)
    assert x.max() - x.min() == pytest.approx(1.0, abs=1e-6)          # chord fraction 0..1
    th = np.max(y[: len(y) // 2 + 1]) - np.min(y)                      # thickness / chord
    assert th == pytest.approx(d["blade"]["rthick"][i], rel=0.05)
    m = len(x)
    ring = V[i * m:(i + 1) * m]
    span = np.hypot(np.ptp(ring[:, 0]), np.ptp(ring[:, 1]))           # >= the chord
    assert span >= 0.99 * d["blade"]["chord_m"][i]


def test_scene_is_json():
    sc = mesh.scene(turbine.load("IEA15MW"))
    assert set(sc["meshes"]) >= {"blade", "hub", "nacelle", "tower", "monopile"}
    json.dumps(sc)


# ---------------------------------------------------------------------------
# 2. Source and engine
# ---------------------------------------------------------------------------
def test_constant_speed_kinematics():
    """psi(t) = psi0 - Omega t; V_tip = Omega R; f_3P = 3 Omega / (2 pi)."""
    src = sources.ConstantSpeed(R_m=60.0, B=3, rpm=10.0, dt_s=0.01)
    for _ in range(100):                                               # 1 s
        st = src.step()
    assert st["t_s"] == pytest.approx(1.0)
    assert st["psi_deg"] == pytest.approx(90.0 - 60.0)                 # 10 rpm = 60 deg/s
    assert st["values"]["tip_speed"] == pytest.approx(10 * np.pi / 30 * 60.0)
    assert st["values"]["f_3P"] == pytest.approx(0.5)


class Failing(sources.ConstantSpeed):
    """A source whose signal turns NaN after 0.5 s and whose step raises after 1 s."""
    def step(self):
        st = super().step()
        if self.t > 1.0:
            raise ValueError("student function failed")
        if self.t > 0.5:
            st["values"]["tip_speed"] = float("nan")
        return st


def test_engine_survives_failing_source():
    eng = engine.Engine(Failing(60.0, 3, 10.0, dt_s=0.01), speed=4.0)
    eng.start()
    deadline = time.time() + 5
    while time.time() < deadline and eng.frame()["error"] is None:
        time.sleep(0.05)
    eng.stop()
    f = eng.frame()
    assert f["error"] and "student function failed" in f["error"] and f["paused"]
    assert f["state"]["values"]["tip_speed"] is None                    # NaN sent as null
    assert any("tip_speed" in w for w in f["warnings"])
    assert eng.control({"cmd": "set", "key": "rpm", "value": "x"}).startswith("could not")


# ---------------------------------------------------------------------------
# 3. Capabilities
# ---------------------------------------------------------------------------
def test_capabilities_without_and_with_broken_package(tmp_path):
    c = capabilities.detect(None)
    assert c["on"] == ["published_turbine", "constant_speed"]
    pkg = tmp_path / "windpower"
    pkg.mkdir()
    (pkg / "__init__.py").write_text("")
    (pkg / "blade.json").write_text("{ not json")
    c = capabilities.detect(pkg, fresh=True)
    assert "your_rotor" not in c["on"] and "JSON" in c["why"]["B"]
    d, sc, caps, notes = live.build("your_rotor", tmp_path)
    assert d["name"] == "IEA15MW" and any("not unlocked" in n for n in notes)


# ---------------------------------------------------------------------------
# 4. Server
# ---------------------------------------------------------------------------
def test_server_endpoints():
    d = turbine.load("NREL5MW")
    sc = mesh.scene(d)
    src = sources.ConstantSpeed(sc["R_m"], 3, 12.1)
    eng = engine.Engine(src)
    port = server.free_port(18765)
    got = {}
    t = threading.Thread(target=server.serve, args=(sc, lambda: {"channels": src.channels}, eng),
                         kwargs={"port": port, "open_browser": False, "ready": lambda u: got.update(url=u)},
                         daemon=True)
    t.start()
    deadline = time.time() + 5
    while "url" not in got and time.time() < deadline:
        time.sleep(0.05)
    url = got["url"]
    time.sleep(0.2)
    assert json.loads(urllib.request.urlopen(url + "scene.json").read())["B"] == 3
    assert "rpm" in json.loads(urllib.request.urlopen(url + "setup.json").read())["channels"]
    assert b"three" in urllib.request.urlopen(url).read()
    r = urllib.request.urlopen(url + "stream", timeout=5)
    line = r.readline()
    assert line.startswith(b"data: ") and "psi_deg" in json.loads(line[6:])["state"]
    req = urllib.request.Request(url + "control", data=json.dumps({"cmd": "speed", "value": 5}).encode(),
                                 method="POST")
    assert json.loads(urllib.request.urlopen(req).read())["reply"] == "ok"
    assert eng.speed == 5.0
    eng.stop()


# ---------------------------------------------------------------------------
# 4. Step 02: the steady operating point from a family-C function
# ---------------------------------------------------------------------------
# A TOY operating_points (not the course's method): a fixed tip-speed ratio of 7 below rated, the
# rated speed and a pitch that grows with the wind above it, parked outside cut-in / cut-out.  It
# only has to return the six outputs with the right shapes, so the live view's plumbing is tested.
TOY_C = '''
import numpy as np
def operating_points(U_m_s, turbine):
    U = np.asarray(U_m_s, float)
    R, Wr = turbine["R_m"], turbine["rotor_speed_rated_rad_s"]
    run = (U >= turbine["cut_in_m_s"]) & (U <= turbine["cut_out_m_s"])
    Om = np.where(run, np.minimum(7.0 * U / R, Wr), 0.0)
    P = np.where(run, np.minimum(5e3 * U ** 3, turbine["rated_power_W"]), 0.0)
    three = run & (P >= turbine["rated_power_W"])
    pitch = np.where(run, np.where(three, 2.0 * (U - 11.0), 0.0), turbine["feather_deg"])
    return {"pitch_deg": pitch.tolist(), "Omega_rad_s": Om.tolist(), "P_elec_W": P.tolist(),
            "brake_on": (~run).astype(int).tolist(), "region": np.where(run, np.where(three, 3, 2), 0).tolist(),
            "Cp": np.where(run, 0.4, 0.0).tolist()}
'''


def _package(tmp_path, code):
    pkg = tmp_path / "windpower"
    pkg.mkdir()
    (pkg / "__init__.py").write_text("")
    (pkg / "operating_point.py").write_text(code)
    # the C case's turbine refers to the package's table file: a tiny toy table (not real data)
    (pkg / "data" / "tables").mkdir(parents=True)
    (pkg / "data" / "tables" / "NREL5MW.json").write_text(json.dumps(
        {"lambda": [2.0, 7.0, 12.0], "pitch_deg": [0.0, 10.0], "Cp": [[0.2, 0.1], [0.45, 0.2], [0.3, 0.0]]}))
    return pkg


def _caps_with_steady():
    c = capabilities.detect(None)
    return dict(c, on=c["on"] + ["steady_point"])


def test_steady_source_from_a_c_function(tmp_path):
    """make_source runs the C function once and builds a SteadyOperation: parked below cut-in,
    region 2 at 8 m/s with lambda = Omega R / U, rated power above rated, feathered above cut-out."""
    pkg = _package(tmp_path, TOY_C)
    d, sc, _, _ = live.build("NREL5MW")
    src, xy, notes, label = live.make_source(d, sc, _caps_with_steady(), str(pkg), U=8.0)
    assert isinstance(src, sources.SteadyOperation), notes
    assert {s["key"] for s in xy} >= {"power", "rpm", "pitch"}
    p2 = src.point(1.0)
    assert p2["region"] == 0 and p2["Omega_rad_s"] == 0 and p2["P_elec_W"] == 0
    p8 = src.point(8.0)
    assert p8["region"] == 2
    assert p8["lambda"] == pytest.approx(p8["Omega_rad_s"] * sc["R_m"] / 8.0)
    assert src.point(18.0)["region"] == 3
    assert src.point(18.0)["P_elec_W"] == pytest.approx(src.S["turbine"]["rated_power_W"], rel=1e-3)
    assert src.point(27.0)["pitch_deg"] == pytest.approx(src.S["turbine"]["feather_deg"])
    st = src.step()
    assert st["values"]["U"] == pytest.approx(8.0) and st["yaw_deg"] == pytest.approx(225.0)
    src.set("ramp", 3.0)                               # 3 m/s per minute: 0.05 m/s per second
    for _ in range(int(round(1.0 / src.dt_s))):
        src.step()
    assert src.U == pytest.approx(8.05, abs=1e-6)
    json.dumps(xy)                                     # the page receives it as JSON


def test_steady_falls_back_without_a_working_c(tmp_path):
    """A C function that raises, a missing package, or your own rotor: step 01's constant speed,
    with a note saying why -- never an exception."""
    bad = _package(tmp_path, "def operating_points(U_m_s, turbine):\n    raise ValueError('not yet')\n")
    d, sc, _, _ = live.build("NREL5MW")
    src, xy, notes, _ = live.make_source(d, sc, _caps_with_steady(), str(bad))
    assert isinstance(src, sources.ConstantSpeed) and xy == []
    assert any("not yet" in n for n in notes)
    src, _, notes, _ = live.make_source(d, sc, _caps_with_steady(), str(tmp_path / "nowhere"))
    assert isinstance(src, sources.ConstantSpeed)
    stud = dict(d, name="your_rotor")
    src, _, notes, _ = live.make_source(stud, sc, _caps_with_steady(), str(bad))
    assert isinstance(src, sources.ConstantSpeed) and any("published turbine" in n for n in notes)


def test_engine_time_speed_envelope_and_long_steps():
    """Decision 9e: speeds are clamped to 1..3600 (no slow motion); a quasi-steady source takes
    longer steps at high speed without changing its result; each frame sent carries the min and
    max of every signal since the previous one."""
    src = sources.ConstantSpeed(60.0, 3, 10.0, dt_s=0.02)
    eng = engine.Engine(src, speed=0.1)
    assert eng.speed == 1.0
    eng.control({"cmd": "speed", "value": 1e6})
    assert eng.speed == 3600.0
    assert eng._step_size(30.0) > src.dt_s and eng._step_size(30.0) <= src.max_dt_s
    eng.take_frame()                                   # start a new envelope interval
    eng._advance(50, 0.5)                              # 25 s of simulated time in long steps
    f = eng.take_frame()
    assert f["state"]["t_s"] == pytest.approx(0.02 + 25.0)
    lo, hi = f["env"]["azimuth"]                       # the azimuth sweeps the full circle
    assert lo < 30.0 and hi > 330.0
    assert "rpm" not in f["env"]                       # constant signals carry no envelope
    assert eng.take_frame()["env"] == {}               # a new interval starts empty

    class OldStyle(sources.ConstantSpeed):             # step() without a length: never long steps
        def step(self):
            return super().step()
    assert engine.Engine(OldStyle(60.0, 3, 10.0), speed=3600)._step_size(30.0) == 0.02
