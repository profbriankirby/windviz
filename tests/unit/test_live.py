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
