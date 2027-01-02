"""
test_live.py -- tests of the live view's Python side (windviz.live): no browser needed.

Checks: the published turbines' sizes against their reports; the blade mesh (tip radius, chord and
thickness of a section); the constant-speed kinematics (azimuth, tip speed, blade passing); the
engine surviving a failing source and a NaN signal; capabilities with no, a broken and a passing
windpower folder; the server's endpoints on a free local port.
Packages: pytest, numpy, standard library.
"""

import json
import math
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
# 4. Level 02: the steady operating point from a module-C function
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
    assert src.channels["region"]["levels"] == sources.REGION_LEVELS
    # the toy schedule's lambda = 7 with the case's R; the view uses the rotor-plane radius (precone)
    assert src.channels["lambda"]["ref"]["value"] == pytest.approx(7.0, rel=2e-3)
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
    """A C function that raises, a missing package, or your own rotor: level 01's constant speed,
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


# ---------------------------------------------------------------------------
# 5. Level 03: the rotor flown by a module-E torque_step (decision 9f)
# ---------------------------------------------------------------------------
# A TOY torque_step (not the course's law): Q_gen = -k Omega^2 with no filter and no rate limit.
TOY_E = '''
def torque_step(state, Omega_meas_rad_s, pitch_deg, dt_s, params):
    q = -params["k_Nms2"] * Omega_meas_rad_s ** 2
    return {"Omega_f_rad_s": Omega_meas_rad_s, "Q_gen_Nm": max(q, -params["Q_max_Nm"]), "region": 2.0}, {}
def generator_torque(Omega_f_rad_s, pitch_deg, params):
    return {"Q_gen_Nm": [-params["k_Nms2"] * w ** 2 for w in Omega_f_rad_s], "region": [2.0] * len(Omega_f_rad_s)}
'''
# a toy sheet and table (not real data): C_Q falls from 0.08 at lambda 2 to 0 at lambda 12
TOY_SHEET = {"drivetrain": {"J_kg_m2": 4.0e7}, "air": {"rho_kg_m3": 1.225},
             "operation": {"generator_efficiency": 0.95, "feather_deg": 90.0, "cut_in_m_s": 3.0,
                           "cut_out_m_s": 25.0, "pitch_min_deg": 0.0, "rated_power_W": 5.0e6},
             "pitch_control": {"rate_max_deg_s": 8.0},
             "torque_law": {"k_Nms2": 2.0e6, "Q_max_Nm": 5.0e6, "Omega_rated_rad_s": 1.25}}
TOY_TABLE = {"lambda": [2.0, 7.0, 12.0], "pitch_deg": [0.0, 10.0],
             "Cp": [[0.16, 0.1], [0.42, 0.2], [0.0, 0.0]], "CQ": [[0.08, 0.05], [0.06, 0.03], [0.0, 0.0]],
             "CT": [[0.5, 0.3], [0.8, 0.4], [0.9, 0.2]]}


def _package_e(tmp_path, e_code):
    pkg = _package(tmp_path, TOY_C)
    (pkg / "torque_law.py").write_text(e_code)
    (pkg / "data" / "tables" / "NREL5MW.json").write_text(json.dumps(TOY_TABLE))
    (pkg / "data" / "turbines").mkdir(parents=True)
    (pkg / "data" / "turbines" / "NREL5MW.json").write_text(json.dumps(TOY_SHEET))
    return pkg


def test_torque_loop_balances_torques_and_parks(tmp_path):
    """In steady wind the rotor settles where Q_aero + Q_gen = 0 (J dOmega/dt = 0) and the power is
    -Q_gen Omega eta; below cut-in the stand-in supervisor parks it; the level-02 path is kept
    with level=2; a torque_step that raises falls back to level 02 with a note."""
    pkg = _package_e(tmp_path, TOY_E)
    d, sc, _, _ = live.build("NREL5MW")
    caps = dict(_caps_with_steady())
    caps["on"] = caps["on"] + ["torque_control"]
    src, xy, notes, label = live.make_source(d, sc, caps, str(pkg), U=8.0)
    assert isinstance(src, sources.TorqueLoop), notes
    assert src.channels["region"]["levels"] == sources.REGION_LEVELS
    assert {s["key"] for s in xy} >= {"torque", "power", "rpm"}
    json.dumps(xy)
    src.set("turb", 0.0)                               # steady wind: a clean equilibrium
    for _ in range(int(200.0 / src.dt_s)):
        v = src.step()["values"]
    R, Om = sc["R_m"], v["rpm"] * np.pi / 30.0
    Qa = src.q_aero(8.0, Om, v["pitch"])
    Qg = -TOY_SHEET["torque_law"]["k_Nms2"] * Om ** 2
    assert abs(Qa + Qg) < 1e-3 * abs(Qg)               # torques balance at the settled speed
    assert v["power_MW"] == pytest.approx(-Qg * Om * 0.95 / 1e6, rel=1e-6)
    assert v["lambda"] == pytest.approx(Om * R / 8.0)
    src.set("U_mean", 1.0)                             # below cut-in: parked
    v = src.step()["values"]
    assert v["rpm"] == 0.0 and v["power_MW"] == 0.0
    src2, _, _, label2 = live.make_source(d, sc, caps, str(pkg), U=8.0, level=2)
    assert isinstance(src2, sources.SteadyOperation) and "02" in label2
    (tmp_path / "b").mkdir()
    bad = _package_e(tmp_path / "b", "def torque_step(state, O, p, dt, params):\n    raise ValueError('not yet')\n")
    src3, _, notes3, _ = live.make_source(d, sc, caps, str(bad), U=8.0)
    assert isinstance(src3, sources.SteadyOperation) and any("not yet" in n for n in notes3)


def test_turbulence_bank_is_normalized_and_loops():
    """The visible capstone winds, normalized by the IEC sigma_1, loop without a jump."""
    from windviz.live import homework
    bank, why = homework.turbulence_bank("NREL5MW")
    assert bank is not None, why
    assert homework.sigma_iec(10.0) == pytest.approx(0.14 * (7.5 + 5.6))
    for f in bank["f"]:
        steps = np.abs(np.diff(f))
        assert abs(f.mean()) < 0.3 and 0.2 < f.std() < 1.2       # rotor-averaged: below sigma_1
        assert abs(f[-1] - f[0]) < 5 * steps.mean()               # the seam is like any other step


# ---------------------------------------------------------------------------
# 6. Level 04: a module-H controller in the course plant (decision 9g)
# ---------------------------------------------------------------------------
# A TOY controller (not the course's): brake on and feathered below 3 m/s; otherwise brake off,
# fine pitch and Q_gen = -k Omega^2.  It reports the supervisor mode as a string.
TOY_H = '''
def controller_params(sheet, table):
    return {"k": sheet["torque_law"]["k_Nms2"], "feather": sheet["operation"]["feather_deg"]}
def controller_step(state, meas, params):
    if meas["U_m_s"] < 3.0:
        return {"Q_gen_Nm": 0.0, "pitch_dem_deg": params["feather"], "brake_on": True, "mode": "parked"}, state
    return {"Q_gen_Nm": -params["k"] * meas["Omega_rad_s"] ** 2, "pitch_dem_deg": 0.0, "brake_on": False,
            "mode": "running"}, state
'''
TOY_SHEET_H = dict(TOY_SHEET,
                   drivetrain={"J_kg_m2": 4.0e7, "brake_torque_Nm": 3.0e6, "brake_deploy_s": 0.6},
                   operation=dict(TOY_SHEET["operation"], pitch_max_deg=90.0, rotor_speed_ref_rad_s=1.25),
                   supervisor={"U_cut_out_m_s": 25.0})


def _package_h(tmp_path, h_code):
    pkg = _package_e(tmp_path, TOY_E)
    (pkg / "controller.py").write_text(h_code)
    (pkg / "data" / "turbines" / "NREL5MW.json").write_text(json.dumps(TOY_SHEET_H))
    return pkg


def test_supervised_turbine_starts_runs_and_brakes(tmp_path):
    """From parked and feathered with the brake on: the pitch comes in at the actuator's rate limit,
    the rotor spins up to where Q_aero + Q_gen = 0 and the mode reads 'running'; in calm wind the
    controller brakes and the brake (Coulomb) holds the rotor at zero speed.  A controller that
    raises at rest falls back to an earlier level with a note."""
    pkg = _package_h(tmp_path, TOY_H)
    d, sc, _, _ = live.build("NREL5MW")
    caps = dict(_caps_with_steady())
    caps["on"] = caps["on"] + ["torque_control", "start_stop"]
    caps["passed"] = ["C", "E", "F", "G", "H"]
    src, xy, notes, label = live.make_source(d, sc, caps, str(pkg), U=8.0)
    assert isinstance(src, sources.SupervisedTurbine), notes
    json.dumps(xy)
    assert src.channels["mode"]["levels"] == [0, 1, 2, 3]         # discrete: fixed scale on the page
    lam = src.channels["lambda"]                                  # design scale: 1.2 x lambda*, dotted line
    assert lam["ref"]["value"] == pytest.approx(7.0, rel=0.3) and lam["max"] == pytest.approx(1.5 * lam["ref"]["value"])
    assert src.channels["tip_speed"]["ref"]["value"] == pytest.approx(1.25 * sc["R_m"])
    assert src.channels["brake_on"]["levels"] == [0, 1]
    src.set("turb", 0.0)
    v = src.step()["values"]
    assert v["pitch"] == pytest.approx(90.0 - 8.0 * src.dt_s)          # rate-limited from feather
    for _ in range(int(400.0 / src.dt_s)):
        v = src.step()["values"]
    assert v["mode"] == 2 and v["brake_on"] == 0 and v["pitch"] == 0.0
    Om = v["rpm"] * np.pi / 30.0
    assert abs(src.q_aero(8.0, Om, 0.0) - 2.0e6 * Om ** 2) < 1e-3 * 2.0e6 * Om ** 2
    src.set("U_mean", 1.0)                             # calm: the mean glides down at 0.2 m/s per s
    for _ in range(int(200.0 / src.dt_s)):
        v = src.step()["values"]
    assert v["mode"] == 0 and v["brake_on"] == 1 and v["rpm"] == 0.0
    (tmp_path / "b").mkdir()
    bad = _package_h(tmp_path / "b", "def controller_params(s, t):\n    return {}\n"
                                    "def controller_step(state, meas, params):\n    raise ValueError('not yet')\n")
    src2, _, notes2, _ = live.make_source(d, sc, caps, str(bad), U=8.0)
    assert not isinstance(src2, sources.SupervisedTurbine) and any("not yet" in n for n in notes2)


# ---------------------------------------------------------------------------
# 7. Level 05: quasi-static blade loads around a running source (decision 9k)
# ---------------------------------------------------------------------------
class _SteadyRotor:
    """A stand-in running source: steady wind 10 m/s, 10 rpm, pitch 0 (plumbing only)."""
    dt_s, inputs, yaw0, R, rho, B = 0.05, [], 225.0, 60.0, 1.225, 3
    channels = {"U": {"label": "wind", "sym": "U", "unit": "m/s", "family": None},
                "rpm": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "family": None,
                        "ref": {"value": 10.0, "label": "", "place": "title"}},
                "lambda": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "family": None,
                           "ref": {"value": 6.0, "label": "", "place": "title"}},
                "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": None,
                              "ref": {"value": 62.8, "label": "", "place": "title"}}}

    def __init__(self):
        self.t = 0.0

    def step(self):
        self.t += self.dt_s
        return {"t_s": self.t, "psi_deg": 0.0, "omega_deg_s": -60.0, "pitch_deg": [0.0] * 3, "yaw_deg": 225.0,
                "values": {"U": 10.0, "rpm": 10.0}}

    def set(self, key, value):
        pass

    def reset(self):
        self.t = 0.0


def test_blade_loads_quasi_static():
    """With a uniform Fn' and toy J functions (a uniform-load cantilever, NOT the course's method):
    the moment, strain, deflection profile, clearance and running DEL are wired as documented."""
    n, L, r_hub = 20, 58.0, 2.0
    r = (r_hub + np.linspace(0.5, L - 0.5, n)).tolist()
    s = np.linspace(0.0, L, 30)
    geo = {"cone_deg": 0.0, "tilt_deg": 0.0, "overhang_m": 5.0, "prebend_m": 0.0, "z_hub_m": 90.0,
           "tower_z": [0.0, 88.0], "tower_D": [6.0, 4.0]}
    struct = {"s_m": s.tolist(), "EI_Nm2": [1e10] * 30, "h_m": [2.0] * 30, "E_Pa": 4e10,
              "Xc_Pa": 6e8, "Xt_Pa": 9e8, "gamma_m": 1.5, "m_SN": 10.0, "m_kg_m": [100.0] * 30,
              "rho_lam_kg_m3": 1900.0, "clearance_inputs": geo, "modes_inputs": {}}

    def flap_moment(r_m, Fn_N_m, r_hub_m):            # toy: M(x) = integral_x^R Fn (r - x) dr, by sums
        rr, F = np.asarray(r_m), np.asarray(Fn_N_m)
        dr = np.gradient(rr)
        M = [float(np.sum(F * dr * np.clip(rr - x, 0, None))) for x in [r_hub_m] + list(rr)]
        return {"M_Nm": M}

    def tip_deflection(s_m, EI_Nm2, M_Nm):            # toy: double integral of M/EI (trapezoids)
        s_, k = np.asarray(s_m), np.asarray(M_Nm) / np.asarray(EI_Nm2)
        th = np.concatenate([[0.0], np.cumsum(0.5 * (k[1:] + k[:-1]) * np.diff(s_))])
        return {"delta_m": [float(np.sum(0.5 * (th[1:] + th[:-1]) * np.diff(s_)))]}

    def fatigue_del(histories, repeats, m, n_eq):     # toy: (sum of ranges^m / n_eq)^(1/m) of successive samples
        h = np.asarray(histories[0])
        return {"DEL": [float((np.sum(np.abs(np.diff(h)) ** m) / n_eq) ** (1 / m))], "cycles": [len(h)]}

    fns = {"flap_moment": flap_moment, "tip_deflection": tip_deflection, "fatigue_del": fatigue_del,
           "clearance0_m": 10.0, "f_flap_Hz": [0.7], "f_edge_Hz": [1.0], "blade_mass_kg": 2e4}
    bem = {"lambda": [1.0, 12.0], "pitch_deg": [0.0, 30.0], "fn_all": np.full((2, 2, n), 30.0),
           "r_all_m": r, "r_hub_m": r_hub}               # Fn' = 30 U^2 N/m everywhere
    src = sources.BladeLoads(_SteadyRotor(), struct, fns, bem)
    st = src.step()
    v = st["values"]
    M0 = flap_moment(r, [3000.0] * n, r_hub)["M_Nm"][0]
    assert v["M_root"] == pytest.approx(M0 / 1e6)
    assert v["eps_cap"] == pytest.approx(1e6 * M0 * 1.0 / 1e10, rel=1e-6)      # largest at the root
    d = st["defl_m"]
    assert len(d) == len(src.DISP) and all(b >= a for a, b in zip(d, d[1:]))  # grows toward the tip
    assert v["tip_defl"] == pytest.approx(d[-1]) and v["clearance"] == pytest.approx(10.0 - d[-1])
    assert src.channels["eps_cap"]["ref"]["value"] == pytest.approx(1e6 * 6e8 / (1.5 * 4e10))
    # the bending inset's profiles (beam statics, sources.BladeLoads header)
    p = st["bend"]
    V0 = 3000.0 * (r[-1] - r[0]) + 0.5 * 3000.0 * (60.0 - r[-1])     # Fn' falls linearly to zero at R = 60 m
    assert p["V"][0] == pytest.approx(V0 / 1e3, abs=0.01) and len(p["V"]) == n
    assert all(b <= a for a, b in zip(p["V"], p["V"][1:]))            # shear falls toward the tip
    Om = 10.0 * np.pi / 30.0                                          # centrifugal (linear in s: exact) + gravity
    N0 = 100.0 * (Om ** 2 * (r_hub * L + L ** 2 / 2) + 9.81 * L)
    assert p["N_root_kN"] == pytest.approx(N0 / 1e3, abs=0.1)
    up, dn = np.array(p["sig_up"]), np.array(p["sig_dn"])
    assert 0.5 * (up[0] + dn[0]) == pytest.approx(N0 * 1900.0 / 100.0 / 1e6, abs=0.01)   # axial: N rho / m
    assert 0.5 * (up[0] - dn[0]) == pytest.approx(4e10 * M0 * 1.0 / 1e10 / 1e6, rel=1e-3)  # bending: E M h / (2 EI)
    bs = src.bend_setup()
    assert bs["allow_t_MPa"] == pytest.approx(600.0) and bs["V_kN"] > 0 and len(bs["s_sec_m"]) == n
    for _ in range(int(12.0 / src.dt_s)):
        v = src.step()["values"]
    assert v["DEL_root"] == 0.0                         # a steady moment has no cycles


class _ThrustRotor(_SteadyRotor):
    """_SteadyRotor with thrust and aerodynamic torque (level 06's inputs)."""
    channels = dict(_SteadyRotor.channels,
                    thrust_kN={"label": "rotor thrust", "sym": "T", "unit": "kN", "family": None},
                    Q_aero={"label": "aerodynamic torque", "sym": "Q_aero", "unit": "MN m", "family": None})

    def step(self):
        st = super().step()
        st["values"].update({"thrust_kN": 500.0, "Q_aero": 3.0})
        return st


def test_support_loads_quasi_static():
    """With toy K, L, M results (NOT the course's methods): the tower statics below the top, the
    buckling utilization, the deflection by superposition and the gearbox torques are wired as
    documented in sources.SupportLoads."""
    z = np.linspace(0.0, 80.0, 9)
    struct = {"top": {"U_m_s": [4.0, 10.0, 25.0], "T_N": [2e5, 5e5, 2e5], "Q_Nm": [5e5, 3e6, 3e6],
                      "h_s_m": 2.0, "m_rotor_kg": 1e5, "x_rot_m": -5.0, "m_nac_kg": 2e5, "x_nac_m": 2.0,
                      "U_rated_m_s": 10.0, "scale": 1.5},
              "hub": {"W_N": 1e6, "L1_m": 1.0, "M_tilt_Nm": [0.0, 0.0, 0.0], "M_yaw_Nm": [0.0, 0.0, 0.0],
                      "M_tilt_design_Nm": 0.0, "M_yaw_design_Nm": 0.0, "gamma_f": 1.35},
              "shaft": {"d_m": 0.6, "k": 0.0}, "check": {"S_y_Pa": 4.4e8, "gamma_m": 1.1},
              "shell": {"D_m": [5.0] * 9, "t_m": [0.03] * 9}, "freq": {"z_m": z.tolist(), "m_kg_m": [4000.0] * 9}}

    def hub_moment(W_N, L1_m, M_tilt_Nm, M_yaw_Nm, **kw):     # toy: weight only
        return {"M_bend_Nm": [W_N * L1_m + M_tilt_Nm[0]]}

    def shaft_stresses(d_m, k, M_Nm, Q_Nm, F_N):            # toy: torsion of a solid shaft
        return {"von_mises_Pa": [3 ** 0.5 * 16 * Q_Nm / (np.pi * d_m ** 3)]}

    def tower_top_moments(U_m_s, T_N, Q_Nm, M_tilt_Nm, M_yaw_Nm, h_s_m, **kw):   # toy: thrust x shaft height
        return {"M_fa_Nm": [T_N[0] * h_s_m], "M_ss_Nm": [Q_Nm[0]]}

    fns = {"hub_moment": hub_moment, "shaft_stresses": shaft_stresses, "tower_top_moments": tower_top_moments,
           "G": 100.0, "stages": 2, "sig_Rd_Pa": [2e8] * 9, "chi": [0.6] * 9, "f1_rayleigh_Hz": 0.3,
           "window_Hz": [0.2, 0.35], "f_tower_Hz": [0.3, 2.0],
           "w_force_m_per_N": (np.linspace(0, 1, 9) ** 2 * 1e-6).tolist(), "w_moment_m_per_Nm": [0.0] * 9}
    src = sources.SupportLoads(_ThrustRotor(), struct, fns)
    st = src.step()
    v, tw = st["values"], st["tower"]
    T, Mfa = 5e5, 5e5 * 2.0
    assert v["M_fa_top"] == pytest.approx(Mfa / 1e6)
    assert v["M_base"] == pytest.approx((Mfa + T * 80.0) / 1e6)              # M(z) = M_fa + T (z_top - z)
    N0 = 9.81 * (3e5 + 4000.0 * 80.0)                                        # RNA plus the whole tower
    sig0 = N0 / (np.pi * 5.0 * 0.03) + (Mfa + T * 80.0) / (np.pi * 25.0 * 0.03 / 4)
    assert v["sig_base"] == pytest.approx(sig0 / 1e6, rel=1e-6)
    assert tw["util"][0] == pytest.approx(sig0 / 2e8, abs=1e-4) and v["util"] == pytest.approx(max(tw["util"]), abs=1e-4)
    assert v["tower_defl"] == pytest.approx(T * 1e-6, rel=1e-6)              # T w_F at the top
    assert v["Q_st1"] == pytest.approx(3e3 / 10.0) and v["Q_st2"] == pytest.approx(3e3 / 100.0)   # g = 100^(1/2)
    assert v["shaft_vm"] == pytest.approx(3 ** 0.5 * 16 * 3e6 / (np.pi * 0.216) / 1e6)
    ts = src.tower_setup()
    assert ts["exaggerate"] == 20.0 and len(ts["z_m"]) == 9 and ts["M_MNm"] > 0


# ---------------------------------------------------------------------------
# Level 07: the Campbell diagram from toy O and P functions (NOT the course's methods)
# ---------------------------------------------------------------------------
TOY_O = '''
def support_modes(**kw):
    base = 0.30 if kw.get("K6_base") is not None else 0.40       # toy: softer on the foundation
    return {"f_Hz": [base, base + 0.01], "kind": ["fore-aft", "side-side"],
            "f_fore_aft_Hz": base, "f_side_side_Hz": base + 0.01, "mass_kg": 1.0}

def soft_stiff_window(f1_Hz, n_min_rpm, n_max_rpm, n_blades, margin):
    return {"f_1P_Hz": [n_min_rpm / 60, n_max_rpm / 60], "f_NP_Hz": [n_blades * n_min_rpm / 60, n_blades * n_max_rpm / 60],
            "regime": "toy", "clearance": f1_Hz, "ok": True}
'''
TOY_P = '''
def blade_campbell(r_m, m_kg_m, EI_flap_Nm2, EI_edge_Nm2, r_hub_m, rpm, n_modes):
    # toy: f^2 = f0^2 + (n/60)^2 for flap, edge constant
    return {"f_flap_Hz": [[(0.7 ** 2 + (n / 60) ** 2) ** 0.5, 2.0] for n in rpm],
            "f_edge_Hz": [[1.0, 3.0] for n in rpm]}

CALLS = []
def coleman(m_q_kg, s_q_kgm, I_b_kgm2, k_q_N_m, J_tilt_kgm2, J_yaw_kgm2, k_tilt_Nm_rad, k_yaw_Nm_rad, Omega_rad_s, psi1_rad):
    CALLS.append((k_q_N_m, Omega_rad_s))
    import math
    f = (k_q_N_m / m_q_kg) ** 0.5 / (2 * math.pi)
    w = Omega_rad_s / (2 * math.pi)
    return {"M_B": [], "C_B": [], "K_B": [], "f_Hz": [f - w, f, f + w, 5.0, 6.0]}

def nP_crossings(rpm, f_Hz, harmonics, rpm_min, rpm_max):
    assert len(f_Hz) == len(rpm)
    return {"rpm": [10.0], "curve": [len(f_Hz[0]) - 1], "harmonic": [6]}
'''


def test_campbell_from_toy_o_and_p(tmp_path):
    """homework.campbell runs your O and P functions as documented: the tower lines from the
    foundation case, the window with your fore-aft frequency, the blade lines over the speed sweep,
    coleman with k_q scaled by (f1(n)/f1(n_case))^2 so it equals the case's at its speed, and
    nP_crossings on the rpm x curves table."""
    from windviz.live import homework
    pkg = tmp_path / "windpower"
    pkg.mkdir()
    (pkg / "__init__.py").write_text("")
    (pkg / "support_structure.py").write_text(TOY_O)
    (pkg / "rotating_blade.py").write_text(TOY_P)
    c, why = homework.campbell(pkg, "NREL5MW")
    assert why is None, why
    labels = [k["label"] for k in c["curves"]]
    assert labels == ["tower fore-aft", "tower side-side", "1st flap", "1st edge", "2nd flap"]
    assert c["tower_base"] == "on its foundation" and c["curves"][0]["f"][0] == pytest.approx(0.30)
    assert c["window"]["clearance"] == pytest.approx(0.30)                     # f1 passed = your fore-aft
    rpm = np.array(c["rpm"])
    assert rpm[-1] == pytest.approx(1.15 * c["range_rpm"][1])
    flap = np.array(c["curves"][2]["f"])
    assert flap == pytest.approx(np.sqrt(0.49 + (rpm / 60) ** 2))
    # k_q follows your flap frequency squared, so the toy's sqrt(k_q/m_q) keeps a fixed ratio to it,
    # and the toy's whirl splits by +/- n/60
    w = np.array(c["whirl"])
    ratio = w[:, 1] / flap
    assert ratio == pytest.approx(ratio[0], rel=1e-9) and (w[:, 2] - w[:, 0]) == pytest.approx(2 * rpm / 60, rel=1e-6)
    assert c["crossings"] == [{"rpm": 10.0, "curve": 4, "harmonic": 6}]
    # a package with only O: the tower lines, and a note for the blades
    (pkg / "rotating_blade.py").unlink()
    c, why = homework.campbell(pkg, "NREL5MW")
    assert [k["kind"] for k in c["curves"]] == ["tower", "tower2"] and any("blade_campbell" in n for n in c["notes"])


# ---- level 07b: the vibrating turbine's wiring ----
# A toy module Q, NOT the course's methods: the "integrator" returns the quasi-static deflection
# F/k (no dynamics at all), so the test checks only how the layer builds forces, calls your
# functions and reports their results.
class _ToyQ:
    @staticmethod
    def newmark_modal(t_s, F_N, m_kg, f_Hz, zeta, x0, v0):
        k = np.asarray(m_kg) * (2 * np.pi * np.asarray(f_Hz)) ** 2
        return {"x_m": (np.asarray(F_N, float) / k).tolist()}

    @staticmethod
    def aero_damping(**kw):
        return {"zeta_aero": 0.05}

    @staticmethod
    def pitch_imbalance(**kw):
        return {"dT_blade_N": 1000.0 * kw["dtheta_deg"], "M_1P_Nm": 0.0}

    @staticmethod
    def imbalance_response(**kw):
        return {"F_N": [0.0], "DAF": [1.0], "x_m": [0.01]}

    @staticmethod
    def dynamic_amplification(M_qs_Nm, M_dyn_Nm, m, n_eq):
        return {"DEL_qs_Nm": 1.0, "DEL_dyn_Nm": 1.0, "ratio": 1.0}


def _toy_dynamics_chain():
    """A fake level-06 source (a turbine, then level-05 and level-06 shells) with fixed loads."""
    from windviz.live import dynamics

    class Base:
        B, R, rho, dt_s, yaw0 = 3, 60.0, 1.225, 0.05, 225.0
        ct = {"lambda": [2.0, 8.0, 14.0], "pitch_deg": [0.0, 10.0, 20.0],
              "CT": [[0.4, 0.3, 0.2], [0.8, 0.5, 0.3], [1.0, 0.6, 0.35]]}
        inputs = [{"key": "U_mean", "label": "", "unit": "", "min": 0, "max": 30, "step": 0.1, "value": 10.0}]
        channels = {"U": {"label": "", "sym": "U", "unit": "m/s", "family": None}}
        tab = None

    base = Base()
    bl = object.__new__(sources.BladeLoads)
    object.__setattr__(bl, "inner", base)
    r_all = np.linspace(5.0, 58.0, 12).tolist()
    for k, val in {"r_all": r_all, "r_hub": 2.0, "L": 58.0, "fns": {"clearance0_m": 10.0},
                   "channels": {"lambda": {"ref": {"value": 8.0}}, "tip_speed": {"ref": {"value": 80.0}}},
                   "loads": {"Fn": [2000.0] * 12},
                   "_loads": lambda U, Om, beta, deflect=True: {"M_root": 4.0e6, "defl": [0.5 * f * f for f in sources.BladeLoads.DISP]},
                   "_fn": lambda lam, beta: np.full(12, 20.0)}.items():
        object.__setattr__(bl, k, val)
    sl = object.__new__(sources.SupportLoads)
    object.__setattr__(sl, "inner", bl)
    object.__setattr__(sl, "z", np.linspace(0.0, 80.0, 9))
    state = {"psi": 90.0}

    def step():
        state["psi"] = (state["psi"] - 360.0 * 12.0 / 60.0 * 0.05) % 360.0      # 12 rpm
        return {"t_s": 0.0, "psi_deg": state["psi"], "omega_deg_s": -72.0, "pitch_deg": [2.0] * 3,
                "defl_m": [0.5 * f * f for f in sources.BladeLoads.DISP], "tower": {"w": [0.0] * 9},
                "values": {"U": 10.0, "rpm": 12.0, "pitch": 2.0, "thrust_kN": 600.0, "Q_aero": 3.0,
                           "M_base": 50.0, "tower_defl": 0.4, "M_root": 4.0, "tip_defl": 0.5, "clearance": 9.5}}
    for obj in (sl,):
        object.__setattr__(obj, "step", step)
        object.__setattr__(obj, "reset", lambda: None)
        object.__setattr__(obj, "channels", {"tower_defl": {"label": "", "max": 1.0}, "M_base": {"label": "", "max": 80.0},
                                             "tip_defl": {"label": "", "max": 2.0}, "M_root": {"label": "", "max": 8.0},
                                             "clearance": {"label": ""}})
        object.__setattr__(obj, "inputs", base.inputs)
        object.__setattr__(obj, "dt_s", 0.05)
        object.__setattr__(obj, "yaw0", 225.0)
    dyn = {"Q": _ToyQ, "rpm": [0.0, 20.0], "f_fa_Hz": 0.3, "f_ss_Hz": 0.3, "f_flap_Hz": [0.9, 0.95],
           "m_fa_kg": 4.0e5, "m_ss_kg": 4.0e5, "zeta_tower": 0.01, "m_q_kg": 1000.0,
           "S_blade_kgm": 3.0e5, "S_ice_kgm": 6.0e4, "mu_ice_kg_m": 30.0, "residual_pct": 0.5}
    return dynamics.TurbineDynamics(sl, dyn, H_m=80.0)


def test_turbine_dynamics_wiring_with_a_quasi_static_toy():
    src = _toy_dynamics_chain()
    keys = [i["key"] for i in src.inputs]
    assert keys[-3:] == ["imb", "dpitch", "pulse"] and "max" in src.channels["x_fa"]
    k_fa = 4.0e5 * (2 * np.pi * 0.3) ** 2
    k_b = 1000.0 * (2 * np.pi * float(np.interp(12.0, [0.0, 20.0], [0.9, 0.95]))) ** 2
    # no extras: the toy integrator is quasi-static, so flexible == rigid everywhere
    for _ in range(40):
        st = src.step()
    v = st["values"]
    assert v["x_fa"] == pytest.approx(v["tower_defl"]) and v["x_fa"] == pytest.approx(0.4)
    assert v["M_base_dyn"] == pytest.approx(v["M_base"]) and v["M_base"] == pytest.approx(50.0)
    assert v["tip_dyn"] == pytest.approx(0.5) and v["zeta_fa"] == pytest.approx(6.0)
    assert len(st["defl_b"]) == 3 and st["defl_b"][0][-1] == pytest.approx(0.5)
    # torque only (m_ss = m_fa here); no module-R tower block in the toy: phi_roll = -1.5 / H
    assert v["x_ss_qs"] == pytest.approx(-1.5 / 80.0 * 3.0e6 / k_fa, rel=1e-9)
    # pitch error on blade 1: its thrust + 1000 N/deg (toy), its tip scaled by dT/(T/B); drawn pitched
    src.set("dpitch", 1.0)
    for _ in range(10):
        st = src.step()
    v = st["values"]
    assert st["pitch_deg"][0] == pytest.approx(3.0) and st["pitch_deg"][1] == pytest.approx(2.0)
    assert v["tip_dyn"] == pytest.approx(0.5 * (1 + 1000.0 / 2.0e5))
    assert v["M_root_dyn"] == pytest.approx(4.0 + 4.0e6 / 0.5 * 0.5 * (1000.0 / 2.0e5) / 1e6)
    assert v["M_base"] != pytest.approx(50.0)           # the 1P tilt and the extra thrust reach the base
    src.set("dpitch", 0.0)
    # imbalance: the rotating force dS Omega^2 sin(theta_1) in the side-side force; the prediction drawn
    # on top of the torque's static deflection
    src.set("imb", 10.0)
    xs = []
    for _ in range(120):                                  # 6 s: more than a turn at 12 rpm
        st = src.step()
        xs.append(st["values"]["x_ss_qs"])
    amp = 0.5 * (max(xs) - min(xs))
    assert amp == pytest.approx(0.1 * 3.0e5 * (12 * np.pi / 30) ** 2 / k_fa, rel=0.02)
    assert st["values"]["x_ss_1P"] == pytest.approx(-1.5 / 80.0 * 3.0e6 / k_fa + 0.01)
    src.set("imb", 0.0)
    # passing load: each blade loses 20 % of T/B near the bottom; the rotor thrust dips B times a turn
    src.set("pulse", 20.0)
    F = []
    for _ in range(120):
        src.step()
        F.append(src.F[0])
    # net dip: -0.2 T/B, partly offset by the tilt moment of the bottom blade's lost thrust
    # (+0.2 (T/B) r_T (3 / (2 H)), r_T the center of thrust of the uniform toy load)
    r_T = float(np.mean(np.linspace(5.0, 58.0, 12)))
    assert min(F) == pytest.approx(6.0e5 - 0.2 * 2.0e5 * (1 - r_T * 1.5 / 80.0), rel=1e-3)
    assert max(F) < 6.0e5 + 1.0
    tips = [src.step()["values"]["tip_dyn"] for _ in range(120)]
    assert min(tips) == pytest.approx(0.5 * 0.8, rel=0.02)                   # blade 1 at the bottom
    assert k_b > 0


class _ToyR:
    """Toy family-R functions (not the course's: the dampers here use the acceleration itself)."""
    calls = {"notch": 0}

    @staticmethod
    def tower_rhs(x_fa_m, v_fa_m_s, x_ss_m, v_ss_m_s, T_N, Q_gen_Nm, tower):
        out = {}
        for key, x, v, F in (("fore_aft", x_fa_m, v_fa_m_s, [tower["fore_aft"]["phi_hub"] * T for T in T_N]),
                             ("side_side", x_ss_m, v_ss_m_s, [tower["side_side"]["phi_roll_rad_m"] * -q for q in Q_gen_Nm])):
            b = tower[key]
            w = 2 * np.pi * b["f_Hz"]
            a = [(f - 2 * b["zeta"] * b["m_kg"] * w * vv - b["m_kg"] * w * w * xx) / b["m_kg"] for f, vv, xx in zip(F, v, x)]
            out["dv_fa" if key == "fore_aft" else "dv_ss"] = a
        return {"dx_fa": v_fa_m_s, "dv_fa": out["dv_fa"], "dx_ss": v_ss_m_s, "dv_ss": out["dv_ss"]}

    @staticmethod
    def damper_gains(tower, dT_dbeta_N_rad, zeta_add_fa, zeta_add_ss):
        return {"G_fa_deg_per_m_s": [40.0 * zeta_add_fa] * len(dT_dbeta_N_rad), "G_ss_Nm_per_m_s": -2.0e7 * zeta_add_ss}

    @staticmethod
    def notch_step(state, x, dt_s, omega_n_rad_s):
        _ToyR.calls["notch"] += 1
        return {"y": x}, {"n": 1}

    @staticmethod
    def fa_damper_step(state, a_fa_m_s2, pitch_deg, dt_s, params):
        G = float(np.interp(pitch_deg, params["pitch_deg"], params["gain_deg_per_m_s"]))
        return {"v_est_m_s": a_fa_m_s2, "dbeta_deg": G * a_fa_m_s2 if pitch_deg > params["on_deg"] else 0.0}, {}

    @staticmethod
    def ss_damper_step(state, a_ss_m_s2, generating, dt_s, params):
        dq = min(max(params["gain_Nm_per_m_s"] * a_ss_m_s2, -params["limit_Nm"]), params["limit_Nm"])
        return {"v_est_m_s": a_ss_m_s2, "dQ_Nm": dq if generating else 0.0}, {}


def test_tower_damping_wiring_with_toy_functions():
    from windviz.live import damping
    tower = {"fore_aft": {"f_Hz": 0.3, "m_kg": 4.0e5, "zeta": 0.01, "phi_hub": 1.05},
             "side_side": {"f_Hz": 0.3, "m_kg": 4.0e5, "zeta": 0.01, "phi_roll_rad_m": -0.02}}
    dd = {"R": _ToyR, "tower": tower, "U_line": [12.0, 18.0, 24.0], "pitch_line": [1.0, 10.0, 20.0],
          "slopes": [-3.0e6, -4.0e6, -5.0e6], "on_deg": 0.5, "corner_fa": 0.1, "limit_Nm": 4.0e5,
          "corner_ss": 0.1, "omega_notch": 1.9}
    src = damping.TowerDamping(_toy_dynamics_chain(), dd, _toy_dynamics_chain())
    assert [i["key"] for i in src.inputs][-3:] == ["zfa", "zss", "notch"]
    assert src.fa_params["gain_deg_per_m_s"] == pytest.approx([2.0] * 3)          # 40 x 0.05 (toy)
    assert src.ss_params["gain_Nm_per_m_s"] == pytest.approx(-1.0e6)
    # hooks: the damped turbine gets the dampers, the twin only the coupling to its tower top
    assert src.base.hook is src and isinstance(src.twin_base.hook, damping._Coupling)
    assert src.td.coupled and src.twin_td.coupled
    for _ in range(20):
        st = src.step()
    v, td = st["values"], src.td
    # your tower_rhs's acceleration = the modal equation's, from the level-07b state
    w = 2 * np.pi * td.f[:2]
    a_ref = (td.F[:2] - 2 * td.zeta[:2] * td.m[:2] * w * td.v[:2] - td.m[:2] * w * w * td.x[:2]) / td.m[:2]
    assert src._accelerations() == pytest.approx(tuple(a_ref), rel=1e-9, abs=1e-12)
    # fore-aft: pitch 2 deg > on-pitch, so dbeta = G a (toy); side-side: not generating (no power) -> 0
    assert v["dbeta"] == pytest.approx(2.0 * v["v_fa_est"]) and v["dQ"] == 0.0
    assert src.dbeta_deg == pytest.approx(v["dbeta"])
    # the rotor's wind relative to the tower top
    assert src.rotor_wind(10.0) == pytest.approx(10.0 - td.phi_hub * float(td.v[0]))
    # coupled: zeta holds the structural part only; the expected value adds your aero_damping and the target
    assert td.zeta[0] == pytest.approx(0.01)
    assert v["zeta_fa_exp"] == pytest.approx(100 * (0.01 + 0.05 + 0.05))
    # the twin runs beside it (same toy loads: same motion), and the comparison channels exist
    assert v["x_fa_twin"] == pytest.approx(v["x_fa"]) and v["power_twin"] == 0.0
    assert src.groups["fore-aft"]["gray"] == ["x_fa_twin"]
    # controls: a target of 0 switches a damper off (your damper_gains rerun); the notch passes through your
    # notch_step when on; sliders of the step below reach both turbines
    src.set("zfa", 0.0)
    assert src.fa_params["gain_deg_per_m_s"] == pytest.approx([0.0] * 3)
    n0 = _ToyR.calls["notch"]
    assert src.measure_speed(1.2) == pytest.approx(1.2) and _ToyR.calls["notch"] == n0 + 1
    src.set("notch", 0.0)
    assert src.measure_speed(1.2) == 1.2 and _ToyR.calls["notch"] == n0 + 1
    src.set("imb", 5.0)
    assert src.td.imb == 5.0 and src.twin_td.imb == 5.0


def test_wave_forcing_follows_linear_wave_theory():
    """waves.py: dispersion w^2 = g k tanh(k h); Hs = 4 sqrt(m0) of the sampled spectrum; for a rigid
    shape phi = 1 the depth integral of cosh(k(z+h))/sinh(kh) is 1/k (Airy), so the force amplitudes
    are rho Cm pi D^2/4 a w^2 / k; a calm sea gives no force; the same seed gives the same sea."""
    from windviz.live import waves
    W = waves.WaveForcing([-20.0, 0.0, 100.0], [1.0, 1.0, 1.0], 20.0, 6.0, Hs_m=3.0, Tp_s=8.0, seed=4)
    assert W.w ** 2 == pytest.approx(waves.G_ACC * W.k * np.tanh(W.k * 20.0), rel=1e-10)
    assert waves.wave_numbers(np.array([2.0]), 1.0e3)[0] == pytest.approx(4.0 / waves.G_ACC, rel=1e-9)  # deep water
    assert 4.0 * np.sqrt(0.5 * np.sum(W.a ** 2)) == pytest.approx(3.0, rel=0.03)
    assert W.I_phi == pytest.approx(1.0 / W.k, rel=2e-3)
    assert W.G == pytest.approx(1025.0 * 2.0 * np.pi * 36.0 / 4.0 * W.a * W.w ** 2 / W.k, rel=2e-3)
    t = np.arange(0.0, 1200.0, 0.1)
    F = np.array([W.force(x) for x in t])
    assert np.std(F) == pytest.approx(W.force_std(), rel=0.1)
    W2 = waves.WaveForcing([-20.0, 0.0, 100.0], [1.0, 1.0, 1.0], 20.0, 6.0, Hs_m=3.0, Tp_s=8.0, seed=4)
    assert W2.force(12.3) == W.force(12.3) and W2.eta(12.3) == W.eta(12.3)
    W.set_sea(0.0, 8.0)
    assert W.force(5.0) == 0.0 and W.eta(5.0) == 0.0


def test_tower_damping_sea_reaches_both_turbines():
    from windviz.live import damping
    tower = {"fore_aft": {"f_Hz": 0.3, "m_kg": 4.0e5, "zeta": 0.01, "phi_hub": 1.05},
             "side_side": {"f_Hz": 0.3, "m_kg": 4.0e5, "zeta": 0.01, "phi_roll_rad_m": -0.02}}
    dd = {"R": _ToyR, "tower": tower, "U_line": [12.0, 18.0, 24.0], "pitch_line": [1.0, 10.0, 20.0],
          "slopes": [-3.0e6, -4.0e6, -5.0e6], "on_deg": 0.5, "corner_fa": 0.1, "limit_Nm": 4.0e5,
          "corner_ss": 0.1, "omega_notch": 1.9}
    wave = {"z_m": [-30.0, 0.0, 90.0], "phi": [0.0, 0.03, 1.0], "depth_m": 30.0, "D_m": 8.0}
    sea = damping.TowerDamping(_toy_dynamics_chain(), dd, _toy_dynamics_chain(), wave=wave)
    land = damping.TowerDamping(_toy_dynamics_chain(), dd, _toy_dynamics_chain())
    assert [i["key"] for i in sea.inputs][-2:] == ["Hs", "Tp"]
    assert sea.td.wave is sea.sea and sea.twin_td.wave is sea.sea        # one sea for both turbines
    assert sea.channels["F_wave"]["max"] > 0 and "eta" in sea.channels
    assert land.sea is None and land.td.wave is None and "Hs" not in [i["key"] for i in land.inputs]
    sea.set("Hs", 2.0)
    sea.set("Tp", 6.0)
    assert (sea.sea.Hs, sea.sea.Tp) == (2.0, 6.0)
    for k in range(6):
        tk = 0.37 * (k + 1)                                # the toy plant keeps no clock: set one
        for s in (sea, land):
            s.base.t = s.twin_base.t = tk
        v = sea.step()["values"]
        land.step()
        F_exp = sea.sea.force(tk)
        assert v["F_wave"] == pytest.approx(F_exp / 1e3)
        # the wave force is added to the side-side force of the damped turbine and of its twin
        for a, b in ((sea.td, land.td), (sea.twin_td, land.twin_td)):
            assert float(a.F[1]) - float(b.F[1]) == pytest.approx(F_exp, rel=1e-9, abs=1e-6)
    assert abs(F_exp) > 0.0


def test_twin_of_rebuilds_an_independent_chain():
    from windviz.live import damping

    class Base:
        def __init__(self, a, b=0):
            self.a, self.b, self.n = a, b, 0

    class Layer:
        def __init__(self, inner, c):
            self.inner, self.c = inner, c

    base = Base(1, b=2)
    base._ctor = (Base, (1,), {"b": 2})
    base.n = 7                                            # state the copy must not share
    top = Layer(base, "x")
    top._ctor = (Layer, ("x",), {})
    twin = damping.twin_of(top)
    assert isinstance(twin, Layer) and twin.c == "x" and twin is not top
    assert isinstance(twin.inner, Base) and twin.inner is not base
    assert (twin.inner.a, twin.inner.b, twin.inner.n) == (1, 2, 0)


def test_turbine_sheet_changes_replace_given_values(tmp_path):
    """Level 08's resonance scenes change GIVEN data on a copy of the turbine sheet
    (the file is untouched); a section or key the sheet does not have raises, so a typo cannot
    silently change nothing."""
    from windviz.live import homework
    (tmp_path / "data" / "turbines").mkdir(parents=True)
    f = tmp_path / "data" / "turbines" / "TOY.json"
    f.write_text(json.dumps({"pitch_control": {"wn_rad_s": 0.2, "zeta": 1.0}}))
    sheet, why = homework.turbine_sheet(tmp_path, "TOY", {"pitch_control.wn_rad_s": 0.75})
    assert why is None and sheet["pitch_control"] == {"wn_rad_s": 0.75, "zeta": 1.0}
    assert json.loads(f.read_text())["pitch_control"]["wn_rad_s"] == 0.2
    assert homework.turbine_sheet(tmp_path, "TOY")[0]["pitch_control"]["wn_rad_s"] == 0.2
    with pytest.raises(KeyError):
        homework.turbine_sheet(tmp_path, "TOY", {"pitch_control.wn": 0.75})


def test_tower_damping_pitch_loop_slider_reaches_both_turbines():
    """The w_n slider remakes the controller (your controller_params on the changed sheet) and gives
    the SAME (step, params) to the damped turbine and its twin; each keeps its own controller state.
    Without a remake function there is no slider."""
    from windviz.live import damping
    tower = {"fore_aft": {"f_Hz": 0.3, "m_kg": 4.0e5, "zeta": 0.01, "phi_hub": 1.05},
             "side_side": {"f_Hz": 0.3, "m_kg": 4.0e5, "zeta": 0.01, "phi_roll_rad_m": -0.02}}
    dd = {"R": _ToyR, "tower": tower, "U_line": [12.0, 18.0, 24.0], "pitch_line": [1.0, 10.0, 20.0],
          "slopes": [-3.0e6, -4.0e6, -5.0e6], "on_deg": 0.5, "corner_fa": 0.1, "limit_Nm": 4.0e5,
          "corner_ss": 0.1, "omega_notch": 1.9}
    made = []

    def remake(wn):
        made.append(wn)
        return (lambda st, meas, p: ({"Q_gen_Nm": 0.0, "pitch_dem_deg": 0.0}, st), {"wn": wn}), None
    inner, twin = _toy_dynamics_chain(), _toy_dynamics_chain()
    inner.base.pitch_wn, inner.base.remake_controller = 0.2, remake
    inner.base.ctl, twin.base.ctl = {"own": 1}, {"own": 2}
    td = damping.TowerDamping(inner, dd, twin)
    wn_in = next(i for i in td.inputs if i["key"] == "wn")
    assert wn_in["value"] == 0.2 and "%.2f rad/s" % (2 * math.pi * 0.3) in wn_in["label"]
    td.set("wn", 0.75)
    assert made == [0.75] and td.wn == 0.75
    assert td.base.params == {"wn": 0.75} and td.twin_base.params is td.base.params
    assert td.base.fn is td.twin_base.fn
    assert (td.base.ctl, td.twin_base.ctl) == ({"own": 1}, {"own": 2})
    td.set("wn", 9.0)                                      # clipped to the slider's range
    assert made[-1] == 1.5
    plain = damping.TowerDamping(_toy_dynamics_chain(), dd, _toy_dynamics_chain())
    assert plain.wn is None and "wn" not in [i["key"] for i in plain.inputs]


# ---------------------------------------------------------------------------
# 12. Level 09: yaw control (decision 9u) with TOY family-U functions (not the course's)
# ---------------------------------------------------------------------------
TOY_U = '''
import math
def fit_cos_exponent(gamma_deg, ratio, max_deg):
    # least squares of log(ratio) = p log(cos gamma) through the origin
    x = [math.log(math.cos(math.radians(g))) for g, r in zip(gamma_deg, ratio) if 0 < abs(g) <= max_deg]
    y = [math.log(r) for g, r in zip(gamma_deg, ratio) if 0 < abs(g) <= max_deg]
    return {"p": sum(a * b for a, b in zip(x, y)) / sum(a * a for a in x)}
def _err(theta_deg, yaw_deg):
    return (theta_deg - yaw_deg + 180.0) % 360.0 - 180.0
def industrial_step(state, theta_deg, yaw_deg, dt_s, params):
    e = _err(theta_deg, yaw_deg)
    r = math.copysign(params["rate_deg_s"], e) if abs(e) > 5.0 else 0.0
    return {"rate_deg_s": r, "error_f_deg": e}, state
def pi_step(state, theta_deg, yaw_deg, dt_s, params):
    e = _err(theta_deg, yaw_deg)
    return {"rate_deg_s": max(-params["rate_deg_s"], min(params["rate_deg_s"], 0.05 * e)), "error_f_deg": e}, state
def yaw_metrics(error_deg, rate_deg_s, dt_s, p):
    c = [max(math.cos(math.radians(e)), 0.0) ** p for e in error_deg]
    return {"power_ratio_mean": sum(c) / len(c), "yaw_travel_deg": sum(abs(r) for r in rate_deg_s) * dt_s,
            "n_starts": 0, "time_yawing_s": sum(dt_s for r in rate_deg_s if r != 0.0), "error_rms_deg": 0.0}
'''


def test_yaw_wrap_and_direction_scaling():
    """wrap() maps to (-180, 180]; the wind direction wanders less in strong wind:
    sigma_theta = atan(0.8 sigma_1 / U), sigma_1 = 0.14 (0.75 U + 5.6)."""
    from windviz.live import yaw
    assert yaw.wrap(190.0) == pytest.approx(-170.0) and yaw.wrap(-190.0) == pytest.approx(170.0)
    assert yaw.wrap(180.0) == pytest.approx(180.0) and yaw.wrap(540.0) == pytest.approx(180.0)
    assert yaw.sigma_theta(8.0) == pytest.approx(np.arctan(0.8 * 0.14 * (0.75 * 8 + 5.6) / 8.0))
    assert yaw.sigma_theta(20.0) < yaw.sigma_theta(8.0)


def test_yaw_control_turns_the_nacelle_and_costs_power(tmp_path):
    """With the toy U functions in the package: homework.yaw_data fits p and q on the visible tables
    and checks the controllers; YawControl turns the nacelle after a wind shift at the controller's
    rate until the error is inside its band; the rotor works in U cos^(p/3) e; manual mode holds the
    nacelle; a scheduled change acts at its time."""
    from windviz.live import homework, yaw
    pkg = _package_h(tmp_path, TOY_H)
    (pkg / "yaw.py").write_text(TOY_U)
    yd, why = homework.yaw_data(str(pkg), "NREL5MW")
    assert yd is not None, why
    assert 2.0 < yd["p"] < 4.5 and 0.5 < yd["q"] < 2.5            # the yawed-BEM tables: p about 3, q about 1.2-1.6
    assert yd["dt_s"] == 0.5 and len(yd["direction"]) > 1000
    d, sc, _, _ = live.build("NREL5MW")
    caps = dict(_caps_with_steady())
    caps["on"] = caps["on"] + ["torque_control", "start_stop", "yaw"]
    caps["passed"] = ["C", "E", "F", "G", "H", "U"]
    src, xy, notes, label = live.make_source(d, sc, caps, str(pkg), U=8.0, yaw_deg=200.0, level=9)
    yc = live.layer(src, yaw.YawControl)
    assert yc is not None, notes
    assert "level 09" in label
    for k in ("theta", "phi_nac", "yaw_err", "yaw_rate", "cos_p", "cos_p_mean", "yaw_travel", "U_eff"):
        assert k in src.channels
    json.dumps({"ch": src.channels, "g": src.groups, "in": src.inputs})
    src.set("turb", 0.0)                                         # no wandering: the shift alone
    for _ in range(int(400.0 / src.dt_s)):                       # start up (toy controller)
        v = src.step()["values"]
    assert v["yaw_err"] == pytest.approx(0.0, abs=1e-9) and v["U_eff"] == pytest.approx(v["U"])
    src.set("wind_dir", 230.0)                                      # +30 deg, glides at 0.5 deg/s
    for _ in range(int(20.0 / src.dt_s)):
        v = src.step()["values"]
    assert v["yaw_rate"] == pytest.approx(yd["industrial"]["rate_deg_s"])   # the drive runs at its fixed rate
    e = v["yaw_err"]
    assert v["U_eff"] == pytest.approx(v["U"] * np.cos(np.radians(e)) ** (yd["p"] / 3.0), rel=1e-6)
    assert v["cos_p"] == pytest.approx(np.cos(np.radians(e)) ** yd["p"])
    for _ in range(int(300.0 / src.dt_s)):
        v = src.step()["values"]
    assert abs(v["yaw_err"]) <= 5.0 + 1e-6 and v["yaw_rate"] == 0.0     # inside the toy's band, stopped
    assert v["phi_nac"] == pytest.approx(230.0, abs=5.0 + 1e-6) and v["yaw_travel"] > 20.0
    src.set("ctl", 0)                                            # manual: the nacelle holds
    src.set("wind_dir", 260.0)
    yaw0 = yc.base.yaw
    for _ in range(int(100.0 / src.dt_s)):
        v = src.step()["values"]
    assert yc.base.yaw == yaw0 and v["yaw_err"] == pytest.approx(260.0 - yaw0, abs=1e-6)
    yc.ctl0 = 2                                                  # a scheduled shift with the PI
    yc.reset_yaw()
    yc.schedule = [(5.0, "wind_dir", 210.0)]
    for _ in range(int(4.0 / src.dt_s)):
        src.step()
    assert yc.theta_target == pytest.approx(200.0)
    for _ in range(int(2.0 / src.dt_s)):
        src.step()
    assert yc.theta_target == pytest.approx(210.0)


def test_yaw_falls_back_without_family_u(tmp_path):
    """No yaw.py in the package: the level-04 turbine runs, with a note saying why."""
    from windviz.live import yaw
    pkg = _package_h(tmp_path, TOY_H)
    d, sc, _, _ = live.build("NREL5MW")
    caps = dict(_caps_with_steady())
    caps["on"] = caps["on"] + ["torque_control", "start_stop", "yaw"]
    src, _, notes, _ = live.make_source(d, sc, caps, str(pkg), U=8.0, level=9)
    assert live.layer(src, yaw.YawControl) is None and isinstance(src, sources.SupervisedTurbine)
    assert any("no yaw control" in n for n in notes)


# ---------------------------------------------------------------------------
# 13. Level 09b: individual pitch control (decision 9u) with TOY family-S functions (not the course's)
# ---------------------------------------------------------------------------
TOY_S = '''
import math
CALLS = []
def coleman(flap_Nm, psi1_rad):
    CALLS.append([list(f) for f in flap_Nm])
    out = {"M_0": [], "M_tilt": [], "M_yaw": []}
    for f, p in zip(flap_Nm, psi1_rad):
        ps = [p + 2 * math.pi * i / 3 for i in range(3)]
        out["M_0"].append(sum(f) / 3)
        out["M_tilt"].append(2 / 3 * sum(m * math.cos(q) for m, q in zip(f, ps)))
        out["M_yaw"].append(2 / 3 * sum(m * math.sin(q) for m, q in zip(f, ps)))
    return out
def flap_sensitivity(r_m, dr_m, dFn_dbeta_N_m_rad, r_hub_m):
    return {"dM_dbeta_Nm_rad": sum(f * (r - r_hub_m) * d for f, r, d in zip(dFn_dbeta_N_m_rad, r_m, dr_m))}
def ipc_gains(dM_dbeta_Nm_rad, Omega_rad_s, bandwidth_fraction, lowpass_fraction):
    return {"Ki_rad_per_Nms": bandwidth_fraction * Omega_rad_s / -dM_dbeta_Nm_rad,
            "omega_ipc_rad_s": bandwidth_fraction * Omega_rad_s, "omega_lp_rad_s": lowpass_fraction * Omega_rad_s}
def ipc_step(state, flap_Nm, psi1_rad, dt_s, params):
    # toy: integrate the UNFILTERED tilt and yaw moments, no limits
    st = state or {"bt": 0.0, "by": 0.0}
    c = coleman([flap_Nm], [psi1_rad])
    bt = st["bt"] + dt_s * params["Ki_rad_per_Nms"] * c["M_tilt"][0]
    by = st["by"] + dt_s * params["Ki_rad_per_Nms"] * c["M_yaw"][0]
    ps = [psi1_rad + 2 * math.pi * i / 3 for i in range(3)]
    db = [math.degrees(bt * math.cos(q) + by * math.sin(q)) for q in ps]
    return {"dbeta_deg": db, "M_tilt_f_Nm": c["M_tilt"][0], "M_yaw_f_Nm": c["M_yaw"][0]}, {"bt": bt, "by": by}
def load_1p(t_s, M_Nm, Omega_rad_s, m_slope, n_eq):
    n = len(t_s)
    c = sum(m * math.cos(Omega_rad_s * t) for m, t in zip(M_Nm, t_s)) * 2 / n
    s = sum(m * math.sin(Omega_rad_s * t) for m, t in zip(M_Nm, t_s)) * 2 / n
    return {"amp_1P_Nm": math.hypot(c, s), "mean_Nm": sum(M_Nm) / n, "DEL_Nm": max(M_Nm) - min(M_Nm)}
'''


class _FakeTurbine(sources.SupervisedTurbine):
    """A stand-in for the level-04 turbine (plumbing only): steady 12 m/s, 10 rpm, collective pitch 5
    deg, no turbulence, the nacelle into the wind unless set; the azimuth is set by the test."""

    def __init__(self):                                   # noqa: D401 (no SupervisedTurbine set-up)
        self.dt_s, self.inputs, self.yaw0, self.R, self.B = 0.05, [], 225.0, 60.0, 3
        self.channels = dict(_SteadyRotor.channels)
        self.t, self.psi, self.turb, self.U_mean, self.bank = 0.0, 90.0, 0.0, 12.0, None
        self.wind_from, self.yaw, self.yaw_pq, self.spin = None, 225.0, None, True

    def step(self):
        self.t += self.dt_s
        if self.spin:
            self.psi = (self.psi - 60.0 * self.dt_s) % 360.0
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -60.0, "pitch_deg": [5.0] * 3,
                "yaw_deg": self.yaw, "values": {"U": 12.0, "rpm": 10.0}}

    def set(self, key, value):
        pass

    def reset(self):
        self.t = 0.0


def _ipc_chain(toy_globals, flow=False):
    """_FakeTurbine -> BladeLoads (toy J, uniform BEM table falling with pitch) -> IndividualPitch.
    flow: a consistent toy table on a finer grid with the flow tables of every section (the insets):
    a = 0.3, a' = 0.01, phi = atan(1/lambda), twist 5 deg so alpha = phi - 5 - beta, and a lift that
    grows with alpha, Fn'/U^2 = 0.1 (alpha + 10) (1 + lambda^2) (U_rel^2 ~ U^2 (1 + lambda^2)),
    Ft'/U^2 = 2."""
    from windviz.live import ipc
    n, L, r_hub = 20, 58.0, 2.0
    r = (r_hub + np.linspace(0.5, L - 0.5, n)).tolist()
    s = np.linspace(0.0, L, 30)
    geo = {"cone_deg": 0.0, "tilt_deg": 0.0, "overhang_m": 5.0, "prebend_m": 0.0, "z_hub_m": 90.0,
           "tower_z": [0.0, 88.0], "tower_D": [6.0, 4.0]}
    struct = {"s_m": s.tolist(), "EI_Nm2": [1e10] * 30, "h_m": [2.0] * 30, "E_Pa": 4e10, "Xc_Pa": 6e8,
              "Xt_Pa": 9e8, "gamma_m": 1.5, "m_SN": 10.0, "m_kg_m": [100.0] * 30, "rho_lam_kg_m3": 1900.0,
              "clearance_inputs": geo, "modes_inputs": {}}

    def flap_moment(r_m, Fn_N_m, r_hub_m):            # toy: sums of Fn (r - x) dr
        rr, F = np.asarray(r_m), np.asarray(Fn_N_m)
        dr = np.gradient(rr)
        return {"M_Nm": [float(np.sum(F * dr * np.clip(rr - x, 0, None))) for x in [r_hub_m] + list(rr)]}

    fns = {"flap_moment": flap_moment, "tip_deflection": lambda s_m, EI_Nm2, M_Nm: {"delta_m": [0.0]},
           "fatigue_del": lambda h, rep, m, n_eq: {"DEL": [0.0], "cycles": [0]}, "clearance0_m": 10.0,
           "f_flap_Hz": [0.7], "f_edge_Hz": [1.0], "blade_mass_kg": 2e4}
    # Fn'/U^2 = 30 - 0.5 beta (N/m per (m/s)^2): less load at more pitch; the same at every lambda
    fn = np.zeros((2, 2, n))
    fn[:, 0, :], fn[:, 1, :] = 30.0, 30.0 - 0.5 * 30.0
    bem = {"lambda": [1.0, 12.0], "pitch_deg": [0.0, 30.0], "fn_all": fn, "r_all_m": r, "r_hub_m": r_hub}
    if flow:
        lam, pit = np.linspace(1.0, 12.0, 23), np.linspace(-5.0, 30.0, 36)
        sh = (lam.size, pit.size, n)
        phi = np.broadcast_to(np.degrees(np.arctan(1.0 / lam))[:, None, None], sh).copy()
        alpha = phi - 5.0 - pit[None, :, None]
        fn = 0.1 * (alpha + 10.0) * (1.0 + lam[:, None, None] ** 2)
        bem = {"lambda": lam.tolist(), "pitch_deg": pit.tolist(), "fn_all": fn, "r_all_m": r, "r_hub_m": r_hub,
               "a_all": np.full(sh, 0.3), "ap_all": np.full(sh, 0.01), "phi_all": phi, "alpha_all": alpha,
               "ft_all": np.full(sh, 2.0)}
    base = _FakeTurbine()
    bl = sources.BladeLoads(base, struct, fns, bem)
    g = toy_globals
    idata = {"coleman": g["coleman"], "flap_sensitivity": g["flap_sensitivity"], "ipc_gains": g["ipc_gains"],
             "ipc_step": g["ipc_step"], "load_1p": g["load_1p"], "bandwidth_fraction": 0.2, "lowpass_fraction": 0.5,
             "dbeta_max_deg": 4.0, "rate_max_deg_s": 8.0, "psi_off_rad": 0.0, "dt_s": 0.1, "m_slope": 10.0,
             "n_eq_per_s": 5.0}
    return base, ipc.IndividualPitch(bl, idata, 90.0, alpha=0.0, on=0)


def test_coherence_factor_and_disk_mean():
    """c_g = sqrt((1 - rho)/2) lies in (0, sqrt(1/2)) and grows with the distance (less correlated);
    k_alpha is the disk mean of (1 + z/z_hub)^alpha (1 for alpha = 0; above 1 is not required)."""
    from windviz.live import ipc
    c1, c2 = ipc.coherence_factor(60.0, 12.0, 90.0), ipc.coherence_factor(240.0, 12.0, 150.0)
    assert 0.0 < c1 < c2 < math.sqrt(0.5)
    assert ipc.coherence_factor(1e-3, 12.0, 90.0) < 0.01
    g = {}
    exec(TOY_S, g)
    _, ip = _ipc_chain(g)
    assert ip.k_alpha(0.0) == pytest.approx(1.0)
    rr, ps = np.meshgrid(np.linspace(0, 60, 400)[1:], np.linspace(0, 2 * np.pi, 400, endpoint=False))
    want = np.sum((1 + rr * np.cos(ps) / 90.0) ** 0.3 * rr) / np.sum(rr)
    assert ip.k_alpha(0.3) == pytest.approx(want, rel=2e-3)


def test_ipc_uniform_wind_gives_equal_moments_and_no_offsets():
    """Uniform wind, no shear, no yaw, no turbulence: the three moments are equal, the tilt and yaw
    moments vanish, and IPC (switched on) commands no offsets; each blade is drawn at its pitch."""
    g = {}
    exec(TOY_S, g)
    base, ip = _ipc_chain(g)
    ip.set("ipc", 1)
    for _ in range(int(10.0 / ip.dt_s)):
        st = ip.step()
    v = st["values"]
    assert v["M1"] == pytest.approx(v["M2"]) and v["M2"] == pytest.approx(v["M3"])
    assert abs(v["M_tilt"]) < 1e-9 * v["M1"] and abs(v["M_yaw"]) < 1e-9 * v["M1"]
    assert max(abs(v["db1"]), abs(v["db2"]), abs(v["db3"])) < 1e-9
    assert st["pitch_deg"] == pytest.approx([5.0] * 3)
    json.dumps({"ch": ip.channels, "g": ip.groups, "in": ip.inputs})


def test_ipc_shear_blade_order_and_control():
    """Shear: the blade higher in the rotor carries more moment, and your coleman gets the blades in
    YOUR order (psi_i = psi_1 + 2 pi i / 3, psi = 0 up): with blade 1 horizontal (psi_1 = 90 deg) your
    blade 2 is at 330 deg (high) and blade 1 at 210 deg (low).  With IPC on (toy integral control)
    the tilt moment shrinks, the offsets sum to zero and are added to the collective pitch."""
    g = {}
    exec(TOY_S, g)
    base, ip = _ipc_chain(g)
    ip.set("alpha", 0.3)
    base.spin, base.psi = False, 0.0                     # page azimuth 0 = your psi_1 = 90 deg
    st = ip.step()
    f = g["CALLS"][-1][0]                                # the moments your coleman got (your order)
    assert f[2] > f[0] > f[1]                            # 330 deg (high) > 90 deg (hub height) > 210 deg (low)
    v = st["values"]
    assert v["M2"] == pytest.approx(f[2] / 1e6) and v["M3"] == pytest.approx(f[1] / 1e6)   # page blades 2, 3
    base.spin = True
    ip.reset_ipc()
    ip.set("alpha", 0.3)
    tilt_off = []
    for _ in range(int(30.0 / ip.dt_s)):
        tilt_off.append(ip.step()["values"]["M_tilt"])
    assert np.mean(tilt_off) > 0.0                       # shear: more load at the top
    ip.set("ipc", 1)
    for _ in range(int(120.0 / ip.dt_s)):
        st = ip.step()
    v = st["values"]
    assert abs(v["M_tilt"]) < 0.2 * abs(np.mean(tilt_off))
    assert v["db1"] + v["db2"] + v["db3"] == pytest.approx(0.0, abs=1e-9)
    assert st["pitch_deg"] == pytest.approx([5.0 + v["db1"], 5.0 + v["db2"], 5.0 + v["db3"]])
    assert v["Ki"] > 0.0 and ip.dMdb < 0.0
    assert set(v) >= {"amp_1P", "DEL_1"} and not any(k.endswith("_off") for k in v)


def test_ipc_insets_blade1_flow_and_the_turn():
    """The insets' data: the twist recovered from the table (theta = phi - alpha - beta = 5 deg), blade
    1's own wind replacing the rotor-averaged values in the aerodynamic inset, state["ipc"] with 3 x
    16 stations; in shear blade 1's inflow angle swings around the turn, and with IPC on the blade
    angle follows it, so the angle of attack swings less."""
    g = {}
    exec(TOY_S, g)
    base, ip = _ipc_chain(g, flow=True)
    assert ip.theta == pytest.approx(np.full(20, 5.0))
    S = ip.ipc_setup()
    assert len(S["rR"]) == 16 and S["dbmax_deg"] == 4.0 and S["M0_MNm"] > 0.0
    ip.set("alpha", 0.3)
    st = ip.step()
    d, v = st["ipc"], st["values"]
    assert st["sec_blade1"] and set(v) >= {"U_sec", "Vt_sec", "phi_sec", "alpha_sec", "Fn_sec", "W_sec"}
    assert len(d["Un"]) == 3 and all(len(x) == 16 for x in d["Un"] + d["alpha"] + d["Fn"])
    assert len(d["phi"]) == 16 and len(d["thb"]) == 16 and 0.0 <= d["psi1"] < 360.0
    assert v["alpha_sec"] == pytest.approx(v["phi_sec"] - 5.0 - 5.0, abs=1e-6)     # alpha = phi - (theta + beta)
    json.dumps(st)

    def spread(n):                                       # blade 1 at the middle station, over n steps
        ph, al = [], []
        for _ in range(n):
            s = ip.step()["ipc"]
            ph.append(s["phi"][8]), al.append(s["alpha"][0][8])
        return max(ph) - min(ph), max(al) - min(al)
    ph_off, al_off = spread(int(12.0 / ip.dt_s))        # two turns (6 s each)
    assert ph_off > 0.5 and al_off == pytest.approx(ph_off, rel=1e-6)   # no IPC: alpha swings with phi
    ip.set("ipc", 1)
    for _ in range(int(120.0 / ip.dt_s)):
        ip.step()
    ph_on, al_on = spread(int(12.0 / ip.dt_s))
    assert al_on < 0.8 * al_off                          # the blade turns with the inflow


def test_ipc_data_reads_visible_settings(tmp_path):
    """homework.ipc_data with the toy S functions: the settings and DEL count from S's visible cases."""
    from windviz.live import homework
    pkg = _package_h(tmp_path, TOY_H)
    (pkg / "ipc.py").write_text(TOY_S)
    idata, why = homework.ipc_data(str(pkg), "NREL5MW")
    assert idata is not None, why
    assert idata["dt_s"] == 0.1 and idata["dbeta_max_deg"] == 4.0 and idata["bandwidth_fraction"] == 0.2
    assert idata["n_eq_per_s"] == pytest.approx(5.0)
    (pkg / "ipc.py").write_text("def coleman(f, p):\n    return {}\n")
    idata, why = homework.ipc_data(str(pkg), "NREL5MW")
    assert idata is None and "module S" in why


# ---------------------------------------------------------------------------
# Level 10: the running fatigue life (toy module-I and module-Q functions)
# ---------------------------------------------------------------------------
TOY_I_FATIGUE = '''
import math
def rayleigh_bins(edges_m_s, V_ave_m_s):
    F = lambda v: 1.0 - math.exp(-math.pi / 4.0 * (v / V_ave_m_s) ** 2)
    return {"p": [F(b) - F(a) for a, b in zip(edges_m_s[:-1], edges_m_s[1:])]}
def fatigue_del(histories, repeats, m, n_eq):
    # toy: every history is one full cycle of its range, repeated
    s = sum(r * (max(h) - min(h)) ** m for h, r in zip(histories, repeats))
    return {"DEL": [(s / n_eq) ** (1.0 / m)], "cycles": [sum(repeats)]}
'''
TOY_Q_FATIGUE = '''
def lifetime_recheck(DEL_bins_Nm, probs, n_eq_10min, life_years, W_m3, dsigma_C_Pa, m, gamma_F, gamma_M):
    n_win = life_years * 365.25 * 24 * 6
    D = 0.0
    for dl, p in zip(DEL_bins_Nm, probs):
        S = gamma_F * dl / W_m3
        N = 2e6 * (dsigma_C_Pa / (gamma_M * S)) ** m
        D += p * n_win * n_eq_10min / N
    return {"damage": D, "life_years": life_years / D if D > 0 else float("inf")}
'''


def _fatigue_chain(fd):
    """A stand-in for the vibrating turbine (a dynamics.TurbineDynamics shell whose base moment swings
    by +/- 10 MN m at 0.25 Hz in a steady 12 m/s), wrapped by the fatigue layer."""
    from windviz.live import dynamics, fatigue
    td = dynamics.TurbineDynamics.__new__(dynamics.TurbineDynamics)
    td.__dict__.update({"inner": None, "x": [0.0, 0.0], "k_modal": [1.0, 0.0], "H": 100.0, "Mdyn": 0.0})

    class Plant:
        dt_s, yaw0 = 0.05, 225.0
        channels = {"U": {"label": "wind", "unit": "m/s"}, "M_root_dyn": {"label": "root", "unit": "MN m"}}
        inputs = []

        def __init__(self):
            self.__dict__["inner"] = td
            self.t = 0.0

        def step(self):
            self.t += self.dt_s
            td.Mdyn = 1.0e7 * math.sin(2 * math.pi * 0.25 * self.t)
            return {"values": {"U": 12.0, "M_root_dyn": 5.0 + math.sin(2 * math.pi * 0.7 * self.t)}}

        def set(self, k, v):
            pass

        def reset(self):
            pass

        def reset_dyn(self):
            pass
    return fatigue.FatigueLife(Plant(), fd)


def test_fatigue_life_counts_damage_and_files_the_bin(tmp_path):
    """Level 10 with toy I and Q functions: the running damage rate is your lifetime_recheck of your
    fatigue_del's DEL; a completed 10-minute window lands in the 11-13 m/s bin; life used = D x time."""
    from windviz.live import homework
    pkg = _package_h(tmp_path, TOY_H)
    (pkg / "design_loads.py").write_text(TOY_I_FATIGUE)
    (pkg / "forced_response.py").write_text(TOY_Q_FATIGUE)
    fd, why = homework.fatigue_data(str(pkg), "NREL5MW")
    assert fd is not None, why
    assert fd["m_weld"] == 3.0 and fd["n_eq_10min"] == 600.0 and fd["m_blade"] == 10.0
    assert len(fd["p_bins"]) == len(fd["edges_m_s"]) - 1
    fl = _fatigue_chain(fd)
    for _ in range(int(660.0 / fl.dt_s)):
        v = fl.step()["values"]
    # expected damage rate from the toy rules: one cycle of range 2e7 N m in a history of T seconds
    T = fl.WINDOW_S
    dl = ((2.0e7) ** 3 / (fd["n_eq_10min"] * T / 600.0)) ** (1.0 / 3.0)
    S = fd["gamma_F"] * dl / fd["W_m3"]
    D = fd["life_years"] * 365.25 * 24 * 6 * fd["n_eq_10min"] / (2e6 * (fd["dsigma_C_Pa"] / (fd["gamma_M"] * S)) ** 3)
    assert v["D_fa"] == pytest.approx(D, rel=0.02)
    assert v["D_ss"] == 0.0                                # no side-side sway in the stand-in
    assert v["DEL_fa10"] == pytest.approx(dl / 1e6, rel=0.02)
    j = next(k for k in range(len(fd["edges_m_s"]) - 1) if fd["edges_m_s"][k] <= 12.0 < fd["edges_m_s"][k + 1])
    assert sorted(fl.bins) == [j]
    assert v["coverage"] == pytest.approx(100 * fd["p_bins"][j], rel=1e-6)
    assert v["life_proj"] > 0.0 and v["DEL_root_life"] > 0.0
    # life used grows once the estimate exists (the toy counts one cycle per history, so its early,
    # shorter histories give a larger D than the full window)
    assert 0.0 < v["used_h"] < 3.0 * D * v["run_h"]
    fl.set("V_ave", 7.0)                                 # a calmer site: less time in the 12 m/s bin
    assert fl.vals["coverage"] < v["coverage"]


def test_fatigue_life_survives_a_failing_function(tmp_path):
    """A fatigue_del that raises: the layer keeps running, the readouts stay at zero, the error is kept."""
    from windviz.live import homework
    pkg = _package_h(tmp_path, TOY_H)
    (pkg / "design_loads.py").write_text(TOY_I_FATIGUE)
    (pkg / "forced_response.py").write_text(TOY_Q_FATIGUE)
    fd, why = homework.fatigue_data(str(pkg), "NREL5MW")
    assert fd is not None, why
    fd = dict(fd, fatigue_del=lambda **kw: 1 / 0)
    fl = _fatigue_chain(fd)
    for _ in range(int(120.0 / fl.dt_s)):
        v = fl.step()["values"]
    assert v["D_fa"] == 0.0 and fl.errors and "ZeroDivisionError" in fl.errors[0]
    json.dumps(v)


# ---------------------------------------------------------------------------
# Level 10b: the cost of energy (toy module-AA functions)
# ---------------------------------------------------------------------------
TOY_AA = '''
import math
def turbine_cost(D_m, P_kW, H_m, Q_Nm, n_blades, direct_drive, factor):
    cost = [1.0e5 * factor] * 19
    cost[16] = 2.0e5 * factor                              # the tower
    mass = [1.0e3] * 19
    return {"mass_kg": mass, "cost_usd": cost, "rotor_usd": sum(cost[:4]), "nacelle_usd": sum(cost[4:16]) + sum(cost[17:]),
            "tower_usd": cost[16], "turbine_usd": sum(cost)}
def power_curve(U_m_s, D_m, P_kW, Cp, eta, U_in_m_s, U_out_m_s, rho):
    P = [min(0.5 * rho * math.pi * D_m ** 2 / 4 * Cp * eta * u ** 3 / 1e3, P_kW) if U_in_m_s <= u < U_out_m_s else 0.0
         for u in U_m_s]
    return {"P_kW": P}
def aep(power_U_m_s, power_kW, rose_f, rose_A, rose_k, H_m, H_ref_m, alpha, wake_loss, other_loss, du_m_s):
    gross = 8766.0 * 0.4 * max(power_kW) / 1e3             # toy: capacity factor 0.4
    net = gross * (1 - wake_loss) * (1 - other_loss)
    return {"gross_MWh": gross, "net_MWh": net, "CF": net / (8766.0 * max(power_kW) / 1e3)}
def plant_lcoe(N, P_kW, turbine_usd, bos_per_kW, soft_per_kW, cable_m, cable_usd_per_m, area_km2, area_usd_per_km2,
               fcr, opex_per_kW_yr, net_MWh_per_turbine):
    capex = N * (turbine_usd + (bos_per_kW + soft_per_kW) * P_kW) + cable_m * cable_usd_per_m + area_km2 * area_usd_per_km2
    annual = fcr * capex + opex_per_kW_yr * P_kW * N
    return {"capex_usd": capex, "capex_per_kW": capex / (N * P_kW), "annual_cost_usd": annual,
            "lcoe_usd_MWh": annual / (N * net_MWh_per_turbine)}
def uncertainty(net_MWh, sigmas, capex_usd, fcr, opex_usd_yr, delta):
    s = math.sqrt(sum(x * x for x in sigmas))
    E90 = net_MWh * (1 - 1.282 * s)
    L = lambda c, f, o, e: (f * c + o) / e
    lo = [L(capex_usd * (1 - delta), fcr, opex_usd_yr, net_MWh), L(capex_usd, fcr * (1 - delta), opex_usd_yr, net_MWh),
          L(capex_usd, fcr, opex_usd_yr * (1 - delta), net_MWh), L(capex_usd, fcr, opex_usd_yr, net_MWh * (1 - delta))]
    hi = [L(capex_usd * (1 + delta), fcr, opex_usd_yr, net_MWh), L(capex_usd, fcr * (1 + delta), opex_usd_yr, net_MWh),
          L(capex_usd, fcr, opex_usd_yr * (1 + delta), net_MWh), L(capex_usd, fcr, opex_usd_yr, net_MWh * (1 + delta))]
    return {"sigma": s, "P90_MWh": E90, "lcoe_P50": L(capex_usd, fcr, opex_usd_yr, net_MWh),
            "lcoe_P90": L(capex_usd, fcr, opex_usd_yr, E90), "tornado_low": lo, "tornado_high": hi}
'''


def test_cost_of_energy_prices_the_energy_and_the_fatigue(tmp_path):
    """Level 10b with toy AA functions on the level-10 stand-in: the LCOE is your plant_lcoe's, the
    energy made is sum P dt, the fatigue cost is tower cost x design life used / design life, and the
    per-MWh figure divides the two; the inset data are plain JSON."""
    from windviz.live import costs, homework
    pkg = _package_h(tmp_path, TOY_H)
    (pkg / "design_loads.py").write_text(TOY_I_FATIGUE)
    (pkg / "forced_response.py").write_text(TOY_Q_FATIGUE)
    (pkg / "economics.py").write_text(TOY_AA)
    fd, why = homework.fatigue_data(str(pkg), "NREL5MW")
    assert fd is not None, why
    cd, why = homework.cost_data(str(pkg), "NREL5MW")
    assert cd is not None, why
    assert cd["site"] == "farm_AA1" and cd["D_m"] == pytest.approx(126.0) and cd["life_years"] == 20.0
    assert cd["lcoe_usd_MWh"] == pytest.approx(cd["lcoe_P50"], rel=1e-9)   # N = 1: the two definitions agree
    assert cd["lcoe_P90"] > cd["lcoe_P50"] and len(cd["tornado_low"]) == 4
    fl = _fatigue_chain(fd)
    orig = fl.inner.step

    def with_power():                                        # the stand-in makes a steady 3 MW
        st = orig()
        st["values"]["power_MW"] = 3.0
        return st
    fl.inner.step = with_power
    co = costs.CostOfEnergy(fl, cd)
    for _ in range(int(660.0 / co.dt_s)):
        v = co.step()["values"]
    t_h = 660.0 / 3600.0
    assert v["E_MWh"] == pytest.approx(3.0 * t_h, rel=1e-3)
    assert v["worth_k"] == pytest.approx(v["E_MWh"] * cd["lcoe_P50"] / 1e3, rel=1e-9)
    life_h = 20.0 * 365.25 * 24.0
    assert v["used_h"] > 0.0
    assert v["fat_usd"] == pytest.approx(cd["tower_usd"] * v["used_h"] / life_h, rel=1e-9)
    assert v["fat_per_MWh"] == pytest.approx(v["fat_usd"] / v["E_MWh"], rel=1e-9)
    assert co.c_design == pytest.approx(cd["tower_usd"] / (20.0 * cd["net_MWh"]), rel=1e-9)
    assert co.channels["fat_per_MWh"]["ref"]["value"] == pytest.approx(co.c_design)
    json.dumps(co.cost_setup())
    co.reset_dyn()
    assert co.E == 0.0


def test_cost_of_energy_without_fatigue_and_with_a_failing_function(tmp_path):
    """Below level 10 the cost layer shows only the energy and its worth; an AA function that raises
    leaves cost_data empty with the reason (the view then falls back to level 10)."""
    from windviz.live import costs, homework
    pkg = _package_h(tmp_path, TOY_H)
    (pkg / "economics.py").write_text(TOY_AA.replace("    gross = 8766.0", "    1 / 0\n    gross = 8766.0"))
    cd, why = homework.cost_data(str(pkg), "IEA15MW")
    assert cd is None and "ZeroDivisionError" in why
    (pkg / "economics.py").write_text(TOY_AA)
    cd, why = homework.cost_data(str(pkg), "IEA15MW")
    assert cd is not None, why
    assert cd["own_case"] and cd["site"] == "farm_AA5" and cd["D_m"] == pytest.approx(240.0)

    class Plain:
        dt_s, yaw0 = 0.1, 225.0
        channels = {"power_MW": {"label": "power", "unit": "MW"}}
        inputs = []

        def step(self):
            return {"values": {"power_MW": 10.0}}
    co = costs.CostOfEnergy(Plain(), cd)
    for _ in range(36):
        v = co.step()["values"]
    assert "fat_per_MWh" not in co.channels and "fat_usd" not in v
    assert v["E_MWh"] == pytest.approx(10.0 * 3.6 / 3600.0)
    assert co.cost_setup()["fatigue"] is False


# ---------------------------------------------------------------------------
# Level 11: a SCADA day at steady state (the day source, on a synthetic day)
# ---------------------------------------------------------------------------
def _synthetic_day(p_cos=2.0):
    """A 2-turbine day: the wind ramps 4 -> 16 m/s, blows from 270 deg turning to 300 deg; turbine 1's
    nacelle lags 10 deg behind the wind; a schedule with P = min(U^3 / 1000, 2) MW above 3 m/s."""
    t = np.arange(144) / 6.0
    U = np.linspace(4.0, 16.0, 144)
    wd = np.linspace(270.0, 300.0, 144)
    Ug = np.round(np.arange(0.0, 30.01, 0.2), 2)
    P = np.where(Ug >= 3.0, np.minimum(Ug ** 3 / 1000.0, 2.0), 0.0) * 1e6
    sch = {"U_m_s": Ug, "pitch_deg": np.where(P >= 2e6, (Ug - 12.6) * 2, 0.0).clip(0), "Omega_rad_s": np.full(Ug.size, 1.5),
           "P_elec_W": P, "Cp": np.full(Ug.size, 0.4), "region": np.where(P >= 2e6, 3.0, 2.0),
           "brake_on": np.zeros(Ug.size), "turbine": {"rated_power_W": 2e6}}
    return {"farm": "Testfarm", "turbine": "MM82", "date": "2019-04-03", "t_h": t.tolist(),
            "P_kW": np.c_[np.minimum(U ** 3, 2000.0), np.full(144, np.nan)], "op": np.ones((144, 2)),
            "Un": np.c_[U, U], "rho": np.full((144, 2), 1.2), "free": np.c_[np.ones(144), np.zeros(144)],
            "nac_true": np.c_[wd - 10.0, wd], "wd": wd, "x_m": [0.0, 400.0], "y_m": [0.0, 0.0], "D_m": 82.0,
            "curve": {"U": np.array([5.0, 10.0]), "P": np.array([125.0, 1000.0])}, "schedule": sch, "p_cos": p_cos}


def test_scada_day_steady_state():
    """At each hour: U_n and the direction interpolated from the records, your schedule's power times
    cos^p of the yaw error, the measured power beside it; the clock advances RATE minutes per second;
    everything the page gets is JSON."""
    from windviz.live import day
    src = day.DayReplay(41.0, 3, _synthetic_day(), turbine_index=0, rate_min_per_s=60.0, dt_s=0.05)
    src.set("clock", 12.0)
    v = src.step(1e-9)["values"]
    U12 = np.interp(12.0, np.arange(144) / 6.0, np.linspace(4.0, 16.0, 144))
    assert v["U"] == pytest.approx(U12, rel=1e-6)
    assert v["yaw_err"] == pytest.approx(10.0, abs=1e-6)          # the nacelle lags the wind by 10 deg
    assert v["power_MW"] == pytest.approx(min(U12 ** 3 / 1000.0, 2.0) * np.cos(np.radians(10.0)) ** 2.0, rel=2e-3)
    assert v["P_meas_MW"] == pytest.approx(min(U12 ** 3, 2000.0) / 1e3, rel=2e-3)
    c0 = src.clock
    src.step(1.0)                                                  # 1 s at 60 min/s: one hour later
    assert src.clock == pytest.approx(c0 + 1.0, abs=1e-9)
    st = src.step()
    json.dumps({k: st[k] for k in ("values", "day")})
    json.dumps(src.day_setup())
    json.dumps(src.xy())
    assert st["day"]["free"] == [1, 0] and st["day"]["P_kW"][1] is None      # turbine 2 not logged


def test_scada_day_without_module_u_keeps_all_power():
    from windviz.live import day
    src = day.DayReplay(41.0, 3, _synthetic_day(p_cos=None), turbine_index=0)
    src.set("clock", 6.0)
    v = src.step(1e-9)["values"]
    assert v["cos_p"] == 1.0


# ---------------------------------------------------------------------------
# Level 12: the farm on a SCADA day (the farm source, on a synthetic farm day)
# ---------------------------------------------------------------------------
def _synthetic_farm(n_grid=8):
    """Two turbines: turbine 2 stopped from 06:00 to 09:00; the model gives turbine 1 its SCADA power
    plus 100 kW; the field is uniform at the free wind."""
    dd = _synthetic_day()
    dd["names"] = [1, 2]
    op = np.ones((144, 2))
    op[36:54, 1] = 0.0
    dd["op"] = op
    dd["P_kW"] = np.c_[np.minimum(np.linspace(4, 16, 144) ** 3, 2000.0), np.full(144, 500.0)]
    Uf = np.linspace(4.0, 16.0, 144)
    return {"day": dd, "U_free": Uf, "TI": np.full(144, 0.1), "wd": dd["wd"], "U_i": np.c_[Uf, 0.9 * Uf],
            "P_i": np.c_[dd["P_kW"][:, 0] + 100.0, np.full(144, 450.0)], "wake_loss": np.full(144, 0.05),
            "grid": {"x_m": np.linspace(-300, 700, n_grid).tolist(), "y_m": np.linspace(-300, 300, n_grid).tolist()},
            "field": np.repeat(Uf[:, None, None], n_grid * n_grid, axis=1).reshape(144, n_grid, n_grid),
            "CT_table": [0.8] * 151, "model": "gaussian", "param_name": "TI", "superposition": "linear"}


def test_farm_day_totals_count_running_turbines_only():
    from windviz.live import farm
    src = farm.FarmDay(41.0, 3, _synthetic_farm())
    src.set("clock", 7.0)                                     # turbine 2 stopped: out of the totals
    st = src.step(1e-9)
    f = st["farm"]
    assert f["run"] == [1, 0]
    k = 42
    assert f["farm_scada_MW"] == pytest.approx(src.P_s[k, 0] / 1e3, rel=1e-9)
    assert f["farm_model_MW"] == pytest.approx(f["P_model"][0] / 1e3, rel=1e-9)
    assert f["rpm"][1] == 0.0                                 # a stopped turbine does not turn
    setup = src.farm_setup()
    assert len(setup["fields"]) == 144 and len(setup["fields"][0]) == 8       # every record's field, sent once
    json.dumps(setup)
    json.dumps(st)
    assert setup["diff"][42][1] is None and setup["diff"][10][0] == pytest.approx(100.0 / 2000.0, abs=1e-3)
    src.set("turbine", 2)
    assert src.view == 1


def test_near_wake_ramp():
    from windviz.live import homework
    """Level 12's map: in the near wake the centerline deficit ramps linearly from the rotor's axial
    induction a = (1 - sqrt(1 - C_T))/2 to the model's value at x0 (Bastankhah & Porte-Agel 2016, eq. 7),
    joining the model there; beyond x0 and upstream the model's values are kept."""
    import math
    D, CT, TI = 80.0, 0.8, 0.1

    def gauss(xm, rm):                      # a stand-in wake: undefined closer than 1 D, 1/x beyond
        x, r = np.asarray(xm, float), np.asarray(rm, float)
        with np.errstate(divide="ignore", invalid="ignore"):
            return np.where(x > D, (D / x) * np.exp(-(r / D) ** 2), np.nan)

    s = math.sqrt(1 - CT)
    x0 = D * (1 + s) / (math.sqrt(2) * (2.32 * TI + 0.154 * (1 - s)))
    xd = np.array([-10.0, 1e-6, 0.5 * x0, 0.999999 * x0, 1.5 * x0])
    rr = np.zeros(xd.size)
    out = homework.near_wake_ramp(gauss, xd, rr, D, CT, TI, gauss(xd, rr))
    a, d0 = 0.5 * (1 - s), D / x0
    assert out[1] == pytest.approx(a, rel=1e-5)
    assert out[2] == pytest.approx(0.5 * (a + d0), rel=1e-6)
    assert out[3] == pytest.approx(d0, rel=1e-5)                 # joins the model at x0
    assert out[4] == pytest.approx(D / (1.5 * x0))               # beyond x0: the model
    assert np.isnan(out[0])                                      # upstream: untouched (set to 0 by the caller)


def test_stop_reasons(tmp_path, monkeypatch):
    """Level 12: a logged stop explains the records it overlaps; a record not running with no logged
    stop gets its reason from the wind against the schedule's cut-in and cut-out."""
    from windviz.live import homework
    dd = {"t_h": [0.0, 1.0 / 6.0, 2.0 / 6.0, 3.0 / 6.0],
          "op": [[1, 0], [0, 0], [0, 1], [0, 1]],
          "Un": [[8.0, 8.0], [8.0, 2.0], [27.0, 8.0], [12.0, 8.0]],
          "schedule": {"U_m_s": [0, 2, 3, 10, 25, 26, 30], "brake_on": [1, 1, 0, 0, 0, 1, 1]}}
    nums = homework.TURBINE_NUMBERS["farm_V1"][:2]
    monkeypatch.setitem(homework.TURBINE_NUMBERS, "farm_V1", nums)
    stops, why = homework.stop_reasons("farm_V1", 1, dd)
    logged = [s for s in stops if s[0] in (0, 1)]                 # the real January file: may have some
    if not any(s[1] < 0.5 and s[2] > 0.0 for s in logged):
        assert why[0][1] == "no reason logged"                     # wind 8 m/s inside the running range
        assert why[1][0] == "no reason logged"
        assert why[2][0].startswith("above cut-out (measured 27.0")
        assert why[3][0] == "no reason logged"
        assert why[1][1].startswith("below cut-in (measured 2.0")
    assert why[0][0] == "" and why[2][1] == ""                     # running: no reason
