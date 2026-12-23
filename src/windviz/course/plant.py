# VENDORED from turbine_courseware 3_support/src/courseware/plant.py by windviz tools/vendor_course.py: edit the source there, not here.
"""
courseware.plant -- the course's wind turbine for the capstone (control H): a rigid rotor
driven by the steady-BEM torque table, with the generator, the Coulomb brake and the
rate-limited pitch actuator, run with a controller step function in a given wind.  numpy
only, so it runs on Gradescope and in the browser (Pyodide).  It reproduces turbine_dynamics'
closed loop (tdyn.control.harness.simulate, steps 10b-10f), with the turbine data sheet's
constants and the package's coefficient table.

Model (per step dt, t_k = k dt; turbine_dynamics PLAN decisions on steps 10b-10f)
  measurements to the controller (exact): t_s, dt_s, Omega_rad_s (rotor speed), pitch_deg (the
    actual pitch), U_m_s (the wind at the nacelle: the hub-point wind)
  controller -> commands: Q_gen_Nm (<= 0 brakes the rotor), pitch_dem_deg, brake_on, and
    optionally mode (for the figures only; never used by the plant)
  generator: Q_gen = clip(command, -Q_max, 0)
  brake: capacity ramps linearly from 0 to Q_brake over brake_deploy_s from the moment it is
    applied (ServoDyn's simple brake); Coulomb friction: it holds the rotor at rest while the
    other torques are within its capacity, else opposes the motion
  aerodynamics: Q_aero = (1/2) rho pi R^3 U_rotor^2 CQ(lambda, beta), lambda = Omega R /
    U_rotor, bilinear in the table, clipped to its edges (the same as windpower.given)
  rotor: J dOmega/dt = Q_aero + Q_gen + Q_brake, classical RK4 with the commands held over
    the step (tdyn.control.rotor.rotor_step); the brake stops the rotor at zero speed
  pitch actuator: beta moves toward the demand by at most rate_max dt, within
    [pitch_min, pitch_max]
  power: P_elec = -Q_gen Omega eta (generator efficiency)
Metrics of a run (metrics()): electrical energy (J, trapezoid), peak speed / Omega_ref,
pitch travel (deg), physical stops (the rotor falling from above half rated speed to below a
tenth of it), the time the rotor spent turning above cut-out (U_f > U_cut_out, U_f the
supervisor's filtered nacelle wind), the largest generator torque request beyond its limit.

Inputs: a controller step function step(state, meas, params) -> (commands, state); the
turbine data sheet (dict) and the coefficient table (dict, windpower/data/tables); the rotor-
averaged wind (aerodynamics) and the nacelle wind (measurement) at every step.
Outputs: plain dicts of lists and numbers.
Units: SI; pitch in deg; rotor speed in rad/s.  Packages: numpy.
"""

import numpy as np


def plant_constants(sheet):
    """The plant's constants from a turbine data sheet (data/turbines/<turbine>.json)."""
    op, dt_, tl = sheet["operation"], sheet["drivetrain"], sheet["torque_law"]
    return {"J_kg_m2": dt_["J_kg_m2"], "brake_Nm": dt_["brake_torque_Nm"],
            "brake_deploy_s": dt_["brake_deploy_s"], "R_m": sheet["rotor"]["R_m"],
            "rho_kg_m3": sheet["air"]["rho_kg_m3"], "Q_gen_max_Nm": tl["Q_max_Nm"],
            "gen_eff": op["generator_efficiency"],
            "pitch_rate_deg_s": sheet["pitch_control"]["rate_max_deg_s"],
            "pitch_min_deg": op["pitch_min_deg"], "pitch_max_deg": op["pitch_max_deg"],
            "Omega_ref_rad_s": op["rotor_speed_ref_rad_s"],
            "U_cut_out_m_s": sheet["supervisor"]["U_cut_out_m_s"],
            "wind_filter_s": sheet["supervisor"]["wind_filter_s"],
            "feather_deg": op["feather_deg"]}


class AeroTable:
    """Q_aero (N m) at (U, Omega, pitch) from the CQ table (module header)."""

    def __init__(self, table, R, rho):
        self.L = np.asarray(table["lambda"], float)
        self.B = np.asarray(table["pitch_deg"], float)
        self.C = np.asarray(table["CQ"], float)
        self.k = 0.5 * rho * np.pi * R**3
        self.R = R

    def torque(self, U, Omega, pitch):
        L, B, C = self.L, self.B, self.C
        x = min(max(Omega * self.R / max(U, 1e-6), L[0]), L[-1])
        y = min(max(pitch, B[0]), B[-1])
        i = min(max(int(np.searchsorted(L, x)) - 1, 0), L.size - 2)
        j = min(max(int(np.searchsorted(B, y)) - 1, 0), B.size - 2)
        tx = (x - L[i]) / (L[i + 1] - L[i])
        ty = (y - B[j]) / (B[j + 1] - B[j])
        cq = ((1 - tx) * (1 - ty) * C[i, j] + tx * (1 - ty) * C[i + 1, j]
              + (1 - tx) * ty * C[i, j + 1] + tx * ty * C[i + 1, j + 1])
        return self.k * U * U * cq


def _rotor_step(Om, dt, J, torque, Qb):
    """RK4 step of J dOmega/dt = torque(Omega) + brake (tdyn.control.rotor.rotor_step)."""
    if Qb > 0 and Om == 0.0:
        Q0 = torque(0.0)
        if abs(Q0) <= Qb:
            return 0.0
        s = np.sign(Q0)
    else:
        s = np.sign(Om) if Qb > 0 else 0.0

    def f(om):
        return (torque(om) - s * Qb) / J
    k1 = f(Om)
    k2 = f(Om + dt / 2 * k1)
    k3 = f(Om + dt / 2 * k2)
    k4 = f(Om + dt * k3)
    Om1 = Om + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    if s != 0 and np.sign(Om1) != s:
        return 0.0                         # the brake stops the rotor at zero speed
    return float(Om1)


MODES = ("parked", "starting", "running", "stopping")


def simulate(step, params, sheet, table, U_rotor, U_nacelle, dt, Omega0=0.0, pitch0=None):
    """Run the turbine with the controller step function (module header).  U_rotor,
    U_nacelle: winds at t = k dt (equal lengths).  Starts parked and feathered (brake fully
    applied) unless Omega0 > 0.  Returns a dict of lists (t_s, U, U_nacelle, Omega, pitch,
    pitch_dem, Q_aero, Q_gen, Q_gen_cmd, brake_on, mode, P_elec) and dt_s."""
    c = plant_constants(sheet)
    aero = AeroTable(table, c["R_m"], c["rho_kg_m3"])
    n = len(U_rotor) - 1
    Om = float(Omega0)
    b = c["feather_deg"] if pitch0 is None else float(pitch0)
    t_brake = -1e9 if Om == 0.0 else None
    keys = ("t_s", "U", "U_nacelle", "Omega", "pitch", "pitch_dem", "Q_aero", "Q_gen",
            "Q_gen_cmd", "brake_on", "mode", "P_elec")
    h = {k: [] for k in keys}
    state = None
    r = c["pitch_rate_deg_s"] * dt
    for i in range(n + 1):
        t = i * dt
        U, Un = float(U_rotor[i]), float(U_nacelle[i])
        cmd, state = step(state, {"t_s": t, "dt_s": dt, "Omega_rad_s": Om, "pitch_deg": b,
                                  "U_m_s": Un}, params)
        q_cmd = float(cmd["Q_gen_Nm"])
        if not np.isfinite(q_cmd):
            raise ValueError("the controller returned a generator torque of %r" % q_cmd)
        Qg = min(max(q_cmd, -c["Q_gen_max_Nm"]), 0.0)
        brake = bool(cmd.get("brake_on", False))
        if brake and t_brake is None:
            t_brake = t
        elif not brake:
            t_brake = None
        if t_brake is None:
            Qb = 0.0
        elif c["brake_deploy_s"] <= 0:
            Qb = c["brake_Nm"]
        else:
            Qb = c["brake_Nm"] * min(1.0, max(0.0, (t + dt / 2 - t_brake) / c["brake_deploy_s"]))
        Qa = aero.torque(U, Om, b)
        mode = cmd.get("mode", -1)
        mode = MODES.index(mode) if isinstance(mode, str) and mode in MODES else mode
        for k, v in (("t_s", t), ("U", U), ("U_nacelle", Un), ("Omega", Om), ("pitch", b),
                     ("pitch_dem", float(cmd["pitch_dem_deg"])), ("Q_aero", Qa), ("Q_gen", Qg),
                     ("Q_gen_cmd", q_cmd), ("brake_on", int(brake)), ("mode", int(mode)),
                     ("P_elec", -Qg * Om * c["gen_eff"])):
            h[k].append(float(v) if k not in ("brake_on", "mode") else v)
        if i == n:
            break
        Om = _rotor_step(Om, dt, c["J_kg_m2"], lambda om, U=U, b=b, Qg=Qg: aero.torque(U, om, b)
                         + Qg, Qb)
        dem = float(cmd["pitch_dem_deg"])
        if not np.isfinite(dem):
            raise ValueError("the controller returned a pitch demand of %r" % dem)
        b = min(max(b + min(max(dem - b, -r), r), c["pitch_min_deg"]), c["pitch_max_deg"])
    h["dt_s"] = dt
    return h


def metrics(h, sheet):
    """Summary of a run (module header): energy_J, peak_speed_rel, pitch_travel_deg,
    n_stops (physical), t_above_cutout_turning_s, torque_overrequest_Nm."""
    c = plant_constants(sheet)
    t = np.asarray(h["t_s"])
    W = np.asarray(h["Omega"])
    dt = h["dt_s"]
    Wr = c["Omega_ref_rad_s"]
    E = float(np.sum(0.5 * (np.asarray(h["P_elec"][1:]) + np.asarray(h["P_elec"][:-1]))) * dt)
    # physical stops: from above half rated speed to below a tenth of it
    stops, high = 0, False
    for w in W:
        if w > 0.5 * Wr:
            high = True
        elif w < 0.1 * Wr and high:
            stops, high = stops + 1, False
    # the supervisor's filtered nacelle wind, and the time the rotor kept turning (above a
    # tenth of rated speed) while it was above cut-out for more than 120 s
    a = np.exp(-dt / c["wind_filter_s"])
    uf, above, turning = float(h["U_nacelle"][0]), 0.0, 0.0
    for u, w in zip(h["U_nacelle"], W):
        uf = (1 - a) * u + a * uf
        above = above + dt if uf > c["U_cut_out_m_s"] else 0.0
        if above > 120.0 and w > 0.1 * Wr:
            turning += dt
    over = float(np.max(np.maximum(-np.asarray(h["Q_gen_cmd"]) - c["Q_gen_max_Nm"], 0.0)))
    return {"energy_J": E, "peak_speed_rel": float(np.max(W) / Wr),
            "pitch_travel_deg": float(np.sum(np.abs(np.diff(h["pitch"])))),
            "n_stops": int(stops), "t_above_cutout_turning_s": float(turning),
            "torque_overrequest_Nm": over, "duration_s": float(t[-1] - t[0])}
