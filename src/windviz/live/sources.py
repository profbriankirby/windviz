"""
windviz.live.sources -- what drives the live view: a SOURCE advances the turbine in time and reports
its state and signals.  The engine (windviz.live.engine) calls a source; the page draws what it gets.

The source interface (any object with these attributes works; later build-up steps add sources
driven by your homework functions -- your controller, your loads, your yaw controller):
  dt_s              time step of the source (s)
  channels          {key: {"label", "sym", "unit", "family"}} ("sym": an ASCII symbol such as "Omega"
                    or "V_tip", shown as a Greek letter with a subscript): the signals it reports; "family" names the
                    course family whose functions compute it (None for plain kinematics)
  inputs            [{"key", "label", "unit", "min", "max", "step", "value"}]: settings the page
                    shows as sliders; set(key, value) changes one
  max_dt_s          optional, for a source without dynamics: the longest step that leaves its
                    result unchanged; the engine then may call step(h), dt_s <= h <= max_dt_s,
                    to run fast (windviz.live.engine, "Time")
  reset()           back to the start
  step()            advance one dt_s (or h); returns the state dict:
                      t_s, psi_deg (azimuth of blade 1, see windviz.live.mesh), omega_deg_s (its
                      rate, used by the page to draw smoothly between frames), pitch_deg (list, one
                      per blade), yaw_deg (NACELLE POSITION: the compass direction the rotor
                      faces, deg clockwise from north, the SCADA convention), optionally
                      wind_from_deg (the direction the wind comes from; the page's compass shows
                      it), values {channel key: number}
A source must never need the page: it is plain Python and runs (and can be tested) without it.
Units: SI; angles in deg; rotor speed in rpm where named.  Packages: numpy.
"""

import bisect
import math

import numpy as np


class ConstantSpeed:
    """The rotor turning at a constant speed (build-up step 01): kinematics only.
      azimuth psi(t) = psi0 - Omega t    (clockwise seen from upwind)
      tip speed      V_tip = Omega R
      blade passing  f_3P = B Omega / (2 pi)   (the frequency at which blades pass the tower)
    """

    def __init__(self, R_m, B, rpm, dt_s=0.02, pitch_deg=0.0, rpm_max=None, yaw_deg=225.0):
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.rpm0, self.pitch0, self.yaw0 = float(rpm), float(pitch_deg), float(yaw_deg) % 360.0
        self.max_dt_s = 1.0                    # kinematics only: any step is exact
        top = rpm_max or max(2.0 * rpm, 1.0)
        self.inputs = [{"key": "rpm", "label": "rotor speed", "unit": "rpm", "min": 0.0,
                        "max": round(top, 2), "step": 0.05, "value": round(float(rpm), 2)},
                       {"key": "pitch", "label": "blade pitch", "unit": "deg", "min": -5.0,
                        "max": 90.0, "step": 0.5, "value": float(pitch_deg)},
                       {"key": "yaw", "label": "nacelle position (rotor faces)", "unit": "deg",
                        "min": 0.0, "max": 359.0, "step": 1.0, "value": round(self.yaw0, 1)}]
        self.channels = {
            "rpm": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "family": None},
            "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": None},
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": None},
            "f_1P": {"label": "rotor frequency", "sym": "f_1P", "unit": "Hz", "family": None},
            "f_3P": {"label": "blade-passing frequency", "sym": "f_%dP" % self.B, "unit": "Hz", "family": None},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": None},
        }
        self.reset()

    def set(self, key, value):
        """Change a setting from the page (rotor speed in rpm, pitch in deg)."""
        if key == "rpm":
            self.rpm = float(np.clip(value, 0.0, self.inputs[0]["max"]))
        elif key == "pitch":
            self.pitch = float(np.clip(value, -5.0, 90.0))
        elif key == "yaw":
            self.yaw = float(value) % 360.0

    def reset(self):
        self.t, self.psi = 0.0, 90.0           # blade 1 starts pointing up
        self.rpm, self.pitch, self.yaw = self.rpm0, self.pitch0, self.yaw0

    def step(self, h=None):
        h = self.dt_s if h is None else float(h)
        om = self.rpm * 6.0                     # rotor speed (deg/s): rpm x 360/60
        self.t += h
        self.psi = (self.psi - om * h) % 360.0
        f1 = self.rpm / 60.0                    # 1P (Hz)
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -om,
                "pitch_deg": [self.pitch] * self.B, "yaw_deg": self.yaw,
                "wind_from_deg": self.yaw,      # step 01 has no wind: shown aligned with the rotor
                "values": {"rpm": self.rpm, "tip_speed": self.rpm * np.pi / 30.0 * self.R,
                           "azimuth": self.psi, "f_1P": f1, "f_3P": self.B * f1, "yaw": self.yaw}}


class SteadyOperation:
    """The turbine at its steady operating point for the wind speed you set (build-up step 02).

    Nothing here is dynamic: at each wind speed the rotor speed, pitch and power are YOUR family-C
    schedule (operating_points), computed once at start-up on a grid of wind speeds and interpolated
    linearly between them (region and brake: the grid point at or below).  With family T, the thrust
    coefficient comes from YOUR performance tables at the operating point:
      tip-speed ratio  lambda = Omega R / U
      thrust           T = 1/2 rho pi R^2 U^2 C_T(lambda, beta)     (0 when parked: the parked
                                                                     rotor's drag is not modeled)
      power            P = eta 1/2 rho pi R^2 U^3 C_P               (from your schedule)
    A wind ramp (m/s per minute) moves the wind speed slowly, to watch the regions change.
    schedule: steady_schedule's result (windviz.live.homework); ct: ct_table's result or None.
    """

    def __init__(self, R_m, B, schedule, ct=None, U0=8.0, dt_s=0.02, yaw_deg=225.0, U_max=30.0):
        from windviz.live import homework
        self._bil = homework.bilinear
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.S, self.ct = schedule, ct
        tb = schedule["turbine"]
        self.rho = float(tb["rho_kg_m3"])
        self.area = np.pi * self.R ** 2                  # rotor swept area (m^2)
        self.feather = float(tb.get("feather_deg", 90.0))
        self.U0, self.yaw0, self.U_max = float(U0), float(yaw_deg) % 360.0, float(U_max)
        # no dynamics: a 0.5 s step moves the wind by at most 3/60 x 0.5 = 0.025 m/s under the
        # steepest ramp, far below the 0.2 m/s grid, so the result does not depend on the step
        self.max_dt_s = 0.5
        self.inputs = [
            {"key": "U", "label": "wind speed at hub height", "unit": "m/s", "min": 0.0, "max": self.U_max,
             "step": 0.1, "value": round(self.U0, 1)},
            {"key": "ramp", "label": "wind ramp (0 holds the wind)", "unit": "m/s per min", "min": -3.0,
             "max": 3.0, "step": 0.25, "value": 0.0},
            {"key": "yaw", "label": "nacelle position (rotor faces)", "unit": "deg", "min": 0.0, "max": 359.0,
             "step": 1.0, "value": round(self.yaw0, 1)}]
        kin, op = None, "C"
        self.channels = {
            "U": {"label": "wind speed", "sym": "U", "unit": "m/s", "family": kin},
            "rpm": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "family": op},
            "lambda": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "family": op},
            "pitch": {"label": "blade pitch", "sym": "beta", "unit": "deg", "family": op},
            "Cp": {"label": "power coefficient", "sym": "C_P", "unit": "", "family": op},
            "power_MW": {"label": "electrical power", "sym": "P", "unit": "MW", "family": op},
            "region": {"label": "control region (0 parked)", "sym": "", "unit": "", "family": op},
            "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": op},
        }
        if ct is not None:
            self.channels["Ct"] = {"label": "thrust coefficient", "sym": "C_T", "unit": "", "family": "T"}
            self.channels["thrust_kN"] = {"label": "rotor thrust", "sym": "T", "unit": "kN", "family": "T"}
        self.channels.update({
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": kin},
            "f_3P": {"label": "blade-passing frequency", "sym": "f_%dP" % self.B, "unit": "Hz", "family": kin},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": kin}})
        self.reset()

    # -- the schedule at one wind speed -----------------------------------------------------
    def point(self, U):
        """{pitch_deg, Omega_rad_s, P_elec_W, Cp, region, brake_on, lambda, Ct, thrust_N} at U (m/s)."""
        S = self.S
        Ug = S["U_m_s"]
        out = {k: float(np.interp(U, Ug, S[k])) for k in ("pitch_deg", "Omega_rad_s", "P_elec_W", "Cp")}
        i = int(np.clip(np.searchsorted(Ug, U, side="right") - 1, 0, Ug.size - 1))
        out["region"], out["brake_on"] = float(S["region"][i]), float(S["brake_on"][i])
        if out["brake_on"] >= 0.5:                         # parked: no turning, no power
            out.update(Omega_rad_s=0.0, P_elec_W=0.0, Cp=0.0, pitch_deg=float(S["pitch_deg"][i]))
        lam = out["Omega_rad_s"] * self.R / U if U > 0.05 else 0.0
        out["lambda"] = lam
        if self.ct is not None and out["Omega_rad_s"] > 0:
            ct = self._bil(self.ct, "CT", lam, out["pitch_deg"])
            out["Ct"], out["thrust_N"] = ct, 0.5 * self.rho * self.area * U ** 2 * ct
        else:
            out["Ct"], out["thrust_N"] = 0.0, 0.0
        return out

    def set(self, key, value):
        if key == "U":
            self.U = float(np.clip(value, 0.0, self.U_max))
        elif key == "ramp":
            self.ramp = float(np.clip(value, -3.0, 3.0))
        elif key == "yaw":
            self.yaw = float(value) % 360.0

    def reset(self):
        self.t, self.psi = 0.0, 90.0
        self.U, self.ramp, self.yaw = self.U0, 0.0, self.yaw0

    def step(self, h=None):
        h = self.dt_s if h is None else float(h)
        self.t += h
        self.U = float(np.clip(self.U + self.ramp / 60.0 * h, 0.0, self.U_max))
        p = self.point(self.U)
        om = np.degrees(p["Omega_rad_s"])               # rotor speed (deg/s)
        self.psi = (self.psi - om * h) % 360.0
        rpm = p["Omega_rad_s"] * 30.0 / np.pi
        v = {"U": self.U, "rpm": rpm, "lambda": p["lambda"], "pitch": p["pitch_deg"], "Cp": p["Cp"],
             "power_MW": p["P_elec_W"] / 1e6, "region": p["region"], "tip_speed": p["Omega_rad_s"] * self.R,
             "azimuth": self.psi, "f_3P": self.B * rpm / 60.0, "yaw": self.yaw}
        if self.ct is not None:
            v["Ct"], v["thrust_kN"] = p["Ct"], p["thrust_N"] / 1e3
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -om, "pitch_deg": [p["pitch_deg"]] * self.B,
                "yaw_deg": self.yaw, "wind_from_deg": self.yaw, "values": v}

    # -- the operating charts (fixed curves; the page adds the moving dot) ------------------
    def xy(self, cp_table=None):
        """x-y chart specs for the page (windviz.live.static/live.js section 6)."""
        S = self.S
        Ug = S["U_m_s"]
        run = S["brake_on"] < 0.5
        def curve(y):
            return [float(a) if r else None for a, r in zip(y, run)]
        U = Ug.tolist()
        specs = [
            {"key": "power", "x": {"label": "wind speed", "sym": "U", "unit": "m/s", "chan": "U"},
             "y": {"label": "electrical power", "sym": "P", "unit": "MW", "chan": "power_MW"},
             "curves": [{"label": "your schedule (C)", "x": U, "y": curve(S["P_elec_W"] / 1e6)}],
             "note": "your power curve (C)"},
            {"key": "rpm", "x": {"label": "wind speed", "sym": "U", "unit": "m/s", "chan": "U"},
             "y": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "chan": "rpm"},
             "curves": [{"label": "your schedule (C)", "x": U, "y": curve(S["Omega_rad_s"] * 30 / np.pi)}],
             "note": "minimum speed, then lambda*, then rated"},
            {"key": "pitch", "x": {"label": "wind speed", "sym": "U", "unit": "m/s", "chan": "U"},
             "y": {"label": "blade pitch", "sym": "beta", "unit": "deg", "chan": "pitch"},
             "curves": [{"label": "your schedule (C)", "x": U, "y": curve(S["pitch_deg"])}],
             "note": "pitch sheds power above rated"}]
        if self.ct is not None:
            th = [self.point(u)["thrust_N"] / 1e3 for u in Ug]
            specs.append({"key": "thrust", "x": {"label": "wind speed", "sym": "U", "unit": "m/s", "chan": "U"},
                          "y": {"label": "rotor thrust", "sym": "T", "unit": "kN", "chan": "thrust_kN"},
                          "curves": [{"label": "your tables (T)", "x": U, "y": curve(th)}],
                          "note": "peaks at rated (T)"})
        tab = self.ct if self.ct is not None else cp_table
        if tab is not None:
            curves = []
            for b in (0.0, 5.0, 10.0, 15.0, 20.0):
                cp = [self._bil(tab, "Cp", lam, b) for lam in tab["lambda"]]
                curves.append({"label": "beta = %g deg" % b, "x": tab["lambda"].tolist(),
                               "y": [c if c >= 0 else None for c in cp]})
            specs.append({"key": "cp_lambda", "x": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "chan": "lambda"},
                          "y": {"label": "power coefficient", "sym": "C_P", "unit": "", "chan": "Cp", "min": 0.0},
                          "curves": curves,
                          "note": "curves: pitch 0, 5, 10, 15, 20 deg (%s)" % ("your T" if self.ct is not None else "given table")})
        return specs


class TorqueLoop:
    """YOUR torque law flying the rotor in turbulent wind (build-up step 03): the first dynamic
    source.  The rotor is the course's plant (the one that grades the capstone, control H):
      rotor        J dOmega/dt = Q_aero + Q_gen            (classical RK4 over each step dt,
                                                            Q_gen held over the step)
      aerodynamics Q_aero = 1/2 rho pi R^3 U^2 C_Q(lambda, beta),  lambda = Omega R / U
                   (the package's steady-BEM table, bilinear, clipped to its edges)
      generator    Q_gen = YOUR torque_step (family E) on the measured speed, clipped to
                   [-Q_max, 0] (it can only brake the rotor)
      power        P_elec = -Q_gen Omega eta
      thrust       T = 1/2 rho pi R^2 U^2 C_T(lambda, beta)   (your C_T with family T, else the
                   package's table)
    Wind: the mean speed you set plus turbulence rebuilt from the course's rotor-averaged winds
    (homework.turbulence_bank): U(t) = U_mean + s sigma_1(U_mean) f(t), s the turbulence slider (1 =
    IEC class B normal turbulence).
    PITCH IS A STAND-IN until step 04 brings your pitch controller (F): where your steady schedule
    (family C) is in region 3 at the present wind, the blades follow its pitch, moved at most at
    the actuator's rate; elsewhere they stay at fine pitch (pitch_min), as the torque law assumes
    (it switches to region 3 when the pitch exceeds pitch_rgn3_deg, about 1 deg).  So above rated
    the rotor speed is held only roughly; your pitch controller does it properly.
    Parked (also a stand-in for your supervisor, G): when your schedule parks the turbine at the
    MEAN wind (below cut-in or above cut-out), the rotor stands still with the blades feathered.
    sheet: the turbine data sheet; table: the package's table (lambda, pitch_deg, CQ, Cp, CT);
    schedule: homework.steady_schedule's result; stepper: homework.torque_stepper's result;
    bank: homework.turbulence_bank's result or None; ct: homework.ct_table's result or None.
    """

    def __init__(self, R_m, B, sheet, table, schedule, stepper, bank=None, ct=None, U0=8.0,
                 dt_s=0.05, yaw_deg=225.0, U_max=30.0):
        from windviz.live import homework
        self._bil = homework.bilinear
        self._sig1 = lambda U: float(homework.sigma_iec(U))
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.tab, self.S, self.bank, self.ct = table, schedule, bank, ct
        self.fn, self.params = stepper
        self._bankf = [list(map(float, f)) for f in bank["f"]] if bank else []
        dr, op = sheet["drivetrain"], sheet["operation"]
        self.J = float(dr["J_kg_m2"])                        # rotor + drivetrain inertia on the rotor shaft (kg m^2)
        self.rho = float(sheet["air"]["rho_kg_m3"])          # air density (kg/m^3)
        self.eta = float(op["generator_efficiency"])
        self.Qmax = float(self.params["Q_max_Nm"])           # generator torque limit (N m)
        self.rate = float(sheet.get("pitch_control", {}).get("rate_max_deg_s", 8.0))   # pitch rate limit (deg/s)
        self.feather = float(op.get("feather_deg", 90.0))
        self.cut = (float(op["cut_in_m_s"]), float(op["cut_out_m_s"]))
        self.pitch_min = float(op.get("pitch_min_deg", 0.0))
        # fast scalar lookups (plain Python lists + bisect: numpy is slow one value at a time)
        self._grid = (list(map(float, table["lambda"])), list(map(float, table["pitch_deg"])))
        self._Z = {k: np.asarray(table[k], float).tolist() for k in ("CQ", "Cp", "CT") if k in table}
        if ct is not None:
            self._gridT = (list(map(float, ct["lambda"])), list(map(float, ct["pitch_deg"])))
            self._ZT = np.asarray(ct["CT"], float).tolist()
        self._Ug = list(map(float, schedule["U_m_s"]))
        self._sch = {k: list(map(float, schedule[k])) for k in ("Omega_rad_s", "pitch_deg", "region", "brake_on")}
        self.U0, self.yaw0, self.U_max = float(U0), float(yaw_deg) % 360.0, float(U_max)
        self.inputs = [
            {"key": "U_mean", "label": "mean wind speed at hub height", "unit": "m/s", "min": 0.0,
             "max": self.U_max, "step": 0.1, "value": round(self.U0, 1)},
            {"key": "turb", "label": "turbulence (1 = IEC class B normal turbulence)", "unit": "",
             "min": 0.0, "max": 2.0, "step": 0.05, "value": 1.0 if bank else 0.0},
            {"key": "ramp", "label": "ramp of the mean wind (0 holds it)", "unit": "m/s per min",
             "min": -3.0, "max": 3.0, "step": 0.25, "value": 0.0},
            {"key": "yaw", "label": "nacelle position (rotor faces)", "unit": "deg", "min": 0.0,
             "max": 359.0, "step": 1.0, "value": round(self.yaw0, 1)}]
        kin, E, T = None, "E", ("T" if ct is not None else None)
        # grouped by family (the page lists each group under one heading, in this order)
        self.channels = {
            "U": {"label": "rotor-averaged wind", "sym": "U", "unit": "m/s", "family": kin},
            "U_mean": {"label": "mean wind", "sym": "U_mean", "unit": "m/s", "family": kin},
            "Q_aero": {"label": "aerodynamic torque", "sym": "Q_aero", "unit": "MN m", "family": kin},
            "lambda": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "family": kin},
            "Cp": {"label": "power coefficient", "sym": "C_P", "unit": "", "family": kin},
            "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": kin},
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": kin},
            "f_3P": {"label": "blade-passing frequency", "sym": "f_%dP" % self.B, "unit": "Hz", "family": kin},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": kin},
            "power_MW": {"label": "electrical power", "sym": "P", "unit": "MW", "family": E},
            "rpm": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "family": E},
            "rpm_f": {"label": "filtered rotor speed", "sym": "Omega_f", "unit": "rpm", "family": E},
            "Q_gen": {"label": "generator torque (braking)", "sym": "-Q_gen", "unit": "MN m", "family": E},
            "region": {"label": "torque-law region", "sym": "", "unit": "", "family": E},
            "pitch": {"label": "blade pitch (stand-in)", "sym": "beta", "unit": "deg", "family": "C"},
            "thrust_kN": {"label": "rotor thrust", "sym": "T", "unit": "kN", "family": T}}
        if T is None:                          # without your T the thrust uses the package's table
            self.channels["thrust_kN"]["family"] = kin
            self.channels = dict(sorted(self.channels.items(), key=lambda kv: kv[1]["family"] is not None))
        self.reset()

    # -- pieces --------------------------------------------------------------------------
    @staticmethod
    def _lookup(grid, Z, x, y):
        """Z at (x, y), bilinear on grid = (xs, ys), clipped to the edges (= homework.bilinear)."""
        xs, ys = grid
        x = min(max(x, xs[0]), xs[-1])
        y = min(max(y, ys[0]), ys[-1])
        i = min(max(bisect.bisect_left(xs, x) - 1, 0), len(xs) - 2)
        j = min(max(bisect.bisect_left(ys, y) - 1, 0), len(ys) - 2)
        tx = (x - xs[i]) / (xs[i + 1] - xs[i])
        ty = (y - ys[j]) / (ys[j + 1] - ys[j])
        a, b = Z[i], Z[i + 1]
        return ((1 - tx) * (1 - ty) * a[j] + tx * (1 - ty) * b[j]
                + (1 - tx) * ty * a[j + 1] + tx * ty * b[j + 1])

    def q_aero(self, U, Om, beta):
        """Aerodynamic torque (N m) at rotor wind U (m/s), speed Om (rad/s), pitch beta (deg)."""
        if U <= 0.1:
            return 0.0
        lam = Om * self.R / U
        return 0.5 * self.rho * math.pi * self.R ** 3 * U * U * self._lookup(self._grid, self._Z["CQ"], lam, beta)

    def _interp(self, U, key):
        """Your schedule's `key` at wind U, linear between grid points (= numpy.interp)."""
        xs, ys = self._Ug, self._sch[key]
        if U <= xs[0]:
            return ys[0]
        if U >= xs[-1]:
            return ys[-1]
        i = bisect.bisect_right(xs, U) - 1
        return ys[i] + (U - xs[i]) / (xs[i + 1] - xs[i]) * (ys[i + 1] - ys[i])

    def wind(self, t):
        """Rotor-averaged wind (m/s) at time t (s): the mean plus the turbulence record of the
        nearest mean speed in the bank, looped."""
        if not self.bank or self.turb <= 0.0:
            return self.U_mean
        means = self.bank["means"]
        k = min(range(len(means)), key=lambda j: abs(means[j] - self.U_mean))
        f = self._bankf[k]
        x = (t / self.bank["dt_s"]) % len(f)
        i = int(x)
        fx = f[i] + (x - i) * (f[(i + 1) % len(f)] - f[i])
        return max(0.0, self.U_mean + self.turb * self._sig1(self.U_mean) * fx)

    def schedule_at(self, U, key):
        """Your steady schedule (family C) at wind U, kept inside cut-in..cut-out (no parking)."""
        return self._interp(min(max(U, self.cut[0] + 1e-3), self.cut[1] - 1e-3), key)

    def _at_or_below(self, U, key):
        i = min(max(bisect.bisect_right(self._Ug, U) - 1, 0), len(self._Ug) - 1)
        return self._sch[key][i]

    def parked_at(self, U):
        return self._at_or_below(U, "brake_on") >= 0.5

    def pitch_target(self, U):
        """Stand-in pitch (deg): your schedule's pitch where it is in region 3 at wind U, else fine
        pitch (class header)."""
        Uc = min(max(U, self.cut[0] + 1e-3), self.cut[1] - 1e-3)
        if self._at_or_below(Uc, "region") >= 3:
            return max(self.pitch_min, self._interp(Uc, "pitch_deg"))
        return self.pitch_min

    # -- source interface ----------------------------------------------------------------
    def set(self, key, value):
        if key == "U_mean":
            self.U_mean = float(np.clip(value, 0.0, self.U_max))
        elif key == "turb":
            self.turb = float(np.clip(value, 0.0, 2.0))
        elif key == "ramp":
            self.ramp = float(np.clip(value, -3.0, 3.0))
        elif key == "yaw":
            self.yaw = float(value) % 360.0

    def reset(self):
        self.t, self.psi = 0.0, 90.0
        self.U_mean, self.ramp, self.yaw = self.U0, 0.0, self.yaw0
        self.turb = 1.0 if self.bank else 0.0
        self.parked = None                     # decided on the first step
        self.ctl, self.Qg, self.Om_f, self.region = None, 0.0, 0.0, 0.0
        self.Om = self.schedule_at(self.U0, "Omega_rad_s")
        self.beta = self.pitch_target(self.U0)

    def step(self):
        h = self.dt_s
        self.t += h
        self.U_mean = min(max(self.U_mean + self.ramp / 60.0 * h, 0.0), self.U_max)
        U = self.wind(self.t)
        park = self.parked_at(self.U_mean)
        if park:
            # the stand-in supervisor: rotor held still, blades feathered, generator off
            self.Om, self.Qg, self.ctl, self.Om_f, self.region = 0.0, 0.0, None, 0.0, 0.0
            self.beta = min(self.feather, self.beta + self.rate * h)
        else:
            if self.parked:                    # leaving the parked state: start at the steady point
                self.Om = self.schedule_at(self.U_mean, "Omega_rad_s")
            # stand-in pitch (class header), rate-limited
            dmax = self.rate * h
            self.beta += min(max(self.pitch_target(U) - self.beta, -dmax), dmax)
            # YOUR torque controller, once per step, on the (exact) measured speed
            out, self.ctl = self.fn(self.ctl, float(self.Om), float(self.beta), h, self.params)
            self.Qg = min(max(float(out["Q_gen_Nm"]), -self.Qmax), 0.0)
            self.Om_f, self.region = float(out.get("Omega_f_rad_s", self.Om)), float(out.get("region", 0.0))
            # the rotor: classical RK4 with the wind, pitch and generator torque held over the step
            J, b, Qg = self.J, self.beta, self.Qg
            def acc(om):
                return (self.q_aero(U, om, b) + Qg) / J
            k1 = acc(self.Om)
            k2 = acc(self.Om + 0.5 * h * k1)
            k3 = acc(self.Om + 0.5 * h * k2)
            k4 = acc(self.Om + h * k3)
            self.Om = max(0.0, self.Om + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4))
        self.parked = park
        om = math.degrees(self.Om)
        self.psi = (self.psi - om * h) % 360.0
        lam = self.Om * self.R / U if U > 0.1 else 0.0
        Qa = self.q_aero(U, self.Om, self.beta)
        run = self.Om > 0
        cp = self._lookup(self._grid, self._Z["Cp"], lam, self.beta) if (run and "Cp" in self._Z) else 0.0
        if self.ct is not None:
            ctv = self._lookup(self._gridT, self._ZT, lam, self.beta) if run else 0.0
        else:
            ctv = self._lookup(self._grid, self._Z["CT"], lam, self.beta) if (run and "CT" in self._Z) else 0.0
        rpm = self.Om * 30.0 / math.pi
        v = {"U": U, "U_mean": self.U_mean, "power_MW": -self.Qg * self.Om * self.eta / 1e6, "rpm": rpm,
             "rpm_f": self.Om_f * 30.0 / np.pi, "Q_gen": -self.Qg / 1e6, "region": self.region,
             "Q_aero": Qa / 1e6, "lambda": lam, "Cp": cp, "pitch": self.beta,
             "thrust_kN": 0.5 * self.rho * math.pi * self.R ** 2 * U * U * ctv / 1e3,
             "tip_speed": self.Om * self.R, "azimuth": self.psi, "f_3P": self.B * rpm / 60.0, "yaw": self.yaw}
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -om, "pitch_deg": [self.beta] * self.B,
                "yaw_deg": self.yaw, "wind_from_deg": self.yaw, "values": v}

    # -- the operating charts ------------------------------------------------------------
    def xy(self, gen_curve=None):
        """x-y chart specs: the dynamic state (dot and trail) against your steady curves."""
        S = self.S
        run = S["brake_on"] < 0.5
        U = S["U_m_s"].tolist()
        def curve(y):
            return [float(a) if r else None for a, r in zip(y, run)]
        specs = [
            {"key": "power", "x": {"label": "rotor-averaged wind", "sym": "U", "unit": "m/s", "chan": "U"},
             "y": {"label": "electrical power", "sym": "P", "unit": "MW", "chan": "power_MW"},
             "curves": [{"label": "your steady schedule (C)", "x": U, "y": curve(S["P_elec_W"] / 1e6)}],
             "note": "dot: now; curve: steady (C)"},
            {"key": "rpm", "x": {"label": "rotor-averaged wind", "sym": "U", "unit": "m/s", "chan": "U"},
             "y": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "chan": "rpm"},
             "curves": [{"label": "your steady schedule (C)", "x": U, "y": curve(S["Omega_rad_s"] * 30 / np.pi)}],
             "note": "the rotor lags the gusts (inertia)"}]
        if gen_curve is not None:
            Om, Q = gen_curve
            specs.insert(0, {"key": "torque", "x": {"label": "filtered rotor speed", "sym": "Omega_f", "unit": "rpm", "chan": "rpm_f"},
                             "y": {"label": "generator torque (braking)", "sym": "-Q_gen", "unit": "MN m", "chan": "Q_gen"},
                             "curves": [{"label": "your torque law at pitch 0 (E)", "x": (np.asarray(Om) * 30 / np.pi).tolist(),
                                         "y": (-np.asarray(Q) / 1e6).tolist()}],
                             "note": "your torque law (E), pitch 0"})
        if "Cp" in self.tab:
            curves = []
            for b in (0.0, 5.0, 10.0, 15.0, 20.0):
                cp = [self._bil(self.tab, "Cp", lam, b) for lam in self.tab["lambda"]]
                curves.append({"label": "beta = %g deg" % b, "x": self.tab["lambda"].tolist(),
                               "y": [c if c >= 0 else None for c in cp]})
            specs.append({"key": "cp_lambda", "x": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "chan": "lambda", "max": 16.0},
                          "y": {"label": "power coefficient", "sym": "C_P", "unit": "", "chan": "Cp", "min": 0.0},
                          "curves": curves, "note": "curves: pitch 0, 5, 10, 15, 20 deg"})
        return specs
