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
