"""
windviz.live.sources -- what drives the live view: a SOURCE advances the turbine in time and reports
its state and signals.  The engine (windviz.live.engine) calls a source; the page draws what it gets.

The source interface (any object with these attributes works; later build-up steps add sources
driven by your homework functions -- your controller, your loads, your yaw controller):
  dt_s              time step of the source (s)
  channels          {key: {"label", "sym", "unit", "family"}} ("sym": an ASCII symbol such as "Omega"
                    or "V_tip", shown as a Greek letter with a subscript): the signals it reports; "family" names the
                    course family whose functions compute it (None for plain kinematics); a
                    DISCRETE state (a mode, a region, a switch) also gives "levels", its possible
                    values: the page then fixes the chart's scale to them, labels each on the
                    axis and draws the trace as steps; "max" (a fixed top of the scale, exceeded
                    only by the data) and "ref" ({"value", "label"}: a dotted reference line) are
                    optional
  groups            optional {name: {"label", "members": [keys], "names": [short names for the title]}}:
                    LINKED signals of one unit (e.g. the
                    torques on the rotor): each keeps its own row in the table, under its family,
                    but checking one checks them all and plots them together on one chart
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

# the control regions of the torque law (Jonkman et al. 2009, Sec. 7.4), and 0 for parked: the
# levels of every "region" chart, so its scale is the same in every step
REGION_LEVELS = [0, 1, 1.5, 2, 2.5, 3]


def induction_axial(CT):
    """Axial induction a from the rotor's thrust coefficient (momentum theory): CT = 4 a (1 - a), so
    a = (1 - sqrt(1 - CT)) / 2 for CT <= 0.96; above it Glauert's empirical branch as corrected by
    Buhl (2005, NREL/TP-500-36834) with F = 1: CT = 8/9 + (4 - 40/9) a + (50/9 - 4) a^2."""
    CT = max(0.0, float(CT))
    if CT <= 0.96:
        return 0.5 * (1.0 - math.sqrt(1.0 - CT))
    A, Bq, C = 50.0 / 9.0 - 4.0, 4.0 - 40.0 / 9.0, 8.0 / 9.0 - CT
    return (-Bq + math.sqrt(max(Bq * Bq - 4 * A * C, 0.0))) / (2 * A)


def section_state(src, U, Om, beta, CT):
    """The flow and loads at the inset's blade section (radius r = src.section["r_m"], twist
    src.section["twist_deg"]; set by live.make_source), from momentum theory with the rotor's
    present C_T -- an estimate with a uniform axial induction, NOT a BEM solution
    (Burton et al. 2011, Wind Energy Handbook, Sec. 3.2-3.5):
      a      from C_T (induction_axial);  a' = a (1 - a) / lambda_r^2, lambda_r = Omega r / U
             (the ideal rotor's tangential induction)
      flow   axial U (1 - a), tangential Omega r (1 + a'): relative speed U_rel, inflow angle
             phi = atan(U (1 - a) / (Omega r (1 + a'))), angle of attack alpha = phi - (twist + pitch)
      behind the rotor (absolute): axial U (1 - a), swirl 2 a' Omega r against the blade motion
      loads per blade per unit span:  Fn' = 4 pi rho U^2 a (1 - a) r / B   (along the wind)
                                      Ft' = 4 pi rho U Omega a' (1 - a) r^2 / B   (along the motion)
    Returns the values (m/s, deg, N/m) for the page; zeros when the rotor is stopped."""
    sec = getattr(src, "section", None)
    if not sec or U <= 0.1:
        return {}
    r = sec["r_m"]
    bem = getattr(src, "section_bem", None)
    if bem is not None:
        # YOUR BEM (family T bem_sections), tabulated at start-up (homework.section_tables)
        if Om <= 0:
            return {"a": 0.0, "a_t": 0.0, "W_sec": U, "phi_sec": 90.0, "alpha_sec": 90.0 - (sec["twist_deg"] + beta),
                    "swirl_sec": 0.0, "Fn_sec": 0.0, "Ft_sec": 0.0}
        lam = Om * src.R / U
        f = {q: TorqueLoop._lookup(bem["grid"], bem[q], lam, beta) for q in ("a", "ap", "alpha_deg", "fn", "ft")}
        a, ap = f["a"], f["ap"]
        ua, ut = U * (1 - a), Om * r * (1 + ap)
        return {"a": a, "a_t": ap, "W_sec": math.hypot(ua, ut), "phi_sec": math.degrees(math.atan2(ua, ut)),
                "alpha_sec": f["alpha_deg"], "swirl_sec": 2 * ap * Om * r,
                "Fn_sec": f["fn"] * U * U / 1e3, "Ft_sec": f["ft"] * U * U / 1e3}
    a = induction_axial(CT) if Om > 0 else 0.0
    lam_r = Om * r / U
    ap = a * (1 - a) / (lam_r * lam_r) if lam_r > 0.05 else 0.0
    ua, ut = U * (1 - a), Om * r * (1 + ap)
    phi = math.degrees(math.atan2(ua, ut))
    k = 4 * math.pi * src.rho / src.B
    return {"a": a, "a_t": ap, "W_sec": math.hypot(ua, ut), "phi_sec": phi,
            "alpha_sec": phi - (sec["twist_deg"] + beta), "swirl_sec": 2 * ap * Om * r,
            "Fn_sec": k * U * U * a * (1 - a) * r / 1e3, "Ft_sec": k * U * Om * ap * (1 - a) * r * r / 1e3}


SECTION_CHANNELS = {          # the section inset's values, listed with the plant (family None)
    "a": {"label": "axial induction (momentum, from C_T)", "sym": "a", "unit": "", "family": None},
    "a_t": {"label": "tangential induction at 2/3 R", "sym": "a'", "unit": "", "family": None},
    "W_sec": {"label": "relative speed at 2/3 R", "sym": "U_rel", "unit": "m/s", "family": None},
    "phi_sec": {"label": "inflow angle at 2/3 R", "sym": "phi", "unit": "deg", "family": None},
    "alpha_sec": {"label": "angle of attack at 2/3 R", "sym": "alpha", "unit": "deg", "family": None},
    "swirl_sec": {"label": "wake swirl at 2/3 R", "sym": "2a'Omega r", "unit": "m/s", "family": None},
    "Fn_sec": {"label": "normal force per span at 2/3 R", "sym": "F_n'", "unit": "kN/m", "family": None},
    "Ft_sec": {"label": "tangential force per span at 2/3 R", "sym": "F_t'", "unit": "kN/m", "family": None}}


def add_section(src, bem=None):
    """Give a source the section inset (live.serve calls it with the scene's section): the
    channels above, and reference scales for the page from the design point (rated tip speed at r,
    and Fn' with a = 1/3 at the rated rotor speed and lambda*).  bem: homework.section_tables'
    result (YOUR family-T BEM at the section) or None (the momentum estimate)."""
    if not getattr(src, "section", None):
        return
    if bem is not None:
        src.section_bem = {"grid": (list(map(float, bem["lambda"])), list(map(float, bem["pitch_deg"]))),
                           **{q: np.asarray(bem[q], float).tolist() for q in ("a", "ap", "alpha_deg", "fn", "ft")}}
        src.section = dict(src.section, r_m=bem["r_m"])         # your rotor's section radius
    how = "your BEM, T" if bem is not None else "momentum, from C_T"
    fam = "T" if bem is not None else None
    # listed with the plant: right after the last signal without a family
    keys = list(src.channels)
    last = max([i for i, k in enumerate(keys) if src.channels[k]["family"] == fam], default=len(keys) - 1)
    new = {}
    for i, k in enumerate(keys):
        new[k] = src.channels[k]
        if i == last:
            new.update({k2: dict(c, family=fam, label=c["label"].replace("(momentum, from C_T)", "(" + how + ")"))
                        for k2, c in SECTION_CHANNELS.items() if k2 not in src.channels})
    src.channels = new
    r = src.section["r_m"]
    Om = (src.channels.get("rpm", {}).get("ref", {}).get("value", 10.0)) * math.pi / 30.0
    lam = src.channels.get("lambda", {}).get("ref", {}).get("value", 8.0)
    U = Om * src.R / lam
    src.section_refs = {"source": how, "V_ref_m_s": math.hypot(Om * r, U),
                        "F_ref_kN_m": 4 * math.pi * src.rho * U * U * (1 / 3) * (2 / 3) * r / src.B / 1e3}


def thrust_peak(src, S):
    """Peak of T = 1/2 rho pi R^2 U^2 C_T(lambda, beta) along a steady schedule S (N), with the
    source's C_T (your T, else the package's table); 0 if there is no C_T."""
    if src.ct is not None:
        grid, Z = src._gridT, src._ZT
    elif "CT" in src._Z:
        grid, Z = src._grid, src._Z["CT"]
    else:
        return 0.0
    best = 0.0
    for U, Om, b, brk in zip(S["U_m_s"], S["Omega_rad_s"], S["pitch_deg"], S["brake_on"]):
        if brk < 0.5 and U > 0.1:
            T = 0.5 * src.rho * math.pi * src.R ** 2 * U * U * src._lookup(grid, Z, Om * src.R / U, b)
            best = max(best, T)
    return best


def lam_star_schedule(S, R):
    """The design tip-speed ratio lambda* (where C_P peaks) from a family-C schedule:
    lambda = Omega R / U at the running point of highest C_P."""
    U, Om, cp = (np.asarray(S[k], float) for k in ("U_m_s", "Omega_rad_s", "Cp"))
    ok = (np.asarray(S["brake_on"]) < 0.5) & (U > 0.1)
    if not np.any(ok):
        return None
    k = int(np.argmax(np.where(ok, cp, -np.inf)))
    return float(Om[k] * R / U[k])


def lam_star_table(tab):
    """lambda* from a performance table: the tip-speed ratio of the highest C_P (any pitch)."""
    if tab is None or "Cp" not in tab:
        return None
    Cp = np.asarray(tab["Cp"], float)
    i, _ = np.unravel_index(int(np.argmax(Cp)), Cp.shape)
    return float(np.asarray(tab["lambda"], float)[i])


BETZ = 16.0 / 27.0                     # the Betz limit of C_P (Betz 1920; Burton et al. 2011, Sec. 3.2)


def mark_design(channels, lam_star=None, V_tip=None, rpm=None, P_MW=None, Q_MNm=None,
                U_max=None, thrust_kN=None, brake_MNm=None):
    """FIXED chart scales from the design values (the page draws each chart from 0 to "max", or
    further only if the signal goes higher; a dotted line marks "ref").  Fixed scales keep a
    trace's size meaningful from one moment, and one step, to the next:
      C_P 0-0.6 (dotted: Betz 16/27), C_T 0-1.2; power 0-1.2 rated (dotted: rated); rotor speed
      0-1.3 rated (dotted: rated; the 1.2 overspeed trip is in view); tip speed 0-1.2 rated;
      lambda 0-1.5 lambda* (dotted: lambda*; lambda exceeds lambda* at the minimum rotor speed);
      torques 0-1.2 the generator limit; brake 0-1.2 its capacity; thrust 0-1.2 its steady peak;
      pitch 0-90 deg; winds 0-U_max; angles 0-360 deg; frequencies 0-1.3 rated."""
    def scale(key, top, ref=None, label=None, place="title", tick=None):
        """place: where the reference's text goes -- "title" (appended to the chart title, the
        dotted line left bare) or "above" (just above the line, for a limit data never reach)."""
        if key in channels and top:
            c = dict(channels[key], max=float(top))
            if ref:
                c["ref"] = {"value": float(ref), "label": label % ref, "place": place}
            if tick:
                c["tick"] = float(tick)
            channels[key] = c

    def nice_fraction(v):
        """A round tick step that divides v (v/3, v/2, v/4 or v/5 whose mantissa is 1, 2, 2.5 or 5):
        15 MW -> 5 (ticks 5, 10, 15); 5 MW -> 2.5 (ticks 2.5, 5)."""
        for k in (3, 2, 4, 5):
            s = v / k
            m = s / 10 ** math.floor(math.log10(s))
            if any(abs(m - q) < 1e-6 for q in (1, 2, 2.5, 5, 10)):
                return s
        return None
    scale("Cp", 0.6, BETZ, "Betz limit %.3f", place="above")
    scale("Ct", 1.2)
    if lam_star:
        scale("lambda", 1.5 * lam_star, lam_star, "design value %.1f")
    if V_tip:
        scale("tip_speed", 1.2 * V_tip, V_tip, "rated %.1f m/s")
    if P_MW:
        scale("power_MW", 1.2 * P_MW, P_MW, "rated %g MW", tick=nice_fraction(P_MW))
    if rpm:
        scale("rpm", 1.3 * rpm, rpm, "rated %.2f rpm")
        scale("rpm_f", 1.3 * rpm, rpm, "rated %.2f rpm")
        for k, n in (("f_1P", 1), ("f_3P", 3)):
            scale(k, 1.3 * n * rpm / 60.0)
    if Q_MNm:
        scale("Q_gen", 1.2 * Q_MNm)
        scale("Q_aero", 1.2 * Q_MNm, Q_MNm, "generator limit %.2f MN m")
    if brake_MNm:
        scale("Q_brake", 1.2 * brake_MNm)
    if thrust_kN:
        scale("thrust_kN", 1.2 * thrust_kN)
    for k in ("pitch", "pitch_dem"):
        scale(k, 90.0)
    if U_max:
        for k in ("U", "U_mean", "U_nacelle"):
            scale(k, U_max)
    for k in ("azimuth", "yaw"):
        scale(k, 360.0)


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
                       {"key": "pitch", "label": "collective blade pitch", "unit": "deg", "min": -5.0,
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
        mark_design(self.channels, V_tip=self.rpm0 * np.pi / 30.0 * self.R, rpm=self.rpm0)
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
            "pitch": {"label": "collective blade pitch", "sym": "beta", "unit": "deg", "family": op},
            "Cp": {"label": "power coefficient", "sym": "C_P", "unit": "", "family": op},
            "power_MW": {"label": "electrical power", "sym": "P", "unit": "MW", "family": op},
            "region": {"label": "control region (0 parked)", "sym": "", "unit": "", "family": op,
                       "levels": REGION_LEVELS},
            "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": op},
        }
        if ct is not None:
            self.channels["Ct"] = {"label": "thrust coefficient", "sym": "C_T", "unit": "", "family": "T"}
            self.channels["thrust_kN"] = {"label": "rotor thrust", "sym": "T", "unit": "kN", "family": "T"}
        self.channels.update({
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": kin},
            "f_3P": {"label": "blade-passing frequency", "sym": "f_%dP" % self.B, "unit": "Hz", "family": kin},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": kin}})
        Om_max = float(np.max(schedule["Omega_rad_s"]))       # rated rotor speed of the schedule (rad/s)
        th = [self.point(u)["thrust_N"] for u in schedule["U_m_s"]] if ct is not None else [0.0]
        mark_design(self.channels, lam_star=lam_star_schedule(schedule, self.R), V_tip=Om_max * self.R,
                    rpm=Om_max * 30 / np.pi, P_MW=float(tb["rated_power_W"]) / 1e6, U_max=self.U_max,
                    thrust_kN=max(th) / 1e3)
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
        v.update(section_state(self, self.U, p["Omega_rad_s"], p["pitch_deg"], p["Ct"]))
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
             "y": {"label": "collective blade pitch", "sym": "beta", "unit": "deg", "chan": "pitch"},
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
            "region": {"label": "torque-law region (0 parked)", "sym": "", "unit": "", "family": E,
                       "levels": REGION_LEVELS},
            "pitch": {"label": "collective blade pitch (stand-in)", "sym": "beta", "unit": "deg", "family": "C"},
            "pitch_dem": {"label": "collective pitch demand (stand-in target)", "sym": "beta_dem", "unit": "deg", "family": "C"},
            "thrust_kN": {"label": "rotor thrust", "sym": "T", "unit": "kN", "family": T}}
        if T is None:                          # without your T the thrust uses the package's table
            self.channels["thrust_kN"]["family"] = kin
            self.channels = dict(sorted(self.channels.items(), key=lambda kv: kv[1]["family"] is not None))
        self.groups = {   # linked signals: one chart, one click (module header)
            "wind": {"label": "wind", "members": ["U_mean", "U"], "names": ["mean", "rotor-averaged"]},
            "torque": {"label": "torques", "members": ["Q_aero", "Q_gen"], "names": ["aerodynamic", "generator"]},
            "pitch": {"label": "collective pitch", "members": ["pitch", "pitch_dem"], "names": ["actual", "demand"]}}
        Om_r = float(self.params["Omega_rated_rad_s"])        # rated rotor speed of the law (rad/s)
        mark_design(self.channels, lam_star=lam_star_schedule(schedule, self.R), V_tip=Om_r * self.R,
                    rpm=Om_r * 30 / np.pi, P_MW=float(op["rated_power_W"]) / 1e6, Q_MNm=self.Qmax / 1e6,
                    U_max=self.U_max, thrust_kN=self.steady_thrust_peak() / 1e3)
        self.reset()

    # -- pieces --------------------------------------------------------------------------
    def steady_thrust_peak(self):
        """Peak rotor thrust (N) along your steady schedule (C), with your C_T (T) or the package's."""
        return thrust_peak(self, self.S)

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
        self.beta = self.dem = self.pitch_target(self.U0)

    def step(self):
        h = self.dt_s
        self.t += h
        self.U_mean = min(max(self.U_mean + self.ramp / 60.0 * h, 0.0), self.U_max)
        U = self.wind(self.t)
        park = self.parked_at(self.U_mean)
        if park:
            # the stand-in supervisor: rotor held still, blades feathered, generator off
            self.Om, self.Qg, self.ctl, self.Om_f, self.region = 0.0, 0.0, None, 0.0, 0.0
            self.dem = self.feather
            self.beta = min(self.feather, self.beta + self.rate * h)
        else:
            if self.parked:                    # leaving the parked state: start at the steady point
                self.Om = self.schedule_at(self.U_mean, "Omega_rad_s")
            # stand-in pitch (class header), rate-limited
            dmax = self.rate * h
            self.dem = self.pitch_target(U)
            self.beta += min(max(self.dem - self.beta, -dmax), dmax)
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
             "Q_aero": Qa / 1e6, "lambda": lam, "Cp": cp, "pitch": self.beta, "pitch_dem": self.dem,
             "thrust_kN": 0.5 * self.rho * math.pi * self.R ** 2 * U * U * ctv / 1e3,
             "tip_speed": self.Om * self.R, "azimuth": self.psi, "f_3P": self.B * rpm / 60.0, "yaw": self.yaw}
        v.update(section_state(self, U, self.Om, self.beta, ctv))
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


MODES = ("parked", "starting", "running", "stopping")     # the supervisor's modes (course plant)


class SupervisedTurbine:
    """YOUR whole controller (family H: your torque law E, pitch controller F and supervisor G
    inside controller_step) running the course's plant in turbulent wind (build-up step 04): the
    turbine starts parked and feathered with the brake on, and your supervisor starts it, runs it
    and stops it.  The plant is the one that grades the capstone (courseware.plant), step by step:
      measurements   t_s, dt_s, Omega_rad_s, pitch_deg (the actual pitch), U_m_s (the hub-point
                     wind at the nacelle, not the rotor average): exact, no noise
      generator      Q_gen = clip(command, -Q_max, 0);  P_elec = -Q_gen Omega eta
      brake          capacity ramps from 0 to Q_brake over brake_deploy_s from when it is applied;
                     Coulomb friction: holds the rotor at rest while the other torques are within
                     its capacity, else opposes the motion; stops the rotor at zero speed
      aerodynamics   Q_aero = 1/2 rho pi R^3 U^2 C_Q(lambda, beta) with the ROTOR-AVERAGED wind U
      rotor          J dOmega/dt = Q_aero + Q_gen + Q_brake (RK4, commands held over the step)
      pitch actuator beta moves toward the demand by at most rate_max dt, within [pitch_min,
                     pitch_max]
    Wind: U_mean + s sigma_1(U_mean) f(t) for both the rotor-averaged and the nacelle wind
    (homework.turbulence_bank).  The mean wind follows the slider at most at GLIDE_M_S2 (0.2 m/s
    per s: 8 -> 14 m/s in 30 s), as a change of the MEAN wind takes time; the gusts are the
    turbulence on top.  (At 1 m/s per s, every rise trips the IEA 15-MW on overspeed: its 2 deg/s
    pitch cannot keep up.)  A storm: set the
    mean above cut-out and watch your supervisor stop the turbine, then restart it when the wind
    falls below the restart speed.
    controller: homework.controller's result; table: the package's table (Cp, CQ, CT arrays);
    schedule: homework.steady_schedule's result or None (only for the chart curves).
    hook (build-up step 08, None before): an object with measure_speed(Omega) -> the rotor speed
    your controller is given (the notch filter of family R), and dbeta_deg, dQ_Nm, the active tower
    dampers' increments added to your controller's pitch demand and generator torque (the sum is
    clipped as your torque is: to [-Q_max, 0]), and rotor_wind(U) -> the wind the rotor works in,
    relative to the moving tower top, U - phi_hub v_fa (family R's plant: the aerodynamic damping of
    the fore-aft mode then comes out of the thrust, and the rotor speed feels the tower rocking).
    The reported U stays the free wind.
    """

    GLIDE_M_S2 = 0.2                                         # fastest change of the mean wind (m/s per s)

    def __init__(self, R_m, B, sheet, table, controller, bank=None, ct=None, schedule=None,
                 U0=8.0, dt_s=0.05, yaw_deg=225.0, U_max=35.0, region_fn=None):
        from windviz.live import homework
        self._sig1 = lambda U: float(homework.sigma_iec(U))
        self._lookup = TorqueLoop._lookup
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.tab, self.bank, self.ct, self.S = table, bank, ct, schedule
        self.fn, self.params = controller
        # region_fn(Omega, beta) -> your torque law's region (family E) at the present speed and
        # pitch; your controller reports only its mode, so this is shown beside it (None: not shown)
        self.region_fn = region_fn
        self.hook = None                                     # step 08's tower dampers (class docstring)
        # step 09's yaw (windviz.live.yaw sets them): the direction the wind comes from (deg; None:
        # straight into the rotor) and your cos^p exponents (p power, q thrust) of the yaw loss
        self.wind_from, self.yaw_pq = None, None
        dr, op, sup = sheet["drivetrain"], sheet["operation"], sheet.get("supervisor", {})
        self.supervisor = dict(sup)                          # the sheet's supervisor data (for notes)
        self.J = float(dr["J_kg_m2"])                        # rotor + drivetrain inertia (kg m^2)
        self.Qbrake = float(dr["brake_torque_Nm"])           # brake capacity on the rotor shaft (N m)
        self.t_deploy = float(dr["brake_deploy_s"])          # brake deploy time (s)
        self.rho = float(sheet["air"]["rho_kg_m3"])
        self.eta = float(op["generator_efficiency"])
        self.Qmax = float(sheet["torque_law"]["Q_max_Nm"])
        self.rate = float(sheet["pitch_control"]["rate_max_deg_s"])
        self.pmin, self.pmax = float(op["pitch_min_deg"]), float(op["pitch_max_deg"])
        self.feather = float(op["feather_deg"])
        self.Om_ref = float(op["rotor_speed_ref_rad_s"])
        self.cut_out = float(sup.get("U_cut_out_m_s", op["cut_out_m_s"]))
        self._grid = (list(map(float, table["lambda"])), list(map(float, table["pitch_deg"])))
        self._Z = {k: np.asarray(table[k], float).tolist() for k in ("CQ", "Cp", "CT") if k in table}
        if ct is not None:
            self._gridT = (list(map(float, ct["lambda"])), list(map(float, ct["pitch_deg"])))
            self._ZT = np.asarray(ct["CT"], float).tolist()
        self._f = [list(map(float, f)) for f in bank["f"]] if bank else []
        self._fn = [list(map(float, f)) for f in bank.get("f_nacelle", bank["f"])] if bank else []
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
        kin, H, T = None, "H", ("T" if ct is not None else None)
        self.channels = {
            "U": {"label": "rotor-averaged wind", "sym": "U", "unit": "m/s", "family": kin},
            "U_nacelle": {"label": "nacelle wind (measured)", "sym": "U_nac", "unit": "m/s", "family": kin},
            "U_mean": {"label": "mean wind", "sym": "U_mean", "unit": "m/s", "family": kin},
            "Q_aero": {"label": "aerodynamic torque", "sym": "Q_aero", "unit": "MN m", "family": kin},
            "lambda": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "family": kin},
            "Cp": {"label": "power coefficient", "sym": "C_P", "unit": "", "family": kin},
            "Q_brake": {"label": "brake torque", "sym": "Q_brake", "unit": "MN m", "family": kin},
            "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": kin},
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": kin},
            "f_3P": {"label": "blade-passing frequency", "sym": "f_%dP" % self.B, "unit": "Hz", "family": kin},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": kin},
            "power_MW": {"label": "electrical power", "sym": "P", "unit": "MW", "family": H},
            "rpm": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "family": H},
            "pitch": {"label": "collective blade pitch", "sym": "beta", "unit": "deg", "family": H},
            "pitch_dem": {"label": "collective pitch demand", "sym": "beta_dem", "unit": "deg", "family": H},
            "Q_gen": {"label": "generator torque (braking)", "sym": "-Q_gen", "unit": "MN m", "family": H},
            "mode": {"label": "supervisor mode (0 parked, 1 starting, 2 running, 3 stopping)", "sym": "", "unit": "",
                     "family": H, "levels": [0, 1, 2, 3]},
            "brake_on": {"label": "brake applied (1 on)", "sym": "", "unit": "", "family": H, "levels": [0, 1]},
            "region": {"label": "torque-law region (your E at the present speed and pitch; 0 parked)", "sym": "",
                       "unit": "", "family": "E", "levels": REGION_LEVELS},
            "thrust_kN": {"label": "rotor thrust", "sym": "T", "unit": "kN", "family": T}}
        if T is None:
            self.channels = dict(sorted(self.channels.items(), key=lambda kv: kv[1]["family"] is not None))
        self.groups = {   # linked signals: one chart, one click (module header)
            "wind": {"label": "wind", "members": ["U_mean", "U", "U_nacelle"], "names": ["mean", "rotor-averaged", "nacelle"]},
            "torque": {"label": "torques", "members": ["Q_aero", "Q_gen", "Q_brake"], "names": ["aerodynamic", "generator", "brake"]},
            "pitch": {"label": "collective pitch", "members": ["pitch", "pitch_dem"], "names": ["actual", "demand"]},
            # one drawn as a line, the other as dots: both stay visible where they overlap
            "control": {"label": "control", "members": ["mode", "region"], "names": ["supervisor mode", "torque-law region"],
                        "dots": ["region"]}}
        if region_fn is None:
            del self.channels["region"]
        mark_design(self.channels, lam_star=lam_star_table(table), V_tip=self.Om_ref * self.R,
                    rpm=self.Om_ref * 30 / np.pi, P_MW=float(op["rated_power_W"]) / 1e6, Q_MNm=self.Qmax / 1e6,
                    U_max=self.U_max, brake_MNm=self.Qbrake / 1e6, thrust_kN=self.steady_thrust_peak() / 1e3)
        self.reset()

    def steady_thrust_peak(self):
        """Peak rotor thrust (N) along your steady schedule (C) if it passes, else 0 (auto scale)."""
        return thrust_peak(self, self.S) if self.S is not None else 0.0

    def warm_up(self, settle_s=60.0, max_s=900.0):
        """Run YOUR controller through its start-up at full speed (no page), from parked to
        running: until the generator has been producing power for settle_s seconds (or max_s in
        all).  The view then opens on a running turbine; reset() still returns to parked.
        Returns the simulated time (s) the start took (None if the turbine never produced)."""
        on = None
        while self.t < max_s:
            v = self.step()["values"]
            if v["power_MW"] > 0.0 and on is None:
                on = self.t
            elif v["power_MW"] <= 0.0:
                on = None
            if on is not None and self.t - on >= settle_s:
                return on
        return on

    def _winds(self, t):
        """(rotor-averaged, nacelle) wind (m/s) at time t (s)."""
        if not self._f or self.turb <= 0.0:
            return self.U_mean, self.U_mean
        means = self.bank["means"]
        k = min(range(len(means)), key=lambda j: abs(means[j] - self.U_mean))
        s = self.turb * self._sig1(self.U_mean)
        out = []
        for f in (self._f[k], self._fn[k]):
            x = (t / self.bank["dt_s"]) % len(f)
            i = int(x)
            out.append(max(0.0, self.U_mean + s * (f[i] + (x - i) * (f[(i + 1) % len(f)] - f[i]))))
        return out[0], out[1]

    def q_aero(self, U, Om, beta):
        if U <= 0.1:
            return 0.0
        return 0.5 * self.rho * math.pi * self.R ** 3 * U * U * self._lookup(self._grid, self._Z["CQ"], Om * self.R / U, beta)

    def set(self, key, value):
        if key == "U_mean":
            self.U_target = float(np.clip(value, 0.0, self.U_max))
        elif key == "turb":
            self.turb = float(np.clip(value, 0.0, 2.0))
        elif key == "ramp":
            self.ramp = float(np.clip(value, -3.0, 3.0))
        elif key == "yaw":
            self.yaw = float(value) % 360.0

    def defaults(self, U0=None, turb=None):
        """New starting values for the mean wind (m/s) and the turbulence scale (also what the
        page's Reset returns to); applies them now (reset)."""
        if U0 is not None:
            self.U0 = float(np.clip(U0, 0.0, self.U_max))
            self.inputs[0]["value"] = round(self.U0, 1)
        if turb is not None and self.bank:
            self.turb0 = float(np.clip(turb, 0.0, 2.0))
            self.inputs[1]["value"] = self.turb0
        self.reset()

    def rated_speed_wind(self):
        """The wind speed (m/s) at which your steady schedule (C) first reaches its rated rotor
        speed (where region 2 ends), or None without a schedule."""
        if self.S is None:
            return None
        Om, U = np.asarray(self.S["Omega_rad_s"], float), np.asarray(self.S["U_m_s"], float)
        run = np.asarray(self.S["brake_on"]) < 0.5
        k = np.flatnonzero(run & (Om >= 0.999 * Om[run].max()))
        return float(U[k[0]]) if k.size else None

    def reset(self):
        """Parked and feathered, brake fully applied (as the course plant starts a run)."""
        self.t, self.psi = 0.0, 90.0
        self.U_mean, self.ramp, self.yaw = self.U0, 0.0, self.yaw0
        self.U_target = self.U0
        self.turb = getattr(self, "turb0", 1.0) if self.bank else 0.0
        self.Om, self.beta, self.ctl = 0.0, self.feather, None
        self.t_brake = -1e9
        self.Qg = self.Qb = 0.0
        self.mode, self.brake, self.dem = 0.0, True, self.feather

    def step(self):
        h, t = self.dt_s, self.t
        U, Un = self._winds(t)
        hk = self.hook
        Uf = U                                               # the free rotor-averaged wind (m/s)
        if hk is not None and hasattr(hk, "rotor_wind"):     # step 08: the rotor works in the wind
            U = hk.rotor_wind(U)                             # relative to the moving tower top
        # step 09: yaw error e = wrap(wind_from - nacelle position).  The rotor works in
        # U_eff = U cos^(p/3) e, so P ~ U_eff^3 falls as cos^p e below rated; the thrust is scaled by
        # cos^(q - 2p/3) e on top of U_eff^2, so it falls as cos^q e (family U's cos^p model)
        tf = 1.0
        if self.wind_from is not None and self.yaw_pq is not None:
            p_, q_ = self.yaw_pq
            c = max(math.cos(math.radians((self.wind_from - self.yaw + 180.0) % 360.0 - 180.0)), 0.0)
            U = U * c ** (p_ / 3.0)
            tf = c ** (q_ - 2.0 * p_ / 3.0) if c > 1e-6 else 0.0
        # YOUR controller, once per step, on the exact measurements
        Om_meas = self.Om if hk is None else hk.measure_speed(self.Om)
        cmd, self.ctl = self.fn(self.ctl, {"t_s": t, "dt_s": h, "Omega_rad_s": Om_meas,
                                           "pitch_deg": self.beta, "U_m_s": Un}, self.params)
        dQ, db = (0.0, 0.0) if hk is None else (hk.dQ_Nm, hk.dbeta_deg)
        self.Qg = min(max(float(cmd["Q_gen_Nm"]) + dQ, -self.Qmax), 0.0)
        self.dem = float(cmd["pitch_dem_deg"]) + db
        if not math.isfinite(self.dem):
            raise ValueError("your controller returned a pitch demand of %r" % self.dem)
        brake = bool(cmd.get("brake_on", False))
        if brake and self.t_brake is None:
            self.t_brake = t
        elif not brake:
            self.t_brake = None
        if self.t_brake is None:
            Qb = 0.0
        elif self.t_deploy <= 0:
            Qb = self.Qbrake
        else:
            Qb = self.Qbrake * min(1.0, max(0.0, (t + h / 2 - self.t_brake) / self.t_deploy))
        m = cmd.get("mode", -1)
        self.mode = float(MODES.index(m)) if isinstance(m, str) and m in MODES else float(m)
        self.brake, self.Qb = brake, Qb
        # the rotor (RK4) with the brake as Coulomb friction (courseware.plant._rotor_step)
        Om, J, b, Qg = self.Om, self.J, self.beta, self.Qg
        if Qb > 0 and Om == 0.0:
            Q0 = self.q_aero(U, 0.0, b) + Qg
            s = 0.0 if abs(Q0) <= Qb else math.copysign(1.0, Q0)
            hold = s == 0.0
        else:
            s, hold = (math.copysign(1.0, Om) if (Qb > 0 and Om != 0) else 0.0), False
        if not hold:
            def acc(om):
                return (self.q_aero(U, om, b) + Qg - s * Qb) / J
            k1 = acc(Om)
            k2 = acc(Om + 0.5 * h * k1)
            k3 = acc(Om + 0.5 * h * k2)
            k4 = acc(Om + h * k3)
            Om1 = Om + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
            self.Om = 0.0 if (s != 0 and math.copysign(1.0, Om1) != s) else Om1
        # the pitch actuator
        r = self.rate * h
        self.beta = min(max(self.beta + min(max(self.dem - self.beta, -r), r), self.pmin), self.pmax)
        self.t += h
        # report
        Om = self.Om
        om = math.degrees(Om)
        self.psi = (self.psi - om * h) % 360.0
        lam = Om * self.R / U if U > 0.1 else 0.0
        run = Om > 0
        cp = self._lookup(self._grid, self._Z["Cp"], lam, self.beta) if (run and "Cp" in self._Z) else 0.0
        if self.ct is not None:
            ctv = self._lookup(self._gridT, self._ZT, lam, self.beta) if run else 0.0
        else:
            ctv = self._lookup(self._grid, self._Z["CT"], lam, self.beta) if (run and "CT" in self._Z) else 0.0
        rpm = Om * 30.0 / math.pi
        v = {"U": Uf, "U_nacelle": Un, "U_mean": self.U_mean, "Q_aero": self.q_aero(U, Om, self.beta) / 1e6,
             "lambda": lam, "Cp": cp, "Q_brake": Qb / 1e6, "tip_speed": Om * self.R, "azimuth": self.psi,
             "f_3P": self.B * rpm / 60.0, "yaw": self.yaw, "power_MW": -self.Qg * Om * self.eta / 1e6,
             "rpm": rpm, "pitch": self.beta, "pitch_dem": self.dem, "Q_gen": -self.Qg / 1e6,
             "mode": self.mode, "brake_on": float(brake),
             "region": self.region_fn(Om, self.beta) if (self.region_fn is not None and Om > 0) else 0.0,
             "thrust_kN": 0.5 * self.rho * math.pi * self.R ** 2 * U * U * ctv * tf / 1e3}
        if self.wind_from is not None:
            v["U_eff"] = U                                   # the wind the rotor works in (step 09)
        v.update(section_state(self, U, Om, self.beta, ctv))
        self.U_target = min(max(self.U_target + self.ramp / 60.0 * h, 0.0), self.U_max)
        g = self.GLIDE_M_S2 * h
        self.U_mean += min(max(self.U_target - self.U_mean, -g), g)
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -om, "pitch_deg": [self.beta] * self.B,
                "yaw_deg": self.yaw, "wind_from_deg": self.yaw if self.wind_from is None else self.wind_from % 360.0,
                "values": v}

    def xy(self, gen_curve=None):
        """x-y charts: the state against your steady curves (C) and your torque law (E), when
        those are available."""
        specs = []
        if gen_curve is not None:
            Om, Q = gen_curve
            specs.append({"key": "torque", "x": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "chan": "rpm"},
                          "y": {"label": "generator torque (braking)", "sym": "-Q_gen", "unit": "MN m", "chan": "Q_gen"},
                          "curves": [{"label": "your torque law at pitch 0 (E)", "x": (np.asarray(Om) * 30 / np.pi).tolist(),
                                      "y": (-np.asarray(Q) / 1e6).tolist()}],
                          "note": "your torque law (E), pitch 0"})
        if self.S is not None:
            S = self.S
            run = S["brake_on"] < 0.5
            U = S["U_m_s"].tolist()
            def curve(y):
                return [float(a) if r else None for a, r in zip(y, run)]
            for key, lab, sym, unit, chan, y, note in (
                    ("power", "electrical power", "P", "MW", "power_MW", S["P_elec_W"] / 1e6, "dot: now; curve: steady (C)"),
                    ("rpm", "rotor speed", "Omega", "rpm", "rpm", S["Omega_rad_s"] * 30 / np.pi, "steady schedule (C)"),
                    ("pitch", "collective blade pitch", "beta", "deg", "pitch", S["pitch_deg"], "steady schedule (C)")):
                specs.append({"key": key, "x": {"label": "rotor-averaged wind", "sym": "U", "unit": "m/s", "chan": "U"},
                              "y": {"label": lab, "sym": sym, "unit": unit, "chan": chan},
                              "curves": [{"label": "your steady schedule (C)", "x": U, "y": curve(y)}], "note": note})
        return specs


class BladeLoads:
    """Build-up step 05: the blade loads of a running turbine (step 03 or 04 source), QUASI-STATIC --
    the blade bends at once to the present load, without vibrating (that comes with the dynamics
    of families M-Q).  Every update_s seconds of simulated time, from the inner source's wind U,
    rotor speed Omega and pitch beta:
      loads along the span   Fn'(r) = U^2 fn(lambda, beta; r), YOUR BEM (family T bem_sections),
                             tabulated over (lambda, beta) at start-up (homework.section_tables)
      bending moment         M(r) = YOUR flap_moment(r, Fn', r_hub) (family J)
      cap strain             eps(s) = M(s) (h(s)/2) / EI(s)  (outer face of the spar cap, h the cap
                             depth, EI the published blade's flapwise stiffness; the largest along
                             the span is reported) against the design allowable Xc / (gamma_m E)
      deflection             delta(s_k) = YOUR tip_deflection on the blade cut at s_k (family J): the
                             deflection at a station depends only on the curvature inboard of it, so
                             the truncated blade's tip deflection IS the deflection there; drawn on
                             the 3-D blades (flapwise)
      tip-tower clearance    YOUR tip_clearance (undeflected, family J) minus the tip deflection
      running DEL            YOUR fatigue_del (family I) of the root moment over the last 10 min
                             (m = 10, 1-Hz equivalent: n_eq = window length in s), every 10 s
    The blade's natural frequencies (YOUR blade_modes, family N) are reported in the notes.
    For the blade-bending inset (blade 1 drawn pointing straight down, seen from the side), also
    the profiles along the span (beam statics of the same loads; Gere & Goodno, Mechanics of
    Materials, ch. 4-5):
      shear force            V(r) = integral from r to R of Fn'(r') dr'       (N; zero at the tip)
      axial force            N(s) = integral from s to L of m(s') [Omega^2 (r_hub + s' cos k) cos k
                                    + g cos(k + tau)] ds'   (N; centrifugal + gravity, blade down;
                                    k cone, tau shaft tilt, m mass per length from the N case)
      axial stress           sigma_ax = N rho_lam / m   (Pa: N spread over the laminate area
                                    A = m / rho_lam -- the mean over the section; the stiffer caps
                                    carry somewhat more, so this is an estimate)
      cap bending stress     sigma_b = E M h / (2 EI)   (Pa, outer face of the cap)
      the two cap faces      upwind (tension) sigma_ax + sigma_b, downwind (compression)
                             sigma_ax - sigma_b, against the design allowables Xt/gamma_m, -Xc/gamma_m
    inner: the running source; struct: homework.blade_structure; fns: homework.blade_functions;
    bem: homework.section_tables (with every section's loads)."""

    FORWARD = ("section", "section_bem", "section_refs", "package_path", "passed", "turbine_name")
    DISP = [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0]       # stations drawn bent (fraction of L)

    def __init__(self, inner, struct, fns, bem, update_s=0.25):
        object.__setattr__(self, "inner", inner)
        self.struct, self.fns, self.bem_tables = struct, fns, bem
        self.dt_s, self.inputs, self.yaw0 = inner.dt_s, inner.inputs, inner.yaw0
        self.groups = dict(getattr(inner, "groups", {}))
        self.k_update = max(1, int(round(update_s / inner.dt_s)))
        self.update_s = self.k_update * inner.dt_s
        # the structural stations and data (plain lists: one value at a time is fast in Python)
        s = np.asarray(struct["s_m"], float)
        self.s, self.EI, self.h = s, np.asarray(struct["EI_Nm2"], float), np.asarray(struct["h_m"], float)
        self.L = float(s[-1])                                          # blade length (m)
        self.eps_allow = struct["Xc_Pa"] / (struct["gamma_m"] * struct["E_Pa"])   # design strain
        self.E = float(struct["E_Pa"])                                 # cap modulus (Pa)
        self.cut = [int(np.searchsorted(s, f * self.L - 1e-9)) for f in self.DISP]
        # your BEM's loads of every section, as (lambda, beta) tables
        self.grid = (np.asarray(bem["lambda"], float), np.asarray(bem["pitch_deg"], float))
        self.fn_all = np.asarray(bem["fn_all"], float)                 # (n_lambda, n_pitch, n_sections)
        # the other tables of every section, when the BEM run kept them (step 09b's IPC inset)
        self.tab_all = {q: np.asarray(bem[q + "_all"], float) for q in ("ft", "a", "ap", "phi", "alpha")
                        if q + "_all" in bem}
        self.r_all, self.r_hub = list(map(float, bem["r_all_m"])), float(bem["r_hub_m"])
        # for the profiles: mass per length, laminate density, cone and tilt
        self.m = np.asarray(struct["m_kg_m"], float)                   # kg/m at the stations
        self.rho_lam = float(struct["rho_lam_kg_m3"])                  # kg/m^3
        geo = struct["clearance_inputs"]
        self.cone, self.tilt = math.radians(geo["cone_deg"]), math.radians(geo["tilt_deg"])
        self.channels = dict(inner.channels)
        self.channels.update({
            "M_root": {"label": "blade-root flap moment", "sym": "M_root", "unit": "MN m", "family": "J"},
            "eps_cap": {"label": "spar-cap strain, largest along the span", "sym": "epsilon", "unit": "microstrain", "family": "J"},
            "tip_defl": {"label": "tip deflection (flapwise)", "sym": "delta_tip", "unit": "m", "family": "J"},
            "clearance": {"label": "tip-tower clearance (blade passing the tower)", "sym": "c", "unit": "m", "family": "J"},
            "DEL_root": {"label": "10-min DEL of the root moment (m = 10, 1 Hz)", "sym": "M_DEL", "unit": "MN m", "family": "I"}})
        self._fixed_scales()
        self.reset_loads()

    # attribute handling: the inner source does the simulating; a few attributes set by live.serve
    # (the section inset's) must reach it too
    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "inner"), name)

    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name in self.FORWARD:
            setattr(self.inner, name, value)

    def _fixed_scales(self):
        """Design scales: the root moment at the design point (lambda*, pitch 0, the wind of rated
        tip speed at lambda*) x 1.6 for gusts; strain to the design allowable; deflection and
        clearance to the undeflected clearance."""
        lam = self.channels.get("lambda", {}).get("ref", {}).get("value", 8.0)
        Vt = self.channels.get("tip_speed", {}).get("ref", {}).get("value", 80.0)
        U = Vt / lam
        L0 = self._loads(U, Vt / self.inner.R, 0.0, deflect=False)
        M0 = L0["M_root"]
        c0 = self.fns["clearance0_m"]
        # the inset's fixed scales: 1.6 x the design point's largest values (gusts)
        sig = max(max(abs(x) for x in L0["sig_up"]), max(abs(x) for x in L0["sig_dn"]))
        self.bend_scales = {"sig_MPa": 1.6 * sig / 1e6, "V_kN": 1.6 * L0["V"][0] / 1e3,
                            "Fn_kN_m": 1.6 * max(L0["Fn"]) / 1e3}
        for key, top, ref, label, place in (
                ("M_root", 1.6 * M0 / 1e6, None, None, None),
                ("eps_cap", 1e6 * self.eps_allow, 1e6 * self.eps_allow, "design allowable %.0f", "above"),
                ("tip_defl", 1.1 * c0, c0, "undeflected clearance %.1f m", "above"),
                ("clearance", 1.1 * c0, c0, "undeflected %.1f m", "title")):
            c = dict(self.channels[key], max=float(top))
            if ref is not None:
                c["ref"] = {"value": float(ref), "label": label % ref, "place": place}
            self.channels[key] = c

    def reset_loads(self):
        self.n = 0
        self.hist, self.loads = [], None
        self.del_MNm = 0.0

    def set(self, key, value):
        self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.reset_loads()

    def _fn(self, lam, beta):
        """Fn'/U^2 of every section at (lambda, beta): bilinear in the table, clipped to its edges."""
        L, P = self.grid
        x, y = min(max(lam, L[0]), L[-1]), min(max(beta, P[0]), P[-1])
        i = min(max(int(np.searchsorted(L, x)) - 1, 0), L.size - 2)
        j = min(max(int(np.searchsorted(P, y)) - 1, 0), P.size - 2)
        tx, ty = (x - L[i]) / (L[i + 1] - L[i]), (y - P[j]) / (P[j + 1] - P[j])
        Z = self.fn_all
        return ((1 - tx) * (1 - ty) * Z[i, j] + tx * (1 - ty) * Z[i + 1, j]
                + (1 - tx) * ty * Z[i, j + 1] + tx * ty * Z[i + 1, j + 1])

    def _loads(self, U, Om, beta, deflect=True):
        """The quasi-static loads at wind U (m/s), rotor speed Om (rad/s), pitch beta (deg)."""
        lam = Om * self.inner.R / U if U > 0.1 else 0.0
        Fn = (self._fn(lam, beta) * U * U).tolist()                    # N/m along the span
        M = [float(x) for x in np.ravel(self.fns["flap_moment"](self.r_all, Fn, self.r_hub)["M_Nm"])]
        # the moment at the structural stations (s from the root): your M at r_hub, then each section
        Ms = np.interp(self.r_hub + self.s, [self.r_hub] + self.r_all, M)
        eps = Ms * (self.h / 2.0) / self.EI
        k = int(np.argmax(np.abs(eps)))
        out = {"M_root": M[0], "eps": float(eps[k]), "s_eps": float(self.s[k])}
        out.update(self._profiles(Fn, eps, Om))
        if deflect:
            td = self.fns["tip_deflection"]
            d = []
            for c in self.cut:                                        # the blade cut at each drawn station
                c = max(c, 1)
                d.append(float(np.ravel(td(self.s[:c + 1].tolist(), self.EI[:c + 1].tolist(), Ms[:c + 1].tolist())["delta_m"])[0]))
            out["defl"] = d
        return out

    def _profiles(self, Fn, eps, Om):
        """Shear force at the BEM sections, the cap stresses at the structural stations (class
        header): V (N), sig_up / sig_dn (Pa), plus the loads Fn' (N/m)."""
        r = np.array(self.r_all + [self.inner.R])                      # sections, then the tip
        f = np.array(list(Fn) + [0.0])                                 # Fn' falls to zero at the tip
        piece = 0.5 * (f[1:] + f[:-1]) * np.diff(r)                    # trapezoid between sections
        V = np.concatenate((np.cumsum(piece[::-1])[::-1], [0.0]))[:-1]  # integral from r_i to R
        # axial force from the tip inward: centrifugal along the coned blade plus gravity (blade down)
        s, ck = self.s, math.cos(self.cone)
        q = self.m * (Om * Om * (self.r_hub + s * ck) * ck + 9.81 * math.cos(self.cone + self.tilt))
        dN = 0.5 * (q[1:] + q[:-1]) * np.diff(s)
        Nax = np.concatenate((np.cumsum(dN[::-1])[::-1], [0.0]))      # N, zero at the tip
        sig_ax = Nax * self.rho_lam / np.maximum(self.m, 1e-6)
        sig_b = self.E * eps                                           # E eps = E M h / (2 EI)
        return {"Fn": [float(x) for x in Fn], "V": V.tolist(), "N_ax": Nax.tolist(),
                "sig_up": (sig_ax + sig_b).tolist(), "sig_dn": (sig_ax - sig_b).tolist()}

    def bend_setup(self):
        """The inset's static data: geometry, stations, allowables and fixed scales."""
        geo = self.struct["clearance_inputs"]
        g = self.struct["gamma_m"]
        return {"s_m": self.s.tolist(), "s_sec_m": [x - self.r_hub for x in self.r_all],
                "r_hub_m": self.r_hub, "L_m": self.L, "cone_deg": geo["cone_deg"], "tilt_deg": geo["tilt_deg"],
                "overhang_m": geo["overhang_m"], "prebend_m": geo["prebend_m"], "z_hub_m": geo["z_hub_m"],
                "tower_z": list(geo["tower_z"]), "tower_D": list(geo["tower_D"]),
                "clearance0_m": self.fns["clearance0_m"],
                "allow_t_MPa": self.struct["Xt_Pa"] / g / 1e6, "allow_c_MPa": self.struct["Xc_Pa"] / g / 1e6,
                "rho_lam": self.rho_lam, **self.bend_scales}

    def step(self):
        st = self.inner.step()
        v = st["values"]
        if self.n % self.k_update == 0 or self.loads is None:
            U, Om, beta = v.get("U_eff", v.get("U", 0.0)), v.get("rpm", 0.0) * math.pi / 30.0, st["pitch_deg"][0]
            self.loads = self._loads(max(U, 0.1), Om, beta)
            self.hist.append(self.loads["M_root"])
            win = int(round(600.0 / self.update_s))                   # the last 10 min
            if len(self.hist) > win:
                del self.hist[:len(self.hist) - win]
            if len(self.hist) >= 8 and (self.n // self.k_update) % int(round(10.0 / self.update_s)) == 0:
                out = self.fns["fatigue_del"]([self.hist], [1.0], 10.0, len(self.hist) * self.update_s)
                self.del_MNm = float(np.ravel(out["DEL"])[0]) / 1e6
        self.n += 1
        L = self.loads
        tip = L["defl"][-1]
        v.update({"M_root": L["M_root"] / 1e6, "eps_cap": 1e6 * L["eps"], "tip_defl": tip,
                  "clearance": self.fns["clearance0_m"] - tip, "DEL_root": self.del_MNm})
        st["defl_m"] = L["defl"]
        # the inset's profiles, rounded (kN/m, kN, MPa: the stream stays small)
        st["bend"] = {"Fn": [round(x / 1e3, 3) for x in L["Fn"]], "V": [round(x / 1e3, 2) for x in L["V"]],
                      "sig_up": [round(x / 1e6, 2) for x in L["sig_up"]],
                      "sig_dn": [round(x / 1e6, 2) for x in L["sig_dn"]],
                      "N_root_kN": round(L["N_ax"][0] / 1e3, 1)}
        return st


class SupportLoads:
    """Build-up step 06: the drivetrain and tower loads of a running turbine (any source with the
    rotor's wind U, speed, aerodynamic torque Q_aero and thrust T), QUASI-STATIC: the tower bends
    at once to the present load, without swaying (the dynamics of families M-Q come in step 07).
    Every update_s seconds of simulated time:
      mean aerodynamic tilt and yaw moments  M_tilt, M_yaw (N m): the published turbine's per-bin
                             values (K hub_moment case; they come from simulations in SHEARED wind,
                             which the live rotor-averaged wind lacks), interpolated at U and scaled
                             by T / T_bin(U), so they vanish with the thrust when the rotor stops
      front-bearing moment   YOUR hub_moment (K): sqrt((W L1 + M_tilt)^2 + M_yaw^2)
      main-shaft stresses    YOUR shaft_stresses (K) with M = that moment, Q = Q_aero, F = T:
                             von Mises stress against S_y / gamma_m
      gearbox torques        YOUR gear_stages (K) gives the ratio G and the number of stages n;
                             with equal stages g = G^(1/n) the output torque of stage k is Q / g^k
                             (ideal, no losses; the last stage drives the generator)
      tower-top moments      YOUR tower_top_moments (L): fore-aft M_fa = T h_s - M_tilt + weights,
                             side-side M_ss = Q
      tower bending          statics below the top: M(z) = M_fa + T (z_top - z)        (N m)
      tower axial force      N(z) = g (m_RNA + integral from z to the top of m dz)       (N)
      wall stress            sigma(z) = N/(pi D t) + |M|/(pi D^2 t / 4)   (thin-walled tube, the
                             compressed side; Pa)
      buckling utilization   u(z) = sigma(z) / sigma_Rd(z), sigma_Rd = chi f_y / gamma_M1 with
                             YOUR shell_buckling's chi (L; EN 1993-1-6) -- 1 is the limit
      tower deflection       w(z) = T w_F(z) + M_fa w_M(z), the influence shapes from YOUR
                             eb_element and assemble (M) on the clamped tower
    The tower's frequencies (YOUR tower_frequency, L, and tower_modes, M) go to the notes.
    inner: the running source; struct: homework.support_structure; fns: homework.support_functions."""

    FORWARD = BladeLoads.FORWARD

    def __init__(self, inner, struct, fns, update_s=0.25):
        object.__setattr__(self, "inner", inner)
        self.struct, self.fns = struct, fns
        self.dt_s, self.inputs, self.yaw0 = inner.dt_s, inner.inputs, inner.yaw0
        self.groups = dict(getattr(inner, "groups", {}))
        self.k_update = max(1, int(round(update_s / inner.dt_s)))
        top, sh, fq = struct["top"], struct["shell"], struct["freq"]
        self.Ub = np.asarray(top["U_m_s"], float)                     # wind bins (m/s)
        self.Tb = np.asarray(top["T_N"], float)                       # their thrust (N)
        self.tilt_b = np.asarray(struct["hub"]["M_tilt_Nm"], float)   # their mean aero tilt (N m)
        self.yaw_b = np.asarray(struct["hub"]["M_yaw_Nm"], float)
        self.z = np.asarray(fq["z_m"], float)                         # station heights (m)
        self.D, self.t = np.asarray(sh["D_m"], float), np.asarray(sh["t_m"], float)
        self.m = np.asarray(fq["m_kg_m"], float)
        self.m_RNA = float(top["m_rotor_kg"]) + float(top["m_nac_kg"])
        # tower mass above each station (trapezoids from the top down)
        seg = 0.5 * (self.m[1:] + self.m[:-1]) * np.diff(self.z)
        self.m_above = np.concatenate((np.cumsum(seg[::-1])[::-1], [0.0]))
        self.A = np.pi * self.D * self.t                              # wall area (m^2)
        self.Wmod = np.pi * self.D ** 2 * self.t / 4.0                # section modulus (m^3)
        self.sig_Rd = np.asarray(fns["sig_Rd_Pa"], float)
        self.wF, self.wM = np.asarray(fns["w_force_m_per_N"], float), np.asarray(fns["w_moment_m_per_Nm"], float)
        self.allow_shaft = float(struct["check"]["S_y_Pa"]) / float(struct["check"]["gamma_m"])
        self.G, self.n_st = fns["G"], fns["stages"]
        self.g_st = self.G ** (1.0 / max(self.n_st, 1))
        self.channels = dict(inner.channels)
        self.channels.update({
            "M_bear": {"label": "bending moment at the front main bearing", "sym": "M_bearing", "unit": "MN m", "family": "K"},
            "shaft_vm": {"label": "main-shaft von Mises stress", "sym": "sigma_vM", "unit": "MPa", "family": "K"}})
        for k in range(1, self.n_st + 1):
            self.channels["Q_st%d" % k] = {
                "label": "gearbox stage %d output torque%s" % (k, " (generator shaft)" if k == self.n_st else ""),
                "sym": "Q_%d" % k, "unit": "kN m", "family": "K"}
        self.channels.update({
            "M_fa_top": {"label": "tower-top fore-aft moment", "sym": "M_fa", "unit": "MN m", "family": "L"},
            "M_ss_top": {"label": "tower-top side-side moment (rotor torque)", "sym": "M_ss", "unit": "MN m", "family": "L"},
            "M_base": {"label": "tower-base bending moment", "sym": "M_base", "unit": "MN m", "family": "L"},
            "sig_base": {"label": "tower-base wall stress (compressed side)", "sym": "sigma_base", "unit": "MPa", "family": "L"},
            "util": {"label": "buckling utilization, largest on the tower", "sym": "u", "unit": "", "family": "L"},
            "tower_defl": {"label": "tower-top deflection (fore-aft)", "sym": "w_top", "unit": "m", "family": "M"}})
        self._fixed_scales()
        self.loads = None
        self.n = 0

    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "inner"), name)

    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name in self.FORWARD:
            setattr(self.inner, name, value)

    def set(self, key, value):
        self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.loads, self.n = None, 0

    def reset_loads(self):
        """Forget the loads (and step 05's below, if any), as after a change of the starting wind."""
        if hasattr(self.inner, "reset_loads"):
            self.inner.reset_loads()
        self.loads, self.n = None, 0

    def _loads(self, U, T, Q):
        """The quasi-static loads at wind U (m/s), thrust T (N), aerodynamic torque Q (N m)."""
        Tb = float(np.interp(U, self.Ub, self.Tb))
        f = T / Tb if Tb > 0 else 0.0                                  # tilt and yaw follow the thrust
        mt = f * float(np.interp(U, self.Ub, self.tilt_b))
        my = f * float(np.interp(U, self.Ub, self.yaw_b))
        hub, top = self.struct["hub"], self.struct["top"]
        hm = self.fns["hub_moment"](W_N=hub["W_N"], L1_m=hub["L1_m"], M_tilt_Nm=[mt], M_yaw_Nm=[my],
                                    M_tilt_design_Nm=hub["M_tilt_design_Nm"], M_yaw_design_Nm=hub["M_yaw_design_Nm"],
                                    gamma_f=hub["gamma_f"])
        Mb = float(np.ravel(hm["M_bend_Nm"])[0])
        sh = self.struct["shaft"]
        ss = self.fns["shaft_stresses"](d_m=sh["d_m"], k=sh["k"], M_Nm=Mb, Q_Nm=Q, F_N=T)
        tt = self.fns["tower_top_moments"](U_m_s=[U], T_N=[T], Q_Nm=[Q], M_tilt_Nm=[mt], M_yaw_Nm=[my],
                                           **{k: top[k] for k in ("h_s_m", "m_rotor_kg", "x_rot_m", "m_nac_kg",
                                                                  "x_nac_m", "U_rated_m_s", "scale")})
        Mfa, Mss = float(np.ravel(tt["M_fa_Nm"])[0]), float(np.ravel(tt["M_ss_Nm"])[0])
        Mz = Mfa + T * (self.z[-1] - self.z)                           # N m along the tower
        Nz = 9.81 * (self.m_RNA + self.m_above)                       # N
        sig = Nz / self.A + np.abs(Mz) / self.Wmod                    # Pa, compressed side
        util = sig / self.sig_Rd
        w = T * self.wF + Mfa * self.wM                               # m at the stations
        k = int(np.argmax(util))
        return {"M_bear": Mb, "vm": float(np.ravel(ss["von_mises_Pa"])[0]), "M_fa": Mfa, "M_ss": Mss,
                "Mz": Mz, "sig": sig, "util": util, "k_util": k, "w": w, "T_N": float(T),
                "Q_st": [Q / self.g_st ** j for j in range(1, self.n_st + 1)]}

    def _fixed_scales(self):
        """Design scales: the rated bin's thrust and torque x 1.6 for gusts (tower moments, shaft
        stress, deflection); utilization 0 to 1.2 with the limit 1 marked."""
        top = self.struct["top"]
        Ur = float(top["U_rated_m_s"])
        T0 = float(np.interp(Ur, self.Ub, self.Tb))
        Q0 = float(np.interp(Ur, self.Ub, np.asarray(top["Q_Nm"], float)))
        L0 = self._loads(Ur, T0, Q0)
        self.L0 = L0
        def put(key, top_v, ref=None, label=None, place=None):
            c = dict(self.channels[key], max=float(top_v))
            if ref is not None:
                c["ref"] = {"value": float(ref), "label": label % ref, "place": place}
            self.channels[key] = c
        put("M_bear", 1.6 * L0["M_bear"] / 1e6)
        put("shaft_vm", max(1.6 * L0["vm"], 1.1 * self.allow_shaft) / 1e6, self.allow_shaft / 1e6, "allowable %.0f", "above")
        for j in range(self.n_st):
            put("Q_st%d" % (j + 1), 1.2 * L0["Q_st"][j] / 1e3)
        put("M_fa_top", 1.6 * abs(L0["M_fa"]) / 1e6)
        put("M_ss_top", 1.2 * abs(L0["M_ss"]) / 1e6)
        put("M_base", 1.6 * abs(L0["Mz"][0]) / 1e6)
        put("sig_base", 1.6 * L0["sig"][0] / 1e6)
        put("util", 1.2, 1.0, "limit %.0f", "above")
        put("tower_defl", 1.6 * abs(L0["w"][-1]))

    def tower_setup(self):
        """The tower inset's static data: stations, geometry, scales, frequencies."""
        top = self.struct["top"]
        return {"z_m": self.z.tolist(), "D_m": self.D.tolist(), "t_m": self.t.tolist(),
                "h_s_m": top["h_s_m"], "x_rot_m": top["x_rot_m"], "x_nac_m": top["x_nac_m"],
                "M_MNm": 1.6 * float(np.max(np.abs(self.L0["Mz"]))) / 1e6,
                "w_m": 1.6 * float(np.max(np.abs(self.L0["w"]))), "exaggerate": 20.0,
                "f_tower_Hz": self.fns["f_tower_Hz"], "f1_rayleigh_Hz": self.fns["f1_rayleigh_Hz"],
                "window_Hz": self.fns["window_Hz"], "G": self.G, "stages": self.n_st}

    def step(self):
        st = self.inner.step()
        v = st["values"]
        if self.n % self.k_update == 0 or self.loads is None:
            self.loads = self._loads(max(v.get("U_eff", v.get("U", 0.0)), 0.1), 1e3 * v.get("thrust_kN", 0.0), 1e6 * v.get("Q_aero", 0.0))
        self.n += 1
        L = self.loads
        v.update({"M_bear": L["M_bear"] / 1e6, "shaft_vm": L["vm"] / 1e6, "M_fa_top": L["M_fa"] / 1e6,
                  "M_ss_top": L["M_ss"] / 1e6, "M_base": L["Mz"][0] / 1e6, "sig_base": L["sig"][0] / 1e6,
                  "util": float(L["util"][L["k_util"]]), "tower_defl": float(L["w"][-1])})
        for j, q in enumerate(L["Q_st"]):
            v["Q_st%d" % (j + 1)] = q / 1e3
        st["tower"] = {"M": [round(x / 1e6, 3) for x in L["Mz"]], "util": [round(float(x), 4) for x in L["util"]],
                       "w": [round(float(x), 4) for x in L["w"]]}
        return st
