"""
windviz.live.day -- level 11: a day of SCADA wind at a real wind farm, the turbine at its steady
operating point, read through YOUR module-V functions and YOUR module-C schedule.

Purpose
-------
The levels before ran one turbine in made-up wind.  Level 11 replays a real day at Penmanshiel
(or Kelmarsh): the wind speed and direction of every 10-minute record, the turbine drawn with its
SCADA-calibrated blade, turning at the steady rotor speed and pitch your controller schedule gives
for that wind, its nacelle where the SCADA says it pointed.  The day plays continuously and fast
(a slider sets the pace); the charts and the inset compare your steady model with what the turbine
actually produced.  There are no dynamics: a 10-minute mean cannot tell what happened inside the
10 minutes, so the model is steady, as the data are.

Method (the data and YOUR functions: windviz.live.homework.day_data)
------
  wind          U_n: the record's wind normalized to 1.225 kg/m^3 (your normalized_wind of your
                air_density), interpolated linearly in time between the 10-minute records
  direction     the farm's wind direction theta_w (your relative_offsets' consensus of the
                calibrated nacelle headings, plus the north offset), interpolated on the circle
  nacelle       the chosen turbine's calibrated heading phi_nac (measured, not modeled)
  yaw error     gamma = wrap(theta_w - phi_nac) into (-180, 180]
  operating     rotor speed Omega, pitch beta, power P_0 and C_P: your operating_points (module
                C) at U_n, on the Senvion's calibrated performance table (linear in U between the
                0.2-m/s grid)
  yaw loss      P = P_0 cos^p(gamma)  (cos clipped at 0), p from your fit_cos_exponent (module U);
                without module U, p = 0 (no loss) and the page says so
  measured      the chosen turbine's SCADA power (NaN where not logged)
Clock: the day advances RATE minutes per second of animation; the rotor turns at its true speed.

Inputs: homework.day_data's result, the turbine's radius and blade count.  Units: m/s, deg, rpm,
MW, kW, hours of the day.  Packages: numpy.
"""

# ---------------------------------------------------------------------------
# 0. Imports
# ---------------------------------------------------------------------------
import numpy as np

from windviz.live.sources import REGION_LEVELS, mark_design


def _fill(a):
    """Fill NaNs of each column of a (T,) or (T, N) array with the nearest finite value in time."""
    a = np.array(a, float)
    two = a.ndim == 2
    A = a if two else a[:, None]
    t = np.arange(A.shape[0])
    for j in range(A.shape[1]):
        ok = np.isfinite(A[:, j])
        if ok.any() and not ok.all():
            A[~ok, j] = np.interp(t[~ok], t[ok], A[ok, j])
    return A if two else A[:, 0]


class DayReplay:
    """A historical day of SCADA data at steady state (module header).  dd: homework.day_data's result."""

    def __init__(self, R_m, B, dd, turbine_index=0, rate_min_per_s=6.0, dt_s=0.05):
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.dd = dd
        self.S = dd["schedule"]
        self.N = len(dd["x_m"])
        self.names = list(dd.get("names") or range(1, self.N + 1))       # the farm's turbine numbers
        self.view = int(np.clip(turbine_index, 0, self.N - 1))
        self.rate = float(rate_min_per_s)
        self.p = dd["p_cos"] if dd["p_cos"] is not None else 0.0
        self.max_dt_s = 0.5                      # no dynamics: the step only moves the clock
        self.t_rec = np.asarray(dd["t_h"], float)             # hours of the records
        self.Un = _fill(dd["Un"])
        self.Pm = np.asarray(dd["P_kW"], float)
        self.nac = np.asarray(dd["nac_true"], float)
        wr = np.radians(_fill(dd["wd"]))
        self.wd_c = np.cos(wr), np.sin(wr)                        # direction as a unit vector (interpolated)
        self.yaw0 = float(_fill(self.nac[:, self.view])[0]) % 360.0
        self.inputs = [
            {"key": "rate", "label": "pace of the day (minutes of the day per second of animation)", "unit": "min/s",
             "min": 0.5, "max": 30.0, "step": 0.5, "value": round(self.rate, 1)},
            {"key": "turbine", "label": "turbine shown (its number on the farm map)", "unit": "", "min": min(self.names),
             "max": max(self.names), "step": 1, "value": self.names[self.view]},
            {"key": "clock", "label": "jump to the hour of the day", "unit": "h", "min": 0.0, "max": 23.83,
             "step": 0.25, "value": 0.0}]
        V, C, U_ = "V", "C", "U"
        self.channels = {
            "clock_h": {"label": "time of day (%s, UTC)" % dd["date"], "sym": "t", "unit": "h", "family": V, "min": 0.0, "max": 24.0},
            "U": {"label": "wind speed, normalized to 1.225 kg/m^3 (your normalized_wind)", "sym": "U_n", "unit": "m/s", "family": V, "min": 0.0},
            "wd": {"label": "wind direction (your relative_offsets + north)", "sym": "theta_w", "unit": "deg", "family": V,
                   "min": 0.0, "max": 360.0},
            "nac": {"label": "nacelle heading of the turbine shown (measured, calibrated)", "sym": "phi_nac", "unit": "deg",
                    "family": V, "min": 0.0, "max": 360.0},
            "yaw_err": {"label": "yaw error theta_w - phi_nac", "sym": "gamma", "unit": "deg", "family": V},
            "rho": {"label": "air density (your air_density)", "sym": "rho", "unit": "kg/m^3", "family": V},
            "power_MW": {"label": "electrical power, your steady model (C, with the yaw loss of U)", "sym": "P", "unit": "MW",
                         "family": C, "min": 0.0},
            "P_meas_MW": {"label": "electrical power measured (SCADA)", "sym": "P_SCADA", "unit": "MW", "family": V, "min": 0.0},
            "rpm": {"label": "rotor speed (your C)", "sym": "Omega", "unit": "rpm", "family": C, "min": 0.0},
            "pitch": {"label": "collective blade pitch (your C)", "sym": "beta", "unit": "deg", "family": C, "min": 0.0},
            "Cp": {"label": "power coefficient (your C)", "sym": "C_P", "unit": "", "family": C},
            "lambda": {"label": "tip-speed ratio", "sym": "lambda", "unit": "", "family": C},
            "region": {"label": "control region (0 parked)", "sym": "", "unit": "", "family": C, "levels": REGION_LEVELS},
            "cos_p": {"label": "power kept under the yaw error, cos^p(gamma) (your U; p = %.2f)" % self.p, "sym": "cos^p gamma",
                      "unit": "", "family": U_, "min": 0.0, "max": 1.0},
            "n_free": {"label": "turbines in free stream now (your free_stream)", "sym": "n_free", "unit": "", "family": V,
                       "min": 0.0, "max": float(self.N)},
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": None},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": None}}
        tb = self.S["turbine"]
        Om_max = float(np.max(self.S["Omega_rad_s"]))
        mark_design(self.channels, V_tip=Om_max * self.R, rpm=Om_max * 30 / np.pi,
                    P_MW=float(tb["rated_power_W"]) / 1e6, U_max=30.0)
        for k in ("P_meas_MW",):
            self.channels[k] = dict(self.channels[k], max=self.channels["power_MW"].get("max"),
                                    ref=self.channels["power_MW"].get("ref"))
        self.groups = {"power": {"label": "electrical power: your steady model and the SCADA",
                                 "members": ["power_MW", "P_meas_MW"], "names": ["your model", "measured"]},
                       "direction": {"label": "wind direction and nacelle heading", "members": ["wd", "nac"],
                                     "names": ["wind", "nacelle"]}}
        self.day_model = self._whole_day()
        self._set_ranges()
        self.reset()

    # ------------------------------------------------------------------
    # 1. The state at a time of day
    # ------------------------------------------------------------------
    def point(self, U):
        """Your schedule at the normalized wind U (m/s): pitch, Omega, P_elec, Cp, region, brake."""
        S = self.S
        Ug = S["U_m_s"]
        out = {k: float(np.interp(U, Ug, S[k])) for k in ("pitch_deg", "Omega_rad_s", "P_elec_W", "Cp")}
        i = int(np.clip(np.searchsorted(Ug, U, side="right") - 1, 0, Ug.size - 1))
        out["region"], out["brake_on"] = float(S["region"][i]), float(S["brake_on"][i])
        if out["brake_on"] >= 0.5:
            out.update(Omega_rad_s=0.0, P_elec_W=0.0, Cp=0.0)
        return out

    def at(self, t_h):
        """Interpolated record values at hour t_h (module header)."""
        tr = self.t_rec
        U = float(np.interp(t_h, tr, self.Un[:, self.view]))
        c = float(np.interp(t_h, tr, self.wd_c[0]))
        s = float(np.interp(t_h, tr, self.wd_c[1]))
        wd = float(np.degrees(np.arctan2(s, c))) % 360.0
        nv = self.nac[:, self.view]
        ok = np.isfinite(nv)
        if ok.any():
            nr = np.radians(nv[ok])
            nac = float(np.degrees(np.arctan2(np.interp(t_h, tr[ok], np.sin(nr)), np.interp(t_h, tr[ok], np.cos(nr))))) % 360.0
        else:
            nac = wd
        pm = self.Pm[:, self.view]
        okp = np.isfinite(pm)
        P_meas = float(np.interp(t_h, tr[okp], pm[okp])) if okp.any() else float("nan")
        k = int(np.clip(np.searchsorted(tr, t_h, side="right") - 1, 0, tr.size - 1))   # the record now
        return {"U": U, "wd": wd, "nac": nac, "P_meas_kW": P_meas, "k": k}

    def _whole_day(self):
        """Your model's power and the measured power of the turbine shown at every record (for the
        inset's day panel)."""
        P, M = [], []
        for t in self.t_rec:
            a = self.at(t)
            g = np.radians(((a["wd"] - a["nac"] + 180.0) % 360.0) - 180.0)
            P.append(self.point(a["U"])["P_elec_W"] / 1e3 * max(np.cos(g), 0.0) ** self.p)
            M.append(a["P_meas_kW"] if np.isfinite(a["P_meas_kW"]) else None)    # JSON: no NaN
        return {"t_h": self.t_rec.tolist(), "P_model_kW": P, "P_meas_kW": M}

    def _set_ranges(self):
        """Chart ranges: absolute limits where a quantity has them (turbines in free stream 0-N,
        directions 0-360 deg, cos^p 0-1, the clock 0-24 h), else the day's own extent, which is known
        (air density, yaw error, tip-speed ratio: the day's minimum to maximum; wind speed and pitch:
        from zero, their physical floor, to the day's maximum), padded 5 %.  The day's extent is taken
        over the records where the turbine shown operates (your operating, rotor turning): a parked
        spell (pitch feathered, the nacelle left behind the wind) would otherwise set the scale; its
        values are clipped on the charts.  Rotor speed, power and C_P keep their design scales."""
        U, g, lam, pit = [], [], [], []
        op = np.asarray(self.dd["op"], float)[:, self.view] > 0.5
        for j, t in enumerate(self.t_rec):
            a = self.at(t)
            p = self.point(a["U"])
            U.append(a["U"])
            run = op[j] and p["Omega_rad_s"] > 0
            g.append(((a["wd"] - a["nac"] + 180.0) % 360.0) - 180.0 if run else np.nan)
            lam.append(p["Omega_rad_s"] * self.R / a["U"] if run else np.nan)
            pit.append(p["pitch_deg"] if run else np.nan)
        rho = np.asarray(self.dd["rho"], float)
        if not np.any(np.isfinite(g)):                    # the turbine never ran today: fall back
            g, lam, pit = [-10.0, 10.0], [0.0, 10.0], [0.0, 10.0]

        def pad(lo, hi, floor=None):
            lo, hi = float(np.nanmin(lo)), float(np.nanmax(hi))
            d = max(hi - lo, 1e-6) * 0.05
            return [floor if floor is not None else lo - d, hi + d]
        ch = self.channels
        ranges = {"n_free": [0.0, float(self.N)], "wd": [0.0, 360.0], "nac": [0.0, 360.0], "cos_p": [0.0, 1.0],
                  "clock_h": [0.0, 24.0], "U": pad(U, U, 0.0), "pitch": pad(pit, pit, 0.0),
                  "rho": pad(rho, rho), "yaw_err": pad(g, g), "lambda": pad(lam, lam)}
        for k, r in ranges.items():
            if k in ch:
                ch[k] = dict(ch[k], range=r)

    # ------------------------------------------------------------------
    # 2. Controls
    # ------------------------------------------------------------------
    def set(self, key, value):
        if key == "rate":
            self.rate = float(np.clip(value, 0.5, 30.0))
        elif key == "turbine":                  # a turbine NUMBER: the nearest the farm has (Penmanshiel has no 3)
            self.view = int(np.argmin([abs(n - float(value)) for n in self.names]))
            self.day_model = self._whole_day()
            self._set_ranges()
        elif key == "clock":
            self.clock = float(np.clip(value, 0.0, 24.0 - 1e-6))

    def reset(self):
        self.t, self.psi, self.clock = 0.0, 90.0, 0.0

    def day_setup(self):
        """What the 'day' inset draws (fixed): the farm layout, the month's measured power curve
        (your bin_curve), your schedule's power curve, the whole day's model and measured power."""
        d, S = self.dd, self.S
        c = d["curve"]
        ok = np.isfinite(c["U"]) & np.isfinite(c["P"])
        return {"farm": d["farm"], "date": d["date"], "turbine": d["turbine"], "x_m": d["x_m"], "y_m": d["y_m"],
                "D_m": d["D_m"], "curve_U": c["U"][ok].tolist(), "curve_P": c["P"][ok].tolist(),
                "sched_U": S["U_m_s"].tolist(), "sched_P": (S["P_elec_W"] / 1e3).tolist(),
                "rated_kW": float(S["turbine"]["rated_power_W"]) / 1e3, "p_cos": d["p_cos"], "day": self.day_model,
                "view": self.view, "names": self.names, "series": self.day_series()}

    # ------------------------------------------------------------------
    # 3. One step
    # ------------------------------------------------------------------
    def values_at(self, clock):
        """The signals at hour `clock` of the day (module header): (values dict, record index, the
        operating point, the power kept under the yaw error)."""
        a = self.at(clock)
        p = self.point(a["U"])
        g = ((a["wd"] - a["nac"] + 180.0) % 360.0) - 180.0                      # yaw error (deg)
        kp = max(np.cos(np.radians(g)), 0.0) ** self.p
        rpm = p["Omega_rad_s"] * 30.0 / np.pi
        k = a["k"]
        d = self.dd
        v = {"clock_h": clock, "U": a["U"], "wd": a["wd"], "nac": a["nac"], "yaw_err": g,
             "rho": float(np.nanmean(d["rho"][k])) if np.any(np.isfinite(d["rho"][k])) else 1.225,
             "power_MW": p["P_elec_W"] * kp / 1e6,
             "P_meas_MW": a["P_meas_kW"] / 1e3 if np.isfinite(a["P_meas_kW"]) else 0.0, "rpm": rpm,
             "pitch": p["pitch_deg"], "Cp": p["Cp"] * kp,
             "lambda": p["Omega_rad_s"] * self.R / a["U"] if a["U"] > 0.05 else 0.0, "region": p["region"],
             "cos_p": kp, "n_free": float(np.nansum(d["free"][k])), "yaw": a["nac"]}
        return v, a, p, kp

    def day_series(self, step_min=2.0):
        """Every signal of the turbine shown over the whole day, every step_min minutes: {"t_s"
        (seconds since midnight), key: [...]} -- the page fills its time charts from it when they
        restart (page load, another turbine, a jump back in time), so they always show this turbine's
        day up to now."""
        ts = np.arange(0.0, 24.0, step_min / 60.0)
        out = {"t_s": (ts * 3600.0).tolist()}
        for c in ts:
            v = self.values_at(float(c))[0]
            for key, x in v.items():
                out.setdefault(key, []).append(float(x))
        return out

    def step(self, h=None):
        h = self.dt_s if h is None else float(h)
        self.t += h
        self.clock = (self.clock + self.rate / 60.0 * h) % 24.0                # hours of the day
        v, a, p, kp = self.values_at(self.clock)
        om = np.degrees(p["Omega_rad_s"])                                       # rotor speed (deg/s)
        self.psi = (self.psi - om * h) % 360.0
        v["azimuth"] = self.psi
        d, k = self.dd, a["k"]
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -om, "pitch_deg": [p["pitch_deg"]] * self.B,
                "yaw_deg": a["nac"], "wind_from_deg": a["wd"], "values": v,
                "day": {"clock_h": self.clock, "k": k, "view": self.view, "rate": self.rate,
                        "P_kW": [None if not np.isfinite(x) else float(x) for x in d["P_kW"][k]],
                        "free": [int(x > 0.5) for x in d["free"][k]], "wd": a["wd"], "U": a["U"],
                        "P_model_kW": p["P_elec_W"] * kp / 1e3,
                        "P_meas_kW": a["P_meas_kW"] if np.isfinite(a["P_meas_kW"]) else None}}

    # ------------------------------------------------------------------
    # 4. The operating charts (fixed curves; the page adds the moving dot)
    # ------------------------------------------------------------------
    def xy(self):
        """x-y chart specs (windviz.live.static/live.js section 6): power, rotor speed and pitch
        against the normalized wind, your schedule; the month's measured power curve beside it."""
        S = self.S
        run = S["brake_on"] < 0.5
        U = S["U_m_s"].tolist()

        def curve(y):
            return [float(a) if r else None for a, r in zip(y, run)]
        c = self.dd["curve"]
        ok = np.isfinite(c["U"]) & np.isfinite(c["P"])
        x = {"label": "normalized wind", "sym": "U_n", "unit": "m/s", "chan": "U"}
        return [
            {"key": "power", "x": x, "y": {"label": "electrical power", "sym": "P", "unit": "MW", "chan": "power_MW"},
             "curves": [{"label": "your schedule (C)", "x": U, "y": curve(S["P_elec_W"] / 1e6)},
                        {"label": "the month measured (your bin_curve)", "x": c["U"][ok].tolist(),
                         "y": (c["P"][ok] / 1e3).tolist()}],
             "note": "your power curve (C) and the month's measured one (V)"},
            {"key": "rpm", "x": x, "y": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "chan": "rpm"},
             "curves": [{"label": "your schedule (C)", "x": U, "y": curve(S["Omega_rad_s"] * 30 / np.pi)}],
             "note": "minimum speed, then lambda*, then rated"},
            {"key": "pitch", "x": x, "y": {"label": "collective blade pitch", "sym": "beta", "unit": "deg", "chan": "pitch"},
             "curves": [{"label": "your schedule (C)", "x": U, "y": curve(S["pitch_deg"])}],
             "note": "pitch sheds power above rated"}]
