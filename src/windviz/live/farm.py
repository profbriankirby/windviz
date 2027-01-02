"""
windviz.live.farm -- level 12: the whole wind farm on a historical day of SCADA data, its wakes from YOUR module-X and
module-Y functions, shown on its own page (static/farm.html): the hub-height wind field as the main
picture, the farm in 3D one click away, a panel of every turbine, and the day underneath.

Purpose
-------
Level 11 put one turbine beside its own SCADA.  Level 12 predicts every turbine of the farm at every
moment of a real day -- the free wind and its turbulence from the turbines in free stream, your
farm_flow's wakes, your power curve -- and puts each prediction beside what that turbine produced.
The field shows where the wakes go as the wind turns; the panel and the turbines x hours map show
where your wake model is right and where the farm did something else (stoppages, curtailment,
terrain the flat model does not know).  The design follows the instructor's BEM_pywake.py day mode,
with your functions in place of PyWake.

Method (homework.farm_data, in full there)
------
  free stream    U_free and TI: the mean normalized wind and sigma_U / U of the turbines in free
                 stream and running; theta_w: your relative_offsets + north (level 11)
  each turbine   your farm_flow: wind U_i and power P_i (your C schedule as the power curve, the
                 calibrated blade's C_T at your operating points), times cos^p(gamma_i) for its
                 measured yaw error (your U); its rotor speed and pitch: your C at U_i
  field          your jensen / gaussian wakes on a grid, combined by your superpose
  comparison     the running turbines only (your operating): a stopped or curtailed turbine is
                 marked, not counted as model error
  stop reasons   the farms' logged stops (their status logs: "Max. wind speed", "Tower oscillation Y
                 level 1", ...) while they last, and for a record not running with no logged stop a
                 reason from the wind (below cut-in / above cut-out / no reason logged), see
                 homework.stop_reasons
Between records the turbines' values, including the SCADA power, are interpolated in time (headings on
the circle).  The field is computed for every record and sent to the page once; the page blends the two
records around the time now, U = (1 - w) U_k + w U_k+1, so it changes smoothly (a cross-fade: when the
wind turns, one wake pattern fades into the next rather than rotating).

Inputs: homework.farm_data's result, the turbine's radius and blade count.  Units: m/s, deg, rpm,
kW, MW, hours of the day (UTC).  Packages: numpy.
"""

# ---------------------------------------------------------------------------
# 0. Imports
# ---------------------------------------------------------------------------
import numpy as np

from windviz.live.day import _fill


class FarmDay:
    """The farm on a historical day of SCADA data (module header).  fd: homework.farm_data's result."""

    PAGE = "farm"                                # the server serves static/farm.html for this source

    def __init__(self, R_m, B, fd, turbine_index=0, rate_min_per_s=6.0, dt_s=0.05):
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.fd, self.dd = fd, fd["day"]
        d = self.dd
        self.S = d["schedule"]
        self.N = len(d["x_m"])
        self.names = list(d["names"])
        self.view = int(np.clip(turbine_index, 0, self.N - 1))
        self.rate = float(rate_min_per_s)
        self.max_dt_s = 0.5
        self.t_rec = np.asarray(d["t_h"], float)
        self.op = np.asarray(d["op"], float) > 0.5
        self.run_ok = self.op & np.isfinite(np.asarray(d["P_kW"], float))
        self.U_i = _fill(fd["U_i"])
        self.P_i = np.asarray(fd["P_i"], float)
        self.P_s = np.asarray(d["P_kW"], float)
        nac = np.radians(_fill(np.asarray(d["nac_true"], float)))
        self.nac_cs = np.cos(nac), np.sin(nac)
        wr = np.radians(_fill(np.asarray(fd["wd"], float)))
        self.wd_cs = np.cos(wr), np.sin(wr)
        self.U_free = _fill(fd["U_free"])
        self.TI = np.asarray(fd["TI"], float)
        self.yaw0 = float(np.degrees(np.arctan2(self.nac_cs[1][0, self.view], self.nac_cs[0][0, self.view]))) % 360.0
        self.inputs = [
            {"key": "rate", "label": "pace of the day (minutes per second)", "unit": "min/s", "min": 0.5, "max": 30.0,
             "step": 0.5, "value": round(self.rate, 1)}]
        self.channels = {}                       # no signal list on this page (its panel shows the farm)
        self.reset()

    # ------------------------------------------------------------------
    # 1. The farm at a time of day
    # ------------------------------------------------------------------
    def _k(self, t_h):
        return int(np.clip(np.searchsorted(self.t_rec, t_h, side="right") - 1, 0, self.t_rec.size - 1))

    def _interp(self, a, t_h):
        """Columns of a (records x turbines) interpolated at hour t_h."""
        tr = self.t_rec
        return np.array([np.interp(t_h, tr, a[:, j]) for j in range(a.shape[1])])

    def state_at(self, t_h):
        """Every turbine's heading, wind, rotor speed, pitch, model and SCADA power at hour t_h."""
        S = self.S
        k = self._k(t_h)
        nac = np.degrees(np.arctan2(self._interp(self.nac_cs[1], t_h), self._interp(self.nac_cs[0], t_h))) % 360.0
        Ui = self._interp(self.U_i, t_h)
        Om = np.interp(Ui, S["U_m_s"], S["Omega_rad_s"])
        brake = np.interp(Ui, S["U_m_s"], S["brake_on"]) > 0.5
        Om = np.where(brake | ~self.op[k], 0.0, Om)                  # a stopped turbine does not turn
        pitch = np.interp(Ui, S["U_m_s"], S["pitch_deg"])
        Pm = np.where(self.op[k], self._interp(np.nan_to_num(self.P_i), t_h), 0.0)
        # the SCADA power, linearly interpolated between this record and the next so the bars move smoothly;
        # where either record is missing (turbine stopped, no data) the record's own value is kept
        k1 = min(k + 1, self.t_rec.size - 1)
        dt_rec = self.t_rec[k1] - self.t_rec[k]
        w = float(np.clip((t_h - self.t_rec[k]) / dt_rec, 0.0, 1.0)) if dt_rec > 0 else 0.0
        Ps = (1.0 - w) * self.P_s[k] + w * self.P_s[k1]
        Ps = np.where(np.isfinite(Ps), Ps, self.P_s[k])
        wd = float(np.degrees(np.arctan2(np.interp(t_h, self.t_rec, self.wd_cs[1]),
                                         np.interp(t_h, self.t_rec, self.wd_cs[0])))) % 360.0
        run = self.run_ok[k]
        # why a turbine is stopped now: a logged stop covering this moment (its message), else the
        # record's reason from the wind (homework.stop_reasons) when the turbine is not running
        why_off = self.fd.get("why_off")
        reason = [why_off[k][j] if (why_off and not run[j]) else "" for j in range(self.N)]
        for j, a, b, _code, msg in self.fd.get("stops", []):
            if a <= t_h < b:
                reason[j] = msg
        return {"k": k, "nac": nac, "reason": reason, "U_i": Ui, "rpm": Om * 30.0 / np.pi, "pitch": pitch, "P_model": Pm, "P_scada": Ps,
                "run": run, "free": np.asarray(self.dd["free"][k], float) > 0.5, "wd": wd,
                "U_free": float(np.interp(t_h, self.t_rec, self.U_free)),
                "TI": float(self.TI[k]), "wake_loss": float(self.fd["wake_loss"][k]) if np.isfinite(self.fd["wake_loss"][k]) else None,
                "farm_model_MW": float(np.sum(Pm[run])) / 1e3, "farm_scada_MW": float(np.nansum(Ps[run])) / 1e3}

    # ------------------------------------------------------------------
    # 2. Controls and the fixed data of the page
    # ------------------------------------------------------------------
    def set(self, key, value):
        if key == "rate":
            self.rate = float(np.clip(value, 0.5, 30.0))
        elif key == "turbine":                  # a turbine NUMBER (the nearest the farm has)
            self.view = int(np.argmin([abs(n - float(value)) for n in self.names]))
        elif key == "clock":
            self.clock = float(np.clip(value, 0.0, 24.0 - 1e-6))

    def reset(self):
        self.t, self.clock = 0.0, 0.0
        self.psi = np.full(self.N, 90.0)                                # each rotor's azimuth (deg)

    def farm_setup(self):
        """The page's fixed data: the layout, the grid of the field and its color scale, the day's
        farm power (model, SCADA), the turbines x records maps (model - SCADA over rated; free;
        running) and the free-stream series."""
        d, fd, S = self.dd, self.fd, self.S
        rated = float(S["turbine"]["rated_power_W"]) / 1e3
        farm_m, farm_s, diff = [], [], []
        for k in range(self.t_rec.size):
            run = self.run_ok[k]
            farm_m.append(float(np.nansum(self.P_i[k][run])) / 1e3)
            farm_s.append(float(np.nansum(self.P_s[k][run])) / 1e3)
            diff.append([round(float((self.P_i[k, j] - self.P_s[k, j]) / rated), 3) if run[j] and np.isfinite(self.P_i[k, j])
                         else None for j in range(self.N)])
        f = fd["field"]
        top = float(np.nanmax(self.U_free)) if np.any(np.isfinite(self.U_free)) else 15.0
        return {"farm": d["farm"], "date": d["date"], "turbine": d["turbine"], "names": self.names,
                "x_m": list(d["x_m"]), "y_m": list(d["y_m"]), "D_m": float(d["D_m"]), "rated_kW": rated,
                "grid": fd["grid"], "n_grid": int(f.shape[1]), "color_max": float(np.ceil(top)), "model": fd["model"],
                "superposition": fd["superposition"], "p_cos": d["p_cos"],
                "t_h": self.t_rec.tolist(), "farm_model_MW": farm_m, "farm_scada_MW": farm_s, "diff": diff,
                "free": (np.asarray(d["free"]) > 0.5).astype(int).tolist(), "run": self.run_ok.astype(int).tolist(),
                "U_free": [None if not np.isfinite(x) else float(x) for x in fd["U_free"]],
                "wd": [None if not np.isfinite(x) else float(x) for x in fd["wd"]],
                "TI": [float(x) for x in fd["TI"]], "view": self.view,
                "field0": self._field(self._k(self.clock)),
                # every record's field, sent once: the page blends the two records around the time now, so
                # the field changes smoothly instead of jumping every 10 minutes (user 2027-01-02)
                "fields": self._all_fields()}

    def _all_fields(self):
        """Every record's field as nested lists, built once (about 2.4 million values on the 128 x 128
        grid: rebuilding them for every request of the page's setup took seconds)."""
        if getattr(self, "_fields_cache", None) is None:
            self._fields_cache = [self._field(k) for k in range(self.t_rec.size)]
        return self._fields_cache

    def _field(self, k):
        f = self.fd["field"][k]
        return [[None if not np.isfinite(x) else round(float(x), 2) for x in row] for row in f]

    # ------------------------------------------------------------------
    # 3. One step
    # ------------------------------------------------------------------
    def step(self, h=None):
        h = self.dt_s if h is None else float(h)
        self.t += h
        self.clock = (self.clock + self.rate / 60.0 * h) % 24.0
        s = self.state_at(self.clock)
        self.psi = (self.psi - s["rpm"] * 6.0 * h) % 360.0
        k = s["k"]
        farm = {"clock_h": self.clock, "k": k, "view": self.view, "rate": self.rate, "wd": s["wd"], "U_free": s["U_free"],
                "TI": s["TI"], "wake_loss": s["wake_loss"], "farm_model_MW": s["farm_model_MW"],
                "farm_scada_MW": s["farm_scada_MW"], "nac": s["nac"].tolist(), "rpm": s["rpm"].tolist(),
                "pitch": s["pitch"].tolist(), "psi": self.psi.tolist(), "U_i": s["U_i"].tolist(),
                "P_model": s["P_model"].tolist(),
                "P_scada": [None if not np.isfinite(x) else float(x) for x in s["P_scada"]],
                "run": s["run"].astype(int).tolist(), "free": s["free"].astype(int).tolist(), "reason": s["reason"]}
        v = self.view
        return {"t_s": self.t, "psi_deg": float(self.psi[v]), "omega_deg_s": -float(s["rpm"][v]) * 6.0,
                "pitch_deg": [float(s["pitch"][v])] * self.B, "yaw_deg": float(s["nac"][v]), "wind_from_deg": s["wd"],
                "values": {}, "farm": farm}
