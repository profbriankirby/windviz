"""
windviz.live.yaw -- build-up step 09: YAW CONTROL by YOUR family-U functions on the running turbine.

Purpose
-------
Until step 09 the wind blew straight into the rotor.  Now the wind direction wanders and shifts, the
nacelle lags behind it, and the yaw error costs power.  Your yaw controller (industrial or PI)
decides when and how fast to turn the nacelle: turning often keeps the error small but wears the
yaw drive; turning rarely saves the drive and loses energy.  The view shows both sides of that
trade, with your own running score.

Method (family U; Burton et al. 2011, Wind Energy Handbook, Sec. 8.4; IEC 61400-1 ed. 3, 6.3.1.3)
------
  wind direction   theta(t) = theta_mean + s x (sigma_theta(U) / sigma_theta(8 m/s)) x d(t)  (deg, from)
                   d(t): the nacelle direction history of family U's public visible case (20 min at
                   0.5 s, made at 8 m/s by the course's direction model: IEC lateral turbulence,
                   sigma_v = 0.8 sigma_u, Kaimal spectrum, plus slow drifts), less its mean, looped
                   with a 10 s cross-fade; s the turbulence slider;
                   sigma_theta(U) = atan(0.8 sigma_1(U) / U), sigma_1 = 0.14 (0.75 U + 5.6) (class B):
                   the direction wanders less in strong wind.
                   theta_mean: the 'wind direction' slider; a change glides at GLIDE_DEG_S (a frontal
                   shift of 20 deg takes 40 s).
  yaw error        e = wrap(theta - phi_nac) in (-180, 180] deg  (phi_nac: nacelle position, the
                   compass direction the rotor faces)
  rotor            the turbine of step 04 works in U_eff = U cos^(p/3) e, so below rated P ~ U_eff^3
                   falls as cos^p e and above rated your pitch loop makes it up; the thrust falls as
                   cos^q e (sources.SupervisedTurbine).  p and q from YOUR fit_cos_exponent on the
                   visible yawed-BEM tables (power and thrust over their aligned values).
                   Simplification: the per-blade, azimuth-dependent loads of yaw (and shear) come in
                   step 09b.
  controller       YOUR industrial_step or pi_step, sampled every dt_c = 0.5 s (the visible cases'
                   interval) on the measured direction theta and the heading phi_nac, with the
                   settings of family U's visible cases; between samples the nacelle turns at the
                   commanded rate:  d phi_nac / dt = rate (deg/s).  Selector 0 = manual (the nacelle
                   slider), 1 = industrial, 2 = PI.
  score            YOUR yaw_metrics every 10 s on the last 10 min of (e, rate): the mean power ratio
                   mean(cos^p e), yaw travel, drive starts, time yawing, rms error.

Inputs: the source of steps 04-08 (sources.SupervisedTurbine at its base) and homework.yaw_data's
result.  Units: deg, deg/s, s, m/s.  Packages: numpy.
"""

# ---------------------------------------------------------------------------
# 0. Imports
# ---------------------------------------------------------------------------
import math

import numpy as np

from windviz.live import sources


def wrap(a):
    """An angle (deg) wrapped to (-180, 180]."""
    return -((-(a + 180.0)) % 360.0) + 180.0


def sigma_theta(U):
    """Standard deviation of the wind direction (rad) at mean speed U (m/s): atan(sigma_v / U) with
    sigma_v = 0.8 sigma_1 (IEC 61400-1 ed. 3, 6.3.1.3, normal turbulence, class B)."""
    from windviz.live import homework
    U = max(float(U), 1.0)
    return math.atan(0.8 * float(homework.sigma_iec(U)) / U)


class YawControl:
    """Yaw control on a running turbine (module header).  inner: the step 04-08 source; yd:
    homework.yaw_data's result."""

    FORWARD = sources.BladeLoads.FORWARD
    GLIDE_DEG_S = 0.5                       # fastest change of the mean wind direction (deg/s)
    WINDOW_S = 600.0                        # the running score's window (s)
    MODES = ("manual", "industrial", "PI")

    # ------------------------------------------------------------------
    # 1. Set-up: the turbine(s) it steers, sliders and signals
    # ------------------------------------------------------------------
    def __init__(self, inner, yd, controller=1, theta0=None):
        object.__setattr__(self, "inner", inner)
        from windviz.live import layer
        from windviz.live import damping
        self.yd = yd
        self.base = layer(inner, sources.SupervisedTurbine)
        if self.base is None:
            raise ValueError("yaw control needs your whole controller (step 04)")
        td = layer(inner, damping.TowerDamping)
        self.others = [td.twin_base] if td is not None else []     # step 08's twin: same wind, same heading
        self.dt_s, self.yaw0 = inner.dt_s, inner.yaw0
        self.p, self.q = float(yd["p"]), float(yd["q"])
        self.ctl0 = int(controller)
        self.theta00 = self.yaw0 if theta0 is None else float(theta0) % 360.0
        self.schedule = []                                          # [(t_s, key, value)], from view start
        d = np.asarray(yd["direction"], float)
        self._d, self._dd = (d - d.mean()).tolist(), float(yd["dt_s"])
        self._s8 = sigma_theta(8.0)
        rate = max(float(yd["industrial"]["rate_deg_s"]), float(yd["pi"]["rate_deg_s"]))
        self.groups = dict(getattr(inner, "groups", {}))
        self.inputs = list(inner.inputs)
        for k, inp in enumerate(self.inputs):                       # the nacelle slider: manual mode only
            if inp["key"] == "yaw":
                self.inputs[k] = dict(inp, label="nacelle position (manual mode: 0 below)")
        self.inputs += [
            {"key": "wind_dir", "label": "wind direction (from), mean", "unit": "deg", "min": 0.0, "max": 359.0,
             "step": 1.0, "value": round(self.theta00, 1)},
            {"key": "ctl", "label": "yaw controller: 0 manual, 1 your industrial_step, 2 your pi_step", "unit": "",
             "min": 0.0, "max": 2.0, "step": 1.0, "value": float(self.ctl0)}]
        U_ = "U"
        span = 120.0                                                # deg shown on the direction chart
        ch = dict(inner.channels)
        ch.update({
            "theta": {"label": "wind direction (from)", "sym": "theta", "unit": "deg", "family": U_, "span": span},
            "theta_mean": {"label": "wind direction (from), mean", "sym": "theta_mean", "unit": "deg", "family": U_,
                           "span": span},
            "phi_nac": {"label": "nacelle position (rotor faces)", "sym": "phi_nac", "unit": "deg", "family": U_,
                        "span": span},
            "yaw_err": {"label": "yaw error", "sym": "e", "unit": "deg", "family": U_, "min": -30.0, "max": 30.0},
            "yaw_err_f": {"label": "yaw error filtered by your controller", "sym": "e_f", "unit": "deg", "family": U_,
                          "min": -30.0, "max": 30.0},
            "yaw_rate": {"label": "yaw rate (your controller's command)", "sym": "phi_nac'", "unit": "deg/s",
                         "family": U_, "min": -1.2 * rate, "max": 1.2 * rate},
            "cos_p": {"label": "power ratio cos^p e (your p = %.2f)" % self.p, "sym": "cos^p e", "unit": "",
                      "family": U_, "min": 0.0, "max": 1.0},
            "cos_p_mean": {"label": "power ratio, 10-min mean (your yaw_metrics)", "sym": "mean cos^p e", "unit": "",
                           "family": U_, "min": 0.0, "max": 1.0},
            "yaw_travel": {"label": "yaw travel in the last 10 min (your yaw_metrics)", "sym": "travel", "unit": "deg",
                           "family": U_, "min": 0.0},
            "yaw_starts": {"label": "yaw-drive starts in the last 10 min (your yaw_metrics)", "sym": "starts", "unit": "",
                           "family": U_, "min": 0.0},
            "yaw_time": {"label": "time yawing in the last 10 min (your yaw_metrics)", "sym": "t_yaw", "unit": "%",
                         "family": U_, "min": 0.0, "max": 100.0},
            "U_eff": {"label": "rotor wind U cos^(p/3) e (what the rotor works in)", "sym": "U_eff", "unit": "m/s",
                      "family": U_}})
        if "max" in ch.get("U", {}):
            ch["U_eff"]["max"] = ch["U"]["max"]
        self.channels = ch
        w = dict(self.groups.get("wind", {"label": "wind", "members": ["U"], "names": ["rotor-averaged"]}))
        w = dict(w, members=list(w["members"]) + ["U_eff"], names=list(w["names"]) + ["rotor, yawed"])
        self.groups.update({
            "wind": w,
            "direction": {"label": "wind direction and nacelle", "members": ["theta", "theta_mean", "phi_nac"],
                          "names": ["wind (from)", "mean", "nacelle"]},
            "yaw error": {"label": "yaw error", "members": ["yaw_err", "yaw_err_f"], "names": ["actual", "filtered"]},
            "power ratio": {"label": "power ratio cos^p e", "members": ["cos_p", "cos_p_mean"],
                            "names": ["now", "10-min mean"]}})
        self.reset_yaw()

    # attribute handling as in sources.BladeLoads: the inner source does the simulating
    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "inner"), name)

    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name in self.FORWARD:
            setattr(self.inner, name, value)

    # ------------------------------------------------------------------
    # 2. Controls
    # ------------------------------------------------------------------
    def set(self, key, value):
        if key in ("wind_dir", "theta"):
            self.theta_target = float(value) % 360.0
        elif key == "ctl":
            self.ctl = int(np.clip(round(float(value)), 0, 2))
            self.cstate, self.rate = None, 0.0
        else:
            self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.reset_yaw()

    def reset_yaw(self):
        """Wind direction, controller and score back to their starting values."""
        self.theta_mean = self.theta_target = self.theta00
        self.ctl, self.cstate, self.rate, self.err_f = self.ctl0, None, 0.0, 0.0
        self.t_view, self.t_ctl, self.n = 0.0, 0.0, 0
        self.done = 0                                               # schedule entries applied
        self.h_e, self.h_r = [], []
        self.metrics = {"power_ratio_mean": 1.0, "yaw_travel_deg": 0.0, "n_starts": 0, "time_yawing_s": 0.0}
        self.unwrap = None                                          # (theta, phi) unwrapped for the charts
        for b in [self.base] + self.others:                         # nacelle into the mean wind
            b.yaw_pq = (self.p, self.q)
            b.wind_from = b.yaw = self.theta_mean

    # ------------------------------------------------------------------
    # 3. One step: wind direction, your controller, the nacelle, the turbine
    # ------------------------------------------------------------------
    def direction(self, t):
        """The wind direction (deg, from) at view time t (s) (module header)."""
        d = self._d
        if not d or self.base.turb <= 0.0:
            return self.theta_mean
        N = int(round(10.0 / self._dd))                             # cross-fade the loop over 10 s
        L = len(d) - N
        x = (t / self._dd) % L
        i = int(x)

        def at(k):
            k %= L
            if k < N:                                               # fade the record's end into its start
                w = k / N
                return w * d[k] + (1.0 - w) * d[L + k]
            return d[k]
        dv = at(i) + (x - i) * (at(i + 1) - at(i))
        return self.theta_mean + self.base.turb * sigma_theta(self.base.U_mean) / self._s8 * dv

    def step(self):
        h = self.dt_s
        while self.done < len(self.schedule) and self.schedule[self.done][0] <= self.t_view:
            _, key, value = self.schedule[self.done]                # the script's opening scene
            self.set(key, value)
            self.done += 1
        g = self.GLIDE_DEG_S * h
        self.theta_mean += float(np.clip(wrap(self.theta_target - self.theta_mean), -g, g))
        theta = self.direction(self.t_view)
        b = self.base
        # YOUR controller, every dt_c (its interval in the visible cases), on the measured direction
        if self.ctl > 0 and self.t_view >= self.t_ctl - 1e-9:
            dt_c = float(self.yd["dt_s"])
            fn, prm = (self.yd["industrial_step"], self.yd["industrial"]) if self.ctl == 1 else \
                      (self.yd["pi_step"], self.yd["pi"])
            out, self.cstate = fn(self.cstate, float(theta % 360.0), float(b.yaw), dt_c, dict(prm))
            r, ef = float(out["rate_deg_s"]), float(out["error_f_deg"])
            lim = float(prm["rate_deg_s"])
            self.rate = float(np.clip(r, -lim, lim)) if math.isfinite(r) else 0.0
            self.err_f = ef if math.isfinite(ef) else 0.0
            self.t_ctl = self.t_view + dt_c
        elif self.ctl == 0:
            self.rate, self.err_f = 0.0, 0.0
        # the nacelle turns at the commanded rate; every turbine sees the same wind direction
        for tb in [b] + self.others:
            tb.yaw = (tb.yaw + self.rate * h) % 360.0
            tb.wind_from = theta % 360.0
        st = self.inner.step()
        self.t_view += h
        self.n += 1
        e = wrap(theta - b.yaw)
        c = max(math.cos(math.radians(e)), 0.0)
        # the running score: YOUR yaw_metrics every 10 s on the last 10 min (at the controller's interval)
        every = max(1, int(round(float(self.yd["dt_s"]) / h)))
        if self.n % every == 0:
            self.h_e.append(e)
            self.h_r.append(self.rate)
            win = int(round(self.WINDOW_S / float(self.yd["dt_s"])))
            if len(self.h_e) > win:
                del self.h_e[:len(self.h_e) - win]
                del self.h_r[:len(self.h_r) - win]
        if self.n % int(round(10.0 / h)) == 0 and len(self.h_e) >= 4:
            try:
                m = self.yd["yaw_metrics"](list(self.h_e), list(self.h_r), float(self.yd["dt_s"]), self.p)
                self.metrics = {k: float(m[k]) for k in ("power_ratio_mean", "yaw_travel_deg", "n_starts", "time_yawing_s")}
            except Exception:                                       # noqa: BLE001 (keep the last score)
                pass
        # unwrapped angles for the charts (no jump at north)
        if self.unwrap is None:
            self.unwrap = [self.theta00 + wrap(x - self.theta00) for x in (theta, b.yaw, self.theta_mean)]
        else:
            for k, x in enumerate((theta, b.yaw, self.theta_mean)):
                self.unwrap[k] += wrap(x - self.unwrap[k])
        win_s = max(1.0, min(self.WINDOW_S, len(self.h_e) * float(self.yd["dt_s"])))
        v = st["values"]
        v.update({"theta": self.unwrap[0], "phi_nac": self.unwrap[1], "theta_mean": self.unwrap[2],
                  "wind_dir": self.theta_mean % 360.0, "yaw_err": e, "yaw_err_f": self.err_f,
                  "yaw_rate": self.rate, "cos_p": c ** self.p, "cos_p_mean": self.metrics["power_ratio_mean"],
                  "yaw_travel": self.metrics["yaw_travel_deg"], "yaw_starts": self.metrics["n_starts"],
                  "yaw_time": 100.0 * self.metrics["time_yawing_s"] / win_s})
        return st
