"""
windviz.live.fatigue -- level 10: the RUNNING FATIGUE LIFE of the turbine, by YOUR module-I and
module-Q functions.

Purpose
-------
Every minute a turbine runs it makes energy and spends some of its fatigue life.  Until level 10 the
view showed the loads; now it counts what they cost the steel: how fast the tower-base weld is using
its design life right now (faster or slower than the design assumed), how much design life the time
watched so far has used, and what the wind bins visited so far say about the whole life.  With
level 08 underneath, the undamped twin's tower does the same in the same wind, so the dampers' worth
is read in design-life hours.

Method (IEC 61400-1 ed. 3, 7.6.3 and Annex G; EN 1993-1-9 (2005), 7 and Table 3.1; Miner 1945;
ASTM E1049-85 rainflow counting; course modules I and Q)
------
  histories     the tower-base moments of the vibrating turbine (level 07b), sampled every
                SAMPLE_S:  fore-aft M_fa = the flexible tower's base moment, side-side
                M_ss = k_ss x_ss H (the side-side modal stiffness times the tower-top sway times
                the tower height); the blade-1 root flap moment M_root (vibrating)
  DEL           YOUR fatigue_del (I) of the last WINDOW_S of history (or less at the start), with
                n_eq = n_eq_10min x T / 600 s equivalent cycles in a history of T seconds, so every
                DEL is "per n_eq_10min cycles in 10 minutes", the convention of module Q:
                    DEL = ( sum_i n_i S_i^m / n_eq )^(1/m)     (rainflow ranges S_i, counts n_i)
                slope m: the weld's S-N slope (Q's case, m = 3) for the tower, m = 10 for the blade
  damage rate   YOUR lifetime_recheck (Q) with that one DEL as if it held for the whole design life:
                    S = gamma_F DEL / W,   N = 2e6 (dsigma_C / (gamma_M S))^m,
                    D = (life x 365.25 x 24 x 6) n_eq_10min / N
                D is the DAMAGE RATE relative to the design: D = 1 uses the life exactly as fast as
                the design life allows; D = 3 uses it three times as fast.  The design-life time
                used while the view runs for dt is D dt (so 10 minutes at D = 3 use 30 minutes of the
                20- or 25-year life).
  life used     sum of D dt over the view (hours), beside the hours watched
  wind bins     every completed WINDOW_S window is filed by its mean wind into the 2-m/s bins of
                module I (edges from I's visible case); a bin's DEL is the Miner average of its
                windows, (mean DEL^m)^(1/m).  YOUR rayleigh_bins (I) gives each bin's share of the
                year at the site's mean wind V_ave (slider), and YOUR lifetime_recheck sums the
                design-life damage over the bins visited so far.  Bins not visited count zero, so the
                projection is a lower bound until the wind has been everywhere; the share of the year
                the visited bins cover is shown with it.
  blade root    the lifetime DEL of the blade root (m = 10, 1e7 cycles, as module I): YOUR
                fatigue_del of the last window of each visited bin, repeated p_bin x (windows in the
                design life) times
Simplifications: the tower-base weld is one detail at the extreme fiber (fore-aft and side-side are
checked separately, not combined around the circumference); the blade root has no S-N detail here
(its DEL is shown, its damage is not); the wind direction distribution is not used (all wind from
one side).

Inputs: the source of level 07b or 08 (dynamics.TurbineDynamics inside) and homework.fatigue_data's
result.  Units: N m inside, MN m on the page; h; years.  Packages: numpy.
"""

# ---------------------------------------------------------------------------
# 0. Imports
# ---------------------------------------------------------------------------
import math

import numpy as np

from windviz.live import sources


class FatigueLife:
    """The running fatigue life (module header).  inner: the level-07b/08 source; fd:
    homework.fatigue_data's result."""

    FORWARD = sources.BladeLoads.FORWARD
    SAMPLE_S = 0.2                          # history sample interval (s): 5 per second resolves the
                                            # tower (0.2-0.3 Hz) and blade flap (about 0.7 Hz) cycles
    WINDOW_S = 600.0                        # DEL window (s), the IEC 10-minute convention
    UPDATE_S = 30.0                         # how often the running DELs and damage rates are recomputed (s)
    MIN_S = 60.0                            # shortest history worth counting (s)

    # ------------------------------------------------------------------
    # 1. Set-up: the turbine(s) it watches, sliders and signals
    # ------------------------------------------------------------------
    def __init__(self, inner, fd):
        object.__setattr__(self, "inner", inner)
        from windviz.live import damping, dynamics, layer
        self.fd = fd
        self.td = layer(inner, dynamics.TurbineDynamics)
        if self.td is None:
            raise ValueError("the running fatigue life needs the vibrating turbine (level 07b)")
        tw = layer(inner, damping.TowerDamping)
        self.twin_td = tw.twin_td if tw is not None else None
        self.dt_s, self.yaw0 = inner.dt_s, inner.yaw0
        self.every = max(1, int(round(self.SAMPLE_S / self.dt_s)))
        self.n_win = int(round(self.WINDOW_S / (self.every * self.dt_s)))
        self.edges = list(fd["edges_m_s"])
        self.V_ave = float(fd["V_ave_m_s"])
        self.p_bins = list(fd["p_bins"])
        self.N_life = fd["life_years"] * 365.25 * 24 * 6           # 10-minute windows in the design life
        self.groups = dict(getattr(inner, "groups", {}))
        self.inputs = list(inner.inputs) + [
            {"key": "V_ave", "label": "site mean wind V_ave (your rayleigh_bins: the share of the year in each bin)",
             "unit": "m/s", "min": 5.0, "max": 11.0, "step": 0.5, "value": round(self.V_ave, 1)}]
        twin = self.twin_td is not None
        life = "%g-year" % fd["life_years"]
        ch = dict(inner.channels)
        Qf, If = "Q", "I"
        ch.update({
            "D_fa": {"label": "tower-base weld, fore-aft: damage rate / design (your lifetime_recheck; 1 = as designed)",
                     "sym": "D_fa", "unit": "", "family": Qf, "min": 0.0},
            "D_ss": {"label": "tower-base weld, side-side: damage rate / design (your lifetime_recheck)",
                     "sym": "D_ss", "unit": "", "family": Qf, "min": 0.0},
            "used_h": {"label": "design life used since the view started (the larger of fore-aft and side-side)",
                       "sym": "t_used", "unit": "h", "family": Qf, "min": 0.0},
            "run_h": {"label": "time run since the view started", "sym": "t_run", "unit": "h", "family": Qf, "min": 0.0},
            "DEL_fa10": {"label": "tower-base fore-aft DEL, last 10 min (your fatigue_del, m = %g)" % fd["m_weld"],
                         "sym": "DEL_fa", "unit": "MN m", "family": If, "min": 0.0},
            "DEL_ss10": {"label": "tower-base side-side DEL, last 10 min (your fatigue_del, m = %g)" % fd["m_weld"],
                         "sym": "DEL_ss", "unit": "MN m", "family": If, "min": 0.0},
            "DEL_root10": {"label": "blade-1 root flap DEL, last 10 min (your fatigue_del, m = %g)" % fd["m_blade"],
                           "sym": "DEL_root", "unit": "MN m", "family": If, "min": 0.0},
            "life_proj": {"label": "projected life of the weld from the wind bins visited (your rayleigh_bins and "
                                   "lifetime_recheck; a lower bound until all bins are visited)",
                          "sym": "life", "unit": "years", "family": Qf, "min": 0.0},
            "D_life": {"label": "design-life (%s) damage of the weld from the bins visited" % life,
                       "sym": "D_life", "unit": "", "family": Qf, "min": 0.0},
            "coverage": {"label": "share of the year in the wind bins visited (your rayleigh_bins)",
                         "sym": "p_visited", "unit": "%", "family": If, "min": 0.0, "max": 100.0},
            "DEL_root_life": {"label": "blade-1 root lifetime DEL from the bins visited (your fatigue_del, m = %g, "
                                       "%.0e cycles)" % (fd["m_blade"], 1e7),
                              "sym": "DEL_root,life", "unit": "MN m", "family": If, "min": 0.0}})
        if twin:
            ch.update({
                "D_fa_twin": {"label": "undamped twin, fore-aft: damage rate / design", "sym": "D_fa,twin", "unit": "",
                              "family": Qf, "min": 0.0},
                "D_ss_twin": {"label": "undamped twin, side-side: damage rate / design", "sym": "D_ss,twin", "unit": "",
                              "family": Qf, "min": 0.0},
                "used_h_twin": {"label": "undamped twin: design life used since the view started", "sym": "t_used,twin",
                                "unit": "h", "family": Qf, "min": 0.0}})
        self.channels = ch
        self.groups.update({
            "damage rate": {"label": "tower-base weld: damage rate / design (1 = uses the life as designed)",
                            "members": ["D_fa", "D_ss"] + (["D_fa_twin", "D_ss_twin"] if twin else []),
                            "names": ["fore-aft", "side-side"] + (["fore-aft, twin", "side-side, twin"] if twin else [])},
            "life used": {"label": "design life used against time run",
                          "members": ["used_h", "run_h"] + (["used_h_twin"] if twin else []),
                          "names": ["life used", "time run"] + (["life used, twin"] if twin else [])},
            "tower DEL": {"label": "tower-base DEL, last 10 min", "members": ["DEL_fa10", "DEL_ss10"],
                          "names": ["fore-aft", "side-side"]}})
        self.errors = []                                            # your functions' failures (first few)
        self.reset_fatigue()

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
        if key == "V_ave":
            self.V_ave = float(value)
            p = self._call("rayleigh_bins", edges_m_s=self.edges, V_ave_m_s=self.V_ave)
            if p is not None:
                self.p_bins = [float(x) for x in np.ravel(p["p"])]
                self._project()
        else:
            self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.reset_fatigue()

    def reset_dyn(self):
        self.inner.reset_dyn()
        self.reset_fatigue()

    def reset_fatigue(self):
        """Histories, windows, bins and counters back to zero."""
        self.n = 0
        self.h = {k: [] for k in ("fa", "ss", "root", "U", "fa_t", "ss_t")}
        self.win = {k: [] for k in ("fa", "ss", "root", "U")}         # the current non-overlapping window
        self.bins = {}                                              # bin index -> {"del_fa_m": [...], ...}
        self.vals = {k: 0.0 for k in self.channels if k not in self.inner.channels}
        self.vals["life_proj"] = 0.0
        self.used = self.used_t = self.run = 0.0                    # s

    # ------------------------------------------------------------------
    # 3. Your functions, guarded
    # ------------------------------------------------------------------
    def _call(self, fn, **kw):
        try:
            return self.fd[fn](**kw)
        except Exception as e:                                      # noqa: BLE001 (any student error)
            if len(self.errors) < 3:
                self.errors.append("your %s failed (%s: %s)" % (fn, type(e).__name__, e))
            return None

    def _del(self, hist, m, T):
        """DEL of one history (N m) at n_eq_10min cycles per 10 minutes (module header)."""
        if len(hist) < 2 or max(hist) - min(hist) <= 0.0:
            return 0.0
        n_eq = self.fd["n_eq_10min"] * T / 600.0
        r = self._call("fatigue_del", histories=[list(hist)], repeats=[1.0], m=m, n_eq=n_eq)
        x = float(np.ravel(r["DEL"])[0]) if r is not None else float("nan")
        return x if math.isfinite(x) else 0.0

    def _damage(self, dels, probs):
        """(design-life damage, life in years) of the weld for DELs per bin and their probabilities."""
        f = self.fd
        if not dels or max(dels) <= 0.0:
            return 0.0, float("inf")
        r = self._call("lifetime_recheck", DEL_bins_Nm=list(dels), probs=list(probs), n_eq_10min=f["n_eq_10min"],
                       life_years=f["life_years"], W_m3=f["W_m3"], dsigma_C_Pa=f["dsigma_C_Pa"], m=f["m_weld"],
                       gamma_F=f["gamma_F"], gamma_M=f["gamma_M"])
        if r is None:
            return 0.0, float("inf")
        D = float(np.ravel(r["damage"])[0])
        return (D, f["life_years"] / D if D > 0 else float("inf")) if math.isfinite(D) else (0.0, float("inf"))

    # ------------------------------------------------------------------
    # 4. The running estimate (every UPDATE_S) and the wind bins (every WINDOW_S)
    # ------------------------------------------------------------------
    def _update(self):
        T = len(self.h["fa"]) * self.every * self.dt_s
        if T < self.MIN_S:
            return
        mw, mb = self.fd["m_weld"], self.fd["m_blade"]
        v = self.vals
        dfa, dss = self._del(self.h["fa"], mw, T), self._del(self.h["ss"], mw, T)
        v["DEL_fa10"], v["DEL_ss10"] = dfa / 1e6, dss / 1e6
        v["DEL_root10"] = self._del(self.h["root"], mb, T) / 1e6
        v["D_fa"], v["D_ss"] = self._damage([dfa], [1.0])[0], self._damage([dss], [1.0])[0]
        if self.twin_td is not None:
            v["D_fa_twin"] = self._damage([self._del(self.h["fa_t"], mw, T)], [1.0])[0]
            v["D_ss_twin"] = self._damage([self._del(self.h["ss_t"], mw, T)], [1.0])[0]

    def _close_window(self):
        """File the completed window into its wind bin and redo the projection."""
        U = float(np.mean(self.win["U"]))
        j = next((k for k in range(len(self.edges) - 1) if self.edges[k] <= U < self.edges[k + 1]), None)
        if j is not None:
            T = self.WINDOW_S
            mw = self.fd["m_weld"]
            b = self.bins.setdefault(j, {"fa": [], "ss": [], "root_hist": None})
            b["fa"].append(self._del(self.win["fa"], mw, T))
            b["ss"].append(self._del(self.win["ss"], mw, T))
            b["root_hist"] = list(self.win["root"])
            self._project()
        for k in self.win:
            self.win[k] = []

    def _project(self):
        """The design-life damage and the life from the bins visited (module header)."""
        if not self.bins:
            return
        mw, js = self.fd["m_weld"], sorted(self.bins)
        p = [self.p_bins[j] if j < len(self.p_bins) else 0.0 for j in js]
        best = (0.0, float("inf"))
        for side in ("fa", "ss"):                                   # the worse of fore-aft and side-side
            dels = [float(np.mean(np.asarray(self.bins[j][side]) ** mw)) ** (1.0 / mw) for j in js]
            r = self._damage(dels, p)
            if r[0] > best[0]:
                best = r
        v = self.vals
        v["D_life"], v["life_proj"] = best[0], (best[1] if math.isfinite(best[1]) else 0.0)
        v["coverage"] = 100.0 * sum(p)
        hs = [self.bins[j]["root_hist"] for j in js]
        reps = [pj * self.N_life for pj in p]
        ok = [k for k, hh in enumerate(hs) if hh and max(hh) > min(hh) and reps[k] > 0]
        if ok:
            r = self._call("fatigue_del", histories=[hs[k] for k in ok], repeats=[reps[k] for k in ok],
                           m=self.fd["m_blade"], n_eq=1.0e7)
            if r is not None:
                x = float(np.ravel(r["DEL"])[0])
                v["DEL_root_life"] = x / 1e6 if math.isfinite(x) else 0.0

    # ------------------------------------------------------------------
    # 5. One step
    # ------------------------------------------------------------------
    def step(self):
        h = self.dt_s
        st = self.inner.step()
        vals = st["values"]
        td = self.td
        self.n += 1
        self.run += h
        v = self.vals
        self.used += max(v.get("D_fa", 0.0), v.get("D_ss", 0.0)) * h
        if self.twin_td is not None:
            self.used_t += max(v.get("D_fa_twin", 0.0), v.get("D_ss_twin", 0.0)) * h
        if self.n % self.every == 0 and td.x is not None:
            fa = float(td.Mdyn)
            ss = float(td.k_modal[1] * td.x[1]) * td.H
            root = 1e6 * float(vals.get("M_root_dyn", vals.get("M_root", 0.0)))
            U = float(vals.get("U", 0.0))
            for k, x in (("fa", fa), ("ss", ss), ("root", root), ("U", U)):
                self.h[k].append(x)
                self.win[k].append(x)
            if self.twin_td is not None and self.twin_td.x is not None:
                tt = self.twin_td
                self.h["fa_t"].append(float(tt.Mdyn))
                self.h["ss_t"].append(float(tt.k_modal[1] * tt.x[1]) * tt.H)
            for lst in self.h.values():
                if len(lst) > self.n_win:
                    del lst[:len(lst) - self.n_win]
            if len(self.win["fa"]) >= self.n_win:
                self._close_window()
        if self.n % int(round(self.UPDATE_S / h)) == 0:
            self._update()
        v["used_h"], v["run_h"] = self.used / 3600.0, self.run / 3600.0
        if self.twin_td is not None:
            v["used_h_twin"] = self.used_t / 3600.0
        vals.update(v)
        return st
