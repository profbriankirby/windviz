"""
windviz.live.ipc -- level 09b: INDIVIDUAL PITCH CONTROL by YOUR family-S functions on the
running turbine.

Purpose
-------
Until level 09b the wind was uniform over the rotor and the three blades shared one pitch.  Now the
wind is faster at the top of the rotor (shear), crosses the rotor at an angle when the nacelle is
misaligned (yaw error), and carries slow eddies bigger than the rotor (turbulence gradients), so each
blade's root flap moment rises and falls once per revolution (1P).  Your controller measures the
three moments, turns them into a tilt and a yaw moment (Coleman), and pitches each blade a little
differently to cancel them.  Watch the 1P load and its fatigue fall when you switch it on, and the
pitch offsets it costs.

Method (module S; Bossanyi 2003, Wind Energy 6:119-128; Burton et al. 2011, Wind Energy Handbook,
Sec. 8.5; van Engelen 2006, ECN-RX--06-068)
------
  azimuth          blade 1 at psi_1 (rad, psi = 0: blade up, increasing as the rotor turns:
                   clockwise seen from upwind); the page's blade k (0, 1, 2) at psi_1 - 2 pi k / 3, so
                   your blades i = 0, 1, 2 at psi_1 + 2 pi i / 3 are the page's blades 0, 2, 1.
  wind at a blade  section s (radius r_s) of the blade at azimuth psi:
                   height above the hub  z = r_s cos psi; across the rotor  y = -r_s sin psi
                   normal wind    U_n = U_eff (1 + z / z_hub)^alpha / k_alpha
                                        + g_v(t) z / R + g_h(t) y / R
                       U_eff    the rotor wind of levels 04-09 (with the yaw loss of level 09)
                       alpha    shear exponent (slider; power law, IEC 61400-1 ed. 3, 6.3.1.2),
                                k_alpha its mean over the rotor disk (so the rotor average stays U_eff)
                       g_v, g_h vertical and horizontal gradients of the turbulence at the tip (m/s):
                                the hub-point turbulence record of module H's visible case read at
                                two other times (one and two thirds of the record later: nearly
                                independent), scaled to sigma_g = s sigma_1(U) c_g,
                                c_g = sqrt((1 - rho(2R)) / 2), rho(D) the correlation of two points D
                                apart: the IEC Kaimal spectrum weighted by the IEC coherence
                                Coh(D, f) = exp(-12 sqrt((f D / U)^2 + (0.12 D / L_c)^2)),
                                L_c = 8.1 Lambda_1 (IEC 61400-1 ed. 3, Annex B; an estimate: the
                                coherence is used as the correlation of the two winds)
                   tangential     V_t = Omega r_s - U sin(e) cos psi  (yaw error e: the crossflow
                                U sin e adds to or takes from the blade's own speed -- the advancing
                                and retreating blade; the skewed wake's extra induction is left out)
  section load     Fn'_s = fn(lambda_s, beta + dbeta_k; s) U_n^2,  lambda_s = V_t R / (r_s U_n)
                   fn: YOUR BEM's section loads (module T, bem_sections) tabulated over (lambda, beta)
                   in level 05 (homework.section_tables).  Each section is taken in equilibrium with
                   its own wind (quasi-steady, as in module S's plant), at its own pitch.
  root moment      M_k = YOUR flap_moment(r, Fn'_k, r_hub) at the root (module J), for each blade
                   (with your pitch offsets when IPC is on; compare by switching IPC off and on)
  tilt and yaw     YOUR coleman(M, psi_1): M_tilt = (2/3) sum M_i cos psi_i, M_yaw = (2/3) sum M_i sin psi_i
  controller       YOUR ipc_step every dt (S's visible interval, 0.1 s) with gains from YOUR
                   flap_sensitivity and ipc_gains at the present operating point (every 5 s):
                       dFn/dbeta along the span from the same table (central difference in pitch),
                       dM/dbeta = flap_sensitivity(r, dr, dFn/dbeta, r_hub),
                       K_i, omega_lp = ipc_gains(dM/dbeta, Omega, f_bw, f_lp)
                   (f_bw, f_lp, offset and rate limits from S's visible cases).  The offsets are
                   added to your collective pitch, and the page draws each blade at its own pitch.
  1P analysis      YOUR load_1p on blade 1's moment over the last 120 s, every
                   5 s: amplitude of the 1P harmonic and DEL (slope m from S's case) for n_eq in
                   S's convention (its visible case: 600 cycles for 120 s, i.e. 5 per second of
                   history), so the readouts compare with module S's published values.  The rotor speed wanders in turbulence, so
                   load_1p (which fits cos(Omega t) at one Omega) is given the 'azimuth time'
                   t* = psi_1 / Omega (psi_1 unwrapped): Omega t* is then exactly the azimuth and
                   the fit finds the 1P harmonic however the speed varies (the DEL does not depend
                   on the times).  One sample per controller interval: the given rainflow needs
                   distinct neighbors to find turning points (held values hide them).
The insets (when your BEM's tables of every section have the flow angles, i.e. always with
homework.section_tables):
  flow at a section  from the same table at the section's own lambda_s and pitch beta + dbeta_k:
                     a, a', phi, alpha, Ft'/U^2 (YOUR bem_sections); twist theta_s = phi - alpha - beta
                     (the table's own relation alpha = phi - (theta + beta))
  aerodynamic inset  BLADE 1 at the inset's radius (2/3 R) in its OWN wind: axial U_n (1 - a),
                     tangential V_t (1 + a'), U_rel, phi, alpha, Fn', Ft' (replaces the rotor-averaged
                     values of sources.section_state)
  IPC inset          state["ipc"]: each blade's U_n, alpha, Fn' at 16 stations r/R 0.20-0.98, blade
                     1's phi and theta + beta + dbeta_1 there, blade 1's azimuth, the moments and
                     offsets; the page draws the rotor seen from upwind colored by one of them, the
                     1P load center psi = atan2(M_yaw, M_tilt), and blade 1 through one turn.
Simplifications (stated on the page): the pitch offsets do not change the rotor's torque and thrust
(they average out over a revolution); the per-blade moments are quasi-static (no blade flap
dynamics in this layer); tower shadow and the skewed wake are left out.

Inputs: the source of levels 05-09 (sources.BladeLoads below it, sources.SupervisedTurbine at its
base, yaw.YawControl when level 09 is on) and homework.ipc_data's result.
Units: m, m/s, rad (deg on the page), N m (MN m on the page), s.  Packages: numpy.
"""

# ---------------------------------------------------------------------------
# 0. Imports
# ---------------------------------------------------------------------------
import math

import numpy as np

from windviz.live import sources


def coherence_factor(D, U, z_hub):
    """c_g = sqrt((1 - rho) / 2): the standard deviation of the turbulence's linear gradient (its
    value at the tip, m/s) over that of the point wind, from the correlation rho of two points a
    distance D (m) apart at mean speed U (m/s) (module header; IEC 61400-1 ed. 3, Annex B: Kaimal
    spectrum L_k = 8.1 Lambda_1, coherence scale L_c = 8.1 Lambda_1, Lambda_1 = 0.7 min(z_hub, 60 m))."""
    U = max(float(U), 1.0)
    lam1 = 0.7 * min(float(z_hub), 60.0)                   # turbulence scale parameter (m)
    Lk = Lc = 8.1 * lam1                                   # integral scale and coherence scale (m)
    f = np.logspace(-4, 1, 600)                            # Hz
    S = (4.0 * Lk / U) / (1.0 + 6.0 * f * Lk / U) ** (5.0 / 3.0)   # Kaimal shape (sigma^2 cancels)
    coh = np.exp(-12.0 * np.sqrt((f * D / U) ** 2 + (0.12 * D / Lc) ** 2))
    rho = float(np.trapezoid(S * coh, f) / np.trapezoid(S, f)) if hasattr(np, "trapezoid") else \
        float(np.trapz(S * coh, f) / np.trapz(S, f))
    return math.sqrt(max(0.0, 1.0 - rho) / 2.0)


class IndividualPitch:
    """Individual pitch control on a running turbine (module header).  inner: the level 05-09 source;
    idata: homework.ipc_data's result; z_hub: hub height (m)."""

    FORWARD = sources.BladeLoads.FORWARD
    WINDOW_S = 120.0                        # the 1P analysis window (s; as module S's cases)
    GAIN_EVERY_S = 5.0                      # gains recomputed at the operating point this often (s)

    # ------------------------------------------------------------------
    # 1. Set-up: sections, sliders and signals
    # ------------------------------------------------------------------
    def __init__(self, inner, idata, z_hub, alpha=0.2, on=0):
        object.__setattr__(self, "inner", inner)
        from windviz.live import layer
        from windviz.live import yaw as _yaw
        self.idata, self.z_hub = idata, float(z_hub)
        self.base = layer(inner, sources.SupervisedTurbine)
        self.bl = layer(inner, sources.BladeLoads)
        if self.base is None or self.bl is None:
            raise ValueError("individual pitch control needs your whole controller (level 04) and blade loads (level 05)")
        self.yc = layer(inner, _yaw.YawControl)
        self.dt_s, self.yaw0 = inner.dt_s, inner.yaw0
        self.R, self.B = float(self.base.R), int(self.base.B)
        # the sections of your BEM (level 05) and their widths (midpoints; the hub and the tip close the ends)
        r = np.asarray(self.bl.r_all, float)
        edges = np.concatenate(([self.bl.r_hub], 0.5 * (r[1:] + r[:-1]), [self.R]))
        self.r, self.dr, self.r_hub = r, np.diff(edges), float(self.bl.r_hub)
        self.Lg, self.Pg = (np.asarray(g, float) for g in self.bl.grid)
        self.Z = self.bl.fn_all                                     # (n_lambda, n_pitch, n_sections)
        # the flow tables of every section (the insets); missing -> no insets from this layer
        tab = getattr(self.bl, "tab_all", {}) or {}
        self.tab = tab if all(q in tab for q in ("ft", "a", "ap", "phi", "alpha")) else None
        if self.tab is not None:
            th = self.tab["phi"] - self.tab["alpha"] - self.Pg[None, :, None]    # theta + 0 at each grid point
            self.theta = np.median(th.reshape(-1, r.size), axis=0)              # twist of each section (deg)
        self.rR = np.linspace(0.20, 0.98, 16)                       # the IPC inset's stations (r/R)
        self.flow = None
        self.k_ctl = max(1, int(round(float(idata["dt_s"]) / inner.dt_s)))
        self.dt_c = self.k_ctl * inner.dt_s                         # controller interval (s)
        self.alpha0, self.on0 = float(alpha), int(on)
        self.schedule = []                                          # [(t_s, key, value)], from view start
        self._kal = {}                                              # k_alpha by alpha (cache)
        self._cg = {}                                               # c_g by rounded U (cache)
        # fixed scales: the root moment at the design point (as level 05) x 1.6
        M0 = float(self.bl.channels["M_root"].get("max", 1.0))      # MN m, already 1.6 x design
        dmax = float(idata["dbeta_max_deg"])
        S_ = "S"
        self.groups = dict(getattr(inner, "groups", {}))
        self.inputs = list(inner.inputs) + [
            {"key": "alpha", "label": "wind shear exponent (power law)", "unit": "", "min": 0.0, "max": 0.5,
             "step": 0.02, "value": self.alpha0},
            {"key": "ipc", "label": "individual pitch control: 0 off, 1 your ipc_step", "unit": "",
             "min": 0.0, "max": 1.0, "step": 1.0, "value": float(self.on0)}]
        ch = dict(inner.channels)
        for k in range(3):
            ch["M%d" % (k + 1)] = {"label": "blade %d root flap moment" % (k + 1), "sym": "M_%d" % (k + 1),
                                   "unit": "MN m", "family": S_, "min": 0.0, "max": M0}
            ch["db%d" % (k + 1)] = {"label": "blade %d pitch offset (your ipc_step)" % (k + 1),
                                    "sym": "Delta beta_%d" % (k + 1), "unit": "deg", "family": S_,
                                    "min": -1.25 * dmax, "max": 1.25 * dmax}
        ch.update({
            "M_tilt": {"label": "tilt moment (your coleman)", "sym": "M_tilt", "unit": "MN m", "family": S_,
                       "min": -0.4 * M0, "max": 0.4 * M0},
            "M_yaw": {"label": "yaw moment (your coleman)", "sym": "M_yaw", "unit": "MN m", "family": S_,
                      "min": -0.4 * M0, "max": 0.4 * M0},
            "amp_1P": {"label": "blade 1: 1P amplitude, last 120 s (your load_1p)", "sym": "M_1P", "unit": "MN m",
                       "family": S_, "min": 0.0, "max": 0.4 * M0},
            "DEL_1": {"label": "blade 1: DEL, last 120 s (your load_1p)", "sym": "M_DEL", "unit": "MN m",
                      "family": S_, "min": 0.0},
            "Ki": {"label": "IPC integral gain (your ipc_gains)", "sym": "K_i", "unit": "deg/(MN m s)", "family": S_,
                   "min": 0.0}})
        self.channels = ch
        self.groups.update({
            "flap moments": {"label": "blade-root flap moments", "members": ["M1", "M2", "M3"],
                             "names": ["blade 1", "blade 2", "blade 3"]},
            "pitch offsets": {"label": "pitch offsets", "members": ["db1", "db2", "db3"],
                              "names": ["blade 1", "blade 2", "blade 3"]},
})
        self.reset_ipc()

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
        if key == "alpha":
            self.alpha = float(np.clip(value, 0.0, 0.5))
        elif key == "ipc":
            self.on = int(np.clip(round(float(value)), 0, 1))
            self.cstate, self.db = None, np.zeros(3)
        else:
            self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.reset_ipc()

    def reset_ipc(self):
        """Shear, controller, offsets and the 1P records back to their starting values."""
        self.alpha, self.on = self.alpha0, self.on0
        self.cstate, self.db = None, np.zeros(3)                    # your ipc_step's state; offsets (deg), page order
        self.prm, self.dMdb, self.t_gain = None, 0.0, -1.0
        self.t_view, self.n, self.done = 0.0, 0, 0
        self.h_m, self.h_t = [], []                                 # blade-1 moment (N m), unwrapped azimuth (rad)
        self.psi_un = None
        self.res = {"amp_1P": 0.0, "DEL_1": 0.0}
        self.last = None

    # ------------------------------------------------------------------
    # 3. The wind over the rotor and each blade's moment
    # ------------------------------------------------------------------
    def k_alpha(self, a):
        """Mean of (1 + z / z_hub)^alpha over the rotor disk (polar grid, area-weighted)."""
        key = round(a, 3)
        if key not in self._kal:
            rr = np.linspace(0.0, self.R, 40)[1:]
            ps = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
            Rg, Pg = np.meshgrid(rr, ps)
            w = np.maximum(1.0 + Rg * np.cos(Pg) / self.z_hub, 1e-3) ** a
            self._kal[key] = float(np.sum(w * Rg) / np.sum(np.ones_like(w) * Rg))
        return self._kal[key]

    def gradients(self, t):
        """(g_v, g_h): the turbulence's vertical and horizontal gradients at the tip (m/s) at time t."""
        b = self.base
        rec = getattr(b, "_fn", None)
        if not rec or b.turb <= 0.0:
            return 0.0, 0.0
        means = b.bank["means"]
        k = min(range(len(means)), key=lambda j: abs(means[j] - b.U_mean))
        f = rec[k]
        Ur = round(b.U_mean, 0)
        if Ur not in self._cg:
            self._cg[Ur] = coherence_factor(2.0 * self.R, max(Ur, 3.0), self.z_hub)
        s = b.turb * b._sig1(b.U_mean) * self._cg[Ur]
        out = []
        for shift in (1.0 / 3.0, 2.0 / 3.0):                       # two other times of the record
            x = (t / b.bank["dt_s"] + shift * len(f)) % len(f)
            i = int(x)
            out.append(s * (f[i] + (x - i) * (f[(i + 1) % len(f)] - f[i])))
        return out[0], out[1]

    def _fn(self, lam, beta, Z=None):
        """Fn'/U^2 (or the table Z) of each section at its own lambda (array over sections) and the
        blade's pitch beta: bilinear in your BEM's table, clipped to its edges."""
        L, P = self.Lg, self.Pg
        x = np.clip(lam, L[0], L[-1])
        i = np.clip(np.searchsorted(L, x) - 1, 0, L.size - 2)
        tx = (x - L[i]) / (L[i + 1] - L[i])
        y = min(max(beta, P[0]), P[-1])
        j = min(max(int(np.searchsorted(P, y)) - 1, 0), P.size - 2)
        ty = (y - P[j]) / (P[j + 1] - P[j])
        s = np.arange(self.r.size)
        Z = self.Z if Z is None else Z
        return ((1 - tx) * (1 - ty) * Z[i, j, s] + tx * (1 - ty) * Z[i + 1, j, s]
                + (1 - tx) * ty * Z[i, j + 1, s] + tx * ty * Z[i + 1, j + 1, s])

    def moments(self, U, U_eff, Om, beta, psi1, e_deg, g, db, keep=False):
        """The three blades' root flap moments (N m, page order) at azimuth psi1 (rad) with pitch
        offsets db (deg, page order) (module header).  keep: also store each blade's flow along the
        span in self.flow (the insets)."""
        r, R = self.r, self.R
        kal = self.k_alpha(self.alpha)
        se = math.sin(math.radians(e_deg))
        out = []
        flow = []
        for k in range(3):
            psi = psi1 - 2.0 * math.pi * k / 3.0
            z, y = r * math.cos(psi), -r * math.sin(psi)
            Un = U_eff * np.maximum(1.0 + z / self.z_hub, 1e-3) ** self.alpha / kal + g[0] * z / R + g[1] * y / R
            Un = np.maximum(Un, 0.1)
            Vt = Om * r - U * se * math.cos(psi)
            lam_s = Vt * R / (r * Un)
            Fn = self._fn(lam_s, beta + float(db[k])) * Un * Un
            M = self.bl.fns["flap_moment"](r.tolist(), Fn.tolist(), self.r_hub)["M_Nm"]
            out.append(float(np.ravel(M)[0]))
            if keep and self.tab is not None:
                b_k = beta + float(db[k])
                f = {q: self._fn(lam_s, b_k, self.tab[q]) for q in ("a", "ap", "phi", "alpha", "ft")}
                flow.append({"Un": Un, "Vt": Vt, "Fn": Fn, "Ft": f["ft"] * Un * Un, "a": f["a"], "ap": f["ap"],
                             "phi": f["phi"], "alpha": f["alpha"], "thb": self.theta + b_k})
        if keep:
            self.flow = flow if flow else None
            self.flow_psi, self.flow_t = psi1, float(self.base.t)     # when (blade 1's azimuth, s)
        return np.array(out)

    def ipc_setup(self):
        """The IPC inset's static data (None without the flow tables)."""
        if self.tab is None:
            return None
        return {"rR": self.rR.round(3).tolist(), "R_m": self.R, "dbmax_deg": float(self.idata["dbeta_max_deg"]),
                "M0_MNm": float(self.channels["M1"]["max"])}

    def _inset_state(self, st):
        """Blade 1's flow at the aerodynamic inset's radius (replacing the rotor-averaged values) and
        the IPC inset's data, from self.flow (module header)."""
        F = self.flow
        if F is None:
            return
        v = st["values"]
        sec = getattr(self, "section", None)
        rs = float(sec["r_m"]) if sec else 2.0 * self.R / 3.0
        at = {q: float(np.interp(rs, self.r, F[0][q])) for q in ("Un", "Vt", "Fn", "Ft", "a", "ap", "phi", "alpha")}
        ua, ut = at["Un"] * (1 - at["a"]), at["Vt"] * (1 + at["ap"])
        v.update({"a": at["a"], "a_t": at["ap"], "W_sec": math.hypot(ua, ut), "phi_sec": at["phi"],
                  "alpha_sec": at["alpha"], "swirl_sec": 2 * at["ap"] * at["Vt"], "Fn_sec": at["Fn"] / 1e3,
                  "Ft_sec": at["Ft"] / 1e3, "U_sec": at["Un"], "Vt_sec": at["Vt"]})
        st["sec_blade1"] = True
        rq = self.rR * self.R
        res = lambda y, n=2: np.round(np.interp(rq, self.r, y), n).tolist()       # noqa: E731
        st["ipc"] = {"t": round(self.flow_t, 2), "psi1": round(math.degrees(self.flow_psi) % 360.0, 2),
                     "Un": [res(f["Un"]) for f in F], "alpha": [res(f["alpha"]) for f in F],
                     "Fn": [res(f["Fn"] / 1e3, 3) for f in F], "phi": res(F[0]["phi"]), "thb": res(F[0]["thb"]),
                     "db": [round(float(x), 3) for x in self.db], "M": [round(float(x) / 1e6, 3) for x in self.last["M_on"]],
                     "tilt": round(self.last["tilt"] / 1e6, 3), "yaw": round(self.last["yaw"] / 1e6, 3),
                     "on": bool(self.on)}

    def gains(self, U_eff, Om, beta):
        """Your flap_sensitivity and ipc_gains at the present operating point; None when idle."""
        lam = Om * self.R / max(U_eff, 0.1)
        h = 1.0                                                     # deg, central difference in pitch
        dfn = (self._fn(np.full(self.r.size, lam), beta + h) - self._fn(np.full(self.r.size, lam), beta - h)) / (2 * h)
        dFn = dfn * U_eff * U_eff * 180.0 / math.pi                 # N/(m rad)
        d = self.idata
        dM = float(d["flap_sensitivity"](self.r.tolist(), self.dr.tolist(), dFn.tolist(), self.r_hub)["dM_dbeta_Nm_rad"])
        self.dMdb = dM
        if not (math.isfinite(dM) and dM < 0.0) or Om <= 0.05:
            return None
        gg = d["ipc_gains"](dM, Om, d["bandwidth_fraction"], d["lowpass_fraction"])
        return {"Ki_rad_per_Nms": float(gg["Ki_rad_per_Nms"]), "omega_lp_rad_s": float(gg["omega_lp_rad_s"]),
                "psi_off_rad": d["psi_off_rad"], "dbeta_max_deg": d["dbeta_max_deg"],
                "rate_max_deg_s": d["rate_max_deg_s"]}

    # ------------------------------------------------------------------
    # 4. One step
    # ------------------------------------------------------------------
    def step(self):
        while self.done < len(self.schedule) and self.schedule[self.done][0] <= self.t_view:
            _, key, value = self.schedule[self.done]                # the script's opening scene
            self.set(key, value)
            self.done += 1
        st = self.inner.step()
        self.t_view += self.dt_s
        v = st["values"]
        b = self.base
        beta = float(st["pitch_deg"][0])                            # your collective pitch (deg)
        Om = v.get("rpm", 0.0) * math.pi / 30.0
        if self.n % self.k_ctl == 0 or self.last is None:
            U, U_eff = v.get("U", 0.0), v.get("U_eff", v.get("U", 0.0))
            psi1 = math.radians(90.0 - st["psi_deg"])               # your convention: psi = 0 blade up
            e = 0.0
            if b.wind_from is not None:
                e = -((-(b.wind_from - b.yaw + 180.0)) % 360.0) + 180.0
            g = self.gradients(b.t)
            M_on = self.moments(U, U_eff, Om, beta, psi1, e, g, self.db if self.on else np.zeros(3), keep=True)
            d = self.idata
            order = [0, 2, 1]                                       # page blades in your order (header)
            c_on = d["coleman"]([M_on[order].tolist()], [psi1])
            # gains at the operating point every GAIN_EVERY_S, then YOUR ipc_step on the measured moments
            if self.t_view - self.t_gain >= self.GAIN_EVERY_S or self.prm is None:
                self.prm = self.gains(U_eff, Om, beta) if Om > 0.05 else None
                self.t_gain = self.t_view
            if self.on and self.prm is not None:
                o, self.cstate = d["ipc_step"](self.cstate, M_on[order].tolist(), psi1, self.dt_c, dict(self.prm))
                dbs = [float(x) if math.isfinite(float(x)) else 0.0 for x in o["dbeta_deg"]]
                self.db = np.array([dbs[0], dbs[2], dbs[1]])        # back to page order
            elif not self.on or Om <= 0.05:
                self.db, self.cstate = np.zeros(3), None
            self.last = {"M_on": M_on,
                         "tilt": float(np.ravel(c_on["M_tilt"])[0]), "yaw": float(np.ravel(c_on["M_yaw"])[0])}
            # the 1P records and YOUR load_1p every 5 s on the last WINDOW_S
            if self.psi_un is None:                                 # blade 1's azimuth, unwrapped (rad)
                self.psi_un = psi1
            else:
                self.psi_un += (psi1 - self.psi_un + math.pi) % (2.0 * math.pi) - math.pi
            self.h_t.append(self.psi_un)
            self.h_m.append(float(M_on[0]))
            win = int(round(self.WINDOW_S / self.dt_c))
            if len(self.h_t) > win:
                del self.h_t[:len(self.h_t) - win], self.h_m[:len(self.h_m) - win]
            every = int(round(5.0 / self.dt_c))
            if (self.n // self.k_ctl) % every == 0 and len(self.h_t) >= int(round(20.0 / self.dt_c)) and Om > 0.05:
                n_eq = d["n_eq_per_s"] * len(self.h_t) * self.dt_c          # S's count for this much history
                ts = [(x - self.h_t[0]) / Om for x in self.h_t]   # azimuth time t* = psi / Omega (s)
                try:
                    r1 = d["load_1p"](ts, list(self.h_m), Om, d["m_slope"], n_eq)
                    self.res["amp_1P"] = float(r1["amp_1P_Nm"]) / 1e6
                    self.res["DEL_1"] = float(r1["DEL_Nm"]) / 1e6
                except Exception:                                   # noqa: BLE001 (keep the last values)
                    pass
        self.n += 1
        L = self.last
        st["pitch_deg"] = [beta + float(x) for x in self.db]        # each blade at its own pitch
        st["ipc_on"] = bool(self.on)
        self._inset_state(st)
        ki = 0.0 if self.prm is None else math.degrees(self.prm["Ki_rad_per_Nms"]) * 1e6
        v.update({"M1": L["M_on"][0] / 1e6, "M2": L["M_on"][1] / 1e6, "M3": L["M_on"][2] / 1e6,
                  "M_tilt": L["tilt"] / 1e6, "M_yaw": L["yaw"] / 1e6,
                  "db1": float(self.db[0]), "db2": float(self.db[1]), "db3": float(self.db[2]),
                  "alpha": self.alpha, "ipc": float(self.on), "Ki": ki, **self.res})
        return st
