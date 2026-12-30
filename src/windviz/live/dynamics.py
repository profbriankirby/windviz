"""
windviz.live.dynamics -- level 07b: the turbine VIBRATING.  A source layer (the interface of
windviz.live.sources) wrapped around the running turbine of levels 04-06: the tower's first fore-aft
and side-side modes and each blade's first flap mode are integrated in time by YOUR newmark_modal
(module Q), driven by the turbine's loads.

Method (each mode a one-degree-of-freedom modal equation; Clough & Penzien, Dynamics of Structures,
ch. 2 and 8):
    m_j x_j'' + c_j x_j' + k_j x_j = F_j(t),   k_j = m_j (2 pi f_j)^2,   c_j = 2 zeta_j m_j (2 pi f_j)
    x: tower-top deflection (m) for the tower modes, tip deflection (m) for the blades.
  Time integration: one call of your newmark_modal per plant step, with the two times [t_n, t_n+1],
    the forces at both and the state (x_n, v_n).  Newmark restarts with a_n = (F_n - c v_n - k x_n)/m,
    the acceleration it would have carried, so step-by-step calls equal one long run.  The velocity
    at t_n+1 follows from the average-acceleration rule v_n+1 = 2 (x_n+1 - x_n)/dt - v_n (Newmark
    1959; the rule your newmark_modal uses), the acceleration from the equation of motion.
  Modal data (homework.dynamics_data): masses from the visible cases of Q (tower) and P (blade m_q);
    frequencies from YOUR O (tower on its foundation) and P (flap, stiffened with speed:
    k_b(n) = m_q (2 pi f_flap(n))^2).
  Damping:
    tower fore-aft   zeta = zeta_s + YOUR aero_damping (Q) at the present wind, speed and pitch (the
                     C_T row of the rotor's table at the present pitch), while the rotor runs; from
                     level 08 on, zeta_s only: the rotor then works in the wind relative to the tower
                     top and the damping comes out of the thrust (damping.py)
    tower side-side  zeta = zeta_s only: the rotor hardly damps sideways (the lesson of module R)
    blade flap       zeta = ZETA_BLADE + c_aero / (2 m_q omega_b),  c_aero = integral of
                     dFn'/dU phi(r)^2 dr (N s/m) from YOUR BEM's section loads (module T):
                     Fn' = U^2 fn(lambda, beta), so at constant speed and pitch
                     dFn'/dU = U (2 fn - lambda dfn/dlambda);  phi = the blade's static deflection
                     shape (YOUR tip_deflection, J) at the design point, 1 at the tip
  Forces (theta_k: blade k's azimuth from straight up, in the direction of rotation; deg):
    blade thrust deviations dT_k (N), acting at the center of thrust r_T = int Fn' r dr / int Fn' dr
      pitch error    blade 1 only: YOUR pitch_imbalance (Q) dT_blade at the present wind, with
                     dC_T/dbeta of the rotor's table (central difference, +/-0.5 deg)
      passing load   each blade loses a fraction a of its mean thrust T/B as it passes the tower:
                     dT_k = -a (T/B) exp(-((theta_k - 180 deg) / 15 deg)^2 / 2) -- once per turn on
                     the blade (1P and its harmonics), B times per turn on the rotor (3P, 6P, ...):
                     a stand-in for tower shadow and wind shear (shear itself comes in level 09)
    tower fore-aft   F_fa = phi_hub (T + sum dT_k) + (3 / (2 H)) M_tilt,  M_tilt = sum dT_k r_T cos theta_k
                     (phi_hub: the mode shape at the hub, from the turbine sheet's tower block that
                     module R uses; 1 without it)
                     (a moment M at the top of a cantilever drives its first mode, shape
                     phi(z) = (3 (z/H)^2 - (z/H)^3) / 2, with the generalized force M phi'(H) =
                     3 M / (2 H); H the tower height).  The yaw moment sum dT_k r_T sin theta_k
                     twists the tower: left out.
    tower side-side  F_ss = phi_roll (-Q_gen) + dS Omega^2 sin theta_1: the generator's reaction
                     torque rolls the tower top (phi_roll, rad/m, from the same tower block, as in
                     module R; -3 / (2 H) without it); dS (kg m) the imbalance's first moment,
                     placed at blade 1; + F_wave(t) of waves at 90 deg to the wind on an offshore
                     turbine when level 08 sets a sea (waves.py)
    blade k flap     F_k = k_b delta_qs (1 + dT_k / (T/B)): the static tip deflection of YOUR
                     tip_deflection (level 05) scaled with the blade's own thrust, so x_k = delta_qs
                     when nothing vibrates
  Outputs: the flexible tower's top deflections x and accelerations a; the quasi-static ones F/k;
    the tower-base fore-aft moment of a RIGID tower under the same loads
        M_qs = M_base(level 06) + H sum dT_k + M_tilt                                   (N m)
    and of the flexible one, M_dyn = M_qs + H (k_fa x_fa - F_fa) (the inertia and damping forces
    k x - F act at the top); every 10 s YOUR dynamic_amplification of the last 10 minutes of both
    (m = 4, n_eq = the window in s: 1-Hz equivalent cycles); blade 1's root moment
    M_root + kappa (x_1 - delta_qs), kappa = M_root / delta_tip at the design point (blade 1's own
    pitch error and passing load included); the tip-tower clearance of the blade nearest the tower;
    YOUR imbalance_response's predicted steady 1P side-side amplitude, drawn on top of the torque's
    static side-side deflection (phi_roll (-Q_gen) / k_ss) beside the simulated sway.
  Drawing: each blade bent by its own tip deflection (the design shape phi), blade 1 drawn with its
    pitch error, the tower inset's deflected line swaying with the mode (shape phi(z) above).
Inputs: sliders imbalance (%), pitch error of blade 1 (deg), passing load (%), all 0 at the start.
Units: SI (N, m, s, kg); angles in deg; the page's signals in the units of their channels.
Packages: numpy.
"""

import math

import numpy as np

from windviz.live.sources import BladeLoads, SupportLoads


class TurbineDynamics:
    """The vibrating turbine (module header).  inner: the level-06 source (it wraps level 05);
    dyn: homework.dynamics_data's result; H_m: tower height (m), base to top."""

    FORWARD = BladeLoads.FORWARD
    ZETA_BLADE = 0.005           # blade structural damping ratio in flap (the NREL 5-MW ElastoDyn file
                                 # uses 0.477 %: Jonkman et al. 2009, NREL/TP-500-38060; training data,
                                 # not checked against the report in this session)
    PULSE_W_DEG = 15.0           # width (standard deviation) of the passing-load dip (deg of azimuth)

    # ------------------------------------------------------------------
    # 1. Set-up: modal data, the blade's shape, sliders, signals
    # ------------------------------------------------------------------
    def __init__(self, inner, dyn, H_m, update_s=0.25):
        object.__setattr__(self, "inner", inner)
        from windviz.live import layer
        self.dyn, self.Qf = dyn, dyn["Q"]
        self.bl, self.sl = layer(inner, BladeLoads), layer(inner, SupportLoads)
        base = inner
        while "inner" in base.__dict__:
            base = base.__dict__["inner"]
        self.base = base
        self.dt_s, self.yaw0 = inner.dt_s, inner.yaw0
        self.groups = dict(getattr(inner, "groups", {}))
        self.k_update = max(1, int(round(update_s / inner.dt_s)))
        self.H = float(H_m)                                            # tower height (m)
        self.B, self.R, self.rho = base.B, base.R, base.rho            # blades, radius (m), air (kg/m^3)
        # the rotor's thrust table (your T's when it ran, else the package table's C_T)
        ct = base.ct if getattr(base, "ct", None) is not None else base.tab
        self.ct_lam = np.asarray(ct["lambda"], float)
        self.ct_pitch = np.asarray(ct["pitch_deg"], float)
        self.ct_Z = np.asarray(ct["CT"], float)                        # (n_lambda, n_pitch)
        # modal masses (kg): fore-aft, side-side, then one flap mode per blade
        self.m = np.array([dyn["m_fa_kg"], dyn["m_ss_kg"]] + [dyn["m_q_kg"]] * self.B)
        # lever arms of the rotor's loads on the tower modes (module header)
        self.phi_hub = float(dyn.get("phi_hub", 1.0))
        pr = dyn.get("phi_roll_rad_m")
        self.phi_roll = float(pr) if pr is not None else -1.5 / self.H
        self.f_rpm, self.f_flap = np.asarray(dyn["rpm"], float), np.asarray(dyn["f_flap_Hz"], float)
        # the blade's static deflection shape at the design point (lambda*, pitch 0, rated tip speed)
        bl = self.bl
        lam = bl.channels.get("lambda", {}).get("ref", {}).get("value", 8.0)
        Vt = bl.channels.get("tip_speed", {}).get("ref", {}).get("value", 80.0)
        L0 = bl._loads(Vt / lam, Vt / self.R, 0.0, deflect=True)
        d0 = np.array([0.0] + L0["defl"])                              # m at the drawn stations
        s0 = np.array([0.0] + [f * bl.L for f in bl.DISP])             # m from the root
        self.phi_disp = (d0[1:] / d0[-1]).tolist()                     # shape, 1 at the tip
        self.phi_sec = np.interp(np.asarray(bl.r_all) - bl.r_hub, s0, d0 / d0[-1])
        self.dr_sec = np.gradient(np.asarray(bl.r_all))               # section widths (m), approximate
        self.kappa = L0["M_root"] / d0[-1]                             # root moment per tip deflection (N m/m)
        # level 06's statics per unit thrust (YOUR tower FE and tower-top moments, linear in T at a
        # fixed wind): its loads are refreshed every 0.25 s, so the top deflection and base moment
        # are carried to the present thrust with these slopes, every step
        sl = self.sl
        self.dw_dT = self.dM_dT = 0.0
        if sl is not None and hasattr(sl, "_loads") and len(getattr(sl, "Ub", [])):
            U_ref = 0.5 * float(sl.Ub[0] + sl.Ub[-1])                  # mid-range wind (m/s)
            La, Lb = sl._loads(U_ref, 0.0, 0.0), sl._loads(U_ref, 1.0e6, 0.0)
            self.dw_dT = (float(Lb["w"][-1]) - float(La["w"][-1])) / 1.0e6       # m/N
            self.dM_dT = (float(Lb["Mz"][0]) - float(La["Mz"][0])) / 1.0e6       # N m/N
        k_fa = float(self.m[0]) * (2 * math.pi * float(dyn["f_fa_Hz"])) ** 2
        # FE over modal static compliance: the modal motion is shown on level 06's scale (the
        # modal stiffness includes the foundation's give, the FE tower model may not)
        self.s_fe = self.dw_dT * k_fa / self.phi_hub if self.dw_dT > 0 else 1.0
        pct_ice = 100.0 * dyn["S_ice_kgm"] / dyn["S_blade_kgm"]
        self.inputs = list(inner.inputs) + [
            {"key": "imb", "label": "rotor mass imbalance at blade 1, %% of a blade's first mass moment "
                    "(%.1f = residual, %.1f = ice on all blades but one, GL 2010)" % (dyn["residual_pct"], pct_ice),
             "unit": "%", "min": 0.0, "max": float(max(10.0, math.ceil(1.2 * pct_ice))), "step": 0.1, "value": 0.0},
            {"key": "dpitch", "label": "pitch error of blade 1", "unit": "deg", "min": -2.0, "max": 2.0,
             "step": 0.05, "value": 0.0},
            {"key": "pulse", "label": "load lost by each blade as it passes the tower", "unit": "%",
             "min": 0.0, "max": 30.0, "step": 1.0, "value": 0.0}]
        ch = dict(inner.channels)
        Q = "Q"
        ch.update({
            "a_fa": {"label": "tower-top acceleration, fore-aft", "sym": "a_fa", "unit": "m/s^2", "family": Q},
            "a_ss": {"label": "tower-top acceleration, side-side", "sym": "a_ss", "unit": "m/s^2", "family": Q},
            "x_fa": {"label": "tower-top deflection fore-aft, flexible (your Newmark)", "sym": "x_fa", "unit": "m", "family": Q},
            "x_ss": {"label": "tower-top deflection side-side, flexible (your Newmark)", "sym": "x_ss", "unit": "m", "family": Q},
            "x_ss_qs": {"label": "tower-top deflection side-side, quasi-static F/k", "sym": "x_ss,qs", "unit": "m", "family": Q},
            "x_ss_1P": {"label": "predicted top of the 1P sway: the torque's static deflection + your imbalance_response's "
                        "amplitude", "sym": "x_1P", "unit": "m", "family": Q},
            "M_base_dyn": {"label": "tower-base fore-aft moment, flexible tower", "sym": "M_base,dyn", "unit": "MN m", "family": Q},
            "tip_dyn": {"label": "blade-1 tip deflection, vibrating", "sym": "delta_1", "unit": "m", "family": Q},
            "M_root_dyn": {"label": "blade-1 root flap moment, vibrating", "sym": "M_root,1", "unit": "MN m", "family": Q},
            "DAF": {"label": "running dynamic amplification of the base DEL (your dynamic_amplification)",
                    "sym": "DAF", "unit": "", "family": Q},
            "zeta_fa": {"label": "fore-aft damping ratio (structural + your aero_damping)", "sym": "zeta_fa", "unit": "%", "family": Q},
            "zeta_flap": {"label": "blade flap damping ratio (structural + aerodynamic)", "sym": "zeta_flap", "unit": "%", "family": Q}})
        # the level-05 and level-06 signals become the quasi-static references
        for k, lab in (("tower_defl", "tower-top deflection fore-aft, quasi-static (rigid response)"),
                       ("M_base", "tower-base fore-aft moment, rigid tower"),
                       ("tip_defl", "tip deflection, quasi-static (level 05)"),
                       ("M_root", "blade-root flap moment, quasi-static (level 05)"),
                       ("clearance", "tip-tower clearance, the blade nearest the tower (vibrating)")):
            if k in ch:
                ch[k] = dict(ch[k], label=lab)
        # fixed scales: the quasi-static ones (x 1.25 for the tower: the sway rides on them)
        for k, src_k, f in (("x_fa", "tower_defl", 1.25), ("M_base_dyn", "M_base", 1.25),
                            ("tip_dyn", "tip_defl", 1.0), ("M_root_dyn", "M_root", 1.0)):
            if "max" in ch.get(src_k, {}):
                ch[src_k] = dict(ch[src_k], max=f * ch[src_k]["max"])
                ch[k]["max"] = ch[src_k]["max"]
        ch["DAF"].update(max=2.0, ref={"value": 1.0, "label": "rigid tower 1", "place": "above"})
        self.channels = ch
        self.groups.update({
            "fore-aft": {"label": "tower-top fore-aft deflection", "members": ["tower_defl", "x_fa"],
                         "names": ["quasi-static", "flexible"]},
            "side-side": {"label": "tower-top side-side deflection", "members": ["x_ss_qs", "x_ss", "x_ss_1P"],
                          "names": ["quasi-static", "flexible", "predicted 1P top"], "dots": ["x_ss_1P"]},
            "accel": {"label": "tower-top acceleration", "members": ["a_fa", "a_ss"], "names": ["fore-aft", "side-side"]},
            "base": {"label": "tower-base fore-aft moment", "members": ["M_base", "M_base_dyn"], "names": ["rigid", "flexible"]},
            "tip": {"label": "blade-1 tip deflection", "members": ["tip_defl", "tip_dyn"], "names": ["quasi-static", "vibrating"]},
            "root": {"label": "blade-1 root flap moment", "members": ["M_root", "M_root_dyn"], "names": ["quasi-static", "vibrating"]},
            "damping": {"label": "damping ratios", "members": ["zeta_fa", "zeta_flap"], "names": ["tower fore-aft", "blade flap"]}})
        self.imb = self.dpitch = self.pulse = 0.0
        # True (set by level 08): the rotor works in the wind relative to the tower top, so the
        # fore-aft aerodynamic damping comes from the thrust itself, not from zeta
        self.coupled = False
        self.wave = None                  # level 08's sea (waves.WaveForcing), shared with the twin
        self.zeta_aero = 0.0
        self.reset_dyn()

    # attribute handling as in sources.BladeLoads: the inner source does the simulating
    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "inner"), name)

    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name in self.FORWARD:
            setattr(self.inner, name, value)

    def set(self, key, value):
        if key == "imb":
            self.imb = float(np.clip(value, 0.0, 100.0))
        elif key == "dpitch":
            self.dpitch = float(np.clip(value, -5.0, 5.0))
        elif key == "pulse":
            self.pulse = float(np.clip(value, 0.0, 100.0))
        else:
            self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.reset_dyn()

    def reset_loads(self):
        if hasattr(self.inner, "reset_loads"):
            self.inner.reset_loads()
        self.reset_dyn()

    def reset_dyn(self):
        self.x = self.v = self.F = None                                # modal state (set on the first step)
        self.n = 0
        self.zeta = np.array([self.dyn["zeta_tower"]] * 2 + [self.ZETA_BLADE] * self.B)
        self.dT1 = self.x1P = 0.0
        self.r_T, self.dS = 0.7 * self.R, 0.0
        self.hq, self.hd = [], []                                       # base-moment histories (N m)
        self.daf = 1.0

    # ------------------------------------------------------------------
    # 2. Slow updates (every update_s): damping, pitch error, the predicted 1P amplitude
    # ------------------------------------------------------------------
    def _ct_row(self, beta):
        """C_T against lambda at pitch beta (deg; linear in pitch, clipped to the table)."""
        P = self.ct_pitch
        b = min(max(beta, P[0]), P[-1])
        j = min(max(int(np.searchsorted(P, b)) - 1, 0), P.size - 2)
        w = (b - P[j]) / (P[j + 1] - P[j])
        return (1 - w) * self.ct_Z[:, j] + w * self.ct_Z[:, j + 1]

    def _ct(self, lam, beta):
        return float(np.interp(lam, self.ct_lam, self._ct_row(beta)))

    def _f_flap(self, Om):
        """Your rotating blade's first flap frequency (Hz) at the rotor speed Om (rad/s)."""
        return float(np.interp(Om * 30 / math.pi, self.f_rpm, self.f_flap))

    def _slow_update(self, U, Om, beta):
        z = np.array([self.dyn["zeta_tower"]] * 2 + [self.ZETA_BLADE] * self.B)
        self.dT1 = self.x1P = 0.0
        if Om > 0.05 and U > 1.0:                                       # the rotor runs
            Qf = self.Qf
            ad = Qf.aero_damping(lambda_=self.ct_lam.tolist(), CT=self._ct_row(beta).tolist(), U_m_s=U,
                                 Omega_rad_s=Om, R_m=self.R, rho=self.rho, m_modal_kg=float(self.m[0]),
                                 f_Hz=self.dyn["f_fa_Hz"])
            self.zeta_aero = max(0.0, float(np.ravel(ad["zeta_aero"])[0]))
            if not self.coupled:          # level 08 couples the rotor to the tower: no double count
                z[0] += self.zeta_aero
            # blade flap: c_aero from the slope of your BEM's section loads (module header)
            lam = Om * self.R / U
            fn0 = self.bl._fn(lam, beta)
            dfn = (self.bl._fn(lam + 0.05, beta) - self.bl._fn(lam - 0.05, beta)) / 0.1
            dFdU = U * (2.0 * fn0 - lam * dfn)                          # N s/m^2 (per m of span)
            c_aero = float(np.sum(dFdU * self.phi_sec ** 2 * self.dr_sec))
            z[2:] += max(0.0, c_aero / (2.0 * self.m[2] * 2 * math.pi * self._f_flap(Om)))
            if self.dpitch != 0.0:
                dct = (self._ct(lam, beta + 0.5) - self._ct(lam, beta - 0.5)) / math.radians(1.0)   # 1/rad
                r = Qf.pitch_imbalance(rho=self.rho, R_m=self.R, U_m_s=U, dCT_dbeta_per_rad=dct,
                                       dtheta_deg=self.dpitch, r_T_m=self.r_T, n_blades=self.B)
                self.dT1 = float(np.ravel(r["dT_blade_N"])[0])
            if self.imb > 0.0:
                r = Qf.imbalance_response(rpm=[Om * 30 / math.pi], dS_kgm=self.dS, f_Hz=self.dyn["f_ss_Hz"],
                                          m_modal_kg=float(self.m[1]), zeta=float(z[1]))
                self.x1P = float(np.ravel(r["x_m"])[0])
        self.zeta = z

    # ------------------------------------------------------------------
    # 3. One plant step: forces, your Newmark, outputs
    # ------------------------------------------------------------------
    def step(self):
        st = self.inner.step()
        v = st["values"]
        U, Om, beta = max(v.get("U_eff", v.get("U", 0.0)), 0.1), v.get("rpm", 0.0) * math.pi / 30.0, v.get("pitch", 0.0)
        T, Qa = 1e3 * v.get("thrust_kN", 0.0), 1e6 * v.get("Q_aero", 0.0)      # N, N m
        Fn = self.bl.loads["Fn"]
        sF = sum(Fn)
        if sF > 0:
            self.r_T = sum(f * r for f, r in zip(Fn, self.bl.r_all)) / sF        # center of thrust (m)
        self.dS = self.imb / 100.0 * self.dyn["S_blade_kgm"]                      # kg m
        if self.n % self.k_update == 0:
            self._slow_update(U, Om, beta)
        # stiffness and damping (the blades stiffen with speed)
        f = np.array([self.dyn["f_fa_Hz"], self.dyn["f_ss_Hz"]] + [self._f_flap(Om)] * self.B)
        om = 2 * math.pi * f                                           # rad/s
        k = self.m * om ** 2                                           # N/m
        c = 2.0 * self.zeta * self.m * om                              # N s/m
        # blade azimuths from straight up (deg) and the blades' thrust deviations (N)
        th = [(90.0 - st["psi_deg"] - 360.0 * j / self.B) % 360.0 for j in range(self.B)]
        Tb, a = T / self.B, self.pulse / 100.0
        dT = [-a * Tb * math.exp(-0.5 * ((t - 180.0) / self.PULSE_W_DEG) ** 2) for t in th]
        dT[0] += self.dT1
        rad = [math.radians(t) for t in th]
        M_tilt = sum(d * self.r_T * math.cos(r) for d, r in zip(dT, rad))      # N m
        g = 1.5 / self.H                                               # phi'(H) of the cubic shape (1/m)
        tip_qs = st["defl_m"][-1] if st.get("defl_m") else 0.0         # static tip deflection (m)
        Qr = 1e6 * v.get("Q_gen", Qa / 1e6)                            # generator's reaction torque -Q_gen (N m)
        F = [self.phi_hub * (T + sum(dT)) + g * M_tilt, self.phi_roll * Qr + self.dS * Om * Om * math.sin(rad[0])]
        if self.wave is not None:                                      # waves at 90 deg to the wind (level 08)
            F[1] += self.wave.force(self.base.t)
        F += [k[2 + j] * tip_qs * (1.0 + (dT[j] / Tb if Tb > 1.0 else 0.0)) for j in range(self.B)]
        F = np.array(F)
        self.f, self.k_modal = f, k                                    # for the layers above (level 08)
        if self.x is None:                                             # start at rest under the load
            self.x, self.v, self.F = F / k, np.zeros_like(F), F
        h = self.dt_s
        out = self.Qf.newmark_modal(t_s=[0.0, h], F_N=[self.F.tolist(), F.tolist()], m_kg=self.m.tolist(),
                                    f_Hz=f.tolist(), zeta=self.zeta.tolist(), x0=self.x.tolist(), v0=self.v.tolist())
        x1 = np.asarray(out["x_m"], float).reshape(2, -1)[1]
        v1 = 2.0 * (x1 - self.x) / h - self.v
        acc = (F - c * v1 - k * x1) / self.m
        self.x, self.v, self.F = x1, v1, F
        self.n += 1
        # level 06's statics carried to the present thrust (set-up section)
        L6 = self.sl.loads if self.sl is not None else None
        if L6 is not None and "T_N" in L6:
            w06 = float(L6["w"][-1]) + self.dw_dT * (T - L6["T_N"])           # m, YOUR FE's static top deflection
            M06 = float(L6["Mz"][0]) + self.dM_dT * (T - L6["T_N"])           # N m, tower-base moment
        else:
            w06, M06 = v.get("tower_defl", 0.0), 1e6 * v.get("M_base", 0.0)
        # the tower-base moment, rigid and flexible, and the running DAF
        Mqs = M06 + self.H * sum(dT) + M_tilt
        Mdyn = Mqs + self.H * (k[0] * x1[0] - F[0])
        self.hq.append(Mqs)
        self.hd.append(Mdyn)
        win = int(round(600.0 / h))
        if len(self.hq) > win:
            del self.hq[:len(self.hq) - win], self.hd[:len(self.hd) - win]
        if self.n % int(round(10.0 / h)) == 0 and len(self.hq) >= int(round(30.0 / h)):
            try:                       # a steady wind has no cycles: the ratio is 0/0, keep the last
                r = self.Qf.dynamic_amplification(M_qs_Nm=self.hq, M_dyn_Nm=self.hd, m=4.0, n_eq=len(self.hq) * h)
                x = float(np.ravel(r["ratio"])[0])
                self.daf = x if math.isfinite(x) else self.daf
            except (ZeroDivisionError, FloatingPointError, ValueError):
                pass
        tip = [float(x1[2 + j]) for j in range(self.B)]
        near = min(range(self.B), key=lambda j: abs(th[j] - 180.0))
        v.update({"a_fa": float(acc[0]), "a_ss": float(acc[1]),
                  "x_fa": float(w06 + self.s_fe * (x1[0] - self.phi_hub * T / k[0])),
                  "tower_defl": float(w06 + self.s_fe * (F[0] - self.phi_hub * T) / k[0]),
                  "x_ss": float(x1[1]), "x_ss_qs": float(F[1] / k[1]), "x_ss_1P": float(self.phi_roll * Qr / k[1] + self.x1P),
                  "M_base": Mqs / 1e6, "M_base_dyn": Mdyn / 1e6, "tip_dyn": tip[0],
                  "M_root_dyn": v.get("M_root", 0.0) + self.kappa * (tip[0] - tip_qs) / 1e6,
                  "DAF": self.daf, "zeta_fa": 100 * float(self.zeta[0]), "zeta_flap": 100 * float(self.zeta[2])})
        if "clearance" in v:
            v["clearance"] = self.bl.fns["clearance0_m"] - tip[near]
        # drawing: each blade bent by its own tip deflection, blade 1's pitch error, the tower swaying
        st["defl_b"] = [[round(p * t, 4) for p in self.phi_disp] for t in tip]
        st["defl_m"] = st["defl_b"][0]                                 # blade 1 (the bending inset)
        if self.dpitch:
            st["pitch_deg"] = list(st["pitch_deg"])
            st["pitch_deg"][0] += self.dpitch
        if "tower" in st and self.sl is not None:
            z = np.asarray(self.sl.z, float)
            zr = (z - z[0]) / (z[-1] - z[0])
            phi_t = 0.5 * (3 * zr ** 2 - zr ** 3)                      # cubic mode shape, 1 at the top
            st["tower"]["w"] = [round(float(w + (x1[0] - F[0] / k[0]) * p), 4) for w, p in zip(st["tower"]["w"], phi_t)]
        self.Mdyn = Mdyn                                               # N m (level 08's comparison)
        return st
