"""
windviz.live.damping -- level 08: ACTIVE TOWER DAMPING on the vibrating turbine of step
07b, by YOUR family-R functions, beside an undamped twin of the same turbine in the same wind.

Purpose: show what each damper does and what it costs.  The fore-aft damper pitches the blades
with the tower-top velocity (a pitch increase lowers the thrust, so pitching while the top moves
downwind pushes back on the motion); the side-side damper adds generator torque with the
side-side velocity (the generator's reaction torque rolls the tower top).  The damping is not a
number added to zeta: it comes out of the simulation, because the pitch increment changes the
thrust through the rotor's C_T table and the torque increment changes the reaction on the tower.

Method (Bossanyi, "Wind turbine control for load reduction", Wind Energy 6, 2003; the course's
module R and turbine_dynamics step 10h):
  measurement      the tower-top accelerations a_fa, a_ss from YOUR tower_rhs, given the modal
                   state of level 07b (x, v; tower-top deflection as the coordinate) and the forces
                   it carries, written as an effective thrust F_fa / phi_hub and generator torque
                   -F_ss / phi_roll (so your tower_rhs's phi_hub T and phi_roll (-Q_gen) give
                   back the modal forces), with the modal f, m and zeta of level 07b (structural +
                   YOUR aero_damping):  a = (F - c v - k x) / m,  c = 2 zeta m omega, k = m omega^2
  velocity         each damper integrates its acceleration with a leaky integrator (YOUR
                   fa_damper_step, ss_damper_step):  v_est' = a - omega_c v_est
  fore-aft         dbeta = G_fa(beta) v_est,fa, only above the on-pitch (above rated), added to
                   YOUR controller's pitch demand (module H); G_fa from YOUR damper_gains:
                   added damping 2 zeta_add m omega = -phi_hub (dT/dbeta) G_fa, with YOUR
                   thrust_slope's dT/dbeta along the rated-power line
  side-side        dQ = G_ss v_est,ss (limited), while generating, added to YOUR controller's
                   generator torque; 2 zeta_add m omega = phi_roll G_ss
  notch            the rotor speed YOUR controller is given passes YOUR notch_step at the
                   fore-aft tower frequency: without it the speed controller sees the tower's
                   rocking in the rotor speed and pitches against it
  one step's lag   the dampers read the accelerations of the step just finished and their
                   increments act on the next plant step (0.05 s, small against a tower period of
                   3-6 s)
  coupling         both turbines' rotors work in the wind relative to the tower top,
                   U_r = U - phi_hub v_fa (module R's plant, courseware.plant_tower): the fore-aft
                   mode's aerodynamic damping comes out of the thrust (level 07b's zeta term from
                   YOUR aero_damping is then dropped, and kept as the expected value), and the rotor
                   speed feels the tower rocking, which is what the notch keeps from your
                   speed controller
  twin             a second, independent copy of the whole turbine (your controller, loads and
                   Newmark, levels 04-07b) with no dampers but the SAME notch (switched with the
                   damped turbine's, its own filter state), given the same wind
                   (the same turbulence record, mean wind and sliders, in step): its tower motion,
                   pitch and power are drawn in gray beside the damped turbine's
  comparison       every 10 s YOUR dynamic_amplification (module Q) of the last 10 minutes of the
                   two turbines' tower-base moments (m = 4): the ratio DEL(damped) / DEL(twin),
                   fore-aft (M_dyn of level 07b) and side-side (k_ss x_ss H).  Both turbines
                   have the notch, so the ratio is the dampers' alone (checked 2026-12-30: with
                   the dampers off the two are identical).  The notch has its own cost: in IEC
                   class B turbulence at 14 m/s on the IEA 15-MW it cuts the base-moment power
                   18 % near the tower frequency but its phase lag weakens the pitch loop below
                   it (+39 % at 0.05-0.12 Hz), a net +8 % fore-aft DEL (switch it off on both
                   turbines to see it)
  expected damping zeta_fa = structural + YOUR aero_damping + the target zeta_add,fa while the
                   damper acts (pitch above its on-pitch); zeta_ss = structural +
                   zeta_add,ss while generating
  waves (offshore) irregular waves at 90 deg to the wind on the monopile (waves.py: JONSWAP sea,
                   Airy kinematics, Morison inertia force), weighted by the side-side shape from
                   YOUR family-M elements (homework.wave_shape) into one generalized side-side
                   force; one sea shared by the damped turbine and the twin.  The rotor gives the
                   side-side mode almost no aerodynamic damping, so a sea whose peak period lies
                   near the side-side period makes the tower ring: there the side-side damper pays.
Inputs: sliders for the two target added damping ratios (0 switches a damper off) and the notch
(1 on, 0 off); offshore also the significant wave height Hs (m, 0 = calm) and peak period Tp (s).  Settings (on-pitch, corners, torque limit, notch frequency, the tower block) from
R's public visible cases (homework.damping_data).
Units: SI; pitch in deg, torques reported in MN m, damping in %.
Packages: numpy.
"""

import copy
import math

import numpy as np

from windviz.live.dynamics import TurbineDynamics


def twin_of(src):
    """A fresh, independent copy of a source chain built by windviz.live.make_source: each layer
    remembers how it was made (attribute _ctor = (class, args, kwargs); the inner layer is not in
    args), so the copy is made again, bottom up, with new state and the same data."""
    chain = []
    s = src
    while s is not None:
        chain.append(s)
        s = s.__dict__.get("inner")
    cls, a, k = chain[-1].__dict__["_ctor"]
    out = cls(*a, **k)
    for lay in reversed(chain[:-1]):
        cls, a, k = lay.__dict__["_ctor"]
        out = cls(out, *a, **k)
    return out


class _Coupling:
    """The twin's hook (sources.SupervisedTurbine): the rotor in the wind relative to its own tower
    top, no dampers, and the damped turbine's notch (the same switch, YOUR notch_step, its own
    filter state), so the twin differs from the damped turbine only by the dampers."""

    def __init__(self, td, owner=None):
        self.td, self.dbeta_deg, self.dQ_Nm = td, 0.0, 0.0
        self.owner, self.nstate = owner, None                          # owner: the TowerDamping layer

    def measure_speed(self, Om):
        """The rotor speed (rad/s) the twin's controller is given: through YOUR notch_step when the
        damped turbine's notch is on (same filter, same frequency, its own state)."""
        o = self.owner
        if o is None or o.notch_on < 0.5:
            self.nstate = None
            return Om
        out, self.nstate = o.Rf.notch_step(self.nstate, float(Om), o.dt_s, o.dd["omega_notch"])
        y = float(out["y"])
        return y if math.isfinite(y) else Om

    def rotor_wind(self, U):
        v = self.td.v
        return U if v is None else U - self.td.phi_hub * float(v[0])


class TowerDamping:
    """Active tower damping (module header).  inner: the level-07b source (TurbineDynamics on top);
    dd: homework.damping_data's result; twin: twin_of(inner), the undamped copy."""

    FORWARD = TurbineDynamics.FORWARD
    GRAY = "#95a5a6"

    # ------------------------------------------------------------------
    # 1. Set-up: the gains, sliders, signals
    # ------------------------------------------------------------------
    def __init__(self, inner, dd, twin, zeta_add=0.05, wave=None):
        object.__setattr__(self, "inner", inner)
        from windviz.live import layer
        self.dd, self.Rf = dd, dd["R"]
        self.td, self.twin = layer(inner, TurbineDynamics), twin
        self.twin_td = layer(twin, TurbineDynamics)
        self.base, self.twin_base = self.td.base, self.twin_td.base
        self.dt_s, self.yaw0 = inner.dt_s, inner.yaw0
        self.tower = dd["tower"]
        self.zfa = self.zss = float(zeta_add)                         # target added damping ratios
        self.notch_on = 1.0
        self.groups = dict(getattr(inner, "groups", {}))
        self.inputs = list(inner.inputs) + [
            {"key": "zfa", "label": "fore-aft damper (pitch): target added damping (0 = off)", "unit": "%",
             "min": 0.0, "max": 10.0, "step": 0.5, "value": 100 * self.zfa},
            {"key": "zss", "label": "side-side damper (generator torque): target added damping (0 = off)", "unit": "%",
             "min": 0.0, "max": 10.0, "step": 0.5, "value": 100 * self.zss},
            {"key": "notch", "label": "notch filter on the rotor speed your controller sees, both turbines (1 on, 0 off)", "unit": "",
             "min": 0.0, "max": 1.0, "step": 1.0, "value": self.notch_on}]
        # the pitch loop's natural frequency w_n (rad/s), both turbines: your controller_params again
        # (make_source's remake_controller); a fast loop feeds the fore-aft mode (module header)
        self.wn = getattr(self.base, "pitch_wn", None)
        if self.wn is not None and callable(getattr(self.base, "remake_controller", None)):
            self.inputs.append({"key": "wn", "label": "pitch loop's natural frequency w_n, both turbines (fore-aft mode "
                                "at %.2f rad/s)" % (2 * np.pi * float(self.td.dyn["f_fa_Hz"])),
                                "unit": "rad/s", "min": 0.05, "max": 1.5, "step": 0.05, "value": round(self.wn, 2)})
        else:
            self.wn = None
        self.sea = None                                               # waves.WaveForcing, offshore only
        if wave is not None:
            from windviz.live.waves import WaveForcing
            self.sea = WaveForcing(wave["z_m"], wave["phi"], wave["depth_m"], wave["D_m"], Hs_m=0.0, Tp_s=7.0)
            self.inputs += [
                {"key": "Hs", "label": "waves at 90 deg to the wind: significant wave height (0 = calm sea)",
                 "unit": "m", "min": 0.0, "max": 5.0, "step": 0.25, "value": 0.0},
                {"key": "Tp", "label": "waves: peak period", "unit": "s", "min": 4.0, "max": 14.0, "step": 0.5,
                 "value": 7.0}]
        ch = dict(inner.channels)
        R = "R"
        ch.update({
            "x_fa_twin": {"label": "tower-top deflection fore-aft, undamped twin", "sym": "x_fa,twin", "unit": "m", "family": R},
            "x_ss_twin": {"label": "tower-top deflection side-side, undamped twin", "sym": "x_ss,twin", "unit": "m", "family": R},
            "M_base_twin": {"label": "tower-base fore-aft moment, undamped twin", "sym": "M_base,twin", "unit": "MN m", "family": R},
            "power_twin": {"label": "electrical power, undamped twin", "sym": "P_twin", "unit": "MW", "family": R},
            "pitch_twin": {"label": "collective blade pitch, undamped twin", "sym": "beta_twin", "unit": "deg", "family": R},
            "dbeta": {"label": "fore-aft damper's pitch increment (your fa_damper_step)", "sym": "Delta beta", "unit": "deg",
                      "family": R},
            "dQ": {"label": "side-side damper's generator-torque increment (your ss_damper_step)", "sym": "Delta Q",
                   "unit": "MN m", "family": R},
            "v_fa_est": {"label": "fore-aft velocity, estimated by your leaky integrator", "sym": "v_fa,est", "unit": "m/s",
                         "family": R},
            "v_ss_est": {"label": "side-side velocity, estimated by your leaky integrator", "sym": "v_ss,est", "unit": "m/s",
                         "family": R},
            "rpm_meas": {"label": "rotor speed your controller sees (after your notch)", "sym": "Omega_meas", "unit": "rpm",
                         "family": R},
            "pitch_rate": {"label": "pitch rate", "sym": "beta'", "unit": "deg/s", "family": R},
            "pitch_rate_twin": {"label": "pitch rate, undamped twin", "sym": "beta'_twin", "unit": "deg/s", "family": R},
            "zeta_fa_exp": {"label": "fore-aft damping expected: structural + aero + your damper's target while it acts",
                            "sym": "zeta_fa", "unit": "%", "family": R},
            "zeta_ss_exp": {"label": "side-side damping expected: structural + your damper's target while generating",
                            "sym": "zeta_ss", "unit": "%", "family": R},
            "DEL_fa": {"label": "tower-base fore-aft DEL, damped / undamped twin (your dynamic_amplification, 10 min)",
                       "sym": "DEL_fa ratio", "unit": "", "family": R},
            "DEL_ss": {"label": "tower-base side-side DEL, damped / undamped twin (your dynamic_amplification, 10 min)",
                       "sym": "DEL_ss ratio", "unit": "", "family": R}})
        if self.sea is not None:
            ch.update({
                "eta": {"label": "sea surface at the pile (waves at 90 deg to the wind)", "sym": "eta", "unit": "m",
                        "family": R, "min": -3.0, "max": 3.0},
                "F_wave": {"label": "wave force on the side-side mode (Morison inertia, weighted by your tower shape)",
                           "sym": "F_wave", "unit": "kN", "family": R}})
            self.sea.set_sea(4.0, 7.0)                                 # fixed scale: 3 std of a rough sea
            ch["F_wave"]["max"] = float(np.ceil(3.0 * self.sea.force_std() / 1e4) * 10.0)
            ch["F_wave"]["min"] = -ch["F_wave"]["max"]                # it swings about zero
            self.sea.set_sea(0.0, 7.0)
        # the twin shares the damped turbine's fixed scales
        for k, src_k in (("x_fa_twin", "x_fa"), ("M_base_twin", "M_base_dyn"), ("power_twin", "power_MW"),
                         ("pitch_twin", "pitch"), ("x_ss_twin", "x_ss")):
            if "max" in ch.get(src_k, {}):
                ch[k]["max"] = ch[src_k]["max"]
        for k in ("DEL_fa", "DEL_ss"):
            ch[k].update(max=1.5, ref={"value": 1.0, "label": "no change 1", "place": "above"})
        ch["zeta_fa_exp"]["max"] = ch["zeta_ss_exp"]["max"] = 20.0
        self.channels = ch
        self.groups.update({
            "fore-aft": {"label": "tower-top fore-aft deflection", "members": ["x_fa", "x_fa_twin", "tower_defl"],
                         "names": ["damped", "undamped twin", "quasi-static"], "gray": ["x_fa_twin"]},
            "side-side": {"label": "tower-top side-side deflection", "members": ["x_ss", "x_ss_twin", "x_ss_qs"],
                          "names": ["damped", "undamped twin", "quasi-static"], "gray": ["x_ss_twin"]},
            "base": {"label": "tower-base fore-aft moment", "members": ["M_base_dyn", "M_base_twin", "M_base"],
                     "names": ["damped", "undamped twin", "rigid"], "gray": ["M_base_twin"]},
            "pitch": {"label": "collective pitch", "members": ["pitch", "pitch_twin", "pitch_dem"],
                      "names": ["actual", "undamped twin", "demand"], "gray": ["pitch_twin"]},
            "power": {"label": "electrical power", "members": ["power_MW", "power_twin"], "names": ["damped", "undamped twin"],
                      "gray": ["power_twin"]},
            "rate": {"label": "pitch rate", "members": ["pitch_rate", "pitch_rate_twin"], "names": ["damped", "undamped twin"],
                     "gray": ["pitch_rate_twin"]},
            "speed": {"label": "rotor speed", "members": ["rpm", "rpm_meas"], "names": ["actual", "your controller sees"]},
            "velocity": {"label": "estimated tower-top velocity", "members": ["v_fa_est", "v_ss_est"],
                         "names": ["fore-aft", "side-side"]},
            "DEL": {"label": "tower-base DEL, damped / undamped", "members": ["DEL_fa", "DEL_ss"], "names": ["fore-aft", "side-side"]},
            "damping": {"label": "damping ratios", "members": ["zeta_fa_exp", "zeta_ss_exp", "zeta_flap"],
                        "names": ["tower fore-aft", "tower side-side", "blade flap"]}})
        self._gains()
        # both turbines: the rotor in the wind relative to the tower top (module header)
        self.td.coupled = self.twin_td.coupled = True
        self.td.wave = self.twin_td.wave = self.sea                    # one sea for both (None on land)
        self.base.hook = self                                          # dampers, notch, coupling
        self.twin_base.hook = _Coupling(self.twin_td, self)            # coupling and the same notch
        self.reset_damping()

    # attribute handling as in sources.BladeLoads: the inner source does the simulating
    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "inner"), name)

    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name in self.FORWARD:
            setattr(self.inner, name, value)

    # ------------------------------------------------------------------
    # 2. Gains (YOUR damper_gains), the hook the plant calls, controls
    # ------------------------------------------------------------------
    def _gains(self):
        dd = self.dd
        g = self.Rf.damper_gains(tower=copy.deepcopy(self.tower), dT_dbeta_N_rad=list(dd["slopes"]),
                                 zeta_add_fa=self.zfa, zeta_add_ss=self.zss)
        Gfa = [float(x) for x in np.ravel(g["G_fa_deg_per_m_s"])]
        self.fa_params = {"pitch_deg": list(dd["pitch_line"]), "gain_deg_per_m_s": Gfa,
                          "on_deg": dd["on_deg"], "corner_rad_s": dd["corner_fa"]}
        self.ss_params = {"gain_Nm_per_m_s": float(np.ravel(g["G_ss_Nm_per_m_s"])[0]),
                          "limit_Nm": dd["limit_Nm"], "corner_rad_s": dd["corner_ss"]}

    def rotor_wind(self, U):
        """The wind the damped rotor works in (m/s): U - phi_hub v_fa (module header)."""
        v = self.td.v
        return U if v is None else U - self.td.phi_hub * float(v[0])

    def measure_speed(self, Om):
        """The rotor speed (rad/s) your controller is given: through your notch_step when it is on."""
        if self.notch_on < 0.5:
            self.nstate = self.Om_meas = None
            return Om
        out, self.nstate = self.Rf.notch_step(self.nstate, float(Om), self.dt_s, self.dd["omega_notch"])
        y = float(out["y"])
        self.Om_meas = y if math.isfinite(y) else Om
        return self.Om_meas

    def set(self, key, value):
        if key == "zfa":
            self.zfa = float(np.clip(value, 0.0, 20.0)) / 100.0
            self._gains()
        elif key == "zss":
            self.zss = float(np.clip(value, 0.0, 20.0)) / 100.0
            self._gains()
        elif key == "notch":
            self.notch_on = 1.0 if value >= 0.5 else 0.0
        elif key == "wn" and self.wn is not None:
            wn = float(np.clip(value, 0.05, 1.5))
            ctl, _ = self.base.remake_controller(wn)
            if ctl is not None:                                       # same controller for both turbines;
                self.wn = wn                                          # each keeps its own controller state
                self.base.fn, self.base.params = ctl
                self.twin_base.fn, self.twin_base.params = ctl
        elif key in ("Hs", "Tp") and self.sea is not None:
            Hs, Tp = (value, self.sea.Tp) if key == "Hs" else (self.sea.Hs, value)
            self.sea.set_sea(float(np.clip(Hs, 0.0, 5.0)), float(np.clip(Tp, 4.0, 14.0)))
        else:
            self.inner.set(key, value)
            self.twin.set(key, value)

    def defaults(self, U0=None, turb=None):
        """New starting wind and turbulence for both turbines (sources.SupervisedTurbine.defaults)."""
        self.base.defaults(U0=U0, turb=turb)
        self.twin_base.defaults(U0=U0, turb=turb)
        self.reset()

    def warm_up(self, settle_s=60.0, max_s=900.0):
        """Your controller's start-up on the damped turbine (sources.SupervisedTurbine.warm_up), then
        the twin run to the same time, so both see the same wind from here on."""
        on = self.base.warm_up(settle_s=settle_s, max_s=max_s)
        while self.twin_base.t < self.base.t - 0.5 * self.dt_s:
            self.twin_base.step()
        return on

    def reset(self):
        self.inner.reset()
        self.twin.reset()
        self.reset_damping()

    def reset_loads(self):
        for s in (self.inner, self.twin):
            if hasattr(s, "reset_loads"):
                s.reset_loads()
        self.reset_damping()

    def reset_dyn(self):
        self.inner.reset_dyn()
        self.twin.reset_dyn()
        self.reset_damping()

    def reset_damping(self):
        self.sfa = self.sss = self.nstate = None                       # your step functions' states
        if isinstance(getattr(self.twin_base, "hook", None), _Coupling):
            self.twin_base.hook.nstate = None                          # the twin's notch state
        self.dbeta_deg = self.dQ_Nm = 0.0                               # the hook's increments
        self.Om_meas = None
        self.beta_prev = self.beta_prev_twin = None
        self.h_fa, self.h_fa_t, self.h_ss, self.h_ss_t = [], [], [], []  # base-moment histories (N m)
        self.n = 0
        self.del_fa = self.del_ss = 1.0

    # ------------------------------------------------------------------
    # 3. One plant step: both turbines, your dampers, the comparison
    # ------------------------------------------------------------------
    def _accelerations(self):
        """(a_fa, a_ss) (m/s^2) at the end of the step from YOUR tower_rhs (module header)."""
        td = self.td
        tw = copy.deepcopy(self.tower)
        for j, key in ((0, "fore_aft"), (1, "side_side")):
            om = 2 * math.pi * float(td.f[j])
            tw[key].update(f_Hz=float(td.f[j]), m_kg=float(td.m[j]), zeta=float(td.zeta[j]),
                           k_N_m=float(td.m[j]) * om * om)
        # the forces as the thrust and generator torque your tower_rhs multiplies by the block's own
        # lever arms, so it gets back exactly the modal forces of level 07b
        T_eff = float(td.F[0]) / float(tw["fore_aft"]["phi_hub"])
        Q_eff = -float(td.F[1]) / float(tw["side_side"]["phi_roll_rad_m"])
        d = self.Rf.tower_rhs(x_fa_m=[float(td.x[0])], v_fa_m_s=[float(td.v[0])], x_ss_m=[float(td.x[1])],
                              v_ss_m_s=[float(td.v[1])], T_N=[T_eff], Q_gen_Nm=[Q_eff], tower=tw)
        a = float(np.ravel(d["dv_fa"])[0]), float(np.ravel(d["dv_ss"])[0])
        return tuple(x if math.isfinite(x) else 0.0 for x in a)

    @staticmethod
    def _ratio(Qf, M_twin, M_damped, n_eq, last):
        """DEL(damped) / DEL(twin) by your dynamic_amplification; the last value when it is 0/0 (no
        cycles in a steady wind)."""
        try:
            r = Qf.dynamic_amplification(M_qs_Nm=M_twin, M_dyn_Nm=M_damped, m=4.0, n_eq=n_eq)
            x = float(np.ravel(r["ratio"])[0])
            return x if math.isfinite(x) else last
        except (ZeroDivisionError, FloatingPointError, ValueError):
            return last

    def step(self):
        h = self.dt_s
        st = self.inner.step()                                         # the damped turbine
        v = st["values"]
        a_fa, a_ss = self._accelerations()
        generating = v.get("power_MW", 0.0) > 0.0
        o, self.sfa = self.Rf.fa_damper_step(self.sfa, a_fa, float(v.get("pitch", 0.0)), h, self.fa_params)
        db, vfa = float(o["dbeta_deg"]), float(o["v_est_m_s"])
        o, self.sss = self.Rf.ss_damper_step(self.sss, a_ss, bool(generating), h, self.ss_params)
        dq, vss = float(o["dQ_Nm"]), float(o["v_est_m_s"])
        self.dbeta_deg = db if math.isfinite(db) else 0.0              # act on the next plant step
        self.dQ_Nm = dq if math.isfinite(dq) else 0.0
        sv = self.twin.step()["values"]                                # the undamped twin, same wind
        self.n += 1
        # the base moments of both, and every 10 s their DEL ratio by your dynamic_amplification
        Hs = self.td.H
        self.h_fa.append(self.td.Mdyn)
        self.h_fa_t.append(self.twin_td.Mdyn)
        self.h_ss.append(float(self.td.k_modal[1] * self.td.x[1]) * Hs)
        self.h_ss_t.append(float(self.twin_td.k_modal[1] * self.twin_td.x[1]) * Hs)
        win = int(round(600.0 / h))
        for lst in (self.h_fa, self.h_fa_t, self.h_ss, self.h_ss_t):
            if len(lst) > win:
                del lst[:len(lst) - win]
        if self.n % int(round(10.0 / h)) == 0 and len(self.h_fa) >= int(round(30.0 / h)):
            Qf = self.td.Qf
            n_eq = len(self.h_fa) * h
            self.del_fa = self._ratio(Qf, self.h_fa_t, self.h_fa, n_eq, self.del_fa)
            self.del_ss = self._ratio(Qf, self.h_ss_t, self.h_ss, n_eq, self.del_ss)
        b, bt = float(v.get("pitch", 0.0)), float(sv.get("pitch", 0.0))
        rate = 0.0 if self.beta_prev is None else (b - self.beta_prev) / h
        rate_t = 0.0 if self.beta_prev_twin is None else (bt - self.beta_prev_twin) / h
        self.beta_prev, self.beta_prev_twin = b, bt
        acting = b > self.dd["on_deg"] and self.zfa > 0.0             # the fore-aft damper's own gate
        v.update({"x_fa_twin": sv.get("x_fa", 0.0), "x_ss_twin": sv.get("x_ss", 0.0),
                  "M_base_twin": sv.get("M_base_dyn", 0.0), "power_twin": sv.get("power_MW", 0.0),
                  "pitch_twin": bt, "dbeta": self.dbeta_deg, "dQ": self.dQ_Nm / 1e6,
                  "v_fa_est": vfa, "v_ss_est": vss,
                  "rpm_meas": (self.Om_meas if self.Om_meas is not None else v.get("rpm", 0.0) * math.pi / 30) * 30 / math.pi,
                  "pitch_rate": rate, "pitch_rate_twin": rate_t,
                  "zeta_fa_exp": 100 * (float(self.td.zeta[0]) + self.td.zeta_aero + (self.zfa if acting else 0.0)),
                  "zeta_ss_exp": 100 * (float(self.td.zeta[1]) + (self.zss if generating else 0.0)),
                  "DEL_fa": self.del_fa, "DEL_ss": self.del_ss})
        if self.sea is not None:
            tb = self.base.t
            v.update({"eta": self.sea.eta(tb), "F_wave": self.sea.force(tb) / 1e3})
        return st
