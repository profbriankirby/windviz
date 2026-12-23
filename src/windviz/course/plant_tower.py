# VENDORED from turbine_courseware 3_support/src/courseware/plant_tower.py by windviz tools/vendor_course.py: edit the source there, not here.
"""
courseware.plant_tower -- the course's wind turbine (courseware.plant) with the tower's first
fore-aft and side-side modes, for family R (active tower damping).  numpy only (Gradescope,
Pyodide).  It reproduces turbine_dynamics step 10h (tdyn.control.tower_damping.simulate) with
the turbine data sheet's tower block and the package's coefficient table.

Model (additions to courseware.plant; equations as in tdyn.control.tower_damping)
  states: rotor speed Omega; tower-top fore-aft x_fa, v_fa and side-side x_ss, v_ss (m, m/s)
  aerodynamics at the RELATIVE wind U_r = U_rotor - phi_hub v_fa:
      Q_aero = (1/2) rho pi R^3 U_r^2 CQ(lambda, beta),  T = (1/2) rho pi R^2 U_r^2 CT(lambda, beta)
  m_fa x_fa'' + c_fa x_fa' + k_fa x_fa = phi_hub T           (c = 2 zeta m omega, k = m omega^2)
  m_ss x_ss'' + c_ss x_ss' + k_ss x_ss = phi_roll (-Q_gen)   (the generator's reaction moment)
  J Omega' = Q_aero + Q_gen (+ the brake as in courseware.plant: held at rest, or opposing motion)
  all four tower states and Omega by one RK4 step with the commands and the wind held
  measurements: as courseware.plant plus a_fa_m_s2, a_ss_m_s2 (exact tower-top accelerations
  at the start of the step)
  tower-base moments: M = k x L (the modal elastic force at the hub height L above the base)
The run starts with the tower at its static deflection under the initial thrust and the
initial generator reaction (taken equal to the aerodynamic torque), plus optional kicks.
Units: SI; pitch in deg.  Packages: numpy.
"""

import numpy as np

from windviz.course.plant import MODES, AeroTable, plant_constants


def tower_constants(sheet):
    """The two modes' constants from the sheet's tower block (k, c, m, phi)."""
    tw = sheet["tower"]
    out = {"L_m": tw["hub_above_base_m"]}
    for key, blk in (("fa", tw["fore_aft"]), ("ss", tw["side_side"])):
        w = 2 * np.pi * blk["f_Hz"]
        out[key] = {"m": blk["m_kg"], "k": blk["m_kg"] * w * w, "c": 2 * blk["zeta"] * blk["m_kg"] * w,
                    "phi": blk["phi_hub"] if key == "fa" else blk["phi_roll_rad_m"]}
    return out


class AeroTableCT(AeroTable):
    """Torque and thrust from the CQ and CT tables (bilinear, clipped)."""

    def __init__(self, table, R, rho):
        super().__init__(table, R, rho)
        self.T = np.asarray(table["CT"], float)
        self.kT = 0.5 * rho * np.pi * R ** 2

    def both(self, U, Omega, pitch):
        L, B = self.L, self.B
        x = min(max(Omega * self.R / max(U, 1e-6), L[0]), L[-1])
        y = min(max(pitch, B[0]), B[-1])
        i = min(max(int(np.searchsorted(L, x)) - 1, 0), L.size - 2)
        j = min(max(int(np.searchsorted(B, y)) - 1, 0), B.size - 2)
        tx = (x - L[i]) / (L[i + 1] - L[i])
        ty = (y - B[j]) / (B[j + 1] - B[j])
        w = ((1 - tx) * (1 - ty), tx * (1 - ty), (1 - tx) * ty, tx * ty)
        idx = ((i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1))
        cq = sum(wk * self.C[a, b] for wk, (a, b) in zip(w, idx))
        ct = sum(wk * self.T[a, b] for wk, (a, b) in zip(w, idx))
        return self.k * U * U * cq, self.kT * U * U * ct


def tower_rhs(x_fa, v_fa, x_ss, v_ss, T_N, M_x_Nm, tc):
    """(x_fa', v_fa', x_ss', v_ss') of the two modes (module header)."""
    fa, ss = tc["fa"], tc["ss"]
    return (v_fa, (fa["phi"] * T_N - fa["c"] * v_fa - fa["k"] * x_fa) / fa["m"],
            v_ss, (ss["phi"] * M_x_Nm - ss["c"] * v_ss - ss["k"] * x_ss) / ss["m"])


def simulate(step, params, sheet, table, U_rotor, U_nacelle, dt, Omega0, pitch0, kicks=(0.0, 0.0),
             rhs=tower_rhs):
    """Run the turbine + tower with the controller step function (module header).  The plant
    starts running at Omega0, pitch0 (no start from rest: family R is about operation).
    rhs: the tower-mode equations (the student's tower_rhs on the practice page)."""
    c = plant_constants(sheet)
    tc = tower_constants(sheet)
    aero = AeroTableCT(table, c["R_m"], c["rho_kg_m3"])
    phi = tc["fa"]["phi"]
    n = len(U_rotor) - 1
    Om, b = float(Omega0), float(pitch0)
    Qa0, T0 = aero.both(float(U_rotor[0]), Om, b)
    s = np.array([Om, phi * T0 / tc["fa"]["k"] + kicks[0], 0.0,
                  tc["ss"]["phi"] * Qa0 / tc["ss"]["k"] + kicks[1], 0.0])
    r = c["pitch_rate_deg_s"] * dt

    def deriv(z, U, b, Qg, Qb):
        Om_, xf, vf, xs, vs = z
        Qa, T = aero.both(U - phi * vf, Om_, b)
        Qnet = Qa + Qg
        if Qb > 0:
            Qnet -= np.sign(Om_) * Qb if Om_ != 0 else np.sign(Qnet) * min(abs(Qnet), Qb)
        d = rhs(xf, vf, xs, vs, T, -Qg, tc)
        return np.array([Qnet / c["J_kg_m2"], d[0], d[1], d[2], d[3]], float), Qa, T

    keys = ("t_s", "U", "U_nacelle", "Omega", "pitch", "pitch_dem", "Q_aero", "Q_gen", "T", "x_fa", "x_ss",
            "a_fa", "a_ss", "mode", "P_elec", "M_fa_base", "M_ss_base")
    h = {k: [] for k in keys}
    state, Qg_prev = None, -Qa0
    for i in range(n + 1):
        t = i * dt
        U, Un = float(U_rotor[i]), float(U_nacelle[i])
        d0, Qa, T = deriv(s, U, b, Qg_prev, 0.0)
        cmd, state = step(state, {"t_s": t, "dt_s": dt, "Omega_rad_s": float(s[0]), "pitch_deg": b,
                                  "U_m_s": Un, "a_fa_m_s2": float(d0[2]), "a_ss_m_s2": float(d0[4])}, params)
        q = float(cmd["Q_gen_Nm"])
        dem = float(cmd["pitch_dem_deg"])
        if not (np.isfinite(q) and np.isfinite(dem)):
            raise ValueError("the controller returned a torque of %r and a pitch demand of %r" % (q, dem))
        Qg = min(max(q, -c["Q_gen_max_Nm"]), 0.0)
        Qb = c["brake_Nm"] if cmd.get("brake_on", False) else 0.0
        mode = cmd.get("mode", -1)
        mode = MODES.index(mode) if isinstance(mode, str) and mode in MODES else mode
        for k, v in (("t_s", t), ("U", U), ("U_nacelle", Un), ("Omega", s[0]), ("pitch", b), ("pitch_dem", dem),
                     ("Q_aero", Qa), ("Q_gen", Qg), ("T", T), ("x_fa", s[1]), ("x_ss", s[3]), ("a_fa", d0[2]),
                     ("a_ss", d0[4]), ("mode", int(mode)), ("P_elec", -Qg * s[0] * c["gen_eff"]),
                     ("M_fa_base", tc["fa"]["k"] * s[1] * tc["L_m"]), ("M_ss_base", tc["ss"]["k"] * s[3] * tc["L_m"])):
            h[k].append(float(v) if k != "mode" else v)
        if i == n:
            break
        k1 = deriv(s, U, b, Qg, Qb)[0]
        k2 = deriv(s + dt / 2 * k1, U, b, Qg, Qb)[0]
        k3 = deriv(s + dt / 2 * k2, U, b, Qg, Qb)[0]
        k4 = deriv(s + dt * k3, U, b, Qg, Qb)[0]
        s = s + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        b = min(max(b + min(max(dem - b, -r), r), c["pitch_min_deg"]), c["pitch_max_deg"])
        Qg_prev = Qg
    h["dt_s"] = dt
    return h
