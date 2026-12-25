"""Irregular sea waves pushing an offshore turbine's tower sideways (live build-up step 08, preset).

Purpose
    Offshore, wind and waves often come from different directions.  Waves at 90 deg to the wind push
    the monopile side-side, where the rotor gives almost no aerodynamic damping (only the structure's
    ~1 %).  When the sea's peak period lies near the side-side natural period, the tower rings.  This is
    where the side-side damper (generator torque, family R) pays most.  This module makes the
    generalized side-side force of such a sea on the first side-side mode, for step 08's preset.

Method (linear wave theory with the Morison inertia force; standard textbook offshore loading)
    1. Sea state: JONSWAP spectrum (DNV-RP-C205, eq. 3.5.5.4, from training data, not re-checked here)
           S(w) = A 5/16 Hs^2 wp^4 w^-5 exp(-5/4 (w/wp)^-4) gamma^exp(-(w - wp)^2 / (2 sig^2 wp^2))
       with wp = 2 pi / Tp, gamma = 3.3, sig = 0.07 (w <= wp) or 0.09, A = 1 - 0.287 ln(gamma).
       The sea surface is a sum of n_w Airy waves with random phases ph_i (fixed seed):
           eta(t) = sum_i a_i cos(w_i t + ph_i),   a_i = sqrt(2 S(w_i) dw)          (m)
    2. Dispersion, finite depth h (m):  w^2 = g k tanh(k h), solved for the wave number k (rad/m) by
       Newton's method from the deep-water k = w^2 / g.
    3. Water particle acceleration at height z (m, 0 at the still water level, -h at the mudline):
           du/dt(z, t) = sum_i a_i w_i^2 cosh(k_i (z + h)) / sinh(k_i h) sin(w_i t + ph_i)
       (Airy 1845; e.g. Dean & Dalrymple, Water Wave Mechanics, ch. 4).
    4. Force per unit length on the pile of diameter D (m), Morison's inertia term only:
           f(z, t) = rho Cm (pi D^2 / 4) du/dt                (N/m), rho = 1025 kg/m^3, Cm = 2.0
       The drag term (proportional to u|u|) is left out: for D = 10 m and Hs ~ 2.5 m the
       Keulegan-Carpenter number KC = u_max T / D is small (about 1), so inertia dominates
       (DNV-RP-C205 sec. 6, from training data).
    5. Generalized force on the side-side mode with shape phi(z) (1 at the tower top):
           F_ss(t) = integral_{-h}^{0} f(z, t) phi(z) dz = sum_i G_i sin(w_i t + ph_i)
           G_i = rho Cm pi D^2 / 4 a_i w_i^2 integral cosh(k_i (z + h)) / sinh(k_i h) phi(z) dz
       G_i is computed once per sea state; each time step costs one sum of n_w sines.
    The same model as turbine_dynamics' step 10h (tdyn.control.tower_damping.wave_force_ss).

Inputs   z_m, phi (the side-side shape on the support stations, 1 at the tower top), depth h (m),
         pile diameter D at the waterline (m), Hs (m), Tp (s), seed.
Outputs  force(t) (N, generalized, on the tower-top coordinate) and eta(t) (m, the sea surface at the
         pile).
Units    SI.  Requires numpy only.
"""
import math

import numpy as np

G_ACC = 9.81                     # gravitational acceleration (m/s^2)


# ---------------------------------------------------------------------------
# 1. The sea state and the wave numbers
# ---------------------------------------------------------------------------
def jonswap(w, Hs, Tp, gamma=3.3):
    """JONSWAP spectral density S(w) (m^2 s/rad) at the angular frequencies w (rad/s) (module header)."""
    wp = 2.0 * math.pi / Tp                                     # peak angular frequency (rad/s)
    sig = np.where(w <= wp, 0.07, 0.09)                         # peak width parameters
    A = 1.0 - 0.287 * math.log(gamma)                           # normalizing factor: keeps Hs = 4 sqrt(m0)
    S = A * 5.0 / 16.0 * Hs ** 2 * wp ** 4 * w ** -5 * np.exp(-1.25 * (w / wp) ** -4)
    return S * gamma ** np.exp(-0.5 * ((w - wp) / (sig * wp)) ** 2)


def wave_numbers(w, depth):
    """k (rad/m) from w^2 = g k tanh(k h) by Newton's method, vectorized over w (rad/s)."""
    k = w ** 2 / G_ACC                                          # deep-water start
    for _ in range(50):
        kd = np.minimum(k * depth, 300.0)                       # cosh^2 stays finite (deep water: sech^2 ~ 0)
        th = np.tanh(kd)
        f = G_ACC * k * th - w ** 2
        df = G_ACC * th + G_ACC * k * depth / np.cosh(kd) ** 2
        k = k - f / df
    return k


# ---------------------------------------------------------------------------
# 2. The generalized side-side force of a sea on the tower's mode
# ---------------------------------------------------------------------------
class WaveForcing:
    """Irregular waves at 90 deg to the wind on a monopile, as a generalized side-side force."""

    def __init__(self, z_m, phi, depth_m, D_m, Hs_m=0.0, Tp_s=7.0, seed=1, Cm=2.0, rho=1025.0, n_w=200):
        self.depth, self.D, self.Cm, self.rho = float(depth_m), float(D_m), float(Cm), float(rho)
        self.w = np.linspace(0.3, 3.0, n_w)                     # angular frequencies (rad/s): periods 2-21 s
        self.dw = self.w[1] - self.w[0]
        self.k = wave_numbers(self.w, self.depth)               # rad/m
        self.ph = np.random.default_rng(seed).uniform(0.0, 2.0 * math.pi, n_w)   # fixed random phases
        # the shape-weighted depth integral of the Airy acceleration profile, once (m)
        z = np.linspace(-self.depth, 0.0, 201)                  # stations in the water column (m); fine
                                                                # enough for the short waves' shallow profile
        ph = np.interp(z, np.asarray(z_m, float), np.asarray(phi, float))
        kz = np.minimum(np.outer(self.k, z + self.depth), 300.0)
        prof = np.cosh(kz) / np.sinh(np.minimum(self.k * self.depth, 300.0))[:, None]
        self.I_phi = np.trapezoid(prof * ph[None, :], z, axis=1)
        self.phi_wl = float(ph[-1])                             # the shape at the still water level
        self.set_sea(Hs_m, Tp_s)

    def set_sea(self, Hs_m, Tp_s):
        """New significant wave height Hs (m) and peak period Tp (s); the phases stay, so the sea
        changes smoothly in amplitude, not by a jump to an unrelated record."""
        self.Hs, self.Tp = max(float(Hs_m), 0.0), min(max(float(Tp_s), 2.0), 20.0)
        self.a = np.sqrt(2.0 * jonswap(self.w, max(self.Hs, 1e-9), self.Tp) * self.dw) if self.Hs > 0 else 0.0 * self.w
        self.G = self.rho * self.Cm * math.pi * self.D ** 2 / 4.0 * self.a * self.w ** 2 * self.I_phi   # N

    def force(self, t):
        """Generalized side-side force (N) at time t (s): sum_i G_i sin(w_i t + ph_i)."""
        return float(self.G @ np.sin(self.w * t + self.ph)) if self.Hs > 0 else 0.0

    def eta(self, t):
        """Sea surface elevation (m) at the pile at time t (s)."""
        return float(self.a @ np.cos(self.w * t + self.ph)) if self.Hs > 0 else 0.0

    def force_std(self):
        """Standard deviation (N) of the generalized force: sqrt(sum G_i^2 / 2)."""
        return float(math.sqrt(0.5 * float(self.G @ self.G)))
