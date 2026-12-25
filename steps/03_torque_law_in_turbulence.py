"""
03_torque_law_in_turbulence.py -- build-up step 03 of the live turbine view: the rotor flown by
YOUR torque law (family E) through turbulent wind, in real time -- the first step with dynamics.

Purpose: the third layer of the live simulator (windviz.live).  Step 02 jumped from one steady
point to the next; here the rotor has inertia, the wind is turbulent, and your sampled torque
controller (torque_step) sets the generator torque every 0.05 s from the measured rotor speed.
Watch the rotor speed lag the gusts, the operating point wander around your steady curves, the
torque law's regions switch, and the power follow.  The speed menu (up to 3600 x) runs the
simulation fast while the rotor is still drawn turning at its real rate.

Method (the course's plant, the one that grades the capstone, control H; Jonkman et al. 2009,
Sec. 7.4; Burton et al. 2011, Wind Energy Handbook, Ch. 8):
  rotor          J dOmega/dt = Q_aero + Q_gen                  (RK4, step 0.05 s)
  aerodynamics   Q_aero = 1/2 rho pi R^3 U^2 C_Q(lambda, beta),  lambda = Omega R / U
                 (the package's steady-BEM table)
  generator      Q_gen = your torque_step on the measured speed (filter, torque law, rate limit),
                 clipped to [-Q_max, 0]
  power          P_elec = -Q_gen Omega eta
  wind           U(t) = U_mean + s sigma_1(U_mean) f(t): rotor-averaged turbulence from the course's
                 capstone cases, normalized by the IEC class B normal turbulence model
                 sigma_1 = 0.14 (0.75 U_mean + 5.6 m/s) (IEC 61400-1 ed. 3, 6.3.1.3); s = 1 by default
  spin-up time   t_spin = J Omega_r^2 / P_rated: how long rated torque takes to accelerate the rotor
                 from rest to rated speed (a measure of how sluggish the rotor is)
STAND-INS until step 04: the blade pitch follows your steady schedule (C) where it is in region 3,
else fine pitch (an ideal pitch that knows the wind, so above rated the speed is unrealistically
steady); the turbine parks when your schedule parks it at the MEAN wind (a stand-in supervisor).

Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; families C and E
must pass (else the view falls back to step 02 or 01 and says why).
Outputs: a short check run printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: turbine sheet, table and turbulent winds from your windpower package and the public
visible cases (windviz.cases).
Units: m/s, rpm, rad/s, deg, MW, MN m, s.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the loop needs a published turbine's data)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = 8.0                # starting mean wind speed at hub height (m/s)
CHECK_WINDS = (8.0, 14.0)   # mean winds of the short check run before the view opens (m/s)
CHECK_S = 300.0         # length of each check run (simulated s; the first 30 s are discarded)
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
SPEED = 1.0             # simulated seconds per wall-clock second (1 = real time)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your homework unlocks
# ---------------------------------------------------------------------------
import numpy as np                            # noqa: E402
from windviz import live                      # noqa: E402
from windviz.live import steps                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = steps.package_for(__file__, PACKAGE)

print("Step 03: your torque law (E) flying the rotor through turbulent wind, in real time.")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. Your functions: the schedule (C) for the stand-ins, the torque controller (E)
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0, yaw_deg=NACELLE_DEG, step=3,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

if isinstance(src, live.sources.TorqueLoop):
    p = src.params
    Om_r = p["Omega_rated_rad_s"]                              # rated rotor speed of the law (rad/s)
    t_spin = src.J * Om_r ** 2 / p["P_mech_W"]                 # spin-up time constant (s)
    print("Rotor inertia J = %.3g kg m^2: spin-up time J Omega_r^2 / P = %.1f s (the rotor cannot follow "
          "gusts shorter than this)." % (src.J, t_spin))
    print("Torque law: cut-in %.2f rpm, region 2 from %.2f rpm (Q = k Omega^2, k = %.3g N m s^2), "
          "rated %.2f rpm, torque limit %.2f MN m."
          % (p["Omega_cutin_rad_s"] * 30 / np.pi, p["Omega_rgn2_rad_s"] * 30 / np.pi, p["k_Nms2"],
             Om_r * 30 / np.pi, p["Q_max_Nm"] / 1e6))
    print("Turbulence: %s." % ("rotor-averaged winds of the capstone cases, scaled to IEC class B"
                               if src.bank else "none available (steady wind)"))

    # a short check: mean power and speed spread in turbulence, against your steady schedule
    for Um in CHECK_WINDS:
        src.reset()
        src.set("U_mean", Um)
        n = int(CHECK_S / src.dt_s)
        rec = np.array([[v["power_MW"], v["rpm"], v["U"]] for v in (src.step()["values"] for _ in range(n))])
        rec = rec[int(30.0 / src.dt_s):]                       # drop the first 30 s (start-up transient)
        P_st = float(np.interp(Um, src.S["U_m_s"], src.S["P_elec_W"])) / 1e6
        print("Mean wind %.1f m/s (rotor wind sd %.2f m/s): power %.2f MW (steady schedule %.2f MW, %+.1f %%), "
              "rotor speed %.2f +/- %.2f rpm." % (Um, rec[:, 2].std(), rec[:, 0].mean(), P_st,
                                                 100 * (rec[:, 0].mean() / P_st - 1) if P_st > 0 else 0.0,
                                                 rec[:, 1].mean(), rec[:, 1].std()))
    src.reset()
    print("Showing: %s.  Set the mean wind, the turbulence and the speed in the page." % label)
else:
    print("Showing: %s (families C and E are needed for the torque loop)." % label)

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 04 replaces the stand-ins with your pitch controller and supervisor (F, G, H).")
