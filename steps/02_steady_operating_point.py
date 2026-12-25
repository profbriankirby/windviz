"""
02_steady_operating_point.py -- build-up step 02 of the live turbine view: the turbine at its steady
operating point for a wind speed you set, flown by YOUR control schedule (family C) and, with
family T, YOUR performance tables for the thrust.

Purpose: the second layer of the live simulator (windviz.live).  Step 01's constant rotor speed is
replaced by a SOURCE that looks up the ideal steady operating point at the wind speed on the slider:
the rotor speed, blade pitch, power and control region your operating_points returns.  Nothing is
dynamic yet (no inertia, no turbulence: step 03): when you move the wind slider the turbine jumps to
its new steady point.  A wind ramp moves the wind slowly through cut-in, rated and cut-out, so you
can watch the regions change: parked, the minimum rotor speed, the optimal tip-speed ratio, the
rated speed, then pitching to shed power, then parked again with the blades feathered.

Method (the steady operating point; course family C, Burton et al. 2011, Wind Energy Handbook,
Ch. 8; Jonkman et al. 2009, Sec. 7):
  tip-speed ratio      lambda = Omega R / U
  power                P = eta 1/2 rho pi R^2 U^3 C_P(lambda, beta)
  region 2 (below rated):  the pitch and lambda that maximize C_P, with Omega held between the
                           minimum and rated rotor speeds
  region 3 (above rated):  Omega at rated, the pitch (toward feather) that holds P at rated
  thrust (family T)    T = 1/2 rho pi R^2 U^2 C_T(lambda, beta), C_T from your performance tables
Your operating_points is called once at start-up on wind speeds 0 to 30 m/s (0.2 m/s steps, plus
both sides of cut-in and cut-out) and interpolated while the view runs; your performance_tables
once on a grid of lambda 1-24 and pitch -2 to 32 deg.  Both run on the published turbine's data
that ships in your windpower package, so a C (or T) that passed on one turbine runs on either.

Inputs: the parameters below.  PACKAGE: the folder holding your windpower package.  Without it, or
if family C does not pass, the view falls back to step 01's constant speed and says why.
Outputs: a page at http://127.0.0.1:<port>/ (opens in your browser); stop with Ctrl+C.
Data sources: turbine data and tables in your windpower package; published values for comparison:
  NREL 5-MW rated wind 11.4 m/s, peak C_P 0.482 at lambda 7.55 (Jonkman et al. 2009,
  NREL/TP-500-38060, Table 1-1 and Sec. 7.1); IEA 15-MW rated wind 10.59 m/s, peak aerodynamic
  C_P 0.489 at lambda 9.0 (Gaertner et al. 2020, NREL/TP-5000-75698, Table 1-1).  (These published
  numbers are from Claude's training data; not checked against the reports in this session.)
Units: m/s, rpm, deg, MW, kN.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the steady point needs a published turbine's data)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = 8.0                # starting wind speed at hub height (m/s)
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
SPEED = 1.0             # simulated seconds per wall-clock second (1 = real time)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

PUBLISHED = {           # rated wind speed (m/s), peak C_P, lambda at the peak (sources in the header)
    "NREL5MW": (11.4, 0.482, 7.55),
    "IEA15MW": (10.59, 0.489, 9.0),
}

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your homework unlocks
# ---------------------------------------------------------------------------
import numpy as np                            # noqa: E402

from windviz import live                      # noqa: E402
from windviz.live import steps                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = steps.package_for(__file__, PACKAGE)

print("Step 02: the steady operating point at a wind speed you set, from your control schedule (C).")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. Run your functions once: the schedule (C) and, with T, the thrust coefficient
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0, yaw_deg=NACELLE_DEG, step=2,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

if isinstance(src, live.sources.SteadyOperation):
    S = src.S
    U, reg = S["U_m_s"], S["region"]
    tb = S["turbine"]
    print("Your schedule: cut-in %.1f m/s, cut-out %.1f m/s, rated power %.2f MW (electrical, eta = %.3f)."
          % (tb["cut_in_m_s"], tb["cut_out_m_s"], tb["rated_power_W"] / 1e6, tb["generator_efficiency"]))
    pub = PUBLISHED.get(d["name"])
    if np.any(reg == 3):
        Ur = U[np.argmax(reg == 3)]
        print("Region 3 (rated power) begins at %.1f m/s%s." % (Ur, " (published rated wind %.2f m/s; your"
              " grid step is 0.2 m/s)" % pub[0] if pub else ""))
    two = (reg == 2)
    if np.any(two):
        k = np.argmax(np.where(two, S["Cp"], -1.0))
        lam = S["Omega_rad_s"][k] * sc["R_m"] / U[k]
        print("Best C_P on your schedule: %.3f at lambda = %.2f, U = %.1f m/s%s." % (
            S["Cp"][k], lam, U[k], " (published peak %.3f at lambda %.2f)" % pub[1:] if pub else ""))
    if src.ct is not None:
        th = np.array([src.point(u)["thrust_N"] for u in U])
        j = int(np.argmax(th))
        print("Your thrust peaks at %.0f kN at %.1f m/s (C_T = %.2f), then falls as the blades pitch."
              % (th[j] / 1e3, U[j], src.point(U[j])["Ct"]))
    print("Showing: %s.  Move the wind slider, or set a wind ramp to sweep through the regions." % label)
else:
    print("Showing: %s (family C is needed for the operating point)." % label)

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 03 flies the rotor in turbulent wind with your torque law (family E).")
