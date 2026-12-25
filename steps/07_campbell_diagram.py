"""
07_campbell_diagram.py -- build-up step 07 of the live turbine view: the CAMPBELL DIAGRAM of the
running turbine, from YOUR functions -- the tower's frequencies on its foundation and the soft-stiff
window (family O), the rotating blade's flap and edge frequencies against rotor speed, the whirl of
the rotor on its mount and the resonance crossings (family P).

Purpose: the seventh layer of the live simulator (windviz.live).  The turbine of steps 04-06 runs as
before; the inset's new "Campbell" view plots every natural frequency against the rotor speed with
the rotor orders 1P, 3P, 6P, 9P, and a line that follows the current rotor speed, so you watch the
turbine run past (or through) its resonances.  Nothing vibrates yet: the loads stay quasi-static.
The turbine vibrating in time (your Newmark, family Q) is step 07b.

Method (Burton et al. 2011, Wind Energy Handbook, Ch. 5 and 7; Hansen 2015, Aerodynamics of Wind
Turbines, Ch. 12; course families O and P):
  rotor orders          f = h n / 60 (Hz) for h = 1, 3, 6, 9 and rotor speed n (rpm): 1P from a mass
                        or pitch imbalance, 3P (6P, 9P) from each blade passing the tower or sweeping
                        through sheared wind
  tower lines           your support_modes on the published tower WITH its foundation springs: the
                        first fore-aft and side-side frequencies (constant in n)
  soft-stiff window     your soft_stiff_window: f1 between the 1P band (n_min..n_max)/60 and the 3P
                        band, each with a relative margin
  blade lines           your blade_campbell from 0 to 1.15 n_max: centrifugal stiffening,
                        f^2 = f0^2 + S Omega^2 (Southwell), the edge mode softened by spin
  whirl                 your coleman at each speed: in multi-blade (Coleman) coordinates the rotor
                        on its tilting and yawing mount has constant matrices; seen from the nacelle
                        the flap mode splits into backward and forward whirl near f_flap -/+ n/60
  crossings             your nP_crossings of every line with 1P, 3P, 6P, 9P inside the operating
                        range n_min..n_max
Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; families O (with
M) and P (with N) each add their lines, and E-H run the turbine (else the view falls back to an
earlier step and says why).
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published tower, foundation, blade and rotor data from the public visible cases of
families O and P (windviz.cases); turbine sheet and tables from your windpower package.
Units: Hz, rpm, m/s.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the tower, foundation and blade data are the published turbines')
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: where your schedule (C)
                        # reaches rated rotor speed (the thrust peaks near there)
TURB = 2.0              # starting turbulence scale (1 = IEC class B normal turbulence)
START_RUNNING = False   # False: open parked and watch the start; True: run the start-up first
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
SPEED = 10.0            # simulated seconds per wall-clock second (1 = real time)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your homework unlocks
# ---------------------------------------------------------------------------
from windviz import live                      # noqa: E402
from windviz.live import steps                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = steps.package_for(__file__, PACKAGE)

print("Step 07: the Campbell diagram from your O and P functions, marked with the running turbine's rotor speed.")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The turbine (steps 04-06) and the Campbell diagram
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, step=7,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

cb = getattr(src, "campbell", None)
if cb is not None:
    n_lo, n_hi = cb["range_rpm"]
    print("Operating range %.1f-%.1f rpm: 1P %.3f-%.3f Hz, 3P %.3f-%.3f Hz." % (n_lo, n_hi, n_lo / 60, n_hi / 60, n_lo / 20, n_hi / 20))
    for cu in cb["curves"]:
        f = cu["f"]
        print("  %-16s %.3f Hz at rest, %.3f Hz at the top of the range" % (cu["label"], f[0],
              f[min(range(len(f)), key=lambda i: abs(cb["rpm"][i] - n_hi))]))
    w = cb["window"]
    if w is not None:
        print("Your tower (%s) is %s: clearance %.0f %% to the nearer band, %.0f %% required -- %s."
              % (cb.get("tower_base", ""), w["regime"], 100 * w["clearance"], 100 * w["margin"],
                 "met" if w["ok"] else "NOT met"))
    if cb["whirl"] is not None:
        i = min(range(len(cb["rpm"])), key=lambda i: abs(cb["rpm"][i] - n_hi))
        print("Whirl at %.1f rpm (your coleman): %s Hz; the flap mode splits by about +/- n/60 = %.3f Hz."
              % (cb["rpm"][i], ", ".join("%.3f" % f for f in cb["whirl"][i][:3]), cb["rpm"][i] / 60))
    if cb["crossings"]:
        print("Crossings inside the range (your nP_crossings): " + "; ".join(
            "%s x %dP at %.1f rpm" % (cb["curves"][x["curve"]]["label"], x["harmonic"], x["rpm"]) for x in cb["crossings"]) + ".")
    else:
        print("No crossings marked inside the range.")
    sc["notes"] = sc["notes"] + ["Campbell diagram from your O and P functions: see the inset's Campbell view"]
else:
    print("No Campbell diagram (families O and P add its lines).")

turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (step 04)
if turb is not None:
    U_start = U0 if U0 is not None else (turb.rated_speed_wind() or 10.0)
    turb.defaults(U0=U_start, turb=TURB)
    src.reset()
    if START_RUNNING:
        turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s; choose \"Campbell\" under the inset."
          % (U_start, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
print("Showing: %s." % label)

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 07b, the turbine vibrating in time (your Newmark, family Q).")
