"""
05_blade_loads.py -- build-up step 05 of the live turbine view: the BLADE LOADS of the running
turbine, from YOUR functions -- the loads along the span from your BEM (family T), your bending
moment, tip deflection and tip-tower clearance (family J), your fatigue DEL (family I) and your
blade frequencies (family N).  The blades are drawn bent.

Purpose: the fifth layer of the live simulator (windviz.live).  Step 04's turbine (your whole
controller in the course plant) runs as before; on top of it, every 0.25 s of simulated time, the
loads along the blade are recomputed and the blades are drawn deflected.  The loads are
QUASI-STATIC: the blade bends at once to the present load, without vibrating (its vibration comes
with the dynamics of families M-Q, a later step).

Method (Burton et al. 2011, Wind Energy Handbook, Ch. 3 and 7; course families T, J, I, N):
  loads along the span  Fn'(r) = U^2 fn(lambda, beta; r): your bem_sections, run once at start-up on a
                        grid of tip-speed ratio lambda and pitch beta, scaled by U^2 (Reynolds-number
                        effects neglected)
  bending moment        M(r) = your flap_moment(r, Fn', r_hub):  M(r) = integral_r^R Fn'(x) (x - r) dx
  cap strain            eps(s) = M(s) (h(s)/2) / EI(s): the outer face of the spar cap (h: cap depth,
                        EI: the published blade's flapwise stiffness), against the design allowable
                        Xc / (gamma_m E)
  deflection            delta(s) = your tip_deflection on the blade cut at s (the deflection at a
                        station depends only on the curvature M/EI inboard of it)
  tip-tower clearance   your tip_clearance (undeflected) minus the tip deflection
  running DEL           your fatigue_del of the root moment over the last 10 min (S-N slope m = 10,
                        1-Hz equivalent)
  blade frequencies     your blade_modes (not rotating), compared with the blade-passing 3P
Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; families T, I, J
and N must pass, and E-H for the turbine (else the view falls back to an earlier step and says why).
Outputs: a short check run printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published blade's stiffness, cap depth and geometry from the public visible cases
of families J and N (windviz.cases); turbine sheet and tables from your windpower package.
Units: m, MN m, microstrain, Hz, m/s.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the blade data are the published turbines')
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: where your schedule (C)
                        # reaches rated rotor speed (the blade loads peak near there)
TURB = 2.0              # starting turbulence scale (1 = IEC class B normal turbulence)
CHECK_WINDS = (8.0, 11.0, 18.0)   # steady winds of the check run (m/s; turbulence off)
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

print("Step 05: your blade loads (T, J, I, N) on the running turbine, the blades drawn bent.")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The turbine (step 04) with your blade loads
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, step=5,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

if isinstance(src, live.sources.BladeLoads):
    f = src.fns
    rpm_r = src.channels["rpm"]["ref"]["value"]                 # rated rotor speed (rpm)
    f3P = 3 * rpm_r / 60.0                                      # blade passing at rated speed (Hz)
    print("Your blade frequencies (not rotating): flap %.3f Hz, edge %.3f Hz; 3P at rated speed %.3f Hz "
          "(flap / 3P = %.2f); blade mass %.0f kg." % (f["f_flap_Hz"][0], f["f_edge_Hz"][0], f3P,
                                                     f["f_flap_Hz"][0] / f3P, f["blade_mass_kg"]))
    sc["notes"] = sc["notes"] + ["your blade's natural frequencies (family N, not rotating): flap %.3f Hz, "
                                 "edge %.3f Hz; 3P at rated speed %.3f Hz" % (f["f_flap_Hz"][0], f["f_edge_Hz"][0], f3P)]
    print("Undeflected tip-tower clearance (your tip_clearance): %.1f m; design strain allowable %.0f microstrain."
          % (f["clearance0_m"], 1e6 * src.eps_allow))
    # steady check: the loads at a few winds, turbulence off, after your controller has settled
    src.reset()
    src.inner.defaults(U0=CHECK_WINDS[0], turb=0.0)
    src.inner.warm_up()
    for Um in CHECK_WINDS:
        src.set("U_mean", Um)
        for _ in range(int(150.0 / src.dt_s)):                  # the mean glides, then settles
            st = src.step()
        v = st["values"]
        print("  %4.1f m/s: power %5.2f MW, root moment %6.2f MN m, cap strain %5.0f microstrain (%2.0f %% of "
              "allowable), tip deflection %5.2f m, clearance %5.2f m."
              % (Um, v["power_MW"], v["M_root"], v["eps_cap"], 100 * v["eps_cap"] / (1e6 * src.eps_allow),
                 v["tip_defl"], v["clearance"]))
    # the view's starting point, as step 04: the wind where your schedule reaches rated speed
    U_start = U0 if U0 is not None else (src.inner.rated_speed_wind() or 10.0)
    src.inner.defaults(U0=U_start, turb=TURB)
    src.reset_loads()
    if START_RUNNING:
        src.inner.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s."
          % (U_start, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
    print("Showing: %s." % label)
else:
    print("Showing: %s (families T, I, J, N and E-H are needed for the blade loads)." % label)

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 06, shaft, tower-top and tower loads (K, L, M).")
