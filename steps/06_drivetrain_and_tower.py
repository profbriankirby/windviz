"""
06_drivetrain_and_tower.py -- build-up step 06 of the live turbine view: the DRIVETRAIN AND TOWER
loads of the running turbine, from YOUR functions -- the main-bearing moment, main-shaft stresses
and gearbox torques (family K), the tower-top moments and the tower's buckling resistance and
frequency (family L), and the tower's stiffness and modes from your finite elements (family M).

Purpose: the sixth layer of the live simulator (windviz.live).  The turbine of steps 04-05 runs as
before (with your blade loads too if families T, I, J, N pass); on top of it, every 0.25 s of
simulated time, the loads are passed down the drivetrain and the tower.  QUASI-STATIC: the tower
bends at once to the present load, without swaying (its vibration comes with the dynamics of
families M-Q, step 07).  The inset's "tower" view draws the tower bent (deflection x20) with its
bending moment and buckling utilization along the height.

Method (Burton et al. 2011, Wind Energy Handbook, Ch. 7; EN 1993-1-6 for shell buckling; course
families K, L, M):
  mean tilt / yaw moments  the published turbine's per-bin values (from simulations in sheared
                        wind; the live rotor-averaged wind has no shear), scaled with the thrust
  front-bearing moment  your hub_moment:  M = sqrt((W L1 + M_tilt)^2 + M_yaw^2)
  main shaft            your shaft_stresses with M, the aerodynamic torque Q and the thrust T:
                        von Mises sqrt((sigma_b + sigma_a)^2 + 3 tau^2) against S_y / gamma_m
  gearbox               your gear_stages: ratio G over n equal stages, stage k output torque Q/g^k
  tower top             your tower_top_moments:  M_fa = T h_s - M_tilt + weights,  M_ss = Q
  tower                 M(z) = M_fa + T (z_top - z);  sigma = N/(pi D t) + |M| / (pi D^2 t / 4);
                        buckling utilization sigma / (chi f_y / gamma_M1) with your shell_buckling
  deflection            your eb_element + assemble: the clamped tower's K u = F for the top's
                        force T and moment M_fa
  frequencies           your tower_frequency (Rayleigh) and tower_modes (finite elements),
                        against the soft-stiff window between 1P and 3P
Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; families K, L
and M must pass, and E-H for the turbine (else the view falls back to an earlier step and says why).
Outputs: a short check run printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published drivetrain and tower (dimensions, masses, materials, per-bin loads)
from the public visible cases of families K, L and M (windviz.cases); turbine sheet and tables
from your windpower package.
Units: m, MN m, kN m, MPa, Hz, m/s.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the drivetrain and tower data are the published turbines')
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: where your schedule (C)
                        # reaches rated rotor speed (the thrust peaks near there)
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

print("Step 06: your drivetrain and tower loads (K, L, M) on the running turbine, the tower drawn bent.")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The turbine (steps 04-05) with your drivetrain and tower loads
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, step=6,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

sup = live.layer(src, live.sources.SupportLoads)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (step 04)
if sup is not None and turb is not None:
    f = sup.fns
    rpm_lo, rpm_hi = sup.struct["freq"]["n_min_rpm"], sup.struct["freq"]["n_max_rpm"]
    print("Your tower: f1 %.3f Hz from your elements (M), %.3f Hz by your Rayleigh quotient (L); soft-stiff "
          "window %.3f-%.3f Hz (1P at %.1f rpm + margin, 3P at %.1f rpm - margin)."
          % (f["f_tower_Hz"][0], f["f1_rayleigh_Hz"], f["window_Hz"][0], f["window_Hz"][1], rpm_hi, rpm_lo))
    sc["notes"] = sc["notes"] + ["your tower's first frequency: %.3f Hz (finite elements, M), %.3f Hz (Rayleigh, L); "
                                 "window %.3f-%.3f Hz" % (f["f_tower_Hz"][0], f["f1_rayleigh_Hz"], *f["window_Hz"])]
    print("Your gearbox: ratio %.1f in %d stages (each %.2f); main-shaft allowable %.0f MPa; tower buckling "
          "resistance %.0f-%.0f MPa." % (f["G"], f["stages"], sup.g_st, sup.allow_shaft / 1e6,
                                          min(f["sig_Rd_Pa"]) / 1e6, max(f["sig_Rd_Pa"]) / 1e6))
    # steady check: the loads at a few winds, turbulence off, after your controller has settled
    src.reset()
    turb.defaults(U0=CHECK_WINDS[0], turb=0.0)
    turb.warm_up()
    for Um in CHECK_WINDS:
        src.set("U_mean", Um)
        for _ in range(int(150.0 / src.dt_s)):                  # the mean glides, then settles
            st = src.step()
        v = st["values"]
        print("  %4.1f m/s: thrust %5.0f kN, shaft %5.1f MPa, tower-top %6.1f / base %6.1f MN m, "
              "buckling utilization %.2f, top deflection %.2f m."
              % (Um, v["thrust_kN"], v["shaft_vm"], v["M_fa_top"], v["M_base"], v["util"], v["tower_defl"]))
    U_start = U0 if U0 is not None else (turb.rated_speed_wind() or 10.0)
    turb.defaults(U0=U_start, turb=TURB)
    src.reset_loads()
    if START_RUNNING:
        turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s."
          % (U_start, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
    print("Showing: %s." % label)
else:
    print("Showing: %s (families K, L, M and E-H are needed for the drivetrain and tower loads)." % label)
    if sup is not None:
        print("Your drivetrain and tower loads ride on your torque law alone (family H is not passing).")

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 07, the dynamics -- the tower and blades vibrating (M-Q).")
