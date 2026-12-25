"""
07b_turbine_vibrating.py -- build-up step 07b of the live turbine view: the turbine VIBRATING in time.
The tower's first fore-aft and side-side modes and each blade's first flap mode are integrated by
YOUR newmark_modal (family Q), damped by YOUR aero_damping, and forced by a rotor mass imbalance (ice
or snow), a pitch error on one blade and the load each blade loses as it passes the tower.

Purpose: the eighth layer of the live simulator (windviz.live).  Steps 05-06 bent the blades and the
tower at once to the present load (quasi-static); step 07 showed where the resonances are.  Now the
structure has mass and stiffness and lags, overshoots and rings: compare the flexible tower with a
rigid one, watch the side-side mode (hardly damped) sway under an imbalance, and see the running
dynamic amplification of the tower-base fatigue load.

Method (Clough & Penzien, Dynamics of Structures, ch. 2 and 8; Burton et al. 2011, Wind Energy
Handbook, ch. 5; course family Q; full statement in windviz.live.dynamics):
  modal equations     m x'' + c x' + k x = F(t) for the tower's fore-aft and side-side modes (x: top
                      deflection) and each blade's flap mode (x: tip deflection); k = m (2 pi f)^2
  time integration    your newmark_modal (average acceleration), one call per plant step
  frequencies         your support_modes (O, on the foundation) and blade_campbell (P, stiffened
                      with speed), as in the Campbell diagram of step 07
  damping             tower fore-aft: 1 % structural + your aero_damping; side-side: 1 % only;
                      blade flap: 0.5 % structural + c_aero from your BEM's section loads (T)
  forces              thrust T and torque Q of the running turbine; a mass imbalance dS Omega^2
                      (side-side, 1P); a pitch error on blade 1 (your pitch_imbalance: 1P tilt, so
                      fore-aft, and blade 1's own flap); a dip in each blade's load as it passes
                      the tower (1P on the blades, 3P and 6P on the tower)
  outputs             flexible vs quasi-static (rigid) deflections and tower-base moment, top
                      accelerations, blade-1 tip and root moment, your imbalance_response's
                      predicted 1P sway, your dynamic_amplification of the base DEL every 10 s
Inputs: the parameters below; on the page, three new sliders (imbalance %, pitch error deg, passing
load %), all 0 at the start.  PACKAGE: the folder holding your windpower package; families M-Q (with
the earlier families that run the turbine and its loads) unlock this step, else the view falls back
to an earlier step and says why.
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published tower, foundation and blade data and the modal masses from the public
visible cases of families O, P and Q (windviz.cases); turbine sheet and tables from your package.
Units: m, m/s^2, MN m, %, Hz.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "NREL5MW"     # "IEA15MW" or "NREL5MW" (the tower, foundation and blade data are the published turbines')
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: where your schedule (C)
                        # reaches rated rotor speed (the thrust peaks near there)
TURB = 1.0              # starting turbulence scale (1 = IEC class B normal turbulence)
START_RUNNING = True    # True: run the start-up first (a start takes 1-2 min); False: open parked
IMBALANCE_PCT = 0.0     # starting rotor mass imbalance (% of a blade's first mass moment)
PITCH_ERROR_DEG = 0.0   # starting pitch error of blade 1 (deg)
PASSING_PCT = 0.0       # starting load lost by each blade passing the tower (% of its thrust)
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
SPEED = 1.0             # simulated seconds per wall-clock second (1 = real time: the sway is visible)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your homework unlocks
# ---------------------------------------------------------------------------
from windviz import live                      # noqa: E402
from windviz.live import steps                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = steps.package_for(__file__, PACKAGE)
from windviz.live import dynamics             # noqa: E402

print("Step 07b: the turbine vibrating -- tower and blade modes in time by your Newmark (family Q).")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The turbine (steps 04-07) and its vibration
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, step=7.5,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

dyn = live.layer(src, dynamics.TurbineDynamics)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (step 04)
if dyn is not None:
    D = dyn.dyn
    print("Tower modes (your O, Q's modal masses): fore-aft %.3f Hz, %.0f t; side-side %.3f Hz, %.0f t; 1 %% structural damping."
          % (D["f_fa_Hz"], D["m_fa_kg"] / 1e3, D["f_ss_Hz"], D["m_ss_kg"] / 1e3))
    print("Blade flap mode (your P, P's m_q = %.0f kg at the tip): %.3f Hz at rest, %.3f Hz at the top of the speed range."
          % (D["m_q_kg"], D["f_flap_Hz"][0], max(D["f_flap_Hz"][i] for i, n in enumerate(D["rpm"]) if n <= src.campbell["range_rpm"][1])))
    print("A blade's first mass moment %.0f t m; the residual imbalance %.1f %%; ice on all blades but one (GL 2010) %.1f %%."
          % (D["S_blade_kgm"] / 1e3, D["residual_pct"], 100 * D["S_ice_kgm"] / D["S_blade_kgm"]))
if turb is not None:
    U_start = U0 if U0 is not None else (turb.rated_speed_wind() or 10.0)
    turb.defaults(U0=U_start, turb=TURB)
    src.reset()
    if START_RUNNING:
        turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s."
          % (U_start, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
if dyn is not None:
    for key, val in (("imb", IMBALANCE_PCT), ("dpitch", PITCH_ERROR_DEG), ("pulse", PASSING_PCT)):
        src.set(key, val)
        next(i for i in src.inputs if i["key"] == key)["value"] = val
    # a minute of the running turbine, to report the damping and the dynamic amplification
    rows = [src.step()["values"] for _ in range(int(60.0 / src.dt_s))]
    last = rows[-1]
    sd = lambda k: (sum((r[k] - sum(q[k] for q in rows) / len(rows)) ** 2 for r in rows) / len(rows)) ** 0.5   # noqa: E731
    print("After 1 min: fore-aft damping %.1f %% (your aero_damping), blade flap %.0f %%; top sway std %.3f m flexible vs %.3f m rigid."
          % (last["zeta_fa"], last["zeta_flap"], sd("x_fa"), sd("tower_defl")))
    print("Tower-base moment std %.2f MN m flexible vs %.2f MN m rigid; side-side top acceleration %.3f m/s^2 rms."
          % (sd("M_base_dyn"), sd("M_base"), (sum(r["a_ss"] ** 2 for r in rows) / len(rows)) ** 0.5))
    src.reset_dyn()
    sc["notes"] = sc["notes"] + ["the turbine vibrates by your newmark_modal (Q): try the imbalance, pitch-error and "
                                 "passing-load sliders, at real time to see the sway"]
print("Showing: %s." % label)

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 08, active tower damping (your family R).")
