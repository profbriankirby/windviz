"""
04_start_run_stop.py -- build-up step 04 of the live turbine view: YOUR whole controller (family H,
with your torque law E, pitch controller F and supervisor G inside) starting, running and stopping
the turbine in turbulent wind, in real time.

Purpose: the fourth layer of the live simulator (windviz.live).  Step 03's stand-ins are gone: the
pitch is your pitch controller's, and parking is your supervisor's.  The turbine starts parked and
feathered with the brake on; your supervisor releases the brake, pitches the blades in, connects
the generator and runs it; in a storm it stops the turbine and restarts it when the wind falls.
Watch the supervisor mode, the brake, the pitch demand and the actual (rate-limited) pitch.

Method (the course's plant, the one that grades the capstone, control H; Jonkman et al. 2009,
Sec. 7; Burton et al. 2011, Wind Energy Handbook, Ch. 8):
  controller     commands = your controller_step(state, meas, params) every 0.05 s, with
                 params = your controller_params(sheet, table); meas: time, step, rotor speed, actual
                 pitch and the NACELLE wind (the hub point), all exact
  generator      Q_gen = clip(command, -Q_max, 0);  P_elec = -Q_gen Omega eta
  brake          capacity ramps to Q_brake over brake_deploy_s once applied (Coulomb friction)
  aerodynamics   Q_aero = 1/2 rho pi R^3 U^2 C_Q(lambda, beta), with the ROTOR-AVERAGED wind U
  rotor          J dOmega/dt = Q_aero + Q_gen + Q_brake        (RK4)
  pitch actuator beta moves toward the demand by at most rate_max dt, within its limits
  wind           U_mean + s sigma_1(U_mean) f(t) for the rotor-averaged and the nacelle winds
                 (rotor-averaged turbulence of the capstone cases, IEC class B: sigma_1 = 0.14 (0.75
                 U_mean + 5.6 m/s), IEC 61400-1 ed. 3, 6.3.1.3); the mean follows the slider at most
                 at 0.2 m/s per s (a change of the mean wind takes time; gusts are the turbulence)
Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; families E, F, G
and H must pass (else the view falls back to step 03 or earlier and says why).  C, T and E add
curves to the charts.
Outputs: a short check run printed below (a start from rest and a storm), then the page at
http://127.0.0.1:<port>/; Ctrl+C stops it.  A start from rest takes about as long as on a real
turbine: your supervisor ramps the pitch in over start_ramp_s (sheet: 40 s NREL 5-MW, 80 s IEA
15-MW) whatever the wind does, then the rotor spins up (generator on after about 30 s and 90 s);
the page notes it.  START_RUNNING = True skips the wait.
Data sources: turbine sheet, table and turbulent winds from your windpower package and the public
visible cases (windviz.cases).
Units: m/s, rpm, deg, MW, s.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the controller needs a published turbine's data)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: the wind at which your
                        # schedule (C) reaches rated rotor speed -- the most illustrative: the
                        # turbine switches between torque control and pitch control
TURB = 2.0              # starting turbulence scale (1 = IEC class B normal turbulence; 2, the slider's
                        # top, shows the controller working hardest)
RUN_U = 12.0            # mean wind of the check run: a start from rest, then running (m/s)
STORM_U = 28.0          # mean wind of the check run's storm, above cut-out (m/s)
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
START_RUNNING = False   # False: open parked and watch your controller start the turbine (as a
                        # real start: 1-2 min); True: run the start-up first, at full speed, and
                        # open on a running turbine (Reset in the page returns to parked)
SPEED = 10.0            # simulated seconds per wall-clock second (1 = real time; 10 shows a start
                        # and several minutes of operation in under a minute)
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

print("Step 04: your whole controller (H: torque E, pitch F, supervisor G) starting, running and stopping the turbine.")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. Your controller in the course plant
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, step=4,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

if isinstance(src, live.sources.SupervisedTurbine):
    MODES = live.sources.MODES
    print("Plant: J = %.3g kg m^2, brake %.1f MN m (deploys in %.1f s), pitch rate limit %.1f deg/s, "
          "feather %.1f deg." % (src.J, src.Qbrake / 1e6, src.t_deploy, src.rate, src.feather))

    def run(T_s, U_of_t):
        """Run the source for T_s simulated seconds with the mean wind U_of_t(t); a record per step."""
        rows = []
        for k in range(int(T_s / src.dt_s)):
            src.set("U_mean", U_of_t(k * src.dt_s))
            v = src.step()["values"]
            rows.append((src.t, v["mode"], v["rpm"], v["power_MW"], v["pitch"], v["brake_on"]))
        return np.array(rows)

    def changes(r):
        """'parked -> starting at 0 s, ...': the supervisor's mode changes in a record."""
        k = np.flatnonzero(np.diff(r[:, 1]) != 0)
        name = lambda m: MODES[int(m)] if 0 <= m < len(MODES) else "mode %g" % m       # noqa: E731
        return ", ".join("%s at %.0f s" % (name(r[i + 1, 1]), r[i + 1, 0]) for i in k[:8]) or "none"

    # a start from rest at RUN_U: how long until running, and the power once settled
    src.reset()
    r = run(300.0, lambda t: RUN_U)
    late = r[r[:, 0] > 120.0]
    t_gen = r[np.argmax(r[:, 3] > 0.0), 0] if np.any(r[:, 3] > 0.0) else None     # generator on (s)
    print("Start from rest at %.0f m/s: %s; after 2 min %.2f MW, %.2f +/- %.2f rpm, pitch %.1f deg."
          % (RUN_U, changes(r), late[:, 3].mean(), late[:, 2].mean(), late[:, 2].std(), late[:, 4].mean()))
    # a storm: RUN_U, then STORM_U (the mean rises at 0.2 m/s per s), then back to RUN_U
    src.reset()
    r = run(1200.0, lambda t: STORM_U if 200.0 <= t < 700.0 else RUN_U)
    print("Storm (%.0f m/s from 200 s to 700 s): %s; peak rotor speed %.2f rpm (%.2f x rated)."
          % (STORM_U, changes(r), r[:, 2].max(), r[:, 2].max() / (src.Om_ref * 30 / np.pi)))
    # the view's starting point: the wind at which your schedule reaches rated rotor speed, and
    # strong turbulence (the page's Reset returns here)
    U_start = U0 if U0 is not None else (src.rated_speed_wind() or 10.0)
    src.defaults(U0=U_start, turb=TURB)
    print("View starts at %.1f m/s (%s), turbulence %.1f x IEC class B, %g x real time."
          % (U_start, "your schedule reaches rated rotor speed there" if U0 is None and src.S is not None
             else "set in the parameters", TURB, SPEED))
    # an informative note in the page: a real start takes time (the supervisor's start ramp)
    ramp = src.supervisor.get("start_ramp_s")           # the sheet's start ramp (s)
    start_note = ("Starting from rest takes time, as on a real turbine: your supervisor pitches the blades in "
                  "%sand the rotor spins up%s; until the generator connects, a change of wind shows only in the "
                  "rotor speed.  Speed 10 x shortens the wait." % (
                      "over its start ramp (%.0f s) " % ramp if ramp else "",
                      " -- the generator connected after %.0f s in the check run at %.0f m/s" % (t_gen, RUN_U) if t_gen else ""))
    sc["notes"] = sc["notes"] + [start_note]
    print("Note: start-up takes %s here (generator on); the page says so." % ("%.0f s" % t_gen if t_gen else "longer than 5 min"))
    if START_RUNNING:
        # your supervisor's start ramp alone lasts supervisor.start_ramp_s (sheet), during which a
        # change of wind has no visible effect: run the start-up before the page opens
        t_on = src.warm_up()
        print("Warm start: your controller started the turbine at %.0f m/s (generator on at %s s); the view "
              "opens running, Reset returns to parked." % (U_start, "%.0f" % t_on if t_on else "never"))
    print("Showing: %s.  Try a storm with the mean-wind slider." % label)
else:
    print("Showing: %s (families E, F, G and H are needed for the whole controller)." % label)

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 05, the signal menu for everything so far.")
