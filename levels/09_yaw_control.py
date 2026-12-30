"""
09_yaw_control.py -- level 09 of the live turbine view: YAW CONTROL.

The wind direction now wanders (turbulence) and shifts (a front), and YOUR family-U yaw controller
turns the nacelle after it: your industrial_step (a filtered error, a dead band, a fixed yaw rate)
or your pi_step (a PI controller on the yaw rate).  The yaw error costs power as cos^p of the error,
with p from YOUR fit_cos_exponent on the yawed-BEM tables, and your yaw_metrics keeps a running
score: the energy kept against the yaw drive's travel and starts.

Purpose: the tenth layer of the live simulator (windviz.live).  Watch the trade every yaw controller
makes: chase the wind and wear the drive, or wait and lose energy.  Opening scene: the wind where
your schedule reaches rated rotor speed (region 2, where yaw error costs the most power), your
industrial controller, and a SHIFT_DEG wind shift SHIFT_AT_S seconds after the view opens, watched
at SPEED x real time (yaw plays out over minutes).  On the page: the mean wind direction, the
controller (0 manual, 1 industrial, 2 PI), and the earlier sliders.

Method (module U; full statement in windviz.live.yaw):
  wind direction    theta = theta_mean + s (sigma_theta(U) / sigma_theta(8)) d(t): the nacelle
                    direction history of U's public visible case (8 m/s), scaled with
                    sigma_theta(U) = atan(0.8 sigma_1(U) / U) (IEC 61400-1, class B)
  yaw error         e = wrap(theta - phi_nac), deg
  rotor             works in U_eff = U cos^(p/3) e: below rated P falls as cos^p e, above rated your
                    pitch loop makes it up; thrust falls as cos^q e (q: your fit on the thrust table)
  controller        your industrial_step or pi_step every 0.5 s; d phi_nac / dt = its rate
  score             your yaw_metrics every 10 s on the last 10 min
Base turbine: levels 04-06 by default (BASE_LEVEL = 6: your controller and quasi-static loads); set
BASE_LEVEL = 8 for the vibrating turbine and the dampers' twin (much slower: two turbines).

Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; module U with
the modules before it unlocks this level, else the view falls back to an earlier level and says why.
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published turbines; the yaw tables, controller settings and direction history from
the public visible cases of module U (windviz.cases); turbine sheet and tables from your package.
Units: deg, deg/s, m/s, MW.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the published turbines)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: where your schedule (C)
                        # reaches rated rotor speed
TURB = 1.0              # starting turbulence scale (1 = IEC class B normal turbulence; also scales
                        # the direction's wandering)
START_RUNNING = True    # True: run the start-up first (a start takes 1-2 min); False: open parked
BASE_LEVEL = 6           # earlier layers under the yaw: 4 controller only, 5-6 with loads, 8 everything
CONTROLLER = 1          # yaw controller at the start: 0 manual, 1 your industrial_step, 2 your pi_step
NACELLE_DEG = 225.0     # nacelle position at the start = the mean wind direction (deg from north)
SHIFT_DEG = 20.0        # opening scene: the mean wind direction shifts by this much (deg; 0 = no shift)
SHIFT_AT_S = 30.0       # ... this long after the view opens (s of simulated time)
CHECK_S = 600.0         # simulated time of the check run printed before the page opens (s)
SPEED = 20.0            # simulated seconds per wall-clock second (yaw is slow; BASE_LEVEL 6 keeps up to
                        # about 25 x, BASE_LEVEL 4 more than 60 x)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your modules unlock
# ---------------------------------------------------------------------------
import math                                   # noqa: E402

from windviz import live                      # noqa: E402
from windviz.live import levels                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = levels.package_for(__file__, PACKAGE)
from windviz.live import yaw                  # noqa: E402

print("Level 09: yaw control -- your industrial or PI yaw controller turning the nacelle after the wind (module U).")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The turbine (levels 04 to BASE_LEVEL) and its yaw control
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, level=9,
                                        base_level=BASE_LEVEL, log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more
yc = live.layer(src, yaw.YawControl)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (level 04)
if turb is not None:
    U_start = U0 if U0 is not None else (turb.rated_speed_wind() or 10.0)
    turb.defaults(U0=U_start, turb=TURB)
    src.reset()
    if START_RUNNING:
        turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s."
          % (U_start, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
if yc is not None:
    yd = yc.yd
    print("Your fit_cos_exponent on the yawed-BEM tables: power ~ cos^%.2f e, thrust ~ cos^%.2f e "
          "(10 deg of error costs %.1f %% of the power below rated)."
          % (yc.p, yc.q, 100 * (1 - math.cos(math.radians(10.0)) ** yc.p)))
    print("Industrial settings: filter %.0f s, start above %.0f deg, stop below %.0f deg, rate %.2f deg/s; "
          "PI: Kp %.3g 1/s, Ki %.2g 1/s^2." % (yd["industrial"]["tau_f_s"], yd["industrial"]["e_start_deg"],
                                              yd["industrial"]["e_stop_deg"], yd["industrial"]["rate_deg_s"],
                                              yd["pi"]["Kp"], yd["pi"]["Ki"]))
    print("Wind direction wanders with std %.1f deg at %.1f m/s (8 m/s: %.1f deg in U's case), scaled by the turbulence."
          % (math.degrees(yaw.sigma_theta(turb.U_mean)) * TURB, turb.U_mean, math.degrees(yaw.sigma_theta(8.0))))
    src.set("ctl", CONTROLLER)
    next(i for i in src.inputs if i["key"] == "ctl")["value"] = float(CONTROLLER)
    yc.ctl0 = CONTROLLER
    # a check run with each controller through the same shift, to report the trade
    for c in (1, 2):
        yc.ctl0 = c
        yc.reset_yaw()
        yc.schedule = [(SHIFT_AT_S, "wind_dir", NACELLE_DEG + SHIFT_DEG)] if SHIFT_DEG else []
        r = [src.step()["values"] for _ in range(int(CHECK_S / src.dt_s))]
        print("Check, %s controller, %.0f min through a %.0f deg shift: mean cos^p e %.3f, yaw travel %.0f deg, "
              "drive starts %d, yawing %.0f %% of the time, largest error %.0f deg."
              % (yaw.YawControl.MODES[c], CHECK_S / 60, SHIFT_DEG, r[-1]["cos_p_mean"], r[-1]["yaw_travel"],
                 r[-1]["yaw_starts"], r[-1]["yaw_time"], max(abs(x["yaw_err"]) for x in r)))
    yc.ctl0 = CONTROLLER
    yc.reset_yaw()
    yc.schedule = [(SHIFT_AT_S, "wind_dir", NACELLE_DEG + SHIFT_DEG)] if SHIFT_DEG else []
    if SHIFT_DEG:
        print("Opening scene: the wind shifts by %+.0f deg at %.0f s; your %s controller follows."
              % (SHIFT_DEG, SHIFT_AT_S, yaw.YawControl.MODES[CONTROLLER]))
    sc["notes"] = sc["notes"] + ["move the mean wind direction, switch the controller (0 manual, 1 industrial, 2 PI) "
                                 "and compare the 10-min power ratio with the yaw travel and starts"]
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: level 09b, individual pitch control (your module S).")
