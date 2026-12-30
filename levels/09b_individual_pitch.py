"""
09b_individual_pitch.py -- level 09b of the live turbine view: INDIVIDUAL PITCH CONTROL.

The wind is no longer uniform over the rotor: it is faster at the top (shear), crosses the rotor at
an angle when the nacelle is misaligned (yaw error), and carries eddies bigger than the rotor
(turbulence gradients).  Each blade's root flap moment therefore rises and falls once per
revolution (1P).  YOUR family-S controller measures the three moments, turns them into a tilt and a
yaw moment (your coleman), and pitches each blade a little differently (your ipc_step, with gains
from your flap_sensitivity and ipc_gains) to cancel them; your load_1p reports the 1P amplitude and
fatigue (DEL) of blade 1.  Switch IPC off and on to compare.

Purpose: the eleventh layer of the live simulator (windviz.live).  Watch the 1P load and its fatigue
fall when IPC switches on, and the pitch offsets that cost.  Opening scene: strong shear
(ALPHA), the nacelle YAW_ERR_DEG off the wind (manual yaw), the wind above rated (U0), IPC off for
IPC_ON_AT_S seconds and then on, at real time (the 1P cycle is a few seconds, and only at real time
are the drawn blades the simulated ones, so each blade is drawn at its own pitch).  On the page:
the shear exponent, IPC on/off, and the earlier sliders.

Method (module S; full statement in windviz.live.ipc):
  wind at a blade   U_n = U_eff (1 + z/z_hub)^alpha / k_alpha + g_v z/R + g_h y/R  (z = r cos psi,
                    y = -r sin psi; g_v, g_h the turbulence's gradients, sigma from the IEC coherence)
                    V_t = Omega r - U sin(e) cos psi  (crossflow of the yaw error e)
  section load      Fn' = fn(lambda_local, beta + dbeta_k) U_n^2 from YOUR BEM's table (module T)
  root moment       YOUR flap_moment (module J), each blade
  controller        YOUR coleman, flap_sensitivity, ipc_gains, ipc_step every 0.1 s
  1P analysis       YOUR load_1p on the last 120 s every 5 s
Base turbine: levels 04-06 (BASE_LEVEL = 6) plus level 09's yaw when module U passes.

Inputs: the parameters below.  PACKAGE: the folder holding your windpower package; module S with the
modules before it (and T, J for the blade loads) unlocks this level, else the view falls back to an
earlier level and says why.
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published turbines; controller settings from the public visible cases of module S
(windviz.cases); turbulence records from module H's visible cases; your package's functions.
Units: deg, m/s, MN m, MW.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the published turbines)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = 14.0               # starting mean wind speed at hub height (m/s); above rated, where IPC is used
TURB = 1.0              # starting turbulence scale (1 = IEC class B normal turbulence; also scales the gradients)
START_RUNNING = True    # True: run the start-up first (a start takes 1-2 min); False: open parked
BASE_LEVEL = 6           # earlier layers under the IPC: 5-6 with loads (needed), 8 everything (slow)
ALPHA = 0.3             # wind shear exponent at the start (0.2 is the IEC normal profile; 0.3 strong)
YAW_ERR_DEG = 10.0      # nacelle this far off the mean wind at the start (deg; manual yaw); needs module U
IPC_ON_AT_S = 60.0      # opening scene: IPC switches on this long after the view opens (s; None: starts off)
NACELLE_DEG = 225.0     # mean wind direction (deg from north)
CHECK_S = 180.0         # simulated time of the check run printed before the page opens (s)
SPEED = 1.0             # simulated seconds per wall-clock second (real time: the blades drawn at their pitch)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your modules unlock
# ---------------------------------------------------------------------------
import numpy as np                            # noqa: E402

from windviz import live                      # noqa: E402
from windviz.live import levels                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = levels.package_for(__file__, PACKAGE)
from windviz.live import ipc                  # noqa: E402
from windviz.live import yaw                  # noqa: E402

print("Level 09b: individual pitch control -- your Coleman transforms and IPC controller pitching each blade (module S).")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The turbine (levels 04 to BASE_LEVEL, level 09) and its individual pitch control
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0, yaw_deg=NACELLE_DEG, level=9.5,
                                        base_level=BASE_LEVEL, log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more
ip = live.layer(src, ipc.IndividualPitch)
yc = live.layer(src, yaw.YawControl)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (level 04)
if turb is not None:
    turb.defaults(U0=U0, turb=TURB)
    src.reset()
    if START_RUNNING:
        turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s."
          % (U0, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))


def opening():
    """The opening scene: manual yaw YAW_ERR_DEG off the wind, shear ALPHA, IPC off then on."""
    if yc is not None:
        yc.ctl0 = 0                                        # manual: the nacelle holds its position
        yc.reset_yaw()
        src.set("yaw", NACELLE_DEG - YAW_ERR_DEG)
        next(i for i in src.inputs if i["key"] == "ctl")["value"] = 0.0
        next(i for i in src.inputs if i["key"] == "yaw")["value"] = round((NACELLE_DEG - YAW_ERR_DEG) % 360.0, 1)
    ip.alpha0, ip.on0 = ALPHA, 0
    ip.reset_ipc()
    ip.schedule = [(IPC_ON_AT_S, "ipc", 1)] if IPC_ON_AT_S is not None else []
    next(i for i in src.inputs if i["key"] == "alpha")["value"] = ALPHA


if ip is not None:
    idata = ip.idata
    print("Wind over the rotor: shear exponent %.2f, yaw error %s, turbulence gradients %.2f x the point turbulence "
          "(IEC coherence over %.0f m)." % (ALPHA, ("%.0f deg" % YAW_ERR_DEG) if yc is not None else "none (module U off)",
                                             ipc.coherence_factor(2 * sc["R_m"], U0, d["hub_height_m"]), 2 * sc["R_m"]))
    # a check: two runs of CHECK_S in the same wind (the turbulence restarts on reset), IPC off then on
    runs = {}
    for on in (0, 1):
        opening()
        ip.on0 = on
        src.reset()
        if turb is not None and START_RUNNING:
            turb.warm_up()
        ip.reset_ipc()
        ip.schedule = []
        runs[on] = [src.step()["values"] for _ in range(int(CHECK_S / src.dt_s))]
    r0, r1 = runs[0], runs[1]
    late0, late1 = r0[len(r0) // 3:], r1[len(r1) // 3:]
    print("Your gains at %.1f m/s: dM/dbeta %.3g MN m/deg (your flap_sensitivity), K_i %.3g deg/(MN m s) (your ipc_gains)."
          % (U0, ip.dMdb / 1e6 * np.pi / 180.0, r1[-1]["Ki"]))
    print("Check, %.0f s each, IPC off -> on: blade-1 1P amplitude %.2f -> %.2f MN m, DEL %.2f -> %.2f MN m (%+.0f %%), "
          "mean tilt moment %.2f -> %.2f MN m, largest pitch offset %.2f deg."
          % (CHECK_S, r0[-1]["amp_1P"], r1[-1]["amp_1P"], r0[-1]["DEL_1"], r1[-1]["DEL_1"],
             100.0 * (r1[-1]["DEL_1"] / max(r0[-1]["DEL_1"], 1e-9) - 1.0),
             np.mean([x["M_tilt"] for x in late0]), np.mean([x["M_tilt"] for x in late1]),
             max(max(abs(x["db1"]), abs(x["db2"]), abs(x["db3"])) for x in late1)))
    src.reset()                                            # the view opens on the warmed-up turbine again
    if turb is not None and START_RUNNING:
        turb.warm_up()
    opening()
    if IPC_ON_AT_S is not None:
        print("Opening scene: IPC off, then on at %.0f s; watch the three moments draw together." % IPC_ON_AT_S)
    sc["notes"] = sc["notes"] + ["switch IPC on and off, change the shear and the nacelle position (manual yaw), and "
                                 "watch blade 1's moment, the tilt moment, the 1P amplitude and the DEL change",
                                 "choose the IPC inset (beside aerodynamics, bending, tower): the rotor from upwind colored "
                                 "by wind, angle of attack, load or pitch offset, and blade 1 through one turn -- with IPC "
                                 "on, the blade angle follows the inflow angle and the angle of attack holds still",
                                 "the pitch offsets do not change the rotor's torque and thrust here, and the moments "
                                 "are quasi-static (no blade vibration in this layer)"]
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: level 10, fatigue and cost (your modules Q and AA).")
