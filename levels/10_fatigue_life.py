"""
10_fatigue_life.py -- level 10 of the live turbine view: the RUNNING FATIGUE LIFE.
YOUR module-I functions count the load cycles of the vibrating turbine (rainflow, damage-equivalent
loads) and YOUR module-Q lifetime_recheck turns them into the damage of the welded tower base:
how fast the weld is using its design life right now, how much design life the time watched has
used, and what the wind bins visited so far say about the whole life.

Purpose: the twelfth layer of the live simulator (windviz.live).  Levels 05-09b showed the loads;
now see what they cost the steel.  The damage rate D is the life used per time run: D = 1 uses the
20- or 25-year design life exactly as fast as designed, D = 3 three times as fast.  With level 08
underneath, the undamped twin's tower runs in the same wind, so the dampers' worth is read in
design-life hours: watch "life used" grow for both.  Move the wind through the bins (slider) to fill
the projection; set the site's mean wind V_ave to see how the climate moves the projected life.

Opening scene: the IEA 15-MW (or NREL 5-MW) above rated wind in IEC class B turbulence, an ice
imbalance on the rotor (GL 2010: all blades iced but one), both tower dampers on (+5 % added damping)
beside the undamped twin.

Pace: a damage-equivalent load needs 10 minutes of simulated history (the IEC convention), and the
vibrating turbine with its twin runs at a few times real time, so each 10-minute window takes a few
minutes on the clock; the running damage rate is updated every 30 s of simulated time from the last
10 minutes (or less, at the start).

Method (IEC 61400-1 ed. 3, 7.6.3; EN 1993-1-9; Miner 1945; ASTM E1049 rainflow; course modules I
and Q; full statement in windviz.live.fatigue):
  DEL            your fatigue_del of each moment history, n_eq_10min cycles per 10 minutes
  damage rate    your lifetime_recheck with that DEL as if it held for the whole design life:
                     S = gamma_F DEL / W,  N = 2e6 (dsigma_C / (gamma_M S))^m,
                     D = (windows in the life) n_eq_10min / N
  life used      sum of D dt
  wind bins      10-minute windows filed by mean wind into module I's 2-m/s bins; your
                 rayleigh_bins gives each bin's share of the year; your lifetime_recheck sums the
                 design-life damage over the bins visited (a lower bound until all are visited)
Inputs: the parameters below; on the page, the slider "site mean wind V_ave" besides those of levels
07b-08.  PACKAGE: the folder holding your windpower package; modules I and Q with the modules before
them (and R for the twin) unlock this level, else the view falls back to an earlier level and says why.
Outputs: a short summary printed below (a check run of CHECK_S simulated seconds), then the page at
http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published turbines' tower, foundation and blade data; the weld's section modulus,
detail category, S-N slope, partial factors and design life from module Q's public visible case,
the wind bins and site mean wind from module I's (windviz.cases); turbine sheet and tables from
your package.
Units: m/s, MN m, h, years.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the published turbines' tower, foundation and blade data)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = 14.0               # starting mean wind speed at hub height (m/s); above rated, where the pitch
                        # loop and the fore-aft damper act; None: where your schedule reaches rated speed
TURB = 1.0              # starting turbulence scale (1 = IEC class B normal turbulence)
START_RUNNING = True    # True: run the start-up first (a start takes 1-2 min); False: open parked
ICE = True              # True: start with the GL 2010 ice imbalance (all blades iced but one)
ZETA_ADD_FA_PCT = 5.0   # fore-aft damper's target added damping (%); 0 switches it off
ZETA_ADD_SS_PCT = 5.0   # side-side damper's target added damping (%); 0 switches it off
V_AVE = None            # site mean wind at hub height (m/s) for the bins' shares of the year;
                        # None: module I's wind class (10 m/s, IEC class I)
BASE_LEVEL = 8          # the highest earlier level under the fatigue layer: 8 = with the dampers and
                        # the undamped twin (slower); 7.5 = the vibrating turbine alone (faster)
CHECK_S = 600.0         # simulated seconds of the check run printed before the view opens (0: none)
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
SPEED = 5.0             # simulated seconds per wall-clock second (the page runs as fast as it can
                        # up to this; with the twin, about 2-5 x)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your modules unlock
# ---------------------------------------------------------------------------
import time                                   # noqa: E402

from windviz import live                      # noqa: E402
from windviz.live import levels               # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = levels.package_for(__file__, PACKAGE)
from windviz.live import damping, dynamics, fatigue   # noqa: E402

print("Level 10: the running fatigue life -- your rainflow DELs (module I) and the weld's Miner damage (module Q).")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Modules passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The vibrating turbine (levels 04-08) and its fatigue life
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, level=10,
                                        base_level=BASE_LEVEL, log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

fl = live.layer(src, fatigue.FatigueLife)
td = live.layer(src, damping.TowerDamping)
dyn = live.layer(src, dynamics.TurbineDynamics)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (level 04)
if fl is not None:
    f = fl.fd
    print("Weld (module Q's case): W = %.3f m^3, detail category %.0f MPa, m = %g, gamma_F %.2f, gamma_M %.2f, "
          "design life %g years, %g cycles per 10 min."
          % (f["W_m3"], f["dsigma_C_Pa"] / 1e6, f["m_weld"], f["gamma_F"], f["gamma_M"], f["life_years"], f["n_eq_10min"]))
    if V_AVE is not None:
        src.set("V_ave", V_AVE)
        next(i for i in src.inputs if i["key"] == "V_ave")["value"] = V_AVE
    print("Your rayleigh_bins at V_ave = %.1f m/s: %d bins of %g m/s from %g to %g m/s, %.1f %% of the year in them."
          % (fl.V_ave, len(fl.p_bins), fl.edges[1] - fl.edges[0], fl.edges[0], fl.edges[-1], 100 * sum(fl.p_bins)))
if td is not None:
    for key, val in (("zfa", ZETA_ADD_FA_PCT), ("zss", ZETA_ADD_SS_PCT)):
        src.set(key, val)
        next(i for i in src.inputs if i["key"] == key)["value"] = val
if turb is not None:
    U_start = U0 if U0 is not None else (turb.rated_speed_wind() or 10.0)
    if td is not None:                                        # both turbines (as level 08)
        src.defaults(U0=U_start, turb=TURB)
        if START_RUNNING:
            src.warm_up()
    else:
        turb.defaults(U0=U_start, turb=TURB)
        src.reset()
        if START_RUNNING:
            turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B%s."
          % (U_start, TURB, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
if dyn is not None:
    imb = 100 * dyn.dyn["S_ice_kgm"] / dyn.dyn["S_blade_kgm"] if ICE else 0.0
    src.set("imb", imb)
    next(i for i in src.inputs if i["key"] == "imb")["value"] = round(imb, 1)
    print("Imbalance: %.1f %% of a blade's first mass moment%s; dampers %s." % (
        imb, " (GL 2010 ice)" if imb > 0 else "",
        "+%.0f %% fore-aft, +%.0f %% side-side beside the undamped twin" % (ZETA_ADD_FA_PCT, ZETA_ADD_SS_PCT)
        if td is not None else "not in this view (BASE_LEVEL below 8)"))
if fl is not None and CHECK_S > 0:
    # a check run: CHECK_S simulated seconds, then the readouts the page starts from
    fl.reset_dyn()
    t0 = time.time()
    for _ in range(int(CHECK_S / src.dt_s)):
        v = src.step()["values"]
    wall = time.time() - t0
    print("Check run: %.0f s simulated in %.0f s (%.1f x real time, model alone)." % (CHECK_S, wall, CHECK_S / max(wall, 1e-9)))
    print("Tower-base DELs (last 10 min): fore-aft %.1f MN m, side-side %.1f MN m; blade-root %.1f MN m."
          % (v["DEL_fa10"], v["DEL_ss10"], v["DEL_root10"]))
    line = "Damage rate / design: fore-aft %.2f, side-side %.2f" % (v["D_fa"], v["D_ss"])
    if "D_fa_twin" in v:
        line += "; undamped twin %.2f, %.2f" % (v["D_fa_twin"], v["D_ss_twin"])
    print(line + ".")
    print("Design life used in %.2f h run: %.2f h%s; bins visited cover %.0f %% of the year, projected weld life "
          "%.0f years (lower bound)."
          % (v["run_h"], v["used_h"], (" (twin %.2f h)" % v["used_h_twin"]) if "used_h_twin" in v else "",
             v["coverage"], v["life_proj"]))
    for e in fl.errors:
        print("Note:", e)
    fl.reset_dyn()
if fl is not None:
    sc["notes"] = sc["notes"] + [
        "damage rate 1 = the weld uses its design life exactly as fast as designed; the gray-labeled twin curves are "
        "the undamped tower in the same wind",
        "a 10-minute window takes 10 simulated minutes: move the wind slider and wait one window per bin to fill the "
        "projection; V_ave sets the site's climate"]
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: level 10b, the cost of energy (your module AA).")
