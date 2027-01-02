"""
12_farm_wakes.py -- level 12 of the live view: THE FARM'S WAKES ON A HISTORICAL DAY OF SCADA DATA.
The whole wind farm at every moment of a real day: the free wind and its turbulence from the turbines
in free stream, YOUR module-Y farm_flow with YOUR module-X wake model giving every turbine's wind and
power, the hub-height wind field on a grid (your wakes, combined by your superpose), and every
turbine beside what it actually produced.

Purpose: the fifteenth layer of the live simulator, and the first view of a whole farm.  Level 11 put
one turbine beside its SCADA; level 12 asks how much of a real farm's day your wake model explains --
where the wakes go as the wind turns, which turbines your model gets right, and where the farm did
something the model cannot know (stoppages, curtailment, the hills of Penmanshiel).  Its own page,
laid out for a farm over a day (user, 2027-01-01): the wind field (or the farm in 3D) on the left, a
panel of every turbine on the right, the day underneath with a cursor you drag through it.  The design
follows the instructor's BEM_pywake.py day mode, with your functions in place of PyWake.

Opening scene: Penmanshiel (14 Senvion MM82), 3 April 2019: calm to 25 m/s, the wind turning from
north-west through north to east; Kelmarsh (6 Senvion MM92), 27 January 2019, is the other (FARM).

Method (windviz.live.farm and homework.farm_data, in full there):
  free stream  U_free and TI: mean normalized wind and sigma_U / U of the turbines in free stream and
               running (sigma_U from the same Zenodo records as module V); theta_w: your
               relative_offsets + north (level 11)
  your Y       farm_flow: each turbine's wind and power (your C schedule as the power curve; the
               calibrated blade's C_T at your operating points), times cos^p of its measured yaw
               error (your U)
  your X       jensen / gaussian: each turbine's wake on a grid; your superpose combines them
  comparison   the running turbines only (your operating); stopped ones are marked, not counted
Inputs: the parameters below; on the page, the pace, the chosen turbine (click its row), the map's
view (flow map or 3D farm) and the time (drag along the day).  PACKAGE: modules V, C, X and Y unlock
this level (U adds the yaw loss), else the view falls back to level 11 or earlier and says why.
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: C. Plumley, Kelmarsh and Penmanshiel wind farm data, Cubico, Zenodo (CC BY 4.0).
Units: m/s, deg, MW, kW, hours (UTC).  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
FARM = "farm_V2"        # "farm_V2" Penmanshiel (April 2019) or "farm_V1" Kelmarsh (January 2019)
DAY = 3                 # day of the month (Penmanshiel 3, Kelmarsh 27 are eventful days)
TURBINE_SHOWN = 1       # the turbine highlighted (its number: Penmanshiel 1, 2, 4-15; Kelmarsh 1-6)
WAKE_MODEL = "gaussian"  # your module-X wake model: "gaussian" (TI from the records) or "jensen" (k_w 0.04)
RATE = 6.0              # pace of the day: minutes of the day per second (6: a day in 4 minutes)
PACKAGE = None          # folder holding your windpower package (None: looked up, see README)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the farm's turbine and find what your modules unlock
# ---------------------------------------------------------------------------
import numpy as np                             # noqa: E402

from windviz import live                       # noqa: E402
from windviz.live import farm, homework, levels   # noqa: E402

PACKAGE, where = levels.package_for(__file__, PACKAGE)
fname, tname = homework.FARMS[FARM][:2]
print("Level 12: the farm's wakes on a historical day of SCADA data at %s -- your module-X wakes in your module-Y farm model, "
      "every turbine beside its SCADA." % fname)
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(tname, PACKAGE)
print("Turbine: %s -- rotor %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Modules passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The farm's day
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, level=12,
                                        scada_day=(FARM, DAY, TURBINE_SHOWN, WAKE_MODEL),
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more
fs = src if isinstance(src, farm.FarmDay) else None
if fs is not None:
    fs.set("rate", RATE)
    fd, dd = fs.fd, fs.dd
    run = fs.run_ok
    Pm, Ps = np.where(run, fd["P_i"], np.nan), np.where(run, dd["P_kW"], np.nan)
    ok = np.isfinite(Pm) & np.isfinite(Ps)
    print("Day %s: %d turbines; free wind %.1f-%.1f m/s, TI median %.3f (the free-stream turbines' records)."
          % (dd["date"], fs.N, np.nanmin(fd["U_free"]), np.nanmax(fd["U_free"]), np.nanmedian(fd["TI"])))
    print("Your farm_flow with your %s wakes: farm energy of the running turbines %.1f MWh, SCADA %.1f MWh (%+.1f %%); "
          "median wake loss %.1f %%." % (fd["model"], Pm[ok].sum() / 6e3, Ps[ok].sum() / 6e3,
                                         100 * (Pm[ok].sum() / Ps[ok].sum() - 1), 100 * np.nanmedian(fd["wake_loss"])))
    per = [(n, 100 * (np.nansum(Pm[:, j]) / np.nansum(Ps[:, j]) - 1)) for j, n in enumerate(fs.names) if np.nansum(Ps[:, j]) > 0]
    lo, hi = min(per, key=lambda x: x[1]), max(per, key=lambda x: x[1])
    print("Per turbine, model against SCADA over the day: from %+.0f %% (turbine %d) to %+.0f %% (turbine %d); "
          "records with a turbine stopped: %d of 144." % (lo[1], lo[0], hi[1], hi[0], int(np.sum(~run.all(axis=1)))))
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the farm view
# ---------------------------------------------------------------------------
def ready(url):
    print("Farm view at %s  (Ctrl+C here to stop; drag along the day at the bottom to move through it)." % url)


live.serve(sc, caps, src, xy, label, speed=1.0, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.")
