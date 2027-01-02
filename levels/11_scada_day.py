"""
11_scada_day.py -- level 11 of the live turbine view: A HISTORICAL DAY OF SCADA DATA AT STEADY STATE.
A real day at a real wind farm: every 10-minute record's wind speed and direction, read through YOUR
module-V functions, drives the farm's Senvion turbine (drawn with its SCADA-calibrated blade) at the
steady operating point of YOUR module-C schedule, its nacelle where the SCADA says it pointed.

Purpose: the fourteenth layer of the live simulator (windviz.live), and the first on real data.  The
levels before ran one turbine in made-up wind; here the wind is measured, the turbine is the one that
stood there, and the question is how well your steady model explains a day of it: the charts and the
'day' inset put your model's power beside the power the turbine actually produced.  There are no
dynamics: a 10-minute mean cannot say what happened inside the 10 minutes, so the model is steady,
as the data are.  The day plays continuously; the rotor turns at its true steady speed.

Opening scene: Penmanshiel (14 Senvion MM82, Scottish Borders), 3 April 2019 -- the wind runs from
calm to 25 m/s and turns from north-west through north to east, so the MM82 passes through every
control region in one day.  Kelmarsh (6 Senvion MM92), 27 January 2019, is the other choice (FARM).

Method (windviz.live.day and homework.day_data, in full there):
  data         module V's public visible case of the farm: a month of 10-minute records
  your V       operating, relative_offsets (the farm's direction from the calibrated nacelle
               headings, plus the north offset), air_density, normalized_wind (U_n at 1.225
               kg/m^3), free_stream (the waked turbines), bin_curve (the month's power curve)
  your C       operating_points on the Senvion's SCADA-calibrated performance table: rotor speed,
               pitch and power at U_n
  your U       fit_cos_exponent: the power kept under the yaw error gamma, cos^p(gamma)
  the turbine  the Senvion MM82 or MM92 with the blade fitted to its SCADA (turbine_aerodynamics
               step 8: a performance model, not the real geometry); hub and tower sizes typical
Inputs: the parameters below; on the page, the pace of the day, the turbine shown and a jump to any
hour.  PACKAGE: the folder holding your windpower package; modules V and C unlock this level (U adds
the yaw loss), else the view falls back to an earlier level and says why.
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: C. Plumley, Kelmarsh and Penmanshiel wind farm data, Cubico, Zenodo (CC BY 4.0), as
module V's public cases; the Senvion blades calibrated to the same data.
Units: m/s, deg, rpm, MW, hours (UTC).  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
FARM = "farm_V2"        # "farm_V2" Penmanshiel (April 2019, Senvion MM82) or "farm_V1" Kelmarsh
                        # (January 2019, Senvion MM92): module V's versions
DAY = 3                 # day of the month (Penmanshiel 3, Kelmarsh 27 are eventful days)
TURBINE_SHOWN = 1       # the number of the farm's turbine drawn and compared (Penmanshiel 1, 2, 4-15;
                        # Kelmarsh 1-6)
RATE = 6.0              # pace of the day: minutes of the day per second of animation (6: a day in 4 min)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
SPEED = 1.0             # simulated seconds per wall-clock second: 1 turns the rotor at its true speed
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the farm's turbine and find what your modules unlock
# ---------------------------------------------------------------------------
import numpy as np                             # noqa: E402

from windviz import live                       # noqa: E402
from windviz.live import day, homework, levels   # noqa: E402

PACKAGE, where = levels.package_for(__file__, PACKAGE)
farm, tname = homework.FARMS[FARM][:2]
print("Level 11: a historical day of SCADA data at %s at steady state -- your module-V reading of the records, your module-C "
      "operating point." % farm)
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(tname, PACKAGE)
print("Turbine: %s -- rotor %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Modules passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The day
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, level=11, scada_day=(FARM, DAY, TURBINE_SHOWN),
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more
dr = src if isinstance(src, day.DayReplay) else None
if dr is not None:
    dr.set("rate", RATE)
    next(i for i in dr.inputs if i["key"] == "rate")["value"] = RATE
    dd = dr.dd
    print("Day %s: %d turbines, normalized wind %.1f-%.1f m/s (your normalized_wind), direction from %.0f to %.0f deg "
          "(your relative_offsets, north offset %+.1f deg)." % (dd["date"], dr.N, np.nanmin(dd["Un"]), np.nanmax(dd["Un"]),
                                                              dd["wd"][0], dd["wd"][-1], dd["north_deg"]))
    S = dd["schedule"]
    print("Your operating_points on the calibrated %s table: %.2f-%.2f rpm, rated %.0f kW from %.1f m/s; yaw loss "
          "cos^p with p = %s (your fit_cos_exponent)." % (tname, S["Omega_rad_s"][S["Omega_rad_s"] > 0].min() * 30 / np.pi,
                                                          S["Omega_rad_s"].max() * 30 / np.pi, S["P_elec_W"].max() / 1e3,
                                                          S["U_m_s"][np.argmax(S["P_elec_W"] >= 0.995 * S["P_elec_W"].max())],
                                                          "%.2f" % dd["p_cos"] if dd["p_cos"] is not None else "none (no module U)"))
    dm = dr.day_model
    m, s = np.array(dm["P_model_kW"], float), np.array([np.nan if x is None else x for x in dm["P_meas_kW"]], float)
    ok = np.isfinite(s)
    print("Turbine %d over the day: your model %.1f MWh, measured %.1f MWh (%+.1f %%); rms %.0f kW per record."
          % (dr.names[dr.view], m[ok].sum() / 6e3, s[ok].sum() / 6e3, 100 * (m[ok].sum() / s[ok].sum() - 1),
             np.sqrt(np.mean((m[ok] - s[ok]) ** 2))))
    sc["notes"] = sc["notes"] + [
        "steady state only: each 10-minute record is a mean, so the model shows the operating point, not what "
        "happened inside the record",
        "the Senvion's blade is fitted to its SCADA (a performance model, not the real geometry); hub and tower "
        "sizes are typical values"]
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop; the 'day' button shows the farm map and the power curve)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.")
