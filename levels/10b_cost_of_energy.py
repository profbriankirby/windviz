"""
10b_cost_of_energy.py -- level 10b of the live turbine view: the COST OF ENERGY.
YOUR module-AA functions price the turbine (turbine_cost), its annual energy at a real site (power_curve,
aep), its levelized cost of energy (plant_lcoe) and the uncertainty of it (uncertainty).  While the
turbine runs, the energy it makes is valued at your LCOE, and the design life its tower spends (level 10)
is valued at the tower's cost: the fatigue cost per MWh, beside the undamped twin's.

Purpose: the thirteenth layer of the live simulator (windviz.live).  Level 10 said how fast the loads use
up the tower's design life; level 10b says what that costs per MWh, against "as designed" (the tower's
cost spread evenly over the energy of its design life).  Switch a damper off and on (level 08's sliders)
and watch the fatigue cost per MWh move; the "cost" inset shows where the turbine's money goes and how
sensitive the LCOE is to each input.

Opening scene: as level 10 -- the IEA 15-MW (or NREL 5-MW) above rated wind in IEC class B turbulence,
an ice imbalance on the rotor (GL 2010: all blades iced but one), both tower dampers on (+5 % added
damping) beside the undamped twin -- priced at He Dreiht (module AA5, offshore) for the IEA 15-MW or at
Kelmarsh (module AA1, onshore) for the land-based NREL 5-MW.

Pace: as level 10 (the fatigue cost needs the 10-minute DELs of level 10: a window takes a few minutes on
the clock).

Method (NREL cost and scaling model, Fingersh et al. 2006 and its 2015 update; Stehly et al. 2024, the
2024 cost review; course module AA; full statement in windviz.live.costs):
  at start-up    your turbine_cost, power_curve, aep, plant_lcoe (one turbine: N = 1) and uncertainty
                     LCOE = (FCR CapEx + OpEx) / E_yr,   E_90 = E_yr (1 - 1.282 sigma)
  while running  energy made E = sum P_el dt; its worth E x LCOE_P50;
                 fatigue cost C_fat = C_tower x t_used / t_life (t_used: level 10's design life used);
                 per MWh c_fat = C_fat / E;  as designed C_tower / (t_life x E_yr)
A "damage x part cost" fatigue cost is a common simplification in economic control studies, not a
standard method; only the tower base has an S-N detail (level 10), so the blades' fatigue is not priced.
Inputs: the parameters below; on the page, the sliders of levels 07b-10.  PACKAGE: the folder holding
your windpower package; module AA with the modules before it unlocks this level (the fatigue cost also
needs I and Q, and the twin R), else the view falls back to an earlier level and says why.
Outputs: a short summary printed below (a check run of CHECK_S simulated seconds), then the page at
http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published turbines' data; the site's climate, plant costs, calibration factor and
energy uncertainties from module AA's public visible cases (windviz.cases); module Q's and I's visible
cases for the fatigue life; turbine sheet and tables from your package.
Units: m/s, MWh, USD (k USD, M USD, USD/MWh), h, years.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the published turbines' tower, foundation and blade data)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
SITE = None             # module-AA site that prices the turbine: "farm_AA1" Kelmarsh, "farm_AA2" Penmanshiel
                        # (onshore), "farm_AA3" Horns Rev 1, "farm_AA4" Lillgrund, "farm_AA5" He Dreiht
                        # (offshore); None: He Dreiht for the IEA 15-MW, Kelmarsh for the NREL 5-MW
U0 = 14.0               # starting mean wind speed at hub height (m/s); above rated, where the pitch
                        # loop and the fore-aft damper act; None: where your schedule reaches rated speed
TURB = 1.0              # starting turbulence scale (1 = IEC class B normal turbulence)
START_RUNNING = True    # True: run the start-up first (a start takes 1-2 min); False: open parked
ICE = True              # True: start with the GL 2010 ice imbalance (all blades iced but one)
ZETA_ADD_FA_PCT = 5.0   # fore-aft damper's target added damping (%); 0 switches it off
ZETA_ADD_SS_PCT = 5.0   # side-side damper's target added damping (%); 0 switches it off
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
from windviz.live import costs, damping, dynamics, fatigue   # noqa: E402

print("Level 10b: the cost of energy -- your turbine cost, annual energy and LCOE (module AA), and what the "
      "fatigue life costs.")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Modules passing in your package: %s." % (", ".join(caps["passed"]) or "none"))

# ---------------------------------------------------------------------------
# 2. The vibrating turbine (levels 04-08), its fatigue life (10) and its cost of energy (10b)
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, level=10.5,
                                        base_level=BASE_LEVEL, cost_site=SITE,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."))
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

co = live.layer(src, costs.CostOfEnergy)
fl = live.layer(src, fatigue.FatigueLife)
td = live.layer(src, damping.TowerDamping)
dyn = live.layer(src, dynamics.TurbineDynamics)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (level 04)
if co is not None:
    c = co.cd
    print("Priced at %s (%s): turbine %.2f M USD (rotor %.2f, nacelle %.2f, tower %.2f; your turbine_cost)."
          % (c["site_name"], c["site"], c["turbine_usd"] / 1e6, c["rotor_usd"] / 1e6, c["nacelle_usd"] / 1e6,
             c["tower_usd"] / 1e6))
    print("Your aep: net %.0f MWh/yr (capacity factor %.2f); your plant_lcoe: CapEx %.1f M USD, LCOE %.1f USD/MWh; "
          "your uncertainty: P90 %.1f USD/MWh (sigma %.1f %%)."
          % (c["net_MWh"], c["CF"], c["capex_usd"] / 1e6, c["lcoe_P50"], c["lcoe_P90"], 100 * c["sigma"]))
    print("Tower's cost spread over its %g-year design-life energy ('as designed'): %.2f USD/MWh."
          % (c["life_years"], co.c_design))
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
if co is not None and CHECK_S > 0:
    # a check run: CHECK_S simulated seconds, then the readouts the page starts from
    src.reset_dyn()
    t0 = time.time()
    for _ in range(int(CHECK_S / src.dt_s)):
        v = src.step()["values"]
    wall = time.time() - t0
    print("Check run: %.0f s simulated in %.0f s (%.1f x real time, model alone)." % (CHECK_S, wall, CHECK_S / max(wall, 1e-9)))
    print("Energy made %.2f MWh, worth %.2f k USD at your LCOE." % (v["E_MWh"], v["worth_k"]))
    if "fat_per_MWh" in v:
        line = ("Tower fatigue: design life used %.2f h in %.2f h run, costing %.0f USD = %.2f USD/MWh (as designed %.2f)"
                % (v["used_h"], v["run_h"], v["fat_usd"], v["fat_per_MWh"], co.c_design))
        if "fat_per_MWh_twin" in v:
            line += "; undamped twin %.2f USD/MWh" % v["fat_per_MWh_twin"]
        print(line + ".")
    for e in (fl.errors if fl is not None else []):
        print("Note:", e)
    src.reset_dyn()
if co is not None:
    sc["notes"] = sc["notes"] + [
        "fatigue cost = tower cost x design life used (level 10), per MWh made; a 'damage x part cost' rate is a "
        "common simplification in economic control studies, not a standard method",
        "the 'cost' inset: the turbine's cost by component, your LCOE at P50 and P90 and its tornado"]
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: level 11, a day hour by hour (your module V).")
