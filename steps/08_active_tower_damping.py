"""
08_active_tower_damping.py -- build-up step 08 of the live turbine view: ACTIVE TOWER DAMPING.
YOUR family-R dampers act on the vibrating turbine of step 07b: a fore-aft damper that pitches the
blades with the tower-top velocity, a side-side damper that adds generator torque with it, and a
notch that keeps the tower's rocking out of the rotor speed your controller sees.  An undamped twin
of the whole turbine runs beside it in the same wind and is drawn in gray.

Purpose: the ninth layer of the live simulator (windviz.live).  Step 07b showed the tower swaying,
the side-side mode with almost no damping.  Now switch the dampers on and off, change their
targets, and see what they buy (damping of the tower modes) and what they cost (pitch travel,
torque and power ripple), and where they do and do not pay.  Two opening scenes (SCENE below):
  "ice"    a 21 % ice imbalance at the wind where the rotor reaches rated speed: the 1P sway it
           drives is far below the side-side frequency, so damping hardly changes it -- damping
           helps near a resonance, not off it.
  "waves"  the offshore IEA 15-MW at 14 m/s with waves at 90 deg to the wind (Hs 2.5 m, Tp 7 s, as
           the course's reference study): the sea's peak period lies near the side-side period, the
           rotor gives that mode almost no aerodynamic damping, and the tower rings -- here the
           side-side damper pays.
  "speed"  RESONANCE FROM THE ROTOR SPEED: the rated rotor speed raised (on the turbine sheet your
           controller reads) until 1P equals the side-side frequency, with the residual imbalance
           of a balanced rotor: the imbalance shakes the tower at its own frequency, the undamped
           twin rings, and the side-side damper cuts the sway about as 1/zeta.  A thought experiment:
           the 15-MW's tip speed rises from 95 to about 132 m/s (noise, erosion), so real turbines
           avoid it -- and controllers step quickly through such speeds (an exclusion zone).
  "pitch"  RESONANCE FROM THE PITCH LOOP: the pitch loop's natural frequency w_n raised (sheet,
           your controller_params) toward the fore-aft frequency.  A fast loop holds the torque
           against every change of the wind the rotor sees, so the thrust falls when the tower
           moves into the wind: negative aerodynamic damping, and the tower rings (an
           instability, bounded by the pitch-rate limit; above about 0.85 rad/s the power
           collapses).  The dampers open OFF: your notch and fore-aft damper assume a slow loop
           and make this case worse.  The cure is the loop itself: slide w_n back (the published
           0.2 rad/s; Jonkman 2007, ROSCO: keep the pitch loop well below the tower frequency).

Method (Bossanyi, Wind Energy 6, 2003; course family R; full statement in
windviz.live.damping):
  coupling           both rotors work in the wind relative to the tower top, U - phi_hub v_fa
                     (family R's plant): the fore-aft aerodynamic damping comes out of the thrust
  measurement        tower-top accelerations from your tower_rhs with the modal state of step 07b
  fore-aft damper    your fa_damper_step: leaky integrator v' = a - omega_c v, then
                     dbeta = G_fa(beta) v above rated, added to your controller's pitch demand
  side-side damper   your ss_damper_step: dQ = G_ss v (limited) while generating, added to your
                     controller's generator torque
  gains              your damper_gains for the target added damping ratios, with your
                     thrust_slope's dT/dbeta along the rated-power line:
                         2 zeta_add m omega = -phi_hub (dT/dbeta) G_fa = phi_roll G_ss
  notch              your notch_step at the fore-aft frequency on the speed your controller sees
  twin               the same turbine without dampers or notch, same wind and sliders
  comparison         your dynamic_amplification (Q) of the two tower-base moments: DEL ratio
  waves (offshore)   JONSWAP sea, Airy kinematics, Morison inertia force on the monopile, weighted
                     by the side-side shape from your eb_element and assemble (M) into one force on
                     the side-side mode; one sea for both turbines (windviz.live.waves)
Inputs: the parameters below; on the page, four new sliders (fore-aft target %, side-side target %,
notch 1/0, the pitch loop's w_n for both turbines) besides step 07b's; offshore also the sea's Hs
and Tp.  PACKAGE: the folder holding your windpower package; family R with
the families before it unlocks this step, else the view falls back to an earlier step and says why.
Outputs: a short summary printed below, then the page at http://127.0.0.1:<port>/; Ctrl+C stops.
Data sources: the published turbines' tower, foundation and blade data; damper settings, the tower
block and the modal masses from the public visible cases of families O-R (windviz.cases); turbine
sheet and tables from your package.
Units: m, m/s, deg, MN m, %.  Packages: windviz (numpy).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW" or "NREL5MW" (the published turbines' tower, foundation and blade data)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
U0 = None               # starting mean wind speed at hub height (m/s); None: where your schedule (C)
                        # reaches rated rotor speed
TURB = 1.0              # starting turbulence scale (1 = IEC class B normal turbulence)
START_RUNNING = True    # True: run the start-up first (a start takes 1-2 min); False: open parked
SCENE = "speed"           # opening scene: "ice" (imbalance at rated speed), "waves" (IEA 15-MW, sea at
                        # 90 deg to the wind; switches TURBINE to the offshore IEA15MW), "speed" (rated
                        # speed raised to put 1P on the side-side frequency) or "pitch" (a fast pitch loop)
ICE = True              # "ice" scene: True starts with the GL 2010 ice imbalance (all blades iced but one)
U_WAVES = 14.0          # "waves" scene: mean wind (m/s) when U0 is None (above rated, as step 10h)
WAVE_HS_M = 2.5         # "waves" scene: significant wave height (m)
WAVE_TP_S = 7.0         # "waves" scene: peak period (s)
U_SPEED = 14.0          # "speed" scene: mean wind (m/s) when U0 is None (above the new rated wind)
RATIO_1P = 1.0          # "speed" scene: 1P / side-side frequency at the new rated rotor speed (1 = resonance)
U_PITCH = 16.0          # "pitch" scene: mean wind (m/s) when U0 is None (above rated: the pitch loop acts)
PITCH_WN = 0.75         # "pitch" scene: the pitch loop's natural frequency w_n (rad/s; the sheet's
                        # published value is 0.2; the fore-aft mode is at about 1.1)
ZETA_ADD_FA_PCT = 5.0   # fore-aft damper's target added damping (%); 0 switches it off
ZETA_ADD_SS_PCT = 5.0   # side-side damper's target added damping (%); 0 switches it off
NOTCH = 1               # 1: your notch filters the rotor speed your controller sees; 0: off
NACELLE_DEG = 225.0     # nacelle position: compass direction the rotor faces (deg from north)
SPEED = 1.0             # simulated seconds per wall-clock second (two turbines: up to about 5 x)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# ---------------------------------------------------------------------------
# 1. Build the turbine and find what your homework unlocks
# ---------------------------------------------------------------------------
import math                                   # noqa: E402
import statistics                             # noqa: E402

from windviz import live                      # noqa: E402
from windviz.live import steps                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = steps.package_for(__file__, PACKAGE)
from windviz.live import damping, dynamics    # noqa: E402

print("Step 08: active tower damping -- your fore-aft and side-side dampers and notch (family R), beside an undamped twin.")
WAVES = SCENE == "waves"
if WAVES and TURBINE != "IEA15MW":
    print("Scene 'waves': the %s stands on land; using the offshore IEA 15-MW (monopile in 30 m of water)." % TURBINE)
    TURBINE = "IEA15MW"
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
print("Turbine: %s -- rotor diameter %.1f m, hub height %.1f m." % (d["title"], 2 * sc["R_m"], d["hub_height_m"]))
print("Families passing in your package: %s." % (", ".join(caps["passed"]) or "none"))
# the resonance scenes change GIVEN data on the turbine sheet before your controller_params reads it
changes, sheet = {}, None
if SCENE in ("speed", "pitch") and PACKAGE is not None:
    from windviz import student
    from windviz.live import homework
    try:
        sheet, _ = homework.turbine_sheet(student.find(PACKAGE), TURBINE)
    except Exception:                                         # noqa: BLE001 (no package: no changes)
        sheet = None
if sheet is not None and SCENE == "speed":
    # rated speed: 1P = RATIO_1P x the side-side frequency (the sheet's tower block); the torque law's
    # gain k = P_mech / Omega_rated^3, so region 2 (k Omega^2) still ends at rated power at the new
    # rated speed (it then runs above lambda*: k = rho pi R^5 C_P / (2 lambda^3))
    tl, op = sheet["torque_law"], sheet["operation"]
    Om_ref = 2 * math.pi * RATIO_1P * float(sheet["tower"]["side_side"]["f_Hz"])     # rad/s
    ratio = op["rotor_speed_ref_rad_s"] / tl["Omega_rated_rad_s"]                       # set point above the law's rated
    changes = {"operation.rotor_speed_ref_rad_s": Om_ref, "torque_law.Omega_rated_rad_s": Om_ref / ratio,
               "torque_law.k_Nms2": tl["P_mech_W"] / (Om_ref / ratio) ** 3}
    print("Scene 'speed': rated rotor speed %.2f -> %.2f rpm (tip speed %.0f -> %.0f m/s), so that 1P = %.2f x the "
          "side-side frequency %.4f Hz; torque-law gain k %.1f -> %.1f MN m s^2."
          % (op["rotor_speed_ref_rad_s"] * 30 / math.pi, Om_ref * 30 / math.pi, op["rotor_speed_ref_rad_s"] * sc["R_m"],
             Om_ref * sc["R_m"], RATIO_1P, sheet["tower"]["side_side"]["f_Hz"], tl["k_Nms2"] / 1e6,
             changes["torque_law.k_Nms2"] / 1e6))
elif sheet is not None and SCENE == "pitch":
    changes = {"pitch_control.wn_rad_s": PITCH_WN}
    print("Scene 'pitch': the pitch loop's natural frequency w_n %.2f -> %.2f rad/s (fore-aft mode %.2f rad/s)."
          % (sheet["pitch_control"]["wn_rad_s"], PITCH_WN, 2 * math.pi * sheet["tower"]["fore_aft"]["f_Hz"]))

# ---------------------------------------------------------------------------
# 2. The vibrating turbine (steps 04-07b), its dampers and its twin
# ---------------------------------------------------------------------------
src, xy, more, label = live.make_source(d, sc, caps, PACKAGE, U=U0 or 10.0, yaw_deg=NACELLE_DEG, step=8,
                                        log=lambda s: print(s[0].upper() + s[1:] + " ..."), sheet_changes=changes)
for n in notes + more:
    print("Note:", n)
sc["notes"] = sc["notes"] + notes + more

td = live.layer(src, damping.TowerDamping)
dyn = live.layer(src, dynamics.TurbineDynamics)
turb = live.layer(src, live.sources.SupervisedTurbine)        # your whole controller (step 04)
imb = 0.0
if td is not None:
    D, tw = dyn.dyn, td.tower
    imb = 100 * D["S_ice_kgm"] / D["S_blade_kgm"] if (ICE and SCENE == "ice") else 0.0
    if SCENE == "speed":
        imb = float(D["residual_pct"])                         # a balanced rotor's residual imbalance
    if SCENE == "pitch":                                      # your dampers assume a slow pitch loop
        ZETA_ADD_FA_PCT = ZETA_ADD_SS_PCT = 0.0
        NOTCH = 0
    print("Lever arms (turbine sheet, as in family R): phi_hub = %.3f, phi_roll = %.4f rad/m." % (dyn.phi_hub, dyn.phi_roll))
    print("Your thrust_slope along the rated line: dT/dbeta from %.2f to %.2f MN/rad (%.0f to %.0f m/s)."
          % (td.dd["slopes"][0] / 1e6, td.dd["slopes"][-1] / 1e6, td.dd["U_line"][0], td.dd["U_line"][-1]))
    for key, val in (("zfa", ZETA_ADD_FA_PCT), ("zss", ZETA_ADD_SS_PCT), ("notch", NOTCH)):
        src.set(key, val)
        next(i for i in src.inputs if i["key"] == key)["value"] = val
    print("Your damper_gains for +%.1f %% / +%.1f %%: G_fa %.2f to %.2f deg per m/s (acts above %.1f deg pitch); "
          "G_ss %.2f MN m per m/s (limit %.2f MN m)."
          % (ZETA_ADD_FA_PCT, ZETA_ADD_SS_PCT, td.fa_params["gain_deg_per_m_s"][0], td.fa_params["gain_deg_per_m_s"][-1],
             td.dd["on_deg"], td.ss_params["gain_Nm_per_m_s"] / 1e6, td.dd["limit_Nm"] / 1e6))
if turb is not None:
    U_start = U0 if U0 is not None else {"waves": U_WAVES, "speed": U_SPEED, "pitch": U_PITCH}.get(
        SCENE, turb.rated_speed_wind() or 10.0)
    if td is not None:
        src.defaults(U0=U_start, turb=TURB)                   # both turbines
        if START_RUNNING:
            src.warm_up()
    else:
        turb.defaults(U0=U_start, turb=TURB)
        src.reset()
        if START_RUNNING:
            turb.warm_up()
    print("View starts at %.1f m/s, turbulence %.1f x IEC class B, %g x real time%s."
          % (U_start, TURB, SPEED, ", running" if START_RUNNING else ", parked (a start takes 1-2 min)"))
if td is not None:
    src.set("imb", imb)
    next(i for i in src.inputs if i["key"] == "imb")["value"] = round(imb, 1)
    print("Imbalance: %.1f %% of a blade's first mass moment%s." % (
        imb, " (GL 2010 ice)" if SCENE == "ice" and imb > 0 else (" (residual, balanced rotor)" if imb > 0 else "")))
    if WAVES and td.sea is not None:
        for key, val in (("Hs", WAVE_HS_M), ("Tp", WAVE_TP_S)):
            src.set(key, val)
            next(i for i in src.inputs if i["key"] == key)["value"] = val
        print("Sea at 90 deg to the wind: Hs %.2f m, Tp %.1f s on the %.0f m pile in %.0f m of water; your tower shape is "
              "%.3f at the waterline; wave force on the side-side mode %.1f kN (std); side-side period %.2f s."
              % (WAVE_HS_M, WAVE_TP_S, td.sea.D, td.sea.depth, td.sea.phi_wl, td.sea.force_std() / 1e3,
                 1.0 / float(dyn.dyn["f_ss_Hz"])))
    elif WAVES:
        print("Note: no waves -- the monopile's shape needs your eb_element and assemble (family M).")
    # two minutes of both turbines, to report what the dampers do here
    src.reset_dyn()
    rows = [src.step()["values"] for _ in range(int(120.0 / src.dt_s))][int(30.0 / src.dt_s):]
    sd = lambda k: statistics.pstdev(r[k] for r in rows)       # noqa: E731
    last = rows[-1]
    print("After 2 min: side-side sway std %.3f m damped vs %.3f m twin; fore-aft %.3f m vs %.3f m."
          % (sd("x_ss"), sd("x_ss_twin"), sd("x_fa"), sd("x_fa_twin")))
    print("Expected damping: fore-aft %.1f %%, side-side %.1f %%; tower-base DEL damped/twin: fore-aft %.2f, side-side %.2f."
          % (last["zeta_fa_exp"], last["zeta_ss_exp"], last["DEL_fa"], last["DEL_ss"]))
    print("Cost: pitch rate std %.2f vs %.2f deg/s, generator-torque increment std %.2f MN m, power std %.2f vs %.2f MW."
          % (sd("pitch_rate"), sd("pitch_rate_twin"), sd("dQ"), sd("power_MW"), sd("power_twin")))
    if SCENE == "pitch" and changes:
        print("The expected fore-aft damping (%.1f %%) is your aero_damping (Q) at a FIXED pitch: it cannot see the "
              "pitch loop, which here takes damping away; slide w_n back to 0.2 rad/s on the page to compare."
              % last["zeta_fa_exp"])
    src.reset_dyn()
    sc["notes"] = sc["notes"] + ["the gray lines are the undamped twin in the same wind: move the damper targets "
                                 "and the notch, and try a wind above rated, where the fore-aft damper acts"]
    if SCENE == "speed" and changes:
        sc["notes"] = sc["notes"] + ["rated rotor speed raised so that 1P equals the side-side frequency: the residual "
                                     "imbalance rings the undamped twin; set the side-side damper to 0 to see it here too"]
    if SCENE == "pitch" and changes:
        sc["notes"] = sc["notes"] + ["a fast pitch loop (w_n %.2f rad/s) rings both towers fore-aft: slide w_n back toward "
                                     "0.2 to cure it; your notch and fore-aft damper, designed for a slow loop, make it worse "
                                     "(try them)" % PITCH_WN]
    if td.sea is not None:
        sc["notes"] = sc["notes"] + ["offshore: the sliders Hs and Tp set a sea at 90 deg to the wind; move Tp "
                                     "toward the side-side period to see the tower ring and the side-side damper work"]
print("Showing: %s." % label)


# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (Ctrl+C here to stop)." % url)


live.serve(sc, caps, src, xy, label, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready)
print("Stopped.  Next: step 09, individual pitch and yaw (your families S and U).")
