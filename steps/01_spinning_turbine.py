"""
01_spinning_turbine.py -- build-up step 01 of the live turbine view: a whole turbine, to scale and
with its real blade shape, turning at a constant speed in your browser.

Purpose: the first layer of the live simulator (windviz.live).  Nothing is simulated yet: the rotor
turns at a speed you set.  Every later step replaces or adds to one piece of this script -- the
SOURCE that moves the turbine (step 03: your torque law in turbulent wind) or the signals beside it.

Method (the kinematics of a rigid rotor at constant speed Omega):
  azimuth of blade 1      psi(t) = psi0 - Omega t        (clockwise seen from upwind)
  tip speed               V_tip = Omega R                (R: tip radius in the rotor plane)
  rotor frequency         f_1P = Omega / (2 pi)
  blade-passing frequency f_BP = B Omega / (2 pi)        (B blades: how often a blade passes the
                                                          tower -- the "3P" excitation)
Geometry (windviz.live.turbine, .mesh): blade planform (chord, twist, section offset, prebend,
relative thickness) and airfoil outlines from the turbine's published windIO description, each
section drawn as its airfoil blended by thickness; hub diameter, precone, shaft tilt, overhang and
tower diameters as published.  Hub and nacelle shapes are illustrative (only their sizes are
published).  A 1.8-m person and a 12-m bus stand at the base of land-based towers for scale.

Inputs: the parameters below.  With PACKAGE set to the folder holding your windpower package,
windviz checks which course families pass; TURBINE = "your_rotor" then draws your blade.json
(family B) on a generic tower.  If your package is missing or does not pass, the view falls back to
a published turbine and says why -- it never stops for a missing homework function.
Outputs: a page at http://127.0.0.1:<port>/ (opens in your browser); stop with Ctrl+C.
Data sources: IEA Wind TCP Task 37 IEA-15-240-RWT (Gaertner et al. 2020, NREL/TP-5000-75698);
  NREL 5-MW (Jonkman et al. 2009, NREL/TP-500-38060), windIO descriptions (Apache-2.0).
Units: m, rpm, deg, Hz.  Packages: windviz (numpy; the page uses three.js, shipped with windviz).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
TURBINE = "IEA15MW"     # "IEA15MW", "NREL5MW", or "your_rotor" (needs PACKAGE and family B)
PACKAGE = None          # folder holding your windpower package, e.g. r"C:\Users\me\wind" (None: looked up, see README)
RPM = None              # rotor speed (rpm); None: the turbine's rated speed
SPEED = 1.0             # simulated seconds per wall-clock second (1 = real time)
PORT = 8765             # first port to try on this computer (the next free one is used)
OPEN_BROWSER = True     # open the page automatically

# published rated tip speeds, for comparison (m/s): IEA 15-MW 95 (Gaertner et al. 2020, Table 1-1,
# maximum tip speed); NREL 5-MW 80 (Jonkman et al. 2009, Table 1-1, rated tip speed)
PUBLISHED_TIP_SPEED = {"IEA15MW": 95.0, "NREL5MW": 80.0}

# ---------------------------------------------------------------------------
# 1. Build the turbine and report it
# ---------------------------------------------------------------------------
import math                                   # noqa: E402

from windviz import live                      # noqa: E402
from windviz.live import steps                # noqa: E402

# a PACKAGE of None is looked up: WINDPOWER_PATH, then local_packages.json beside this script
PACKAGE, where = steps.package_for(__file__, PACKAGE)

print("Step 01: a turbine to scale, turning at a constant speed (no physics yet).")
print("Windpower package: %s (%s)." % (PACKAGE or "none", where))
d, sc, caps, notes = live.build(TURBINE, PACKAGE)
R, B = sc["R_m"], d["B"]
print("Turbine: %s -- %d blades, rotor diameter %.1f m, hub height %.1f m, blade %.1f m long."
      % (d["title"], B, 2 * R, d["hub_height_m"], d["blade"]["z_m"][-1]))
print("Blade drawn from %d sections (%s), each its airfoil blended by thickness t/c."
      % (len(d["blade"]["s"]), ", ".join(sorted({a[1] for a in d["blade"]["airfoils"]}))))
for n in notes:
    print("Note:", n)
print("Unlocked: %s." % "; ".join(live.capabilities.label(k) for k in caps["on"]))

# ---------------------------------------------------------------------------
# 2. Kinematics at the chosen speed
# ---------------------------------------------------------------------------
rated = d["operation"].get("rated_rpm")
rpm = RPM if RPM is not None else (rated if rated else 70.0 / R * 30.0 / math.pi)
Om = rpm * math.pi / 30.0                     # rotor speed (rad/s)
pub = PUBLISHED_TIP_SPEED.get(d["name"]) if RPM is None else None
print("Rotor speed %.2f rpm%s: tip speed Omega R = %.1f m/s%s."
      % (rpm, " (rated)" if RPM is None and rated else "", Om * R,
         " (published %.0f m/s, %+.1f %%)" % (pub, 100 * (Om * R / pub - 1)) if pub else ""))
print("Rotor frequency 1P = %.3f Hz; blade passing %dP = %.3f Hz (a blade passes the tower every %.2f s)."
      % (Om / (2 * math.pi), B, B * Om / (2 * math.pi), 2 * math.pi / (B * Om) if Om > 0 else float("inf")))

# ---------------------------------------------------------------------------
# 3. Serve the live view
# ---------------------------------------------------------------------------
def ready(url):
    print("Live view at %s  (drag to orbit, scroll to zoom; Ctrl+C here to stop)." % url)


live.run(TURBINE, PACKAGE, rpm=rpm, speed=SPEED, port=PORT, open_browser=OPEN_BROWSER, ready=ready,
         steady=False)                         # keep step 01's constant speed even if C passes
print("Stopped.  Next: step 02 adds the steady operating point at a wind speed (needs family C; thrust needs T).")
