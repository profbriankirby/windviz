"""
windviz.live.capabilities -- what the live view can show with the functions you have written.

Each CAPABILITY names the course modules whose functions it uses.  The live view includes only the
capabilities whose modules pass on their visible cases (windviz.unlock, the same test the design
tool pages run), and lists the next few it could unlock.  A capability with no modules is always
on.  With no windpower folder at all, only those are on -- the view still runs.

Levels add capabilities here as they are built; planned ones are listed with built=False
so the page can say what comes next.
Packages: standard library.
"""

CAPABILITIES = [
    # key, label, families, built
    ("published_turbine", "a published turbine to scale (NREL 5-MW, IEA 15-MW)", [], True),
    ("constant_speed", "the rotor turning at a speed you set", [], True),
    ("your_rotor", "your own blade (blade.json) on the rotor", ["B"], True),
    ("steady_point", "the steady operating point at a wind speed you set: your schedule's Omega, pitch, Cp, power", ["C"], True),
    ("rotor_thrust", "C_T and the rotor thrust at that point from your performance tables", ["C", "T"], True),
    ("torque_control", "your torque law flying the rotor in turbulence, power out (pitch: your C schedule as a stand-in)", ["C", "E"], True),
    ("start_stop", "start-up and shut-down: your whole controller (torque, pitch, supervisor) in the course plant", ["E", "F", "G", "H"], True),
    ("blade_loads", "blade loads, quasi-static: your BEM's loads along the span, your bending moment, cap strain, "
                    "the blades drawn bent, tip-tower clearance, a running DEL, the blade's frequencies", ["T", "I", "J", "N"], True),
    ("support_loads", "drivetrain and tower loads, quasi-static: your bearing moment, main-shaft stress, gearbox torques, "
                      "tower-top moments, the tower's bending, buckling utilization and deflection, its frequencies", ["K", "L", "M"], True),
    ("campbell_tower", "the Campbell diagram's tower lines: your support structure's fore-aft and side-side "
                       "frequencies with its foundation, and the soft-stiff window", ["M", "O"], True),
    ("campbell_blades", "the Campbell diagram's blade lines: your rotating blade's flap and edge frequencies against "
                        "rotor speed, the whirl of the rotor on its mount (Coleman), the crossings with 1P, 3P, 6P, 9P",
     ["N", "P"], True),
    ("dynamics", "the turbine vibrating: tower and blade modes in time (your Newmark), imbalance (ice/snow), "
                 "pitch error, the load lost passing the tower; the flexible tower's dynamic amplification",
     ["M", "N", "O", "P", "Q"], True),
    ("tower_damping", "active tower damping: your fore-aft (pitch) and side-side (generator torque) dampers and "
                      "the notch on the rotor speed, beside an undamped twin of the turbine", ["R"], True),
    ("yaw", "yaw control: the wind direction turning, your industrial or PI yaw controller turning the nacelle, "
            "the power lost to yaw error (your cos^p fit), your running yaw score", ["U"], True),
    ("ipc", "individual pitch control: wind shear over the rotor, each blade's root moment, your Coleman "
            "transforms and IPC controller pitching each blade", ["S"], True),
    ("fatigue_life", "the running fatigue life: your rainflow DELs of the tower base and blade root, the weld's "
                     "damage rate against the design life (Miner), the design life used, a projection from the "
                     "wind bins visited", ["I", "Q"], True),
    ("cost", "the cost of energy: your turbine cost, annual energy and LCOE, the energy made and its worth, "
             "the fatigue cost per MWh", ["AA"], True),
    ("time_lapse", "a historical day of SCADA data at steady state: a real farm's winds and directions through your module-V "
                   "functions, the Senvion turbine at your module-C operating point, its measured nacelle and power",
     ["V", "C"], True),
    ("farm_wakes", "the farm's wakes on a historical day of SCADA data: the whole farm by your farm_flow and wake models, the wind "
                   "field on a grid, every turbine beside its SCADA, the farm in 3D", ["V", "C", "X", "Y"], True),
]


def detect(package_dir=None, fresh=False):
    """{"passed": [letters], "versions": {letter: version}, "why": {letter: why it fails}, "on": [keys], "next": [[key, label, missing letters]], "message"}.
    Never raises: with no package, or a package that cannot be checked, only the capabilities that
    need no module are on, and "message" says why."""
    passed, msg, versions, why = set(), "", {}, {}
    # only the modules of BUILT capabilities are checked (checking runs your code on every
    # visible case, and module H flies whole-turbine simulations: worth it only when it matters)
    needed = sorted({f for _, _, fams, built in CAPABILITIES if built for f in fams})
    if package_dir is not None:
        try:
            from windviz import cases, unlock
            known = [k for k in needed if k in cases.families()]
            st = unlock.status(package_dir, letters=known, fresh=fresh)
            passed = {k for k, r in st.items() if r.get("passed")}
            versions = {k: r["passed"] for k, r in st.items() if r.get("passed")}
            why = {k: r.get("message", "") for k, r in st.items() if not r.get("passed")}
        except Exception as e:                      # a broken package must not stop the view
            msg = "could not check your windpower folder (%s: %s); showing what needs no module" % (
                type(e).__name__, e)
    else:
        msg = "no windpower folder given: showing what needs no module"
    on = [k for k, _, fams, built in CAPABILITIES if built and set(fams) <= passed]
    nxt = [[k, lab, sorted(set(fams) - passed)] for k, lab, fams, built in CAPABILITIES
           if k not in on][:4]
    return {"passed": sorted(passed), "versions": versions, "on": on, "next": nxt, "message": msg, "why": why,
            "all": [[k, lab] for k, lab, _, _ in CAPABILITIES]}


def label(key):
    return next(lab for k, lab, _, _ in CAPABILITIES if k == key)
