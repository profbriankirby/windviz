"""
windviz.live.steps -- the build-up steps (windviz/steps/NN_*.py): what each adds, and where it
finds your windpower package.

Each script in windviz/steps adds one layer to the live view.  A step is named by the number at the
start of its file name ("05" for 05_blade_loads.py, "07b" for 07b_turbine_vibrating.py).  STEPS
lists, for each step, its title and the live-view CAPABILITIES it brings (windviz.live.capabilities);
the course families that unlock a step are read from those capabilities, so they are written down
in one place only.

Where a step finds your windpower package (package_for), in this order:
  1. PACKAGE at the top of the script, if you set it;
  2. the environment variable WINDPOWER_PATH (as windviz.student.find);
  3. a file local_packages.json beside the script: {"05": "C:/path/to/folder", ...}, one folder
     per step (useful when you keep a copy of your package per stage; this file is yours, it is
     not part of windviz and git ignores it);
  4. otherwise none: the step still runs and shows what needs no homework.
Packages: standard library.
"""
import json
import os
from pathlib import Path

from windviz.live import capabilities

# ---------------------------------------------------------------------------
# 1. The steps: number -> (title, capability keys it adds)
# ---------------------------------------------------------------------------
STEPS = {
    "01": ("the turbine to scale, turning", ["published_turbine", "constant_speed", "your_rotor"]),
    "02": ("the steady operating point", ["steady_point", "rotor_thrust"]),
    "03": ("your torque law in turbulence", ["torque_control"]),
    "04": ("start-up, running and shut-down", ["start_stop"]),
    "05": ("blade loads", ["blade_loads"]),
    "06": ("drivetrain and tower loads", ["support_loads"]),
    "07": ("the Campbell diagram", ["campbell_tower", "campbell_blades"]),
    "07b": ("the turbine vibrating", ["dynamics"]),
    "08": ("active tower damping", ["tower_damping"]),
    "09": ("yaw control", ["yaw"]),
    "09b": ("individual pitch control", ["ipc"]),
    "10": ("fatigue and cost", ["fatigue_cost"]),
    "11": ("a day hour by hour", ["time_lapse"]),
}


# ---------------------------------------------------------------------------
# 2. Lookups
# ---------------------------------------------------------------------------
def number(script):
    """The step number of a step script ("05" for .../05_blade_loads.py)."""
    return Path(script).stem.split("_", 1)[0]


def families(step):
    """The course families whose functions step `step` uses (sorted as in the course: A, B, T, C...)."""
    table = {key: fams for key, _label, fams, _built in capabilities.CAPABILITIES}
    out = []
    for key in STEPS[step][1]:
        for f in table[key]:
            if f not in out:
                out.append(f)
    return out


def package_for(script, package=None):
    """(folder or None, where it came from) for the step script `script`; see the module header.
    A folder that does not exist is still returned: windviz.live.build then says it found no
    package there and falls back to what needs no homework."""
    if package is not None:
        return package, "PACKAGE in the script"
    if os.environ.get("WINDPOWER_PATH"):
        return os.environ["WINDPOWER_PATH"], "WINDPOWER_PATH"
    local = Path(script).resolve().parent / "local_packages.json"
    if local.exists():
        try:
            table = json.loads(local.read_text(encoding="utf-8"))
        except ValueError as e:
            return None, "local_packages.json could not be read (%s)" % e
        if table.get(number(script)):
            return table[number(script)], "local_packages.json"
    return None, "none given"
