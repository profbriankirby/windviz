# VENDORED from turbine_courseware 3_support/src/courseware/simulation.py by windviz tools/vendor_course.py: edit the source there, not here.
"""
courseware.simulation -- the capstone's (control H) simulation cases: run the student's
controller in the course's turbine (courseware.plant) through a case's wind, measure the run,
and score it against the reference controller in the same wind (3_support/docs/PLAN.md, control_H row:
user decisions 2026-12-13).

A simulation case (case["kind"] == "simulation") has
  inputs:   sheet, table ({"$package": ...}), U_rotor, U_nacelle (winds at every step, m/s),
            dt_s, Omega0_rad_s, pitch0_deg (null: start parked and feathered)
  outputs:  the reference controller's metrics (courseware.plant.metrics)
  gates:    margins of the safety gates (below)
The student's module provides controller_params(sheet, table) -> params (plain data) and
controller_step(state, meas, params) -> (commands, state).

Running it
  in-process (the practice page, the tests): the module's functions are called directly.
  isolated (Gradescope): the student's module runs in a child process as the unprivileged
    user (python runner.py --serve, courseware.runner.serve), which keeps its params and state; the plant runs here,
    in the grader's process, and exchanges one line of JSON per step with the child
    (measurements out, commands back), so the student's code never touches the plant or the
    expected values.

Scoring (fractions of the case's points)
  gates (any failure scores 0): the commands are finite numbers (the run completes); the peak
    rotor speed <= max(overspeed trip, reference peak + peak_margin) x Omega_ref; no more
    physical stops than the reference; the time turning above cut-out <= the reference's +
    turning_margin_s
  energy: E/E_ref >= full_at -> 1; linear down to 0 at zero_at (E_ref > 0); capped at 1
  pitch travel above travel_factor x the reference's: the fraction drops by travel_penalty
Units: SI.  Packages: numpy (courseware.plant).
"""

import contextlib
import io
import json
import os
import subprocess
import sys
import time

from windviz.course import plant as pl

GATES = {"peak_margin": 0.02, "turning_margin_s": 30.0, "full_at": 0.99, "zero_at": 0.95,
         "travel_factor": 2.0, "travel_penalty": 0.2}


# ---------------------------------------------------------------------------
# 1. Running a case
# ---------------------------------------------------------------------------
def _history_summary(h, every=20):
    """A thinned history for the practice page's figures (every 20th step: 1 s)."""
    keys = ("t_s", "U", "U_nacelle", "Omega", "pitch", "P_elec", "mode", "brake_on")
    return {k: h[k][::every] for k in keys}


def run_inprocess(mod, inputs, keep_history=False):
    """Reply for a simulation case with the student's module loaded here (module header)."""
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            if not hasattr(mod, "controller_params") or not hasattr(mod, "controller_step"):
                missing = "controller_params" if not hasattr(mod, "controller_params") \
                    else "controller_step"
                return {"ok": False, "code": "no_function", "details": {"function": missing}}
            params = mod.controller_params(inputs["sheet"], inputs["table"])
            h = pl.simulate(mod.controller_step, params, inputs["sheet"], inputs["table"],
                            inputs["U_rotor"], inputs["U_nacelle"], inputs["dt_s"],
                            inputs.get("Omega0_rad_s") or 0.0, inputs.get("pitch0_deg"))
    except Exception as err:                      # the student's code failed
        return {"ok": False, "code": "exception",
                "details": {"error": "%s: %s" % (type(err).__name__, err)},
                "stdout": out.getvalue()[-2000:]}
    reply = {"ok": True, "outputs": pl.metrics(h, inputs["sheet"]),
             "stdout": out.getvalue()[-2000:]}
    if keep_history:
        reply["history"] = _history_summary(h)
    return reply


def run_isolated(module_path, inputs, timeout_s=300.0, runas=None, runner=None, python=None):
    """Reply for a simulation case with the student's code in a child process (module
    header)."""
    cmd = [python or sys.executable, "-I", runner or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "runner.py"), "--serve"]
    if runas:
        cmd = ["runuser", "-u", runas, "--"] + cmd
    env = {"PATH": os.environ.get("PATH", ""), "HOME": "/tmp",
           "SYSTEMROOT": os.environ.get("SYSTEMROOT", "")}
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True, env=env,
                         cwd=os.path.dirname(module_path), bufsize=1)
    t0 = time.time()

    def ask(req):
        if time.time() - t0 > timeout_s:
            raise TimeoutError
        p.stdin.write(json.dumps(req) + "\n")
        p.stdin.flush()
        line = p.stdout.readline()
        if not line:
            raise RuntimeError(p.stderr.read()[-1500:])
        rep = json.loads(line)
        if not rep["ok"]:
            raise ValueError(rep["error"])
        return rep

    try:
        ask({"op": "load", "module": module_path, "sheet": inputs["sheet"],
             "table": inputs["table"]})

        def step(state, meas, params):
            return ask({"op": "step", "meas": meas})["cmd"], None
        h = pl.simulate(step, None, inputs["sheet"], inputs["table"], inputs["U_rotor"],
                        inputs["U_nacelle"], inputs["dt_s"], inputs.get("Omega0_rad_s") or 0.0,
                        inputs.get("pitch0_deg"))
        reply = {"ok": True, "outputs": pl.metrics(h, inputs["sheet"])}
    except TimeoutError:
        reply = {"ok": False, "code": "time_limit", "details": {"seconds": "%.0f" % timeout_s}}
    except ValueError as err:
        reply = {"ok": False, "code": "exception", "details": {"error": str(err)}}
    except Exception as err:                      # the child crashed
        reply = {"ok": False, "code": "crashed", "details": {}, "traceback": str(err)}
    finally:
        try:
            p.kill()
        except Exception:
            pass
    return reply


# ---------------------------------------------------------------------------
# 2. Scoring a run against the reference
# ---------------------------------------------------------------------------
def score(case, reply, sheet):
    """(fraction 0..1, lines of feedback) for a simulation case (module header); sheet: the
    case's turbine data sheet (resolved)."""
    if not reply.get("ok"):
        return 0.0, []
    g = dict(GATES, **(case.get("gates") or {}))
    m, ref = reply["outputs"], case["outputs"]
    trip = sheet["supervisor"]["overspeed_trip"]
    lines, ok = [], True
    peak_max = max(trip, ref["peak_speed_rel"] + g["peak_margin"])
    for good, text in (
            (m["peak_speed_rel"] <= peak_max,
             "peak rotor speed %.1f %% of rated (allowed %.1f %%; reference %.1f %%)"
             % (100 * m["peak_speed_rel"], 100 * peak_max, 100 * ref["peak_speed_rel"])),
            (m["n_stops"] <= ref["n_stops"],
             "stops %d (reference %d)" % (m["n_stops"], ref["n_stops"])),
            (m["t_above_cutout_turning_s"] <= ref["t_above_cutout_turning_s"]
             + g["turning_margin_s"],
             "turning above cut-out for %.0f s (reference %.0f s, allowed %.0f s more)"
             % (m["t_above_cutout_turning_s"], ref["t_above_cutout_turning_s"],
                g["turning_margin_s"]))):
        lines.append(("PASS  " if good else "FAIL  ") + text)
        ok = ok and good
    if not ok:
        lines.append("A safety check failed: 0 points for this case.")
        return 0.0, lines
    if ref["energy_J"] > 0:
        r = m["energy_J"] / ref["energy_J"]
        frac = min(1.0, max(0.0, (r - g["zero_at"]) / (g["full_at"] - g["zero_at"])))
        lines.append("energy %.4g MWh = %.1f %% of the reference (full points from %.0f %%, "
                     "none below %.0f %%)" % (m["energy_J"] / 3.6e9, 100 * r,
                                              100 * g["full_at"], 100 * g["zero_at"]))
    else:
        frac = 1.0
        lines.append("energy %.4g MWh (the reference makes none in this wind)"
                     % (m["energy_J"] / 3.6e9))
    if m["pitch_travel_deg"] > g["travel_factor"] * max(ref["pitch_travel_deg"], 1e-9):
        frac = max(0.0, frac - g["travel_penalty"])
        lines.append("pitch travel %.0f deg, more than %g x the reference's %.0f deg: -%.0f %%"
                     % (m["pitch_travel_deg"], g["travel_factor"], ref["pitch_travel_deg"],
                        100 * g["travel_penalty"]))
    else:
        lines.append("pitch travel %.0f deg (reference %.0f deg)"
                     % (m["pitch_travel_deg"], ref["pitch_travel_deg"]))
    return frac, lines
