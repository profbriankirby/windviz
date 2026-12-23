"""
windviz.simulate -- fly YOUR controller (family H) in the course's turbine, as the design tool page
and Gradescope do: the course's plant (windviz.course.plant, a rigid rotor on its coefficient table
with pitch actuators, generator and brake) calls your controller_step every 0.05 s with the
measurements and applies your commands.

check(): every simulation case of a version, scored as the grader scores it (safety gates, then
energy against the reference controller's in the same wind; windviz.course.simulation.score); the
family passes when every case earns full marks.
run(): one run with the history (time, wind, rotor speed, pitch, power, supervisor mode, brake) for
the dashboard view.
Packages: numpy (through windviz.course).
"""

from windviz import cases, grading, student


def _module(package_dir, letter="H"):
    return student.load(package_dir, cases.families()[letter]["file"])


def check(package_dir, version):
    """(passed, message) of the simulation cases of version (module header)."""
    from windviz.course import simulation
    try:
        mod = _module(package_dir)
    except Exception as err:
        return False, "controller.py does not import: %s: %s" % (type(err).__name__, err)
    cs = [c for c in cases.visible(version) if c.get("kind") == "simulation"]
    if not cs:
        return False, "%s has no cases windviz can run" % version
    for c in cs:
        inp = grading.resolve_inputs(c["inputs"], mod)
        reply = simulation.run_inprocess(mod, inp)
        frac, lines = simulation.score(c, reply, inp["sheet"])
        if frac < 0.999:
            why = reply.get("details", {}).get("error") or "; ".join(l for l in lines if l.startswith("FAIL")) \
                or (lines[-1] if lines else "")
            return False, "the closed-loop case %s scores %.0f %%: %s" % (c["name"], 100 * frac, why)
    return True, "all %d closed-loop cases of %s earn full marks" % (len(cs), version)


def run(package_dir, version, case_index=0, reference=False):
    """(case, history dict of lists) of one simulation case with the student's controller."""
    from windviz.course import plant
    mod = _module(package_dir)
    cs = [c for c in cases.visible(version) if c.get("kind") == "simulation"]
    c = cs[case_index]
    inp = grading.resolve_inputs(c["inputs"], mod)
    params = mod.controller_params(inp["sheet"], inp["table"])
    h = plant.simulate(mod.controller_step, params, inp["sheet"], inp["table"], inp["U_rotor"], inp["U_nacelle"],
                       inp["dt_s"], inp.get("Omega0_rad_s") or 0.0, inp.get("pitch0_deg"))
    return c, inp, h
