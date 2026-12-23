"""
windviz.grading -- run one of your functions on a test case and compare its outputs with the
expected ones, exactly as the course's design tool pages and Gradescope do.

Rule (the same as numpy.isclose, per entry):  |actual - expected| <= atol + rtol |expected|,
with atol and rtol given per output in the case's "tolerances" (default rtol 1e-6, atol 0).  An
output passes when it has the expected shape, holds no NaN where the expected value is finite,
and every entry satisfies the rule.  A case passes when every output passes.

Inputs written {"$package": "<path>"} in a case name a data file of the course's windpower package
(e.g. a rotor's coefficient table); they are read from YOUR windpower folder, where the course's
given files live.

Source: vendored from turbine_courseware 3_support/src/courseware/compare.py and runner.py (the
course's own grader), trimmed to what windviz needs.  Packages: numpy.
"""

import contextlib
import io
import json
import os

import numpy as np

DEFAULT_TOL = {"rtol": 1e-6, "atol": 0.0}


# ---------------------------------------------------------------------------
# 1. Comparing outputs
# ---------------------------------------------------------------------------
def _array(x):
    """A float array of x, or None when x is not numeric (strings, ragged lists)."""
    try:
        return np.asarray(x, dtype=float)
    except (TypeError, ValueError):
        return None


def compare_output(actual, expected, tol=None):
    """True when one output matches (module header)."""
    t = dict(DEFAULT_TOL, **(tol or {}))
    e = _array(expected)
    if e is None:                                   # a text output: exact compare
        return actual == expected
    if actual is None:
        return False
    a = _array(actual)
    if a is None:
        return False
    if a.shape != e.shape:
        if a.size != e.size:
            return False
        a = a.reshape(e.shape)                      # e.g. (n, 1) against (n,): the values count
    allow = t["atol"] + t["rtol"] * np.abs(e)
    bad = ~(np.abs(a - e) <= allow)                 # NaN in a counts as bad
    bad &= ~(np.isnan(e) & np.isnan(a))             # NaN expected and NaN given: fine
    return not bad.any()


# ---------------------------------------------------------------------------
# 2. Calling the function
# ---------------------------------------------------------------------------
def _jsonable(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    return x


def map_outputs(value, names):
    """The returned value as a dict output name -> value: a dict as it is, a single value for a
    single output, or a tuple in the order of the names."""
    if isinstance(value, dict):
        return {n: _jsonable(value.get(n)) for n in names}
    if len(names) == 1:
        return {names[0]: _jsonable(value)}
    if isinstance(value, (tuple, list)) and len(value) == len(names):
        return {n: _jsonable(v) for n, v in zip(names, value)}
    raise ValueError("returned %s, expected a dict with %s" % (type(value).__name__, ", ".join(names)))


def resolve_inputs(inputs, module):
    """Inputs with each {"$package": "<path>"} replaced by that JSON file of the windpower package
    the module belongs to (at any depth)."""
    base = os.path.dirname(os.path.abspath(getattr(module, "__file__", "") or "."))

    def res(v):
        if isinstance(v, dict) and set(v) == {"$package"}:
            with open(os.path.join(base, v["$package"]), encoding="utf-8") as fh:
                return json.load(fh)
        if isinstance(v, dict):
            return {k: res(x) for k, x in v.items()}
        return v
    return {k: res(v) for k, v in inputs.items()}


def call(module, function, inputs, output_names=None):
    """(ok, outputs or error text): module.function(**inputs), its printing silenced."""
    try:
        f = getattr(module, function, None)
        if f is None:
            return False, "no function %s" % function
        with contextlib.redirect_stdout(io.StringIO()):
            out = f(**resolve_inputs(inputs, module))
        return True, (map_outputs(out, output_names) if output_names else _jsonable(out))
    except Exception as err:                       # the student's error, reported to them
        return False, "%s: %s" % (type(err).__name__, err)


def run_case(module, case):
    """(passed, message) of one case (module header)."""
    ok, out = call(module, case["function"], case["inputs"], case["output_names"])
    if not ok:
        return False, out
    bad = [n for n in case["output_names"]
           if not compare_output(out.get(n), case["outputs"][n], case.get("tolerances", {}).get(n))]
    return (not bad), ("" if not bad else "wrong %s" % ", ".join(bad))
