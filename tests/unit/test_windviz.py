"""
Tests of windviz's core: the comparison rule, finding and loading a windpower package, the unlocking
of a family from its cases, the level logic, the rotor drawing's geometry, and the mode shapes
against the exact cantilever.  They use small synthetic data and a tiny windpower package written
into a temporary folder (no course answers: this repository is public).
Each test appends a line to tests/reports/windviz.txt (human-readable record).
"""

import json
from pathlib import Path

import numpy as np
import pytest

from windviz import cases, grading, registry, student, unlock
from windviz.views import modes, rotor

REPORT = Path(__file__).resolve().parents[1] / "reports" / "windviz.txt"


def record(line):
    REPORT.parent.mkdir(exist_ok=True)
    with REPORT.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


# ---------------------------------------------------------------------------
# 1. Comparison and calling
# ---------------------------------------------------------------------------
def test_compare_rule():
    tol = {"rtol": 1e-3, "atol": 0.0}
    assert grading.compare_output([1.0, 2.0], [1.0005, 2.001], tol)
    assert not grading.compare_output([1.0, 2.1], [1.0, 2.0], tol)
    assert not grading.compare_output([1.0], [1.0, 2.0], tol)              # wrong shape
    assert grading.compare_output([[1.0], [2.0]], [1.0, 2.0], tol)         # same values, other shape
    assert grading.compare_output(float("nan"), float("nan"), tol)
    record("compare: isclose rule, shapes and NaN as the course grader")


def test_map_outputs_tuple_and_dict():
    assert grading.map_outputs((1, np.array([2.0])), ["a", "b"]) == {"a": 1, "b": [2.0]}
    assert grading.map_outputs({"a": np.float64(3)}, ["a"]) == {"a": 3.0}
    with pytest.raises(ValueError):
        grading.map_outputs((1, 2, 3), ["a", "b"])


# ---------------------------------------------------------------------------
# 2. A tiny package and the unlocking
# ---------------------------------------------------------------------------
@pytest.fixture
def package(tmp_path):
    pkg = tmp_path / "work" / "windpower"
    pkg.mkdir(parents=True)
    (pkg / "__init__.py").write_text("", encoding="utf-8")
    (pkg / "toy.py").write_text("def double(x):\n    return {'y': [2 * v for v in x]}\n", encoding="utf-8")
    return pkg


def test_find_and_load(package, monkeypatch):
    monkeypatch.chdir(package.parent)
    assert student.find() == package
    assert student.find(str(package.parent)) == package
    mod = student.load(package, "toy.py")
    assert mod.double([1, 2])["y"] == [2, 4]
    assert student.load(package, "missing.py") is None


def test_check_family_with_toy_cases(package, monkeypatch):
    """A family whose cases double a list: passes with the right code, fails with a wrong one."""
    fam = {"Q9": {"folder": "toy", "title": "Toy", "file": "toy.py", "functions": ["double"],
                  "versions": {"toy_Q9": "Toy"}}}
    case = {"name": "double: three values", "function": "double", "inputs": {"x": [1.0, 2.0, 3.0]},
            "output_names": ["y"], "outputs": {"y": [2.0, 4.0, 6.0]}, "tolerances": {"y": {"rtol": 1e-9, "atol": 0}}}
    monkeypatch.setattr(cases, "families", lambda: fam)
    monkeypatch.setattr(cases, "visible", lambda v: [case])
    r = unlock.check_family(package, "Q9")
    assert r["passed"] == "toy_Q9"
    (package / "toy.py").write_text("def double(x):\n    return {'y': [3 * v for v in x]}\n", encoding="utf-8")
    r = unlock.check_family(package, "Q9")
    assert r["passed"] is None and "wrong y" in r["message"]
    record("unlock: toy family passes, then fails after a wrong edit (%s)" % r["message"])


def test_levels():
    passed = {"M", "N"}
    assert registry.unlocked_level("modes", passed) == 1
    assert registry.next_level("modes", passed) == (2, ["O"])
    assert registry.unlocked_level("farm", set()) == -1


def test_shipped_data_consistent():
    fams = cases.families()
    assert list(fams)[:3] == ["A", "B", "T"]
    for k, f in fams.items():
        for v in f["versions"]:
            if f["file"].endswith(".json"):
                assert "rules" in cases.design(v)["design"]
            else:
                cs = cases.visible(v)
                assert cs and all(c["function"] in f["functions"] or c.get("kind") == "simulation" for c in cs)


# ---------------------------------------------------------------------------
# 3. Drawing geometry and physics
# ---------------------------------------------------------------------------
def test_rotor_pieces_cover_every_blade():
    r = np.linspace(1.0, 10.0, 8)
    blade = {"r_m": r, "chord_m": np.full(8, 0.8), "twist_deg": np.linspace(20, 0, 8),
             "shapes": [rotor.naca4412()] * 8, "B": 3}
    p = rotor.pieces(blade["r_m"], blade["chord_m"], blade["twist_deg"], blade["shapes"], 3, 0.0)
    assert len(p) == 3 * 7 * 2                                  # blades x slabs x (leading, trailing) halves
    depths = [q[0] for q in p]
    assert depths == sorted(depths)                              # far to near
    tips = max(np.hypot(*q[1].T).max() for q in p)
    assert abs(tips - 10.0) < 0.5


def test_resample_naca_closed():
    sh = rotor.naca4412()
    assert sh.shape == (2 * rotor.N_SEC, 2)
    assert abs(sh[0, 0]) < 1e-12 and abs(sh[rotor.N_SEC - 1, 0] - 1) < 1e-12


def test_cantilever_frequencies_exact():
    """Uniform cantilever: f_n = (beta_n L)^2 / (2 pi L^2) sqrt(EI / m), beta_1 L = 1.8751,
    beta_2 L = 4.6941 (Blevins 1979, table 8-1)."""
    EI, m, L = 2.0e9, 500.0, 80.0
    _, shapes, f = modes.beam_shapes(modes.eb_formula, [0, L], [EI, EI], [m, m], 20, 2)
    exact = np.array([1.8751, 4.6941]) ** 2 / (2 * np.pi * L ** 2) * np.sqrt(EI / m)
    err = f / exact - 1
    record("cantilever: f = %s Hz against exact %s Hz (%s)" % (np.round(f, 4), np.round(exact, 4), np.round(err, 6)))
    assert np.all(np.abs(err) < 1e-4)
    assert abs(np.max(np.abs(shapes[0])) - 1) < 1e-12 and shapes[0][0] == 0


def test_cache_written(package, monkeypatch):
    fam = {"Q9": {"folder": "toy", "title": "Toy", "file": "toy.py", "functions": ["double"], "versions": {"toy_Q9": "Toy"}}}
    case = {"name": "d", "function": "double", "inputs": {"x": [1.0]}, "output_names": ["y"], "outputs": {"y": [2.0]}}
    monkeypatch.setattr(cases, "families", lambda: fam)
    monkeypatch.setattr(cases, "visible", lambda v: [case])
    monkeypatch.setattr(unlock, "fingerprint", lambda p: "fixed")
    st = unlock.status(package)
    assert st["Q9"]["passed"] == "toy_Q9"
    saved = json.loads((package / unlock.CACHE).read_text(encoding="utf-8"))
    assert saved["fingerprint"] == "fixed" and "Q9:" in saved["families"]
