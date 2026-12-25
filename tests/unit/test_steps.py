"""
test_steps.py -- the build-up step scripts in windviz/steps and windviz.live.steps.

Checks (no server, no browser, no windpower package needed):
  - every step script's number is in windviz.live.steps.STEPS, and every capability a step names
    exists in windviz.live.capabilities (so the families that unlock it are well defined);
  - every script ships with PACKAGE = None and calls the package lookup (no folder of anyone's
    computer in the public repository);
  - no script or README names instructor-only material (the course's solutions, the student-package
    builder, the instructor repositories);
  - package_for: PACKAGE first, then WINDPOWER_PATH, then local_packages.json, else none.
The scripts are parsed (ast), never run: running one starts the live server.
Packages: pytest.
"""
import ast
import json
from pathlib import Path

import pytest

from windviz.live import capabilities, steps

STEPS_DIR = Path(__file__).resolve().parents[2] / "steps"
SCRIPTS = sorted(STEPS_DIR.glob("[0-9]*.py"))
# words that would mean instructor-only material leaked into the public steps
FORBIDDEN = ["student_packages", "make_student_package", "solutions", "turbine_dynamics",
             "turbine_courseware", "hostile", "Dropbox"]


def test_there_are_step_scripts():
    assert len(SCRIPTS) >= 9


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_step_is_known_and_its_capabilities_exist(script):
    n = steps.number(script)
    assert n in steps.STEPS, "%s: step %s missing from windviz.live.steps.STEPS" % (script.name, n)
    keys = {k for k, _l, _f, _b in capabilities.CAPABILITIES}
    for key in steps.STEPS[n][1]:
        assert key in keys
    assert isinstance(steps.families(n), list)


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_script_ships_without_a_package_folder(script):
    text = script.read_text(encoding="utf-8")
    tree = ast.parse(text)
    values = [node.value for node in tree.body if isinstance(node, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == "PACKAGE" for t in node.targets)]
    assert values and isinstance(values[0], ast.Constant) and values[0].value is None
    assert "steps.package_for(__file__, PACKAGE)" in text


@pytest.mark.parametrize("path", SCRIPTS + [STEPS_DIR / "README.md"], ids=lambda p: p.name)
def test_no_instructor_only_material(path):
    text = path.read_text(encoding="utf-8")
    for word in FORBIDDEN:
        assert word not in text, "%s names %r" % (path.name, word)


def test_families_come_from_capabilities():
    assert steps.families("08") == ["R"]
    assert steps.families("05") == ["T", "I", "J", "N"]
    assert steps.families("01") == ["B"]          # published turbine and constant speed need none


def test_package_lookup_order(tmp_path, monkeypatch):
    script = tmp_path / "05_blade_loads.py"
    script.write_text("", encoding="utf-8")
    monkeypatch.delenv("WINDPOWER_PATH", raising=False)
    assert steps.package_for(script) == (None, "none given")
    (tmp_path / "local_packages.json").write_text(json.dumps({"05": "C:/a", "06": "C:/b"}), encoding="utf-8")
    assert steps.package_for(script) == ("C:/a", "local_packages.json")
    monkeypatch.setenv("WINDPOWER_PATH", "C:/env")
    assert steps.package_for(script) == ("C:/env", "WINDPOWER_PATH")
    assert steps.package_for(script, "C:/given") == ("C:/given", "PACKAGE in the script")
    monkeypatch.delenv("WINDPOWER_PATH")
    (tmp_path / "local_packages.json").write_text("{not json", encoding="utf-8")
    folder, why = steps.package_for(script)
    assert folder is None and why.startswith("local_packages.json could not be read")
