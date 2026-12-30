"""
test_levels.py -- the level scripts in windviz/levels and windviz.live.levels.

Checks (no server, no browser, no windpower package needed):
  - every level script's number is in windviz.live.levels.LEVELS, and every capability a level names
    exists in windviz.live.capabilities (so the modules that unlock it are well defined);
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

from windviz.live import capabilities, levels

LEVELS_DIR = Path(__file__).resolve().parents[2] / "levels"
SCRIPTS = sorted(LEVELS_DIR.glob("[0-9]*.py"))
# words that would mean instructor-only material leaked into the public levels
FORBIDDEN = ["student_packages", "make_student_package", "solutions", "turbine_dynamics",
             "turbine_courseware", "hostile", "Dropbox"]


def test_there_are_level_scripts():
    assert len(SCRIPTS) >= 9


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_level_is_known_and_its_capabilities_exist(script):
    n = levels.number(script)
    assert n in levels.LEVELS, "%s: level %s missing from windviz.live.levels.LEVELS" % (script.name, n)
    keys = {k for k, _l, _f, _b in capabilities.CAPABILITIES}
    for key in levels.LEVELS[n][1]:
        assert key in keys
    assert isinstance(levels.families(n), list)


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_script_ships_without_a_package_folder(script):
    text = script.read_text(encoding="utf-8")
    tree = ast.parse(text)
    values = [node.value for node in tree.body if isinstance(node, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == "PACKAGE" for t in node.targets)]
    assert values and isinstance(values[0], ast.Constant) and values[0].value is None
    assert "levels.package_for(__file__, PACKAGE)" in text


@pytest.mark.parametrize("path", SCRIPTS + [LEVELS_DIR / "README.md"], ids=lambda p: p.name)
def test_no_instructor_only_material(path):
    text = path.read_text(encoding="utf-8")
    for word in FORBIDDEN:
        assert word not in text, "%s names %r" % (path.name, word)


def test_families_come_from_capabilities():
    assert levels.families("08") == ["R"]
    assert levels.families("05") == ["T", "I", "J", "N"]
    assert levels.families("01") == ["B"]          # published turbine and constant speed need none


def test_package_lookup_order(tmp_path, monkeypatch):
    script = tmp_path / "05_blade_loads.py"
    script.write_text("", encoding="utf-8")
    monkeypatch.delenv("WINDPOWER_PATH", raising=False)
    assert levels.package_for(script) == (None, "none given")
    (tmp_path / "local_packages.json").write_text(json.dumps({"05": "C:/a", "06": "C:/b"}), encoding="utf-8")
    assert levels.package_for(script) == ("C:/a", "local_packages.json")
    monkeypatch.setenv("WINDPOWER_PATH", "C:/env")
    assert levels.package_for(script) == ("C:/env", "WINDPOWER_PATH")
    assert levels.package_for(script, "C:/given") == ("C:/given", "PACKAGE in the script")
    monkeypatch.delenv("WINDPOWER_PATH")
    (tmp_path / "local_packages.json").write_text("{not json", encoding="utf-8")
    folder, why = levels.package_for(script)
    assert folder is None and why.startswith("local_packages.json could not be read")
