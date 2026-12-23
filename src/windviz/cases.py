"""
windviz.cases -- the course's families and their visible test cases, shipped with windviz.

families.json (built by tools/freeze_cases.py from the courseware) lists, per course letter (A, B,
T, C ... AB): the assignment folder, its title, the file students write in their windpower folder,
its graded functions and its versions (e.g. control_F1, control_F2).  data/cases/<version>.json.gz
holds that version's visible cases, the same ones its design tool page runs.  A design assignment
(B, a blade.json) has instead its rules and airfoil shapes in data/designs/<version>.json.
Packages: standard library.
"""

import gzip
import json
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"


@lru_cache(maxsize=None)
def families():
    """{letter: {"folder", "title", "file", "functions", "versions": {name: title}}}, in course order."""
    return json.loads((DATA / "families.json").read_text(encoding="utf-8"))


@lru_cache(maxsize=64)
def visible(version):
    """The visible cases of one version (list of case dicts)."""
    p = DATA / "cases" / ("%s.json.gz" % version)
    return json.loads(gzip.decompress(p.read_bytes()).decode("utf-8"))


@lru_cache(maxsize=8)
def design(version):
    """A design assignment's rules, turbine and airfoil shapes (dict)."""
    return json.loads((DATA / "designs" / ("%s.json" % version)).read_text(encoding="utf-8"))


def letter_of(version):
    """The course letter of a version name (control_F2 -> F, aero_tables_T1 -> T)."""
    for k, f in families().items():
        if version in f["versions"]:
            return k
    raise KeyError("no course version named %s" % version)
