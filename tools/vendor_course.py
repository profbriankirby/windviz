"""
vendor_course.py -- (instructor tool) copy the course's simulation modules into windviz, so that
windviz can fly a student's controller in the course's turbine exactly as the design tool pages and
Gradescope do (docs/PLAN.md decision 6).

Method: copy turbine_courseware 3_support/src/courseware/{plant, plant_tower, simulation}.py into
src/windviz/course/, rewriting "from courseware import" / "from courseware." to the windviz copy, with
a header line naming the source.  Run it after the course's simulation code changes.
Outputs: src/windviz/course/*.py.  Usage: python tools/vendor_course.py.  Packages: standard library.
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
COURSEWARE = "../turbine_courseware"
MODULES = ["plant", "plant_tower", "simulation"]

# ---------------------------------------------------------------------------
# 1. Copy
# ---------------------------------------------------------------------------
from pathlib import Path   # noqa: E402

REPO = Path(__file__).resolve().parents[1]
SRC = (REPO / COURSEWARE / "3_support" / "src" / "courseware").resolve()
DST = REPO / "src" / "windviz" / "course"
DST.mkdir(exist_ok=True)
(DST / "__init__.py").write_text('"""windviz.course -- the course\'s simulation modules, vendored from turbine_courseware '
                                 '(tools/vendor_course.py): do not edit here."""\n', encoding="utf-8")
for m in MODULES:
    t = (SRC / ("%s.py" % m)).read_text(encoding="utf-8")
    t = t.replace("from courseware import", "from windviz.course import").replace("from courseware.", "from windviz.course.")
    (DST / ("%s.py" % m)).write_text("# VENDORED from turbine_courseware 3_support/src/courseware/%s.py by windviz "
                                    "tools/vendor_course.py: edit the source there, not here.\n" % m + t,
                                    encoding="utf-8", newline="\n")
print("Copied the course's %s into %s" % (", ".join(MODULES), DST))
