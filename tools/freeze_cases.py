"""
freeze_cases.py -- (instructor tool) copy the visible test cases of every course assignment from the
courseware into windviz, gzipped, with a table of the families: what file each asks students to
write, its graded functions and its versions.  windviz's unlocking runs the student's functions on
these cases (docs/PLAN.md decision 4).

Method: for each assignment folder in courseware.layout.ASSIGNMENTS (course order), each version
name (a family: its settings' name_pattern with each variant key; a single assignment: the folder
name), read <assignment dir>/<version>/cases/visible.json (courseware.authoring.files) and write
src/windviz/data/cases/<version>.json.gz; the family table goes to src/windviz/data/families.json.
Inputs: SCRIPTS/turbine_courseware (built: its visible cases must exist).
Outputs: src/windviz/data/cases/*.json.gz, src/windviz/data/families.json, and for a design
assignment (B) its rules and airfoil shapes: src/windviz/data/designs/<version>.json (from its site page).
Usage: python tools/freeze_cases.py        Packages: standard library, pyyaml (courseware).
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
COURSEWARE = "../turbine_courseware"       # relative to this repository

# ---------------------------------------------------------------------------
# 1. Set-up
# ---------------------------------------------------------------------------
import gzip                                                   # noqa: E402
import json                                                   # noqa: E402
import sys                                                    # noqa: E402
from pathlib import Path                                      # noqa: E402

REPO = Path(__file__).resolve().parents[1]
SUP = (REPO / COURSEWARE / "3_support").resolve()
sys.path.insert(0, str(SUP / "src"))
from courseware import layout                                 # noqa: E402
from courseware.authoring import files, load_assignment       # noqa: E402

DATA = REPO / "src" / "windviz" / "data"
(DATA / "cases").mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------------------
# 2. Every family and version
# ---------------------------------------------------------------------------
table, total, n = {}, 0, 0
for folder, (prefix, kind) in layout.ASSIGNMENTS.items():
    letter = prefix.split("_")[1]
    import yaml                                               # noqa: E402  (courseware dependency)
    cfg = yaml.safe_load(layout.settings_file(folder).read_text(encoding="utf-8"))
    if kind == "family":
        names = [cfg["name_pattern"].format(key=k) for k in cfg["variants"]]
    else:
        names = [folder]
    entry = {"folder": folder, "title": cfg.get("latex", {}).get("header", {}).get("title", folder),
             "file": cfg.get("submission_file", cfg.get("design_file", "")),
             "functions": list((cfg.get("interface") or {}).keys()), "versions": {}}
    for name in names:
        if entry["file"].endswith(".json"):              # a design assignment (B): its rules and airfoils
            d = SUP / "site" / name / "design.json"
            if d.exists():
                (DATA / "designs").mkdir(exist_ok=True)
                (DATA / "designs" / ("%s.json" % name)).write_bytes(d.read_bytes())
                entry["versions"][name] = load_assignment(name).get("title", name)
                n += 1
            continue
        src = files(name)["dir"] / "cases" / "visible.json"
        if not src.exists():
            print("  missing %s (build it in the courseware first)" % src)
            continue
        raw = src.read_bytes()
        out = DATA / "cases" / ("%s.json.gz" % name)
        out.write_bytes(gzip.compress(raw, 9, mtime=0))       # mtime 0: the same input gives the same bytes
        entry["versions"][name] = load_assignment(name).get("title", name)
        total += out.stat().st_size
        n += 1
    table[letter] = entry
(DATA / "families.json").write_text(json.dumps(table, indent=1), encoding="utf-8")
print("Froze the visible cases of %d versions in %d families (%.1f MB gzipped) into %s"
      % (n, len(table), total / 1e6, DATA / "cases"))
print("Wrote", DATA / "families.json")
