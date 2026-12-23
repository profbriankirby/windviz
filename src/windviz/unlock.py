"""
windviz.unlock -- which of your homework families pass, and so which views you can draw.

A family passes when the module it asks for (e.g. windpower/pitch_control.py for control F) gives
the expected outputs on EVERY visible case of one of its versions -- the cases of its design tool
page.  You may name your version (--version F2); otherwise windviz tries each version and keeps the
one that passes.  A design assignment (B, windpower/blade.json) passes when the file meets one
version's rules (number of sections, chord, twist and tip-speed-ratio ranges, airfoils).
Cases that run a whole-turbine simulation (kind "simulation", family H's closed loop) are not run
here; the family's other cases decide.

Results are cached in <your windpower folder>/.windviz_cache.json, keyed by a fingerprint of the
package's files: change any file and the families are checked again.
Packages: standard library (numpy through the grading module).
"""

import hashlib
import json
from pathlib import Path

from windviz import cases, grading, student

CACHE = ".windviz_cache.json"


def fingerprint(package_dir):
    """SHA-256 of every .py and .json file of the package (names and contents)."""
    from windviz import __version__
    h = hashlib.sha256(__version__.encode())          # a new windviz checks everything again
    h.update((cases.DATA / "families.json").read_bytes())   # and so do new course cases
    for p in sorted(Path(package_dir).rglob("*")):
        if p.suffix in (".py", ".json") and "__pycache__" not in p.parts and p.name != CACHE:
            h.update(str(p.relative_to(package_dir)).encode())
            h.update(p.read_bytes())
    return h.hexdigest()


def _check_design(package_dir, fam, versions):
    """(passed version or None, message) for a design file such as blade.json."""
    p = Path(package_dir) / fam["file"]
    if not p.exists():
        return None, "no %s yet" % fam["file"]
    try:
        d = json.loads(p.read_text(encoding="utf-8"))
    except ValueError as err:
        return None, "%s is not valid JSON (%s)" % (fam["file"], err)
    why = ""
    for v in versions:
        rules = cases.design(v)["design"]["rules"]
        n = len(d.get("r_m", []))
        lo, hi = rules["n_sections"]
        problems = []
        if not lo <= n <= hi:
            problems.append("%d sections (allowed %d-%d)" % (n, lo, hi))
        for key, name in (("chord_m", "chord"), ("twist_deg", "twist")):
            a, b = rules[key]
            if any(not a <= x <= b for x in d.get(key, [])) or len(d.get(key, [])) != n:
                problems.append("%s outside %g-%g or not one per section" % (name, a, b))
        if any(f not in rules["airfoils"] for f in d.get("airfoil", [])):
            problems.append("airfoils other than %s" % ", ".join(rules["airfoils"]))
        if not problems:
            return v, "meets the rules of %s" % v
        why = "; ".join(problems)
    return None, why


def check_family(package_dir, letter, version=None):
    """{"passed": version or None, "message": text, "n_cases": n} for one family."""
    fam = cases.families()[letter]
    versions = [version] if version else list(fam["versions"])
    if fam["file"].endswith(".json"):
        v, msg = _check_design(package_dir, fam, versions)
        return {"passed": v, "message": msg, "n_cases": 0}
    if not (Path(package_dir) / fam["file"]).exists():
        return {"passed": None, "message": "no %s yet" % fam["file"], "n_cases": 0}
    try:
        mod = student.load(package_dir, fam["file"])
    except Exception as err:                         # a syntax error etc. in the student's file
        return {"passed": None, "message": "%s does not import: %s: %s" % (fam["file"], type(err).__name__, err),
                "n_cases": 0}
    best = (-1, None, "")
    for v in versions:
        cs = [c for c in cases.visible(v) if c.get("kind") != "simulation"]
        if not cs:                                    # only whole-turbine simulations (family H)
            from windviz import simulate
            ok, msg = simulate.check(package_dir, v)
            if ok:
                return {"passed": v, "message": msg, "n_cases": 0}
            best = (0, v, msg) if best[0] < 0 else best
            continue
        results = [grading.run_case(mod, c) for c in cs]
        n_ok = sum(ok for ok, _ in results)
        if n_ok == len(cs):
            return {"passed": v, "message": "all %d visible cases of %s pass" % (len(cs), v), "n_cases": len(cs)}
        if n_ok > best[0]:
            first = next((c["name"], m) for c, (ok, m) in zip(cs, results) if not ok)
            best = (n_ok, v, "%d of %d cases of %s pass; first failure: %s (%s)" % (n_ok, len(cs), v, first[0], first[1]))
    return {"passed": None, "message": best[2], "n_cases": 0}


def status(package_dir, versions=None, letters=None, fresh=False):
    """{letter: check_family result} for the families asked (default all), cached (module header)."""
    package_dir = Path(package_dir)
    versions = versions or {}
    fp = fingerprint(package_dir)
    cpath = package_dir / CACHE
    try:
        cache = json.loads(cpath.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        cache = {}
    if fresh or cache.get("fingerprint") != fp:
        cache = {"fingerprint": fp, "families": {}}
    out = {}
    for k in (letters or list(cases.families())):
        key = "%s:%s" % (k, versions.get(k, ""))
        if key not in cache["families"]:
            cache["families"][key] = check_family(package_dir, k, versions.get(k))
        out[k] = cache["families"][key]
    try:
        cpath.write_text(json.dumps(cache, indent=1), encoding="utf-8")
    except OSError:
        pass                                          # a read-only folder: no cache, still correct
    return out
