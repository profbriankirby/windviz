"""
windviz.cli -- the command line.

  windviz status                 which of your homework families pass, and which views that unlocks
  windviz list                   the views, their levels, and what unlocks the next level
  windviz <view> [options]       draw a view: rotor, performance, dashboard, modes, farm

Options:
  --package <folder>     your windpower folder (or the folder holding it); default: found from here
  --version F2 [B1 ...]  the version of a family you did (default: windviz finds the one that passes)
  --level <n>            draw a lower level than the highest you have unlocked (0 = the first)
  --reference            draw the course's answers to the visible cases instead of yours (labeled)
  --movie                also write the view's movie (slower)
  --fresh                check every family again, ignoring the saved results
  --out <folder>         where to write (default windviz_out in the current folder)
  --set key=value ...    a view's settings, e.g. windviz rotor --set tsr=3 blades=4
Packages: standard library.
"""

import argparse
import importlib
import sys
from pathlib import Path

from windviz import cases, registry, student, unlock


def _versions(items):
    """{letter: version name} from items such as F2 or control_F2."""
    out = {}
    for it in items or []:
        for k, f in cases.families().items():
            full = [v for v in f["versions"] if v == it or v.endswith("_" + it)]
            if full:
                out[k] = full[0]
    return out


def _settings(items):
    """{key: number or text} from items such as tsr=3."""
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        try:
            out[k] = float(v)
        except ValueError:
            out[k] = v
    return out


def cmd_status(pkg, versions, fresh=False):
    print("windviz: checking your windpower package at %s against the visible cases of each family" % pkg)
    st = unlock.status(pkg, versions, fresh=fresh)
    fams = cases.families()
    for k, r in st.items():
        mark = "PASS" if r["passed"] else "    "
        print("  %-3s %-4s %-42s %s" % (k, mark, fams[k]["title"][:42], r["message"][:90]))
    passed = {k for k, r in st.items() if r["passed"]}
    print("Views:")
    for v, spec in registry.VIEWS.items():
        lv = registry.unlocked_level(v, passed)
        nxt = registry.next_level(v, passed)
        now = "level %d unlocked" % lv if lv >= 0 else "locked"
        more = "" if nxt is None else "; next level needs %s" % ", ".join(nxt[1])
        print("  %-12s %s%s" % (v, now, more))
    return st


def cmd_list(pkg, versions):
    passed = set()
    if pkg:
        passed = {k for k, r in unlock.status(pkg, versions).items() if r["passed"]}
    for v, spec in registry.VIEWS.items():
        print("%s -- %s" % (v, spec["title"]))
        for i, (needs, what) in enumerate(spec["levels"]):
            ok = all(n in passed for n in needs)
            print("   %s level %d (%s): %s" % ("*" if ok else " ", i, "+".join(needs), what))


def cmd_view(view, pkg, versions, args):
    spec = registry.VIEWS[view]
    letters = sorted({n for needs, _ in spec["levels"] for n in needs})
    st = unlock.status(pkg, versions, letters) if pkg else {}
    passed = {k: r["passed"] for k, r in st.items() if r["passed"]}
    lv = registry.unlocked_level(view, set(passed))
    if args.reference:
        lv = len(spec["levels"]) - 1 if args.level is None else args.level
        passed = {k: versions.get(k) or next(iter(cases.families()[k]["versions"])) for k in letters}
    elif lv < 0:
        needs = spec["levels"][0][0]
        print("The %s view is locked: it needs family %s to pass its visible cases (windviz status shows why "
              "not).  Or draw the course's answers: windviz %s --reference" % (view, " and ".join(needs), view))
        return []
    if args.level is not None and not args.reference:
        if args.level > lv:
            print("Level %d is not unlocked yet (you have up to level %d)." % (args.level, lv))
            return []
        lv = args.level
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    ctx = {"package": pkg, "versions": passed, "level": lv, "reference": args.reference, "movie": args.movie,
           "out": out, "needs": spec["levels"][lv][0], "settings": _settings(args.set)}
    print("windviz %s, level %d: %s%s" % (view, lv, spec["levels"][lv][1], " (the course's answers)" if args.reference else ""))
    paths = importlib.import_module(spec["module"]).render(ctx)
    for p in paths:
        print("  wrote %s" % p)
    return paths


def main(argv=None):
    ap = argparse.ArgumentParser(prog="windviz", description="Draw and animate your wind-turbine homework.")
    ap.add_argument("command", help="status, list, or a view: " + ", ".join(registry.VIEWS))
    ap.add_argument("--package")
    ap.add_argument("--version", nargs="*")
    ap.add_argument("--level", type=int)
    ap.add_argument("--reference", action="store_true")
    ap.add_argument("--movie", action="store_true")
    ap.add_argument("--fresh", action="store_true", help="check every family again (ignore the cache)")
    ap.add_argument("--out", default="windviz_out")
    ap.add_argument("--set", nargs="*", default=[], help="view settings such as tsr=3 blades=4")
    args = ap.parse_args(argv)
    versions = _versions(args.version)
    try:
        pkg = student.find(args.package)
    except student.NotFound as err:
        if args.command not in ("list",) and not args.reference:
            print(err)
            return 1
        pkg = None
    if args.command == "status":
        cmd_status(pkg, versions, args.fresh)
    elif args.command == "list":
        cmd_list(pkg, versions)
    elif args.command in registry.VIEWS:
        cmd_view(args.command, pkg, versions, args)
    else:
        print("unknown command %s; try: windviz status, windviz list, or windviz <view> (%s)"
              % (args.command, ", ".join(registry.VIEWS)))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
