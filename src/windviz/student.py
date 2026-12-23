"""
windviz.student -- find YOUR windpower package and load a module from it.

The course has you build one Python package, windpower: a folder named windpower with an
__init__.py, holding one module per assignment (blade_design.py, tables.py, ...; the getting-started
page).  windviz looks for it, in this order:
  1. the folder you give (windviz --package <folder>, or windviz.student.find(<folder>)), which may
     be the windpower folder itself or the folder that contains it;
  2. the environment variable WINDPOWER_PATH;
  3. the current folder and each folder above it.
Each module is imported as windpower.<module>, so it can import the package's other modules, as on
the design tool pages and Gradescope.
Packages: standard library.
"""

import importlib
import importlib.util
import os
import sys
from pathlib import Path

PACKAGE = "windpower"


class NotFound(Exception):
    """No windpower package where windviz looked."""


def _as_package(p):
    p = Path(p).expanduser().resolve()
    if p.name == PACKAGE and (p / "__init__.py").exists():
        return p
    if (p / PACKAGE / "__init__.py").exists():
        return p / PACKAGE
    return None


def find(where=None):
    """The windpower folder (Path), searched as in the module header."""
    tries = []
    if where:
        tries.append(where)
    if os.environ.get("WINDPOWER_PATH"):
        tries.append(os.environ["WINDPOWER_PATH"])
    here = Path.cwd().resolve()
    tries += [here] + list(here.parents)
    for t in tries:
        p = _as_package(t)
        if p:
            return p
    raise NotFound("no windpower package found (looked in %s).  Run windviz from the folder that holds your "
                   "windpower folder, or give it: windviz --package <folder>" % ", ".join(str(t) for t in tries[:3]))


def load(package_dir, filename):
    """Module windpower.<name> for windpower/<filename> (None if the file does not exist).  A fresh
    import each call, so an edited file is read again."""
    package_dir = Path(package_dir)
    if not (package_dir / filename).exists():
        return None
    for key in [k for k in sys.modules if k == PACKAGE or k.startswith(PACKAGE + ".")]:
        del sys.modules[key]
    root = str(package_dir.parent)
    if root not in sys.path:
        sys.path.insert(0, root)
    importlib.invalidate_caches()
    importlib.import_module(PACKAGE)
    # the module itself is compiled from its source every time (not from a cached .pyc, which an
    # edit within the same second and of the same size would leave stale)
    name = "%s.%s" % (PACKAGE, Path(filename).stem)
    path = package_dir / filename
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), mod.__dict__)
    return mod
