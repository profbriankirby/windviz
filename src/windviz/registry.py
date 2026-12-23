"""
windviz.registry -- the views and what unlocks them.

Each view has LEVELS, from the simplest to the richest.  A level names the course families
(letters) whose functions it uses; it is unlocked when all of them pass (windviz.unlock).  The
view draws its highest unlocked level; `windviz list` shows the next level and what it needs.

  rotor        your rotor in 3-D, still and spinning                  A | B
  performance  your power coefficient map and power curve             T | T, C
  dashboard    your controller flying the turbine through a gust      E, F, G, H
  modes        your vibration modes and Campbell diagram              M | M, N | M, N, O | M, N, O, P
  farm         the flow through a wind farm with your wake model      X | X, Y | X, Y, Z
Packages: standard library.
"""

VIEWS = {
    "rotor": {
        "title": "Your rotor in 3-D, still and spinning",
        "module": "windviz.views.rotor",
        "levels": [
            (["A"], "the Glauert-optimum blade from your glauert_optimum and design_geometry (A)"),
            (["B"], "the blade you designed (windpower/blade.json, B) with its own airfoils"),
        ]},
    "performance": {
        "title": "Your rotor's power-coefficient map and power curve",
        "module": "windviz.views.performance",
        "levels": [
            (["T"], "the Cp(lambda, pitch) map from your performance_tables (T)"),
            (["T", "C"], "the map with your operating schedule and the power curve (C)"),
        ]},
    "dashboard": {
        "title": "Your controller flying the turbine through a gust (movie)",
        "module": "windviz.views.dashboard",
        "levels": [
            (["E", "F", "G", "H"], "your whole controller (H, with E, F, G inside) in H's winds: a gust, a start, "
                                   "a storm through cut-out, turbulence"),
        ]},
    "modes": {
        "title": "Your vibration modes (movies) and Campbell diagram",
        "module": "windviz.views.modes",
        "levels": [
            (["M"], "the tower's modes from your beam finite elements (M)"),
            (["M", "N"], "the blade's flap and edge modes (N)"),
            (["M", "N", "O"], "the whole support structure on its foundation (O)"),
            (["M", "N", "O", "P"], "the rotating blade and your Campbell diagram (P)"),
        ]},
    "farm": {
        "title": "The flow through a wind farm with your wake model",
        "module": "windviz.views.farm",
        "levels": [
            (["X"], "one wake behind a turbine from your jensen and gaussian (X)"),
            (["X", "Y"], "a whole farm's flow map from your farm_flow (Y)"),
            (["X", "Y", "Z"], "the farm with your wake steering (Z): yawed rotors and deflected wakes"),
        ]},
}


def unlocked_level(view, passed):
    """Index of the highest level whose families all pass (passed: set of letters), or -1."""
    best = -1
    for i, (needs, _) in enumerate(VIEWS[view]["levels"]):
        if all(n in passed for n in needs):
            best = i
    return best


def next_level(view, passed):
    """(level index, the families still missing) of the next level, or None at the top."""
    lv = unlocked_level(view, passed)
    levels = VIEWS[view]["levels"]
    if lv + 1 >= len(levels):
        return None
    needs = levels[lv + 1][0]
    return lv + 1, [n for n in needs if n not in passed]
