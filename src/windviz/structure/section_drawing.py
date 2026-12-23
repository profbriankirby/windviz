"""
windviz.structure.section_drawing -- draw a blade cross section as built: the airfoil skin and shear
webs at their true wall thickness, colored by structural component (spar cap, sandwich
panel, reinforcement, web) or, ply by ply, by material.

Purpose
-------
Explain what the layup section analysis (tdyn.sections.thinwall) works on: which parts of
the airfoil wall are thick carbon spar caps, which are thin glass skins over a foam core,
where the webs are, and where the reference axis and the mass, tension and shear centers
lie.  Used by turbine_dynamics scripts/02d_layup_sections.py.

Geometry: the wall of each panel occupies the band between the outer surface and the outer
surface moved inward by the stack thickness t along the inward normal (the layup is laid
inward from the mold surface); within it, ply k occupies depths d_k-1 .. d_k, d_k = sum of
the ply thicknesses outside it.  Webs: rectangles of width t centered on the web midline.
Component of a panel: from the names of the stacks covering it (NuMAD region names such as
"043050_HP_CAP", windIO layer names such as "Spar_Cap_SS"), see COMPONENT_RULES.

Inputs: a section definition (tdyn.sections.layup) and its section_properties result.
Outputs: matplotlib artists.  Units: m (plotted), mm (labels).  Packages: numpy, matplotlib.
"""

import numpy as np

# (keyword in a stack/layer name, component); first match wins, so order is priority
COMPONENT_RULES = [("CAP", "spar cap"), ("SW", "shear web"), ("WEB", "shear web"),
                   ("TE_REINF", "trailing-edge reinforcement"),
                   ("TE_REINFORCEMENT", "trailing-edge reinforcement"),
                   ("LE_REINFORCEMENT", "leading-edge reinforcement"),
                   ("PANEL", "sandwich panel (foam core)"),
                   ("FILLER", "sandwich panel (foam core)"),
                   ("FLAT", "root build-up"), ("_LE", "leading-edge skin"),
                   ("_TE", "trailing-edge skin")]
COMPONENT_COLORS = {"spar cap": "#1a237e", "shear web": "#d84315",
                    "trailing-edge reinforcement": "#2e7d32",
                    "leading-edge reinforcement": "#6a1b9a",
                    "sandwich panel (foam core)": "#ffd54f", "root build-up": "#5d4037",
                    "leading-edge skin": "#90a4ae", "trailing-edge skin": "#90a4ae",
                    "skin only": "#90a4ae"}
MATERIAL_CLASSES = [("carbon", "carbon UD", "#212121"), ("uni", "glass UD", "#2e7d32"),
                    ("(ud)", "glass UD", "#2e7d32"), ("triax", "glass triax", "#64b5f6"),
                    ("biax", "glass biax (+/-45)", "#0d47a1"),
                    ("(db)", "glass biax (+/-45)", "#0d47a1"), ("foam", "foam core", "#fff176"),
                    ("gelcoat", "gelcoat", "#bdbdbd")]


def component_of(stack):
    """Structural component of a panel from its stack [(layer name, material, t, theta)]."""
    names = " ".join(n.upper() for n, _, _, _ in stack)
    for key, comp in COMPONENT_RULES:
        if key in names:
            return comp
    return "skin only"


def material_class(name):
    """(label, color) of a material name (NuMAD or windIO naming)."""
    low = name.lower()
    for key, label, color in MATERIAL_CLASSES:
        if key in low:
            return label, color
    return name, "#e0e0e0"


def stack_summary(stack):
    """Human-readable stack, outer ply first, consecutive equal materials merged:
    e.g. 'gelcoat 0.05 + glass triax 2.8 + carbon UD 27.7 + glass triax 2.8 mm'."""
    out = []
    for _, mat, t, _ in stack:
        lab = material_class(mat)[0]
        if out and out[-1][0] == lab:
            out[-1][1] += t
        else:
            out.append([lab, t])
    return " + ".join("%s %.3g" % (lab, 1000 * t) for lab, t in out) + " mm"


def _panel_polygons(wall, k, by_ply=False):
    """Polygons (list of (4, 2) arrays in [x1, x2]) of segment k: the whole wall, or one per
    ply (by_ply), with the material of each."""
    i, j, t = wall["i"][k], wall["j"][k], wall["t"][k]
    stack = wall["stacks"][k]
    if wall["kind"][k] == "shell":
        o_i, o_j = wall["outer"][i], wall["outer"][j]
        n_i, n_j = wall["inward"][i], wall["inward"][j]

        def band(d0, d1):
            return np.array([o_i + d0 * n_i, o_j + d0 * n_j, o_j + d1 * n_j, o_i + d1 * n_i])
    else:
        a, b = wall["X"][i], wall["X"][j]
        d = (b - a) / np.linalg.norm(b - a)
        n = np.array([-d[1], d[0]])

        def band(d0, d1):
            return np.array([a + (d0 - t / 2) * n, b + (d0 - t / 2) * n,
                             b + (d1 - t / 2) * n, a + (d1 - t / 2) * n])
    if not by_ply:
        return [(band(0.0, t), None)]
    out, d0 = [], 0.0
    for _, mat, tk, _ in stack:
        out.append((band(d0, d0 + tk), mat))
        d0 += tk
    return out


def draw_section(ax, sp, by_ply=False, centers=True, lw=0.3):
    """Draw the wall of a section_properties result sp on ax in (x2 across, x1 up).
    Colors: component (default) or material per ply (by_ply).  Returns the set of labels
    used, for a legend."""
    from matplotlib.patches import Polygon
    w = sp["wall"]
    used = set()
    for k in range(len(w["i"])):
        if w["t"][k] < 1e-5:
            continue
        if by_ply:
            for poly, mat in _panel_polygons(w, k, by_ply=True):
                lab, col = material_class(mat)
                used.add((lab, col))
                ax.add_patch(Polygon(poly[:, ::-1], closed=True, facecolor=col,
                                     edgecolor="none"))
        else:
            comp = "shear web" if w["kind"][k] == "web" else component_of(w["stacks"][k])
            col = COMPONENT_COLORS.get(comp, "#e0e0e0")
            used.add((comp, col))
            for poly, _ in _panel_polygons(w, k):
                ax.add_patch(Polygon(poly[:, ::-1], closed=True, facecolor=col,
                                     edgecolor=col, lw=lw))
    if centers:
        for name, pt, mk in (("reference (pitch) axis", (0.0, 0.0), "+"),
                             ("tension center (modulus-weighted centroid)", sp["tension_center"], "o"),
                             ("shear center", sp["shear_center"], "x"),
                             ("center of mass", sp["mass_center"], "^")):
            ax.plot(pt[1], pt[0], mk, color="#d81b60" if "axis" not in name else "#212121",
                    ms=9, mew=2, mfc="none", label=name, zorder=5)
    ax.set_aspect("equal")
    ax.autoscale_view()
    return used


def component_examples(sp):
    """{component: (stack summary, panel midpoint [x1, x2])} for the thickest panel of each
    component in the section (for annotations)."""
    w = sp["wall"]
    best = {}
    for k in range(len(w["i"])):
        comp = "shear web" if w["kind"][k] == "web" else component_of(w["stacks"][k])
        if comp not in best or w["t"][k] > w["t"][best[comp]]:
            best[comp] = k
    out = {}
    for comp, k in best.items():
        mid = 0.5 * (w["X"][w["i"][k]] + w["X"][w["j"][k]])
        out[comp] = (stack_summary(w["stacks"][k]), mid, float(w["t"][k]))
    return out
