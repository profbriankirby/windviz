"""
windviz.live.mesh -- triangle meshes of a turbine (blade, hub, nacelle, tower) for the live view, and
the scene the browser page draws.

Frames (right-handed, z up; IEC 61400 / OpenFAST-like):
  ground    X downwind, Y to the left looking downwind, Z up; origin at the tower axis at z = 0
            (mean sea level offshore, ground level on land)
  rotor     X along the shaft (downwind), origin at the hub center; tilted by the shaft uptilt
            tau about Y, so the rotor faces slightly up and its bottom clears the tower
  blade     bz along the blade (radially out from the hub center), bx downwind, by = bz x bx
            (= against the direction the blade moves).  The mesh is built in this frame for the
            blade pointing straight up (azimuth 90 deg); the page turns it to its azimuth, cone and
            pitch:  point = R_x(90 deg - psi_k) R_y(-cone) R_z(-pitch) p_blade
  azimuth   psi counterclockwise as seen from upwind, measured from the horizontal (to the right in
            that view); the rotor turns CLOCKWISE seen from upwind, so psi decreases in time

A blade section at span fraction s (chord c, twist theta, leading edge offset e from the reference
axis, prebend x_p) is the airfoil outline (x/c, y/c) placed as
  p = bz (r_hub + z) + bx x_p + (x/c c - e) d + (y/c c) n
  d = cos(theta) by + sin(theta) bx      (leading edge -> trailing edge; theta > 0 turns the
                                          trailing edge downwind, toward feather)
  n = -sin(theta) by + cos(theta) bx     (toward the suction side: downwind at theta = 0)
so at theta = 0 the leading edge points along the motion and the pressure side faces the wind.
The outline at a station blends its two neighboring named airfoils, weighted by relative thickness
t/c, and is then scaled so its thickness equals the planform's t/c there.
Hub and nacelle shapes are illustrative (sizes from the data: hub diameter, overhang).
Outputs: plain lists (vertex coordinates in m, triangle vertex indices) -- JSON-ready.
Units: m, deg.  Packages: numpy.
"""

import numpy as np

N_LATHE = 48                # segments around a tower, monopile or hub


# ---------------------------------------------------------------------------
# 1. Blade sections
# ---------------------------------------------------------------------------
def section_outline(d, i):
    """Closed outline (x/c, y/c) of blade station i: suction side trailing edge -> leading edge,
    then pressure side leading edge -> trailing edge (2 N_SIDE - 2 points)."""
    bl, foils = d["blade"], d["airfoils"]
    s, t = bl["s"][i], bl["rthick"][i]
    pos = [a[0] for a in bl["airfoils"]]
    k = int(np.clip(np.searchsorted(pos, s, side="right") - 1, 0, len(pos) - 2))
    fa, fb = foils[bl["airfoils"][k][1]], foils[bl["airfoils"][k + 1][1]]
    if fa is fb or abs(fb["rthick"] - fa["rthick"]) < 1e-9:      # one airfoil, or two of equal t/c:
        span = pos[k + 1] - pos[k]
        w = 0.0 if span <= 0 else np.clip((s - pos[k]) / span, 0, 1)   # blend by position
    else:
        w = np.clip((t - fa["rthick"]) / (fb["rthick"] - fa["rthick"]), 0, 1)   # blend by t/c
    xc = np.asarray(fa["xc"])
    yu = (1 - w) * np.asarray(fa["yu"]) + w * np.asarray(fb["yu"])
    yl = (1 - w) * np.asarray(fa["yl"]) + w * np.asarray(fb["yl"])
    th = np.max(yu - yl)
    if th > 1e-9:                                   # thickness to the planform's t/c
        yu, yl = yu * t / th, yl * t / th
    x = np.concatenate([xc[::-1], xc[1:-1]])
    y = np.concatenate([yu[::-1], yl[1:-1]])
    return x, y


def blade_mesh(d):
    """Triangle mesh of one blade in the blade frame (module header), with a cap at the tip.
    Returns {"v": [x0, y0, z0, x1, ...], "f": [i0, j0, k0, ...]}."""
    bl = d["blade"]
    r_hub = d["hub"]["diameter_m"] / 2
    rings = []
    for i in range(len(bl["s"])):
        xc, yc = section_outline(d, i)
        c, e = bl["chord_m"][i], bl["offset_m"][i]
        th = np.radians(bl["twist_deg"][i])
        u = xc * c - e                                       # along the chord from the axis (m)
        w = yc * c                                           # toward the suction side (m)
        bx = bl["prebend_m"][i] + u * np.sin(th) + w * np.cos(th)
        by = u * np.cos(th) - w * np.sin(th)
        bz = np.full_like(bx, r_hub + bl["z_m"][i])
        rings.append(np.column_stack([bx, by, bz]))
    return _loft(rings, cap_end=True)


def _loft(rings, cap_start=False, cap_end=False):
    """Mesh through closed rings of equal point count (quads split into two triangles); caps are
    fans to each ring's centroid."""
    n_r, m = len(rings), len(rings[0])
    V = np.vstack(rings)
    F = []
    j = np.arange(m)
    for i in range(n_r - 1):
        a, b = i * m + j, i * m + (j + 1) % m
        c, e = (i + 1) * m + (j + 1) % m, (i + 1) * m + j
        F.append(np.column_stack([a, b, c]))
        F.append(np.column_stack([a, c, e]))
    for flag, i in ((cap_start, 0), (cap_end, n_r - 1)):
        if flag:
            V = np.vstack([V, rings[i].mean(axis=0)])
            ctr = len(V) - 1
            F.append(np.column_stack([np.full(m, ctr), i * m + j, i * m + (j + 1) % m]))
    F = np.vstack(F)
    return {"v": [round(float(x), 4) for x in V.ravel()], "f": [int(k) for k in F.ravel()]}


# ---------------------------------------------------------------------------
# 2. Tower, monopile, hub, nacelle
# ---------------------------------------------------------------------------
def lathe(axial, radius, axis="z", caps=True):
    """Surface of revolution: radius(axial) turned about the z axis (tower) or x axis (hub)."""
    ang = np.linspace(0.0, 2 * np.pi, N_LATHE, endpoint=False)
    rings = []
    for a, r in zip(axial, radius):
        ring = np.column_stack([r * np.cos(ang), r * np.sin(ang), np.full_like(ang, a)])
        rings.append(ring if axis == "z" else ring[:, [2, 0, 1]])
    return _loft(rings, cap_start=caps, cap_end=caps)


def tower_mesh(d, key="tower"):
    """The tower (or monopile) as a lathe of its outer diameter D(z), in the ground frame."""
    t = d[key]
    return lathe(t["z_m"], np.asarray(t["D_m"]) / 2.0, "z")


def hub_mesh(d):
    """Illustrative hub with its spinner, in the rotor frame: a cylinder of the hub diameter from
    0.6 radius behind the center, closed upwind by an ellipsoidal nose 1.3 radius long."""
    rh = d["hub"]["diameter_m"] / 2
    x_nose = np.linspace(-1.3 * rh, 0.0, 12)
    r_nose = rh * np.sqrt(np.clip(1 - (x_nose / (1.3 * rh)) ** 2, 0, 1))
    x = np.concatenate([x_nose, [0.6 * rh]])
    r = np.concatenate([r_nose, [rh]])
    r[0] = 0.02 * rh
    return lathe(x, r, "x")


def nacelle_box(d):
    """Illustrative nacelle: a box behind the hub, in the ground frame (nacelles are level; the
    shaft inside them is tilted).  Direct-drive nacelles are short and wide; geared ones long.
    Returns the mesh and its size."""
    h = d["hub"]
    rh = h["diameter_m"] / 2
    z_shaft = d["tower"]["z_m"][-1] + h["tt_hub_m"]
    direct = "direct" in str(h.get("drivetrain", "")).lower()
    L = (1.25 if direct else 2.9) * h["overhang_m"]
    W = (1.05 if direct else 1.35) * 2 * rh
    H = 0.85 * W
    x0 = -h["overhang_m"] + 0.6 * rh                 # just behind the hub
    x = [x0, x0 + L]
    y = [-W / 2, W / 2]
    z = [z_shaft - 0.55 * H, z_shaft + 0.45 * H]
    corners = np.array([[x[i], y[j], z[k]] for k in (0, 1) for j in (0, 1) for i in (0, 1)])
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    F = []
    for a, b, c, e in quads:
        F += [a, b, c, a, c, e]
    return {"v": [round(float(v), 4) for v in corners.ravel()], "f": F}, {"L": L, "W": W, "H": H}


# ---------------------------------------------------------------------------
# 3. The scene for the page
# ---------------------------------------------------------------------------
def section_at(d, frac=2.0 / 3.0):
    """The blade station nearest radius frac R (for the page's section inset): its radius r (m),
    chord (m), twist (deg) and outline (x/c, y/c; module header for the conventions)."""
    from windviz.live.turbine import tip_radius
    bl = d["blade"]
    r_hub = d["hub"]["diameter_m"] / 2
    r = r_hub + np.asarray(bl["z_m"], float)
    i = int(np.argmin(np.abs(r - frac * float(tip_radius(d)))))
    x, y = section_outline(d, i)
    return {"r_m": float(r[i]), "chord_m": float(bl["chord_m"][i]), "twist_deg": float(bl["twist_deg"][i]),
            "x": np.round(x, 4).tolist(), "y": np.round(y, 4).tolist()}


def scene(d):
    """Everything the browser page needs to draw the turbine (plain data): meshes, where the rotor
    sits, and the numbers shown beside the view."""
    from windviz.live.turbine import tip_radius
    h = d["hub"]
    z_top = d["tower"]["z_m"][-1]
    hub_center = [-h["overhang_m"], 0.0, z_top + h["tt_hub_m"]]
    nac, size = nacelle_box(d)
    meshes = {"blade": blade_mesh(d), "hub": hub_mesh(d), "nacelle": nac, "tower": tower_mesh(d)}
    if "monopile" in d:
        meshes["monopile"] = tower_mesh(d, "monopile")
    R = float(tip_radius(d))
    return {"title": d["title"], "name": d["name"], "B": d["B"], "R_m": R,
            "hub_center_m": hub_center, "tilt_deg": h["tilt_deg"], "cone_deg": h["cone_deg"],
            "hub_height_m": d["hub_height_m"], "tower_top_m": z_top, "offshore": bool(d.get("offshore")),
            "ground_z_m": 0.0 if d.get("offshore") else float(d["tower"]["z_m"][0]),
            "meshes": meshes, "notes": d.get("notes", []), "section": section_at(d),
            # the blade's root radius and length in the blade mesh (level 05 bends the mesh)
            "blade_root_m": float(d["hub"]["diameter_m"] / 2), "blade_length_m": float(d["blade"]["z_m"][-1]),
            "facts": [["rotor diameter", "%.1f m" % (2 * R)], ["hub height", "%.1f m" % d["hub_height_m"]],
                      ["blades", "%d" % d["B"]], ["blade length", "%.1f m" % d["blade"]["z_m"][-1]],
                      ["precone / shaft tilt", "%.1f / %.1f deg" % (h["cone_deg"], h["tilt_deg"])]]}
