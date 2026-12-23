"""
windviz.views.rotor -- YOUR rotor in 3-D: a still from two directions and, with --movie, the rotor
spinning at its design tip-speed ratio.

Levels (windviz.registry):
  0 (A)  the Glauert-optimum blade from your design_geometry, for the rotor of A's first
         design_geometry case (its tip-speed ratio, radius, blade count, design lift coefficient and
         angle), at 40 stations from the hub to the tip; sections drawn as NACA 4412 outlines
         (for the drawing only: A has no airfoil shapes).  Options: --set tsr=3 blades=4 to try others.
  1 (B)  the blade you designed: windpower/blade.json (radii, chords, twists, airfoils), on the rotor
         of the version it meets (blade count, radius, hub), each section with its own airfoil.
--reference draws, at level 0, the expected outputs of A's case (12 stations).

Geometry (the same as turbine_courseware 2b_figures/01_A_chord_universal.py, which draws A's
Background figure):
  world axes: X downwind; u, v in the rotor plane as seen from upwind (v up).  A blade at azimuth
  psi (counterclockwise in that view) points along e_r = (cos psi, sin psi) and turns CLOCKWISE,
  moving along t = (sin psi, -cos psi).  A section at radius r with chord c and twist theta has its
  leading edge toward the motion and the oncoming wind: its chord runs along
  d = -cos(theta) t + sin(theta) X and its suction side faces n = sin(theta) t + cos(theta) X; the
  pitch axis is at the quarter chord.  Camera turned view_deg from the wind axis about v.
  Drawing: each piece of blade between two sections is split at mid-chord, each half drawn as the
  convex hull of its two section outlines' projections, every half of every blade sorted from far
  to near (painter's algorithm), outlined only along the span (the silhouette).
Outputs: rotor.png (two views); with --movie rotor.mp4 (one revolution per 4 s of movie).
Units: m, deg.  Packages: numpy, matplotlib.
"""

import json

import numpy as np

from windviz import cases, grading, student

N_STATIONS = 40              # stations of a level-0 blade (from the hub to the tip)
N_SEC = 14                   # outline points per airfoil surface
HUB_FRAC = 0.1               # hub radius / tip radius of a level-0 rotor
VIEWS = (0.0, 45.0)          # the still's two views, turned from the wind axis (deg)
MOVIE_VIEW = 35.0            # the movie's view (deg)
MOVIE_S, FPS = 8.0, 24       # movie length (s) and frames per second (two revolutions)


# ---------------------------------------------------------------------------
# 1. Section shapes
# ---------------------------------------------------------------------------
def _cosine(n):
    return 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))           # dense at the leading and trailing edges


def naca4412():
    """Closed NACA 4412 outline, chord 1, upper surface from the leading edge then lower back (NACA
    4-digit formulas: m 0.04, p 0.4, t 0.12; Abbott and von Doenhoff 1959)."""
    s = _cosine(N_SEC)
    m, pp, th = 0.04, 0.4, 0.12
    yt = 5 * th * (0.2969 * np.sqrt(s) - 0.1260 * s - 0.3516 * s ** 2 + 0.2843 * s ** 3 - 0.1015 * s ** 4)
    yc = np.where(s < pp, m / pp ** 2 * (2 * pp * s - s ** 2), m / (1 - pp) ** 2 * (1 - 2 * pp + 2 * pp * s - s ** 2))
    return np.vstack([np.column_stack([s, yc + yt]), np.column_stack([s, yc - yt])[::-1]])


def resample(xc, yc):
    """A Selig-format outline (trailing edge, upper surface, leading edge, lower surface, trailing
    edge) as the same closed outline as naca4412(): N_SEC cosine-spaced points per surface."""
    xc, yc = np.asarray(xc, float), np.asarray(yc, float)
    k = int(np.argmin(xc))                                         # the leading edge
    ux, uy = xc[:k + 1][::-1], yc[:k + 1][::-1]                    # upper, leading edge -> trailing edge
    lx, ly = xc[k:], yc[k:]                                        # lower, leading edge -> trailing edge
    s = _cosine(N_SEC)
    up = np.column_stack([s, np.interp(s, ux, uy)])
    lo = np.column_stack([s, np.interp(s, lx, ly)])[::-1]
    return np.vstack([up, lo])


# ---------------------------------------------------------------------------
# 2. The rotor's projected pieces
# ---------------------------------------------------------------------------
def hull_idx(pts):
    """Indices of the convex hull of 2-D points (monotone chain), counterclockwise."""
    order = sorted(range(len(pts)), key=lambda i: (pts[i][0], pts[i][1]))

    def cross(o, a, b):
        return (pts[a][0] - pts[o][0]) * (pts[b][1] - pts[o][1]) - (pts[a][1] - pts[o][1]) * (pts[b][0] - pts[o][0])

    def half(seq):
        h = []
        for q in seq:
            while len(h) >= 2 and cross(h[-2], h[-1], q) <= 1e-12:
                h.pop()
            h.append(q)
        return h
    lo, hi = half(order), half(order[::-1])
    return lo[:-1] + hi[:-1]


def pieces(r, chord, twist_deg, shapes, nb, view_deg, psi0=0.0, shown=()):
    """Projected pieces of every blade, far first: list of (depth, outline points, edge indices to
    draw, section outline or None).  r, chord (m), twist (deg), shapes: one closed outline per
    station (naca4412() / resample()); psi0: rotor azimuth (rad); shown: stations drawn as section
    outlines (to show the twist)."""
    r, c, th = np.asarray(r, float), np.asarray(chord, float), np.radians(twist_deg)
    b = np.radians(view_deg)
    cam, right, up = np.array([-np.cos(b), np.sin(b), 0.0]), np.array([np.sin(b), np.cos(b), 0.0]), np.array([0, 0, 1.0])
    X = np.array([1.0, 0.0, 0.0])
    ns = shapes[0].shape[0] // 2
    mid = ns // 2
    halves = [list(range(0, mid + 1)) + list(range(2 * ns - 1 - mid, 2 * ns)),   # leading-edge half
              list(range(mid, ns)) + list(range(ns, 2 * ns - mid))]              # trailing-edge half
    cut = {mid, 2 * ns - 1 - mid}
    out = []
    for j in range(nb):
        psi = np.pi / 2 + psi0 + 2 * np.pi * j / nb
        er = np.array([0.0, np.cos(psi), np.sin(psi)])
        tt = np.array([0.0, np.sin(psi), -np.cos(psi)])
        rings = []
        for rk, ck, tk, sh in zip(r, c, th, shapes):
            d = -np.cos(tk) * tt + np.sin(tk) * X
            n = np.sin(tk) * tt + np.cos(tk) * X
            rings.append(rk * er + ck * ((sh[:, :1] - 0.25) * d + sh[:, 1:] * n))
        depth_of = {}
        for k in range(len(r) - 1):
            for hv in halves:
                P = np.vstack([rings[k][hv], rings[k + 1][hv]])
                uv = np.column_stack([P @ right, P @ up])
                idx = hull_idx(uv)
                m = len(hv)
                ring = [0 if i < m else 1 for i in idx]
                isc = [hv[i % m] in cut for i in idx]
                L = len(idx)
                edges = [q for q in range(L) if not (isc[q] and isc[(q + 1) % L])
                         and (ring[q] != ring[(q + 1) % L]
                              or (k == 0 and ring[q] == ring[(q + 1) % L] == 0)
                              or (k == len(r) - 2 and ring[q] == ring[(q + 1) % L] == 1))]
                dep = float(np.mean(P @ cam))
                out.append((dep, uv[idx], edges, None))
                depth_of.setdefault(k, []).append(dep)
        for k in shown:
            if 0 < k < len(r) - 1:
                out.append((max(depth_of[k - 1] + depth_of[k]) + 1e-9,
                            np.column_stack([rings[k] @ right, rings[k] @ up]), [], True))
    out.sort(key=lambda q: q[0])
    return out


def draw(ax, blade, view_deg, psi0=0.0, color="tab:blue"):
    """Draw a rotor (blade dict: r_m, chord_m, twist_deg, shapes, B, r_hub_m) on a matplotlib axis."""
    from matplotlib.patches import Ellipse, Polygon
    ns = len(blade["r_m"])
    shown = (ns // 3, 2 * ns // 3)
    for _, pts, edges, foil in pieces(blade["r_m"], blade["chord_m"], blade["twist_deg"], blade["shapes"],
                                      blade["B"], view_deg, psi0, shown):
        if foil:
            ax.add_patch(Polygon(pts, closed=True, fill=False, ec=color, lw=0.5))
            continue
        ax.add_patch(Polygon(pts, closed=True, fc="white", ec="none", lw=0))
        for q in edges:
            a, b = pts[q], pts[(q + 1) % len(pts)]
            ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=0.8, solid_capstyle="round")
    rh = blade["r_hub_m"]
    ax.add_patch(Ellipse((0, 0), 2 * rh * max(np.cos(np.radians(view_deg)), 0.4), 2 * rh, fc="white", ec="k", lw=1))
    R = max(blade["r_m"]) * 1.05
    ax.set(xlim=(-R, R), ylim=(-R, R), aspect="equal")
    ax.axis("off")


# ---------------------------------------------------------------------------
# 3. The blade from the student's work
# ---------------------------------------------------------------------------
def _level0_blade(ctx, settings):
    """A's Glauert-optimum blade: from the student's design_geometry, or the case's expected outputs."""
    case = next(c for c in cases.visible(ctx["versions"].get("A", "blade_design_A"))
                if c["function"] == "design_geometry")
    inp = dict(case["inputs"])
    R = float(inp["R"])
    TSR = float(settings.get("tsr", inp["TSR"]))
    B = int(settings.get("blades", inp["B"]))
    if ctx["reference"]:
        r, ch, tw = inp["r"], case["outputs"]["chord_m"], case["outputs"]["twist_deg"]
        TSR, B = float(inp["TSR"]), int(inp["B"])
        label = "the course's answer to A's case: %s" % case["name"].split(": ")[1]
    else:
        r = list(R * (HUB_FRAC + (1 - HUB_FRAC) * np.sin(0.5 * np.pi * np.linspace(0, 1, N_STATIONS))))   # dense at the tip
        n = len(r)
        mod = student.load(ctx["package"], cases.families()["A"]["file"])
        ok, out = grading.call(mod, "design_geometry",
                               {"TSR": TSR, "r": r, "R": R, "B": B, "cl_d": [float(np.mean(inp["cl_d"]))] * n,
                                "alpha_d": [float(np.mean(inp["alpha_d"]))] * n, "cap": inp["cap"]},
                               ["chord_m", "twist_deg"])
        if not ok:
            raise SystemExit("your design_geometry failed on the drawing's stations: %s" % out)
        ch, tw = out["chord_m"], out["twist_deg"]
        label = "your design_geometry: %d blades, design tip-speed ratio %g" % (B, TSR)
    shape = naca4412()
    return {"r_m": r, "chord_m": ch, "twist_deg": tw, "shapes": [shape] * len(r), "B": B,
            "r_hub_m": HUB_FRAC * R, "TSR": TSR, "R": R, "label": label}


def _level1_blade(ctx):
    """The student's blade.json on the rotor of the B version it meets."""
    v = ctx["versions"]["B"]
    d = cases.design(v)
    spec = d["design"]
    bl = json.loads((ctx["package"] / cases.families()["B"]["file"]).read_text(encoding="utf-8"))
    shapes = [resample(d["airfoil_coords"][f]["xc"], d["airfoil_coords"][f]["yc"]) for f in bl["airfoil"]]
    r = [spec["r_hub_m"]] + list(bl["r_m"]) + [spec["R_m"]]          # from the hub to the tip
    ch = [bl["chord_m"][0]] + list(bl["chord_m"]) + [bl["chord_m"][-1]]
    tw = [bl["twist_deg"][0]] + list(bl["twist_deg"]) + [bl["twist_deg"][-1]]
    shapes = [shapes[0]] + shapes + [shapes[-1]]
    return {"r_m": r, "chord_m": ch, "twist_deg": tw, "shapes": shapes, "B": int(spec["B"]), "r_hub_m": spec["r_hub_m"],
            "TSR": float(bl.get("design_TSR", 6.0)), "R": spec["R_m"],
            "label": "your blade.json (%s): %d blades, %s" % (v, spec["B"], ", ".join(sorted(set(bl["airfoil"]))))}


# ---------------------------------------------------------------------------
# 4. Render
# ---------------------------------------------------------------------------
def render(ctx):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from windviz import movie
    settings = ctx.get("settings", {})
    blade = _level1_blade(ctx) if (ctx["level"] >= 1 and not ctx["reference"]) else _level0_blade(ctx, settings)
    fig, axs = plt.subplots(1, 2, figsize=(12, 6.2))
    for ax, v in zip(axs, VIEWS):
        draw(ax, blade, v)
        ax.set_title("seen %s" % ("from upwind" if v == 0 else "%g deg off the wind axis" % v), fontsize=10)
    fig.suptitle("%s\nradius %.3g m; it turns clockwise seen from upwind" % (blade["label"], blade["R"]), fontsize=11)
    fig.tight_layout()
    paths = [movie.still(fig, ctx["out"] / "rotor.png")]
    plt.close(fig)
    if ctx["movie"]:
        fig, ax = plt.subplots(figsize=(7, 7))
        n = int(MOVIE_S * FPS)
        with movie.writing(fig, ctx["out"] / "rotor.mp4", fps=FPS) as grab:
            for k in range(n):
                ax.clear()
                draw(ax, blade, MOVIE_VIEW, psi0=-2 * np.pi * 2 * k / n)     # two clockwise turns
                ax.set_title(blade["label"], fontsize=9)
                grab()
        plt.close(fig)
        paths.append(ctx["out"] / "rotor.mp4")
    return paths
