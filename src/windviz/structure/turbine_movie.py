"""
windviz.structure.turbine_movie -- full-scale movie of one mode of the whole, rotating turbine
(step 6): tower, foundation, nacelle, hub and N flexible blades drawn to scale while the
rotor turns, in a 3-D (axonometric) view, a side view and a face-on view, with the time
histories that blade 1 and the tower top feel.

Purpose
-------
A Campbell diagram (step 5b) names the modes; the movie shows them.  The point most worth
seeing is whirl: in a backward-whirl (BW) mode each blade flaps at its own frequency f_b
(seen on the blade), but the pattern of the three blades travels around the rotor against
its rotation, so that the ground (tower, nacelle) feels f_b - 1P; forward whirl (FW): f_b +
1P.  The "tip ring" -- the path the blade tips would trace if a blade stood at every
azimuth; turbine_dynamics' tdyn.response.mode_motion.tip_ring) -- makes the travelling pattern visible: it is
colored by the elastic tip deflection (out-of-plane; in-plane for edgewise modes), and the
colors travel round the ring at the ground frequency: against the rotor for BW, with it for
FW (turbine_dynamics' tdyn.response.mode_motion module header).

Drawing (scene dict, docs/PLAN.md section 8)
--------------------------------------------
All lengths to scale (tower diameter, nacelle box, hub, blade chord and twist); only the
motion is exaggerated, by one display amplitude A per movie (m per unit of the normalized
mode, tdyn.response.mode_motion.normalize_mode in turbine_dynamics: largest node displacement 1 m), chosen so
that the largest drawn displacement is amp_frac x the tip radius.  Positions:
  tower node k         (0, 0, z_k) + A u_k;  rings of diameter D turned by R(A theta_k)
  nacelle box corner c O + A u_nac + R(A theta_nac) c        (R exact: the box keeps its
  rotor point P        O + A u_O + R(A theta_O) P             shape at any amplitude)
                       + A x_el                               (elastic blade motion, blade
                                                               frame -> ground by B_i)
with the section chords drawn as in step 2e (windviz.structure.blade_movie.section_points: exact
rotation by the elastic twist, capped at max_twist_deg).  Foreshortening: a linear bending
displacement A u(r) lengthens the drawn blade by about int (A u')^2/2 dr (3-4 % for 2nd
modes at A = 0.1 R); the drawing moves each section back along the blade by that amount,
    u3_drawn(r) = A u3(r) - int_0^r (A^2 / 2) (u1'^2 + u2'^2) dr
(the second-order axial shortening of an inextensible beam; the length error is then
O(A^4)).  It changes the drawing only, not the linear modes.
Views (unit vectors right, up):
  3-D       axonometric from upwind and to the side (azimuth az, elevation el of the
            viewer); no perspective, so lengths along any direction keep one scale;
  side      viewer at -y looking +y: right = +x (downwind), wind from the left;
  face-on   viewer upwind looking downwind (+x): right = -y.
Coordinates: x downwind, y to the left looking downwind, z up from the ground or still
water level (IEC 61400 / OpenFAST); the rotor turns about the shaft axis e_s, clockwise
seen from upwind.

Time: one display time scale per movie, slow = min(1, f_display_max / f_max) (real seconds
per display second), with f_max the highest frequency on screen (ground frequency + 1P);
the rotor turns at its real speed on the same clock, so whirl kinematics are true.

Split (windviz docs/PLAN.md decision 5a): the physics -- the coupled modes, their time history
in the ground frame (Coleman / multi-blade kinematics), the tip ring and its deflections -- stays
in turbine_dynamics (tdyn.response.mode_motion, tdyn.viz.turbine_movie.turbine_motion); this
module only draws, from two plain dicts:
  scene    tower scene + blade planform + rotor (tdyn.viz.turbine_movie.turbine_scene)
  motion   label, freq_Hz, rpm, subtitle (plain-language description), slow, T_real_s,
           t (frame times, s), A (display amplitude, m per unit mode), hist (the history at the
           frame times: tower_u, s_nac, s_rot, blade_el, blade_u, B, p_root, psi), rings (per
           frame: ring points P0 (n, 3), total displacements U (n, 3), elastic tip deflection
           (n,)), component ("out" / "in"), traces (t_s and four named histories)
Outputs: MP4 (ffmpeg from windviz.movie.ffmpeg_path) and matplotlib figures.  Units: m, s, Hz.
Packages: numpy, matplotlib.
"""

import os
from pathlib import Path

import numpy as np

from windviz.structure.blade_movie import section_points
from windviz.structure.tower_movie import rna_groups

INK, INK2 = "#1f1f1f", "#6b6b6b"
TOWER_COLOR = "#455a64"
NACELLE_COLOR = "#d81b60"
BLADE_COLOR = "#37474f"
BLADE1_COLOR = "#ef6c00"          # blade 1 picked out so it can be followed
GROUND_COLOR, SEA_COLOR = "#8d6e63", "#1e88e5"
RING_CMAP = "coolwarm"            # diverging: blue upwind, gray 0, red downwind
VIEW_3D = (140.0, 18.0)           # viewer azimuth (deg, from +x toward +y) and elevation
STATIONS = (0.25, 0.5, 0.75, 1.0)  # chord lines drawn at these fractions of the blade


# ---------------------------------------------------------------------------
# 1. Views
# ---------------------------------------------------------------------------
def view_axes(view, az_el=VIEW_3D):
    """Screen axes (right, up), unit 3-vectors, of a view (module header)."""
    if view == "side":
        return np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])
    if view == "face":
        return np.array([0.0, -1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    az, el = np.deg2rad(az_el[0]), np.deg2rad(az_el[1])
    d = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    right = np.cross(-d, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    return right, np.cross(right, -d)


def project(P, axes):
    """2-D screen coordinates (..., 2) of 3-D points P (..., 3) in a view."""
    r, u = axes
    return np.stack([P @ r, P @ u], axis=-1)


def rotvec_matrix(theta):
    """Exact rotation matrices (..., 3, 3) of rotation vectors theta (..., 3) (rad), by the
    Rodrigues formula R = I + sin(a) K + (1 - cos(a)) K^2, a = |theta|, K = skew(theta / a).
    (Pure geometry; the same function as turbine_dynamics' tdyn.response.mode_motion.)"""
    th = np.asarray(theta, float)
    ang = np.linalg.norm(th, axis=-1)
    ax = th / np.where(ang > 0, ang, 1.0)[..., None]
    K = np.zeros(th.shape[:-1] + (3, 3))
    K[..., 0, 1], K[..., 0, 2], K[..., 1, 2] = -ax[..., 2], ax[..., 1], -ax[..., 0]
    K = K - np.swapaxes(K, -1, -2)
    s, c = np.sin(ang)[..., None, None], np.cos(ang)[..., None, None]
    return np.eye(3) + s * K + (1 - c) * (K @ K)


# ---------------------------------------------------------------------------
# 2. Geometry of one instant (pure functions of the history)
# ---------------------------------------------------------------------------
def nacelle_box(scene):
    """Corners (8, 3) of the nacelle box from O, from the side- and face-view outlines of
    windviz.structure.tower_movie.rna_groups (center of the box at the nacelle center of mass)."""
    side = rna_groups(scene["rna"], "fore-aft")[0][0]
    face = rna_groups(scene["rna"], "side-side")[0][0]
    x0, x1 = side[:, 0].min(), side[:, 0].max()
    y0, y1 = face[:, 0].min(), face[:, 0].max()
    z0, z1 = side[:, 1].min(), side[:, 1].max()
    return np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])


BOX_EDGES = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4),
             (1, 5), (2, 6), (3, 7)]


def rigid(points, s, A, origin):
    """Points (..., 3) (from O) carried by a rigid body with motion s (6, at O) scaled by
    A: origin + A u + R(A theta) P (exact rotation)."""
    R = rotvec_matrix(A * np.asarray(s[3:], float))
    return origin + A * np.asarray(s[:3]) + np.asarray(points) @ R.T


def instant_geometry(scene, hist, k, A, side_dir, max_twist_deg=20.0, ring=None):
    """3-D polylines of instant k of a history at display amplitude A (module header):
    dict group -> list of (n, 3) arrays, groups tower, nacelle, hub, blade1, blades, axes
    (the blades' reference axes, not drawn), and
    ring (points (n, 3), values (n,): elastic tip deflection per unit mode
    amplitude) when ring = (P0, U, values): the ring points at rest (from O), their total
    displacements and their elastic tip deflections (turbine_dynamics'
    tdyn.response.mode_motion.tip_ring and ring_deflection).  side_dir: horizontal unit vector
    across the view (the tower outline is drawn as the silhouette lines c +/- D/2 side_dir).
    Returns also the twist scale actually used (< 1 when the twist cap is active)."""
    tw = scene["tower"]
    z, D = np.asarray(tw["z_m"]), np.asarray(tw["D_m"])
    O = np.array([0.0, 0.0, tw["top_z_m"]])
    u = hist["tower_u"][k]
    c = np.column_stack([A * u[:, 0], A * u[:, 1], z + A * u[:, 2]])
    sd = np.asarray(side_dir, float)
    sd = sd - sd[2] * np.array([0, 0, 1.0])
    sd = sd / max(np.linalg.norm(sd), 1e-12)
    out = {"tower": [c + 0.5 * D[:, None] * sd, c - 0.5 * D[:, None] * sd]}
    # a few rings, tilted with the section rotation
    th = np.linspace(0, 2 * np.pi, 25)
    circ = np.column_stack([np.cos(th), np.sin(th), np.zeros_like(th)])
    for kk in np.linspace(0, z.size - 1, 7).round().astype(int)[1:]:
        R = rotvec_matrix(A * u[kk, 3:])
        out["tower"].append(c[kk] + 0.5 * D[kk] * circ @ R.T)
    # nacelle box and shaft
    box = rigid(nacelle_box(scene), hist["s_nac"][k], A, O)
    out["nacelle"] = [box[[a, b]] for a, b in BOX_EDGES]
    sO = hist["s_rot"][k]
    rot = scene["rotor"]
    h, e_s = np.asarray(rot["hub_m"]), np.asarray(rot["shaft_axis"])
    # hub: a circle in the rotor plane of the hub radius, and the shaft to the nacelle
    B1 = hist["B"][k, 0]
    e_up, e_sd = B1[:, 2] - (B1[:, 2] @ e_s) * e_s, np.cross(e_s, B1[:, 2])
    e_up /= np.linalg.norm(e_up)
    e_sd /= np.linalg.norm(e_sd)
    hub = h + rot["r_hub_m"] * (np.outer(np.cos(th), e_up) + np.outer(np.sin(th), e_sd))
    out["hub"] = [rigid(hub, sO, A, O), rigid(np.array([h, h + 1.2 * rot["r_hub_m"] * e_s]),
                                              sO, A, O)]
    # blades: chord lines and leading / trailing edges
    bd = scene["blade"]
    r, beta = np.asarray(bd["r_m"]), np.asarray(bd["beta_rad"])
    # section points: leading edge, trailing edge, reference axis (the axis is not drawn;
    # it is returned for checks)
    pts = np.stack([np.column_stack([np.zeros_like(r), -np.asarray(bd["d_le_m"])]),
                    np.column_stack([np.zeros_like(r), np.asarray(bd["d_te_m"])]),
                    np.zeros((r.size, 2))], axis=1)
    x_el = hist["blade_el"][k]                                     # (N, n_bn, 6)
    th3 = np.abs(x_el[..., 5]).max()
    tw_scale = min(1.0, np.deg2rad(max_twist_deg) / (A * th3)) if A * th3 > 0 else 1.0
    st = sorted(set(int(np.argmin(np.abs(r / r[-1] - f))) for f in STATIONS))
    out["blade1"], out["blades"], out["axes"] = [], [], []
    for i in range(x_el.shape[0]):
        q = x_el[i].copy()
        q[:, 5] *= tw_scale
        q[:, 2] -= foreshortening(r, q, A) / max(A, 1e-300)
        loc = section_points(r, beta, pts, q, A)                   # blade frame, from root
        B = hist["B"][k, i]
        Pg = hist["p_root"][k, i] + loc @ B.T                      # rotor body, from O
        Pg = rigid(Pg, sO, A, O)
        le, te = Pg[:, 0], Pg[:, 1]
        lines = [le, te] + [Pg[s_, :2] for s_ in st] + [Pg[0, :2]]
        out["blade1" if i == 0 else "blades"] += lines
        out["axes"].append(Pg[:, 2])
    if ring is not None:
        P0, U, val = (np.asarray(x_, float) for x_ in ring)
        el = U - (sO[:3] + np.cross(sO[3:], P0))
        out["ring"] = (rigid(P0, sO, A, O) + A * el, val)
    return out, tw_scale


def foreshortening(r, q, A):
    """Axial shortening (m) along a blade drawn with bending displacements A q[:, 0:2]
    (module header):  int_0^r (A^2 / 2) (u1'^2 + u2'^2) dr  (trapezoidal rule)."""
    r, q = np.asarray(r, float), np.asarray(q, float)
    if A == 0:
        return np.zeros_like(r)
    d1, d2 = np.gradient(q[:, 0], r), np.gradient(q[:, 1], r)
    g = 0.5 * A**2 * (d1**2 + d2**2)
    return np.concatenate([[0.0], np.cumsum(0.5 * (g[1:] + g[:-1]) * np.diff(r))])


def display_amplitude(hist, scale_m):
    """A (m per unit mode) such that the largest displacement of any drawn node over the
    history is scale_m (normalize_mode makes it ~1 m already; this corrects the sampling)."""
    peak = max(np.abs(hist["tower_u"][..., :3]).max(),
               np.linalg.norm(hist["blade_u"], axis=-1).max())
    return scale_m / peak


# ---------------------------------------------------------------------------
# 3. Static parts and frame layout
# ---------------------------------------------------------------------------
def _ground(ax, scene, view, xlim):
    """Ground (or sea and seabed) in a 2-D view."""
    from matplotlib.patches import Rectangle
    tw = scene["tower"]
    zb = tw["base_z_m"]
    H = tw["top_z_m"] - zb
    if scene["water"] is not None:
        ax.add_patch(Rectangle((xlim[0], zb), xlim[1] - xlim[0], -zb, color="#e3f2fd",
                               zorder=0))
        ax.plot(xlim, [0, 0], color=SEA_COLOR, lw=1)
    ax.add_patch(Rectangle((xlim[0], zb - 0.04 * H), xlim[1] - xlim[0], 0.04 * H,
                           facecolor="#efebe9", edgecolor=GROUND_COLOR, hatch="///",
                           lw=0.6, zorder=0))


def _ground_3d(ax, scene, axes, half):
    """Ground square (and still-water square) in the 3-D view."""
    tw = scene["tower"]
    sq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]], float) * half
    for zz, col in ([(0.0, SEA_COLOR)] if scene["water"] is not None else []) + \
            [(tw["base_z_m"], GROUND_COLOR)]:
        P = np.column_stack([sq, np.full(len(sq), zz)])
        xy = project(P, axes)
        ax.fill(*xy.T, color=col, alpha=0.08, lw=0)
        ax.plot(*xy.T, color=col, lw=0.8, alpha=0.6)
    xy = project(np.array([[-half, 0, tw["base_z_m"]], [-0.6 * half, 0, tw["base_z_m"]]]),
                 axes)
    ax.annotate("", xy=xy[1], xytext=xy[0],
                arrowprops=dict(arrowstyle="->", color=INK2, lw=1.2))
    ax.text(*xy[0], "wind  ", ha="right", va="center", fontsize=8, color=INK2)


def _limits(scene, axes, margin=0.06, ground_half=None):
    """Fixed axis limits of a view enclosing the turbine at rest with its whole rotor disc
    (and the ground square of the 3-D view, half-width ground_half)."""
    tw, rot = scene["tower"], scene["rotor"]
    O = np.array([0.0, 0.0, tw["top_z_m"]])
    R = scene["rna"]["tip_radius_m"]
    h = O + np.asarray(rot["hub_m"])
    e_s = np.asarray(rot["shaft_axis"])
    a = np.cross(e_s, [0, 1.0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(e_s, a)
    th = np.linspace(0, 2 * np.pi, 73)
    disc = h + 1.08 * R * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b))
    P = np.vstack([disc, [[0, 0, tw["base_z_m"] - 0.04 * (tw["top_z_m"] - tw["base_z_m"])],
                          [0, 0, tw["top_z_m"]]]])
    if ground_half is not None:
        g = ground_half * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)
        P = np.vstack([P, np.column_stack([g, np.full(4, tw["base_z_m"])])])
    xy = project(P, axes)
    lo, hi = xy.min(axis=0), xy.max(axis=0)
    pad = margin * (hi - lo).max()
    return (lo[0] - pad, hi[0] + pad), (lo[1] - pad, hi[1] + pad)


# ---------------------------------------------------------------------------
# 4. Movie
# ---------------------------------------------------------------------------
def render_turbine_movie(path, scene, motion, fps=24, amp_frac=0.10, title="", dpi=100,
                         max_twist_deg=20.0, still=False):
    """MP4 movie of one coupled mode (module header: scene, motion), or (still=True) a
    matplotlib figure of its first frame.  amp_frac: largest drawn displacement / tip radius
    (the motion's A was chosen with it; here it labels the drawing).  Returns the path (or
    the figure) and a dict of what was drawn (slowdown, display amplitude, twist scale)."""
    import matplotlib
    if not still:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from windviz.movie import ffmpeg_path
    matplotlib.rcParams["animation.ffmpeg_path"] = ffmpeg_path()

    slow, T_real, t = motion["slow"], motion["T_real_s"], np.asarray(motion["t"], float)
    hist, A, rings, comp = motion["hist"], motion["A"], motion["rings"], motion["component"]
    n_fr = len(rings)
    R = scene["rna"]["tip_radius_m"]
    # traces over the whole movie: blade 1 tip (elastic, blade frame) and tower top
    t_tr = np.asarray(motion["traces"]["t_s"], float)
    tr = {k_: np.asarray(v_, float) for k_, v_ in motion["traces"].items() if k_ != "t_s"}
    tr_col = [BLADE1_COLOR, "#ffb74d", TOWER_COLOR, "#90a4ae"]
    # ring color scale: the largest elastic tip deflection shown over the movie
    vlim = max(max(np.abs(np.asarray(val)).max() for _, _, val in rings), 0.05)

    fig = plt.figure(figsize=(16, 9), dpi=dpi)
    views = {"3d": fig.add_axes([0.005, 0.09, 0.45, 0.76]),
             "side": fig.add_axes([0.455, 0.09, 0.17, 0.76]),
             "face": fig.add_axes([0.63, 0.44, 0.36, 0.41])}
    ax_tr = fig.add_axes([0.675, 0.075, 0.31, 0.19])
    fig.text(0.01, 0.985, title or "%s, %s at %.2f rpm" % (scene["turbine"],
                                                         motion["label"], motion["rpm"]),
             fontsize=14, color=INK, va="top")
    fig.text(0.01, 0.945, motion["subtitle"], fontsize=9.2, color=INK2, va="top")
    tg = scene["toggles"]
    fig.text(0.01, 0.885,
             "Model (step 5a): tower (%s beams) on FOUNDATION = %s, nacelle %s, "
             "drivetrain torsion %s "
             "(generator free); %d flexible blades (%.0f t each), rotation effects %s, "
             "pitch %.0f deg; no aerodynamics, no gravity, undamped."
             % (tg["BEAM_THEORY"], tg["FOUNDATION"],
                "on tilt/yaw springs" if scene["rna"]["hinge"] else "rigid",
                tg["DRIVETRAIN_TORSION"], scene["rotor"]["n_blades"], scene["blade"]["mass_t"],
                "centrifugal + gyroscopic", np.rad2deg(scene["rotor"]["pitch_rad"])),
             fontsize=8.5, color=INK2, va="top")
    colls, axes_of, ring_c, rest_c = {}, {}, {}, {}
    hist0 = _zero_like(hist)
    for v, ax in views.items():
        axes_of[v] = view_axes(v)
        xl, yl = _limits(scene, axes_of[v], ground_half=0.6 * R if v == "3d" else None)
        if v == "face":       # rotor region only
            hub = np.array([0, 0, scene["tower"]["top_z_m"]]) + scene["rotor"]["hub_m"]
            hc = project(hub, axes_of[v])
            xl = (hc[0] - 1.15 * R, hc[0] + 1.15 * R)
            yl = (hc[1] - 1.12 * R, hc[1] + 1.12 * R)
        ax.set_xlim(*xl)
        ax.set_ylim(*yl)
        ax.set_aspect("equal")
        ax.axis("off")
        if v == "3d":
            _ground_3d(ax, scene, axes_of[v], 0.6 * R)
        else:
            _ground(ax, scene, v, xl)
        # at rest (dashed)
        # (tower and nacelle fixed; the rotor at rest turns with the rotor, drawn per frame)
        rest, _ = instant_geometry(scene, hist0, 0, 0.0, axes_of[v][0])
        for g in ("tower", "nacelle"):
            for ln in rest[g]:
                ax.plot(*project(ln, axes_of[v]).T, color="#c8c8c8", lw=0.6, ls="--",
                        zorder=1)
        rest_c[v] = ax.add_collection(LineCollection([], colors="#c8c8c8", linewidths=0.6,
                                                     linestyles="--", zorder=1))
        colls[v] = {g: ax.add_collection(LineCollection([], colors=col, linewidths=lw,
                                                         zorder=zo))
                    for g, col, lw, zo in (("tower", TOWER_COLOR, 1.3, 3),
                                           ("nacelle", NACELLE_COLOR, 1.3, 4),
                                           ("hub", NACELLE_COLOR, 1.3, 5),
                                           ("blades", BLADE_COLOR, 1.0, 6),
                                           ("blade1", BLADE1_COLOR, 1.3, 7))}
        ring_c[v] = ax.add_collection(LineCollection([], cmap=RING_CMAP, linewidths=3.0,
                                                     zorder=2, alpha=0.9))
        ring_c[v].set_clim(-vlim, vlim)
    views["3d"].set_title("3-D view from upwind and to the side (to scale, no perspective)",
                          fontsize=9.5, color=INK, y=0.98)
    views["side"].set_title("side view, wind from the left", fontsize=9.5, color=INK)
    views["face"].set_title("rotor seen from upwind (turns clockwise)", fontsize=9.5,
                            color=INK)
    cax = fig.add_axes([0.73, 0.425, 0.20, 0.011])
    cb = fig.colorbar(ring_c["face"], cax=cax, orientation="horizontal")
    cb.set_ticks([-vlim, 0, vlim])
    cb.set_ticklabels(["upwind", "0", "downwind"] if comp == "out" else
                      ["against rotation", "0", "with rotation"])
    cb.ax.tick_params(labelsize=7.5, length=2)
    cax.set_title("tip ring (path of the blade tips): color = elastic %s tip deflection"
                  % ("out-of-plane" if comp == "out" else "in-plane"), fontsize=7.5,
                  color=INK2, pad=2)
    # traces
    # each trace divided by the largest of the four; a small one is magnified by a round
    # factor (stated in the legend) so that its frequency can be seen
    peak = max(np.abs(v_).max() for v_ in tr.values())
    for (nm, y), col in zip(tr.items(), tr_col):
        mag = trace_magnification(np.abs(y).max() / peak)
        ax_tr.plot(t_tr, mag * y / peak, color=col, lw=1.3,
                   label=nm + ("  (x %g)" % mag if mag > 1 else ""))
    ax_tr.set_xlim(0, T_real)
    ax_tr.set_ylim(-1.1, 1.1)
    ax_tr.set_xlabel("real time t (s)", fontsize=8.5)
    ax_tr.set_ylabel("displacement /\nlargest of the four (-)", fontsize=8.5)
    ax_tr.tick_params(labelsize=8)
    ax_tr.grid(True, color="#ececec", lw=0.7)
    ax_tr.legend(fontsize=7, loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=2,
                 frameon=False, borderaxespad=0.2)
    ax_tr.set_title("what blade 1 and the tower top feel (blade: elastic, in its own "
                    "frame)", fontsize=9, color=INK, y=1.27)
    cursor = ax_tr.axvline(0.0, color=INK, lw=0.9)
    clock = fig.text(0.455, 0.075, "", fontsize=9, color=INK2)
    tw_note = fig.text(0.01, 0.045, "", fontsize=8, color=INK2)
    speed = ("real time" if slow >= 0.999 else "shown %.2g x slower than real time"
             % (1 / slow))
    fig.text(0.01, 0.015,
             "Gray-blue: tower (true diameter); magenta: nacelle, hub; dark gray: blades "
             "(chords to scale), orange: blade 1; dashed: at rest.  Motion exaggerated: the "
             "largest displacement is drawn as %.0f %% of the tip radius (%.1f m).  %s."
             % (100 * amp_frac, amp_frac * R, speed), fontsize=8, color=INK2)

    def draw(k):
        for v in views:
            g, tws = instant_geometry(scene, hist, k, A, axes_of[v][0], max_twist_deg,
                                      rings[k])
            for name, c in colls[v].items():
                c.set_segments([project(ln, axes_of[v]) for ln in g[name]])
            g0, _ = instant_geometry(scene, hist0, k, 0.0, axes_of[v][0])
            rest_c[v].set_segments([project(ln, axes_of[v]) for name in
                                    ("hub", "blade1", "blades") for ln in g0[name]])
            P, val = g["ring"]
            xy = project(P, axes_of[v])
            ring_c[v].set_segments(np.stack([xy[:-1], xy[1:]], axis=1))
            ring_c[v].set_array(0.5 * (val[:-1] + val[1:]))
        cursor.set_xdata([t[k], t[k]])
        clock.set_text("t = %.2f s real time (rotor azimuth %.0f deg)"
                       % (t[k], np.rad2deg(hist["psi"][k]) % 360))
        tw_note.set_text("" if tws >= 1 else "Blade twist drawn %.0f %% of the exaggerated "
                         "value (capped at %.0f deg)." % (100 * tws, max_twist_deg))
        return tws

    info = {"slow": slow, "T_real_s": T_real, "A": A}
    if still:
        info["twist_scale"] = draw(0)
        return fig, info
    from matplotlib.animation import FFMpegWriter
    path = Path(path)
    tmp = path.with_name(path.stem + ".partial" + path.suffix)
    writer = FFMpegWriter(fps=fps, bitrate=3000, codec="h264",
                          extra_args=["-pix_fmt", "yuv420p"])
    tws_min = 1.0
    with writer.saving(fig, str(tmp), dpi):
        for k in range(n_fr):
            tws_min = min(tws_min, draw(k))
            writer.grab_frame()
    plt.close(fig)
    try:
        os.replace(tmp, path)
    except PermissionError:
        path = path.with_name(path.stem + "_new" + path.suffix)
        os.replace(tmp, path)
    info["twist_scale"] = tws_min
    return path, info


def trace_magnification(ratio):
    """Round factor 1, 2, 5, 10, 20, 50 ... (at most 1000) that brings a trace whose peak is
    `ratio` of the largest to between 0.2 and 1 of the plot height; 1 for ratio >= 0.2
    or a trace that is zero to round-off (ratio < 1e-6)."""
    if ratio >= 0.2 or ratio < 1e-6:
        return 1
    for m in (2, 5, 10, 20, 50, 100, 200, 500, 1000):
        if ratio * m >= 0.2 and ratio * m <= 1.0:
            return m
    return 1000


def _zero_like(hist):
    """A history with all motion zero (the structure at rest at the first instant)."""
    return {k: (np.zeros_like(v) if k in ("tower_u", "s_nac", "s_rot", "blade_el",
                                          "blade_u", "blade_x") else v)
            for k, v in hist.items()}


# ---------------------------------------------------------------------------
# 5. Stills: the mode atlas
# ---------------------------------------------------------------------------
def draw_mode_still(ax, scene, still, view="3d"):
    """One mode in one view as a still: the rotor frozen at azimuth 0 and the mode at the
    phases of still["hist"] (dark: phase 0, lighter: later), with the tip ring of phase 0,
    still["ring"] = (P0, U, values).  still["A"]: display amplitude.  Returns A."""
    from matplotlib.collections import LineCollection
    hist, A, ring = still["hist"], still["A"], still["ring"]
    n_phase = len(hist["psi"])
    R = scene["rna"]["tip_radius_m"]
    axes = view_axes(view)
    xl, yl = _limits(scene, axes, 0.02, ground_half=0.6 * R if view == "3d" else None)
    ax.set_xlim(*xl)
    ax.set_ylim(*yl)
    ax.set_aspect("equal")
    ax.axis("off")
    if view == "3d":
        _ground_3d(ax, scene, axes, 0.6 * R)
    rest, _ = instant_geometry(scene, _zero_like(hist), 0, 0.0, axes[0])
    for g in ("tower", "nacelle", "hub", "blade1", "blades"):
        for ln in rest[g]:
            ax.plot(*project(ln, axes).T, color="#d0d0d0", lw=0.5, ls="--", zorder=1)
    for k in range(n_phase):
        g, _ = instant_geometry(scene, hist, k, A, axes[0], ring=ring if k == 0 else None)
        a = 1.0 if k == 0 else 0.25
        for name, col in (("tower", TOWER_COLOR), ("nacelle", NACELLE_COLOR),
                          ("hub", NACELLE_COLOR), ("blades", BLADE_COLOR),
                          ("blade1", BLADE1_COLOR)):
            ax.add_collection(LineCollection([project(ln, axes) for ln in g[name]],
                                             colors=col, linewidths=0.9, alpha=a, zorder=3))
        if k == 0:
            P, val = g["ring"]
            xy = project(P, axes)
            lc = LineCollection(np.stack([xy[:-1], xy[1:]], axis=1), cmap=RING_CMAP,
                                linewidths=2.2, zorder=2)
            lc.set_array(0.5 * (val[:-1] + val[1:]))
            vl = max(np.abs(val).max(), 0.05)
            lc.set_clim(-vl, vl)
            ax.add_collection(lc)
    return A
