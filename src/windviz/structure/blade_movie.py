"""
windviz.structure.blade_movie -- MP4 movies and still frames of one blade mode, drawn as chord lines
(airfoil chords) seen in three views:

  "tip"           looking from the tip toward the root, along -x3: the chords at a few
                  stations; flap (x1) up, edge (x2) across.  Shows flap, edge AND twist.
  "along chord"   looking along the chord direction of the section at 0.5 R: the span runs
                  across, the chord-normal direction up.  Shows flap-type motion and twist
                  (leading and trailing edges move apart vertically when the section twists).
  "normal chord"  looking normal to the chord at 0.5 R (planform view): span across, chord
                  direction up; shows edge-type motion.  Twist is (nearly) invisible here: it
                  moves the edges toward the viewer.
Two styles as in windviz.structure.beam_movie: "slowed" (every mode at one display frequency) and
"realtime_blur" (real frequency, each frame the average over an exposure window).

Geometry (small displacements, linear beam of turbine_dynamics' tdyn.structures.blade_beam)
-------------------------------------------------------------------------
At a station r with structural twist beta, the chord runs along the section's x2 axis:
    e_chord = R(beta) e2 = (-sin beta, cos beta, 0),   e_norm = R(beta) e1 (blade frame)
    leading edge  LE0 = r e3 - d_LE e_chord,   trailing edge  TE0 = r e3 + d_TE e_chord
(d_LE, d_TE from the planform, tdyn.sections.planform).  +x2 is taken to point toward the trailing edge:
inferred from the data -- the section centers of mass lie at +x2 (median +0.36 m Sandia,
+0.70 m IEA 15-MW at mid-span), and blade centers of mass lie aft of the pitch axis -- not
stated in the files.  A point p0 of the section, offset a = p0 - r e3 from the axis, moves
with the mode q = [u, theta] as
    p(t) = r e3 + A s u + Rz(A s th3) a + A s (th1 a2 - th2 a1) e3,   s(t) = sin(2 pi f t)
i.e. the section translates with u and turns RIGIDLY by the twist A s th3 (an exact
rotation, so chords keep their length even at the large display amplitudes; to first
order this is p0 + A s (u + theta x a), the beam model's small-rotation motion).  Note:
a positive th3 moves the trailing edge along e3 x e_chord = -e_norm.
A = display amplitude (m per unit mode shape): the smaller of (a) amp_frac x the largest
chord / the largest small-rotation motion of any drawn point and (b) max_twist / max|th3|,
so the drawn twist stays <= max_twist (illustrative, not a real amplitude).
A view is a pair of unit vectors (h, v) in the blade frame; a point is drawn at (p.h, p.v).

Blade scene (plain JSON-able dict; built from the model by turbine_dynamics'
tdyn.viz.blade_movie.blade_scene, which keeps the physics: planform, stations, modes; windviz
docs/PLAN.md decision 5a):
    L_m            blade length (m);  chord_max_m  largest chord (m);  beta_mid_rad  twist at 0.5 L
    freq_Hz        frequency of each mode (Hz)
    out            outline stations: r_m (n,), beta_rad, d_le_m, d_te_m (n,), q (n_modes, n, 6)
    ch             chord stations (STATION_FRACTIONS): the same keys, and foil_pts (n_ch, n_p, 2)
                   = airfoil outline [x1, x2] in the section frame (m)
Output: MP4 (ffmpeg from windviz.movie.ffmpeg_path) or a matplotlib figure.  Units: m, s.
Packages: numpy, matplotlib.
"""

import os
from pathlib import Path

import numpy as np

from windviz.structure.beam_movie import (display_frequencies, exposure_times,
                                 per_sample_alpha)

VIEWS = ("tip", "along chord", "normal chord")
STATION_FRACTIONS = (0.25, 0.5, 0.75, 1.0)     # chord lines drawn at these r / L


# ---------------------------------------------------------------------------
# 1. Geometry (pure functions; tests/unit/test_blade_movie.py)
# ---------------------------------------------------------------------------
def chord_frame(beta_rad):
    """Unit chord and chord-normal vectors (n, 3) in the blade frame for twist beta."""
    b = np.atleast_1d(beta_rad)
    z = np.zeros_like(b)
    return (np.column_stack([-np.sin(b), np.cos(b), z]),
            np.column_stack([np.cos(b), np.sin(b), z]))


def section_points(r, beta_rad, pts, q, amp):
    """Positions (n_r, n_p, 3) of section points given in the section frame, pts (n_r, n_p, 2)
    = [x1, x2] offsets from the axis (x1 along e_norm, x2 along e_chord), for mode motion q
    (n_r, 6) scaled by amp: translation amp u, exact in-plane rotation by amp th3,
    first-order out-of-plane tilt (module header)."""
    r = np.atleast_1d(np.asarray(r, float))
    pts, q = np.asarray(pts, float), np.asarray(q, float)
    e_c, e_n = chord_frame(np.asarray(beta_rad, float))
    a = pts[..., 0:1] * e_n[:, None, :] + pts[..., 1:2] * e_c[:, None, :]    # (n_r, n_p, 3)
    phi = (amp * q[:, 5])[:, None]
    c, s = np.cos(phi), np.sin(phi)
    a_rot = np.stack([c * a[..., 0] - s * a[..., 1], s * a[..., 0] + c * a[..., 1],
                      np.zeros_like(a[..., 0])], axis=-1)
    tilt = amp * (q[:, 3:4] * a[..., 1] - q[:, 4:5] * a[..., 0])
    axis = np.column_stack([np.zeros_like(r), np.zeros_like(r), r])[:, None, :]
    return axis + (amp * q[:, :3])[:, None, :] + a_rot + tilt[..., None] * np.array([0, 0, 1.0])


def edge_points(r, beta_rad, d_le, d_te, q, amp):
    """Leading- and trailing-edge positions (n, 3) at stations r for mode motion q (n, 6)
    scaled by amp (m per unit shape); section_points for the two edge points."""
    d_le, d_te = np.asarray(d_le, float), np.asarray(d_te, float)
    pts = np.stack([np.column_stack([np.zeros_like(d_le), -d_le]),
                    np.column_stack([np.zeros_like(d_te), d_te])], axis=1)
    p = section_points(r, beta_rad, pts, q, amp)
    return p[:, 0, :], p[:, 1, :]


def linear_motion(r, beta_rad, d_le, d_te, q):
    """Small-rotation motion per unit amplitude of the leading and trailing edges,
    u + theta x a (n, 3) each: the beam model's own kinematics."""
    e_c, _ = chord_frame(beta_rad)
    return tuple(q[:, :3] + np.cross(q[:, 3:], a)
                 for a in (-np.asarray(d_le)[:, None] * e_c, np.asarray(d_te)[:, None] * e_c))


def view_axes(view, beta_mid_rad):
    """Screen axes (h, v) of a view, unit vectors in the blade frame (module header)."""
    e_c, e_n = (v[0] for v in chord_frame(beta_mid_rad))
    if view == "tip":            # viewer at +x3 looking toward -x3, flap up: right = -e2
        return np.array([0.0, -1.0, 0.0]), np.array([1.0, 0.0, 0.0])
    if view == "along chord":
        return np.array([0.0, 0.0, 1.0]), e_n
    if view == "normal chord":
        return np.array([0.0, 0.0, 1.0]), e_c
    raise ValueError("view must be one of %s" % ", ".join(VIEWS))


def display_amplitude(scene, j, amp_frac=0.35, max_twist_deg=20.0):
    """Amplitude (m per unit shape): largest small-rotation motion of an edge point =
    amp_frac x the largest chord, unless that turns a section by more than max_twist_deg.
    Evaluated at the scene's outline stations."""
    o = scene["out"]
    q = np.asarray(o["q"], float)[j]
    le, te = linear_motion(np.asarray(o["r_m"], float), np.asarray(o["beta_rad"], float),
                           np.asarray(o["d_le_m"], float), np.asarray(o["d_te_m"], float), q)
    peak = max(np.linalg.norm(le, axis=1).max(), np.linalg.norm(te, axis=1).max())
    amp = amp_frac * float(scene["chord_max_m"]) / peak
    th3 = np.abs(q[:, 5]).max()
    return min(amp, np.deg2rad(max_twist_deg) / th3) if th3 > 0 else amp


def _stations(scene, key, j):
    """r, beta, d_le, d_te, q (mode j) of the outline ("out") or chord ("ch") stations."""
    s = scene[key]
    return (np.asarray(s["r_m"], float), np.asarray(s["beta_rad"], float),
            np.asarray(s["d_le_m"], float), np.asarray(s["d_te_m"], float),
            np.asarray(s["q"], float)[j])


# ---------------------------------------------------------------------------
# 2. Drawing
# ---------------------------------------------------------------------------
STATION_COLORS = ["#b0b0b0", "#808080", "#505050", "#1f1f1f"]   # root light -> tip dark
OUTLINE_COLOR = "#8e24aa"         # LE / TE outline (not a blade or motion color)
LEGEND_TEXT = ("Tip view: airfoil outlines and chords at 25, 50, 75, 100 % span (gray to "
               "black), dot = leading edge.  Side views: purple = leading edge (solid) and "
               "trailing edge (dashed) along the span; strips below = true scale.  Dashed "
               "gray: at rest.  Amplitude illustrative.")
AXES = ("tip", "along chord", "along chord|true", "normal chord", "normal chord|true")


def _view(key):
    return key.split("|")[0]


def _segments(scene, j, amp, phases, views_hv):
    """Polylines per view for each phase s: "outline" (LE and TE lines along the span),
    "chords" (chord lines at the chord stations), "foils" (airfoil outlines there, tip
    view only), each a list of (n_pts, 2) arrays in screen coordinates."""
    r_out, b_out, le_out, te_out, q_out = _stations(scene, "out", j)
    r_ch, b_ch, le_ch, te_ch, q_ch = _stations(scene, "ch", j)
    foil_pts = np.asarray(scene["ch"]["foil_pts"], float)
    out = {v: {"outline": [], "chords": [], "foils": []} for v in views_hv}
    for s in phases:
        le, te = edge_points(r_out, b_out, le_out, te_out, q_out, amp * s)
        lc, tc = edge_points(r_ch, b_ch, le_ch, te_ch, q_ch, amp * s)
        foils = section_points(r_ch, b_ch, foil_pts, q_ch, amp * s)
        for v, (h, w) in views_hv.items():
            if v != "tip":
                out[v]["outline"] += [np.column_stack([le @ h, le @ w]),
                                      np.column_stack([te @ h, te @ w])]
            else:
                out[v]["foils"] += [np.column_stack([f @ h, f @ w]) for f in foils]
            for k in range(len(r_ch)):
                out[v]["chords"].append(np.array([[lc[k] @ h, lc[k] @ w],
                                                  [tc[k] @ h, tc[k] @ w]]))
    return out


def _setup(scene, j, amp, title, subtitle, dpi, figsize=(16, 7.0)):
    """Figure with the three views (side views with true-scale strips below), limits,
    rest geometry and labels."""
    import matplotlib.pyplot as plt
    import matplotlib.ticker
    ink, ink2 = "#1f1f1f", "#6b6b6b"
    views_hv = {v: view_axes(v, float(scene["beta_mid_rad"])) for v in VIEWS}
    fig = plt.figure(figsize=figsize, dpi=dpi)
    gs = fig.add_gridspec(2, 3, width_ratios=[1.25, 1.6, 1.6], height_ratios=[1.0, 0.3],
                          left=0.05, right=0.99, bottom=0.12, top=0.80, wspace=0.18,
                          hspace=0.5)
    axs = {"tip": fig.add_subplot(gs[:, 0]),
           "along chord": fig.add_subplot(gs[0, 1]), "along chord|true": fig.add_subplot(gs[1, 1]),
           "normal chord": fig.add_subplot(gs[0, 2]),
           "normal chord|true": fig.add_subplot(gs[1, 2])}
    fig.suptitle(title, fontsize=13, color=ink, y=0.975)
    fig.text(0.5, 0.925, subtitle, ha="center", va="top", fontsize=9.5, color=ink2)
    ext = _segments(scene, j, amp, [-1.0, 0.0, 1.0], views_hv)
    for key, ax in axs.items():
        e = ext[_view(key)]
        pts = np.vstack(e["outline"] + e["chords"] + e["foils"])
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        pad = 0.08 * (hi - lo) + 1e-9
        ax.set_xlim(lo[0] - pad[0], hi[0] + pad[0])
        ax.set_ylim(lo[1] - pad[1], hi[1] + pad[1])
        ax.grid(True, color="#eeeeee", lw=0.8)
        ax.tick_params(labelsize=8)
    # tip view: square limits around the drawing, equal aspect, so it is never squeezed
    ax = axs["tip"]
    cx, cy = np.mean(ax.get_xlim()), np.mean(ax.get_ylim())
    half = 0.5 * max(np.diff(ax.get_xlim())[0], np.diff(ax.get_ylim())[0])
    ax.set_xlim(cx - half, cx + half)
    ax.set_ylim(cy - half, cy + half)
    ax.set_aspect("equal")
    ax.set(xlabel="edgewise x2 (m); trailing edge left", ylabel="flapwise x1 (m)")
    ax.set_title("view from the tip toward the root\n(airfoils at %s of the span)"
                 % ", ".join("%.0f %%" % (100 * f) for f in STATION_FRACTIONS),
                 fontsize=9.5, color=ink)
    fig.canvas.draw()
    for v, label in (("along chord", "normal to the\n0.5 R chord (m)"),
                     ("normal chord", "along the\n0.5 R chord (m)")):
        ax = axs[v]
        bb = ax.get_window_extent()
        xr, yr = np.diff(ax.get_xlim())[0], np.diff(ax.get_ylim())[0]
        magn = (xr / bb.width) / (yr / bb.height)
        ax.set(ylabel=label)
        ax.set_title("view %s of the section at 0.5 R\n(vertical scale %.0f x the horizontal)"
                     % ("along the chord" if v == "along chord" else "normal to the chord",
                        magn), fontsize=9.5, color=ink)
        tr = axs[v + "|true"]
        tr.set_aspect("equal", adjustable="box", anchor="N")
        tr.set(xlabel="span r (m)")
        tr.yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(2))
        tr.set_title("same view at true scale (no vertical stretch)", fontsize=8.5,
                     color=ink2, loc="left")
    # rest geometry (light, dashed)
    rest = _segments(scene, j, amp, [0.0], views_hv)
    for key, ax in axs.items():
        e = rest[_view(key)]
        for seg in e["outline"] + e["chords"] + e["foils"]:
            ax.plot(seg[:, 0], seg[:, 1], color="#c8c8c8", lw=1, ls="--", zorder=1)
    return fig, axs, views_hv


def render_blade_mode_movie(path, scene, j, style="slowed", fps=30, duration_s=8.0,
                            f_display=0.5, t_int=0.1, n_blur=32, amp_frac=0.35, title="",
                            subtitle="", dpi=100):
    """Write an MP4 of mode j in the three views (module header).  Returns the path."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from matplotlib.collections import LineCollection
    from windviz.movie import ffmpeg_path
    matplotlib.rcParams["animation.ffmpeg_path"] = ffmpeg_path()

    amp = display_amplitude(scene, j, amp_frac)
    f = float(scene["freq_Hz"][j])
    f_disp = float(display_frequencies([f], style, f_display)[0])
    blur = style == "realtime_blur"
    n_s = n_blur if blur else 1
    alpha = per_sample_alpha(0.9, n_s) if blur else 1.0
    fig, axs, views_hv = _setup(scene, j, amp, title, subtitle, dpi)
    art = {}
    for key, ax in axs.items():
        co = LineCollection([], colors=OUTLINE_COLOR, linewidths=1.8, alpha=alpha, zorder=3)
        cf = LineCollection([], linewidths=2.2, alpha=alpha, zorder=4)
        cc = LineCollection([], linewidths=1.0 if key == "tip" else 2.6, alpha=alpha,
                            zorder=4)
        for c in (co, cf, cc):
            ax.add_collection(c)
        dots, = ax.plot([], [], "o", color="#1f1f1f", ms=4, zorder=5)
        art[key] = (co, cf, cc, dots)
    speed = "real time" if blur else ("shown %.3g x slower" % (f / f_disp) if f > f_disp
                                      else "shown %.3g x faster" % (f_disp / f))
    clock = fig.text(0.99, 0.015, "", ha="right", fontsize=9, color="#6b6b6b")
    fig.text(0.01, 0.015, LEGEND_TEXT + "  %s." % speed, fontsize=8.5, color="#6b6b6b",
             wrap=True)
    path = Path(path)
    tmp = path.with_name(path.stem + ".partial" + path.suffix)
    writer = FFMpegWriter(fps=fps, bitrate=2400, codec="h264",
                          extra_args=["-pix_fmt", "yuv420p"])
    n_ch = len(scene["ch"]["r_m"])
    with writer.saving(fig, str(tmp), dpi):
        for i in range(int(round(duration_s * fps))):
            t = i / fps
            s = np.sin(2 * np.pi * f_disp * exposure_times(t, t_int if blur else 0.0, n_s))
            segs = _segments(scene, j, amp, s, views_hv)
            for key, (co, cf, cc, dots) in art.items():
                e = segs[_view(key)]
                co.set_segments(e["outline"])
                co.set_linestyle(["-", "--"] * (len(e["outline"]) // 2))   # LE solid, TE dashed
                cf.set_segments(e["foils"])
                cf.set_color([STATION_COLORS[k % n_ch] for k in range(len(e["foils"]))])
                cc.set_segments(e["chords"])
                cc.set_color([STATION_COLORS[k % n_ch] for k in range(len(e["chords"]))])
                le_now = np.array([seg[0] for seg in e["chords"][-n_ch:]])  # latest instant
                dots.set_data(le_now[:, 0], le_now[:, 1])
            clock.set_text("t = %.2f s (%s)" % (t, "real time" if blur else "display time"))
            writer.grab_frame()
    plt.close(fig)
    try:
        os.replace(tmp, path)
    except PermissionError:
        path = path.with_name(path.stem + "_new" + path.suffix)
        os.replace(tmp, path)
        print("  note: the previous movie is locked (open in a player?); wrote %s instead"
              % path.name)
    return path


def draw_mode_still(scene, j, amp_frac=0.35, title="", subtitle="", dpi=100):
    """Figure of mode j in the three views at both turning points (s = +1 dark, s = -1
    light) over the rest shape: the static counterpart of the movie.  Returns the figure."""
    amp = display_amplitude(scene, j, amp_frac)
    fig, axs, views_hv = _setup(scene, j, amp, title, subtitle, dpi)
    for s, a in ((1.0, 1.0), (-1.0, 0.35)):
        segs = _segments(scene, j, amp, [s], views_hv)
        for key, ax in axs.items():
            e = segs[_view(key)]
            for i, seg in enumerate(e["outline"]):
                ax.plot(seg[:, 0], seg[:, 1], "-" if i % 2 == 0 else "--",
                        color=OUTLINE_COLOR, lw=1.8, alpha=a, zorder=3)
            for k, seg in enumerate(e["foils"]):
                ax.plot(seg[:, 0], seg[:, 1], color=STATION_COLORS[k], lw=2.2, alpha=a,
                        zorder=4)
            for k, seg in enumerate(e["chords"]):
                ax.plot(seg[:, 0], seg[:, 1], color=STATION_COLORS[k],
                        lw=1.0 if key == "tip" else 2.6, alpha=a, zorder=4)
                ax.plot(seg[0, 0], seg[0, 1], "o", color="#1f1f1f", ms=4, alpha=a, zorder=5)
    fig.text(0.01, 0.015, LEGEND_TEXT + "  Dark: one turning point; light: the other.",
             fontsize=8.5, color="#6b6b6b", wrap=True)
    return fig
