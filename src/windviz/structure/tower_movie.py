"""
windviz.structure.tower_movie -- MP4 movies (and stills) of the modes of a wind-turbine support
structure carrying its rotor-nacelle assembly, drawn to scale from a "scene" description.

Purpose
-------
The tower counterpart of windviz.structure.beam_movie (tdyn step 1): a 2 x 2 grid of modes (1st and 2nd
fore-aft, 1st and 2nd side-side), with the tower drawn at its real diameter, the RNA as a
rigid body (schematic nacelle box at the published center of mass, hub, rotor), and
symbols that show how the structure is supported at its base.  Two styles as in step 1:
"slowed" (all modes at one display frequency) and "realtime_blur" (real frequency, each
frame the average over an exposure window).

Scene (plain JSON-able dict, built from the model by turbine_dynamics' tdyn.viz.tower_movie.tower_scene; how each toggle changes
it is planned in docs/PLAN.md section 8):
    tower       z_m, D_m (outline), base_z_m, top_z_m, mass_t
    base        kind "clamp" (FOUNDATION = rigid) or "springs" (FOUNDATION = springs: a
                footing block or pile stub that moves with the base node, on lateral and
                vertical spring symbols; stiffness values in the label); setting "ground"
                (onshore) or "seabed" (offshore)
    water       depth_m (offshore only), transition_piece_z_m, transition_piece_t
    rna         hub center, tip and hub radius, tilt, cone, nacelle center of mass, masses;
                hinge (NACELLE_FLEXIBILITY = tilt_yaw: a hinge circle at the yaw bearing,
                the nacelle and rotor turn on it), drivetrain (DRIVETRAIN_TORSION = on: a
                shaft spring; the rotor turns about the shaft, seen in the face-on view),
                generator, spring values
    text        title, model summary lines
Motion of a mode, scaled by the display amplitude S (m per unit shape, illustrative):
    tower centerline      h(z) = S a u(z)            (u = u1 fore-aft or -u2 side-side)
    RNA (rigid body)      p' = p_top + S a u_top + R(S a theta_top) (p - p_top)
with the exact rotation R (so the drawn RNA keeps its shape at large display amplitude);
foundation block (springs): p' = p_base + S a u_base + R(S a theta_base) (p - p_base);
nacelle hinge: the RNA turns by theta_top + h_tilt (fore-aft view); yaw (tower torsion th3
+ h_yaw = psi) shifts a point at downwind distance x sideways by y = psi x, i.e.
h = -psi x (side-side view); rotor spin phi_r (about +x, clockwise seen from upwind) turns
the rotor about the hub center (side-side view).  Modes whose own
coordinate is an angle (torsion, drivetrain, nacelle tilt / yaw) are drawn with an angular
display amplitude (rad) instead of S.
Views (screen coordinates (h, z), h to the viewer's right):
  fore-aft   seen from the side, wind from the left: h = x (downwind); a positive th2 turns
             +z toward +x = +h;
  side-side  seen from upwind, looking downwind: h = -y (y points to the left looking
             downwind, IEC 61400 / OpenFAST); a positive th1 turns +z toward -y = +h, and
             a positive rotor spin about +x turns blade 1 toward +h (clockwise on screen).
So one rotation formula serves both views.  (Before 2026-12-07 the side-side panels
plotted +y to the right: a mirror image of the view from upwind; BACKLOG task 17.)

Inputs: a modes result (z_m, shapes, freq_Hz, labels, rna_dofs; tdyn.structures.tower.tower_modes)
and the scene.  Physics (modes, foundation springs) stays in turbine_dynamics (windviz docs/PLAN.md
decision 5a); this module only draws.
Outputs: MP4 files (ffmpeg from windviz.movie.ffmpeg_path) or matplotlib figures.  Units: m, s.
Packages: numpy, matplotlib.
"""

import os
from pathlib import Path

import numpy as np

from windviz.structure.beam_movie import display_frequencies, exposure_times, per_sample_alpha

PANELS = (("1st fore-aft", "fore-aft"), ("1st side-side", "side-side"),
          ("2nd fore-aft", "fore-aft"), ("2nd side-side", "side-side"))
ANGULAR_KINDS = ("torsion", "drivetrain", "nacelle tilt", "nacelle yaw")
INK, INK2 = "#1f1f1f", "#6b6b6b"
TOWER_COLOR = "#455a64"
RNA_COLOR = "#d81b60"
BASE_COLOR = "#6d4c41"          # foundation block and springs


# ---------------------------------------------------------------------------
# 1. Geometry (pure functions)
# ---------------------------------------------------------------------------
def rna_lines(rna, view):
    """Polylines of the RNA in tower-top coordinates of a view: (horizontal, vertical) =
    (x downwind, z) for "fore-aft", (h = -y, z) for "side-side" (module header): the
    nacelle group followed by
    the rotor group of rna_groups."""
    nac, rot = rna_groups(rna, view)
    return nac + rot


def rna_groups(rna, view):
    """(nacelle lines, rotor lines) of the RNA in a view (rna_lines).  Nacelle: schematic
    box (its center at the published nacelle center of mass), plus a hinge circle at the
    yaw bearing (rna["hinge"]) and a shaft torsion spring (rna["drivetrain"], fore-aft
    view).  Rotor: hub circle and N blades (blade 1 up): edge-on in the fore-aft view
    (blades projected on the vertical), face-on in the side-side view."""
    hub = np.asarray(rna["hub_m"], float)
    R, Rh = rna["tip_radius_m"], rna["hub_radius_m"]
    tilt, cone = rna["tilt_rad"], rna["cone_rad"]
    cn = np.asarray(rna["nacelle_cm_m"], float)
    nac, lines = [], []
    th = np.linspace(0, 2 * np.pi, 40)
    if rna.get("hinge"):
        nac.append(np.column_stack([0.45 * Rh * np.cos(th), 0.45 * Rh * np.sin(th)]))
    if view == "fore-aft":
        x0, x1 = hub[0] + 0.8 * Rh, 2 * cn[0] - (hub[0] + 0.8 * Rh)
        x0, x1 = min(x0, x1, -0.5 * Rh), max(x0, x1, 0.5 * Rh)
        h = max(2 * cn[2], hub[2] + Rh)
        nac.insert(0, np.array([[x0, 0], [x1, 0], [x1, h], [x0, h], [x0, 0]]))
        if rna.get("drivetrain"):
            a = hub[0] + np.sign(-hub[0]) * Rh
            nac.append(zigzag([a, hub[2]], [a + np.sign(-hub[0]) * 3 * Rh, hub[2]], n=4,
                              width=0.35 * Rh))
        lines.append(np.column_stack([hub[0] + Rh * np.cos(th), hub[2] + Rh * np.sin(th)]))
        # rotor plane: in-plane "up" direction, tilted with the shaft; cone tips upwind
        up = np.array([np.sin(tilt), np.cos(tilt)])
        upwind = np.array([-np.cos(tilt), np.sin(tilt)])
        h2 = hub[[0, 2]]
        nb = int(rna.get("n_blades", 3))
        # edge-on: blade i projects to cos(psi_i) of its length; equal projections overlap
        for s in np.unique(np.round(np.cos(2 * np.pi * np.arange(nb) / nb), 9)):
            tip = h2 + s * R * np.cos(cone) * up + abs(R * np.sin(cone)) * upwind
            lines.append(np.array([h2, tip]))
    else:
        w, h = max(abs(cn[0]), 1.5 * Rh), max(2 * cn[2], hub[2] + Rh)
        nac.insert(0, np.array([[-0.6 * w, 0], [0.6 * w, 0], [0.6 * w, h], [-0.6 * w, h],
                                [-0.6 * w, 0]]))
        c = np.array([0.0, hub[2]])
        lines.append(np.column_stack([Rh * np.cos(th), c[1] + Rh * np.sin(th)]))
        nb = int(rna.get("n_blades", 3))
        for az in 2 * np.pi * np.arange(nb) / nb:
            # blade at azimuth az about +x: y = -R sin(az), so h = -y = +R sin(az)
            d = np.array([np.sin(az), np.cos(az)])
            lines.append(np.array([c + Rh * d, c + R * np.cos(cone) * d]))
    return nac, lines


def rotate_view(p, theta, view):
    """Rotate points p (n, 2) of a view (screen coordinates (h, z)) by the rotation theta
    (rad) that turns +z toward +h: th2 in the fore-aft view (h = x), th1 or the rotor spin
    in the side-side view (h = -y) (module header).  The same formula for both views."""
    if view not in ("fore-aft", "side-side"):
        raise ValueError("view must be 'fore-aft' or 'side-side'")
    c, s = np.cos(theta), np.sin(theta)
    return np.column_stack([c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]])


def frame_lines(scene, res, j, view, amp):
    """All moving polylines (tower edges, centerline, RNA) of mode j displaced by amp (m
    per unit shape x phase) in a view.  Returns (tower_lines, rna_lines)."""
    tw = scene["tower"]
    z, D = np.asarray(tw["z_m"]), np.asarray(tw["D_m"])
    sh = np.asarray(res["shapes"])[j]
    dof_u, dof_th = (0, 4) if view == "fore-aft" else (1, 3)
    sgn = 1.0 if view == "fore-aft" else -1.0             # h = x, or h = -y
    u = sgn * amp * sh[:, dof_u]
    tower = [np.column_stack([u - D / 2, z]), np.column_stack([u + D / 2, z]),
             np.column_stack([u, z])]
    theta = amp * sh[-1, dof_th]
    top = np.array([u[-1], z[-1]])
    names = list(res.get("rna_dof_names", []))
    ex = dict(zip(names, amp * np.asarray(res["rna_dofs"])[j])) if names else {}
    rna = scene["rna"]
    nac, rot = rna_groups(rna, view)
    if view == "fore-aft":
        theta = theta + ex.get("h_tilt", 0.0)            # nacelle tilt on its hinge
    else:
        psi = amp * sh[-1, 5] + ex.get("h_yaw", 0.0)      # yaw: tower torsion + hinge
        phi = ex.get("phi_r", 0.0)                        # rotor spin on the drivetrain
        c = np.array([0.0, rna["hub_m"][2]])
        rot = [c + rotate_view(ln - c, phi, view) for ln in rot]
        rot = [ln + np.array([-psi * rna["hub_m"][0], 0.0]) for ln in rot]
        nac = [ln + np.array([-psi * rna["nacelle_cm_m"][0], 0.0]) for ln in nac]
    moved = [top + rotate_view(ln, theta, view) for ln in nac + rot]
    return tower, moved


def panel_scale(res, j, S, ang):
    """Display amplitude of mode j: S (m per unit shape) for modes scaled by a
    displacement, ang (rad) for modes scaled by an angle (ANGULAR_KINDS)."""
    return ang if res["labels"][j].split(" ", 1)[1] in ANGULAR_KINDS else S


def ground_depth(scene):
    """Depth (m) of the ground band drawn under the base: room for the footing or pile
    stub and its springs when FOUNDATION = springs."""
    tw, b = scene["tower"], scene["base"]
    H = tw["top_z_m"] - tw["base_z_m"]
    if b["kind"] != "springs":
        return 0.06 * H
    _, d, gap = _block_size(scene)
    return d + 1.6 * gap


def _block_size(scene):
    """Drawn half-width, depth and spring gap (m) of the foundation.  SCHEMATIC, not to
    scale (a 3 m deep footing under a 90 m tower would be a few pixels): onshore footing
    half-width max(r0, 25 % of the panel half-width), depth 5 % of the height; offshore
    pile stub at its true radius, depth 10 % of the height; gap 6 % of the height.  The
    label gives the real dimensions."""
    tw, b, rna = scene["tower"], scene["base"], scene["rna"]
    H = tw["top_z_m"] - tw["base_z_m"]
    if b["setting"] == "seabed":
        return b["radius_m"], 0.10 * H, 0.06 * H
    return max(b["radius_m"], 0.25 * 1.12 * rna["tip_radius_m"]), 0.05 * H, 0.06 * H


def zigzag(p0, p1, n=6, width=1.0):
    """Polyline of a coil-spring symbol from p0 to p1 (n zigzags of half-width `width`),
    with straight leads at both ends."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = np.hypot(*d)
    e = d / L
    nrm = np.array([-e[1], e[0]])
    s = np.concatenate([[0.0, 0.15], 0.15 + 0.7 * (np.arange(1, 2 * n) / (2 * n)), [0.85, 1.0]])
    off = np.zeros_like(s)
    off[2:-2] = width * np.where(np.arange(2 * n - 1) % 2 == 0, 1.0, -1.0)
    return p0 + np.outer(s * L, e) + np.outer(off, nrm)


def base_lines(scene, res, j, view, amp):
    """Moving polylines of the foundation (FOUNDATION = springs) in a view: the footing
    block or pile stub (rigid, carried by the base node's displacement and rotation), two
    lateral springs to the pit walls and two vertical springs to the pit floor (together
    they stand for the lateral and rocking stiffness).  [] for a clamped base."""
    b = scene["base"]
    if b["kind"] != "springs":
        return []
    tw = scene["tower"]
    sh = np.asarray(res["shapes"])[j]
    dof_u, dof_th = (0, 4) if view == "fore-aft" else (1, 3)
    sgn = 1.0 if view == "fore-aft" else -1.0             # h = x, or h = -y
    u, th = sgn * amp * sh[0, dof_u], amp * sh[0, dof_th]
    r0, d, gap = _block_size(scene)
    org = np.array([u, tw["base_z_m"]])
    move = lambda pts: org + rotate_view(np.asarray(pts, float), th, view)   # noqa: E731
    block = move([[-r0, 0], [r0, 0], [r0, -d], [-r0, -d], [-r0, 0]])
    zb = tw["base_z_m"]
    lines = [block]
    for sgn in (-1.0, 1.0):
        lines.append(zigzag(move([[sgn * r0, -d / 2]])[0], [sgn * (r0 + gap), zb - d / 2],
                            n=4, width=min(0.22 * d, 0.25 * gap)))
        lines.append(zigzag(move([[sgn * 0.6 * r0, -d]])[0], [sgn * 0.6 * r0, zb - d - gap],
                            n=4, width=0.25 * gap))
    return lines


# ---------------------------------------------------------------------------
# 2. Drawing
# ---------------------------------------------------------------------------
def _static(ax, scene, view, span):
    """Base, water and fixed labels of a panel."""
    from matplotlib.patches import Rectangle
    tw = scene["tower"]
    zb = tw["base_z_m"]
    w = span
    b = scene["base"]
    if scene["water"] is not None:
        ax.add_patch(Rectangle((-w, zb), 2 * w, -zb, color="#bbdefb", zorder=0))
        ax.axhline(0.0, color="#1e88e5", lw=1)
        ax.text(-0.97 * w, 1.0, "sea level", fontsize=7, color="#1e88e5", va="bottom")
        zt = scene["water"]["transition_piece_z_m"]
        ax.plot([-6, 6], [zt, zt], color=INK, lw=3, zorder=3)
        ax.text(7, zt, "transition piece %.0f t" % scene["water"]["transition_piece_t"],
                fontsize=7, va="center", color=INK2)
    gd = ground_depth(scene)
    ax.add_patch(Rectangle((-w, zb - gd), 2 * w, gd, facecolor="#d7ccc8",
                           edgecolor="#5d4037", hatch="///", lw=0.8, zorder=1))
    if b["kind"] == "springs":
        # a pit cleared in the soil hatch holds the footing (or pile stub) and its springs
        r0, d, gap = _block_size(scene)
        ax.add_patch(Rectangle((-r0 - gap, zb - d - gap), 2 * (r0 + gap), d + gap,
                               facecolor="white", edgecolor="#5d4037", lw=0.8, zorder=1.5))
        what = ("pile %.0f m diameter, embedded %.0f m" % (2 * b["radius_m"],
                                                        b["embedment_m"])
                if b["setting"] == "seabed" else
                "footing %.0f m diameter, %.0f m deep" % (2 * b["radius_m"],
                                                         b["embedment_m"]))
        text = ("%s on soil springs (FOUNDATION = springs)\n%s (drawn schematically)\n"
                "G = %.0f MPa:  k_x = %.3g GN/m,  k_psi = %.3g GN m/rad"
                % (b["setting"], what, b["G_Pa"] / 1e6, b["kx_N_m"] / 1e9,
                   b["kpsi_Nm_rad"] / 1e9))
        ax.text(0, zb - gd - 0.004 * (tw["top_z_m"] - zb), text, fontsize=7, ha="center",
                va="top", color="#3e2723")
    else:
        ax.text(0, zb - gd / 2, "%s: clamped (FOUNDATION = %s)" % (b["setting"],
                                                                  b["foundation"]),
                fontsize=7.5, ha="center", va="center", color="#3e2723", zorder=2,
                bbox=dict(facecolor="white", edgecolor="none", alpha=0.7, pad=1))


def _setup(scene, modes_res, amplitudes, title, subtitle, dpi):
    import matplotlib.pyplot as plt
    tw, rna = scene["tower"], scene["rna"]
    H = tw["top_z_m"] - tw["base_z_m"]
    span = 1.12 * rna["tip_radius_m"]          # the whole rotor fits across the panel
    fig, axs = plt.subplots(2, 2, figsize=(11, 12.5), dpi=dpi)
    fig.subplots_adjust(left=0.04, right=0.98, bottom=0.07, top=0.86, wspace=0.08,
                        hspace=0.16)
    fig.suptitle(title, fontsize=13, color=INK, y=0.985)
    fig.text(0.5, 0.955, subtitle, ha="center", va="top", fontsize=8.8, color=INK2,
             wrap=True)
    lo = tw["base_z_m"] - ground_depth(scene) - (0.075 if scene["base"]["kind"] == "springs"
                                                 else 0.01) * H
    hi = tw["top_z_m"] + rna["hub_m"][2] + 1.05 * rna["tip_radius_m"]
    for ax in axs.ravel():
        ax.set_xlim(-span, span)
        ax.set_ylim(lo, hi)
        ax.set_aspect("equal")
        ax.axis("off")
    return fig, axs, span


def _labels(ax, scene, view, res, j, f_disp, style):
    rna, tw = scene["rna"], scene["tower"]
    f = res["freq_Hz"][j]
    speed = ("real time" if style == "realtime_blur" else
             ("shown %.3g x slower" % (f / f_disp) if f > f_disp else
              "shown %.3g x faster" % (f_disp / f)))
    ax.set_title("%s, %.3f Hz  (%s)\nview: %s" % (res["labels"][j], f, speed,
                 "from the side, wind from the left" if view == "fore-aft"
                 else "from upwind, looking downwind"), fontsize=9.5, color=INK)
    # annotations in axes coordinates so they never collide with the moving rotor
    if rna.get("hinge") or rna.get("drivetrain"):
        parts = ((["nacelle on tilt/yaw springs (hinge circle)"] if rna.get("hinge") else [])
                 + (["rotor on the drivetrain spring, generator %s"
                     % rna["springs"].get("generator", "braked")] if rna.get("drivetrain")
                    else ["rotor locked"]))
        what = "RNA %.0f t (rotor %.0f t + nacelle %.0f t):\n%s" % (
            rna["mass_t"], rna["rotor_t"], rna["nacelle_t"], ";\n".join(parts))
    else:
        what = "RNA %.0f t, rigid body\n(rotor %.0f t + nacelle %.0f t;\nrotor locked)" % (
            rna["mass_t"], rna["rotor_t"], rna["nacelle_t"])
    ax.text(0.01, 0.99, what,
            fontsize=7.5, ha="left", va="top", color=RNA_COLOR, transform=ax.transAxes)
    ax.text(0.99, 0.30, "tower%s %.0f t\n(drawn to scale)"
            % (" + monopile" if scene["water"] is not None else "", tw["mass_t"]),
            fontsize=7.5, ha="right", color=TOWER_COLOR, transform=ax.transAxes)


def render_tower_movie(path, scene, res, amplitudes=(1.0, 1.0, 0.5, 0.5), style="slowed",
                       fps=30, duration_s=8.0, f_display=0.5, t_int=0.1, n_blur=24,
                       amp_frac=0.06, title="", subtitle="", dpi=100, panels=PANELS,
                       ang_amp=0.35):
    """2 x 2 MP4 of four modes (default: 1st/2nd fore-aft and side-side; panels: four
    (label, view) pairs) (module header).  amp_frac: largest drawn tower displacement for
    amplitude 1, as a fraction of the height; ang_amp: drawn angle (rad) for amplitude 1
    of modes scaled by an angle (ANGULAR_KINDS)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from windviz.movie import ffmpeg_path
    matplotlib.rcParams["animation.ffmpeg_path"] = ffmpeg_path()
    from matplotlib.collections import LineCollection

    tw = scene["tower"]
    H = tw["top_z_m"] - tw["base_z_m"]
    idx = [res["labels"].index(lab) for lab, _ in panels]
    f = np.array([res["freq_Hz"][j] for j in idx])
    f_disp = display_frequencies(f, style, f_display)
    blur = style == "realtime_blur"
    n_s = n_blur if blur else 1
    alpha = per_sample_alpha(0.9, n_s) if blur else 1.0
    fig, axs, span = _setup(scene, res, amplitudes, title, subtitle, dpi)
    colls = []
    for k, (ax, (lab, view)) in enumerate(zip(axs.ravel(), panels)):
        _static(ax, scene, view, span)
        for ln in frame_lines(scene, res, idx[k], view, 0.0)[0][:2]:
            ax.plot(*ln.T, color="#cfcfcf", lw=0.8, ls="--", zorder=2)     # at rest
        ct = LineCollection([], colors=TOWER_COLOR, linewidths=1.6, alpha=alpha, zorder=4)
        cr = LineCollection([], colors=RNA_COLOR, linewidths=1.6, alpha=alpha, zorder=5)
        cb = LineCollection([], colors=BASE_COLOR, linewidths=1.4, alpha=alpha, zorder=4)
        ax.add_collection(ct)
        ax.add_collection(cr)
        ax.add_collection(cb)
        colls.append((ct, cr, cb))
        _labels(ax, scene, view, res, idx[k], f_disp[k], style)
    clock = fig.text(0.98, 0.045, "", ha="right", fontsize=9, color=INK2)   # above the footer
    fig.text(0.02, 0.02, "Gray: tower edges (true diameter), magenta: RNA, %sdashed: at rest.\n"
             "Amplitudes illustrative (%s); displacements exaggerated, largest = %.0f %% "
             "of the height%s." % ("brown: foundation, " if scene["base"]["kind"] == "springs"
                                   else "", ", ".join("%g" % a for a in amplitudes),
                                   100 * amp_frac,
                                   "; angle modes %.2f rad" % ang_amp
                                   if any(lab.split(" ", 1)[1] in ANGULAR_KINDS
                                          for lab, _ in panels) else ""),
             fontsize=8, color=INK2)
    path = Path(path)
    tmp = path.with_name(path.stem + ".partial" + path.suffix)
    writer = FFMpegWriter(fps=fps, bitrate=2400, codec="h264",
                          extra_args=["-pix_fmt", "yuv420p"])
    S = amp_frac * H
    scale = [panel_scale(res, j, S, ang_amp) for j in idx]
    with writer.saving(fig, str(tmp), dpi):
        for i in range(int(round(duration_s * fps))):
            t = i / fps
            times = exposure_times(t, t_int if blur else 0.0, n_s)
            for k, (ct, cr, cb) in enumerate(colls):
                view = panels[k][1]
                segs_t, segs_r, segs_b = [], [], []
                for tt in times:
                    a = scale[k] * amplitudes[k] * np.sin(2 * np.pi * f_disp[k] * tt)
                    tl, rl = frame_lines(scene, res, idx[k], view, a)
                    segs_t += tl
                    segs_r += rl
                    segs_b += base_lines(scene, res, idx[k], view, a)
                ct.set_segments(segs_t)
                cr.set_segments(segs_r)
                cb.set_segments(segs_b)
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


def draw_tower_still(scene, res, amplitudes=(1.0, 1.0, 0.5, 0.5), amp_frac=0.06, title="",
                     subtitle="", dpi=100, panels=PANELS, ang_amp=0.35):
    """The movie's layout at both turning points (dark +1, light -1): a still image."""
    tw = scene["tower"]
    S = amp_frac * (tw["top_z_m"] - tw["base_z_m"])
    idx = [res["labels"].index(lab) for lab, _ in panels]
    fig, axs, span = _setup(scene, res, amplitudes, title, subtitle, dpi)
    for k, (ax, (lab, view)) in enumerate(zip(axs.ravel(), panels)):
        _static(ax, scene, view, span)
        Sk = panel_scale(res, idx[k], S, ang_amp)
        for sgn, a in ((1.0, 1.0), (-1.0, 0.35)):
            tl, rl = frame_lines(scene, res, idx[k], view, sgn * Sk * amplitudes[k])
            for ln in tl:
                ax.plot(*ln.T, color=TOWER_COLOR, lw=1.6, alpha=a, zorder=4)
            for ln in rl:
                ax.plot(*ln.T, color=RNA_COLOR, lw=1.6, alpha=a, zorder=5)
            for ln in base_lines(scene, res, idx[k], view, sgn * Sk * amplitudes[k]):
                ax.plot(*ln.T, color=BASE_COLOR, lw=1.4, alpha=a, zorder=4)
        _labels(ax, scene, view, res, idx[k], 0.5, "slowed")
    return fig
