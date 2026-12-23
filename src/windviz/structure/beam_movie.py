"""
windviz.structure.beam_movie -- MP4 movies of the bending modes of a vertical beam (cantilever tower),
as a 2 x 2 grid of modes, in two styles:

  "slowed"         every mode is shown at one common display frequency (e.g. 0.5 cycles/s),
                   so its SHAPE is easy to follow; each panel states the real frequency and
                   the slow-down factor.  This is how modal-analysis software animates modes.
  "realtime_blur"  real time, with each frame showing what a camera or the eye records:
                   the beam position averaged over an integration time T_int (~0.1 s for the
                   eye).  Modes much slower than 1/T_int move visibly; faster ones become a
                   steady blurred envelope, darkest at the turning points, where the beam
                   lingers.

Why not real time without blur: a video at F frames/s can only show motion below F/2
(Nyquist).  A faster mode is ALIASED -- sampled at 30 frames/s a 26.3 Hz vibration would
appear as a slow 3.7 Hz one (|26.3 - 30| Hz), a smooth, believable and wrong motion.

Method
------
Lateral deflection of mode n (shape phi_n(x) scaled to max |phi_n| = 1):
    w(x, t) = sum over panels:  A_n * S * phi_n(x) * sin(2 pi f_disp,n t)
with A_n the illustrative amplitude of the mode, S the display scale (m per unit amplitude,
exaggerated so the motion is visible), and f_disp,n = f_display ("slowed") or the real
frequency f_n ("realtime_blur").
Blur: the eye or a camera with exposure T_int integrates intensity over [t - T_int, t].
It is approximated by drawing the beam at Ns equally spaced instants in that window, each
with opacity a = 1 - (1 - a_tot)^(1/Ns), so a beam that stays put builds up opacity a_tot
and a fast one spreads the same ink over its envelope.  The visual integration time of
~50-100 ms (Bloch's law critical duration) is from training data, not checked here.

Inputs: plain data (lists or arrays): x_m (stations, m), shapes (n_modes, n_x), freqs_Hz,
amplitudes, beam width (m, drawn to scale), text.  Output: an MP4 file (ffmpeg from imageio-ffmpeg,
windviz.movie.ffmpeg_path, through matplotlib.animation.FFMpegWriter).
Packages: numpy, matplotlib.
"""

import os
from pathlib import Path

import numpy as np

STYLES = ("slowed", "realtime_blur")


# ---------------------------------------------------------------------------
# 1. Motion (pure functions; tested in turbine_dynamics tests/unit/test_beam_movie.py)
# ---------------------------------------------------------------------------
def display_frequencies(freqs_Hz, style, f_display=0.5):
    """Frequencies (Hz) at which each mode is animated: f_display for 'slowed', the real
    frequencies for 'realtime_blur'."""
    freqs = np.asarray(freqs_Hz, dtype=float)
    if style == "slowed":
        return np.full_like(freqs, f_display)
    if style == "realtime_blur":
        return freqs
    raise ValueError("style must be one of %s, got %r" % (", ".join(STYLES), style))


def exposure_times(t, t_int, n_samples):
    """n_samples equally spaced instants in the exposure window [t - t_int, t] (s);
    one instant (t itself) when t_int = 0."""
    if t_int <= 0 or n_samples <= 1:
        return np.array([float(t)])
    return t - t_int + t_int * (np.arange(n_samples) + 0.5) / n_samples


def deflections(shapes, amplitudes, f_disp, times, scale):
    """w (m) of each mode at each instant: array (n_modes, n_times, n_x),
    w = A_n S phi_n(x) sin(2 pi f_disp,n t)."""
    shapes = np.asarray(shapes, dtype=float)
    phase = np.sin(2 * np.pi * np.outer(f_disp, np.atleast_1d(times)))     # (n_modes, n_t)
    amp = np.asarray(amplitudes, dtype=float)[:, None] * scale
    return (amp * phase)[:, :, None] * shapes[:, None, :]


def per_sample_alpha(alpha_total, n_samples):
    """Opacity per drawn instant so that n_samples overlapping copies reach alpha_total:
    1 - (1 - a)^Ns = alpha_total."""
    return 1.0 - (1.0 - alpha_total) ** (1.0 / max(n_samples, 1))


# ---------------------------------------------------------------------------
# 2. Rendering
# ---------------------------------------------------------------------------
def render_mode_movie(path, x_m, shapes, freqs_Hz, amplitudes, width_m, style="slowed",
                      fps=30, duration_s=8.0, f_display=0.5, t_int=0.1, n_blur=48,
                      scale_m=None, title="", subtitle="", colors=None, dpi=100):
    """Write a 2 x 2 MP4 of the first four modes (see module header).  Returns the path.

    path        output .mp4 file
    x_m         stations along the beam, base at 0 (m)
    shapes      (>= 4, n_x) mode shapes, max |phi| = 1
    freqs_Hz    natural frequencies (Hz)
    amplitudes  illustrative amplitude of each mode (-), e.g. [1, 0.75, 0.5, 0.25]
    width_m     beam width drawn to scale (m), e.g. the tube diameter
    scale_m     display deflection per unit amplitude (m); default 0.15 * length
    t_int       integration (exposure) time for 'realtime_blur' (s)
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from matplotlib.collections import LineCollection
    from windviz.movie import ffmpeg_path
    matplotlib.rcParams["animation.ffmpeg_path"] = ffmpeg_path()

    x = np.asarray(x_m, dtype=float)
    shapes = np.asarray(shapes, dtype=float)[:4]
    freqs = np.asarray(freqs_Hz, dtype=float)[:4]
    amps = np.asarray(amplitudes, dtype=float)[:4]
    length = x[-1] - x[0]
    scale = 0.15 * length if scale_m is None else scale_m
    f_disp = display_frequencies(freqs, style, f_display)
    blur = style == "realtime_blur"
    n_s = n_blur if blur else 1
    alpha = per_sample_alpha(0.9, n_s) if blur else 1.0
    colors = colors or ["#257de0", "#f47230", "#00b894", "#f2a600"]
    ink, ink2 = "#1f1f1f", "#6b6b6b"

    fig, axs = plt.subplots(2, 2, figsize=(9.6, 10.8), dpi=dpi)
    fig.subplots_adjust(left=0.06, right=0.98, bottom=0.04, top=0.84, wspace=0.12,
                        hspace=0.22)
    fig.suptitle(title, fontsize=13, color=ink, y=0.985)
    fig.text(0.5, 0.955, subtitle, ha="center", va="top", fontsize=9.5, color=ink2,
             wrap=True)
    # the beam is drawn as a line whose width in points equals width_m at the data scale
    half_span = scale * amps.max() + width_m
    collections = []
    for k, ax in enumerate(axs.ravel()):
        ax.set_xlim(-1.15 * half_span, 1.15 * half_span)
        ax.set_ylim(-0.04 * length, 1.03 * length)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.fill_between([-1.15 * half_span, 1.15 * half_span], -0.04 * length, 0,
                        color="#d9d9d9", lw=0)                       # ground
        ax.plot([0, 0], [x[0], x[-1]], color="#cfcfcf", lw=1, ls=":")   # undeformed axis
        # with equal aspect the data scale (points per meter) is set by the tighter axis:
        # min(box width / x-range, box height / y-range)
        bbox = ax.get_window_extent().transformed(fig.dpi_scale_trans.inverted())
        pt_per_m = 72 * min(bbox.width / (2.3 * half_span), bbox.height / (1.07 * length))
        lw_pt = width_m * pt_per_m
        lc = LineCollection([], colors=colors[k], linewidths=lw_pt, alpha=alpha,
                            capstyle="butt")
        ax.add_collection(lc)
        collections.append(lc)
        if blur:
            speed = "real time"
        else:
            speed = "shown %.3g x slower" % (freqs[k] / f_disp[k]) if freqs[k] > f_disp[k] \
                else "shown %.3g x faster" % (f_disp[k] / freqs[k])
        ax.set_title("mode %d:  f = %.2f Hz\nillustrative amplitude %g  (%s)"
                     % (k + 1, freqs[k], amps[k], speed), fontsize=10, color=ink)
    clock = fig.text(0.98, 0.012, "", ha="right", fontsize=9, color=ink2)

    # write to a temporary file, then swap it in, so a movie that is open in a player
    # (locked on Windows) is not left half-written; if the swap is refused, keep the new
    # movie next to it as <name>_new.mp4
    path = Path(path)
    tmp = path.with_name(path.stem + ".partial" + path.suffix)
    n_frames = int(round(duration_s * fps))
    writer = FFMpegWriter(fps=fps, bitrate=2400, codec="h264",
                          extra_args=["-pix_fmt", "yuv420p"])
    with writer.saving(fig, str(tmp), dpi):
        for i in range(n_frames):
            t = i / fps
            times = exposure_times(t, t_int if blur else 0.0, n_s)
            w = deflections(shapes, amps, f_disp, times, scale)      # (4, n_s, n_x)
            for k, lc in enumerate(collections):
                lc.set_segments([np.column_stack([w[k, j], x]) for j in range(len(times))])
            clock.set_text("t = %.2f s %s" % (t, "(real time)" if blur else "(display time)"))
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
