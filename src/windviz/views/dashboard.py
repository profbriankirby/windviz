"""
windviz.views.dashboard -- YOUR controller flying the turbine: a dashboard of one closed-loop run
(still) and, with --movie, the run as a movie with the turning rotor and a live readout.

Level 0 (E, F, G, H): your controller_params and controller_step (controller.py, family H, with the
torque law, pitch controller and supervisor of E, F and G inside it) fly the course's turbine
(windviz.simulate: the plant of the design tool pages) through one of H's visible winds:
  --set case=gust     an extreme operating gust at the rated wind (60 s; the default)
  --set case=start    a start from rest in turbulence (300 s)
  --set case=storm    a storm through cut-out and back (900 s)
  --set case=6 (10, 14, 20)   turbulence of that mean wind speed (300 s)
--reference is not offered: the course's controller is not shipped (it is the answer to H).
Panels: wind at the rotor, rotor speed with the rated speed, pitch (and its demand), electrical
power with the rating, generator torque, supervisor mode.  Movie: the rotor seen from upwind turning
at the simulated speed (its azimuth = the integral of Omega dt, slowed for the eye when fast), the
histories drawn up to the moment shown, and a readout.
Outputs: dashboard.png; with --movie dashboard.mp4 (SPEEDUP times real time for long runs).
Units: SI; speeds in rpm, angles in deg, power in MW.  Packages: numpy, matplotlib.
"""

import numpy as np

from windviz import simulate

CASES = {"gust": "extreme operating gust", "start": "start from rest", "storm": "storm",
         "6": "mean 6 m/s", "10": "mean 10 m/s", "14": "mean 14 m/s", "20": "mean 20 m/s"}
FPS = 20                   # movie frames per second
MAX_FRAMES = 1200          # longer runs are sped up to fit (a 60-s movie)


def _mode(m):
    """The supervisor mode as a word (the plant numbers them parked, starting, running, stopping)."""
    from windviz.course.plant import MODES
    return MODES[m] if isinstance(m, int) and 0 <= m < len(MODES) else str(m)


def _pick(version, key):
    from windviz import cases
    cs = [c for c in cases.visible(version) if c.get("kind") == "simulation"]
    want = CASES.get(str(key).replace(".0", ""), "extreme operating gust")
    for i, c in enumerate(cs):
        if want in c["name"]:
            return i
    return 0


def _panels(fig, gs_col, h, sheet):
    t = np.asarray(h["t_s"])
    om_r = sheet["torque_law"]["Omega_rated_rad_s"]                 # rated rotor speed (rad/s)
    P_r = sheet["operation"]["rated_power_W"]                       # rated electrical power (W)
    rows = [("wind $U$ [m/s]", np.asarray(h["U"]), None),
            ("rotor speed $\\Omega$ [rpm]", np.asarray(h["Omega"]) * 30 / np.pi, om_r * 30 / np.pi),
            ("pitch $\\beta$ [deg]", np.asarray(h["pitch"]), None),
            ("power $P$ [MW]", np.asarray(h["P_elec"]) / 1e6, P_r / 1e6),
            ("generator torque $|Q_g|$ [kN$\\cdot$m]", np.abs(np.asarray(h["Q_gen"])) / 1e3, None)]
    axs = []
    for k, (lab, y, ref) in enumerate(rows):
        ax = fig.add_subplot(gs_col[k])
        ax.plot(t, y, "k-", lw=0.9)
        if ref is not None:
            ax.axhline(ref, color="C3", ls="--", lw=0.8)
        if lab.startswith("pitch") and "pitch_dem" in h:
            ax.plot(t, h["pitch_dem"], color="C1", lw=0.7, alpha=0.7)
        ax.set_ylabel(lab, fontsize=8)
        ax.set_xlim(t[0], t[-1])
        lo = min(0.0, float(np.nanmin(y)))
        ax.set_ylim(lo, 1.1 * max(float(np.nanmax(y)), ref or 0.0, 1e-9))
        ax.grid(alpha=0.3)
        ax.tick_params(labelsize=7, labelbottom=(k == len(rows) - 1))
        axs.append(ax)
    axs[-1].set_xlabel("time $t$ [s]")
    return axs


def render(ctx):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from windviz import movie
    if ctx["reference"]:
        raise SystemExit("the dashboard flies YOUR controller: the course's controller is not shipped (it is H's answer)")
    v = ctx["versions"]["H"]
    k = _pick(v, ctx.get("settings", {}).get("case", "gust"))
    case, inp, h = simulate.run(ctx["package"], v, k)
    sheet = inp["sheet"]
    title = "Your controller (%s): %s" % (v, case["name"].split(": ", 1)[1])
    fig = plt.figure(figsize=(11, 9))
    gs = fig.add_gridspec(5, 1)
    _panels(fig, gs, h, sheet)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    paths = [movie.still(fig, ctx["out"] / "dashboard.png")]
    plt.close(fig)
    if not ctx["movie"]:
        return paths
    # ----- the movie: rotor on the left, histories with a moving cursor on the right ----------
    t = np.asarray(h["t_s"])
    dt = float(h.get("dt_s", t[1] - t[0]))
    az = np.cumsum(np.asarray(h["Omega"])) * dt                     # rotor azimuth (rad)
    n_steps = t.size
    speed = max(1.0, n_steps * dt * FPS / MAX_FRAMES)                 # times real time
    frames = np.linspace(0, n_steps - 1, int(n_steps * dt * FPS / speed)).astype(int)
    fig = plt.figure(figsize=(14, 7.5))
    gs = fig.add_gridspec(5, 2, width_ratios=[1, 1.6])
    axr = fig.add_subplot(gs[:, 0])
    axs = _panels(fig, gs[:, 1].subgridspec(5, 1), h, sheet)
    cursors = [ax.axvline(t[0], color="C0", lw=1.0) for ax in axs]
    R = 1.0
    blades = [axr.plot([], [], "-", color="0.25", lw=5, solid_capstyle="round")[0] for _ in range(3)]
    axr.plot([0, 0], [-2.6 * R, 0], "-", color="0.6", lw=8)          # tower
    axr.add_patch(plt.Circle((0, 0), 0.08 * R, color="k"))
    txt = axr.text(0, -2.9 * R, "", ha="center", va="top", fontsize=10, family="monospace")
    axr.set(xlim=(-1.3 * R, 1.3 * R), ylim=(-3.4 * R, 1.3 * R), aspect="equal")
    axr.axis("off")
    axr.set_title("seen from upwind (%s real time)" % ("%.0fx" % speed if speed > 1 else "1x"), fontsize=9)
    fig.suptitle(title, fontsize=11)
    with movie.writing(fig, ctx["out"] / "dashboard.mp4", fps=FPS, dpi=90) as grab:
        for i in frames:
            a = -az[i] / speed if speed > 4 else -az[i]                  # fast spins slowed for the eye
            for j, ln in enumerate(blades):
                psi = np.pi / 2 + a + 2 * np.pi * j / 3
                ln.set_data([0, R * np.cos(psi)], [0, R * np.sin(psi)])
            for c in cursors:
                c.set_xdata([t[i], t[i]])
            txt.set_text("t %6.1f s   U %5.1f m/s\nrotor %5.2f rpm  pitch %5.1f deg\nP %6.2f MW   mode %s"
                         % (t[i], h["U"][i], h["Omega"][i] * 30 / np.pi, h["pitch"][i], h["P_elec"][i] / 1e6,
                            _mode(h["mode"][i])))
            grab()
    plt.close(fig)
    paths.append(ctx["out"] / "dashboard.mp4")
    return paths
