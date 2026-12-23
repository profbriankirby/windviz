"""
windviz.views.modes -- YOUR vibration modes: the shapes as pictures and movies, and the frequency
maps against the rotor's excitations (the Campbell diagram).

Levels (windviz.registry):
  0 (M)           the tower of your M version with its rotor-nacelle mass: the first four bending
                  modes, from YOUR element (eb_element) and assembly (assemble); the frequencies
                  quoted are your tower_modes'.
  1 (M, N)        + the blade of your N version: its first flap and edge modes, from your
                  eb_element with the blade's EI_flap and EI_edge; frequencies from your blade_modes.
  2 (M, N, O)     + the support structure's frequencies (your support_modes) against the rotor's
                  1P and 3P bands (your soft_stiff_window).
  3 (M, N, O, P)  + the Campbell diagram: your blade_campbell over the speed range, the nP lines and
                  your nP_crossings.
--reference draws the expected outputs (frequencies) of the cases; the shapes then come from the
course's own element formulas (Euler-Bernoulli, Hermite cubic; Przemieniecki 1968), which the
homework states.
Shapes: on n_per_segment equal elements per interval between stations, each with EI and m linear-
interpolated at its middle (as M's homework sets it), assembled into K and M, the base (root)
clamped, K phi = omega^2 M phi solved with scipy.linalg.eigh; the deflection DOFs of phi scaled to
max |w| = 1.
Outputs: modes.png (and campbell.png at level 3); with --movie tower_modes.mp4 (and blade_modes.mp4
at level 1 and up), drawn by windviz.structure.beam_movie ("slowed": every mode at 0.5 Hz).
Units: m, kg, N m^2, Hz, rpm.  Packages: numpy, scipy, matplotlib.
"""

import numpy as np

from windviz import cases, grading, student


# ---------------------------------------------------------------------------
# 1. Element matrices: the student's, or the stated formulas (reference)
# ---------------------------------------------------------------------------
def eb_formula(EI, m, L):
    """Euler-Bernoulli beam element (DOFs w1, theta1, w2, theta2): stiffness and consistent mass."""
    k = EI / L ** 3 * np.array([[12, 6 * L, -12, 6 * L], [6 * L, 4 * L ** 2, -6 * L, 2 * L ** 2],
                                [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L ** 2, -6 * L, 4 * L ** 2]])
    mm = m * L / 420 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L ** 2, 13 * L, -3 * L ** 2],
                                 [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L ** 2, -22 * L, 4 * L ** 2]])
    return k, mm


def _element_fn(ctx):
    if ctx["reference"]:
        return eb_formula
    mod = student.load(ctx["package"], cases.families()["M"]["file"])

    def fn(EI, m, L):
        ok, out = grading.call(mod, "eb_element", {"EI_Nm2": EI, "m_kg_m": m, "L_m": L}, ["K", "M"])
        if not ok:
            raise SystemExit("your eb_element failed: %s" % out)
        return np.asarray(out["K"], float), np.asarray(out["M"], float)
    return fn


def beam_shapes(element, z, EI, m, n_per, n_modes=4, M_top=0.0, J_top=0.0):
    """(x nodes, shapes (n_modes, n_nodes) of the deflection, frequencies Hz) of a clamped beam."""
    from scipy.linalg import eigh
    z, EI, m = (np.asarray(a, float) for a in (z, EI, m))
    xs, Ks, Ms = [z[0]], [], []
    for k in range(z.size - 1):
        h = (z[k + 1] - z[k]) / n_per
        for j in range(int(n_per)):
            s = (j + 0.5) / n_per
            ke, me = element(float(EI[k] + s * (EI[k + 1] - EI[k])), float(m[k] + s * (m[k + 1] - m[k])), float(h))
            Ks.append(ke)
            Ms.append(me)
            xs.append(z[k] + (j + 1) * h)
    n = 2 * len(xs)
    K, M = np.zeros((n, n)), np.zeros((n, n))
    for e, (ke, me) in enumerate(zip(Ks, Ms)):                     # chain assembly: element e joins nodes e, e+1
        K[2 * e:2 * e + 4, 2 * e:2 * e + 4] += ke
        M[2 * e:2 * e + 4, 2 * e:2 * e + 4] += me
    M[-2, -2] += M_top
    M[-1, -1] += J_top
    w2, V = eigh(K[2:, 2:], M[2:, 2:])                               # base clamped: w0 = theta0 = 0
    shapes = np.zeros((n_modes, len(xs)))
    for q in range(n_modes):
        w = np.concatenate([[0.0], V[0::2, q]])
        shapes[q] = w / np.max(np.abs(w))
    return np.asarray(xs), shapes, np.sqrt(np.maximum(w2[:n_modes], 0)) / (2 * np.pi)


# ---------------------------------------------------------------------------
# 2. The cases' frequencies: the student's or the expected
# ---------------------------------------------------------------------------
def _outputs(ctx, letter, function, contains=""):
    v = ctx["versions"].get(letter) or next(iter(cases.families()[letter]["versions"]))
    # the LAST matching case: the families list a uniform test beam first and the real turbine after it
    c = [x for x in cases.visible(v) if x["function"] == function and contains in x["name"]][-1]
    if ctx["reference"]:
        return c, c["outputs"]
    mod = student.load(ctx["package"], cases.families()[letter]["file"])
    ok, out = grading.call(mod, function, c["inputs"], c["output_names"])
    if not ok:
        raise SystemExit("your %s failed: %s" % (function, out))
    return c, out


# ---------------------------------------------------------------------------
# 3. Render
# ---------------------------------------------------------------------------
def render(ctx):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from windviz import movie
    from windviz.structure.beam_movie import render_mode_movie
    element = _element_fn(ctx)
    lv = ctx["level"]
    paths = []
    tc, to = _outputs(ctx, "M", "tower_modes")
    ti = tc["inputs"]
    zx, tshape, tf_mine = beam_shapes(element, ti["z_m"], ti["EI_Nm2"], ti["m_kg_m"], ti["n_per_segment"], 4,
                                      ti["M_top_kg"], ti["J_top_kg_m2"])
    tf = list(to["f_Hz"]) + list(tf_mine[len(to["f_Hz"]):])           # the case's modes, then the rest
    who = "the course's answers" if ctx["reference"] else "yours"
    ncol = 2 if lv >= 1 else 1
    fig, axs = plt.subplots(1, ncol + (1 if lv >= 2 else 0), figsize=(6 * (ncol + (lv >= 2)), 6.5), squeeze=False)
    axs = axs[0]
    for q in range(4):
        axs[0].plot(tshape[q] * 0.08 * zx[-1] + q * 0.25 * zx[-1], zx, lw=2,
                    label="mode %d: %.3g Hz" % (q + 1, tf[q]))
        axs[0].axvline(q * 0.25 * zx[-1], color="0.8", lw=0.8)
    axs[0].set(ylabel="height $z$ [m]", xticks=[], ylim=(0, None),
               title="Tower bending modes (%s)" % who)
    axs[0].legend(fontsize=8, loc="lower right")
    if ctx["movie"]:
        paths.append(render_mode_movie(ctx["out"] / "tower_modes.mp4", zx, tshape, tf, [1, 0.75, 0.5, 0.35],
                                       width_m=float(max(4.0, 0.03 * zx[-1])),
                                       title="Tower modes (%s)" % who,
                                       subtitle="from %s element and assembly; frequencies from %s tower_modes"
                                       % (("your",) * 2 if not ctx["reference"] else ("the stated",) * 2)))
    if lv >= 1:
        bc, bo = _outputs(ctx, "N", "blade_modes", "blade")
        bi = bc["inputs"]
        rr = np.asarray(bi["r_m"], float) - bi["r_m"][0]
        _, fs, ff = beam_shapes(element, rr, bi["EI_flap_Nm2"], bi["m_kg_m"], 2, 2)
        xb, es, fe = beam_shapes(element, rr, bi["EI_edge_Nm2"], bi["m_kg_m"], 2, 2)
        shapes = np.vstack([fs, es])
        freqs = [bo["f_flap_Hz"][0], bo["f_flap_Hz"][1], bo["f_edge_Hz"][0], bo["f_edge_Hz"][1]]
        names = ["1st flap", "2nd flap", "1st edge", "2nd edge"]
        for q in range(4):
            axs[1].plot(xb, shapes[q], lw=2, label="%s: %.3g Hz" % (names[q], freqs[q]), ls="-" if q < 2 else "--")
        axs[1].axhline(0, color="k", lw=0.6)
        axs[1].set(xlabel="distance from the root [m]", ylabel="deflection (scaled to 1)",
                   title="Blade modes, not turning (%s)" % who)
        axs[1].legend(fontsize=8)
        axs[1].grid(alpha=0.3)
        if ctx["movie"]:
            paths.append(render_mode_movie(ctx["out"] / "blade_modes.mp4", xb, shapes, freqs, [1, 0.6, 1, 0.6],
                                           width_m=float(max(0.5, 0.04 * xb[-1])),
                                           title="Blade modes (%s), drawn upright" % who,
                                           subtitle="flap: out of the rotor plane; edge: in it (modes 3-4)"))
    if lv >= 2:
        sc, so = _outputs(ctx, "O", "support_modes", "")
        wc, wo = _outputs(ctx, "O", "soft_stiff_window")
        ax = axs[-1]
        f1p, fnp = wo["f_1P_Hz"], wo["f_NP_Hz"]
        ax.axhspan(f1p[0], f1p[1], color="C1", alpha=0.3, label="1P band (rotor speed range)")
        ax.axhspan(fnp[0], fnp[1], color="C3", alpha=0.3, label="%dP band (blade passing)" % wc["inputs"]["n_blades"])
        top = 1.25 * max(so["f_Hz"][1], fnp[1])                        # the first pair and the 3P band
        last = -1.0
        for q, (f, kind) in enumerate(zip(so["f_Hz"], so["kind"])):
            if f > top:
                continue
            ax.plot([0, 1], [f, f], "k-", lw=1.5)
            y = max(f, last + 0.035 * top)                              # labels kept apart
            ax.text(1.02, y, "%s %.3g Hz" % (kind, f), va="center", fontsize=7)
            last = y
        ax.set(xlim=(0, 1.8), ylim=(0, top), xticks=[], ylabel="frequency $f$ [Hz]",
               title="Support structure: %s (%s)" % (wo["regime"], who))
        ax.legend(fontsize=7, loc="upper right")
    fig.tight_layout()
    paths.insert(0, movie.still(fig, ctx["out"] / "modes.png"))
    plt.close(fig)
    if lv >= 3:
        pc, _ = _outputs(ctx, "P", "blade_campbell", "blade")
        pi = dict(pc["inputs"])
        rpm = np.linspace(0, 1.2 * max(pi["rpm"]), 40).tolist()
        if ctx["reference"]:
            rpm, po = pi["rpm"], pc["outputs"]
        else:
            mod = student.load(ctx["package"], cases.families()["P"]["file"])
            ok, po = grading.call(mod, "blade_campbell", dict(pi, rpm=rpm), pc["output_names"])
            if not ok:
                raise SystemExit("your blade_campbell failed: %s" % po)
        rpm = np.asarray(rpm)
        fig, ax = plt.subplots(figsize=(9, 6))
        F, E = np.asarray(po["f_flap_Hz"], float), np.asarray(po["f_edge_Hz"], float)
        F = F if F.ndim == 2 and F.shape[0] == rpm.size else F.T
        E = E if E.ndim == 2 and E.shape[0] == rpm.size else E.T
        for q in range(F.shape[1]):
            ax.plot(rpm, F[:, q], "-", color="C0", lw=1.8, label="flap modes" if q == 0 else None)
        for q in range(E.shape[1]):
            ax.plot(rpm, E[:, q], "--", color="C1", lw=1.8, label="edge modes" if q == 0 else None)
        top = 1.1 * max(F.max(), E.max())
        for nP in (1, 3, 6, 9):
            ax.plot(rpm, nP * rpm / 60, ":", color="0.4", lw=1)
            ax.text(rpm[-1], min(nP * rpm[-1] / 60, top), " %dP" % nP, fontsize=8, va="center")
        if lv >= 2:
            ax.axhline(so["f_fore_aft_Hz"], color="C2", lw=1.2, label="tower fore-aft (O)")
        ax.set(xlabel="rotor speed [rpm]", ylabel="frequency $f$ [Hz]", xlim=(0, rpm[-1] * 1.08), ylim=(0, top),
               title="Campbell diagram: %s (%s)" % (pc["name"].split(": ", 1)[1], who))
        ax.legend(fontsize=8, loc="upper left")
        ax.grid(alpha=0.3)
        fig.tight_layout()
        paths.insert(1, movie.still(fig, ctx["out"] / "campbell.png"))
        plt.close(fig)
    return paths
