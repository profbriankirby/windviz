"""
windviz.views.performance -- YOUR rotor's power-coefficient map and power curve.

Levels (windviz.registry):
  0 (T)     the maps C_P(lambda, beta) and C_T(lambda, beta) from your performance_tables, for the rotor
            of your T version, on a finer grid than the case's (GRID below), with the best point marked.
  1 (T, C)  the same map with your operating schedule (operating_points of your C version, 1 to 27
            m/s) drawn across it as the path lambda = Omega R / U, beta(U) -- when T and C are the same
            turbine -- and the schedule itself: power, rotor speed and pitch against the wind speed.
--reference draws the course's own table (the windpower package's data/tables/<turbine>.json) and
the expected outputs of C's case.
Definitions: C_P = P / (1/2 rho pi R^2 U^3), C_T = T / (1/2 rho pi R^2 U^2), lambda = Omega R / U.
Outputs: performance.png.  Units: m/s, rad/s, deg, W.  Packages: numpy, matplotlib.
"""

import json

import numpy as np

from windviz import cases, grading, student

GRID_LAMBDA = np.arange(1.0, 16.01, 0.5)     # tip-speed ratios of the drawn map
GRID_PITCH = np.arange(-2.0, 30.01, 2.0)     # pitch angles of the drawn map (deg)


def _turbine_of(ref):
    """'NREL5MW' from {"$package": "data/rotors/NREL5MW.json"} (or None)."""
    if isinstance(ref, dict) and "$package" in ref:
        return ref["$package"].rsplit("/", 1)[-1].split(".")[0]
    return None


def _maps(ctx):
    """(lambda, pitch, Cp, CT, turbine name, label) of the map."""
    v = ctx["versions"].get("T") or "aero_tables_T1"
    case = next(c for c in cases.visible(v) if c["function"] == "performance_tables")
    name = _turbine_of(case["inputs"]["rotor"])
    if ctx["reference"]:
        tab = json.loads((student.find(ctx["package"]) / "data" / "tables" / ("%s.json" % name)).read_text(encoding="utf-8")) \
            if ctx["package"] else None
        if tab and "Cp" in tab:
            return (np.asarray(tab["lambda"]), np.asarray(tab["pitch_deg"]), np.asarray(tab["Cp"]),
                    np.asarray(tab.get("CT", np.full_like(np.asarray(tab["Cp"]), np.nan))), name,
                    "the course's table for the %s" % name)
        return (np.asarray(case["inputs"]["lambda_"]), np.asarray(case["inputs"]["pitch_deg"]),
                np.asarray(case["outputs"]["Cp"]), np.asarray(case["outputs"]["CT"]), name,
                "the course's answer to T's case (%s)" % name)
    mod = student.load(ctx["package"], cases.families()["T"]["file"])
    inp = dict(case["inputs"], lambda_=GRID_LAMBDA.tolist(), pitch_deg=GRID_PITCH.tolist())
    ok, out = grading.call(mod, "performance_tables", inp, ["Cp", "CQ", "CT"])
    if not ok:
        raise SystemExit("your performance_tables failed on the drawing's grid: %s" % out)
    return GRID_LAMBDA, GRID_PITCH, np.asarray(out["Cp"], float), np.asarray(out["CT"], float), name, \
        "your performance_tables (%s)" % name


def _orient(lam, pit, Z):
    """Z as (n_pitch, n_lambda) for contouring (tables may come lambda-major)."""
    Z = np.asarray(Z, float)
    return Z.T if Z.shape == (lam.size, pit.size) else Z


def _schedule(ctx):
    """(U, Omega, pitch, P, turbine dict, name, label) of the operating schedule."""
    v = ctx["versions"].get("C") or "control_C1"
    case = cases.visible(v)[0]
    t = case["inputs"]["turbine"]
    name = _turbine_of(t.get("cp_table"))
    if ctx["reference"]:
        o, label = case["outputs"], "the course's answer to C's case"
    else:
        mod = student.load(ctx["package"], cases.families()["C"]["file"])
        ok, o = grading.call(mod, "operating_points", case["inputs"], case["output_names"])
        if not ok:
            raise SystemExit("your operating_points failed: %s" % o)
        label = "your operating_points"
    return (np.asarray(case["inputs"]["U_m_s"], float), np.asarray(o["Omega_rad_s"], float),
            np.asarray(o["pitch_deg"], float), np.asarray(o["P_elec_W"], float), t, name, label)


def render(ctx):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from windviz import movie
    lam, pit, Cp, CT, name, label = _maps(ctx)
    Cp, CT = _orient(lam, pit, Cp), _orient(lam, pit, CT)
    with_c = ctx["level"] >= 1
    fig = plt.figure(figsize=(17 if with_c else 12, 5.6))
    gs = fig.add_gridspec(3, 3 if with_c else 2)
    axs = [fig.add_subplot(gs[:, 0]), fig.add_subplot(gs[:, 1])]
    lev = np.arange(0.0, np.ceil(max(np.nanmax(Cp), 0.05) / 0.05) * 0.05 + 1e-9, 0.05)
    cs = axs[0].contourf(lam, pit, np.clip(Cp, 0, None), levels=lev, cmap="viridis")
    fig.colorbar(cs, ax=axs[0], label="power coefficient $C_P$")
    j, i = np.unravel_index(np.nanargmax(Cp), Cp.shape)
    axs[0].plot(lam[i], pit[j], "w*", ms=14, mec="k", label="best: $C_P$ = %.3f at $\\lambda$ = %.2g, $\\beta$ = %.2g deg"
                % (Cp[j, i], lam[i], pit[j]))
    axs[0].set(xlabel="tip-speed ratio $\\lambda$", ylabel="pitch $\\beta$ [deg]", title="Power coefficient: %s" % label)
    levt = np.arange(0.0, np.ceil(max(np.nanmax(CT), 0.1) / 0.1) * 0.1 + 1e-9, 0.1)
    cs2 = axs[1].contourf(lam, pit, np.clip(CT, 0, None), levels=levt, cmap="magma")
    fig.colorbar(cs2, ax=axs[1], label="thrust coefficient $C_T$")
    axs[1].set(xlabel="tip-speed ratio $\\lambda$", ylabel="pitch $\\beta$ [deg]", title="Thrust coefficient")
    if with_c:
        U, Om, beta, P, t, tname, slabel = _schedule(ctx)
        run = Om > 0
        if tname == name:
            for ax in axs[:2]:
                ax.plot(Om[run] * t["R_m"] / U[run], beta[run], "o-", color="C3", ms=3, lw=1.2,
                        label="%s, %g to %g m/s" % (slabel, U[run].min(), U[run].max()))
        sub = [fig.add_subplot(gs[k, 2]) for k in range(3)]
        for ax, y, lab, col in zip(sub, (P / 1e6, Om * 30 / np.pi, beta),
                                   ("power $P$ [MW]", "rotor speed $\\Omega$ [rpm]", "pitch $\\beta$ [deg]"),
                                   ("k", "C0", "C1")):
            ax.plot(U, y, "-o", color=col, ms=2.5, lw=1.2)
            ax.set(ylabel=lab, xlim=(0, None), ylim=(0, 1.1 * max(np.max(y), 1e-9)))
            ax.grid(alpha=0.3)
        sub[0].set_title("Operating schedule: %s (%s)" % (slabel, tname), fontsize=10)
        sub[-1].set_xlabel("wind speed $U$ [m/s]")
    axs[0].legend(fontsize=7, loc="upper right")
    fig.tight_layout()
    p = movie.still(fig, ctx["out"] / "performance.png")
    plt.close(fig)
    return [p]
