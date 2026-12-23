"""
windviz.views.farm -- the flow through a wind farm, drawn with YOUR wake models.

Levels (windviz.registry):
  0 (X)        one turbine's wake seen from above: U/U_inf = 1 - delta(x, r) from your jensen and your
               gaussian, side by side, for the turbine and thrust of X's cases.
  1 (X, Y)     the whole farm of your Y version in the direction of its first farm_flow case: every
               turbine's wake from your gaussian (or jensen, as the case says) at the turbine's own
               wind from your farm_flow, deficits relative to the free wind as Y's solver makes them
               (x U_j / U), superposed as the case says (linear: sum; rss: root of the sum of
               squares); each turbine colored by your farm_flow power.
  2 (X, Y, Z)  the row of your Z version, unsteered and with your serial_refine's yaw offsets: wakes
               from your bp2016_wake (deflected by the yaw), the turbines' winds and powers from your
               steered_flow, the rotors drawn turned by their offsets.
--reference uses the cases' expected outputs where a function's output is drawn, and the course's
stated formulas only through them (no reference functions are shipped).
Frame (as Y and Z): theta = the direction the wind comes FROM, clockwise from north, x east, y north;
downwind e = -(sin theta, cos theta); n = (e_y, -e_x) to the right looking downwind; a point p lies
x = (p - p_j) . e downstream of turbine j and s = (p - p_j) . n to its right.
Near wake: where the Gaussian model is undefined (just behind a rotor) the drawing uses the momentum-
theory deficit 1 - sqrt(1 - C_T) across the rotor's width.
Outputs: farm.png.  Units: m, m/s, kW.  Packages: numpy, matplotlib.
"""

import numpy as np

from windviz import cases, grading, student

NX, NY = 260, 160            # grid points of a flow map


def _case(ctx, letter, function, k=0):
    v = ctx["versions"].get(letter) or next(iter(cases.families()[letter]["versions"]))
    return [c for c in cases.visible(v) if c["function"] == function][k]


def _mod(ctx, letter):
    return None if ctx["reference"] else student.load(ctx["package"], cases.families()[letter]["file"])


def _call(mod, function, inputs, names):
    ok, out = grading.call(mod, function, inputs, names)
    if not ok:
        raise SystemExit("your %s failed while drawing: %s" % (function, out))
    return out


def _deficit(ctx, model, x, r, D, CT, param):
    """delta(x, r) of one wake on arrays, from the student's jensen/gaussian (X)."""
    if ctx["reference"]:
        raise SystemExit("the farm view draws fields with YOUR wake functions; --reference is not offered here")
    mod = _mod(ctx, "X")
    x, r = np.asarray(x, float), np.asarray(r, float)
    good = x > 0
    out = np.zeros(x.shape)
    if good.any():
        key = "k_w" if model == "jensen" else "TI"
        d = _call(mod, model, {"x_m": x[good].tolist(), "r_m": r[good].tolist(), "D_m": D, "CT": CT, key: param}, ["delta"])
        out[good] = np.asarray(d["delta"], float)
    # the Gaussian model is undefined in the near wake (the root of 1 - C_T/(8 sigma^2/D^2) goes negative
    # close behind the rotor): for the DRAWING only, that stretch takes the momentum-theory deficit
    # behind the rotor, 1 - sqrt(1 - C_T), inside the rotor's width and none outside it
    bad = ~np.isfinite(out)
    out[bad] = np.where(r[bad] <= D / 2, 1 - np.sqrt(max(1 - CT, 0.0)), 0.0)
    return out


def _frame(theta):
    t = np.radians(theta)
    e = np.array([-np.sin(t), -np.cos(t)])
    return e, np.array([e[1], -e[0]])


def render(ctx):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from windviz import movie
    lv = ctx["level"]
    if lv == 0:
        cg, cj = _case(ctx, "X", "gaussian"), _case(ctx, "X", "jensen")
        D, CT = cg["inputs"]["D_m"], cg["inputs"]["CT"]
        xs, ys = np.linspace(0.05, 15, NX) * D, np.linspace(-2.5, 2.5, NY) * D
        X, Y = np.meshgrid(xs, ys)
        fig, axs = plt.subplots(2, 1, figsize=(12, 7.5))
        for ax, (model, c, par) in zip(axs, (("gaussian", cg, cg["inputs"]["TI"]), ("jensen", cj, cj["inputs"]["k_w"]))):
            d = _deficit(ctx, model, X.ravel(), np.abs(Y.ravel()), D, CT, par).reshape(X.shape)
            cs = ax.contourf(X / D, Y / D, 1 - d, levels=np.linspace(0.3, 1.0, 15), cmap="Blues_r", extend="min")
            ax.plot([0, 0], [-0.5, 0.5], "k-", lw=3)
            ax.set(ylabel="across the wind $y/D$", aspect="equal",
                   title="Your %s: one turbine, $C_T$ = %.2f (%s = %g)" % (model, CT, "TI" if model == "gaussian" else "$k_w$", par))
            fig.colorbar(cs, ax=ax, label="wind speed $U/U_\\infty$")
        axs[-1].set_xlabel("downwind distance $x/D$")
        fig.tight_layout()
    elif lv == 1:
        c = _case(ctx, "Y", "farm_flow")
        i = c["inputs"]
        out = c["outputs"] if ctx["reference"] else _call(_mod(ctx, "Y"), "farm_flow", i, c["output_names"])
        x, y, D, U = np.asarray(i["x_m"]), np.asarray(i["y_m"]), i["D_m"], i["U_m_s"]
        Uj, Pj = np.asarray(out["U_m_s"], float), np.asarray(out["P_kW"], float)
        e, n = _frame(i["theta_deg"])
        pad = 4 * D
        gx, gy = np.meshgrid(np.linspace(x.min() - pad, x.max() + pad, NX), np.linspace(y.min() - pad, y.max() + pad, NY))
        dsum, dsq = np.zeros(gx.size), np.zeros(gx.size)
        for j in range(x.size):
            px, py = gx.ravel() - x[j], gy.ravel() - y[j]
            along, side = px * e[0] + py * e[1], np.abs(px * n[0] + py * n[1])
            CTj = float(np.interp(Uj[j], i["ct_U_m_s"], i["CT_tab"]))
            d = _deficit(ctx, i["model"], along, side, D, CTj, i["param"]) * Uj[j] / U
            dsum += d
            dsq += d * d
        dtot = np.sqrt(dsq) if i["superposition"] == "rss" else dsum
        fig, ax = plt.subplots(figsize=(11, 8))
        cs = ax.contourf(gx, gy, (U * np.clip(1 - dtot, 0, None)).reshape(gx.shape), levels=16, cmap="Blues_r")
        fig.colorbar(cs, ax=ax, label="wind speed at hub height $U$ [m/s]")
        sc = ax.scatter(x, y, c=Pj, s=80, cmap="autumn", edgecolors="k", zorder=3, vmin=0)
        fig.colorbar(sc, ax=ax, label="your farm_flow power $P$ [kW]")
        ax.annotate("", xy=(x.mean() + 2 * D * e[0], y.max() + 3 * D + 2 * D * e[1]),
                    xytext=(x.mean(), y.max() + 3 * D), arrowprops=dict(arrowstyle="->", lw=2))
        ax.set(xlabel="east $x$ [m]", ylabel="north $y$ [m]", aspect="equal",
               title="%s: wind %g m/s from %g deg, wake loss %.1f %% (%s, %s)"
               % (c["name"].split(": ", 1)[1].split(",")[0], U, i["theta_deg"], 100 * out["wake_loss"], i["model"],
                  i["superposition"]))
        fig.tight_layout()
    else:
        sr = _case(ctx, "Z", "serial_refine", 0)
        sf = _case(ctx, "Z", "steered_flow", 0)
        mz = _mod(ctx, "Z")
        offs = sr["outputs"]["offsets_deg"] if ctx["reference"] else _call(mz, "serial_refine", sr["inputs"], sr["output_names"])["offsets_deg"]
        i = dict(sf["inputs"])
        x, y, D, U = np.asarray(i["x_m"]), np.asarray(i["y_m"]), i["D_m"], i["U_m_s"]
        e, n = _frame(i["theta_deg"])
        bp = _case(ctx, "Z", "bp2016_wake", 0)["inputs"]
        fig, axs = plt.subplots(2, 1, figsize=(12, 8.5))
        for ax, g, tag in zip(axs, ([0.0] * x.size, list(offs)), ("no yaw offsets", "your serial_refine's offsets")):
            inp = dict(i, gamma_deg=list(g), r_P=[1.0] * x.size, r_T=[1.0] * x.size)
            out = sf["outputs"] if (ctx["reference"] and g is not offs) else (
                _call(mz, "steered_flow", inp, sf["output_names"]) if not ctx["reference"] else sf["outputs"])
            Uj = np.asarray(out["U_m_s"], float)
            along_all = x * e[0] + y * e[1]
            lo, hi = along_all.min() - 2 * D, along_all.max() + 8 * D
            cmid = np.array([x.mean(), y.mean()])
            A, S = np.meshgrid(np.linspace(lo, hi, NX), np.linspace(-3 * D, 3 * D, NY))
            gx = cmid[0] + (A - cmid @ e) * e[0] + S * n[0]
            gy = cmid[1] + (A - cmid @ e) * e[1] + S * n[1]
            dsq = np.zeros(A.size)
            for j in range(x.size):
                px, py = gx.ravel() - x[j], gy.ravel() - y[j]
                xa, ss = px * e[0] + py * e[1], px * n[0] + py * n[1]
                good = xa > 0
                d = np.zeros(A.size)
                if good.any():
                    CTj = float(np.interp(Uj[j], i["ct_U_m_s"], i["CT_tab"]))
                    if ctx["reference"]:
                        raise SystemExit("the steered flow map draws YOUR bp2016_wake; --reference is not offered here")
                    o = _call(mz, "bp2016_wake", {"x_m": xa[good].tolist(), "s_m": ss[good].tolist(),
                                                  "z_m": [0.0] * int(good.sum()), "D_m": D, "CT": CTj,
                                                  "gamma_deg": float(g[j]), "TI": bp["TI"]}, ["deficit", "delta_m", "x0_m"])
                    d[good] = np.asarray(o["deficit"], float) * Uj[j] / U
                dsq += d * d
            Ufield = U * np.clip(1 - np.sqrt(dsq), 0, None)
            cs = ax.contourf(A / D, S / D, Ufield.reshape(A.shape), levels=np.linspace(0.3 * U, U, 15), cmap="Blues_r",
                             extend="min")
            for j in range(x.size):
                aj, sj = (np.array([x[j], y[j]]) - cmid) @ e + cmid @ e, (np.array([x[j], y[j]]) - cmid) @ n
                gr = np.radians(g[j])
                ax.plot([aj / D - 0.5 * np.sin(gr), aj / D + 0.5 * np.sin(gr)], [sj / D - 0.5 * np.cos(gr), sj / D + 0.5 * np.cos(gr)],
                        "k-", lw=3)
                ax.text(aj / D, sj / D + 0.8, "%.0f kW\n%+.0f deg" % (out["P_kW"][j], g[j]), ha="center", fontsize=8)
            ax.set(ylabel="to the right $s/D$", aspect="equal",
                   title="%s: farm power %.0f kW" % (tag, out["P_farm_kW"]))
            fig.colorbar(cs, ax=ax, label="wind speed $U$ [m/s]")
        axs[-1].set_xlabel("downwind $x/D$")
        fig.suptitle("Wake steering of %s (your bp2016_wake and steered_flow)" % sf["name"].split(": ", 1)[1].split(" at ")[0])
        fig.tight_layout()
    p = movie.still(fig, ctx["out"] / "farm.png")
    plt.close(fig)
    return [p]
