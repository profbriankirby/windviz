"""
windviz.flow.flowmap -- maps of the wind through a wind farm, drawn from plain fields.

Purpose
-------
One copy of the flow-map drawing (windviz docs/PLAN.md decision 5b): windviz's own farm view draws
the fields that a student's wake functions make, and turbine_farm (the instructor's repository)
draws the fields of its reference wake models, both through these functions.  Nothing here
computes a wake: the caller supplies the wind speed on a grid.

Frame (as turbine_courseware families X-Z and turbine_farm): theta = the direction the wind comes
FROM, clockwise from north; x east, y north (m).  Downwind unit vector e = -(sin theta, cos theta);
lateral unit vector n = (e_y, -e_x), to the RIGHT looking downwind.  A point p lies
    a = p . e  downwind   and   s = p . n  to the right
(the "aligned" frame of a row of turbines).  A rotor is drawn as a line of length D across the
wind; a yaw offset gamma (deg, positive deflects the wake to the right) turns it, so that its ends
sit at (a, s) +/- (D/2) (sin gamma, cos gamma).

Functions
  frame(theta)                    e, n
  plan_grid(x, y, D, ...)         an east/north grid around a farm
  aligned_grid(x, y, D, theta)    a grid along the wind around a row, with its (a, s) coordinates
  aligned_coords(x, y, theta, c)  turbines' (a, s) relative to the point c
  draw_plan(ax, ...)              map seen from above, east/north axes, turbines colored by a value
  draw_aligned(ax, ...)           map in the aligned frame in rotor diameters, rotors turned by yaw

Units: m, m/s, deg.  Packages: numpy, matplotlib.
"""

import numpy as np

CMAP = "Blues_r"                 # sequential: dark = slow (wake), light = free wind
VALUE_CMAP = "autumn"            # turbines colored by a value (power), a different hue family
INK, INK2 = "#1f1f1f", "#6b6b6b"


# ---------------------------------------------------------------------------
# 1. Frames and grids
# ---------------------------------------------------------------------------
def frame(theta_deg):
    """Downwind and right-hand unit vectors e, n (2,) for a wind from theta_deg (module header)."""
    t = np.radians(theta_deg)
    e = np.array([-np.sin(t), -np.cos(t)])
    return e, np.array([e[1], -e[0]])


def plan_grid(x, y, D, pad_D=4.0, nx=260, ny=160):
    """East/north grid (gx, gy, each (ny, nx), m) covering the turbines plus pad_D rotor diameters."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    pad = pad_D * D
    return np.meshgrid(np.linspace(x.min() - pad, x.max() + pad, nx),
                       np.linspace(y.min() - pad, y.max() + pad, ny))


def aligned_coords(x, y, theta_deg, center):
    """Downwind a and rightward s (m) of the points (x, y) relative to the point center (2,)."""
    e, n = frame(theta_deg)
    d = np.column_stack([np.asarray(x, float), np.asarray(y, float)]) - np.asarray(center, float)
    return d @ e, d @ n


def aligned_grid(x, y, D, theta_deg, up_D=2.0, down_D=8.0, half_D=3.0, nx=260, ny=160):
    """Grid along the wind around a row of turbines: east/north points (gx, gy) and their aligned
    coordinates (A, S) relative to the turbines' mean position (all (ny, nx), m), spanning up_D
    diameters upwind of the first turbine to down_D downwind of the last and half_D to each side
    of the mean."""
    e, n = frame(theta_deg)
    c = np.array([np.mean(x), np.mean(y)])
    a, s = aligned_coords(x, y, theta_deg, c)
    A, S = np.meshgrid(np.linspace(a.min() - up_D * D, a.max() + down_D * D, nx),
                       np.linspace(s.min() - half_D * D, s.max() + half_D * D, ny))
    return c[0] + A * e[0] + S * n[0], c[1] + A * e[1] + S * n[1], A, S


def _levels(U_inf, normalized, lo=0.3):
    top = 1.0 if normalized else float(U_inf)
    return np.linspace(lo * top, top, 15)


def _rotor_ends(D, gamma_deg):
    """Offsets (2, 2) of a rotor line's two ends in the aligned frame (a, s)."""
    g = np.radians(gamma_deg)
    h = 0.5 * D * np.array([np.sin(g), np.cos(g)])
    return np.stack([-h, h])


# ---------------------------------------------------------------------------
# 2. Drawing
# ---------------------------------------------------------------------------
def draw_plan(ax, gx, gy, U, x, y, D, theta_deg, U_inf, values=None, value_label="",
              yaw_deg=None, title="", fig=None, normalized=False):
    """Flow map seen from above on east/north axes: contours of the wind speed U (m/s, on the grid
    gx, gy; or U / U_inf when normalized), each rotor as a line across the wind (turned by its
    yaw), the turbines colored by `values` (e.g. power, kW) when given, and an arrow in the upwind corner showing where
    the wind blows.  fig: draw colorbars on it.  Returns the contour set."""
    e, n = frame(theta_deg)
    x, y = np.asarray(x, float), np.asarray(y, float)
    F = np.asarray(U, float) / (U_inf if normalized else 1.0)
    cs = ax.contourf(gx, gy, F, levels=_levels(U_inf, normalized), cmap=CMAP, extend="min")
    yaw = np.zeros(x.size) if yaw_deg is None else np.asarray(yaw_deg, float)
    for j in range(x.size):
        ends = _rotor_ends(D, yaw[j])
        p = np.array([x[j], y[j]]) + ends[:, :1] * e + ends[:, 1:] * n
        ax.plot(p[:, 0], p[:, 1], "-", color=INK, lw=1.6, zorder=3)
    if values is not None:
        sc = ax.scatter(x, y, c=np.asarray(values, float), s=22, cmap=VALUE_CMAP, edgecolors=INK,
                        linewidths=0.5, zorder=4, vmin=0)
    # wind arrow in the corner the wind comes from (the corner farthest upwind), pointing downwind
    span = max(np.ptp(gx), np.ptp(gy))
    mid = np.array([0.5 * (gx.min() + gx.max()), 0.5 * (gy.min() + gy.max())])
    corners = np.array([[gx.min(), gy.min()], [gx.max(), gy.min()], [gx.min(), gy.max()],
                        [gx.max(), gy.max()]])
    up = corners[np.argmin((corners - mid) @ e)]
    tail = up + 0.12 * (mid - up)
    ax.annotate("", xy=tail + 0.07 * span * e, xytext=tail,
                arrowprops=dict(arrowstyle="->", lw=2, color=INK))
    ax.set(xlabel="east $x$ [m]", ylabel="north $y$ [m]", aspect="equal", title=title)
    if fig is not None:
        # colorbars under the map, so that long titles stay clear of them; each colorbar takes its
        # room from the axes, so the one made LAST sits next to the map: the wind speed
        kw = dict(orientation="horizontal", fraction=0.035, aspect=50)
        if values is not None:
            fig.colorbar(sc, ax=ax, pad=0.10, label=value_label, **kw)
        fig.colorbar(cs, ax=ax, pad=0.09, **kw,
                     label="wind speed $U/U_\\infty$" if normalized else
                     "wind speed at hub height $U$ [m/s]")
    return cs


def draw_aligned(ax, A, S, U, a_t, s_t, D, U_inf, yaw_deg=None, labels=None, title="",
                 fig=None, normalized=False):
    """Flow map in the aligned frame (downwind a/D across, rightward s/D up): contours of U (m/s;
    U / U_inf when normalized) on the grid (A, S) (m), each rotor at (a_t, s_t) (m) as a line
    turned by its yaw, an optional text label above each rotor.  Returns the contour set."""
    F = np.asarray(U, float) / (U_inf if normalized else 1.0)
    cs = ax.contourf(A / D, S / D, F, levels=_levels(U_inf, normalized), cmap=CMAP, extend="min")
    a_t, s_t = np.atleast_1d(np.asarray(a_t, float)), np.atleast_1d(np.asarray(s_t, float))
    yaw = np.zeros(a_t.size) if yaw_deg is None else np.asarray(yaw_deg, float)
    for j in range(a_t.size):
        ends = _rotor_ends(D, yaw[j])
        ax.plot((a_t[j] + ends[:, 0]) / D, (s_t[j] + ends[:, 1]) / D, "-", color=INK, lw=3,
                zorder=3)
        if labels is not None:
            ax.text(a_t[j] / D, s_t[j] / D + 0.8, labels[j], ha="center", fontsize=8, color=INK,
                    zorder=4)
    ax.set(xlabel="downwind $a/D$", ylabel="to the right $s/D$", aspect="equal", title=title)
    if fig is not None:
        fig.colorbar(cs, ax=ax, label="wind speed $U/U_\\infty$" if normalized else
                     "wind speed $U$ [m/s]")
    return cs
