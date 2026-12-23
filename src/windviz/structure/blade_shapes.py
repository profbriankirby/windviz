"""
windviz.structure.blade_shapes -- blade mode shapes drawn with all components in meters
(moved from turbine_dynamics tdyn.viz.blade_shapes; windviz docs/PLAN.md decision 5a).

Purpose
-------
A blade mode has displacements (m) and rotations (rad).  To compare them on one axis, the
twist th3 is drawn as the motion it gives the trailing edge, normal to the chord:
    w_TE(r) = -th3(r) * d_TE(r)    (m),   d_TE = distance from the reference axis to the
                                          trailing edge (from the blade planform)
(small rotation; a positive th3 about x3 moves the trailing edge, which lies at +x2, along
e3 x e_chord = -e_norm, hence the minus: w_TE > 0 is trailing-edge motion in the same sense
as a positive flap displacement u1).  The flap displacement u1 and edge displacement u2 of the
reference axis are drawn as they are.  Each mode is scaled so the largest of |u1|, |u2|, |w_TE|
along the span is 1, so which motion dominates is visible regardless of units.

Inputs: one mode's shape (n_nodes, 6) = [u1, u2, u3, th1, th2, th3] at the nodes, the nodes'
positions as x = r / L, and d_TE (m) at the nodes.  Outputs: arrays / matplotlib artists.
Units: m.  Packages: numpy, matplotlib.
"""

import numpy as np

MOTION_COLORS = {"flap u1": "#d81b60", "edge u2": "#8d6e63",
                 "twist: trailing-edge motion": "#37474f"}   # differ from blade colors


def scaled_components(shape, d_te_m):
    """u1, u2, w_TE (3, n_nodes) of one mode shape (n_nodes, 6), scaled so the largest |.|
    is 1 (module header)."""
    s = np.asarray(shape, float)
    comps = np.stack([s[:, 0], s[:, 1], -s[:, 5] * np.asarray(d_te_m, float)])
    k = np.unravel_index(np.argmax(np.abs(comps)), comps.shape)
    return comps / comps[k]


def plot_components(ax, x, comps, ls="-", label=True, lw=2.0, alpha=1.0):
    """Draw u1, u2 and w_TE (scaled_components) against x = r / L on ax."""
    for (name, col), y in zip(MOTION_COLORS.items(), comps):
        ax.plot(x, y, ls, color=col, lw=lw, alpha=alpha, label=name if label else None)
    ax.axhline(0, color="#6b6b6b", lw=0.6)
    ax.set_xlim(0, 1)
    lim = max(1.15, 1.05 * np.abs(comps).max())
    ax.set_ylim(-lim, lim)
    ax.grid(True, color="#e6e6e6", lw=0.8)
