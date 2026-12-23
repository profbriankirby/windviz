"""
Tests of windviz.flow.flowmap, the flow-map drawing shared with turbine_farm (windviz docs/PLAN.md
decision 5b): the frame (wind from the west blows east, "right" looking downwind is south), the
aligned grid's coordinates, and that both map kinds draw a synthetic field.
Each test appends a line to tests/reports/windviz.txt (human-readable record).
"""

from pathlib import Path

import numpy as np

from windviz.flow import flowmap as fmap

REPORT = Path(__file__).resolve().parents[1] / "reports" / "windviz.txt"


def record(line):
    REPORT.parent.mkdir(exist_ok=True)
    with REPORT.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


def test_frame_and_aligned_grid():
    e, n = fmap.frame(270.0)
    assert np.allclose(e, [1, 0]) and np.allclose(n, [0, -1])
    x, y, D = np.array([0.0, 500.0]), np.array([0.0, 0.0]), 80.0
    gx, gy, A, S = fmap.aligned_grid(x, y, D, 270.0, 2.0, 8.0, 3.0, 40, 20)
    a, s = fmap.aligned_coords(gx.ravel(), gy.ravel(), 270.0, [x.mean(), y.mean()])
    assert np.allclose(a, A.ravel()) and np.allclose(s, S.ravel())
    assert np.isclose(A.min(), -250 - 2 * D) and np.isclose(A.max(), 250 + 8 * D)
    record("flowmap: frame of a west wind (e east, n south); aligned grid round-trips to (a, s)")


def test_both_maps_draw():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    x, y, D, U = np.array([0.0, 500.0]), np.array([0.0, 0.0]), 80.0, 8.0
    gx, gy = fmap.plan_grid(x, y, D, 3.0, 50, 30)
    field = U * (1 - 0.3 * np.exp(-(gy / D) ** 2) * (gx > 0))
    fig, ax = plt.subplots()
    fmap.draw_plan(ax, gx, gy, field, x, y, D, 270.0, U, values=[900.0, 600.0], value_label="P [kW]",
                   yaw_deg=[20.0, 0.0], fig=fig, title="synthetic")
    assert len(fig.axes) == 3                      # map and two colorbars
    plt.close(fig)
    gx, gy, A, S = fmap.aligned_grid(x, y, D, 270.0)
    fig, ax = plt.subplots()
    fmap.draw_aligned(ax, A, S, field.mean() * np.ones_like(A), [-250.0, 250.0], [0.0, 0.0], D, U,
                      labels=["a", "b"], fig=fig)
    assert len(fig.axes) == 2
    plt.close(fig)
    record("flowmap: plan map (2 colorbars) and aligned map draw a synthetic field")
