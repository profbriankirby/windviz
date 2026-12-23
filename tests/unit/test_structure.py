"""
Tests of windviz.structure: the drawing tools moved from turbine_dynamics (blade, tower and turbine
movies, blade mode shapes; windviz docs/PLAN.md decision 5a).  They use synthetic scenes only --
the physics that builds real scenes stays in turbine_dynamics, whose own tests and drivers check
the drawings of the real turbines -- and pure geometric identities:
  - an exact rotation matrix is orthonormal with determinant 1 and leaves its axis fixed;
  - a twisted chord keeps its length at any display amplitude;
  - the drawn section motion tends to the beam's small-rotation motion u + theta x a;
  - an inextensible straight blade drawn tilted by u1 = a r shortens by (A a)^2 r / 2;
  - the display amplitude is amp_frac x the largest chord / the largest edge motion.
Each test appends a line to tests/reports/windviz.txt (human-readable record).
"""

from pathlib import Path

import numpy as np

from windviz.structure import blade_movie, blade_shapes, tower_movie, turbine_movie

REPORT = Path(__file__).resolve().parents[1] / "reports" / "windviz.txt"


def record(line):
    REPORT.parent.mkdir(exist_ok=True)
    with REPORT.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


BETA = np.deg2rad([13.0, 5.0, 0.0])                 # twist at three stations (rad)
D_LE, D_TE = np.array([1.0, 0.8, 0.3]), np.array([2.5, 1.6, 0.7])   # edge distances (m)
R = np.array([10.0, 30.0, 60.0])                    # station radii (m)


def synthetic_blade_scene(L=60.0, n=80):
    """A tapered, twisted blade with one flap mode u1 = (r/L)^2 and one twist mode th3 = r/L."""
    def stations(r):
        x = r / L
        q = np.zeros((2, r.size, 6))
        q[0, :, 0], q[0, :, 4] = x**2, -2 * x / L          # flap: u1 and its slope (th2 = -u1')
        q[1, :, 5] = x                                     # torsion
        c = 4.0 - 2.5 * x                                  # chord (m)
        return {"r_m": r, "beta_rad": np.deg2rad(13.0 * (1 - x)), "d_le_m": 0.25 * c,
                "d_te_m": 0.75 * c, "q": q}, c
    out, c_out = stations(np.linspace(0.0, L, n))
    r_ch = np.array(blade_movie.STATION_FRACTIONS) * L
    ch, c_ch = stations(r_ch)
    th = np.linspace(0, 2 * np.pi, 41)
    ch["foil_pts"] = np.stack([np.column_stack([0.06 * cc * np.sin(th),
                                                0.5 * cc * (1 + np.cos(th)) - 0.25 * cc])
                               for cc in c_ch])
    return {"L_m": L, "chord_max_m": float(c_out.max()), "beta_mid_rad": float(np.deg2rad(6.5)),
            "freq_Hz": np.array([0.7, 5.0]), "out": out, "ch": ch}


# ---------------------------------------------------------------------------
# 1. Geometry
# ---------------------------------------------------------------------------
def test_rotvec_matrix_is_a_rotation():
    rng = np.random.default_rng(3)
    th = rng.normal(size=(5, 3))
    Rm = turbine_movie.rotvec_matrix(th)
    assert np.allclose(Rm @ np.swapaxes(Rm, -1, -2), np.eye(3), atol=1e-12)
    assert np.allclose(np.linalg.det(Rm), 1.0)
    assert np.allclose(np.einsum("kij,kj->ki", Rm, th), th)          # axis unchanged
    eps = 1e-7 * th[0]
    K = np.array([[0, -eps[2], eps[1]], [eps[2], 0, -eps[0]], [-eps[1], eps[0], 0]])
    assert np.allclose(turbine_movie.rotvec_matrix(eps), np.eye(3) + K, atol=1e-13)
    record("structure: rotvec_matrix orthonormal, det 1, axis fixed, small-angle limit I + K")


def test_twisted_chord_keeps_length_and_small_motion_is_linear():
    q = np.zeros((3, 6))
    q[:, 5] = 1.0
    le, te = blade_movie.edge_points(R, BETA, D_LE, D_TE, q, 0.6)
    assert np.allclose(np.linalg.norm(te - le, axis=1), D_LE + D_TE)
    e_c, _ = blade_movie.chord_frame(BETA + 0.6)
    assert np.allclose((te - le) / (D_LE + D_TE)[:, None], e_c)
    q = np.random.default_rng(1).normal(size=(3, 6))
    eps = 1e-7
    le0, te0 = blade_movie.edge_points(R, BETA, D_LE, D_TE, q, 0.0)
    le1, te1 = blade_movie.edge_points(R, BETA, D_LE, D_TE, q, eps)
    lin_le, lin_te = blade_movie.linear_motion(R, BETA, D_LE, D_TE, q)
    assert np.allclose((le1 - le0) / eps, lin_le, atol=1e-5)
    assert np.allclose((te1 - te0) / eps, lin_te, atol=1e-5)
    record("structure: chord length kept under 0.6 rad of drawn twist; linear limit u + theta x a")


def test_foreshortening_of_a_tilted_line():
    r = np.linspace(0.0, 50.0, 201)
    a, A = 0.3, 2.0
    q = np.zeros((r.size, 6))
    q[:, 0] = a * r
    d = turbine_movie.foreshortening(r, q, A)
    assert np.allclose(d, 0.5 * (A * a)**2 * r)
    record("structure: foreshortening of u1 = a r is (A a)^2 r / 2 (%.2f m at r = 50 m)" % d[-1])


def test_trace_magnification_and_tower_helpers():
    assert [turbine_movie.trace_magnification(x) for x in (1.0, 0.2, 0.15, 0.03, 1e-9)] == \
        [1, 1, 2, 10, 1]
    p = np.array([[0.0, 1.0]])
    assert np.allclose(tower_movie.rotate_view(p, 0.1, "fore-aft"), [[np.sin(0.1), np.cos(0.1)]])
    z = tower_movie.zigzag([0, 0], [0, 10], n=4, width=0.5)
    assert np.allclose(z[0], [0, 0]) and np.allclose(z[-1], [0, 10])
    assert np.isclose(np.abs(z[:, 0]).max(), 0.5)
    record("structure: trace magnification steps, view rotation turns +z toward +h, spring symbol")


# ---------------------------------------------------------------------------
# 2. Blade scene drawing
# ---------------------------------------------------------------------------
def test_blade_display_amplitude_and_still():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sc = synthetic_blade_scene()
    A = blade_movie.display_amplitude(sc, 0, amp_frac=0.35)
    o = sc["out"]
    le, te = blade_movie.linear_motion(o["r_m"], o["beta_rad"], o["d_le_m"], o["d_te_m"],
                                       o["q"][0])
    peak = max(np.linalg.norm(le, axis=1).max(), np.linalg.norm(te, axis=1).max())
    assert np.isclose(A, 0.35 * sc["chord_max_m"] / peak)
    A_t = blade_movie.display_amplitude(sc, 1, amp_frac=0.35, max_twist_deg=20.0)
    assert np.isclose(A_t, np.deg2rad(20.0))                        # twist cap: th3 max = 1
    fig = blade_movie.draw_mode_still(sc, 0, title="synthetic", subtitle="flap")
    assert len(fig.axes) == 5
    plt.close(fig)
    record("structure: synthetic blade, flap amplitude %.3f m/unit, torsion capped at %.3f rad; "
           "still has 5 panels" % (A, A_t))


def test_blade_shapes_scaling():
    x = np.linspace(0, 1, 11)
    s = np.zeros((11, 6))
    s[:, 0], s[:, 5] = 0.2 * x**2, -0.1 * x
    comps = blade_shapes.scaled_components(s, np.full(11, 3.0))
    assert np.isclose(np.abs(comps).max(), 1.0)
    assert np.allclose(comps[2], 0.3 * x / 0.3)                   # w_TE = -th3 d_TE, largest
    record("structure: blade shapes scaled to a largest |component| of 1; w_TE = -th3 d_TE")
