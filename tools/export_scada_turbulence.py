"""
export_scada_turbulence.py -- (instructor tool) write the 10-minute turbulence intensity of every
turbine and record of module V's two months into windviz, for level 12's wake model.

Purpose: module V's public cases carry power, availability, nacelle heading, wind and temperature,
but not the 10-minute standard deviation of the wind, which a Gaussian wake model needs (its wake
widens faster in more turbulent air).  Level 12 takes the farm's turbulence intensity at each moment
as the mean over the free-stream turbines (as the instructor's BEM_pywake.py day mode).

Method: for each turbine of the farm (in module V's column order, homework.TURBINE_NUMBERS), read its
year of 10-minute records (the Zenodo data rebuilt by build_dataset.py), pick the records of the
month on the 10-minute grid from the first of the month (each matched to within 9 s), and write
    TI = sigma_U / U      (nacelle anemometer; a ratio, so any wind correction factor cancels)
as NaN (null) where either is missing or U < 1 m/s.  The alignment with module V's rows is checked
on the power: the records' power must equal the case's to within 0.1 kW.
Sources: C. Plumley, Kelmarsh and Penmanshiel wind farm data, Cubico, Zenodo,
doi 10.5281/zenodo.16807551 and 10.5281/zenodo.5946808 (CC BY 4.0).
Inputs: DATA_ROOT (outside Dropbox); module V's visible cases (for the alignment check).
Outputs: src/windviz/data/scada/<version>_ti.json.  Usage: python tools/export_scada_turbulence.py.
Units: TI dimensionless.  Packages: numpy, scipy.
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
DATA_ROOT = "C:/Users/kirby/wind_data"      # folder holding kelmarsh/ and penmanshiel/ (.mat per turbine-year)
U_MIN = 1.0                                 # below this wind (m/s) TI is not defined (set NaN)
P_TOL_KW = 0.1                              # alignment check: records' power vs the case's (kW)

# ---------------------------------------------------------------------------
# 1. Set-up
# ---------------------------------------------------------------------------
import datetime as dt                        # noqa: E402
import json                                  # noqa: E402
from pathlib import Path                     # noqa: E402

import numpy as np                           # noqa: E402
from scipy.io import loadmat                 # noqa: E402

from windviz import cases                    # noqa: E402
from windviz.live import homework            # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "src" / "windviz" / "data" / "scada"


# ---------------------------------------------------------------------------
# 2. One farm
# ---------------------------------------------------------------------------
def export(version):
    farm, _tname, year, month = homework.FARMS[version]
    P_case = np.array(next(c for c in cases.visible(version) if c["function"] == "operating")["inputs"]["P_kW"], float)
    T = P_case.shape[0]
    grid = dt.datetime(year, month, 1).toordinal() + 366 + np.arange(T) / 144.0   # MATLAB datenums
    TI = np.full((T, P_case.shape[1]), np.nan)
    worst = 0.0
    for j, n in enumerate(homework.TURBINE_NUMBERS[version]):
        m = loadmat(str(Path(DATA_ROOT) / farm.lower() / ("%s_%d_%d.mat" % (farm, n, year))))
        t, U, S, P = (m[k].ravel().astype(float) for k in ("t", "U", "Ustd", "P"))
        i = np.clip(np.searchsorted(t, grid - 1e-4), 0, t.size - 1)
        ok = np.abs(t[i] - grid) < 1e-4                                # within 9 s of the grid
        u, s, p = np.where(ok, U[i], np.nan), np.where(ok, S[i], np.nan), np.where(ok, P[i], np.nan)
        both = np.isfinite(p) & np.isfinite(P_case[:, j])
        if both.any():
            worst = max(worst, float(np.max(np.abs(p[both] - P_case[both, j]))))
        TI[:, j] = np.where(np.isfinite(u) & np.isfinite(s) & (u >= U_MIN), s / u, np.nan)
    if worst > P_TOL_KW:
        raise SystemExit("%s: records do not match module V's rows (power differs by %.2f kW)" % (farm, worst))
    OUT.mkdir(parents=True, exist_ok=True)
    out = {"version": version, "farm": farm, "month": "%04d-%02d" % (year, month),
           "note": "10-minute turbulence intensity sigma_U / U of each turbine (nacelle anemometer), in module V's "
                   "row and column order", "source": "C. Plumley, %s wind farm data, Cubico, Zenodo (CC BY 4.0)" % farm,
           "TI": [[None if not np.isfinite(x) else round(float(x), 4) for x in row] for row in TI]}
    (OUT / ("%s_ti.json" % version)).write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print("  %s %s: %d records x %d turbines, median TI %.3f (power matches module V within %.2f kW)"
          % (farm, out["month"], T, TI.shape[1], float(np.nanmedian(TI)), worst))


if __name__ == "__main__":
    print("Writing the 10-minute turbulence intensity of module V's months into windviz:")
    for v in homework.FARMS:
        export(v)
    print("Wrote %s/<version>_ti.json." % OUT)
