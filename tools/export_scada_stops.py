"""
export_scada_stops.py -- (instructor tool) write every turbine's logged stops (start, end, code,
message) during module V's two months into windviz, so level 12 can say WHY a turbine stopped.

Purpose: module V's public cases say whether a turbine was running in each 10-minute record, but
not why it was not.  The farms' status logs do: each stop is logged with its start and end and the
controller's message ("Max. wind speed", "Tower oscillation Y level 1", "Battery test", ...).
Level 12 labels a stopped turbine on the map and in the panel with that message.

Method: for each turbine of the farm (module V's order, homework.TURBINE_NUMBERS), read its status
log for the year from the Zenodo archive (Status_<Farm>_<n>_<year>-...csv inside the SCADA zip; the
archives are read in place, nothing is extracted), keep the rows whose Status is "Stop" and that
overlap the month, and write each as
    [turbine number, start, end, code, message]
with start and end in hours from the first of the month, 00:00 (the same clock as the 10-minute
records: the stop of turbine 15 at Penmanshiel on 3 April 2019, 03:57-04:14, empties exactly the
records 04:00 and, partly, 04:10).  A stop still open at the end of the log ends at its last hour.
The log's "IEC category" column is NOT used: it files the "Max. wind speed" stops under "low wind
speed"; the message text is the controller's own.
Sources: C. Plumley, Kelmarsh and Penmanshiel wind farm data, Cubico, Zenodo,
doi 10.5281/zenodo.16807551 and 10.5281/zenodo.5946808 (CC BY 4.0).
Inputs: DATA_ROOT (outside Dropbox) with the downloaded SCADA zips.
Outputs: src/windviz/data/scada/<version>_stops.json.  Usage: python tools/export_scada_stops.py.
Units: hours.  Packages: standard library only.
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
DATA_ROOT = "C:/Users/kirby/wind_data"      # folder holding kelmarsh/ and penmanshiel/ (Zenodo zips)

import csv                                   # noqa: E402
import datetime as dt                        # noqa: E402
import json                                  # noqa: E402
import zipfile                               # noqa: E402
from pathlib import Path                     # noqa: E402

from windviz.live import homework            # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "src" / "windviz" / "data" / "scada"
SOURCES = {"Kelmarsh": "C. Plumley, Kelmarsh wind farm data, Cubico, Zenodo, doi 10.5281/zenodo.16807551 (CC BY 4.0)",
           "Penmanshiel": "C. Plumley, Penmanshiel wind farm data, Cubico, Zenodo, doi 10.5281/zenodo.5946808 (CC BY 4.0)"}


# ---------------------------------------------------------------------------
# 1. One turbine's status log from the archives
# ---------------------------------------------------------------------------
def status_rows(farm, n, year):
    """The rows of turbine n's status log for the year (dicts keyed by the log's column names)."""
    folder = Path(DATA_ROOT) / farm.lower()
    prefixes = ("Status_%s_%d_%d-" % (farm, n, year), "Status_%s_%02d_%d-" % (farm, n, year))
    for z in sorted(folder.glob("%s_SCADA_%d*.zip" % (farm, year))):
        Z = zipfile.ZipFile(z)
        for name in Z.namelist():
            if name.startswith(prefixes):
                lines = Z.read(name).decode("utf-8", "replace").splitlines()
                i = next(i for i, line in enumerate(lines) if line.startswith("Timestamp start"))
                return list(csv.DictReader(lines[i:]))
    raise FileNotFoundError("no status log of %s turbine %d for %d under %s" % (farm, n, year, folder))


# ---------------------------------------------------------------------------
# 2. The stops of module V's month
# ---------------------------------------------------------------------------
def export(version):
    farm, _tname, year, month = homework.FARMS[version]
    t0 = dt.datetime(year, month, 1)
    t1 = dt.datetime(year + month // 12, month % 12 + 1, 1)
    hours = lambda s: (dt.datetime.strptime(s, "%Y-%m-%d %H:%M:%S") - t0).total_seconds() / 3600.0  # noqa: E731
    stops, counts = [], {}
    for n in homework.TURBINE_NUMBERS[version]:
        for r in status_rows(farm, n, year):
            if r.get("Status") != "Stop":
                continue
            a = r["Timestamp start"]
            b = r["Timestamp end"] if r["Timestamp end"] not in ("", "-") else t1.strftime("%Y-%m-%d %H:%M:%S")
            h0, h1 = hours(a), hours(b)
            if h1 <= 0.0 or h0 >= (t1 - t0).total_seconds() / 3600.0:
                continue                                               # outside the month
            msg = r["Message"].strip()
            stops.append([n, round(h0, 4), round(h1, 4), int(r["Code"]) if r["Code"].strip().lstrip("-").isdigit() else None, msg])
            counts[msg] = counts.get(msg, 0) + 1
    out = {"version": version, "farm": farm, "month": "%d-%02d" % (year, month),
           "note": "every logged stop: [turbine number, start h, end h, code, message], hours from the first of "
                   "the month 00:00, the clock of the 10-minute records",
           "source": SOURCES[farm], "stops": stops}
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / ("%s_stops.json" % version)
    path.write_text(json.dumps(out), encoding="utf-8")
    top = sorted(counts.items(), key=lambda kv: -kv[1])[:4]
    print("  %s (%s %d-%02d): %d stops; most common: %s" % (version, farm, year, month, len(stops),
          ", ".join("%s (%d)" % kv for kv in top)))
    return path


# ---------------------------------------------------------------------------
# 3. Both farms
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    print("Reading each turbine's status log from the Zenodo archives and keeping the logged stops of")
    print("module V's months (the controller's own message says why each turbine stopped):")
    paths = [export(v) for v in ("farm_V1", "farm_V2")]
    print("Level 12 labels a stopped turbine with its logged reason.  Wrote:")
    for p in paths:
        print("  " + str(p))
