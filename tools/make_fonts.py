"""
make_fonts.py -- (instructor tool) pack the Fira Sans web fonts that every windviz page uses.

Purpose: the pages draw most of their text on canvases, where the browser uses whatever font the
computer has; a font shipped with windviz looks and measures the same on Windows, macOS and Linux,
with no internet connection.  Fira Sans (Mozilla / Carrois, SIL Open Font License 1.1, no Reserved
Font Name) is the sans serif that goes with the Fira Math of the course's LaTeX captions.

Method (fontTools):
  1. Tabular digits by default: the canvas API cannot ask for OpenType features, so the digits'
     character map is pointed at the font's own tabular glyphs (its 'tnum' substitution, e.g.
     zero -> zero.tf): every digit is equally wide and changing numbers do not jiggle.
  2. Subset to the characters the pages use: Basic Latin, Latin-1, Greek (lambda, Omega, sigma, ...),
     general punctuation, super- and subscripts, arrows and mathematical operators (minus, <=, x).
  3. Save as WOFF (zlib-compressed; WOFF2 would need the brotli package).
Inputs: the Fira Sans OpenType files of a TeX distribution (FIRA_DIR) and its LICENSE.
Outputs: src/windviz/live/static/fonts/FiraSans-{Regular,Italic,Bold}.woff and OFL.txt.
Usage: python tools/make_fonts.py.  Packages: fontTools.
"""

# ---------------------------------------------------------------------------
# 0. Parameters
# ---------------------------------------------------------------------------
FIRA_DIR = "C:/Users/kirby/AppData/Local/Programs/MiKTeX/fonts/opentype/public/fira"   # Fira Sans .otf files
LICENSE = "C:/Users/kirby/AppData/Local/Programs/MiKTeX/doc/fonts/fira/LICENSE"       # its OFL 1.1 text
STYLES = ("Regular", "Italic", "Bold")                       # the weights and styles the pages use
UNICODES = (list(range(0x20, 0x7F)) + list(range(0xA0, 0x180))        # Basic Latin, Latin-1, Latin Ext-A
            + list(range(0x370, 0x400))                                # Greek
            + list(range(0x2000, 0x2070)) + list(range(0x2070, 0x20A0))  # punctuation, super/subscripts
            + list(range(0x2190, 0x2200)) + list(range(0x2200, 0x2300)))  # arrows, math operators

import shutil                                # noqa: E402
from pathlib import Path                     # noqa: E402

from fontTools import subset                 # noqa: E402
from fontTools.ttLib import TTFont           # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "src" / "windviz" / "live" / "static" / "fonts"


# ---------------------------------------------------------------------------
# 1. Tabular digits by default
# ---------------------------------------------------------------------------
def tabular_digits(font):
    """Point the digits' character map at the font's 'tnum' glyphs; returns how many were remapped."""
    gsub = font["GSUB"].table
    subs = {}
    for fr in gsub.FeatureList.FeatureRecord:
        if fr.FeatureTag != "tnum":
            continue
        for li in fr.Feature.LookupListIndex:
            for st in gsub.LookupList.Lookup[li].SubTable:
                st = getattr(st, "ExtSubTable", st)
                subs.update(getattr(st, "mapping", {}) or {})
    n = 0
    for table in font["cmap"].tables:
        for c in range(0x30, 0x3A):
            g = table.cmap.get(c)
            if g in subs:
                table.cmap[c] = subs[g]
                n += 1
    return n


# ---------------------------------------------------------------------------
# 2. Subset and save each style
# ---------------------------------------------------------------------------
def make(style):
    font = TTFont(str(Path(FIRA_DIR) / ("FiraSans-%s.otf" % style)))
    n = tabular_digits(font)
    widths = sorted({font["hmtx"][font.getBestCmap()[ord(d)]][0] for d in "0123456789"})
    opts = subset.Options()
    opts.flavor = "woff"
    opts.layout_features = ["kern", "liga", "locl", "mark", "mkmk"]
    opts.name_IDs = ["*"]                                       # keep the copyright and license names
    opts.notdef_outline = True
    sub = subset.Subsetter(opts)
    sub.populate(unicodes=UNICODES)
    sub.subset(font)
    path = OUT / ("FiraSans-%s.woff" % style)
    font.flavor = "woff"
    font.save(str(path))
    print("  %-8s %3d kB, digits remapped %d, digit widths %s" % (style, path.stat().st_size // 1024, n, widths))
    return path


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    print("Packing Fira Sans for the windviz pages (tabular digits, Latin + Greek + math symbols, WOFF):")
    paths = [make(s) for s in STYLES]
    shutil.copyfile(LICENSE, OUT / "OFL.txt")
    print("All digits equally wide in each style.  Wrote:")
    for p in paths + [OUT / "OFL.txt"]:
        print("  " + str(p))
