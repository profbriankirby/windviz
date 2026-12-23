# windviz -- project instructions

Visualizations for the wind energy course, for students' own computers: draw and animate their own
rotor, performance maps, controller, vibration modes and wind farm, with the functions of their
package windpower (turbine_courseware 3_support/docs/FARM_MAP.md, section 3; decision 28 and the
user decisions of 2026-12-23).  Not graded, never on Gradescope.  The plan and every decision:
`docs/PLAN.md`.  Read it before starting work in a new session.

The user's global CLAUDE.md (American spelling, teaching-level comments, plain ASCII, units,
citations, parameters at the top, pyflakes clean, terminal narrative of 5-30 lines, commit only
when asked) applies here too.  The rules below add to it; they follow the sibling repositories
`SCRIPTS/turbine_dynamics` and `SCRIPTS/turbine_farm`.

## Purpose and audience
- Readers are STUDENTS: the code, its messages and README are written for someone who has done
  some of the course's homework.  Every message says what to do next.
- The instructor's repositories import windviz for their own figures and movies (one copy of each
  drawing tool): `tdyn.viz` and turbine_farm's flow maps are thin imports of windviz.

## Code rules
- Python 3 only; numpy, scipy, matplotlib and imageio-ffmpeg (movies).  PyVista only as an
  optional extra, imported inside the module that needs it.
- Views take plain data (the JSON-able dicts the windpower functions return) or the course
  turbines and farms shipped in `src/windviz/data`.
- Unlocking: a view declares the course families whose functions it needs; windviz runs the
  student's functions on that family's visible cases (shipped, gzipped) and unlocks the view
  when they pass.  A view may use the course's reference only when the student asks for it
  (`--reference`), and then labels the picture "reference".
- Equations, units and sources in the comments, as in the sibling repositories.

## Tests
- pytest, one file per component in `tests/unit/`; tests use small synthetic data and a tiny
  sample windpower package in `tests/fixtures/`.
- Movies are tested by writing a few frames, not whole movies.

## Conventions
- SI units; plots follow the course's axis-label rules: "name $symbol$ [unit]", no unit for a
  dimensionless quantity, axes from zero when comparing magnitudes.
- Outputs (figures, movies) go to the folder the student names, default `windviz_out/` in the
  current folder.
