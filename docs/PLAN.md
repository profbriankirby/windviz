# windviz -- plan

## Decisions

| # | Decision | Reason |
|---|----------|--------|
| 1 | Own sibling repository SCRIPTS/windviz, public on GitHub (profbriankirby/windviz); pip-installable | Students install it on their own computers (courseware decision 28) |
| 2 | Python only; numpy, scipy, matplotlib, imageio-ffmpeg; PyVista an optional extra later | Everything shared with students is Python; works on Windows and macOS without compilers (user, 2026-12-23) |
| 3 | First release: unlocking framework, command line, five views -- rotor (A, B), performance (T, C), controller dashboard (E-H), modes and Campbell (M-P), farm flow (X-Z) | User, 2026-12-23 |
| 4 | Unlocking runs the student's functions on the shipped visible cases of each family (gzipped copies of the practice pages' cases); a view unlocks when the families it needs pass | User, 2026-12-23: the picture is only as right as the functions behind it |
| 5 | One copy: tdyn.viz and turbine_farm's flow maps become thin imports of windviz; their movies are rerun to show them unchanged | User, 2026-12-23 |
| 5a | Done for the drawing-only modules (beam_movie, section_drawing -> windviz.structure; tdyn.viz re-exports them; tdyn's tests and 01_cantilever_check rerun).  NOT yet for blade_movie, tower_movie, turbine_movie, blade_shapes: they call tdyn physics (planform, blade stations, foundation springs, mode motion), and some of that physics is graded homework (e.g. O's footing_springs); moving it into this PUBLIC repository would publish answers.  They move after a refactor that separates the drawing (here) from the physics (kept in tdyn, passed in as data) | 2026-12-23 |
| 5b | turbine_farm's flow maps: its scripts draw their own figures with matplotlib; nothing to move until windviz.views.farm takes plain fields (queued) | 2026-12-23 |
| 7 | --reference draws the expected outputs of the visible cases (public on the practice pages); no reference FUNCTIONS are shipped, so the dashboard and the farm's flow fields have no reference mode | Public repository: no homework answers |
| 8 | The student's module is compiled from its source on every load (not from a cached .pyc) | An edit within the same second and of the same size would otherwise be missed |
| 6 | Cases with a whole-turbine simulation (family H's closed loop) are run through the course's simulation module, vendored from the courseware (tools/vendor_course.py -> windviz.course); a family passes when every closed-loop case earns full marks | The dashboard needs the student's controller in the loop |

## Layout

    src/windviz/
      cli.py            command line: windviz status | list | <view> [options]
      student.py        finds the student's windpower package and loads a module from it
      cases.py          the shipped visible cases (data/cases/<version>.json.gz) and the family table
      grading.py        runs a function on its cases and compares (vendored from courseware)
      unlock.py         which families pass, which views are unlocked, what unlocks next
      registry.py       the views and what each needs
      movie.py          writing movies (imageio-ffmpeg) and stills
      views/            one module per view
      data/             families.json, cases/, turbines/
    tools/freeze_cases.py   copies the courseware's visible cases into data/cases (instructor)

## Queue
- Later releases: day replay of a SCADA day, the live-readout turbine movie (power, stresses,
  fatigue, cost, controller and supervisor), the remaining tdyn movies, PyVista 3-D.
