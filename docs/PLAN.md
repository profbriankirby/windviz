# windviz -- plan

## Decisions

| # | Decision | Reason |
|---|----------|--------|
| 1 | Own sibling repository SCRIPTS/windviz, public on GitHub (profbriankirby/windviz); pip-installable | Students install it on their own computers (courseware decision 28) |
| 2 | Python only; numpy, scipy, matplotlib, imageio-ffmpeg; PyVista an optional extra later | Everything shared with students is Python; works on Windows and macOS without compilers (user, 2026-12-23) |
| 3 | First release: unlocking framework, command line, five views -- rotor (A, B), performance (T, C), controller dashboard (E-H), modes and Campbell (M-P), farm flow (X-Z) | User, 2026-12-23 |
| 4 | Unlocking runs the student's functions on the shipped visible cases of each family (gzipped copies of the practice pages' cases); a view unlocks when the families it needs pass | User, 2026-12-23: the picture is only as right as the functions behind it |
| 5 | One copy: tdyn.viz and turbine_farm's flow maps become thin imports of windviz; their movies are rerun to show them unchanged | User, 2026-12-23 |
| 5a | Done (2026-12-23).  All of tdyn.viz's drawing is here, in windviz.structure: beam_movie, section_drawing, blade_movie, blade_shapes, tower_movie, turbine_movie.  The physics stays in turbine_dynamics and reaches windviz as plain dicts: the blade scene (tdyn.viz.blade_movie.blade_scene: planform, twist, mode shapes at the stations), the tower scene (tower_scene: calls the foundation springs, graded in family O), the turbine scene and motion (turbine_scene, turbine_motion: mode history, Coleman kinematics, tip ring).  tdyn.viz keeps the old entry points as thin wrappers, so its drivers and tests are unchanged; stills before and after the split were pixel-identical (MD5 of the rendered canvas), tdyn's 28 movie tests pass.  Only rotvec_matrix (the Rodrigues formula, pure geometry) exists in both repositories | Public repository: no homework answers; one copy of each drawing |
| 5b | Done (2026-12-23).  windviz.flow.flowmap draws flow maps from plain fields (plan view east/north with turbines colored by power and rotors turned by yaw; aligned view along the wind in rotor diameters).  windviz's farm view computes its fields from the student's functions and draws through it; turbine_farm computes its fields from the reference wake models (tfarm.farm.flow_field, tfarm.steering.flow_field) and draws through it in scripts/07_flow_maps.py | One copy of the drawing; the reference wake models stay in turbine_farm |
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
      structure/        drawings and movies moved from tdyn.viz: beam, blade (and its mode shapes),
                        tower, whole turbine; they draw plain scene / motion dicts
      flow/             flow maps of farms drawn from plain fields (shared with turbine_farm)
      course/           the course's plant and closed-loop simulation (vendored, for family H)
      data/             families.json, cases/, turbines/
    tools/freeze_cases.py   copies the courseware's visible cases into data/cases (instructor)

## Queue
- Later releases: day replay of a SCADA day, the live-readout turbine movie (power, stresses,
  fatigue, cost, controller and supervisor), the remaining tdyn movies, PyVista 3-D.
