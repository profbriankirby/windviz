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
| 9 | Live view (windviz.live): a whole turbine to scale with its real blade, turning in real time in the browser, with signals chosen from a menu.  A local Python engine (standard-library web server on 127.0.0.1, Server-Sent Events for frames, POST for controls) runs the physics; the page draws with three.js (MIT, vendored in live/static).  Works offline and in Codespaces (port forwarding) | User, 2026-12-23: the fastest end result (native Python physics, graphics-card drawing); a matplotlib window is too slow for a 3-D turbine and has no window in a Codespace |
| 9a | Modular and crash-proof: each capability names the families it needs (live/capabilities.py) and appears only when they pass; a missing or broken windpower folder falls back to the published turbines; a source that raises pauses the run with its message, a NaN signal is sent as null -- the view never stops for a half-finished function | User, 2026-12-23 |
| 9b | Build-up scripts live outside this repository in SCRIPTS/windviz_buildup (01_spinning_turbine.py, ...): each adds one layer and uses only the windviz API.  Step 01 (done 2026-12-23): published geometry exported from the windIO descriptions (tools/export_turbines.py -> data/turbines), constant-speed source, the page | User, 2026-12-23 |
| 9c | Page layout: the turbine top left (60 % x 60 % by default), time histories below it as wide strips on one shared time axis, a right column with controls, the signal table (grouped by family; check to plot), x-y operating charts with the current state as a moving dot and a fading trail, capabilities, notes; draggable dividers; F shows the turbine alone.  Compass: the scene is east-north-up with a compass rose; a source's yaw_deg is the NACELLE POSITION (compass direction the rotor faces, deg clockwise from north, SCADA convention), default 225 deg (wind from the southwest); camera views relative to the wind (3/4, upwind, side, hub, ground) turn with the nacelle, and N, E, S, W look from that compass point | User, 2026-12-23 |
| 9d | Step 02, the steady operating point: windviz.live.homework calls the student's family-C operating_points ONCE at start-up on wind speeds 0-30 m/s (0.2 m/s steps plus both sides of cut-in and cut-out; about 0.03 s per speed) and, when T passes too, performance_tables on lambda 1-24 x pitch -2..32 deg for C_T; sources.SteadyOperation interpolates while the view runs (no dynamics yet).  Both run on the published turbine's data in the student's own package and the public visible cases, so any passing C or T version serves either turbine and windviz holds no answers.  Capabilities: steady_point [C], rotor_thrust [C, T].  Your own rotor (B) keeps step 01's constant speed (no rated power or speed limits) | User, 2026-12-23 |
| 9e | Time in the live view: SPEED (1, 2, 5, 10, 30, 60, 300 or 3600 x; no slow motion) speeds up the simulation -- wind, direction, controller, everything slow -- but never the drawing: the page always turns the rotor at its real rate Omega (its own drawn azimuth, advanced by Omega x wall time; equal to the simulated azimuth at real time), and later steps sway the tower and blades at their real frequencies with the simulated amplitude.  The time charts (up to 8, in 4 rows x 2 columns, one shared time axis labeled on the bottom row) show (window at real time) x SPEED, so traces cross the screen at the same pace at any speed.  Each frame carries every signal's min and max since the previous frame, drawn as a band under the line, so fast cycles (1P, 3P) are not aliased at high speed.  A quasi-steady source may declare max_dt_s and take longer steps; a dynamic source that cannot keep up shows the speed it achieves (the movie mode is the answer for long replays) | User, 2026-12-23 |
| 9f | Step 03, the torque loop: sources.TorqueLoop is the course's plant (the rigid rotor that grades control H: J dOmega/dt = Q_aero + Q_gen, RK4 at 0.05 s, Q_aero from the package's C_Q table, Q_gen clipped to [-Q_max, 0], P = -Q_gen Omega eta) with the student's family-E torque_step called once per step on the turbine sheet's torque-law constants.  Wind: the mean plus rotor-averaged turbulence from the public visible H cases, normalized by the IEC class B sigma_1 and looped with a 10 s cross-fade (homework.turbulence_bank); a slider scales it.  Stand-ins until step 04 (F, G, H), labeled as such: pitch = the student's C schedule where it is in region 3 at the present wind, else fine pitch (the torque law reads pitch >= 1 deg as region 3, so C's low-wind pitch would stall the rotor), rate-limited; parked when C parks the turbine at the MEAN wind.  Unlocked by C and E (thrust by T).  About 33 us per step (pure-Python lookups), about 1500 x real time | User, 2026-12-23 |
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
      live/             the live view: turbine geometry, meshes, sources, engine, capabilities,
                        local server, and the page (static/: html, js, three.js)
      data/             families.json, cases/, turbines/
    tools/freeze_cases.py   copies the courseware's visible cases into data/cases (instructor)
    tools/export_turbines.py  published turbine geometry (windIO) into data/turbines (instructor)

## Queue
- Live view build-up (decision 9b): 02 steady operating point (C; thrust with T) done 2026-12-23; 03 your torque law in
  turbulence, real-time loop (C, E) done 2026-12-23; 04 start-up and shut-down, pitch on the blades (F, G, H); 05 the
  signal menu for everything so far; 06 loads, root strain, tower motion (I, J, N, R; turbine_dynamics
  for instructor runs); 07 IPC and yaw (S, U); 08 running fatigue and cost (Q, AA); 09 a day hour by
  hour from SCADA (V).  Also: record the canvas as a movie; `windviz live` on the command line.
- Later releases: the remaining tdyn movies, PyVista 3-D.
