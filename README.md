# windviz

Draw and animate **your own** wind-turbine homework: your rotor in 3-D, your rotor's power map,
your controller flying the turbine through a gust, your vibration modes and Campbell diagram,
and the flow through a wind farm with your wake models.  windviz is not graded; it is for you.

## Install

You need Python 3.9 or newer (the same Python you use for the course).  In a terminal:

    pip install git+https://github.com/profbriankirby/windviz

(windviz is not on PyPI: install it from this address, not with `pip install windviz`.)
It brings numpy, scipy, matplotlib and imageio-ffmpeg; movies need nothing else.

## Use

Go to the folder that holds your `windpower` folder (the package you build in the course) and run

    windviz status

windviz runs your functions on each homework's visible cases -- the same cases as its design tool
page -- and shows which families pass and which views that unlocks.  Then draw a view:

    windviz rotor                  your rotor, still, from two directions
    windviz rotor --movie          ... and spinning
    windviz performance            your C_P and C_T maps (T), with your operating schedule (C)
    windviz dashboard --movie      your controller (H) through a gust; --set case=storm for a storm
    windviz modes --movie          your tower and blade modes (M, N), support structure (O), Campbell (P)
    windviz farm                   one wake (X), a whole farm (Y), wake steering (Z)

Pictures and movies are written to `windviz_out/` (change it with `--out <folder>`).

| Option | What it does |
|---|---|
| `--package <folder>` | your windpower folder, if windviz does not find it |
| `--version F2 B1 ...` | the versions you did (otherwise windviz finds the one that passes) |
| `--level <n>` | draw a simpler level than your highest |
| `--set key=value ...` | a view's settings, e.g. `windviz rotor --level 0 --set tsr=3 blades=4` |
| `--reference` | draw the course's answers to the visible cases (where a view offers it), labeled |
| `--fresh` | check every family again |

`windviz list` shows every view's levels and what unlocks the next one.

## The live view

A whole turbine to scale, turning in real time in your browser, with signals beside it:

    python -c "from windviz import live; live.run('IEA15MW')"

The folder `steps/` builds it up one layer at a time: `steps/01_spinning_turbine.py` ...
`steps/08_active_tower_damping.py`, each with its parameters at the top, each layer unlocked by
the course families it uses (table and how a step finds your package: steps/README.md).

It runs a small web server on your own computer (http://127.0.0.1:8765/; Ctrl+C stops it) and
grows with your homework: give it your folder (`live.run('your_rotor', package='.')`) and each
capability appears when the families it needs pass.  A missing or failing function never stops it.
With family C passing (`live.run('NREL5MW', package='.')`) the turbine flies your steady operating
schedule at a wind speed you set, with power, rotor-speed and pitch curves beside it; with T too,
the thrust from your performance tables.
With family E too, the rotor is flown by your torque_step through turbulent wind (rotor inertia, power
out, your torque-speed curve with the operating point moving on it).
With E, F, G and H, your whole controller starts the turbine from rest, runs it and stops it in a
storm, in the course's plant (brake, pitch actuator).
With T, I, J and N too, the blades carry your loads: your bending moment, cap strain, tip deflection and
tip-tower clearance, the blades drawn bent, and a running DEL (quasi-static).
With K, L and M, the loads go down the drivetrain and tower: your bearing moment, main-shaft
stress and gearbox torques, the tower-top moments, the tower's bending, buckling utilization and
deflection (the inset's "tower" view), and its frequencies (quasi-static).
With O (and M) and P (and N), the inset's "Campbell" view plots your tower's and rotating blade's
frequencies against rotor speed with the rotor orders 1P, 3P, 6P, 9P, the whirl of the rotor on its
mount and the crossings, and a line follows the current rotor speed (each family adds its lines).
With Q (and M-P), the turbine vibrates: the tower's fore-aft and side-side modes and each blade's
flap mode run in time by your newmark_modal, damped by your aero_damping; sliders add a rotor mass
imbalance (ice or snow), a pitch error on blade 1 and the load each blade loses passing the tower,
and the charts compare the flexible turbine with a rigid one, with your imbalance_response's
predicted sway and your dynamic_amplification of the tower-base fatigue load.
With R, your active tower damping acts on it: a fore-aft damper that pitches the blades with the
tower-top velocity, a side-side damper that adds generator torque, and a notch on the rotor speed
your controller sees, with an undamped twin of the whole turbine drawn in gray in the same wind;
sliders set the target added damping of each damper and switch the notch.
The speed menu (1 to 3600 x real time) speeds up the wind and everything slow, never the
rotor: it is always drawn turning at its real speed, and the time charts below it (up to 8)
stretch their window with the speed. Offshore (the IEA 15-MW on its monopile), a sea at 90 degrees to the wind -- set by its significant wave height and peak period -- pushes the tower sideways, weighted by the shape your family-M elements give the monopile: there the side-side damper pays. A slider sets the pitch loop's natural frequency for both turbines (your controller_params is run again): raised toward the tower frequency, the loop takes the tower's damping away and the tower rings. Build-up step 08 also opens on a rated rotor speed raised until 1P meets the side-side frequency, where the damper cuts the sway about as 1/zeta.

## What unlocks what

| View | Levels |
|---|---|
| rotor | A: your Glauert-optimum blade; B: the blade you designed (blade.json) |
| performance | T: your C_P and C_T maps; T + C: with your operating schedule |
| dashboard | E, F, G, H: your whole controller in the course's turbine |
| modes | M: tower; + N: blade; + O: support structure; + P: Campbell diagram |
| farm | X: one wake; + Y: a whole farm; + Z: wake steering |

A picture is only as right as the functions behind it, so a view unlocks only when its families
pass their visible cases.

## For the instructor

`tools/freeze_cases.py` copies the courseware's visible cases into `src/windviz/data`;
`tools/vendor_course.py` copies the course's simulation modules.  See `docs/PLAN.md`.

Data: course cases and turbines from the course (turbine_courseware); the SCADA-based cases use the
Kelmarsh and Penmanshiel open datasets (Plumley, Zenodo, CC BY 4.0).
