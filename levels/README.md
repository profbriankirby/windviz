# windviz levels -- building the live turbine simulator, one layer at a time

Each numbered script adds one layer to the live view of a whole turbine (windviz.live): drawn to
scale with its real blade, turning in real time in your browser, with signals beside it.  The
scripts use only the windviz API, so they show how the simulator is assembled from windviz's
pieces: turbine geometry, a SOURCE that moves the turbine, the engine that runs it against the
clock, and the page.

Run a level:  `python 01_spinning_turbine.py`  (parameters at the top; Ctrl+C to stop).
The page opens at http://127.0.0.1:8765/ (your own computer only).

Your windpower package: set PACKAGE at the top of a script to the folder that holds it.  Left at
None, the level looks in the environment variable WINDPOWER_PATH, then in a file
`local_packages.json` beside the scripts, one folder per level (for a copy of your package per
stage; git ignores it):

    {"02": "C:/Users/me/wind_through_C", "05": "C:/Users/me/wind_through_N"}

With none found the level still runs and shows what needs no module.  The levels, their titles and
the capabilities each adds are listed in windviz.live.levels; the modules come from those
capabilities (windviz.live.capabilities).

| Level | Script | Adds | Unlocked by |
|---|---|---|---|
| 01 | 01_spinning_turbine.py | the turbine to scale, turning at a constant speed; settings, signals, strip charts | nothing (your blade: B) |
| 02 | 02_steady_operating_point.py | your steady operating schedule at a wind speed you set (or a slow wind ramp): Omega, lambda, pitch, Cp, power; Ct and thrust from your tables | C (thrust: T) |
| 03 | 03_torque_law_in_turbulence.py | your torque law (torque_step) flying the rotor through turbulent wind: rotor inertia, power out, torque-speed chart; pitch and parking are stand-ins from your schedule until level 04 | C, E (thrust: T) |
| 04 | 04_start_run_stop.py | your whole controller (H, with your E, F, G): starts the turbine from rest, runs it, stops it in a storm; supervisor mode, brake, pitch demand and actual pitch | E, F, G, H |
| 05 | 05_blade_loads.py | your blade loads, quasi-static: loads along the span (your BEM), bending moment, cap strain, tip deflection and tip-tower clearance (J), running DEL (I), blade frequencies (N); the blades drawn bent | T, I, J, N (E-H) |
| 06 | 06_drivetrain_and_tower.py | your drivetrain and tower loads, quasi-static: front-bearing moment, main-shaft stress and gearbox torques (K), tower-top moments, the tower's bending moment and buckling utilization, its frequencies (L), its deflection from your finite elements (M); inset view "tower" (deflection drawn x20) | K, L, M (E-H) |
| 07 | 07_campbell_diagram.py | the Campbell diagram: your tower's frequencies on its foundation and the soft-stiff window (O), your rotating blade's flap and edge lines, the whirl of the rotor on its mount (Coleman) and the crossings with 1P, 3P, 6P, 9P (P); inset view "Campbell" with a line at the current rotor speed | O (with M), P (with N) |
| 07b | 07b_turbine_vibrating.py | the turbine vibrating: the tower's fore-aft and side-side modes and each blade's flap mode in time (your newmark_modal), damping from your aero_damping and BEM, sliders for mass imbalance (ice/snow), pitch error on blade 1 and the load lost passing the tower; flexible vs rigid, your imbalance_response's predicted sway, your running DAF | Q (with M-P) |
| 08 | 08_active_tower_damping.py | active tower damping: your fore-aft (pitch) and side-side (generator torque) dampers and notch on the vibrating turbine, the rotor in the wind relative to the tower top, beside an undamped twin in gray; sliders for the two target added damping ratios, the notch and the pitch loop's w_n; opens on the ice imbalance at rated wind (off resonance: damping hardly helps); SCENE 'ice' (imbalance at rated speed, where damping hardly helps) 'waves' (IEA 15-MW, sea at 90 deg to the wind near the side-side period, where the side-side damper halves the sway), 'speed' (rated rotor speed raised so 1P meets the side-side frequency: the residual imbalance rings the twin, the damper cuts the sway 3x) or 'pitch' (a fast pitch loop, w_n 0.75 rad/s, rings the tower fore-aft: negative aerodynamic damping; the cure is the loop's w_n, a page slider, not the dampers) | R |
| 09 | 09_yaw_control.py | yaw control: the wind direction wanders (U's direction history, scaled with the IEC turbulence) and shifts; your industrial_step or pi_step (page selector, 0 manual) turns the nacelle; the rotor works in U cos^(p/3) e with p and q from your fit_cos_exponent, so the power falls as cos^p e below rated; your yaw_metrics scores the last 10 min (power ratio, yaw travel, starts, time yawing); opens at the rated-speed wind with a 20 deg shift at 30 s, at 20 x; BASE_LEVEL chooses the layers below (6: loads; 8: vibration and twin, slower) | U |
| 09b | 09b_individual_pitch.py | individual pitch control: shear, yaw error and turbulence gradients over the rotor, each blade's root moment from your BEM table and flap_moment, your coleman, ipc_gains and ipc_step pitching each blade, your load_1p on blade 1; the IPC inset: rotor map and blade 1 through one turn (opening: shear 0.3, 10 deg yaw error, IPC on at 60 s, real time) | S |
| 10 | 10_fatigue_life.py | the running fatigue life: your fatigue_del counts the cycles of the tower base and blade root (10-minute DELs), your lifetime_recheck turns them into the weld's damage rate against its design life, the design life used against the time run (and the undamped twin's), and a projected life from the wind bins visited (your rayleigh_bins at the site mean wind, a slider); opens above rated with ice and both dampers on | I, Q (with M-R) |
| 10b | 10b_cost_of_energy.py | the cost of energy: your turbine_cost, power_curve, aep, plant_lcoe and uncertainty price the turbine and its energy at a module-AA site (He Dreiht for the IEA 15-MW, Kelmarsh for the NREL 5-MW; SITE picks another); the energy made and its worth at your LCOE, the tower's fatigue cost per MWh (tower cost x design life used, level 10) against "as designed" and the undamped twin's; a "cost" inset with the turbine's cost by component, your LCOE at P50 and P90 and its tornado; opens as level 10 | AA (with I, Q, M-R for the fatigue cost) |
| 11 | 11_scada_day.py | a historical day of SCADA data at steady state: a real day at Penmanshiel (3 April 2019; Kelmarsh 27 January 2019 as the other choice), each 10-minute record's wind and direction read through your module-V functions (operating, relative_offsets, air_density, normalized_wind, free_stream, bin_curve), the farm's Senvion turbine (SCADA-calibrated blade) at your module-C operating point with its measured nacelle heading and your module-U yaw loss; your model's power beside the measured; a 'day' inset with the farm map, the day's power and the month's power curve; no dynamics (10-minute means) | V, C (U adds the yaw loss) |
| 12 | 12_farm_wakes.py | the farm's wakes on a historical day of SCADA data, on its own page: the hub-height wind field of your wake model (or the whole farm in 3D) on the left, a panel of every turbine (model and SCADA power, free or waked, yaw error) on the right, the day underneath (farm power, your model and the SCADA) with a cursor you drag; your farm_flow (Y) and jensen/gaussian (X) with the free wind and turbulence of the free-stream turbines | V, C, X, Y (U adds the yaw loss) |

Modular and crash-proof (windviz PLAN decision 9a): a capability appears only when the course
modules it needs pass on their visible cases; with no windpower folder, or a broken one, the view
falls back to a published turbine and says why; a module function that fails mid-run pauses the
run with its message instead of crashing.

Packages: windviz (from a clone, `pip install -e .` in the windviz folder; or `pip install windviz`).
