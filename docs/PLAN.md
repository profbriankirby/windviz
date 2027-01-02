# windviz -- plan

## Decisions

| # | Decision | Reason |
|---|----------|--------|
| 1 | Own sibling repository SCRIPTS/windviz, public on GitHub (profbriankirby/windviz); pip-installable | Students install it on their own computers (courseware decision 28) |
| 2 | Python only; numpy, scipy, matplotlib, imageio-ffmpeg; PyVista an optional extra later | Everything shared with students is Python; works on Windows and macOS without compilers (user, 2026-12-23) |
| 3 | First release: unlocking framework, command line, five views -- rotor (A, B), performance (T, C), controller dashboard (E-H), modes and Campbell (M-P), farm flow (X-Z) | User, 2026-12-23 |
| 4 | Unlocking runs the student's functions on the shipped visible cases of each module (gzipped copies of the practice pages' cases); a view unlocks when the modules it needs pass | User, 2026-12-23: the picture is only as right as the functions behind it |
| 5 | One copy: tdyn.viz and turbine_farm's flow maps become thin imports of windviz; their movies are rerun to show them unchanged | User, 2026-12-23 |
| 5a | Done (2026-12-23).  All of tdyn.viz's drawing is here, in windviz.structure: beam_movie, section_drawing, blade_movie, blade_shapes, tower_movie, turbine_movie.  The physics stays in turbine_dynamics and reaches windviz as plain dicts: the blade scene (tdyn.viz.blade_movie.blade_scene: planform, twist, mode shapes at the stations), the tower scene (tower_scene: calls the foundation springs, graded in module O), the turbine scene and motion (turbine_scene, turbine_motion: mode history, Coleman kinematics, tip ring).  tdyn.viz keeps the old entry points as thin wrappers, so its drivers and tests are unchanged; stills before and after the split were pixel-identical (MD5 of the rendered canvas), tdyn's 28 movie tests pass.  Only rotvec_matrix (the Rodrigues formula, pure geometry) exists in both repositories | Public repository: no homework answers; one copy of each drawing |
| 5b | Done (2026-12-23).  windviz.flow.flowmap draws flow maps from plain fields (plan view east/north with turbines colored by power and rotors turned by yaw; aligned view along the wind in rotor diameters).  windviz's farm view computes its fields from the student's functions and draws through it; turbine_farm computes its fields from the reference wake models (tfarm.farm.flow_field, tfarm.steering.flow_field) and draws through it in scripts/07_flow_maps.py | One copy of the drawing; the reference wake models stay in turbine_farm |
| 7 | --reference draws the expected outputs of the visible cases (public on the practice pages); no reference FUNCTIONS are shipped, so the dashboard and the farm's flow fields have no reference mode | Public repository: no homework answers |
| 8 | The student's module is compiled from its source on every load (not from a cached .pyc) | An edit within the same second and of the same size would otherwise be missed |
| 9 | Live view (windviz.live): a whole turbine to scale with its real blade, turning in real time in the browser, with signals chosen from a menu.  A local Python engine (standard-library web server on 127.0.0.1, Server-Sent Events for frames, POST for controls) runs the physics; the page draws with three.js (MIT, vendored in live/static).  Works offline and in Codespaces (port forwarding) | User, 2026-12-23: the fastest end result (native Python physics, graphics-card drawing); a matplotlib window is too slow for a 3-D turbine and has no window in a Codespace |
| 9a | Modular and crash-proof: each capability names the modules it needs (live/capabilities.py) and appears only when they pass; a missing or broken windpower folder falls back to the published turbines; a source that raises pauses the run with its message, a NaN signal is sent as null -- the view never stops for a half-finished function | User, 2026-12-23 |
| 9b | Build-up scripts live outside this repository in SCRIPTS/windviz_buildup (01_spinning_turbine.py, ...): each adds one layer and uses only the windviz API.  Level 01 (done 2026-12-23): published geometry exported from the windIO descriptions (tools/export_turbines.py -> data/turbines), constant-speed source, the page | User, 2026-12-23 |
| 9c | Page layout: the turbine top left (60 % x 60 % by default), time histories below it as wide strips on one shared time axis, a right column with controls, the signal table (grouped by family; check to plot), x-y operating charts with the current state as a moving dot and a fading trail, capabilities, notes; draggable dividers; F shows the turbine alone.  Compass: the scene is east-north-up with a compass rose; a source's yaw_deg is the NACELLE POSITION (compass direction the rotor faces, deg clockwise from north, SCADA convention), default 225 deg (wind from the southwest); camera views relative to the wind (3/4, upwind, side, hub, ground) turn with the nacelle, and N, E, S, W look from that compass point | User, 2026-12-23 |
| 9d | Level 02, the steady operating point: windviz.live.homework calls the student's family-C operating_points ONCE at start-up on wind speeds 0-30 m/s (0.2 m/s steps plus both sides of cut-in and cut-out; about 0.03 s per speed) and, when T passes too, performance_tables on lambda 1-24 x pitch -2..32 deg for C_T; sources.SteadyOperation interpolates while the view runs (no dynamics yet).  Both run on the published turbine's data in the student's own package and the public visible cases, so any passing C or T version serves either turbine and windviz holds no answers.  Capabilities: steady_point [C], rotor_thrust [C, T].  Your own rotor (B) keeps level 01's constant speed (no rated power or speed limits) | User, 2026-12-23 |
| 9e | Time in the live view: SPEED (1, 2, 5, 10, 30, 60, 300 or 3600 x; no slow motion) speeds up the simulation -- wind, direction, controller, everything slow -- but never the drawing: the page always turns the rotor at its real rate Omega (its own drawn azimuth, advanced by Omega x wall time; equal to the simulated azimuth at real time), and later levels sway the tower and blades at their real frequencies with the simulated amplitude.  The time charts (up to 8, in 4 rows x 2 columns, one shared time axis labeled on the bottom row) show (window at real time) x SPEED, so traces cross the screen at the same pace at any speed.  Each frame carries every signal's min and max since the previous frame, drawn as a band under the line, so fast cycles (1P, 3P) are not aliased at high speed.  A quasi-steady source may declare max_dt_s and take longer steps; a dynamic source that cannot keep up shows the speed it achieves (the movie mode is the answer for long replays) | User, 2026-12-23 |
| 9f | Level 03, the torque loop: sources.TorqueLoop is the course's plant (the rigid rotor that grades control H: J dOmega/dt = Q_aero + Q_gen, RK4 at 0.05 s, Q_aero from the package's C_Q table, Q_gen clipped to [-Q_max, 0], P = -Q_gen Omega eta) with the student's family-E torque_step called once per step on the turbine sheet's torque-law constants.  Wind: the mean plus rotor-averaged turbulence from the public visible H cases, normalized by the IEC class B sigma_1 and looped with a 10 s cross-fade (homework.turbulence_bank); a slider scales it.  Stand-ins until level 04 (F, G, H), labeled as such: pitch = the student's C schedule where it is in region 3 at the present wind, else fine pitch (the torque law reads pitch >= 1 deg as region 3, so C's low-wind pitch would stall the rotor), rate-limited; parked when C parks the turbine at the MEAN wind.  Unlocked by C and E (thrust by T).  About 33 us per step (pure-Python lookups), about 1500 x real time | User, 2026-12-23 |
| 9g | Level 04, the whole controller: sources.SupervisedTurbine runs the student's family-H controller_step (params from their controller_params on the package's sheet and table; their E, F, G inside) in the course plant step by step as courseware.plant does: exact measurements with the NACELLE wind, generator clip, brake ramped over brake_deploy_s as Coulomb friction that holds the rotor at rest, RK4 rotor with the ROTOR-AVERAGED wind, rate-limited pitch actuator.  Starts parked and feathered with the brake on.  The turbulence bank now carries both winds of each capstone case.  The mean wind follows its slider at most at 0.2 m/s per s (a change of the MEAN wind takes time; the gusts are the turbulence): at 1 m/s per s every rise of the mean tripped the IEA 15-MW on overspeed (1.36-1.63 x rated, trip 1.2, pitch rate 2 deg/s); at 0.2 no trips in 8 -> 14/20/4 m/s tests (peak 1.19 x).  The view opens parked and shows a real start (user, 2026-12-23: a start takes about as long as on a real turbine; the supervisor's start ramp, start_ramp_s 40 s NREL / 80 s IEA, ignores the wind, the generator connects after about 30 s / 90 s); a note in the page says so.  warm_up (START_RUNNING = True in the script) runs the start first, at full speed, for those who want to skip it.  The overspeed trip stays at 1.2 (user).  Unlocked by E, F, G, H (H's visible cases use the student's own E, F, G); C, T and E add chart curves and the thrust.  About 40-65 us per step | User, 2026-12-23 |
| 9h | The live page's charts and layout (user, 2026-12-23): FIXED y scales from design values (C_P 0-0.6 with a dotted Betz line; power 0-1.2 rated; rotor speed 0-1.3 rated, so the 1.2 trip is in view; tip speed 0-1.2 rated; lambda 0-1.5 lambda*; torques 0-1.2 the generator limit; thrust 0-1.2 its steady peak; pitch 0-90 deg; winds 0-slider top; angles 0-360), growing only if a signal exceeds them (sources.mark_design); discrete states (mode, regions, brake) on fixed levels, each labeled, drawn as steps; LINKED signals (source.groups: winds mean / rotor-averaged / nacelle; torques aerodynamic / generator / brake; pitch / demand) keep their own checkboxes under their modules but check, highlight and plot together on one chart with a legend; operating charts 2 x 2 with x ticks at round steps (every 5 m/s); signal list in two columns; turbine view 36 % x 51 % with the turbine framed at the same size on screen; every font 25 % larger.  Level 04 starts parked at the wind where the C schedule reaches rated rotor speed, turbulence 2 x IEC class B, 10 x real time; a note in the page says a start takes about as long as on a real turbine | User, 2026-12-23 |
| 9i | More in the view (user, 2026-12-23): (1) an energy-flow line as in the MATLAB views: dots from the generator down the tower axis and out along the cable (drawn on top, so visible from any view), each dot's size proportional to P / P_rated, moving along the path; every source with a power signal.  (2) A blade-section inset at 2/3 R seen from the tip: the airfoil at twist + pitch with the zero-pitch chord line and the rotor plane; the velocity triangle (Omega r (1 + a'), U (1 - a), U_rel), the flow behind the blade in the blade's frame (the same axial U (1 - a), azimuthal Omega r (1 + 2a'): the incoming relative velocity plus the wake swirl, drawn to the same scale; user, 2026-12-23), and Fn', Ft' -- every arrow to a fixed scale from the design point, so lengths show magnitudes.  The values come from the STUDENT'S OWN BEM when module T passes (user, 2026-12-23): homework.section_tables runs their bem_sections once at start-up on lambda 1-22 (step 1.5) x pitch -2..31 deg (step 3), 180 calls, about 10 s, keeps the section nearest 2/3 R, and the loop interpolates a, a', alpha and Fn'/U^2, Ft'/U^2 (Reynolds effects neglected).  Without T, a momentum estimate with the rotor's present C_T, labeled as such: a from C_T = 4a(1-a) (Glauert-Buhl above 0.96), a' = a(1-a)/lambda_r^2, Fn' = 4 pi rho U^2 a(1-a) r / B, Ft' = 4 pi rho U Omega a'(1-a) r^2 / B.  windviz itself holds no BEM (T's graded work).  The inset is turned a quarter turn: the wind blows left to right, the blade moves up; the relative velocity is labeled U_rel.  The zero-pitch line is drawn at the section's twist (IEA 15-MW 0.02 deg at 2/3 R, so it lies along the rotor plane; NREL 5-MW 3.85 deg).  Time charts carry 2-3 round y ticks.  The values are also signals in the table.  (3) Level 04 also shows the torque-law region (the student's E generator_torque at the present speed and pitch) on one chart with the supervisor mode: mode as a line, region as dots | User, 2026-12-23 |
| 9j | Chart and view details (user, 2026-12-24): design and rated values go in the chart title (tip-speed ratio, rotor speed, power, tip speed, generator limit) with a bare dotted line; the Betz limit is labeled just above its line (with headroom under the title); power ticks at a third or half of rated (15 MW: 5, 10, 15; 5 MW: 2.5, 5); 2-3 round y ticks elsewhere; linked charts are titled '<group>: <member>, <member>' with each member in its line color (no legend in the plot); one common title size for all charts, the largest that fits; 'collective blade pitch' (tilt and yaw components come with IPC, module S); the energy dots are drawn over the tower but under the rotor (render order), and depth-tested along the cable; the view's overlays (section inset, compass, readout) scale with the view height, so full screen enlarges them, text included; Fn', Ft' arrows: Fn' at the design point spans 60 % of the inset | User, 2026-12-24 |
| 9k | Level 05, blade loads (quasi-static), unlocked by T, I, J, N (and E-H for the turbine): sources.BladeLoads wraps the running source and every 0.25 s recomputes the loads from the student's functions -- Fn'(r) from their T bem_sections (every section, tabulated over lambda x pitch at start-up and scaled by U^2), M(r) from their J flap_moment, cap strain M h/(2 EI) against Xc/(gamma_m E), the deflection profile from their J tip_deflection on the blade cut at 8 stations (the deflection at a station depends only on the curvature inboard of it), the clearance from their J tip_clearance minus the tip deflection, a 10-min running DEL of the root moment from their I fatigue_del (m = 10, 1 Hz), and the blade's frequencies from their N blade_modes (narrative and notes).  The published blade's EI, cap depth, strengths and geometry come from the public visible cases of J and N.  The page bends the shared blade mesh flapwise.  No vibration: the dynamics (M-Q) come in a later level.  The original level 05 (the signal menu) was absorbed by decisions 9h-9j; the plan's later levels: 06 K, L, M (shaft, tower top, tower, quasi-static), 07 M-Q (dynamics), 08 R, 09 S, U, 10 Q, AA, V | User, 2026-12-24 |
| 9l | The inset gets a selector (level 05 on), under the lower-right inset: 'aerodynamics' (the section at 2/3 R, unchanged, the default) or 'bending', split so the turbine stays clear: at the LOWER LEFT blade 1 drawn pointing straight down, seen from the side, at true scale -- hub, cone + shaft tilt, prebend (only the tip value is published: drawn as prebend (s/L)^2, an assumed shape), undeflected (dashed) and bent (solid, the student's tip_deflection), the BEM's Fn' as arrows, the root shear force and moment, the tip-tower clearance (red below 30 % of the undeflected value, a display cue); at the LOWER RIGHT, on the same height map, the spar-cap stress of the downwind face only (user, 2026-12-24), -E M h/(2 EI) plus the axial stress of centrifugal force and gravity (N spread over the laminate area m/rho_lam, an estimate), against the allowable -Xc/gamma_m; and the shear force V(r) = integral of Fn' from r to R (not the web shear stress: the course data have no web thicknesses along the span).  Fixed scales: 1.6 x the design point's largest values.  Always blade 1; other blades get their own view when IPC and yaw make them differ | User, 2026-12-24 |
| 9m | Level 06, drivetrain and tower loads (quasi-static), unlocked by K, L, M (and E-H for the turbine): sources.SupportLoads wraps the running source (level 05's if its modules pass) and every 0.25 s passes the rotor's thrust T and aerodynamic torque Q down the load path -- the mean aerodynamic tilt and yaw moments are the published turbine's per-bin values from the K case (simulated in SHEARED wind; the live rotor-averaged wind has none), interpolated at U and scaled by T / T_bin; the student's K hub_moment (front-bearing moment), shaft_stresses (von Mises against S_y/gamma_m) and gear_stages (ratio G in n equal stages: stage k output torque Q/g^k, ideal); the student's L tower_top_moments (M_fa, M_ss), shell_buckling (chi, so sigma_Rd = chi f_y/gamma_M1) and tower_frequency (Rayleigh f1, window); the student's M eb_element + assemble (the clamped tower's static influence shapes for a top force and moment) and tower_modes (f1, f2).  Statics in windviz: M(z) = M_fa + T (z_top - z), N(z) = g (m_RNA + tower mass above), sigma = N/(pi D t) + |M|/(pi D^2 t/4), utilization sigma/sigma_Rd.  Tower drag left out (user).  The inset gets a third view, 'tower': the tower and nacelle from the side with the deflection drawn x20 (user: exaggerated), beside M(z) and the utilization on the same height map.  Gearbox stage torques are signals (user); the IEA 15-MW's K design has a gearbox although the published turbine is direct drive | User, 2026-12-24 |
| 9n | Level 07, the Campbell diagram, unlocked by O (with M: tower lines) and P (with N: blade lines), each part shown when its module passes (capabilities campbell_tower and campbell_blades); level 07 is split (user, 2026-12-24): 07 shows where the resonances are, 07b (needs Q) makes the turbine vibrate.  homework.campbell runs once at start-up on the public visible cases: your support_modes on the tower WITH its foundation (fore-aft and side-side lines), soft_stiff_window with f1 = your fore-aft frequency (regime, clearance against the margin), blade_campbell over 0.02-1.15 n_max (47 speeds; 1st and 2nd flap, 1st edge), coleman at each speed with k_q(n) = k_q,case (f1(n)/f1(n_case))^2 (equals the visible case at its speed; whirl seen from the nacelle, drawn as dots), nP_crossings of all lines with 1P, 3P, 6P, 9P in the operating range.  No new source: the page's fourth inset view 'Campbell' draws the fixed diagram (operating range shaded, crossings circled) with a line at the current rotor speed; the left canvas lists each frequency at that speed and its distance to the nearest rotor order, the window verdict and the crossings.  Results: NREL 5-MW tower 0.317/0.315 Hz on its footing, soft-stiff with 8 % clearance (10 % required: not met), flap 0.905-0.942 Hz, edge 1.10 Hz (the course's N values; published 0.870/1.06 Hz), crossings edge x 9P 7.3 rpm, flap x 6P 9.3 rpm, edge x 6P 11.0 rpm; IEA 15-MW tower 0.177/0.175 Hz on its monopile, 29 % clearance, flap 0.531-0.555, edge 0.705-0.711 Hz, crossings flap x 6P 5.4 rpm, edge x 6P 7.1 rpm.  Level 07b (planned, as agreed): tower fore-aft and side-side and blade-1 flap modes integrated by your newmark_modal in 0.25 s chunks (x0, v0 carried), fore-aft damping from your aero_damping, blade flap damping from the slope dFn'/dU of your T tables; sliders, all off by default: mass imbalance (ice/snow; % of the first mass moment, IEC ice preset; your imbalance_response), pitch error on one blade (your pitch_imbalance), rotational load variation (% of each blade's mean Fn', once per turn: 1P on the blade, 3P and 6P on the tower; a stand-in for shear and tower shadow, replaced by shear in level 09); charts of tower-top acceleration, dynamic vs quasi-static displacement and base moment, tip deflection, running DAF (your dynamic_amplification); the tower and blade 1 drawn moving.  lifetime_recheck goes to level 10. |
| 9o | Level 07b, the turbine vibrating (capability dynamics, modules M-Q, built 2026-12-24; build-up level=7.5), module windviz.live.dynamics (TurbineDynamics wraps the level-06 source).  Five one-degree-of-freedom modes: tower fore-aft and side-side (top deflection; modal masses from Q's visible aero_damping and imbalance_response cases, frequencies from your O on the foundation) and one flap mode per blade (tip deflection; m_q from P's coleman case, frequency from your blade_campbell against speed).  Your newmark_modal is called once per plant step with two times and the state; Newmark restarts from the equilibrium acceleration, so the calls equal one long run; v from the average-acceleration rule.  Damping: tower 1 % structural (Q's cases) + your aero_damping fore-aft (the C_T row at the present pitch), side-side structural only; flap 0.5 % + c_aero = int dFn'/dU phi^2 dr from your BEM tables (T), phi the static shape of your J at the design point.  Forces: thrust, torque (3 Q/(2H) side-side), imbalance dS Omega^2 sin theta_1 at blade 1 (slider % of the blade's first mass moment; GL 2010 ice preset quoted: 5-MW 21 %), pitch error on blade 1 through your pitch_imbalance (1P tilt -> fore-aft via 3 M/(2H), and blade 1's flap), a Gaussian dip (15 deg) in each blade's thrust passing the tower (1P on blades, 3P/6P on the tower; stand-in for shadow and shear until level 09).  Outputs: flexible vs rigid top deflection and base moment (M_dyn = M_qs + H (k x - F)), top accelerations, blade-1 tip and root moment, your imbalance_response's predicted 1P top, your dynamic_amplification every 10 s over 10 min, damping ratios; each blade drawn with its own deflection (one geometry per blade), blade 1 with its pitch error, the tower inset swaying.  Results (through-Q package, rated wind): 5-MW fore-aft zeta 5.7-5.9 %, flap 55 %; turbulence 1: base-moment std 6.78 flexible vs 6.52 rigid MN m, running DAF 1.16; imbalance 5 %: side-side 26.5 mm simulated vs 24.7 mm predicted; passing load 15 %: base std 0.19 flexible vs 0.48 rigid (3P above f_fa: mass-controlled).  15-MW fore-aft zeta 10 %, flap 114-118 % (overdamped in this quasi-steady estimate; to review), DAF 1.05, imbalance 5 %: 105 mm vs 89 mm.  1.3-1.5 s of computing per 120 s simulated.  Unit test with a toy quasi-static Q (wiring only, no course method). Flap modal mass checked 2026-12-24: P's named cases (973 kg NREL 5-MW, 2,018 kg IEA 15-MW at rated) equal int m phi^2 dr of each blade's rotating first flap shape; the 15-MW's is 3.0 % of its blade mass because only 6.2 % of that mass lies in the outer third (12 % for the 5-MW), so its quasi-steady flap damping of about 115 % follows from the model, not a normalization error; left uncapped. |
| 9p | Level 08, active tower damping (capability tower_damping, module R, built 2026-12-25; build-up level=8), module windviz.live.damping (TowerDamping wraps the level-07b source).  The student's R functions do the physics: thrust_slope once (visible case's rated line, the package table), damper_gains (rerun when a target slider moves), tower_rhs (the tower-top accelerations from the 07b modal state, forces passed as F_fa/phi_hub and -F_ss/phi_roll with the block's own lever arms), notch_step on the speed the H controller sees, fa_damper_step and ss_damper_step every plant step; increments act on the next step through a hook in sources.SupervisedTurbine (dbeta added to the pitch demand, dQ to the torque, clipped to [-Q_max, 0]).  Settings (on-pitch, corners, torque limit, notch frequency, tower block) from R's visible cases.  User decisions 2026-12-24: an undamped twin (a full second chain rebuilt from each layer's _ctor by damping.twin_of, same wind and sliders, drawn gray via a group's 'gray' members) and R's lever arms in 07b too (F_fa = phi_hub T, F_ss = phi_roll (-Q_gen) from the generator's reaction torque; fallback 1 and -1.5/H); opening scene: ice at rated wind.  Found while building: (1) level 07b's rotor did not see the tower move, so the notch could only add lag; level 08 couples both rotors to their tower top (U_r = U - phi_hub v_fa, module R's plant) and drops the zeta term from aero_damping (kept as the expected value); (2) level 06 refreshes its statics every 0.25 s, which leaked the damper's thrust swing into the displayed fore-aft deflection; 07b now carries level 06's top deflection and base moment to the present thrust with their slopes per unit thrust and shows the modal motion on the FE scale (FE/modal compliance 1.05 NREL 5-MW, 0.70 IEA 15-MW); (3) the student's dynamic_amplification divides by zero in a steady wind: both callers keep the last ratio.  Checks (NREL 5-MW, 16 m/s, free decay from the modal velocities): twin 6.6 %, notch only 5.2 %, fore-aft damper + notch 9.5 %, without the notch 12.9 % (step 10h: 7.2, 5.4, 9.6 %); side-side 1.0 % -> 4.4-4.9 % (target +5 %, torque limit reached at large swings); below rated the fore-aft damper stays off.  In turbulence the dampers buy little, as in step 10h: fore-aft DEL ratio 1.15 with the notch, 0.99 without (10h: notch +11 %); the ice 1P sway is far below the side-side frequency, so damping leaves it (10h: x_ss std 8.29 -> 8.41 cm), and power std rises.  Speed: two turbines, about 8 x real time (120 s in 15.6 s).  Tests: toy R wiring, twin_of. |
| 9q | Level 08's wave preset (2026-12-25, user request): offshore turbines get a sea at 90 deg to the wind, module windviz.live.waves (JONSWAP spectrum DNV-RP-C205, Airy kinematics with the finite-depth dispersion relation, Morison inertia force Cm = 2 on the pile; drag left out, KC ~ 1), weighted by the side-side shape into one generalized force added to level 07b's F_ss; the same model as turbine_dynamics step 10h (tdyn.control.tower_damping.wave_force_ss).  The shape comes from the STUDENT's family-M eb_element and assemble on module O's public monopile case (mudline -30 m, foundation springs), as the unit-top-force deflection scaled to 1 at the top (homework.wave_shape); it matches tdyn's mode shape within 3 % at the waterline (0.0282 vs 0.0289) and the force std 16.0 vs 16.4 kN (Hs 2.5 m, Tp 7 s).  No course module grades wave loads, so the model may live in public windviz.  One WaveForcing object is shared by the damped turbine and its twin (same sea).  Sliders Hs (0-5 m) and Tp (4-14 s) only offshore; channels eta (+/-3 m) and F_wave (symmetric fixed scale); the page opens on eta, x_ss, F_wave, dQ, x_fa and DEL_ss when a sea is set.  live.js: a channel's 'min' now fixes the lower limit.  Build-up 08: SCENE = 'waves' (IEA 15-MW, 14 m/s, Hs 2.5 m, Tp 7 s; switches from an onshore turbine with a note).  Result (2 min): side-side sway std 0.039 vs 0.087 m twin, side-side DEL ratio 0.52 (step 10h: 58 -> 26 MN m, 0.45); fore-aft DEL ratio 1.18 (notch); power std 0.37 vs 0.08 MW (the torque damper's cost).  Side-side period 5.73 s, sea peak 7 s: near resonance, where damping pays. |
| 9r | Level 08 resonance scenes (user, 2026-12-25: resonance from the pitch loop or the rotor speed). `homework.turbine_sheet(pkg, turbine, changes)` replaces GIVEN sheet values ({'section.key': value}, KeyError on a typo) before the student's functions read them; `make_source(..., sheet_changes=)` passes them to levels 03-08; the student's code is untouched. SPEED: rotor_speed_ref = 2 pi f_ss (sheet tower block) x RATIO_1P, torque-law Omega_rated in the same ratio, k = P_mech / Omega_rated^3 (region 2 still ends at rated power; it runs above lambda*), residual imbalance 0.5 %: IEA 15-MW 7.56 -> 10.44 rpm (tip 96 -> 132 m/s), 1P 0.1744 Hz on f_ss 0.1746 Hz; 14 m/s: side-side std 0.160 m twin vs 0.048 m damped, DEL ratio 0.29, power std 0.65 MW. PITCH: a live slider w_n (0.05-1.5 rad/s) reruns the student's controller_params on the changed sheet (`remake_controller`) and gives the same (step, params) to both turbines, each keeping its own state. 16 m/s, dampers off: fore-aft std 0.068 m at w_n 0.2, 0.15-0.26 m at 0.75, pitch-rate-limited collapse (power std 6-7 MW) at 0.8-1.1 rad/s (fore-aft mode 1.11 rad/s): negative aerodynamic damping from a loop that holds the torque against the tower's motion (Jonkman 2007; ROSCO keeps w_n below the tower mode). With a fast loop the student's notch (phase lag) and fore-aft damper make it worse (the damped turbine trips or reaches 0.41 m at w_n 0.75), so the scene opens with them off; module Q's expected aero damping (fixed pitch) cannot see the loop. Rated speed is a script parameter, not a slider (chart scales follow the sheet at build). |
| 6 | Cases with a whole-turbine simulation (module H's closed loop) are run through the course's simulation module, vendored from the courseware (tools/vendor_course.py -> windviz.course); a module passes when every closed-loop case earns full marks | The dashboard needs the student's controller in the loop |
| 9s | The levels move into windviz as `levels/` (user, 2026-12-25: "put steps in windviz, one windviz"); one windviz, no per-step releases; the course block diagram highlights what each level adds and links to it. Plan: section 'Steps in windviz and the course map' below | A step script and the windviz it drives change together, so one repository keeps them matched; one clone, one README, one set of links for students |
| 9t | Demonstration movies are Python (user, 2026-12-25): stylized, preset cases recorded as MP4 are made by `windviz.demo` in matplotlib, not by screen-capturing the live page.  The physics is shared (the same windviz.live sources, stepped without a browser); only the drawing is Python, and most of it exists (windviz.structure.turbine_movie, windviz.movie).  The live page stays the interactive explorer; a real-time browser recorder is optional and later.  Plan: section 'Demonstration movies (windviz.demo)' | Python gives a scripted timeline, side-by-side cases, whole-run knowledge (fixed axes, annotations ahead of events, slow motion), the course's axis-label typesetting, and scripts the user can edit; capturing the page would save only the turbine and inset drawings and still need a layout, presets and a timeline built into the page |
| 9u | Level 09 is split (user, 2026-12-25): 09 YAW CONTROL (module U, capability yaw) and 09b INDIVIDUAL PITCH CONTROL (module S, capability ipc), as 07 / 07b.  Plan: section 'Levels 09 and 09b' | Yaw plays out over minutes (watch at 30-60 x), individual pitch once per revolution (watch at 1 x); each module unlocks its own layer |
| 9v | Level 10 is split (user, 2026-12-30): 10 FATIGUE LIFE (modules I and Q, capability fatigue_life, module windviz.live.fatigue) and 10b COST OF ENERGY (module AA, capability cost, built 2027-01-01).  Parts given a life: the welded tower base (EN 1993-1-9 detail, m = 3) and the blade root (m = 10).  The 10-minute DEL pace is accepted (a window takes a few minutes on the clock).  Plan: section 'Levels 10 and 10b' | A DEL needs 10 minutes of history (IEC convention); fatigue counts cycles while cost needs a site and a price, so each module unlocks its own layer |
| 9w | One font on every page and canvas (user, 2027-01-02): Fira Sans, shipped with windviz in static/fonts (SIL OFL 1.1; regular, italic, bold; WOFF, about 40 kB each) and packed by tools/make_fonts.py with its tabular digits as the default digits (the canvas API cannot ask for OpenType features).  Replaces Georgia.  The canvases wait for the font before their first draw; fallback system-ui.  Matplotlib figures are not changed (to be discussed) | A serif reads poorly in small labels and changing numbers; a bundled font looks and measures the same on Windows and macOS, matches the Fira Math of the course captions, and equal-width digits keep read-outs from jiggling |

## Layout

    src/windviz/
      cli.py            command line: windviz status | list | <view> [options]
      student.py        finds the student's windpower package and loads a module from it
      cases.py          the shipped visible cases (data/cases/<version>.json.gz) and the module table
      grading.py        runs a function on its cases and compares (vendored from courseware)
      unlock.py         which modules pass, which views are unlocked, what unlocks next
      registry.py       the views and what each needs
      movie.py          writing movies (imageio-ffmpeg) and stills
      views/            one module per view
      structure/        drawings and movies moved from tdyn.viz: beam, blade (and its mode shapes),
                        tower, whole turbine; they draw plain scene / motion dicts
      flow/             flow maps of farms drawn from plain fields (shared with turbine_farm)
      course/           the course's plant and closed-loop simulation (vendored, for module H)
      live/             the live view: turbine geometry, meshes, sources, engine, capabilities,
                        local server, and the page (static/: html, js, three.js)
      data/             families.json, cases/, turbines/
    tools/freeze_cases.py   copies the courseware's visible cases into data/cases (instructor)
    tools/export_turbines.py  published turbine geometry (windIO) into data/turbines (instructor)

## Steps in windviz and the course map (plan, 2026-12-25; parts 1-5 built 2026-12-25)

Goal: the build-up scripts (01-08 now, 09-11 later) live in the public windviz repository as
`levels/`, and the course block diagram (courseware `1_edit/00_course_map.yaml`, drawn by
`3_support/scripts/build_course_map.py`) shows, for each level, which blocks and signals are its
focus, with links from the diagram to the step and back.

1. Move the scripts (windviz)
   - Copy windviz_buildup's committed scripts and README into `windviz/levels/` (01_spinning_turbine.py
     ... 08_active_tower_damping.py, README.md).  windviz_buildup is then frozen: its history stays
     in the local repository, its README points to windviz/levels.  (A history-preserving merge is
     possible but not planned.)
   - Instructor package folders leave the scripts entirely: with `PACKAGE = None` a step looks for
     its package in (a) the environment variable WINDPOWER_PACKAGE, (b) a gitignored
     `levels/local_packages.json` ({"05": "C:/.../through_N", ...}), (c) the current folder, as
     `student.find` does.  This replaces the uncommitted PACKAGE lines and the hash-object commits
     (memory buildup-package-path to be updated).
   - Each script gets a small STEP block at the top: number, title, the modules that unlock it
     (read from windviz's family table, not repeated by hand), one line on what to watch for.
   - DONE 2026-12-25 (simpler than the STEP block): the step number is the file name's prefix;
     `windviz.live.levels.LEVELS` gives each level's title and the capability keys it adds, and the
     modules come from those capabilities (one source).  `levels.package_for(__file__, PACKAGE)`
     returns (folder, where): PACKAGE, WINDPOWER_PATH, levels/local_packages.json (gitignored), else
     none -- with none the step runs and shows what needs no homework (decision 9a), rather than
     failing.  tests/unit/test_levels.py parses every script (PACKAGE = None, the lookup call, known
     step and capabilities, no instructor-only words) and checks the lookup order.  Level 05 ran
     from windviz/levels on the package found through local_packages.json.

2. Public-repository checks before the first push of levels/
   - No graded homework physics.  Scanned 2026-12-25 with grep: the only computed physics is level 08's
     speed scene, k = P_mech / Omega_rated^3.  Module E takes k as a given input (its graded
     functions are generator_torque, torque_step, torque_controller), so this is a scene choice, not
     an answer; it stays, commented as such.  Recheck every new step the same way.
   - No instructor-only material: no names of make_student_package or its folders, no courseware
     internal paths, no solution or hostile-sample names.  windviz_buildup's history was checked
     2026-12-25: no committed PACKAGE path.
   - pyflakes clean; a unit test imports each level script with PACKAGE = None and checks that its
     STEP block names known families and that it fails with a clear message when no package is found
     (no server, no browser in tests).

3. The mapping as data (courseware, course_map.yaml)
   - A new top-level section `windviz_steps:` with one entry per step:
     `"05": {title, script: levels/05_blade_loads.py, blocks: [...], signals: [...]}`.
   - blocks default to every block whose families intersect the step's families (level 05: T, I, J, N
     -> aero, lwind, dload, bstr, vib); `blocks:` and `signals:` in the entry add or remove
     (`-id`) where the default is wrong.  A signal is highlighted when both its ends are.
   - The step's modules come from windviz's family table (one source); build_course_map.py reads
     it from the installed windviz, or from a frozen copy if windviz is not installed.

4. The highlighted diagrams (courseware, build_course_map.py)
   - `--step NN` draws the same diagram with this level's blocks and signals in color, the blocks of
     earlier levels in a light tint, the rest gray; without --step, today's diagram plus a small
     "viz NN" badge on each block that a step uses (the badge links to the step's page).
   - Outputs: site/course_map/step_NN.svg and dist/course_map/step_NN.svg; ASCII labels as now.

5. The step pages (courseware practice site)
   - site/windviz/step_NN/index.html: the highlighted diagram, what the step adds (physics in
     two or three sentences), the modules that unlock it with links to their practice pages, the
     run command (`python levels/05_blade_loads.py` with your package), a link to the script on
     GitHub, and a screenshot.  An index page lists the steps in order.
   - Screenshots: open question (below).
   - windviz README: a steps table (number, title, families, link to the step page).

6. Order of work
   1 move + package lookup + STEP blocks + test (windviz, local commit); 2 checks, then push;
   3-4 YAML section and --step drawing; 5 step pages, publish the site; then each new step (09 IPC
   and yaw, 10 fatigue and cost, 11 a day hour by hour) is written directly in windviz/levels with
   its YAML entry.

BUILT 2026-12-25 (parts 3-5), with these changes from the text above:
   - The mapping is its own file, courseware 1_edit/00_course_map_windviz.yaml (github base URL; per
     step: script, adds, watch, add/drop), so 00_course_map.yaml is untouched.  Default blocks as
     planned; levels 05 and 06 drop "cost" (the live view has no cost yet), 06 drops "yact".
   - build_course_map.py writes dist/course_map/step_NN.svg (orange: this level; blue: earlier levels;
     faded: not yet), "viz NN" badges on the main map (first step per block), and the site pages
     site/windviz/index.html and site/windviz/step_NN/index.html; the course map page links them.
   - Screenshots: none (user, 2026-12-25: "show unlocked layers only, no data").  Each step page
     lists the live view's layers up to that step by name, the new ones marked, with their modules.

Open questions for the user (answered 2026-12-25: no screenshots; windviz_buildup frozen locally)
   - Screenshots on the public step pages show plots made with the course's reference functions
     (power curve, loads, Campbell diagram).  Use them, use them only for views whose numbers are
     not graded answers, or show the page with the unlocked layers only (no data) instead?
   - windviz_buildup after the move: keep it frozen locally (recommended), or delete it?

## Levels 09 and 09b: yaw control and individual pitch control (plan, 2026-12-25; 09 and 09b built 2026-12-25)

Before level 09 the wind always blows straight into the rotor (the compass's wind arrow follows the
nacelle), uniform over the rotor, and the three blades share one collective pitch.

Level 09 -- yaw control (module U; capability `yaw`; module windviz.live.yaw, class YawControl)
- Base: the level-04 turbine (your whole controller, module H), with the quasi-static loads of
  levels 05-06 when they pass.  The vibrating turbine and the dampers' twin (07b, 08) are left out by
  default (BASE_LEVEL = 6 in the script): measured 2026-12-25 on the IEA 15-MW, the model alone runs at
  about 460 x with BASE_LEVEL 4, 80 x with 6 and 20 x with 8 (two turbines with Newmark), and the page
  achieved 23 x with 6, so the step opens at 20 x.  BASE_LEVEL = 8 keeps the vibration and the twin (the
  twin then follows the same wind direction and heading).
- Wind direction (from), theta(t) = theta_mean + turb x sigma_theta(U) x f(t):
  f(t)       the nacelle wind-direction history of module U's public visible case (20 min at 0.5 s,
             8 m/s, made by the course's synthetic direction model: IEC lateral turbulence with
             sigma_v = 0.8 sigma_u and Kaimal spectrum, plus slow drifts), normalized to zero mean
             and unit standard deviation, looped with a 10 s cross-fade
  sigma_theta(U) = atan(0.8 sigma_1(U) / U)  (IEC 61400-1 normal turbulence, class B, as the
             speed turbulence of levels 03-08)
  theta_mean the slider 'wind direction (from)'; a change glides at 0.5 deg/s (a frontal shift of
             20 deg takes 40 s).  Scheduled changes (time, input, value) in the script for the
             opening scene.
- Yaw error e = wrap(theta - phi_nac) in (-180, 180] deg.
- Effect on the rotor (module U's cos^p model with YOUR fit_cos_exponent on the visible yawed-BEM
  tables): the rotor works in the wind U_eff = U cos^(p/3)(e), so below rated the power falls as
  cos^p(e) (P ~ U^3 at the optimal tip-speed ratio) and above rated your pitch loop makes it up;
  the thrust is the table thrust at U_eff times cos^(q - 2p/3)(e), so it falls as cos^q(e).  The
  loads of levels 05-06 use U_eff and that thrust.  (Simplification, stated on the page: the
  per-blade, azimuth-dependent loads of yaw and shear come in level 09b.)
- Yaw controller: YOUR industrial_step or pi_step (selector: 0 manual = the nacelle slider,
  1 industrial, 2 PI), sampled every 0.5 s on the measured (nacelle) direction, with the settings
  of module U's visible cases; the nacelle turns at the commanded rate:
  phi_nac' = rate (deg/s), held between samples.
- Running score: YOUR yaw_metrics every 10 s on the last 10 min: mean power ratio cos^p(e), yaw
  travel, drive starts, time yawing, rms error.
- New signals: wind direction and nacelle position (one chart, unwrapped, fixed span), yaw error
  and your filtered error, yaw rate, cos^p(e) and its 10-min mean, yaw travel, starts, time
  yawing; the rotor wind U_eff in the wind group.  The compass shows the wind (blue) apart from
  the nacelle.
- Opening scene: the wind where your schedule reaches rated speed (region 2, where yaw error
  costs most), the industrial controller, a 20 deg wind shift at 30 s, viewed at 20 x.  BUILT 2026-12-25 (levels/09_yaw_control.py).

Level 09b -- individual pitch control (module S; capability `ipc`; module windviz.live.ipc, class
IndividualPitch; BUILT 2026-12-25, levels/09b_individual_pitch.py)
- Checked first: module S's plant is student material (its problem text states it: each blade's
  aerodynamic flap moment in a sheared turbulent wind plus (dM/dbeta) dbeta_i, no structure), so
  windviz builds the same plant from the student's own functions; the moment history itself is not
  copied (it came from turbine_dynamics).
- Base: levels 04-06 (BASE_LEVEL = 6) and level 09's yaw when module U passes; needs the level-05 blade
  loads (YOUR BEM table, module T, and flap_moment, module J).
- Wind at section r of the blade at azimuth psi (z = r cos psi up, y = -r sin psi across):
    U_n = U_eff (1 + z/z_hub)^alpha / k_alpha + g_v z/R + g_h y/R
          alpha the shear slider (power law), k_alpha its disk mean (keeps the rotor average);
          g_v, g_h the turbulence's gradients at the tip: module H's hub-point turbulence record read
          one and two thirds of the record later, scaled to s sigma_1 c_g, c_g = sqrt((1 - rho(2R))/2),
          rho from the IEC Kaimal spectrum and exponential coherence (an estimate: coherence used as
          correlation; 0.61 on the 5-MW, 0.66 on the 15-MW at 14 m/s)
    V_t = Omega r - U sin(e) cos psi   (yaw error e: advancing and retreating blade; skewed wake left out)
  Section load Fn' = fn(lambda_local, beta + dbeta_k) U_n^2 from YOUR BEM table, lambda_local =
  V_t R / (r U_n) (each section in equilibrium with its own wind, quasi-steady); root moment from
  YOUR flap_moment, each blade (with the pitch offsets when IPC is on).
- Azimuth: blade 1 at psi_1 = 90 deg - the page's azimuth (psi = 0 up, increasing as the rotor turns,
  clockwise from upwind); the page's blades 0, 1, 2 are at psi_1 - 2 pi k/3, so your blades
  i = 0, 1, 2 (at psi_1 + 2 pi i/3) are the page's 0, 2, 1 (tested).
- YOUR coleman (tilt, yaw), flap_sensitivity (dFn/dbeta from the table, central difference) and
  ipc_gains every 5 s at the operating point, ipc_step every 0.1 s; the offsets are added to the
  collective pitch and each blade is drawn at its own pitch at 1 x (faster, the drawn azimuth is not
  the simulated one, so the page draws the collective pitch).  YOUR load_1p every 5 s on the last
  120 s of blade 1, fitted against the 'azimuth time' psi_1/Omega (the speed
  wanders in turbulence; a fixed-Omega fit smeared the phase: 3.6 instead of about 9 MN m), DEL with
  S's count (5 cycles per second of history), one sample per controller interval (the given
  rainflow misses turning points on held values).
- Signals: the three root moments; tilt and yaw moments; the three offsets; blade 1's 1P amplitude
  and DEL; K_i.  Sliders: shear exponent, IPC on/off.  (User, 2026-12-26: the 'without IPC in the
  same wind' comparison curves were dropped as confusing beside the IPC switch; compare by switching
  IPC off and on.  The script's check makes two runs in the same wind, IPC off then on: 15-MW,
  opening conditions, 180 s: 1P 15.9 -> 0.26 MN m, DEL 29.4 -> 17.7 MN m, -40 %.)
- Check against module S (14 m/s, shear 0.2, no yaw error, 240 s, the solution package through U):
    dM/dbeta  15-MW -381 MN m/rad (S -380.6); 5-MW -54 (S -66.5: a different BEM section set)
    mean tilt 15-MW 8.9 MN m (S 8.66); 5-MW 1.56 (S 1.42)
    1P amp    15-MW 9.09 -> 0.29 MN m (S 8.73 -> 0.24); 5-MW 1.52 -> 0.05 (S 1.45 -> 0.04)
    DEL       15-MW 25.7 -> 22.1 MN m, -14 % (S -28 %, full turbine -23 %); 5-MW 5.43 -> 4.26, -21 %
              (S -28 %): the turbulence gradients here are an estimate (Kaimal shape at all
              frequencies), so less of the load lies in what IPC can follow (0.2 x 1P bandwidth).
- Opening scene: 14 m/s, shear 0.3, the nacelle 10 deg off the wind (manual yaw), IPC on at 60 s,
  real time.  Check printed at start-up (15-MW, 180 s): 1P 11.9 -> 0.5 MN m, DEL -51 %, tilt
  14.8 -> -0.4 MN m, offsets reach the 4 deg limit.
- Simplifications (on the page): the offsets do not change the rotor's torque and thrust; the
  moments are quasi-static (no blade dynamics in this layer); no tower shadow or skewed wake.

Level 09b's IPC inset and the blade-1 aerodynamic inset (user, 2026-12-26; built 2026-12-26).
Goal: the student sees WHY IPC works -- around the turn the inflow angle phi swings (shear, yaw
error, gusts), IPC turns the blade with it, so the angle of attack alpha = phi - (theta + beta)
(theta the twist) and with it the lift and the root moment stop swinging.
- Data (ipc.IndividualPitch, every controller interval, 0.1 s): from the same calculation as the
  moments, each blade's local wind U_n, inflow angle phi, angle of attack alpha, Fn' and blade angle
  theta + beta + dbeta_k along the span, resampled to 16 radial stations (r/R 0.20-0.98), plus
  blade 1's azimuth (module S's convention) and the three moments, sent as state["ipc"]; static
  data (stations, R, offset limit, moment scale) as setup["ipc"].  phi and alpha come from YOUR
  BEM's table (module T bem_sections) at each section's own lambda and pitch: section_tables now
  keeps a, a', phi, alpha and Ft' of every section beside Fn' (the same 180 runs, kept instead of
  dropped); the twist is theta = phi - alpha - beta from that table.
- Aerodynamic inset fixed: with the IPC layer present it shows BLADE 1 at 2/3 R in its OWN wind
  (shear, the yaw error's crossflow, the gradients) at its own pitch: U_n(1 - a), V_t(1 + a'),
  U_rel, phi, alpha, Fn', Ft' all from the same table, so the velocity triangle breathes once per
  turn and, with IPC on, alpha holds still while phi and beta move.  Without IPC (levels 02-09) it is
  unchanged (rotor-averaged wind, collective pitch).
- IPC inset (a fourth choice in the inset selector, offered when setup["ipc"] exists):
  * LEFT, the rotor seen from upwind (blade 1 marked): a disk colored by a chosen quantity -- local
    wind U_n, angle of attack alpha, load Fn' (each as its departure from the mean around that
    ring: %, deg, %), or the pitch offset dbeta (deg) -- on a diverging blue-gray-red scale with a
    labeled color bar; each blade paints its sector as it passes (the map refreshes every third of
    a turn).  At the hub an arrow points to where the 1P load is centered, psi = atan2(M_yaw,
    M_tilt) (YOUR coleman), its length |(M_tilt, M_yaw)|: long and pointing up in shear without
    IPC, shrinking toward zero with IPC.  Four buttons choose the quantity.
  * RIGHT, blade 1 through one turn at a radius set by a slider (r/R 0.2-0.98, default 0.67):
    against blade 1's azimuth (0 = up, 90 = right seen from upwind) the inflow angle phi, the blade
    angle theta + beta and their difference alpha on one angle axis; below it the root moment M_1
    from zero.  The present turn bold, the two before it faded; a dot at blade 1's present azimuth.
    IPC off: phi swings, theta + beta flat, alpha and M_1 swing.  IPC on: theta + beta follows phi;
    alpha and M_1 flatten.  The history keeps all 16 stations, so the slider redraws at once.
- Best at real time (about 80 samples per turn on the 15-MW); faster, the samples thin out but the
  curves still form.  The page keeps its own history (restarted when the simulation is reset).

## Levels 10 and 10b: fatigue life and cost of energy (plan, 2026-12-30; 10 built 2026-12-30, 10b built 2027-01-01)

Level 10 -- the running fatigue life (modules I and Q; capability `fatigue_life`; windviz.live.fatigue,
class FatigueLife)
- Base: the vibrating turbine (level 07b) with, by default, the dampers and the undamped twin (level 08;
  BASE_LEVEL = 8).  Yaw (09) and IPC (09b) are stacked under level 10 only when BASE_LEVEL reaches them.
- Sampled every 0.2 s: the fore-aft tower-base moment (the flexible tower's, level 07b), the side-side
  moment k_ss x_ss H, and blade 1's root moment; the twin's two tower moments beside them.
- Every 30 s of simulated time, from the last 10 minutes (or less, at the start; at least 60 s):
    DEL          your fatigue_del (module I), n_eq = n_eq_10min x T / 600
    damage rate  your lifetime_recheck (module Q) with probs = [1]: the design-life damage if this DEL
                 held for the whole life, so D = 1 uses the 20- (5-MW) or 25-year (15-MW) life exactly
                 as designed.  Weld: section modulus W (0.743 m^3 5-MW, 3.431 m^3 15-MW), dsigma_C 71 MPa,
                 m = 3, gamma_F 1, gamma_M 1.35, 600 cycles per 10 min (module Q's visible case)
    life used    sum of max(D_fa, D_ss) dt, shown beside the time run (h)
    blade root   DEL with m = 10 (module I's blade slope), shown as a load; no detail category is given,
                 so no damage
- Wind bins: each closed 10-minute window is filed by its mean wind into module I's 2-m/s bins (3-25 m/s);
  a bin's DEL is the Miner mean (mean DEL^m)^(1/m).  Your rayleigh_bins at the site mean wind V_ave
  (slider; default module I's 10 m/s) gives each bin's share of the year, and your lifetime_recheck sums
  the design-life damage over the bins visited: the projected life, a lower bound until every bin is
  visited (the coverage, the share of the year visited, is shown beside it).
- Charts: damage rate (fore-aft, side-side, the twin's), life used against time run, tower DELs, blade-root
  DEL, projected life and coverage.  Default chart order: wind, power, base moment, D_fa, life used,
  DEL_fa, projected life, DEL_root.
- Crash-proof: each call of your functions is guarded; a failing function leaves the earlier levels
  running and the page says which function failed (the first three errors are kept).
- Check run (2026-12-30, IEA 15-MW, 14 m/s, IEC class B turbulence, ice 4.7 %, dampers +5 %, through-U
  package): 600 s simulated in 13-18 s (35-45 x, model alone).  DEL fore-aft 27.7, side-side 18.8, blade
  root 16.0 MN m; damage rate fore-aft 1.43 (twin 1.09 before the twin had the notch; 1.39 after), side-side 0.44 (twin 0.55).
- The notch and the twin (found and decided 2026-12-30): level 08's damped turbine had your notch on its
  rotor speed (on by default) and the twin none, so 'damped vs twin' included the notch.  At 14 m/s the
  notch raises the fore-aft DEL 8 % (damage +28 %): it cuts the moment power 18 % near the tower frequency
  (0.12-0.25 Hz) but its phase lag weakens the pitch loop below it (0.05-0.12 Hz: +39 %).  Decision (user):
  the twin gets the same notch (damping._Coupling: the same switch and your notch_step, its own filter
  state), so the comparison of levels 08 and 10 is the dampers' alone; the page's notch switch acts on both.
  Checked after the change: dampers off, the two turbines identical; the 14 m/s run above gives damage rate
  fore-aft 1.43 against the twin's 1.39 (the fore-aft damper off resonance: +1 % DEL).  Level 08's scenes
  unchanged in substance: ice, side-side DEL 0.96 of the twin's; speed, side-side sway 0.048 m against
  0.159 m (3.3 x); waves, 0.039 m against 0.087 m (side-side DEL 0.52).

Level 10b -- the cost of energy (module AA; capability `cost`; windviz.live.costs, class CostOfEnergy;
homework.cost_data; levels/10b_cost_of_energy.py)
- At start-up: your turbine_cost (the turbine's capital cost from its diameter, rating, hub height and
  rated torque), your power_curve (the generic curve, C_P and eta from the site's case) and aep at a site
  from module AA's visible cases, your plant_lcoe for one turbine (N = 1; the site farm's array cable per
  turbine scaled by D, its lease area by D^2) and your uncertainty (P90, the tornado).
- Sites (changed 2027-01-01 from the plan's Horns Rev 1 for the 5-MW): windviz's NREL 5-MW is the
  land-based turbine, so it is priced onshore at Kelmarsh (AA1); the IEA 15-MW (monopile) at He Dreiht
  (AA5, with AA5's own turbine_cost inputs).  SITE (level script) / cost_site (make_source) picks any of
  farm_AA1..AA5.  Rated rotor torque Q = P_r / Omega_r; D = hub diameter + 2 x blade length (126 m).
- Check of the loader (2027-01-01, through-AA package): NREL 5-MW at Kelmarsh, turbine 3.11 M USD (tower
  0.51), net 11,006 MWh/yr (CF 0.25), LCOE 62.5 USD/MWh (P90 67.9), tower over its design-life energy
  2.33 USD/MWh; IEA 15-MW at He Dreiht, turbine 27.39 M USD (tower 3.09), net 69,888 MWh/yr (CF 0.53;
  AA5's own case 69,941), LCOE 105.0 USD/MWh (P90 114.1), tower 1.77 USD/MWh.
- The fatigue cost needs level 10 underneath (I, Q); without it the layer shows the energy and its worth
  only.  Blades: no S-N detail (level 10), so only the tower's fatigue is priced.
- While it runs: the energy made and its worth at that LCOE; the fatigue cost of the same minutes, the
  design life used times the cost of the part that wears (tower, blades): fatigue cost per MWh.  A
  'damage x part cost' rate is a common simplification in economic control studies, not a standard: the
  page says so.
- Inset 'cost': the turbine's cost by component (your turbine_cost), LCOE at P50 and P90 with your
  uncertainty tornado.

## Level 11: a historical day of SCADA data at steady state (plan and build, 2027-01-01; renamed 2027-01-02)

Decisions (user, 2027-01-01): steady state only (10-minute means cannot show what happens inside a
record: no dynamics, no vibration); the farm's own turbine, not a scaled course turbine -- the Senvion
MM82 (Penmanshiel) and MM92 (Kelmarsh) with blades calibrated to their SCADA (turbine_aerodynamics
step 8, decision 18; drawings and performance written by tools/export_senvion_turbines.py into
data/turbines and data/performance); opening day Penmanshiel 3 April 2019 (wind 2-25 m/s, direction
296 -> 98 deg), Kelmarsh 27 January 2019 the other; the day plays continuously (a pace slider,
minutes of the day per second; the rotor at its true speed); rotor speed and pitch from your C,
nacelle heading measured, the yaw loss from your U; all four pieces of module V.
- Data: module V's public visible case of the farm (a month of records); homework.day_data.
- Your V: operating -> op; relative_offsets -> calibrated headings and the consensus direction, plus
  the north offset from the case's free-stream directions; air_density; normalized_wind; free_stream;
  bin_curve (the month's measured curve from operating, free-stream records).
- Your C: operating_points on the Senvion's calibrated C_P table (fine pitch 0 deg, as the SCADA shows;
  rho 1.225 because the wind is normalized).  Your U: fit_cos_exponent -> p of cos^p(gamma).
- Source: windviz.live.day.DayReplay (not stacked on the levels before); the clock advances RATE
  minutes per second; interpolation in time between records (the direction on the circle).
- Page: the 'day' inset (farm map: disks by measured power, hollow when waked, the turbine shown
  ringed, the wind arrow; the day's power, model and SCADA; the month's power curve with yours and the
  points now); operating charts (power, rotor speed, pitch against U_n).
- Check (2027-01-01, through-AA package): Penmanshiel 3 April, turbine 1: model 23.0 MWh, measured
  22.6 MWh (+1.7 %), rms 78 kW per record; Kelmarsh 27 January, turbine 1: 42.5 vs 42.3 MWh (+0.5 %),
  81 kW.  Your fit_cos_exponent: p = 3.03; north offset +7.9 deg.
- Open: turbulence (the records' 10-minute standard deviation) not shown yet; time charts run on the
  animation's clock (seconds), the day's time is the 'time of day' signal and the inset.

## Level 12: the farm's wakes on a historical day of SCADA data (plan and build, 2027-01-01)

Decisions (user, 2027-01-01): level 12 replays the SCADA day of level 11 with the WHOLE FARM, its
wakes from your module-X and module-Y functions; the whole farm is drawn in 3D; a 2D plan view of
the hub-height velocity field with a color table (as the PyWake day movies of SCRIPTS/BEM_pywake.py);
wake steering follows as level 12b (module Z), the year as level 13 (W, Y's annual energy, AB).
The design follows BEM_pywake.py's day mode (the instructor's PyWake program), with your functions
in place of PyWake (windviz stays numpy-only and runs your code; PyWake results serve as an outside
check run by the instructor).
- Free stream at each moment (as BEM_pywake.py): wind speed = the mean normalized wind of the
  turbines your free_stream marks free; turbulence intensity TI = the mean sigma_U / U of the same
  turbines; direction = your relative_offsets' consensus plus the north offset (level 11).  The
  10-minute standard deviations sigma_U are not in module V's public case: added to windviz's data
  from the same Zenodo records (C. Plumley, CC BY 4.0), the same month, per turbine and record.
- Your farm: your farm_flow (Y) with the free wind, the direction and TI -> each turbine's wind and
  power; power curve = your module-C schedule on the Senvion's calibrated table (level 11); thrust
  curve = the calibrated blade's C_T at your C operating points.  Wake model: your gaussian (TI from
  the records) by default, your jensen (k_w) as the alternative (a page switch); superposition:
  your choice, linear by default.
- Turbines not running (your operating says no: stopped, curtailed, faults) are marked on the map
  and left out of the model-SCADA comparison (BEM_pywake.py's days show whole-farm stoppages, e.g.
  Penmanshiel 29 January 2022, 07-12 h, the model at 28 MW and the SCADA near zero).
- LAYOUT (user, 2027-01-01: reimagined for a farm over a day, not the one-turbine layout of levels
  01-11): MAP-CENTERED.  The 2D flow map fills the upper left of the window; one click swaps it
  for the 3D farm (same place, same size).  On the right a farm panel: the totals at the top (time,
  free wind, direction, TI, farm power model and SCADA, wake loss), then one row per turbine (its
  number, free or waked, model and SCADA power as twin bars, yaw error; a click makes it the chosen
  turbine; the panel runs the full height, user 2027-01-02).  Below the map the day: farm power over 24 h (model, SCADA, stoppages shaded), one
  chart with large text (the turbines x hours heat map was tried and dropped, user 2027-01-02: not
  useful), with a draggable time cursor that
  replaces the pace slider's jump (the pace stays, as a small control).  No signal checklist and no
  eight time charts (they suit one turbine's many signals, not many turbines).  Its own page
  (static/farm.html and farm.js), sharing the 3D and drawing helpers of live.js.
- The 3D view: every turbine of the farm drawn to scale at its position (the layout of module V's
  case; ground elevation not modeled, as BEM_pywake.py), each at its measured nacelle heading, its
  rotor turning at your C's rotor speed for ITS modeled wind, blades pitched to your C's pitch;
  the chosen turbine highlighted; the ground under the farm shaded by the hub-height wind speed
  (the same field as the 2D view, optional).
- The 2D velocity field (the main view, see LAYOUT): hub-height wind speed on a 128 x 128 grid (cells
  about 18 m = 0.2 D at Penmanshiel; 48 x 48 was too coarse, user 2027-01-02, who accepts up to a
  minute of start-up; this grid takes about 40 s)
  over the farm, each grid point's deficit from each turbine's wake by your jensen/gaussian (X) at
  that turbine's C_T and the local distance downstream and from the wake axis, combined by your
  superpose (Y); a perceptual color table (viridis, as the PyWake maps) with its color bar in m/s
  and a fixed scale for the day (0 to the day's highest free wind); turbines drawn as rotor lines
  at their headings with their numbers; the wind arrow; a text box (time, free wind, direction,
  TI, free-stream turbines, farm power model and SCADA).  Recomputed when the record changes (about
  every 10 minutes of the day), not every frame.
- The day (bottom strip, see LAYOUT): farm power (your model, SCADA, the running turbines only); the
  whole day precomputed in memory (as level 11).  The SCADA power bars are interpolated linearly
  between the 10-minute records (as the model's values), so they move smoothly.
- Unlock: modules V, C, X, Y (U adds the yaw loss, as in level 11).
- Built (2027-01-01): windviz.live.farm.FarmDay (its own page: static/farm.html, farm.js, farm.css),
  homework.farm_data, levels/12_farm_wakes.py; sigma_U/U from tools/export_scada_turbulence.py
  (data/scada/<version>_ti.json; the records' power matches module V's rows within 0.05 kW).  The
  field's color scale is fixed for the day, 0 to the day's highest free wind (user 2027-01-02: the
  color bar must not change; a scale following the moment's wind was tried first).  Near wake on the map
  (homework.near_wake_ramp, user 2027-01-02): the Gaussian wake holds only beyond x0, the end of the
  potential core (Bastankhah & Porte-Agel 2016, eq. 7); closer, the map ramps the centerline deficit
  linearly from the rotor's induction a to the model's value at x0 (replacing a fill with the value at
  4 D, which put a false maximum about 1.5 D aft).  Stop reasons (user 2027-01-02): the farms' status
  logs (tools/export_scada_stops.py -> data/scada/<version>_stops.json, same Zenodo CC BY 4.0 data)
  give each logged stop's message while it lasts (3 April 2019: turbines 13-15 'Max. wind speed'
  04:00-04:24 at gusts of 27-30 m/s, turbine 2 'Tower oscillation Y level 1' 04:46-04:57); a record
  not running with no logged stop gets below cut-in / low wind, not restarted (up to 2 m/s above
  cut-in) / above cut-out / no reason logged from its measured wind (homework.stop_reasons).  The
  map shows a short form, the panel row and the selected-turbine box the full text.  Stopped turbines
  cast no wake, on the map or in the powers: the student's farm_flow is called with only the running
  turbines of each record (its interface takes one thrust curve for all the turbines it is given; user
  2027-01-02); a stopped turbine's wind is the field's at its position.  Check (through-AA package,
  Penmanshiel 3 April 2019, gaussian): farm energy of the running turbines 317.0 MWh, SCADA 316.6 MWh
  (+0.1 %); median wake loss 7.7 % (8.3 % while stopped turbines still cast wakes in farm_flow);
  per turbine -10 % (turbine 12) to +14 % (turbine 10); 25 of 144 records with a turbine stopped; the
  whole day computed in about 12 s at start-up.
- Level 12b (plan): wake steering on the same day with module Z: your serial_refine's optimal yaw
  offsets for each record, and two controllers with a yaw dead band -- one aiming at zero yaw, one
  at the optimum (BEM_pywake.py's day mode) -- the farm energy of each against the SCADA; the flow
  field with the deflected wakes (your bp2016_wake / jimenez_deflection); the blade-load cost from
  your flap_load_analysis.
- Level 13 (plan): the year -- W (resource, AEP), Y's annual_energy with and without wakes, the
  steering gain, AB (revenue, curtailment, storage).

## Demonstration movies (windviz.demo) (plan, 2026-12-25; not built)

Goal: short, stylized movies that demonstrate one effect in a preset case -- ice imbalance at
rated wind, the tower resonance from the pitch loop, a damper switched on, a start-up in a gust --
with the screen given to the output (the turbine and a few chosen charts), not to controls.
Interactive exploration stays in the live page (decisions 9a-9s); demo movies are recorded,
reproducible and edited as Python scripts (decision 9t).

1. Run, then draw (two passes)
   - Pass 1, simulate: build the step's source exactly as the live view does (live.build,
     make_source, the step's layers), apply the case (wind, turbulence, yaw, sea, ice, scene
     presets of decision 9r) and step it at its own time step with no browser and no clock.
     Every channel is stored each frame as a plain record (dict of numpy arrays: t_s and one
     array per channel, plus the rotor azimuth and the blade and tower displacements the
     drawing needs), saved as JSON or .npz so a movie can be redrawn without rerunning.
   - Pass 2, draw: matplotlib draws each frame from the record and windviz.movie writes the
     MP4 (imageio-ffmpeg, H.264, temporary name then rename).  Because the whole run is known
     before drawing: fixed axes from the full run (zero-based for magnitudes, the course's
     "name $symbol$ [unit]" labels), traces with a fading trail, annotations that appear just
     before an event, any frame rate and resolution, slow motion of chosen intervals.
   - Run in background-friendly batches; print a 5-30 line narrative (case, the key numbers
     of the run, frames written, the movie path).

2. Timeline (events in the script's parameter block)
   - A list of (time s, action): set a slider or input (mean wind, turbulence, ice mass, a
     damper on/off, the resonance preset), a gust, a fault or stop button; plus display
     events: slow motion from t1 to t2 at factor k, a caption shown from t1 to t2, a
     highlight on a chart or on the turbine.  Physics events act in pass 1, display events in
     pass 2.
   - Side by side: two (or more) cases simulated with the same turbulence seed and drawn in
     one frame (clean / iced, damped / undamped, region 2 / region 3), each labeled.

3. Layouts (a few named templates, chosen per movie)
   - "hero": the turbine large (side or 3/4 view), two to four charts beneath on one time axis,
     a title and caption line; no controls.
   - "compare": two turbines side by side, their charts overlaid in two colors.
   - "inset": the turbine with the aerodynamics or bending inset enlarged beside it.
   - Size and aspect set in the script (default 1920 x 1080, 30 fps).

4. Drawing pieces (the only code that duplicates the page)
   - Turbine: windviz.structure.turbine_movie's to-scale drawing (tower, nacelle, hub, blades
     with chord and twist), extended to be driven by a recorded run (azimuth, rotor speed,
     blade and tower motion, yaw) and to show the energy-flow dots (decision 9i).
   - Time charts: matplotlib, fixed scales as in decision 9h (C_P 0-0.6 with the Betz value,
     power 0-1.2 rated, design-value lines, groups co-plotted with their colors).
   - Insets, ported from live.js: the section at 2/3 R (U, Omega r, U_rel, the swirl
     component, Fn' and Ft' to scale, the zero-pitch line at the local twist) and blade 1's
     bending (loads, bent shape at true or exaggerated scale, clearance, cap stress, shear
     force).
   - Keep the drawings pure functions of (record, frame index, style) so the same frame can be
     written as a still (PNG/PDF) for lecture slides and the homework.

5. Files and interface
   - `src/windviz/demo/`: record.py (pass 1), timeline.py, layouts.py, draw_turbine.py,
     draw_charts.py, draw_insets.py, __init__.py (`demo.record(...)`, `demo.render(...)`).
   - `demos/`: one short script per movie, parameters at the top (STEP, TURBINE, CASE,
     TIMELINE, LAYOUT, CHANNELS, SECONDS, FPS, SIZE, OUT), using the step's package lookup
     (levels.package_for, local_packages.json).  Movies are written to `outputs/demos/`
     (gitignored).
   - Unlocking as in the live view: a demo uses only the layers the package unlocks and says
     what it left out.

6. Public-repository rule
   - The demo code is public and uses only the student's own functions, as the live view
     does.  Movies made with an instructor package (the course solutions) are instructor
     material: they stay in outputs/ and are shared only by the user's choice, never
     committed to windviz.

7. Checks
   - Unit tests with toy functions: the record has every channel at every frame; a timeline
     event changes the run at its time; layouts draw a frame without error at small size;
     a short movie (2 s) is written and has the expected frame count.
   - Cross-check: one frame of the hero layout against the live page's numbers at the same
     simulated time (same case and seed).

Cost: matplotlib frames with a full turbine may take about 0.1-0.5 s each (estimate, not
measured), so a 60 s movie at 30 fps takes several minutes; acceptable for scripts run once.

First movies (proposed): level 08's ice imbalance at rated wind (hero layout, then damper on);
level 08's resonance scene (compare: damped / undamped); level 04's start-up in a gust (hero
with the supervisor mode and torque-law region).

## Queue
- Live view build-up (decision 9b): 02 steady operating point (C; thrust with T) done 2026-12-23; 03 your torque law in
  turbulence, real-time loop (C, E) done 2026-12-23; 04 start-up and shut-down, your whole controller (E-H) done
  2026-12-23; 05 blade loads, quasi-static (T, I, J, N) built 2026-12-24 (not yet reviewed); then 06 K, L, M;
  07 M-Q dynamics; 08 R; 09 S, U; 10 Q, AA, V.  Earlier plan for 05: the
  signal menu for everything so far; 06 loads, root strain, tower motion (I, J, N, R; turbine_dynamics
  for instructor runs); 07 IPC and yaw (S, U); 08 running fatigue and cost (Q, AA); 09 a day hour by
  hour from SCADA (V).  Also: demonstration movies (windviz.demo, decision 9t; a real-time browser recorder optional later); `windviz live` on the command line.
- Later releases: the remaining tdyn movies, PyVista 3-D.
