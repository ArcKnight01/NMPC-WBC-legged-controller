# locomotion_reference: code compared with the diagrams and the equation reference

Purpose: check the `locomotion_reference` C++ package (three composable nodes and their ROS-free cores) against the Locomotion Reference diagrams, the equation reference `08_locomotion_reference`, the AI-written notes, and the packages that consume its output; list what each side should change; and answer whether the package should be three nodes. Report only; no code, diagram, reference or document other than this file was edited.

## Versions compared

- **Code:** repository `NMPC-WBC-legged-controller` (checkout at `traversability/src/NMPC-WBC-legged-controller`), branch `devel`, HEAD `f408045` (2026-12-04 21:12). The package has a large uncommitted restyle (changelog entry "Dec 5th, 2026 (no commit)"): 36 tracked files changed (678 insertions, 1011 deletions, including the `.h` → `.hpp` and `footholds_planner` → `foothold_planner` renames) and 42 untracked files (`src/nodes/`, `src/gait_scheduler/`, `src/FrameTransforms.cpp`, `src/GaitScheduleLookup.cpp`, `docs/`, `pseudocode/`, the `design.md` files, three test files). **All line numbers below refer to the working tree**, not to HEAD. The `pseudocode/` folder was not reviewed separately; it mirrors the `// pseudo-code:` blocks.
- **Diagrams and equation reference:** repository `EECE555x_Project_Diagrams`, HEAD `16afc5a` (2026-12-05 02:53), clean working tree.
- **Superproject:** `traversability` HEAD `e8d9903` (2026-12-05 03:29), for the trajectory follower, elevation mapping configuration, OCS2 and `quadruped_ros2_control` sources.
- **Tests:** `colcon build --packages-select locomotion_reference` (Release) succeeds; `colcon test` gives 101 tests, 0 failures, 37 skipped (all 37 are cppcheck). The 46 gtests in 7 suites pass: `test_gait_schedule` 7, `test_terrain_map` 9, `test_raibert_heuristics` 5, `test_foothold_selector` 12, `test_swing_trajectory` 4, `test_leg_kinematics` 7, `test_robot_kinematics` 2. No test runs a node.

### Which diagram copy is newer

- `EECE555x_Project_Diagrams/high level/components/Locomotion_Reference/` was last changed in `16afc5a` (2026-12-05, generator rebuild), `7338956` and `a06a685` (2026-12-04).
- `NMPC-WBC-legged-controller/docs/diagrams/components/Locomotion_Reference/` was last changed in `eef3954` (2026-12-03), a sync of Diagrams `9c4ee51`. All ten files (five `.drawio`, five `.svg`) differ. This review compares against the **Diagrams repository copy**.
- Content drift, NMPC copy → Diagrams copy: "Body & Hip Prediction" and the foothold subdiagram's "Command Rotation", "Body Pose Prediction", "Hip Prediction" went from the implemented colour to proposed (correct, see 3.1); "Terrain-Aware Selection", "Candidate Generation", "Candidate Cost", "Foothold Selection", "Contact Lift" went from proposed to implemented (mostly correct, see 3.4); generic subtitles became ROS types (`/gait_scheduler/gait_schedule`, `std_msgs/msg/Float64MultiArray`, `ocs2::vector_t`); the swing block "Swing Segment Construction | first swing: measured foot; later swings: previous planned contact as lift-off", which described the code exactly, became the bare "Construct Swing Segments".
- The package's own documents embed the **older** NMPC copy (`docs/README.md:5`, `docs/gait_scheduler.md:15`, `docs/foothold_planner.md:24-26`, `docs/swing_leg_controller.md:28`), and link the NMPC `DATA_DICTIONARY.md`.
- `high level/components/DATA_DICTIONARY.md` "Locomotion Reference" (`:814-838`) still shows the old subtitles and marks `sch` (Planned Contact Schedule) "proposed", although `gait_scheduler` publishes it.
- The diagrams are generated: `docs/DIAGRAM_SPINES.md:257, 271, 281, 299` point at `tools/diagram_gen/d_loco.py` and `d_detail.py`, so diagram changes belong there, not in the `.drawio` files.

## Summary of verdicts

| Block / section | Reference | Verdict |
|---|---|---|
| Inputs: odometry, `cmd_vel`, elevation map, joint states | main diagram `xr`, `tw`, `tq`; 07/03; 06/01 | Topics match producers; diagram types differ; yaw rate and map normals unused |
| Gait phase, contact, durations | 08/01; Gait Scheduler diagram | Matches for the trot only (others refused) |
| Horizon schedule and events | 08/01 pseudocode; diagram `ev`, `asm` | Matches in form; horizon one period, shorter than the MPC needs |
| Measured-contact feedback | Gait Scheduler diagram `cm` → `ev` | Not implemented (drawn as an input) |
| Body and hip prediction | 08/02 Step 1 | Not implemented (drawn as proposed); causes a moving swing target |
| Raibert nominal foothold | 08/02 Step 2 | Code differs (commanded feedforward, heading frame, filtered velocity; no yaw-rate term) |
| Candidates, cost, selection | 08/02 Step 3; Terrain-Aware Selection diagram | Matches the cost, adds stickiness and edge terms; no hard feasibility tests; falls back instead of failing |
| Lift to terrain, normal, contact frame | 08/02 Step 3; diagram `lift`, `frame` | Code differs (height only; foot-sphere offset missing) |
| Swing timing | 08/03 Symbols; diagram `np` | Code differs (trajectory ends at 0.85 of the swing, then holds) |
| Swing curve | 08/03 Horizontal / Vertical | Horizontal matches; vertical differs (bump, not two Hermite cubics) |
| Apex and clearance | 08/03 Apex, Clearance check | Implemented in the core, not called by the node |
| Lift-off and touchdown | diagram `seg` | Matches the older diagram label; touchdown target moves during the swing |
| Inverse kinematics | 02/02 Numerical IK | Matches (Pinocchio DLS, plus joint-limit clamp) |
| Outputs to MPC / WBC | main diagram `sch`, `ptd`, `cgf`, `swr`; 09/01; 10/02 | Code differs (joint angles, unstamped footholds); no consumer subscribes |
| Implementation note 08/I1 | 08/I1, README "Ours", 03 "What runs today" | Stale: describes the deleted `swing_leg_controller` package |

## 1. Inputs and interfaces

**Reference.** `08_locomotion_reference/README.md` "In": desired twist, estimated base state, terrain (height, variance, steppability), gait parameters. Main diagram: `Desired Twist | /cmd_vel | geometry_msgs/msg/Twist` with $\mathcal V_{\mathrm{cmd}} = (\mathbf v_{\mathrm{cmd}}, \boldsymbol\omega_{\mathrm{cmd}})$; `Estimated Rigid-Body State | ocs2::vector_t` $\mathbf x_{\mathrm{rbd}} \in \mathbb R^{36}$; `Terrain Query | locomotion_reference::TerrainMap (?)` returning $(h, \mathbf n, \sigma_h^2, T_{\mathrm{foot}})$; `Robot Model | pinocchio::Model` feeding "Compute Raibert Footholds". `00_foundations/01_notation_and_frames.md:7`: $W$ is the odometry frame.

**Code.**

- Odometry: `nav_msgs/Odometry` on `state_estimation/odom`, reliable depth 1, in both consumers (`FootholdPlanner.cpp:166`, `SwingLegControllerNode.cpp:153`). `convertOdometryMessageToBaseState` (`MessageConversions.cpp:56-80`) assumes the twist is in the base frame and rotates it into odom (`:75-76`). `state_estimation` publishes a base-frame twist by default and a world twist with `twist_frame: world` (`docs/notes/ros_topics.md:26`); nothing checks which.
- `cmd_vel`: `geometry_msgs/Twist`, reliable depth 10 (`FootholdPlanner.cpp:168`), compatible with the follower's reliable depth-10 publisher (`trajectory_follower/scripts/waypoint_follower.py:152, 170-174`). The follower sends `linear.x` and `angular.z` with `linear.y = 0` (`:122-127`). The planner stores the angular part (`MessageConversions.cpp:93`) but never uses it.
- Terrain: `grid_map_msgs/GridMap` on `elevation_mapping_node/elevation_map_raw`, reliable depth 1 (`FootholdPlanner.cpp:170`); only `elevation`, `variance`, `traversability` are converted (`:236`). The Go2 mapper publishes those plus `validity`, `normal_x/y/z`, `slope`, `step`, `roughness` at 5 Hz, 0.05 m, 8 m, frame `odom` (`elevation_mapping_custom/config/setups/go2/go2.yaml:11-15, 23-24`). A frame mismatch with the odometry is warned once and otherwise ignored (`FootholdPlanner.cpp:249-253`).
- Joint states: `sensor_msgs/JointState`, matched by name, complete messages only (`MessageConversions.cpp:201-231`; `SwingLegControllerNode.cpp:221-228`).
- Robot model: the swing node builds a fixed-base Pinocchio model from `go2_description/urdf/robot.urdf` (`RobotKinematics.cpp:35`); the Raibert step uses `geometry.nominal_foot_offsets` from `config/geometry.yaml:8-12` (`FootholdPlanner.cpp:106-115`), not the URDF.

**Verdict: topics match their producers.** Differences:

- The diagram's `ocs2::vector_t` $\mathbf x_{\mathrm{rbd}}$ is in fact `nav_msgs/Odometry`, and joint states are a separate input of the swing node that the diagram does not show.
- The diagram's `Robot Model → Compute Raibert Footholds` edge does not exist; the model feeds the swing node's IK instead. The Go2 geometry exists twice (URDF and `geometry.yaml`).
- $\boldsymbol\omega_{\mathrm{cmd}}$ is drawn as an input and is never used (section 3.2).
- `Terrain Query` promises a normal; `TerrainMap` has no normal (`TerrainMap.hpp:65-103`), although the map message carries one.
- If the team runs `state_estimation` with `twist_frame: world` for OCS2's `FromOdomTopic`, the Raibert feedback term reads a world velocity as a body velocity. The deleted package had the same known issue (08/I1 "Known issues" 1).

## 2. Gait scheduling

### 2.1 Phase, contact and durations

**Reference.** `01_gait_scheduler.md` "Gait phase", "Leg phase", "Planned contact", "Stance duration", "Mode number".

$$
\phi_i(t) = \operatorname{frac}\big(\phi(t) - \delta_i\big)
$$

$$
c_i(t) = \mathbb 1\big[\phi_i(t) < \beta_i\big]
$$

$$
\mathrm{mode}(t) = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}
$$

Gait Scheduler diagram: "Advance Phase Clock", "Offset Per-Leg Phases", "Determine Contact State", "Compute Stance & Swing Durations", all in the implemented colour, with the general $\beta_i$, $\delta_i$ formulas.

**Code.**

- Parameters `gait.period` 0.6 s, `gait.duty_factor` 0.5, `gait.phi` $[0, 0.5, 0.5, 0]$ (`config/gait.yaml:7, 10, 13`), the OCS2 Go2 `trot` template (0.3 s per pair, 08/I2 Step 1). Any other gait is refused at start (`GaitScheduler.cpp:68-70`, `TrotGait.cpp:17-34`).
- `computeTrotPhaseIndex` (`TrotGait.cpp:37-46`): $k = \lfloor t/(T/2) + 10^{-9}\rfloor$ on absolute ROS time ($t_{\mathrm{start}} = 0$); even $k$ is FL + RR (mask `0b1001` = mode 9), odd $k$ is FR + RL (`0b0110` = 6) (`Constants.hpp:11-12`).
- Stance duration from the schedule, $T_{\mathrm{st}} = t_2 - t_1$, or $T_h/2$ with fewer than three events (`GaitScheduleLookup.cpp:64-79`); used by the foothold planner (`FootholdPlanner.cpp:337`).
- No explicit swing duration; the swing node takes the next touchdown from the schedule (section 4.1).

**Verdict: matches for the trot.** With $\beta = \tfrac12$ and $\boldsymbol\delta = (0, \tfrac12, \tfrac12, 0)$ the phase test reduces to the parity of $k$, so the code is the target formula specialised. The diagram's general formulas are coloured implemented, but only one gait exists. The time origin is the clock's epoch, so every node that evaluates the same time gets the same phase without any start message; the reference leaves $t_{\mathrm{start}}$ open.

### 2.2 Horizon schedule and events

**Reference.** `01_gait_scheduler.md` pseudocode: all lift-off and touchdown events in $[t_0, t_0 + T_h]$, sorted, one more mode than events. Diagram: "Generate Contact Transitions | lift-off / touchdown events in $[t, t + T_h]$" → "Assemble Horizon Schedule" → `Planned Contact Schedule | traversability_aware_legged_interfaces/msg/GaitSchedule` with $(\{t_k\}_{k=0}^{K}, \{m_k\}_{k=0}^{K}, T_h)$.

**Code.** `buildTrotSchedule` (`TrotGait.cpp:49-80`): $t_0 = t$ with the current mask, then every phase boundary $nT/2 < t + T$; $T_h = T$ (`:66`). Each boundary comes from its index, so nothing accumulates. Published every `publish_period` = 0.01 s (`gait.yaml:16`, `GaitScheduler.cpp:79-80`), stamped $t$, reliable depth 1 (`:75`). Message: `event_times[0] = header.stamp`, `contacts` the same length (`interfaces/.../msg/GaitSchedule.msg:9-14`). Lookups: `computeContactsAt` takes the last $k$ with $t_k \le t$ (`GaitScheduleLookup.cpp:26-43`); `computeNextTouchdownTime` (`:45-62`).

**Verdict: matches in form.** Points to note:

- **Horizon.** $T_h$ = 0.6 s. The team MPC plans over 1 s (`terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MpcSolver.hpp:62`), and OCS2's reference manager asks for $[t_0 - T_h, t_f + T_h]$ (08/I2 Step 1). The published schedule covers less than the MPC's own horizon; past `stamp + horizon` the lookups silently return the last mask.
- **Boundary convention.** At an event time the code applies the new mode ($t_k \le t$); OCS2's `modeAtTime` applies the earlier one (08/I2 Step 1, `lower_bound`). Measure-zero in continuous time, but any test comparing the two at sampled boundaries (sim time lands on them every 0.3 s, `TrotGait.hpp:11-13`) will disagree.
- **Equal lengths.** The diagram's $\{t_k\}_{k=0}^K$, $\{m_k\}_{k=0}^K$ matches the message (the stamp is event 0); OCS2's `ModeSchedule` has one more mode than events, and the MPC's converter drops `event_times[0]` to get that layout (`MessageConversions.hpp:146-157` in `terrain_aware_legged_mpc`). Consistent.

### 2.3 Measured-contact feedback

**Reference.** Gait Scheduler diagram: `State Estimation → Measured Contacts → Generate Contact Transitions`, drawn as an ordinary input. README "Contact feedback": target "measured mode compared with the plan".

**Code.** None; no contact input. README `:260` and `docs/swing_leg_controller.md` §6 say so.

**Verdict: not implemented, but drawn as if it were.** `state_estimation` does not publish contact flags either (its review, item A8).

## 3. Foothold planning

### 3.1 Body and hip prediction

**Reference.** `02_foothold_planner.md` Step 1.

$$
\mathbf p_b^{\mathrm{pred}}(t_{\mathrm{td}}) = \mathbf p_b(t_0) + \int_{t_0}^{t_{\mathrm{td}}}\mathbf v_{\mathrm{cmd}}^W(t)\,dt
$$

$$
\mathbf p_{\mathrm{hip},i} = \mathbf p_b^{\mathrm{pred}} + \mathbf R_{WB}^{\mathrm{pred}}\,\mathbf r_{\mathrm{hip},i}^B
$$

Foothold diagram: "Rotate Command to World", "Predict Body Pose", "Predict Hip Positions", all proposed.

**Code.** None. The nominal foothold is placed about the **current** base position in the heading frame (`FootholdPlanner.cpp:331-337, 352`).

**Verdict: not implemented, correctly drawn as proposed.** Consequence: for a swinging leg the nominal foothold moves with the base, about $\mathbf v\,T_{\mathrm{sw}}$ = 0.15 m over a 0.3 s swing at 0.5 m/s, and reaches the Step 1 value only at touchdown. Section 4.4 follows this into the swing.

### 3.2 Raibert nominal foothold

**Reference.** `02_foothold_planner.md` Step 2, and Grandia's variant.

$$
\mathbf p_{\mathrm{nom},i} = \mathbf p_{\mathrm{hip},i,xy} + \frac{T_{\mathrm{st},i}}{2}\,\mathbf v_{xy} + \mathbf K_v\,(\mathbf v_{xy} - \mathbf v_{xy}^{\mathrm{ref}})
$$

$$
\mathbf p_{\mathrm{nom},i} = \mathbf p_{\mathrm{hip},i,\mathrm{nom}} + \sqrt{\frac{h_{\mathrm{nom}}}{g}}\,(\mathbf v_{B,\mathrm{meas}} - \mathbf v_{B,\mathrm{cmd}})
$$

**Code.** `RaibertHeuristics::computeNominalFootholds` (`RaibertHeuristics.cpp:26-71`), called with the heading-frame state (`FootholdPlanner.cpp:331-337`):

$$
\mathbf p_{\mathrm{nom},i}^{H} = \mathbf r_{\mathrm{nom},i} + \frac{T_{\mathrm{st}}}{2}\,\mathbf v_{\mathrm{cmd},xy} + \sqrt{\frac{h_{\mathrm{nom}}}{g}}\,(\mathbf v_{f}^{H} - \mathbf v_{\mathrm{cmd}})_{xy}
$$

- $k = \sqrt{0.35/9.81}$ = 0.189 s (`:44`; `footholds.yaml:22`; $g$ = 9.81, `Constants.hpp:7`).
- Heading frame $H$: yaw only, $\psi = \operatorname{atan2}(R_{10}, R_{00})$ (`FrameTransforms.cpp:12-27`), so roll and pitch do not tilt the footholds (`FootholdPlanner.cpp:328-330`).
- $\mathbf v_f$: first-order low-pass of the horizontal world velocity, gain $\min(\Delta t/\tau, 1)$ with $\Delta t$ = 0.01 s, $\tau$ = 0.5 s (`RaibertHeuristics.cpp:74-90`, `FootholdPlanner.cpp:318`).
- Feedforward uses $\mathbf v_{\mathrm{cmd}}$, not the measured velocity; the comment (`RaibertHeuristics.cpp:59-62`) records the static-walk fall that motivated it.
- $z = -h_{\mathrm{nom}}$ in $H$ (`:66`), replaced by the selector (3.4).

**Verdict: code differs.**

- Feedforward on $\mathbf v_{\mathrm{cmd}}$ instead of $\mathbf v$ (documented reason; also what OCS2's perceptive planner effectively does by predicting the hip from the target trajectory at mid-stance, see section 7).
- The reference's $\mathbf p_{\mathrm{hip}}$ is predicted (3.1); the code's $\mathbf r_{\mathrm{nom},i}$ is the current offset.
- No yaw-rate term: $\boldsymbol\omega_{\mathrm{cmd}}$ is ignored, so a turn-in-place command from the follower ($v = 0$, $\omega \ne 0$) leaves the footholds at the nominal offsets. 08/I1 records the same gap for the old package.
- The velocity filter is not in the reference. Its gain uses the nominal period, not the measured interval, and its state is not reset after an input loss (`FootholdPlanner.cpp:301-305` return before `:318`).

### 3.3 Candidates and cost

**Reference.** `02_foothold_planner.md` Step 3: candidates within $r_s$; feasibility $\mathcal F_i$ (reach $r_{\max}$, $\sigma_h^2 \le \sigma_{\max}^2$, steppable); cost:

$$
C_i(\mathbf p) = w_d\,\|\mathbf p - \mathbf p_{\mathrm{nom},i}\|^2 + w_T\,\big[1 - T_{\mathrm{foot}}(\mathbf p)\big] + w_\sigma\,\sigma_h^2(\mathbf p)
$$

Terrain-Aware Selection diagram: "Check Observation | $h$ finite, $\sigma_h^2 \le \sigma_{\max}^2$" implemented; "Check Reachability", "Check Steppability", "Intersect Feasible Set" proposed.

**Code.** `FootholdSelector::solveFoothold` (`FootholdSelector.cpp:41-161`): the nominal point plus every cell centre within `search_radius` 0.10 m (`:110-142`); a candidate needs only a known elevation (`:63-65`); cost (`:67-91`):

$$
J(\mathbf p) = w_d\|\mathbf p - \mathbf p_{\mathrm{nom}}\|^2 + w_s\|\mathbf p - \mathbf p_{\mathrm{prev}}\|^2 + w_e\max(0, \mathrm{spread} - \tau_e) + w_t(1 - T) + w_v\sigma_h^2
$$

with $w_d$ = 100, $w_s$ = 50 (swing only, `FootholdPlanner.cpp:346-357`), $w_e$ = 20, $\tau_e$ = 0.015 m over 0.05 m, $w_t$ = 1, $w_v$ = 100 (`footholds.yaml:30-37`). Argmin, ties to the earlier candidate.

**Verdict: matches the reference cost, with two added terms and no hard feasibility.**

- Variance and traversability are costs, not thresholds; reach and steppability are absent. The diagram's "Check Observation" claims a variance threshold that does not exist.
- Stickiness acts as hysteresis, not a latch. Between two adjacent 0.05 m cells, with the previous selection at a cell centre, the selection switches once the nominal is 0.0375 m past it instead of 0.025 m (from $100(0.0025 - 0.1d) + 50 \cdot 0.0025 < 0$). On flat ground the continuous nominal point is itself a candidate and usually wins, so the selection follows the nominal every 10 ms.
- The Go2 map already publishes `normal_*`, `slope`, `step` and `roughness` (section 1), enough for the steppability test the diagram draws.

### 3.4 Selection, lift to terrain, normal and failure

**Reference.** `02_foothold_planner.md` "Touchdown target" $\mathbf p_{\mathrm{td},i} = (\mathbf p_{\mathrm{sel},i}, h(\mathbf p_{\mathrm{sel},i}))$; "If $\mathcal F_i$ is empty the planner reports failure; it does not invent a foothold." Diagram: "Select Foothold" with a failure branch, "Lift Foothold to Terrain | normal $\mathbf n_{\mathrm{td}}$" (implemented), "Construct Contact Frame" (proposed), outputs `Future Contact Geometry` and `Foothold Plan Validity` to the MPC.

**Code.** Height from `TerrainMap::computeElevation` (bilinear, nearest-valid fallback, `TerrainMap.cpp:95-155`) plus `foot_height_offset` 0.0 m (`FootholdSelector.cpp:148-152`; `footholds.yaml:38`). With no known candidate, or a map older than 2 s (`FootholdPlanner.cpp:309-310`), the nominal point at $p_{b,z} - 0.35$ m (`:344`, `FootholdSelector.cpp:153-157`). `isFromMap` and `cost` are computed (`FootholdSelector.hpp:27-31`) but not published. No normal, contact frame or validity.

**Verdict: code differs.**

- **Foot-sphere offset.** The comment "the Go2 foot frame is at the contact point" (`FootholdPlanner.cpp:43`) is wrong: the URDF foot frame is the sphere centre 0.213 m below the calf joint with a 0.02 m collision sphere (`go2_description/urdf/robot.urdf:462-481`), as `02_robot_model/02_leg_kinematics_and_inverse_kinematics.md:19, 24` states. Every map foothold is therefore 0.02 m into the ground, and the flat-ground fallback (`p_z - 0.35`, OCS2's `comHeight` above ground) is too.
- Silent fallback instead of failure: the swing node and any MPC cannot tell a map foothold from a guess.
- Normal, contact frame and validity are drawn (implemented colour for the normal) but absent.

## 4. Swing trajectory

### 4.1 Timing

**Reference.** `03_swing_trajectory.md` Symbols: $T = t_{\mathrm{td}} - t_{\mathrm{lo}}$, $s = (t - t_{\mathrm{lo}})/T$. Diagram "Normalize Swing Phase" with the same formula.

**Code.** Lift-off time is the first control tick at which the schedule shows the leg in swing (`SwingLegControllerNode.cpp:303-305`), not the scheduled event; touchdown from `computeNextTouchdownTime` (`:311`).

$$
T_{\mathrm{sw}} = \max\big(\alpha\,(t_{\mathrm{td}} - t_{\mathrm{lo}}),\ \Delta t\big)
$$

$$
s = \frac{\min(t - t_{\mathrm{lo}},\ T_{\mathrm{sw}})}{T_{\mathrm{sw}}}
$$

with $\alpha$ = `swing_time_fraction` 0.85 (`swing.yaml:10`) and $\Delta t$ = 0.005 s (`SwingTrajectory.cpp:91-117`, node `:312-313`). The curve reaches the foothold at 0.85 of the swing (0.255 s of 0.3 s) and holds it.

**Verdict: code differs.** The hold fraction is not in the reference. The config and code attribute it to "swingTimeFraction in OCS2's task.info" (`swing.yaml:9`, `SwingLegControllerNode.cpp:34`); no such key exists in the workspace's OCS2, legged_control or Go2 `task.info`. The Go2 file has `swingTimeScale` 0.15 s (`go2_description/config/ocs2/task.info:23`), which scales down short swings (08/I2 "Time scaling"), a different mechanism. The detected lift-off is up to one control period (5 ms) late, which shortens $T_{\mathrm{sw}}$ by the same amount.

### 4.2 Curve

**Reference.** `03_swing_trajectory.md`: smoothstep in $xy$, two cubic Hermite segments in $z$ joined at an apex with zero vertical velocity.

$$
\alpha(s) = 3s^2 - 2s^3
$$

$$
z(r) = a_0 + a_1r + a_2r^2 + a_3r^3
$$

**Code.** `SwingTrajectory::computeFootReference` (`SwingTrajectory.cpp:41-88`), odom frame:

$$
\mathbf p^{\mathrm{ref}}(s) = \mathbf p_{\mathrm{lo}} + (\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b(s) + h\,16s^2(1-s)^2\,\mathbf e_z
$$

with $b = 3s^2 - 2s^3$, $h$ = 0.08 m (`swing.yaml:14`, OCS2 `swingHeight`), velocity and acceleration by the chain rule (`:81-84`).

**Verdict: horizontal matches; vertical differs.** The bump has zero velocity at both ends (OCS2 uses 0.05 and −0.1 m/s) but nonzero acceleration: with $T_{\mathrm{sw}}$ = 0.255 s the bump alone asks for $32h/T_{\mathrm{sw}}^2 \approx 39$ m/s² upward at lift-off, against 20 m/s² for OCS2's Hermite spline (08/I2 worked example). The diagram colours "Fit Vertical Cubic Hermite" implemented; the code's own document flags this (`docs/swing_leg_controller.md` §2 "Discrepancy"). No test compares the velocity and acceleration with finite differences of the position (`test/swing_leg_controller/TestSwingTrajectory.cpp` checks heights and timing only).

### 4.3 Apex height and clearance

**Reference.** `03_swing_trajectory.md` "Apex height", "Clearance check". Diagram: "Estimate Terrain Clearance" (proposed), "Select Apex Height" (implemented).

**Code.** `computeSwingApexHeight` (`FootholdSelector.cpp:164-221`) does both: it samples $s \in [0.15, 0.85]$ along the actual curve and returns the smallest $h$ with $z(s_k) \ge T_k + c\,\mathrm{bump}(s_k)$, clamped to $[h_{\min}, h_{\max}]$. Tested (`TestFootholdSelector.cpp:261-350`, five cases). Not called by any node; the swing node uses the constant `swing.height` (`SwingLegControllerNode.cpp:82, 138`) and has no terrain subscription.

**Verdict: implemented in the core, not wired.** It is stronger than the reference's apex rule, because it checks the clearance along the real curve (the reference's own caveat). The two diagram blocks should share one status.

### 4.4 Lift-off, touchdown and the moving target

**Reference.** Diagram "Construct Swing Segments" from `World Foot Positions` (FK), `Selected Touchdown Positions` and the schedule; the older NMPC label "first swing: measured foot; later swings: previous planned contact as lift-off".

**Code.** At lift-off $\mathbf p_{\mathrm{lo}}$ = the planted position, or before the first touchdown the FK foot in odom (`SwingLegControllerNode.cpp:306-307`). At touchdown the planted position is the last swing target (`:295-298`), held in odom through stance IK (`:299`). $\mathbf p_{\mathrm{td}}$ is the **latest** foothold message on every tick (`:315-316`).

**Verdict: matches the older diagram label.** But the touchdown point moves during the swing: the foothold follows the base (3.1) and the selector follows the nominal (3.3), so at 0.5 m/s it travels about 0.15 m between lift-off and touchdown. During the hold ($s = 1$) the reference equals the moving foothold, so the foot is commanded to move horizontally at the base speed at touchdown, which means slipping on contact. The published velocity ignores $d\mathbf p_{\mathrm{td}}/dt$. 08/I1 "Known issues" 3 still holds.

## 5. Inverse kinematics

**Reference.** `02_robot_model/02_leg_kinematics_and_inverse_kinematics.md` "Numerical inverse kinematics", damped least squares seeded with the measured angles.

$$
\Delta\mathbf q = \mathbf J^\top(\mathbf J\mathbf J^\top + \lambda^2\mathbf I)^{-1}\mathbf e
$$

**Code.** `RobotKinematics::solveInverseKinematics` (`RobotKinematics.cpp:96-153`): fixed-base Pinocchio model (`:35`), joints mapped by name (`:40-47`), `LOCAL_WORLD_ALIGNED` leg Jacobian (`:130-134`), the step above with $\lambda$ = 0.001 m, at most 20 iterations, tolerance $10^{-5}$ m (`swing.yaml:31-33`), clamped to the URDF limits (`:141`), residual returned and warned above 0.01 m (`SwingLegControllerNode.cpp:326-329`). Target in the base frame from the odometry pose (`:323`).

**Verdict: matches.** The limit clamp and residual warning go beyond the reference. The analytic `LegKinematics` and `buildJointReference` (joint velocity and acceleration references, `LegKinematics.cpp:138-178`) are tested (`TestLegKinematics.cpp`, 7 tests, including the PD law that 08/I1 says has "tests: none") but not used by a node.

## 6. Outputs and the consumers

**Reference.** Main diagram: `Planned Contact Schedule`, `Selected Touchdown Positions | /foothold_planner/footholds | std_msgs/msg/Float64MultiArray` and `Future Contact Geometry` go to the MPC; `Swing References | std::array` $(\mathbf p, \mathbf v, \mathbf a)_i(t)$ goes to the MPC. `09_mpc/01_references_and_observation.md:13, 92`: the MPC reads mode schedule, footholds and swing curves through its reference manager. `10_wbc/02_tasks_and_weighted_qp.md` Task 2: the WBC tracks swing feet from the **MPC plan**. `ChatGPT_overview.md:30, 97` and `equations_reference/notes/diagram_recommendations.md:35`: Cartesian swing references without an IK stage; a time-indexed contact plan rather than one $3\times4$ matrix.

**Code and consumers.**

| Output | What the package publishes | What the consumers expect |
|---|---|---|
| Contact schedule | `/gait_scheduler/gait_schedule`, `GaitSchedule`, $T_h$ = 0.6 s, 100 Hz | MPC pseudo-code converts `GaitSchedule` (`MpcNode.cpp:66-68`), but the only subscription is `mpc_mode_schedule` (`ocs2_msgs/ModeSchedule`, `MpcNode.cpp:31`), which OCS2's `GaitReceiver` treats as a gait **template** inserted at the end of the horizon (`ocs2_legged_robot_ros/src/gait/GaitReceiver.cpp:47-48, 65, 77`); horizon 1 s (`MpcSolver.hpp:62`) |
| Footholds | `/foothold_planner/footholds`, 12 doubles, no header, next touchdown per leg (`MessageConversions.cpp:152-180`) | `Foothold{position, normal}` in odom (`ReferenceManager.hpp:102-106`), normal set to $(0,0,1)$ "the message carries no normal yet" (`terrain_aware_legged_mpc/.../MessageConversions.hpp:165`); a touchdown residual per foot (`ConstraintsManager.hpp:198-208`); no subscription yet |
| Swing references | not published; $\mathbf p, \mathbf v, \mathbf a$ computed and discarded (`SwingLegControllerNode.cpp:315-318`) | swing velocity $\mathbf v_i^{\mathrm{ref}}(t)$ and clearance $d_i(t)$ at every time in the horizon (`ConstraintsManager.hpp:180-186, 211-223`), from a swing planner owned by the reference manager (`OptimalControlProblem.hpp:188`) |
| Joint angles | `/swing_leg_controller/joint_positions`, 12 rad, 200 Hz | no subscriber: the WBC subscribes to `mpc_policy`, `odom`, `joint_states` only (`WbcNode.cpp:30-32`) and takes swing-foot targets from FK of the planned state (`WbcCost.hpp:28-29, 194`); `execution_interface` takes torques only (`execution_interface.cpp:37`) |

**Verdict: code differs, and nothing consumes the output.**

- The schedule horizon is shorter than the MPC horizon (2.2).
- The foothold message has no stamp, frame or touchdown time, against the project rule that every stamped message carries a correct `header.stamp` and `header.frame_id`. A receiver cannot tell which touchdown a foothold belongs to; for a leg in stance it is the touchdown after the coming swing, and the MPC's 1 s horizon holds about three touchdowns per leg.
- The joint-angle output is a leftover of the old design: the WBC and the AI notes want Cartesian swing references, not IK. `docs/README.md:26` draws `joint_positions → effort controller` and `README.md:76` says "the order of `/effort_controller/commands`"; that controller takes torques, so wiring it would send radians as N·m.
- `docs/notes/ros_topics.md:36-37, 40` lists the MPC and WBC as subscribers of all three topics; they do not subscribe.
- The MPC uses a wall timer (`MpcNode.cpp:36`) while the schedule's event times are in sim time; outside this package, but the two must share a clock before the schedule can be consumed.

## Where the current code is better than the references

1. **A drift-free, shared time base.** The trot schedule is a pure function of absolute time (`TrotGait.cpp:49-80`, boundary times from their index, the `PHASE_BOUNDARY_EPSILON` rule at `TrotGait.hpp:11-13`), and every consumer reads it through `GaitScheduleLookup` (`computeContactsAt`, `computeNextTouchdownTime`). The planner and the swing node therefore agree on which legs swing without a start handshake, which solves 08/I1 "Known issues" 2 (two unsynchronized clocks). Tests: `TestGaitSchedule.cpp` (7, including the boundary case `PhaseIndexCountsABoundaryAsTheNewPhase`). The reference leaves $t_{\mathrm{start}}$ undefined.
2. **Refusing what is not implemented.** `gait_scheduler` throws at start for any gait other than the trot (`GaitScheduler.cpp:68-70`) instead of silently ignoring `duty_factor` and `phi`.
3. **A Raibert step tuned against observed failures.** Commanded-velocity feedforward with the measured velocity only in the feedback (`RaibertHeuristics.cpp:59-63`, from a recorded fall), the yaw-only heading frame so tilt does not push footholds into the ground (`FootholdPlanner.cpp:328-334`), and a low-pass on the feedback velocity. Tests: `TestRaibertHeuristics.cpp` (5, including `MeasuredVelocityIsReadInTheBodyFrame` and `HeadingOrientationKeepsOnlyTheYaw`).
4. **Terrain-aware selection that is wired and tested.** 08/I1 and README "Terrain use" say the selector is unused; it now runs on the live map every 10 ms, with an edge-spread term and swing-time stickiness the reference lacks, and graceful fallbacks. Tests: 12 selector cases (step edges in both directions, map border, variance and traversability avoidance, tie-breaking) and 9 terrain-map cases.
5. **A clearance check along the real curve.** `computeSwingApexHeight` checks $z(s_k) \ge T_k + c\,\mathrm{bump}(s_k)$ along the curve that is actually flown, which the reference says its apex rule alone does not guarantee (`03_swing_trajectory.md` "Clearance check"). Five tests.
6. **Explicit staleness behaviour.** Each node stops publishing when a required input is older than 0.1 s, a stale command means standing still and a stale map means flat ground (`FootholdPlanner.cpp:299-325`, `SwingLegControllerNode.cpp:271-276`); a partial `JointState` neither mixes angles nor refreshes the age (`MessageConversions.cpp:224-227`). None of the references specify this.
7. **World-frame swing with continuity, and IK from the URDF.** The swing is planned in odom and converted to the base frame at the current pose (`SwingLegControllerNode.cpp:323`), fixing 08/I1's "body frame, no base-motion compensation"; each swing starts where the previous ended, so the reference is continuous at lift-off. Pinocchio IK maps joints by name, clamps to limits and reports unreachable targets; `TestRobotKinematics.cpp` checks Pinocchio against the analytic leg model.
8. **Structure and documentation.** ROS-free static cores, composable nodes whose callbacks only convert and store, `DEFAULT_*` constants with units and reasons, and component documents that list their own discrepancies (`docs/swing_leg_controller.md` §2 and §6) instead of hiding them.

## What can be improved

### (a) Code changes

**A1. Make the outputs consumable by an MPC (high).**
- Issue: schedule horizon 0.6 s against a 1 s MPC horizon (2.2); footholds unstamped, one per leg, no touchdown time, normal or validity (3.4, 6); swing references not published at all.
- Why: the MPC is the only planned consumer (section 6); without these it can use none of the package.
- Change: publish the schedule over at least the MPC's window (e.g. `schedule_horizon` ≥ 2 s, a parameter separate from the period); replace the foothold `Float64MultiArray` by a stamped message in `traversability_aware_legged_interfaces` holding, per planned touchdown, leg, touchdown time, position, normal, validity and the schedule stamp it was planned against; publish swing segments (lift-off and touchdown positions and times, apex height) rather than sampled joint angles, so a consumer can evaluate $\mathbf p, \mathbf v, \mathbf a$ at any time.
- Risk/effort: medium (new message, converters on both sides); no behaviour change for the running OCS2 stack.
- Verify: unit tests of the converters; `ros2 topic echo` in a headless run shows touchdown times matching `computeNextTouchdownTime`.

**A2. Add the foot-sphere radius to every touchdown height (high).**
- Issue: `foot_height_offset` 0.0 with the comment "the Go2 foot frame is at the contact point" (`FootholdPlanner.cpp:43`, `footholds.yaml:38`); the frame is the sphere centre, radius 0.02 m (`robot.urdf:462-481`). The fallback $p_{b,z} - 0.35$ (`FootholdPlanner.cpp:344`) has the same error.
- Why: every planned touchdown is 2 cm below the ground; a tracked swing would strike early and drive the foot into the terrain.
- Change: `foot_height_offset: 0.02`, and fallback $p_{b,z} - h_{\mathrm{nom}} + r_f$; better, read $r_f$ from the URDF collision sphere.
- Risk/effort: low. Verify: extend `FlatMapKeepsTheNominalFootholdAndSetsItsHeight` to expect $h + r_f$.

**A3. Predict the hip to touchdown; stop the target moving (high).**
- Issue: footholds about the current base (3.1), recomputed every 10 ms and read every tick by the swing node (4.4); the foot is commanded to slide at the base speed during the hold.
- Why: the planned curve is not the flown curve, the published velocity is wrong, and touchdown with horizontal foot speed is a slip.
- Change: implement `02_foothold_planner.md` Step 1 with the schedule's touchdown time (and, for turning, the yaw prediction and $\boldsymbol\omega_{\mathrm{cmd}}\times\mathbf r$); with a constant command the nominal is then fixed in the world during a swing. In addition, latch $\mathbf p_{\mathrm{td}}$ in the swing node once $s$ passes a threshold (or at lift-off plus a bounded correction, like OCS2's `filterFoothold`, `ocs2_switched_model_interface/src/foot_planner/SwingTrajectoryPlanner.cpp:566`).
- Risk/effort: medium (core function plus tests). Verify: a core test that the nominal foothold of a swinging leg is constant under constant velocity; replay of a walking bag showing the foothold of each swing within one cell of its lift-off value.

**A4. Move the per-leg swing state machine and the stickiness reset into the cores (medium).**
- Issue: lift-off/touchdown latching, planted positions and target selection live in `SwingLegControllerNode::controlTimerCallback` (`SwingLegControllerNode.cpp:290-331`); the stance reset of `previousSelections` lives in `FootholdPlanner::planningTimerCallback` (`FootholdPlanner.cpp:346-358`). No test covers either, and the project keeps such logic in the ROS-free core, with the nodes only converting, calling and publishing.
- Why: this is where the bugs of 4.1 and 4.4 sit; it is also what has to move if swing generation moves into the MPC (section 7).
- Change: a ROS-free `SwingLegPlanner::update( t, schedule, footholds, basePose, measuredJoints )` returning per-leg segments and targets; take $t_{\mathrm{lo}}$ from the schedule's event time instead of the detecting tick (`:305`).
- Risk/effort: low to medium. Verify: gtests for lift-off, touchdown, first swing and a schedule gap.

**A5. Use the terrain the map already provides (medium).**
- Issue: only elevation, variance and traversability are read (`FootholdPlanner.cpp:236`); no hard feasibility, no normal; the apex function is unused (4.3).
- Change: read `normal_*`, `step`, `slope`, `validity` (`go2.yaml:24`); add the variance, step and reach thresholds of 3.3 as hard filters; publish the normal with each foothold (A1) and a validity flag instead of a silent fallback; compute the apex per swing with `computeSwingApexHeight` in the foothold planner (which has the map) and publish it with the segment.
- Risk/effort: medium (tuning on the multi-terrain world). Verify: selector tests with a steep cell and an unobserved cell; a headless replay on `go2_multi_terrain.sdf`.

**A6. Check the odometry twist frame (medium).**
- Issue: `convertOdometryMessageToBaseState` assumes a base-frame twist (`MessageConversions.cpp:73-76`).
- Change: a `twist_frame` parameter (or a check of `child_frame_id` plus the estimator's setting) used by the conversion.
- Risk/effort: low. Verify: converter test for both frames.

**A7. Smoother vertical profile and published derivatives (low).**
- Issue: about 39 m/s² commanded at lift-off (4.2); $\mathbf v$, $\mathbf a$ computed and dropped.
- Change: the reference's two Hermite cubics (or a quintic with zero end accelerations, `alternatives/03_swing_curves.md`), with OCS2's lift-off and touchdown velocities; add a finite-difference test of `computeFootReference`.
- Verify: the new test; peak acceleration from the curve.

**A8. Small robustness items (low).**
- `computeContactsAt` and `computeNextTouchdownTime` silently extrapolate past `stamp + horizon`; return "unknown" instead (`GaitScheduleLookup.cpp:26-62`).
- State the boundary convention (new mode at $t_k$) in `GaitSchedule.msg`, or align with OCS2's earlier-mode rule (2.2).
- `convertFootholdsMessageToFootholds` indexes 12 values without checking the size (`MessageConversions.cpp:183-198`); the caller checks today (`SwingLegControllerNode.cpp:187-190`), the MPC's converter will not.
- The velocity filter uses the nominal period and survives input loss (3.2); reset it when the inputs return.
- Derive `nominal_foot_offsets` from the URDF (FK at the default posture) instead of a second copy in `geometry.yaml`.
- `GaitScheduler::scheduleTimerCallback` treats `tNow == 0` as "clock not started" (`GaitScheduler.cpp:99`); fine in sim, but a parameterless start with a zero clock is the only guard.

**A9. One launch for the three nodes (low; see section 7).**
- Issue: each launch file starts its own single-threaded `component_container` (`launch/swing_leg_controller.launch.py:25-29`, and the same block in the other two launch files), so running the package takes three commands.
- Change: one launch file that loads the three components into one `component_container_mt` with `extra_arguments=[{"use_intra_process_comms": True}]`, keeping the three per-node files for debugging.
- Verify: `ros2 component list` shows one container with three nodes; the topics are unchanged.

### (b) Diagram changes

**B1. Fix implementation-status colours (high).**
- Gait Scheduler: the general $\beta_i$, $\delta_i$ blocks are implemented for the trot only; say "trot only" in the labels or split. `Measured Contacts → Generate Contact Transitions` is drawn as a live input; mark the edge and data object proposed.
- Foothold Planner: "Select Foothold" shows a failure branch the code does not have (it falls back); "Lift Foothold to Terrain | normal $\mathbf n_{\mathrm{td}}$" is implemented for the height only; "Score Candidates" omits the stickiness and edge terms; "Check Observation" claims a variance threshold (cost only).
- Swing: "Fit Vertical Cubic Hermite" is coloured implemented but the code uses the bump; "Select Apex Height" (implemented) and "Estimate Terrain Clearance" (proposed) are one function, implemented and not wired; "Evaluate Swing References" produces $\mathbf v$, $\mathbf a$ that go nowhere.
- Verify: regenerate DATA_DICTIONARY and compare its status column with sections 2–4 above.

**B2. Draw what the code does (medium).**
- Add the IK stage: `Joint States` and `Robot Model` into "Solve Leg IK" → `/swing_leg_controller/joint_positions` (or drop the output if A1 replaces it); move the `Robot Model` edge from "Compute Raibert Footholds" to the swing planner.
- Foothold planner: a "Filter Base Velocity" block and the heading frame before Raibert; the staleness fallbacks (no command → stand, no map → flat).
- Swing: the hold fraction $\alpha$ in "Normalize Swing Phase", $s = \min(t - t_{\mathrm{lo}}, \alpha T)/(\alpha T)$; restore the older lift-off label (first swing measured foot, then the planted position).
- Make the change in `tools/diagram_gen/d_loco.py` and `d_detail.py`, not in the `.drawio` files.

**B3. Types and interfaces (low).**
- `Estimated Rigid-Body State`: `nav_msgs/msg/Odometry` on `/state_estimation/odom` (base-frame twist), not `ocs2::vector_t`.
- `Terrain Query`: `grid_map_msgs/msg/GridMap` on `/elevation_mapping_node/elevation_map_raw`, converted to `locomotion_reference::TerrainMap` (no normal today).
- `Swing References | std::array`: not published; either mark proposed or show the segment message of A1.
- `Desired Twist`: show that only $v_x$, $v_y$ are used, until A3 adds the yaw rate.

**B4. Resynchronize the copies and the data dictionary (medium).**
- Re-run the sync into `NMPC-WBC-legged-controller/docs/diagrams/` (it is three Diagrams commits behind) so the package documents embed the current figures; regenerate `DATA_DICTIONARY.md` (`sch` is implemented; subtitles are the old ones).
- `docs/DIAGRAM_CODE_ANNOTATIONS.md:43, 62, 106` still name the deleted package's types and functions (`SwingLegReferences`, `GaitParameters`, `LegPhase`, `selectFoothold`, `SwingLegNode.cpp`); refresh against `locomotion_reference`.

### (c) Equation-reference changes

**C1. Rewrite 08/I1 for `locomotion_reference` (high).**
- Issue: `implementation/01_swing_leg_controller.md` documents `swing_leg_controller/` (one `SwingLegNode`, static walk $T$ = 1.2 s, $\beta$ = 0.75, body frame, output `swing_joint_references`, selector unused, PD law untested). None of that exists now. The same stale summary is in `08_locomotion_reference/README.md:26-28, 52, 57, 62, 67, 77`, in `03_swing_trajectory.md:103, 107, 111, 115`, in `02_robot_model/implementation/01_swing_leg_kinematics.md`, in `06_terrain_processing/implementation/01_swing_leg_terrain_map.md` and in `Go2_Equation_Reference.tex`.
- Change: one implementation note per node (or one note with three steps) using sections 2–5 above as the "equations as computed", with working-tree line numbers once the restyle is committed. Keep the "Known issues" list (twist frame, moving target, no consumer; drop "two clocks", now solved).
- Verify: every cited line opens on the quoted code.

**C2. Foot frame versus contact point (high).**
- `02_foothold_planner.md` "Touchdown target" sets $z = h(\mathbf p_{\mathrm{sel}})$; for a sphere-centre foot frame it is $h + r_f$ (along the normal on slopes). State it there and in `03_swing_trajectory.md` (lift-off and touchdown heights), citing `02_robot_model/02:19, 24`.

**C3. Gait scheduler contract (medium).**
- `01_gait_scheduler.md`: define $t_{\mathrm{start}}$ (the code uses the clock epoch, which is what makes independent consumers agree), the boundary convention at an event time and its difference from OCS2's, and the required horizon (at least the MPC's window, $[t_0 - T_h, t_f + T_h]$ for OCS2).

**C4. Foothold planner as implemented and as intended (medium).**
- Step 2: say which feedforward is the target ($\mathbf v$ or $\mathbf v_{\mathrm{cmd}}$) and why (the code's static-walk evidence); show that Grandia's variant has no $\tfrac{T_{\mathrm{st}}}{2}\mathbf v$ term because the hip is predicted at mid-stance from the target trajectory (`ocs2_switched_model_interface/src/foot_planner/SwingTrajectoryPlanner.cpp:291-330`); add the yaw-rate term; add the heading frame and the velocity filter.
- Step 3: add the stickiness and edge terms to $C_i$ (with stickiness described as hysteresis), and decide between "report failure" and "fall back with a validity flag".
- Step 1: note that prediction to touchdown is also what keeps the swing target fixed (A3).

**C5. Swing trajectory: timing, representation, attribution (medium).**
- Document the hold fraction $\alpha$ as an implementation choice and distinguish it from OCS2's `swingTimeScale`.
- Specify the swing output for the MPC: parametric segments evaluated inside the reference manager, not sampled references or joint angles (matches `ChatGPT_overview.md:30` and 09/01:92).

**C6. A time-indexed contact plan (medium).**
- Adopt the recommendation already in `ChatGPT_overview.md:97` and `notes/diagram_recommendations.md:35`: several touchdowns per leg per horizon, each with time, position, normal and validity; define it in 08/02 "Out" and in 09/01 "In".

### (d) Package documentation

**D1. Wrong OCS2 attributions (medium).** `swing_time_fraction` is not "swingTimeFraction in OCS2's task.info" (`swing.yaml:9`, `SwingLegControllerNode.cpp:34`), and `velocity_filter_time` is not "velocityFilterTime in OCS2's task.info" (`footholds.yaml:25-26`, `FootholdPlanner.cpp:28`); neither key exists in the workspace's OCS2, legged_control or Go2 `task.info`. `README.md:246` repeats it. State them as this package's own parameters.

**D2. Foot-frame comment (high, with A2).** `FootholdPlanner.cpp:43`.

**D3. Output wiring (medium).** `docs/README.md:26` (`joint_positions → effort controller`) and `README.md:76` ("the order of `/effort_controller/commands`") invite feeding angles to a torque interface; `docs/notes/ros_topics.md:36-37, 40` lists consumers that do not subscribe.

**D4. Embedded diagrams (low).** The four `docs/*.md` embed the older NMPC diagram copy (with B4).

## Should locomotion_reference be separated into three nodes?

It already is: three composable components (`GaitScheduler`, `FootholdPlanner`, `SwingLegControllerNode`), each with a standalone executable and its own container (`launch/swing_leg_controller.launch.py:25-29`, and the same block in the other two launch files), over four ROS-free static libraries (`CMakeLists.txt:36-71`). The question is whether that split is right.

### What the evidence says

- **Rates and inputs differ.** The schedule is a pure function of time (no input); the foothold planner needs the 5 Hz, 25 600-cell map (8 m at 0.05 m) plus odometry and the command, at 100 Hz; the swing node needs joint states and runs at 200 Hz. Their failure modes differ too: a lost map degrades footholds to flat ground; lost joint states stop the swing output.
- **Consistency does not need one node.** Because the trot schedule is a deterministic function of absolute time and both consumers use the same lookup (better item 1), the planner and swing node agree on the contact state even if they hold different messages. The real consistency gap is between footholds and swing: the swing node reads the latest unstamped foothold (up to 10 ms old plus transport) with no way to know which touchdown it was planned for (section 6). That is an interface problem (A1), not a process-boundary problem.
- **Transport cost is negligible.** The messages are a few hundred bytes at 100–200 Hz; only the GridMap is large, and it goes into the foothold planner alone. Latency between processes was not measured here.
- **Testability is set by the cores, not the node count.** The cores are already ROS-free and tested; what is untested is the logic left in the node timers (A4), and that is the same in one node or three.
- **The diagrams and the project rules.** The diagram models one Locomotion Reference component with three subcomponents, and the project rule of one node per block of the data flow diagram supports three nodes at the subcomponent level.
- **The consumers.** The MPC needs the schedule over its whole window, footholds per touchdown, and swing references as functions of time over the horizon, evaluated many times per solve (`ConstraintsManager.hpp:180-186`, `OptimalControlProblem.hpp:188`). A topic carrying swing references sampled at the current time, or joint angles, is useless to it; the WBC takes its swing targets from the MPC plan (`WbcCost.hpp:28-29`).
- **How OCS2, legged_control and QRC do it.** In all three, the gait schedule (tiled from a template received over `*_mpc_mode_schedule`) and the swing planner live **inside** the MPC's reference manager (`legged_control/legged_interface/src/LeggedInterface.cpp:161`, `legged_controllers/src/LeggedController.cpp:216`; 08/I2). In OCS2's perceptive ANYmal, heuristic footholds (hip at mid-stance plus $\sqrt{h/g}(\mathbf v - \mathbf v_{\mathrm{des}})$), terrain selection and foothold filtering are also inside the swing planner, with the terrain arriving as a topic (`SwingTrajectoryPlanner.cpp:28, 291-330, 355, 566`). The swing planner is a library, not a node, because the solver queries it at arbitrary times.

### The options

| Option | Gains | Costs |
|---|---|---|
| (i) One node, one timer | One snapshot per step; one launch | Couples a 5 Hz map, a 100 Hz plan and a 200 Hz loop; one failure stops everything; contradicts §6.1 and the diagram |
| (ii) Three nodes, three containers (now) | Independent restart and debugging; matches the diagram | Three commands to run; three executors; unstamped hand-offs |
| (iii) Three nodes in one container, intra-process | Same structure as (ii), zero-copy hand-off, one command | Shared executor: needs `component_container_mt` so the map conversion does not delay the 200 Hz timer |
| (iv) Swing (and later footholds) inside the MPC | Swing references at any horizon time, one time base with the solver; the pattern OCS2/legged_control use | Couples the swing core to the MPC package; the joint-angle output goes away |

### Recommendation

Keep the three ROS-free cores as they are; do not merge into one node with one timer.

- **Now:** keep `gait_scheduler` and `foothold_planner` as separate composable nodes, and load all three into one `component_container_mt` with intra-process communication from one launch file (A9). This costs no code and gives one command, which fits the team's "one command starts everything" rule.
- **When `terrain_aware_legged_mpc` gets a real reference manager:** link `swing_leg_controller_core` (`SwingTrajectory`, and the state machine of A4) into it, as OCS2 and legged_control do, and retire the `swing_leg_controller` node unless a joint-level consumer (for example a joint-PD fallback in `execution_interface`) is actually adopted. Keep it meanwhile as a visualization and debugging node.
- **Keep `gait_scheduler` as the single owner of the schedule,** published over the MPC's window (A1). The MPC and the foothold planner both consume it, and future contact feedback or gait switching has one place to live. This matches the MPC pseudo-code (`MpcNode.cpp:66-68`); the `mpc_mode_schedule` template subscription (`MpcNode.cpp:31`) should then go, or the gait scheduler should publish a template instead (open question 1).
- **Keep `foothold_planner` separate** for now: it is the only stage with a heavy, slow, independently failing input (the map). Revisit once the MPC needs footholds for every touchdown in its horizon: either the planner predicts the base path itself (08/02 Step 1, duplicating the MPC's `buildBaseReferenceTrajectory`), or the selection moves into the MPC as a library with the map as a topic, as in OCS2's perceptive ANYmal.

What would change: one new launch file; the A1 message changes (stamped foothold plan, schedule horizon, swing segments); A4 so the swing logic is a core that the MPC can link; later, the swing node's removal and an `ocs2_*` dependency of the MPC on `locomotion_reference`'s swing core.

## Open questions for the owner

1. Does the team MPC consume our `GaitSchedule` (as its pseudo-code says) or an OCS2 gait template on `mpc_mode_schedule` (as its only subscription says)? This decides whether `gait_scheduler` publishes a horizon schedule or a template, and who tiles it.
2. Is there any intended consumer of `/swing_leg_controller/joint_positions`? If not, should the swing node stay only as a debugging tool until swing generation moves into the MPC?
3. Should the foothold planner keep falling back silently to the nominal foothold, or report failure as 08/02 says (with a validity flag in the new message)?
4. Which feedforward velocity is the target design for Raibert: measured (08/02) or commanded (code)? The code's evidence is from the static walk; does it hold for the trot?
5. Is `state_estimation` going to run with `twist_frame: world` (for OCS2's `FromOdomTopic`)? If so, A6 is needed before the two packages run together.
6. Which diagram copy is authoritative for the package documents, and should the NMPC sync be automatic?
7. Will the restyle be committed as is? C1's line numbers depend on it.

Not determined here: inter-process latency between the three nodes (no launch was run); whether the foothold planner's grid-map conversion measurably delays the swing timer in a shared single-threaded container; whether a tracked swing actually strikes 2 cm early in Gazebo (A2 is derived from the URDF, not observed).
