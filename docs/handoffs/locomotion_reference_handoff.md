# Handoff: `locomotion_reference` (gait schedule, footholds, swing references)

> **Status (2026-12-07):** resolved — historical teaching handoff; locomotion_reference implemented and tested.

Prepared 2026-12-05 for Aidan Carrier, to be read by ChatGPT ("Jarvis") and talked through by voice. ChatGPT cannot open the repository: everything needed is in this file. Source paths, repositories and branches are listed in the metadata section at the very bottom.

How to use this document:

- Existing names (functions, classes, files, parameters, topics) are written in `code font` and marked **existing**. Ideas that are not in the code are marked **proposed**. Nothing proposed exists yet.
- Equations are quoted as the C++ computes them (checked against the `.cpp` files, not only the documents). Where the code, the package documents, the equation reference or the diagrams disagree, both versions are shown and the disagreement is marked **Inconsistency**.
- Units: SI throughout (m, s, rad, m/s, m/s², rad/s). Time is ROS time in seconds (simulation time when `use_sim_time` is true).
- The goal of the conversation: understand how the equations fit together, review names, groupings and the file split, rename as wanted, and decide design, math and pseudocode before (re)writing code under the team's engineering workflow (diagram, then equations, then pseudocode, then stubs, then review, then implementation, then a hand-checkable test).

---

## 1. Purpose and scope

`locomotion_reference` turns a commanded base velocity into the plan for the feet of a Unitree Go2 quadruped:

1. **When** each foot is on the ground: a trot contact schedule (`gait_scheduler` node).
2. **Where** each foot lands next: a Raibert foothold moved onto the cheapest nearby elevation-map cell, with its height and terrain surface normal (`foothold_planner` node).
3. **How** each swing foot gets there: a swing curve from lift-off to the foothold, converted into 12 joint-angle references by inverse kinematics (`swing_leg_controller` node).

Author: Matt Geisel (original author and maintainer, GitHub `geisel-m`); Aidan Carrier contributed the restyle, the foot height offset and the documentation. Unlike the team MPC and WBC packages (stubs with pseudocode only), this package is **implemented, built and unit tested**.

### 1.1 Status table

| Item | Status |
|---|---|
| Trot schedule (period 0.6 s, duty 0.5, FL+RR then FR+RL), published 100 Hz | Implemented, wired, tested |
| Shared schedule queries (contacts at a time, next touchdown, stance duration) | Implemented, wired, tested |
| Raibert nominal foothold in the level heading frame, filtered velocity feedback | Implemented, wired, tested |
| Terrain map (bilinear height, variance, traversability, height spread) | Implemented, wired, tested |
| Terrain-aware foothold selection (5-term cost, stickiness, fallback) | Implemented, wired, tested |
| Foot height offset 0.02 m (foot sphere radius), measured in Gazebo | Implemented, wired (Dec 5) |
| **Terrain surface normal** at the chosen foothold (central differences), published in `FootholdPlan` with a validity flag | Implemented and tested in the core today (Matt, commit `0a636bf`, merged in `41ad5cb`, Dec 5); see the build blocker below |
| Swing curve (smoothstep blend plus quartic bump), timing with hold fraction 0.85 | Implemented, wired, tested (positions only) |
| Pinocchio damped least squares IK to 12 joint angles | Implemented, wired, tested |
| Terrain-aware swing apex height `computeSwingApexHeight` | Implemented and tested, **not called by any node** |
| `TerrainMap::computeMaximumElevationAlongSegment` | Implemented and tested, **not called by any node** |
| Analytic leg kinematics `LegKinematics`, `buildJointReference` (joint velocity and acceleration references) | Implemented and tested, **not called by any node** |
| Swing leg control laws `PdSwingLegController`, `CustomSwingLegController`, `buildSwingLegController` | Implemented and tested, **not called by any node** |
| Gaits other than the trot, contact feedback, hip prediction to touchdown, hard feasibility, plane-fit normals, contact frames | Proposed only |

### 1.2 Tests

Seven gtest suites on the ROS-free cores (no test starts a node). Count of `TEST(...)` cases in the source today, after the surface normal commit: **50**.

| Suite (`ament_add_gtest` name) | File | Cases |
|---|---|---|
| `test_gait_schedule` | `test/TestGaitSchedule.cpp` | 7 |
| `test_terrain_map` | `test/foothold_planner/TestTerrainMap.cpp` | 12 (3 new: normal flat, normal on a plane, normal unknown) |
| `test_raibert_heuristics` | `test/foothold_planner/TestRaibertHeuristics.cpp` | 5 (includes 2 `FrameTransforms` cases) |
| `test_foothold_selector` | `test/foothold_planner/TestFootholdSelector.cpp` | 13 (8 selector incl. new sloped-normal case, 5 apex height) |
| `test_swing_trajectory` | `test/swing_leg_controller/TestSwingTrajectory.cpp` | 4 |
| `test_leg_kinematics` | `test/swing_leg_controller/TestLegKinematics.cpp` | 7 (5 kinematics, 2 control law) |
| `test_robot_kinematics` | `test/swing_leg_controller/TestRobotKinematics.cpp` | 2 (Pinocchio vs analytic leg) |

The last recorded full run (code review, before the normal commit) was 46 gtests passing, 101 colcon tests in total, 0 failures, 37 skipped (cppcheck). uncrustify and cpplint are disabled because they reject the package's layout.

**Build blocker (Inconsistency, found while writing this handoff).** The surface normal commit makes `FootholdPlanner.hpp` and `MessageConversions.hpp` include `traversability_aware_legged_interfaces/msg/foothold_plan.hpp` and use `msg::FootholdPlan` and `msg::Foothold`. Neither `FootholdPlan.msg` nor `Foothold.msg` exists in `interfaces/traversability_aware_legged_interfaces/msg/` (only `GaitSchedule.msg` and `RigidBodyState.msg`), and the interface `CMakeLists.txt` lists only those two. They are not in git history or in the install space either. The package therefore cannot build at `41ad5cb` until the two message files are added (probably left uncommitted on Matt's machine). The documents still claim "all seven gtest suites pass", which was true before the commit. The expected message layout, inferred from the code, is in section 6.3.

---

## 2. Where it sits in the pipeline

### 2.1 Data flow

```mermaid
flowchart LR
    TF[trajectory_follower<br/>or keyboard] -->|/cmd_vel<br/>geometry_msgs/Twist| FP
    SE[odometry source<br/>state_estimation or OCS2 KF] -->|/state_estimation/odom<br/>nav_msgs/Odometry| FP
    SE -->|odom| SW
    EM[elevation_mapping_cupy] -->|/elevation_mapping_node/elevation_map_raw<br/>grid_map_msgs/GridMap, 5 Hz| FP
    JS[Gazebo / robot] -->|/joint_states<br/>sensor_msgs/JointState| SW
    GY[gait.yaml] --> GS
    GS[gait_scheduler<br/>100 Hz] -->|/gait_scheduler/gait_schedule<br/>GaitSchedule| FP
    GS -->|gait_schedule| SW
    GS -.->|planned, not subscribed| MPC
    FP[foothold_planner<br/>100 Hz] -->|/foothold_planner/footholds<br/>Float64MultiArray| SW
    FP -->|/foothold_planner/foothold_plan<br/>FootholdPlan: position, normal, is_valid| X1((no subscriber))
    FP -.->|planned| MPC[terrain_aware_legged_mpc<br/>stub]
    SW[swing_leg_controller<br/>200 Hz] -->|/swing_leg_controller/joint_positions<br/>Float64MultiArray, 12 rad| X2((no subscriber))
    MPC -.->|mpc_policy| WBC[terrain_aware_legged_wbc<br/>stub]
```

Today nothing outside the package consumes any output. The robot in simulation is driven by legubiao's OCS2 controller (`ocs2_quadruped_controller` in `quadruped_ros2_control`), which plans its own gait, footholds (implicitly) and swing on flat ground. So "seen walking" does not test this package's footholds or swing references.

### 2.2 Topics

All topics are relative (a launch `namespace` moves them). Reliable QoS everywhere.

| Topic (default) | Type | Publisher → subscribers | Rate | Depth | Content |
|---|---|---|---|---|---|
| `/gait_scheduler/gait_schedule` | `traversability_aware_legged_interfaces/GaitSchedule` | `gait_scheduler` → `foothold_planner`, `swing_leg_controller` | 100 Hz (`publish_period` 0.01 s) | 1 | Event times and 4-bit contact masks over one period from now |
| `/foothold_planner/footholds` | `std_msgs/Float64MultiArray` | `foothold_planner` → `swing_leg_controller` | 100 Hz (`planning_period` 0.01 s) | 1 | 12 values: $[x, y, z]$ per leg FL FR RL RR, odom frame, m. No header |
| `/foothold_planner/foothold_plan` | `traversability_aware_legged_interfaces/FootholdPlan` (**message file missing**, §1.2) | `foothold_planner` → none | 100 Hz | 1 | Header (stamp = planning time, frame = odometry frame or `odom`), per leg position, unit normal, `is_valid` |
| `/swing_leg_controller/joint_positions` | `std_msgs/Float64MultiArray` | `swing_leg_controller` → none | 200 Hz (`control_period` 0.005 s) | 1 | 12 joint angles, rad, `joint_names` order (FL FR RL RR; hip thigh calf) |
| `/state_estimation/odom` (`odometry_topic`) | `nav_msgs/Odometry` | state estimator → `foothold_planner`, `swing_leg_controller` | about 1 kHz (team EKF); tests used OCS2's `/odom` | 1 | Pose in odom; **twist in the base frame** (assumed) |
| `/cmd_vel` (`cmd_vel_topic`) | `geometry_msgs/Twist` | follower or keyboard → `foothold_planner` | event | 10 | Commanded body twist; only $v_x, v_y$ used |
| `/elevation_mapping_node/elevation_map_raw` (`terrain_topic`) | `grid_map_msgs/GridMap` | `elevation_mapping_cupy` → `foothold_planner` | 5 Hz | 1 | Layers read: `elevation` (required), `variance`, `traversability` (optional); 8 m × 8 m at 0.05 m, odom frame |
| `/joint_states` | `sensor_msgs/JointState` | sim or robot → `swing_leg_controller` | sim rate | 10 | Matched by name; only complete 12-joint messages count |

Staleness rules (existing):

- `foothold_planner` publishes nothing if the schedule or odometry is older than `input_timeout` (0.1 s). A `cmd_vel` older than `cmd_vel_timeout` (0.5 s) means "stand still" ($\mathbf v_{\mathrm{cmd}} = \mathbf 0$). A map older than `terrain_timeout` (2.0 s) is replaced by an empty map (flat-ground fallback).
- `swing_leg_controller` publishes nothing if any of its four inputs is older than `input_timeout` (0.1 s).
- Age is measured on the node clock from the arrival time of the message, not from its header stamp.

### 2.3 Frames

| Symbol | Frame | Definition and use |
|---|---|---|
| $W$ | odom (world) | Fixed, $z$ up. Frame of `state_estimation/odom` pose, the elevation map, the footholds, the swing targets, the planted feet. The code calls it "world" and "odom" interchangeably. |
| $B$ | base | Go2 trunk (URDF root link `base`). Odometry twist, `cmd_vel`, hip offsets, IK targets (Pinocchio fixed-base model). |
| $H$ | heading | Origin at the base, rotated from $W$ by the base yaw $\psi$ only (roll and pitch removed). The Raibert foothold is computed here so body roll or pitch does not tilt footholds into the ground. |
| foot frame | `FL_foot` … `RR_foot` | URDF frames at the **centre** of each foot's 0.02 m collision sphere, 0.213 m below the calf joint. Footholds and swing targets are foot-frame positions, so they sit $r_f = 0.02$ m above the ground contact point. |

Leg order everywhere: FL = 0, FR = 1, RL = 2, RR = 3 (`enum class Leg`). Contact mask bit order: bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. The mask value equals the OCS2 mode number $8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}$.

The node requires the elevation map and the odometry to be in the same frame; it warns once if the `frame_id` strings differ and otherwise proceeds. Same name is necessary, not sufficient: the map's odom→base TF and the odometry topic must come from the same estimator.

---

## 3. Architecture

### 3.1 Three nodes over four ROS-free core libraries

```mermaid
flowchart TB
    subgraph ROS layer [ROS layer: include/locomotion_reference/nodes, src/nodes]
        GSN[GaitScheduler<br/>gait_scheduler_component]
        FPN[FootholdPlanner<br/>foothold_planner_component]
        SWN[SwingLegControllerNode<br/>swing_leg_controller_component]
        MC[MessageConversions<br/>message_conversions static lib]
    end
    subgraph Cores [ROS-free cores, Eigen only except Pinocchio]
        LRC[locomotion_reference_core<br/>FrameTransforms, GaitScheduleLookup]
        GSC[gait_scheduler_core<br/>TrotGait]
        FPC[foothold_planner_core<br/>RaibertHeuristics, TerrainMap, FootholdSelector]
        SWC[swing_leg_controller_core<br/>SwingTrajectory, RobotKinematics, LegKinematics, SwingLegController]
    end
    GSN --> GSC --> LRC
    FPN --> FPC --> LRC
    SWN --> SWC --> LRC
    GSN & FPN & SWN --> MC
    MC --> FPC & SWC
```

- Each node is a composable component (`rclcpp_components`) with a standalone executable of the same name. Each launch file starts one node in its own single-threaded `component_container`. Running the package takes three commands today.
- Pattern in every node: subscription callbacks only convert the message to a core type and store it with its arrival time; one timer does all the work and publishes.
- Header-only shared files: `Constants.hpp` (`NUM_LEGS` = 4, `GRAVITY` = 9.81 m/s², `TROT_FL_RR_CONTACTS` = 0b1001, `TROT_FR_RL_CONTACTS` = 0b0110), `Types.hpp` (structs below).

### 3.2 File split

```text
locomotion_reference/
├── config/      gait.yaml, footholds.yaml, swing.yaml, geometry.yaml (shared, key "/**")
├── launch/      gait_scheduler.launch.py, foothold_planner.launch.py, swing_leg_controller.launch.py
├── include/locomotion_reference/
│   ├── Constants.hpp, Types.hpp, FrameTransforms.hpp, GaitScheduleLookup.hpp
│   ├── gait_scheduler/        TrotGait.hpp
│   ├── foothold_planner/      RaibertHeuristics.hpp, TerrainMap.hpp, FootholdSelector.hpp
│   ├── swing_leg_controller/  SwingTrajectory.hpp, RobotKinematics.hpp, LegKinematics.hpp, SwingLegController.hpp
│   └── nodes/                 GaitScheduler.hpp, FootholdPlanner.hpp, SwingLegControllerNode.hpp, MessageConversions.hpp
├── src/  (same layout, one .cpp per .hpp)
├── pseudocode/  one companion .md per source file (equation, variables, embedded code)
├── docs/        component docs, review, tests, proposals, known issue
└── test/        7 gtest files
```

Grouping oddities worth a decision (see §9): `computeSwingApexHeight` (a swing function) lives in `FootholdSelector.hpp`; `computeFilteredBaseVelocity` lives in `RaibertHeuristics.hpp`; `FootReference` lives in `SwingTrajectory.hpp` and `LegKinematics.hpp` includes it; the node class for the swing is named `SwingLegControllerNode` while the other two nodes are `GaitScheduler` and `FootholdPlanner` (no `Node` suffix), because `SwingLegController` is taken by the control-law base class.

### 3.3 Core types (`Types.hpp`, existing)

| Struct | Fields | Frame and units |
|---|---|---|
| `BaseState` | `p` (Vector3d), `q` (Quaterniond), `v` (Vector3d), `w` (Vector3d) | All world (odom): m, unit quaternion, m/s, rad/s |
| `Twist` | `v`, `w` | Body frame: m/s, rad/s |
| `Leg` (enum class) | `FrontLeft, FrontRight, RearLeft, RearRight` | 0..3 |
| `ContactSchedule` | `horizon` (double), `eventTimes` (vector<double>), `contacts` (vector<uint8_t>) | s, ROS time; masks; `contacts[k]` holds from `eventTimes[k]` to `eventTimes[k+1]`, last until `eventTimes[0] + horizon` |

### 3.4 Per-header function tables (all existing)

**`FrameTransforms.hpp`** (`locomotion_reference_core`)

| Function | Signature | Purpose | Equation |
|---|---|---|---|
| `computeHeadingOrientation` | `Quaterniond (const Quaterniond & orientation)` | Yaw-only orientation | $\psi = \operatorname{atan2}(R_{10}, R_{00})$, return $\mathbf R_z(\psi)$ |
| `computeWorldPosition` | `Vector3d (const Vector3d & framePosition, const Quaterniond & frameOrientation, const Vector3d & positionInFrame)` | Frame point to world | ${}^W\mathbf p = \mathbf p_F + \mathbf R_{WF}\,{}^F\mathbf p$ |
| `computeFramePosition` | `Vector3d (const Vector3d & framePosition, const Quaterniond & frameOrientation, const Vector3d & worldPosition)` | World point to frame | ${}^F\mathbf p = \mathbf R_{WF}^\top({}^W\mathbf p - \mathbf p_F)$ |

**`GaitScheduleLookup.hpp`** (`locomotion_reference_core`; shared by both consumers so they agree on stance)

| Function | Signature | Purpose | Equation |
|---|---|---|---|
| `isLegInStance` | `bool (uint8_t contacts, int leg)` | Read one leg's bit | $c_i = (\mathrm{mask} \gg (3 - i))\ \&\ 1$ |
| `computeContactsAt` | `uint8_t (const ContactSchedule & schedule, double t)` | Mask in force at $t$ | $k^* = \max\{k : t_k \le t\}$ (0 if $t < t_1$); return $m_{k^*}$ |
| `computeNextTouchdownTime` | `std::optional<double> (const ContactSchedule & schedule, int leg, double t)` | Next stance start of a leg | first $t_k > t$ with $c_i(m_k) = 1$, else none |
| `computeStanceDuration` | `double (const ContactSchedule & schedule)` | Trot stance length | $T_{\mathrm{st}} = t_2 - t_1$ if $\ge 3$ events, else $T_{\mathrm{hor}}/2$ |

**`gait_scheduler/TrotGait.hpp`** (`gait_scheduler_core`)

| Function / constant | Signature | Purpose | Equation |
|---|---|---|---|
| `TROT_PARAMETER_TOLERANCE` | `constexpr double = 1e-9` | Tolerance for the trot check | |
| `PHASE_BOUNDARY_EPSILON` | `constexpr double = 1e-9` | A time on a boundary counts as the new phase | |
| `isTrotGait` | `bool (double dutyFactor, const std::vector<double> & phaseOffsets)` | Refuse non-trot parameters | $|\beta - 0.5| < 10^{-9}$ and $|\delta_i - \delta^{\mathrm{trot}}_i| < 10^{-9}$, $\boldsymbol\delta^{\mathrm{trot}} = (0, 0.5, 0.5, 0)$ |
| `computeTrotPhaseIndex` | `long long (double t, double halfPeriod)` | Half-period index | $k = \lfloor t/(T/2) + \epsilon\rfloor$ |
| `buildTrotSchedule` | `ContactSchedule (double t, double period)` | Schedule over one period from $t$ | §4.1 |

**`foothold_planner/RaibertHeuristics.hpp`** (`foothold_planner_core`)

| Function / type | Signature | Purpose | Equation |
|---|---|---|---|
| `RaibertParameters` | `hipOffsets` (array of 4 Vector2d, m, body/heading frame), `nominalHeight` (m) | Geometry | |
| `RaibertHeuristics` (class) | ctor `(const RaibertParameters &)` | Holds parameters | |
| `RaibertHeuristics::computeNominalFootholds` | `std::array<Vector3d,4> (const Twist & targetTwist, const BaseState & state, double stanceDuration) const` | Nominal foothold per leg in the frame of `state.q` | §4.2 eq. (R) |
| `computeFilteredBaseVelocity` | `Vector3d (const Vector3d & filteredVelocity, const Vector3d & baseVelocity, double period, double timeConstant)` | One low-pass step on horizontal velocity | §4.2 eq. (F) |

**`foothold_planner/TerrainMap.hpp`** (`foothold_planner_core`; class `TerrainMap`, ROS-free height map in odom)

| Method | Signature | Purpose | Equation |
|---|---|---|---|
| ctor (empty) | `TerrainMap()` | Empty map; every query returns none | |
| ctor | `(const Vector2d & origin, double resolution, const MatrixXf & elevation, const MatrixXf & variance, const MatrixXf & traversability)` | Build from layers (NaN = unknown; variance/traversability may be 0×0) | |
| `isEmpty` | `bool () const` | No elevation cells | |
| `isInside` | `bool (const Vector2d & position) const` | Within half a cell of the outer centres | $-\tfrac12 \le u \le N_r - \tfrac12$, same for $v$ |
| `computeElevation` | `std::optional<double> (const Vector2d &) const` | Height at a point | bilinear, else nearest valid of 3×3 (§4.3) |
| `getVariance` | `std::optional<double> (const Vector2d &) const` | Variance of containing cell | $\sigma^2_{\mathrm{round}(u),\mathrm{round}(v)}$ |
| `getTraversability` | `std::optional<double> (const Vector2d &) const` | Traversability of containing cell | $\tau_{\mathrm{round}(u),\mathrm{round}(v)}$ |
| `computeElevationSpread` | `std::optional<double> (const Vector2d & position, double radius) const` | Max minus min height within radius | §4.3 |
| `computeMaximumElevationAlongSegment` | `std::optional<double> (const Vector2d & start, const Vector2d & end) const` | Highest point on a segment (unused) | §4.3 |
| `computeSurfaceNormal` | `std::optional<Vector3d> (const Vector2d &) const` | **New**: unit terrain normal | §4.3 eq. (N) |
| `getResolution`, `getOrigin`, `getRows`, `getColumns` | getters | | |

**`foothold_planner/FootholdSelector.hpp`** (`foothold_planner_core`)

| Function / type | Signature | Purpose | Equation |
|---|---|---|---|
| `FootholdSelectorParameters` | `searchRadius` 0.10 m, `distanceWeight` 100 /m², `stickinessWeight` 50 /m², `edgeRadius` 0.05 m, `edgeSpreadThreshold` 0.015 m, `edgeWeight` 20 /m, `traversabilityWeight` 1, `varianceWeight` 100 /m², `footHeightOffset` (struct default 0.0; YAML 0.02 m) | Tuning | |
| `FootholdResult` | `position` (Vector3d, odom, m), `normal` (Vector3d, unit, odom; **new**), `isFromMap` (bool), `cost` (double) | Output per leg | |
| `FootholdSelector::solveFoothold` | `FootholdResult (const Vector2d & nominal, const TerrainMap & terrain, const std::optional<Vector2d> & previousSelection, double fallbackHeight) const` | Candidate search, height, normal | §4.4 |
| `computeSwingApexHeight` | `double (const TerrainMap &, const Vector3d & start, const Vector3d & end, double minimumSwingHeight, double maximumSwingHeight, double clearance, double footHeightOffset)` | Smallest bump height clearing the terrain (unused) | §4.5 eq. (A) |

**`swing_leg_controller/SwingTrajectory.hpp`** (`swing_leg_controller_core`)

| Function / type | Signature | Purpose | Equation |
|---|---|---|---|
| `FootReference` | `position` (m), `velocity` (m/s), `acceleration` (m/s², default 0) | Desired foot motion, frame of the inputs | |
| `SwingTrajectory` (class) | ctor `(double swingHeight)` | Holds $h$ | |
| `SwingTrajectory::computeFootReference` (2 overloads) | `FootReference (const Vector3d & startPosition, const Vector3d & endPosition, double swingTime, double swingDuration[, double swingHeight]) const` | Curve and derivatives | §4.5 eq. (S) |
| `computeSwingDuration` | `double (double liftOffTime, double touchdownTime, double swingTimeFraction, double minimumDuration)` | Trajectory length | $T_{\mathrm{sw}} = \max(\alpha(t_{\mathrm{td}} - t_{\mathrm{lo}}), \Delta t)$ |
| `computeSwingTime` | `double (double t, double liftOffTime, double swingDuration)` | Clamped time since lift-off | $t_{\mathrm{sw}} = \min(t - t_{\mathrm{lo}}, T_{\mathrm{sw}})$ |

**`swing_leg_controller/RobotKinematics.hpp`** (`swing_leg_controller_core`, Pinocchio)

| Function / type | Signature | Purpose | Equation |
|---|---|---|---|
| `NUM_JOINTS` = 12, `JointVector` = `Matrix<double,12,1>` | | Joint order of `joint_names` | |
| `InverseKinematicsSettings` | `maximumIterations` 20, `tolerance` 1e-5 m, `damping` 1e-3 m | | |
| `RobotKinematics` ctor | `(const std::string & urdfPath, const std::array<std::string,12> & jointNames, const std::array<std::string,4> & footFrames, const InverseKinematicsSettings &)` | Fixed-base model, name→index maps; throws if a name is missing | |
| `computeFootPosition` | `Vector3d (int leg, const JointVector & jointPositions) const` | FK, base frame | ${}^B\mathbf p_i = \mathrm{FK}_i(\mathbf q)$ |
| `solveInverseKinematics` | `Vector3d (int leg, const Vector3d & footPosition, const JointVector & seed, double * residual = nullptr) const` | DLS IK with joint-limit clamp | §4.6 eq. (IK) |
| `convertJointVectorToPinocchioConfiguration` (private) | `VectorXd (const JointVector &) const` | Reorder to Pinocchio | |

**`swing_leg_controller/LegKinematics.hpp`** (`swing_leg_controller_core`, analytic, unused by nodes)

| Function / type | Signature | Purpose | Equation |
|---|---|---|---|
| `LegGeometry` | `hipPosition`, `thighOffset` (Vector3d, m), `thighLength`, `calfLength` (m) | One leg | |
| `JointReference` | `positions`, `velocities`, `accelerations` (Vector3d) | Desired joint motion of one leg | |
| `JointState` | `positions`, `velocities` | Measured joint motion of one leg | |
| `LegKinematics::computeFootPosition` | `Vector3d (const Vector3d & jointPositions) const` | Analytic FK, body frame | §4.6 eq. (FK) |
| `LegKinematics::computeFootJacobian` | `Matrix3d (const Vector3d &) const` | Geometric Jacobian | §4.6 |
| `LegKinematics::computeFootBiasAcceleration` | `Vector3d (const Vector3d & q, const Vector3d & qdot) const` | $\dot{\mathbf J}\dot{\mathbf q}$ by second difference | §4.6 |
| `LegKinematics::solveInverseKinematics` | `Vector3d (const Vector3d & footPosition, const Vector3d & jointSeed) const` | DLS IK, hardcoded 20 iterations, 1e-6 m, 1e-3 damping | §4.6 |
| `buildJointReference` | `JointReference (const LegKinematics &, const FootReference &, const BaseState &, const Vector3d & jointSeed)` | Foot reference (world) to joint position/velocity/acceleration | §4.6 eq. (JR) |

**`swing_leg_controller/SwingLegController.hpp`** (unused by nodes)

| Function / type | Signature | Purpose | Equation |
|---|---|---|---|
| `SwingLegGains` | `kp` (1/s²), `kd` (1/s) | | |
| `SwingLegController` (abstract) | `virtual Vector3d computeJointAcceleration(const JointReference & desired, const JointState & measured) const = 0` | Interface for a swing law | |
| `PdSwingLegController` | ctor `(const SwingLegGains &)` | PD with feedforward | §4.6 eq. (PD) |
| `CustomSwingLegController` | ctor `(const SwingLegGains &)` | Placeholder, identical to PD | |
| `buildSwingLegController` | `std::unique_ptr<SwingLegController> (const std::string & name, const SwingLegGains &)` | `"custom"` → custom, anything else → PD | |

**`nodes/MessageConversions.hpp`** (`message_conversions`; the only place message types meet core types)

| Function | Signature | Purpose |
|---|---|---|
| `convertGaitScheduleMessageToContactSchedule` | `ContactSchedule (const msg::GaitSchedule &)` | Copy fields |
| `convertContactScheduleToGaitScheduleMessage` | `msg::GaitSchedule (const ContactSchedule &, const builtin_interfaces::msg::Time & stamp)` | Copy fields, set stamp, empty frame_id |
| `convertOdometryMessageToBaseState` | `BaseState (const nav_msgs::msg::Odometry &)` | $\mathbf v_W = \mathbf R_{WB}\,{}^B\mathbf v$, $\boldsymbol\omega_W = \mathbf R_{WB}\,{}^B\boldsymbol\omega$ (assumes base-frame twist) |
| `convertTwistMessageToTwist` | `Twist (const geometry_msgs::msg::Twist &)` | Copy |
| `convertGridMapToTerrainMap` | `TerrainMap (const grid_map::GridMap &)` | Undo grid_map's circular buffer and max-corner indexing (§4.3) |
| `convertFootholdsToFootholdsMessage` | `std_msgs::msg::Float64MultiArray (const std::array<FootholdResult,4> &)` | 12 values, layout `legs` 4 (stride 12) × `xyz` 3 (stride 3) |
| `convertFootholdsToFootholdPlanMessage` | `msg::FootholdPlan (const std::array<FootholdResult,4> &, const builtin_interfaces::msg::Time & stamp, const std::string & frameId)` | **New**: position, normal, `is_valid = isFromMap` per leg |
| `convertFootholdsMessageToFootholds` | `std::array<Vector3d,4> (const Float64MultiArray &)` | Inverse; no size check (caller checks) |
| `convertJointStateMessageToJointVector` | `std::optional<JointVector> (const sensor_msgs::msg::JointState &, const std::array<std::string,12> & jointNames)` | Match by name; none unless all 12 found |
| `convertJointVectorToJointPositionsMessage` | `Float64MultiArray (const JointVector &)` | Layout `joints` 12 |

**Node classes** (`nodes/*.hpp`)

| Class | Public | Callbacks (existing names) | Other private |
|---|---|---|---|
| `GaitScheduler` | ctor `(const rclcpp::NodeOptions &)`; throws on `gait.period <= 0` or non-trot | `scheduleTimerCallback()` | members `period`, `dutyFactor`, `phi`, `publishPeriod` |
| `FootholdPlanner` | ctor; throws if a `geometry.nominal_foot_offsets.*` entry is not `[x, y]` | `gaitScheduleCallback`, `odometryCallback`, `cmdVelCallback`, `terrainCallback`, `planningTimerCallback` | `computeAge(const rclcpp::Time & arrival)`; state `filteredBaseVelocity`, `previousSelections[4]`, `latestFootholds[4]`, `terrain`, `emptyTerrain`, `odometryFrameId`, `hasWarnedTerrainFrame` |
| `SwingLegControllerNode` | ctor; throws if `joint_names` ≠ 12, `foot_frames` ≠ 4, or a name is not in the URDF | `gaitScheduleCallback`, `footholdsCallback`, `odometryCallback`, `jointStatesCallback`, `controlTimerCallback` | `computeAge`; per-leg state `isSwinging[4]`, `liftOffTimes[4]`, `liftOffPositions[4]`, `lastSwingTargets[4]`, `plantedPositions[4]` (optional) |

### 3.5 Naming conventions in use

From the team code format (`code_format.md` §2), C++ camelCase of these prefixes:

| Prefix | Meaning in the standard | Used in this package |
|---|---|---|
| `compute` | One mathematical calculation returning a value | `computeHeadingOrientation`, `computeWorldPosition`, `computeFramePosition`, `computeTrotPhaseIndex`, `computeContactsAt`, `computeNextTouchdownTime`, `computeStanceDuration`, `computeNominalFootholds`, `computeFilteredBaseVelocity`, `computeElevation`, `computeElevationSpread`, `computeMaximumElevationAlongSegment`, `computeSurfaceNormal`, `computeSwingApexHeight`, `computeFootReference`, `computeSwingDuration`, `computeSwingTime`, `computeFootPosition`, `computeFootJacobian`, `computeFootBiasAcceleration`, `computeJointAcceleration`, `computeAge` |
| `get` | Extraction without calculation | `getVariance`, `getTraversability`, `getResolution`, `getOrigin`, `getRows`, `getColumns` |
| `convert` | Same data, other type; `convertXToY` | all of `MessageConversions`, `convertJointVectorToPinocchioConfiguration` |
| `build` | Construct a new structure by composing calls | `buildTrotSchedule`, `buildJointReference`, `buildSwingLegController` |
| `solve` | Run a solver or search to completion | `solveFoothold`, `solveInverseKinematics` |
| `is` | Boolean predicate | `isTrotGait`, `isLegInStance`, `isEmpty`, `isInside` |
| `update`, `apply` | Recursive state update; apply an operation | not used |
| `*Callback` | Subscription and timer handlers, named after the topic or timer | `gaitScheduleCallback`, `odometryCallback`, `cmdVelCallback`, `terrainCallback`, `footholdsCallback`, `jointStatesCallback`, `scheduleTimerCallback`, `planningTimerCallback`, `controlTimerCallback` |

Candidates a renaming pass may want to look at (decisions, not errors): `computeFilteredBaseVelocity` is a recursive filter step, which the standard calls `update` (`updateFilteredBaseVelocity`); `computeContactsAt` and `computeNextTouchdownTime` are lookups rather than calculations; `computeNominalFootholds` composes several calculations (the standard asks for one calculation per building block); `terrainCallback` is named after the role, not the topic (`elevationMapCallback`); `latestOdometry` holds a `BaseState`. The standard also says existing identifiers are only renamed by the owner, so every rename is Aidan's call.

### 3.6 Parameters (existing YAML)

| File | Parameter | Value | Unit | Notes |
|---|---|---|---|---|
| `gait.yaml` | `gait.period` | 0.6 | s | $T$ |
| | `gait.duty_factor` | 0.5 | – | only 0.5 accepted |
| | `gait.phi` | [0, 0.5, 0.5, 0] | fraction of $T$ | only this accepted |
| | `publish_period` | 0.01 | s | 100 Hz |
| `footholds.yaml` | `planning_period` | 0.01 | s | 100 Hz |
| | `input_timeout`, `cmd_vel_timeout`, `terrain_timeout` | 0.1, 0.5, 2.0 | s | |
| | `raibert.nominal_height` | 0.35 | m | $h$; also used for the fallback height |
| | `raibert.velocity_filter_time` | 0.5 | s | $\tau_v$ |
| | `selector.*` | see `FootholdSelectorParameters` | | `foot_height_offset` = 0.02 m |
| `swing.yaml` | `control_period` | 0.005 | s | 200 Hz |
| | `swing_time_fraction` | 0.85 | – | $\alpha$ |
| | `swing.height` | 0.08 | m | $h_{\mathrm{sw}}$ (OCS2 `swingHeight`) |
| | `input_timeout` | 0.1 | s | |
| | `urdf_path` | "" | | empty → `go2_description/urdf/robot.urdf` |
| | `foot_frames` | FL_foot … RR_foot | | |
| | `ik.maximum_iterations`, `ik.tolerance`, `ik.damping`, `ik.warn_residual` | 20, 1e-5, 1e-3, 0.01 | –, m, m, m | |
| `geometry.yaml` (`/**`) | `geometry.nominal_foot_offsets.{front_left,…}` | (±0.1934, ±0.142) | m, body | $\mathbf r_i$: hip $x$ offset, hip $y$ 0.0465 + thigh offset 0.0955 |
| | `geometry.leg_offset_x/y`, `thigh_offset`, `thigh_length`, `calf_length` | 0.1934, 0.0465, 0.0955, 0.213, 0.213 | m | **Read by no node** (only for the unused `LegKinematics`) |
| | `joint_names` | 12 names FL…RR, hip thigh calf | | |

**Inconsistency (attribution).** `swing.yaml` and `footholds.yaml` say `swing_time_fraction` is "swingTimeFraction in OCS2's task.info" and `velocity_filter_time` is "velocityFilterTime in OCS2's task.info". The code review found neither key in the workspace's OCS2, legged_control or Go2 `task.info` (the Go2 file has `swingTimeScale` 0.15 s, a different mechanism). They are this package's own parameters.

---

## 4. The math, in pipeline order

### 4.1 Trot gait schedule (`gait_scheduler`, wired)

Symbols: $t$ current ROS time (s); $T$ gait period (s), `gait.period` = 0.6; $\beta$ duty factor = 0.5; $\delta_i$ phase offsets; $\epsilon = 10^{-9}$; $k \in \mathbb Z$ phase index; $m_k \in \{0,\dots,15\}$ contact mask.

**Phase index** (`computeTrotPhaseIndex`). Half-period count on absolute ROS time (time origin = clock epoch, so every node gets the same phase with no start handshake):

$$
k(t) = \left\lfloor \frac{t}{T/2} + \epsilon \right\rfloor
$$

**Mask of a phase.** Even $k$: FL+RR, $m = 1001_2 = 9$; odd $k$: FR+RL, $m = 0110_2 = 6$.

**Schedule** (`buildTrotSchedule`): $T_{\mathrm{hor}} = T$; event 0 is $t$ itself with the current mask; then every boundary inside the window:

$$
t_0 = t,\quad m_0 = m(k(t)); \qquad t_j = n_j\,\tfrac{T}{2},\ m_j = m(n_j),\ n_j = k + j,\ \text{for all } n_j\tfrac{T}{2} < t + T
$$

Boundaries are computed from their index, so nothing accumulates. Worked example (test): $t = 1.0$ s, $T = 0.6$ s → $k = 3$ (FR+RL), events $\{1.0, 1.2, 1.5\}$ s with masks $\{6, 9, 6\}$, horizon 0.6 s.

**Stance duration** (`computeStanceDuration`): $T_{\mathrm{st}} = t_2 - t_1 = 0.3$ s for the trot (or $T_{\mathrm{hor}}/2$ with fewer than three events).

**Contacts at a time** (`computeContactsAt`): the last event with $t_k \le t$ applies (the **new** mode at an event time). **Next touchdown** (`computeNextTouchdownTime`): the first $t_k > t$ whose mask has leg $i$ in stance.

**Equation reference / diagram target (08.01)**, general form, not implemented:

$$
\phi(t) = \operatorname{frac}\!\left(\frac{t - t_{\mathrm{start}}}{T_{\mathrm{gait}}}\right),\quad
\phi_i = \operatorname{frac}(\phi - \delta_i),\quad
c_i = \mathbb 1[\phi_i < \beta_i],\quad
T_{\mathrm{st},i} = \beta_i T_{\mathrm{gait}},\quad T_{\mathrm{sw},i} = (1-\beta_i)T_{\mathrm{gait}}
$$

$$
\mathrm{mode} = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR},\qquad
t^{(k)}_{\mathrm{td},i} = t_{\mathrm{start}} + (k + \delta_i)T_{\mathrm{gait}},\qquad
t^{(k)}_{\mathrm{lo},i} = t^{(k)}_{\mathrm{td},i} + \beta_i T_{\mathrm{gait}}
$$

With $\beta = \tfrac12$, $\boldsymbol\delta = (0, \tfrac12, \tfrac12, 0)$, $t_{\mathrm{start}} = 0$ the code is this formula specialised (parity of $k$). The diagram colours the general blocks "implemented", but only the trot exists.

**Inconsistencies.**

- Horizon: one period (0.6 s). The team MPC plans 1 s; OCS2's reference manager asks for $[t_0 - T_h, t_f + T_h]$. Past `stamp + horizon` the lookups silently return the last mask. `gait_scheduler.md` says one period is enough because only the next touchdown is needed; the MPC pseudocode says the opposite.
- Boundary convention: code applies the new mode at $t_k$; OCS2's `modeAtTime` (`lower_bound`) applies the earlier one. Sim time lands exactly on boundaries every 0.3 s, so sampled comparisons disagree.
- Symbol clash: `gait_scheduler.md` writes $T_h = T/2$ (half period); the equation reference, OCS2 notes and MPC use $T_h$ for the horizon. This handoff uses $T/2$ and $T_{\mathrm{hor}}$.
- The message carries event times and masks only; the diagram shows per-leg phases and durations as outputs.

### 4.2 Foothold planning: velocity filter, heading frame, Raibert (`foothold_planner`, wired)

Symbols: $\mathbf p_b \in \mathbb R^3$ base position (odom, m); $\mathbf q_b$, $\mathbf R_{WB}$ base orientation; $\mathbf v_b \in \mathbb R^3$ base velocity in odom (m/s; converted from the base-frame twist); $\mathbf v_f$ filtered horizontal velocity (odom, m/s); $\Delta t$ = `planning_period` 0.01 s; $\tau_v$ = 0.5 s; $\psi$ yaw (rad); $\mathbf R_\psi = \mathbf R_z(\psi)$; $\mathbf v_{\mathrm{cmd}}$ commanded linear velocity (body frame, m/s); $\mathbf r_i \in \mathbb R^2$ nominal foot offset of leg $i$ (m, body/heading frame, `nominal_foot_offsets`); $h$ = 0.35 m; $g$ = 9.81 m/s²; $T_{\mathrm{st}}$ stance duration (s).

**(F) Velocity filter** (`computeFilteredBaseVelocity`), every planning tick:

$$
\mathbf v_h = (v_{b,x},\ v_{b,y},\ 0),\qquad
\mathbf v_f^{+} = \mathbf v_f + \min\!\left(\frac{\Delta t}{\tau_v}, 1\right)(\mathbf v_h - \mathbf v_f)
$$

Gain 0.02 per tick. Uses the nominal $\Delta t$, not the measured interval; the state is not reset after an input loss.

**Heading frame** (`computeHeadingOrientation`): $\psi = \operatorname{atan2}(R_{WB,10}, R_{WB,00})$, $\mathbf R_\psi = \mathbf R_z(\psi)$.

**(R) Raibert nominal foothold** (`RaibertHeuristics::computeNominalFootholds`, called with the heading state $(\mathbf p_b, \mathbf R_\psi, \mathbf v_f)$):

$$
k_v = \sqrt{h/g} = 0.18889\ \mathrm s,\qquad {}^H\mathbf v = \mathbf R_\psi^\top \mathbf v_f
$$

$$
{}^H\mathbf p_{\mathrm{nom},i} =
\begin{bmatrix}
\mathbf r_i + \dfrac{T_{\mathrm{st}}}{2}\,\mathbf v_{\mathrm{cmd},xy} + k_v\,({}^H\mathbf v - \mathbf v_{\mathrm{cmd}})_{xy} \\[4pt]
-h
\end{bmatrix}
$$

$$
\mathbf p_{\mathrm{nom},i} = \mathbf p_b + \mathbf R_\psi\,{}^H\mathbf p_{\mathrm{nom},i}\quad(\text{only } x, y \text{ are used; } z \text{ is replaced by the selector})
$$

The body-frame command is used as if it were in $H$ (exact on level ground). $\boldsymbol\omega_{\mathrm{cmd}}$ is stored but unused: a turn in place leaves footholds at the nominal offsets. Hand check (test): $\mathbf v_{\mathrm{cmd}} = (0.4, 0)$, $\mathbf v = (0.5, 0)$, $T_{\mathrm{st}} = 0.3$, $\mathbf r_{FL} = (0.2, 0.15)$ → $x = 0.2 + 0.15\cdot0.4 + 0.18889\cdot0.1 = 0.278889$ m.

Why the commanded velocity in the feedforward (code comment): in an earlier static walk the body swayed sideways at up to 0.25 m/s; with a 0.9 s stance the measured-velocity feedforward pulled footholds 6–16 cm toward the centre line, the support shrank and the robot fell.

**Equation reference (08.02) and diagram, target:**

$$
\mathbf p_{\mathrm{nom},i} = \mathbf p_{\mathrm{hip},i,xy} + \frac{T_{\mathrm{st},i}}{2}\,\mathbf v_{xy} + \mathbf K_v(\mathbf v_{xy} - \mathbf v_{xy}^{\mathrm{ref}})
\qquad\text{(Grandia: } \mathbf p_{\mathrm{hip},i,\mathrm{nom}} + \sqrt{h_{\mathrm{nom}}/g}\,(\mathbf v_{B,\mathrm{meas}} - \mathbf v_{B,\mathrm{cmd}})\text{)}
$$

with the hip predicted to touchdown (Step 1, **proposed**, not implemented):

$$
\mathbf p_b^{\mathrm{pred}}(t_{\mathrm{td}}) = \mathbf p_b(t_0) + \int_{t_0}^{t_{\mathrm{td}}}\mathbf R_{WB}^{\mathrm{pred}}(t)\,\mathbf v^B_{\mathrm{cmd}}\,dt,\quad
\psi^{\mathrm{pred}} = \psi(t_0) + \int_{t_0}^{t_{\mathrm{td}}}\omega_{\mathrm{cmd},z}\,dt,\quad
\mathbf p_{\mathrm{hip},i} = \mathbf p_b^{\mathrm{pred}} + \mathbf R_{WB}^{\mathrm{pred}}\mathbf r^B_{\mathrm{hip},i}
$$

**Inconsistencies.** (1) Feedforward on $\mathbf v_{\mathrm{cmd}}$ (code) vs measured $\mathbf v$ (08.02 and the engineering-workflow worked example). The capture-point alternative (08.A1) derives exactly the code's form, $\mathbf p_{\mathrm{td},i} = \mathbf p_{\mathrm{hip},i} + \tfrac{T_{\mathrm{st}}}{2}\mathbf v^{\mathrm{ref}} + \sqrt{h/g}(\dot{\mathbf x} - \mathbf v^{\mathrm{ref}})$. (2) Current hip, not predicted: the nominal point of a swinging leg moves with the base, about $\mathbf v\,T_{\mathrm{sw}}$ (0.15 m over 0.3 s at 0.5 m/s), so the swing target moves during the swing. (3) The heading frame and the filter are not in the reference. (4) 08 README still describes the deleted `swing_leg_controller` package ($z = -0.35$ m in $B$, static walk).

### 4.3 Terrain map queries (`TerrainMap`, wired)

Symbols: $\mathbf o$ centre of cell $(0,0)$ (odom, m); $\delta$ resolution (0.05 m); $N_r \times N_c$ cells; row $i$ grows with $+x$, column $j$ with $+y$; $z_{ij}$ elevation (m, NaN unknown); $\sigma^2_{ij}$ variance (m²); $\tau_{ij} \in [0,1]$ traversability.

**Grid conversion** (`convertGridMapToTerrainMap`): $\mathbf o = \mathbf c_{\mathrm{map}} - \tfrac12\mathbf L + \tfrac12\delta\mathbf 1$ (centre of the min-$x$, min-$y$ cell); each grid_map buffer cell at position $\mathbf x$ goes to $(i,j) = \operatorname{round}((\mathbf x - \mathbf o)/\delta)$. Cell centre $\mathbf c_{ij} = \mathbf o + \delta\,(i, j)$.

**Elevation** (`computeElevation`): $(u,v) = (\mathbf p - \mathbf o)/\delta$, clamped to $[0, N-1]$; $i_0 = \lfloor u\rfloor$ (capped at $N_r - 2$), $f_u = u - i_0$, same for $v$. If all four corners are finite:

$$
z(\mathbf p) = (1-f_u)(1-f_v)z_{i_0j_0} + f_u(1-f_v)z_{i_1j_0} + (1-f_u)f_v z_{i_0j_1} + f_uf_v z_{i_1j_1}
$$

otherwise the height of the nearest finite cell among the containing cell $(\operatorname{round}u, \operatorname{round}v)$ and its 8 neighbours; none if outside or none finite.

**Spread** (`computeElevationSpread`): $\Delta h(\mathbf p, r) = \max_{\mathcal S} z_{ij} - \min_{\mathcal S} z_{ij}$, $\mathcal S$ = finite cells with $\|\mathbf c_{ij} - \mathbf p\| \le r + 10^{-9}$ plus the containing cell. Large at step edges, and also nonzero on any tilted plane (a slope is penalised like an edge).

**Segment maximum** (`computeMaximumElevationAlongSegment`, unused): $n = \max(1, \lceil \|\mathbf b - \mathbf a\|/(\delta/2)\rceil)$, max of $z(\mathbf a + (\mathbf b - \mathbf a)k/n)$, $k = 0..n$.

**(N) Surface normal** (`computeSurfaceNormal`, **new, Matt, Dec 5**):

$$
\frac{\partial z}{\partial x} \approx
\begin{cases}
\dfrac{z(\mathbf p + \delta\mathbf e_x) - z(\mathbf p - \delta\mathbf e_x)}{2\delta} & \text{both known}\\[6pt]
\dfrac{z(\mathbf p + \delta\mathbf e_x) - z(\mathbf p)}{\delta} \ \text{or}\ \dfrac{z(\mathbf p) - z(\mathbf p - \delta\mathbf e_x)}{\delta} & \text{one side unknown}
\end{cases}
\qquad(\text{same for } y)
$$

$$
\mathbf n(\mathbf p) = \frac{(-\partial z/\partial x,\ -\partial z/\partial y,\ 1)}{\|(-\partial z/\partial x,\ -\partial z/\partial y,\ 1)\|} \in S^2,\ \text{odom frame, } n_z > 0
$$

None if either slope cannot be formed. The samples are bilinear elevations one cell away, so a plane $z = ax + by$ gives exactly $(-a, -b, 1)/\sqrt{a^2+b^2+1}$ (tested on $z = 0.2x - 0.1y$ → $(-0.195180, 0.097590, 0.975900)$).

**Inconsistency (normal method).** The diagram ("Plane Residual & Normal", "Check Steppability") and 06.01 / `rough_terrain_proposals.md` P2 call for a local plane fit: $\boldsymbol\Sigma = \frac1N\sum_j(\mathbf p_j - \bar{\mathbf p})(\mathbf p_j - \bar{\mathbf p})^\top$, $\mathbf n = \mathbf v_{\min}(\boldsymbol\Sigma)$, $\sigma_n = \sqrt{\lambda_{\min}}$. The code uses a 2-sample central difference (no residual, no steppability). The Go2 elevation mapping setup already publishes `normal_x/y/z`, `slope`, `step`, `roughness` layers, which the planner does not read (it only converts `elevation`, `variance`, `traversability`).

### 4.4 Terrain-aware selection (`FootholdSelector::solveFoothold`, wired)

Symbols: $\mathbf p_{\mathrm{nom}} \in \mathbb R^2$ nominal foothold (odom, m); $r_s$ = 0.10 m; $\mathbf p_{\mathrm{prev}}$ last tick's selection for this leg (only during swing); weights $w_d = 100$ m⁻², $w_s = 50$ m⁻², $w_e = 20$ m⁻¹, $r_e = 0.05$ m, $\eta = 0.015$ m, $w_t = 1$, $w_v = 100$ m⁻²; $z_{\mathrm{off}}$ = `foot_height_offset` = 0.02 m; $z_{\mathrm{fb}}$ fallback ground height.

**Candidates:** $\mathcal C = \{\mathbf p_{\mathrm{nom}}\} \cup \{\mathbf c_{jk} : \|\mathbf c_{jk} - \mathbf p_{\mathrm{nom}}\| \le r_s\}$, nominal first (wins ties). A candidate needs only a known elevation.

**Cost** (each term only when its input exists):

$$
J(\mathbf p) = w_d\|\mathbf p - \mathbf p_{\mathrm{nom}}\|^2 + w_s\|\mathbf p - \mathbf p_{\mathrm{prev}}\|^2 + w_e\max\big(0, \Delta h(\mathbf p, r_e) - \eta\big) + w_t\big(1 - \tau(\mathbf p)\big) + w_v\,\sigma^2(\mathbf p)
$$

**Selection and lift:**

$$
\mathbf p^* = \arg\min_{\mathbf p \in \mathcal C,\ z(\mathbf p)\ \text{known}} J(\mathbf p)
$$

$$
\mathbf p_{\mathrm{td}} =
\begin{cases}
\big(\mathbf p^*,\ z(\mathbf p^*) + z_{\mathrm{off}}\big),\ \ \mathbf n_{\mathrm{td}} = \mathbf n(\mathbf p^*)\ (\text{or } \mathbf e_z \text{ if unknown}),\ \ \texttt{isFromMap} = 1,\ \texttt{cost} = J(\mathbf p^*) \\[3pt]
\big(\mathbf p_{\mathrm{nom}},\ z_{\mathrm{fb}} + z_{\mathrm{off}}\big),\ \ \mathbf n_{\mathrm{td}} = \mathbf e_z,\ \ \texttt{isFromMap} = 0,\ \texttt{cost} = 0 \quad(\text{no known candidate})
\end{cases}
\qquad z_{\mathrm{fb}} = p_{b,z} - h
$$

**Stickiness state** (in `planningTimerCallback`): before selection, $\mathbf p_{\mathrm{prev},i}$ is reset while leg $i$ is in stance; after selection, a swing leg stores $\mathbf p_{\mathrm{td},i,xy}$. Effect: hysteresis, not a latch. Between two adjacent 0.05 m cells the selection switches once the nominal is 0.0375 m past the previous cell instead of 0.025 m. On flat ground the continuous nominal point usually wins, so the foothold follows the nominal every 10 ms.

**`foot_height_offset` 0.02 m and why.** The Go2 foot frame is the centre of a 0.02 m collision sphere. Gazebo measurement (Dec 5, six worlds): the stance foot frame is $+0.0200$ m above the true surface in every world (p10–p90 within ±0.5 mm), matching OCS2 `footRadius 0.02`. Before, `foot_height_offset` was 0.0 and every touchdown target was 2 cm into the ground. The fallback also adds the offset. The same measurement found the simulated elevation map reads 2–4 cm low (D435 or extrinsic chain, falling with range, not odometry). The bias is **not** folded into the offset because it depends on range and world.

**Equation reference (08.02 Step 3), target:**

$$
\mathcal F_i = \{\mathbf p \in \mathcal P_i : \|\mathbf p - \mathbf p_{\mathrm{hip},i,xy}\| \le r_{\max},\ \sigma_h^2(\mathbf p) \le \sigma^2_{\max},\ \mathrm{steppable}(\mathbf p) = 1\},\quad
C_i = w_d\|\mathbf p - \mathbf p_{\mathrm{nom},i}\|^2 + w_T[1 - T_{\mathrm{foot}}] + w_\sigma\sigma_h^2
$$

$$
\mathbf p_{\mathrm{td},i} = \big(\mathbf p_{\mathrm{sel},i},\ h(\mathbf p_{\mathrm{sel},i})\big),\quad \text{empty } \mathcal F_i \Rightarrow \text{report failure}
$$

**Inconsistencies.** Code adds stickiness and edge terms; has no hard reach, variance or steppability tests (variance and traversability are soft costs); falls back instead of failing (now flagged by `is_valid`); the reference's touchdown height lacks $+r_f$; the diagram's "Check Observation" claims a variance threshold that does not exist and "Select Foothold" draws a failure branch. Selection also runs for stance legs every tick (only swing legs use it downstream).

### 4.5 Swing trajectory (`SwingTrajectory`, wired for position only)

Symbols: $t_{\mathrm{lo}}$ lift-off time (s; the first 200 Hz tick at which the schedule shows the leg in swing, up to 5 ms late); $t_{\mathrm{td}}$ next touchdown from the schedule (s); $\alpha$ = 0.85; $\Delta t$ = 0.005 s; $\mathbf p_{\mathrm{lo}}$, $\mathbf p_{\mathrm{td}}$ lift-off and touchdown foot-frame positions (odom, m); $h_{\mathrm{sw}}$ = 0.08 m.

**Timing:**

$$
T_{\mathrm{sw}} = \max\big(\alpha\,(t_{\mathrm{td}} - t_{\mathrm{lo}}),\ \Delta t\big),\qquad t_{\mathrm{sw}} = \min(t - t_{\mathrm{lo}},\ T_{\mathrm{sw}}),\qquad s = t_{\mathrm{sw}}/T_{\mathrm{sw}} \in [0,1]
$$

For the trot $T_{\mathrm{sw}} \approx 0.85 \times 0.3 = 0.255$ s; the foot reaches the foothold at 85 % of the swing and holds it until touchdown. If no touchdown is in the schedule, $t_{\mathrm{td}} = t$.

**(S) Curve and derivatives** (`computeFootReference`):

$$
b(s) = 3s^2 - 2s^3,\quad b'(s) = 6s(1-s),\quad b''(s) = 6 - 12s
$$

$$
\beta(s) = 16s^2(1-s)^2,\quad \beta'(s) = 32s(1-s)(1-2s),\quad \beta''(s) = 32\big((1-2s)^2 - 2s(1-s)\big)
$$

$$
\mathbf p^{\mathrm{ref}} = \mathbf p_{\mathrm{lo}} + (\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b + h_{\mathrm{sw}}\,\beta\,\mathbf e_z
$$

$$
\dot{\mathbf p}^{\mathrm{ref}} = \frac{(\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b' + h_{\mathrm{sw}}\beta'\,\mathbf e_z}{T_{\mathrm{sw}}},\qquad
\ddot{\mathbf p}^{\mathrm{ref}} = \frac{(\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b'' + h_{\mathrm{sw}}\beta''\,\mathbf e_z}{T_{\mathrm{sw}}^2}
$$

The same smoothstep is used on all three axes (so lift-off-to-touchdown height change is blended too), plus the bump on $z$. $h_{\mathrm{sw}}$ is the height above the straight chord at $s = \tfrac12$. Velocity is zero at both ends; acceleration is not: at $s = 0$, $\ddot p_z = (6\Delta z + 32h_{\mathrm{sw}})/T_{\mathrm{sw}}^2$, i.e. $32 \times 0.08/0.255^2 = 39.4$ m/s² on flat ground (and $6\Delta_{xy}/T_{\mathrm{sw}}^2 = 9.2$ m/s² horizontally for a 0.1 m step). Peak vertical speed $h_{\mathrm{sw}}\cdot3.079/T_{\mathrm{sw}} = 0.97$ m/s at $s = 0.211$. The node computes $\dot{\mathbf p}$, $\ddot{\mathbf p}$ and discards them. No test checks the derivatives against finite differences.

**(A) Terrain-aware apex** (`computeSwingApexHeight`, implemented, **not wired**): sample $s_k \in [0.15, 0.85]$, $n = \operatorname{clamp}\big(\lceil 0.7\cdot1.5\,L_{xy}/(\delta/2)\rceil + 1,\ 15,\ 256\big)$, terrain $T_k = z(\mathbf p_{xy}(s_k))$:

$$
h = \min\Big(\max\Big(h_{\min},\ \max_k \Big[\frac{T_k + z_{\mathrm{off}} - \ell_z(s_k)}{\beta(s_k)} + c\Big]\Big),\ h_{\max}\Big),\qquad \ell_z(s) = z_{\mathrm{lo}} + (z_{\mathrm{td}} - z_{\mathrm{lo}})\,b(s)
$$

which is the smallest bump height with $p_z(s_k) \ge T_k + z_{\mathrm{off}} + c\,\beta(s_k)$ (clearance $c$ fades toward the ends). Empty map → $\min(h_{\min}, h_{\max})$. Constants 0.15, 0.85, 15, 256 are hardcoded.

**Equation reference (08.03) and diagram target:** smoothstep in $xy$ only; in $z$ two cubic Hermite segments (lift-off → apex → touchdown, $\Delta = T/2$, zero apex velocity, $C^1$):

$$
z(r) = a_0 + a_1r + a_2r^2 + a_3r^3,\quad
(a_0,a_1,a_2,a_3) = \big(z_0,\ \Delta v_0,\ 3(z_1 - z_0) - \Delta(2v_0 + v_1),\ 2(z_0 - z_1) + \Delta(v_0 + v_1)\big)
$$

$$
z_{\mathrm{apex}} = \max_{s\in\mathcal S} h\big(\mathbf p^{\mathrm{ref}}_{xy}(s)\big) + h_{\mathrm{clear}},\qquad p^{\mathrm{ref}}_z(s) - h\big(\mathbf p^{\mathrm{ref}}_{xy}(s)\big) \ge d(s)
$$

**How legged_control / OCS2 / QRC do it** (running in sim today, inside the MPC's `SwitchedModelReferenceManager::modifyReferences`): the gait is a `ModeSequenceTemplate` (Go2 `trot`: modes LF_RH, RF_LH at 0, 0.3, 0.6 s) tiled by `GaitSchedule::getModeSchedule(t0 - Th, tf + Th)`; `SwingTrajectoryPlanner::update(modeSchedule, terrainHeight = 0)` builds per-leg **vertical only** `CubicSpline` pairs: lift-off node $(t_{\mathrm{lo}}, 0, \kappa v_{\mathrm{lo}})$, apex $(\tfrac12(t_{\mathrm{lo}}+t_{\mathrm{td}}), \max(z_{\mathrm{lo}}, z_{\mathrm{td}}) + \kappa h_{\mathrm{sw}}, 0)$, touchdown $(t_{\mathrm{td}}, 0, \kappa v_{\mathrm{td}})$ with $v_{\mathrm{lo}} = 0.05$, $v_{\mathrm{td}} = -0.1$ m/s, $\kappa = \min(1, (t_{\mathrm{td}} - t_{\mathrm{lo}})/0.15)$. The MPC enforces $\dot p_{i,z} - \dot z^{\mathrm{ref}}_i + k_p(p_{i,z} - z^{\mathrm{ref}}_i) = 0$ ($k_p = 0$ on the Go2). No horizontal curve and no foothold are planned: footholds are implicit in the MPC solution. Lift-off acceleration about 20 m/s² for the trot. legged_control and legubiao add a `maxHeightSequence` overload (per-phase lift-off/touchdown heights) where terrain can plug in.

**Inconsistencies.** (1) Diagram colours "Fit Vertical Cubic Hermite" implemented; code uses the bump. (2) `swing_leg_controller.md` §2 says the curve's velocity and acceleration are continuous at both ends; acceleration is not (it jumps from 0 in stance to 39 m/s²). (3) 08.A3 quotes 28.4 m/s² for "ours" using $T = 0.3$ s, ignoring the 0.85 hold fraction (actual $T_{\mathrm{sw}} = 0.255$ s → 39.4). (4) The hold fraction $\alpha$ is not in the reference, and the diagram's "Normalize Swing Phase" has no $\alpha$. (5) "Select Apex Height" (implemented colour) and "Estimate Terrain Clearance" (proposed colour) are one unwired function. (6) 08.03 "What runs today" calls ours a "cubic blend" with no terrain, and 08 README says "body frame": the swing is now planned in odom.

### 4.6 Swing leg controller and inverse kinematics

**Lift-off, touchdown, stance hold** (`controlTimerCallback`, wired): see §5.3. Lift-off position = the planted position from the previous swing, or before the first touchdown the measured foot $\mathbf p_b + \mathbf R_{WB}\,\mathrm{FK}_i(\mathbf q_m)$. At touchdown the planted position becomes the last swing target. Stance legs hold the planted position through the same IK (before the first swing they repeat the measured angles). The touchdown point $\mathbf p_{\mathrm{td}}$ is the **latest** foothold message on every tick (moving target).

**(IK) Pinocchio damped least squares** (`RobotKinematics::solveInverseKinematics`, wired). Target in the base frame: ${}^B\mathbf p^* = \mathbf R_{WB}^\top(\mathbf p^{\mathrm{ref}} - \mathbf p_b)$. Fixed-base model, so FK and Jacobian are in base axes (`LOCAL_WORLD_ALIGNED` linear rows, the leg's 3 columns). From the seed $\mathbf q = \mathbf q_m$ (measured angles, keeps the knee branch), for up to 20 iterations:

$$
\mathbf e = {}^B\mathbf p^* - \mathrm{FK}_i(\mathbf q),\ \ \text{stop if } \|\mathbf e\| < 10^{-5}\ \mathrm m;\qquad
\Delta\mathbf q_{\mathrm{leg}} = \mathbf J^\top(\mathbf J\mathbf J^\top + \lambda^2\mathbf I_3)^{-1}\mathbf e,\ \ \lambda = 10^{-3}\ \mathrm m
$$

$$
\mathbf q_{\mathrm{leg}} \leftarrow \operatorname{clamp}(\mathbf q_{\mathrm{leg}} + \Delta\mathbf q_{\mathrm{leg}},\ \mathbf q_{\min},\ \mathbf q_{\max})\ \ (\text{URDF limits}),\qquad \text{residual} = \|{}^B\mathbf p^* - \mathrm{FK}_i(\mathbf q)\|
$$

A warning is logged when the residual exceeds 0.01 m. The step uses the explicit inverse (the restyle changed it from `ldlt().solve`).

**(FK) Analytic leg** (`LegKinematics`, unused by nodes). Hip about $x$, thigh and calf about $y$; $\mathbf p_{\mathrm{hip}} = (\pm0.1934, \pm0.0465, 0)$, $\mathbf p_{\mathrm{thigh}} = (0, \pm0.0955, 0)$, $L_1 = L_2 = 0.213$ m:

$$
{}^B\mathbf p = \mathbf p_{\mathrm{hip}} + \mathbf R_x(q_1)\Big(\mathbf p_{\mathrm{thigh}} + \mathbf R_y(q_2)\big((0,0,-L_1) + \mathbf R_y(q_3)(0,0,-L_2)\big)\Big)
$$

Jacobian columns $\mathbf J_{:,j} = \mathbf a_j \times (\mathbf p - \mathbf p_j)$ with $\mathbf a_1 = \mathbf e_x$, $\mathbf a_2 = \mathbf a_3 = \mathbf R_x(q_1)\mathbf e_y$, joint origins at the hip, thigh and calf joints. Bias term by second difference, $\varepsilon = 10^{-4}$ s:

$$
\dot{\mathbf J}\dot{\mathbf q} \approx \frac{\mathbf p(\mathbf q + \dot{\mathbf q}\varepsilon) - 2\mathbf p(\mathbf q) + \mathbf p(\mathbf q - \dot{\mathbf q}\varepsilon)}{\varepsilon^2}
$$

Its own IK uses the same DLS step with hardcoded 20 iterations, tolerance $10^{-6}$ m (vs $10^{-5}$ in the Pinocchio version) and no limit clamp.

**(JR) Joint reference** (`buildJointReference`, unused):

$$
\mathbf r = \mathbf R^\top(\mathbf p^{\mathrm{ref}} - \mathbf p_b),\quad
\dot{\mathbf r} = \mathbf R^\top(\dot{\mathbf p}^{\mathrm{ref}} - \mathbf v_b) - {}^B\boldsymbol\omega\times\mathbf r,\quad
\ddot{\mathbf r} = \mathbf R^\top\ddot{\mathbf p}^{\mathrm{ref}}
$$

$$
\mathbf q^{\mathrm{ref}} = \mathrm{IK}(\mathbf r, \mathbf q_m),\quad
\dot{\mathbf q}^{\mathrm{ref}} = \mathbf J^{-1}\dot{\mathbf r},\quad
\ddot{\mathbf q}^{\mathrm{ref}} = \mathbf J^{-1}(\ddot{\mathbf r} - \dot{\mathbf J}\dot{\mathbf q}^{\mathrm{ref}})
$$

(base acceleration and rotation terms in $\ddot{\mathbf r}$ are deliberately left out.)

**(PD) Swing control law** (`PdSwingLegController`, `CustomSwingLegController`, unused):

$$
\ddot{\mathbf q}_{\mathrm{cmd}} = \ddot{\mathbf q}^{\mathrm{ref}} + k_p(\mathbf q^{\mathrm{ref}} - \mathbf q) + k_d(\dot{\mathbf q}^{\mathrm{ref}} - \dot{\mathbf q})
$$

meant as the WBC swing-task acceleration; no gains are in any YAML.

**Wired vs unused, summary:** wired = schedule, lookups, filter, heading frame, Raibert, terrain map (elevation, variance, traversability, spread, normal), selector, swing timing, swing curve (position), Pinocchio FK/IK. Unused = `computeSwingApexHeight`, `computeMaximumElevationAlongSegment`, `LegKinematics` (all), `buildJointReference`, `SwingLegController` family, `geometry.leg_*` parameters, the swing velocity and acceleration, `FootholdResult::cost`.

**Inconsistency.** `Diagram Description.md` §3.4 says the swing planner has "no inverse kinematics"; the code's only output is IK joint angles. The README and docs say the joint order is "the order of `/effort_controller/commands`", but that controller takes torques: wiring it would send radians as N·m.

---

## 5. Process flow (pseudocode with existing names)

### 5.1 `GaitScheduler`

```text
GaitScheduler( options ):                                   // constructor
    period, dutyFactor, phi, publishPeriod, gait_schedule_topic = declare_parameter( gait.yaml )
    if period <= 0: throw
    if not isTrotGait( dutyFactor, phi ): throw "only the trot"
    gaitSchedulePublisher = publisher( GaitSchedule, reliable, depth 1 )
    scheduleTimer = timer( node clock, publishPeriod, scheduleTimerCallback )

scheduleTimerCallback():                                    // 100 Hz
    stamp = now();  t = stamp.seconds()
    if t == 0: return                                       // sim clock not started
    schedule = buildTrotSchedule( t, period )
    publish convertContactScheduleToGaitScheduleMessage( schedule, stamp )
```

### 5.2 `FootholdPlanner`

```text
FootholdPlanner( options ):
    planningPeriod, velocityFilterTime, inputTimeout, cmdVelTimeout, terrainTimeout, topics = declare_parameter( footholds.yaml )
    hipOffsets[leg] = geometry.nominal_foot_offsets.<leg> ( geometry.yaml ), each must be [x, y]
    nominalHeight = raibert.nominal_height
    raibertHeuristics = RaibertHeuristics( hipOffsets, nominalHeight )
    footholdSelector  = FootholdSelector( selector.* )
    terrain = emptyTerrain = TerrainMap()
    subscriptions: gait schedule (1), odometry (1), cmd_vel (10), elevation map (1)
    publishers: footholds (1), foothold plan (1)
    planningTimer = timer( planningPeriod, planningTimerCallback )

gaitScheduleCallback( m ): latestGaitSchedule = convertGaitScheduleMessageToContactSchedule( m ); gaitScheduleTime = now()
odometryCallback( m ):     latestOdometry = convertOdometryMessageToBaseState( m ); odometryFrameId = m.header.frame_id; odometryTime = now()
cmdVelCallback( m ):       latestCmdVel = convertTwistMessageToTwist( m ); cmdVelTime = now()
terrainCallback( m ):
    gridMap = GridMapRosConverter::fromMessage( m, layers { elevation, variance, traversability } )
    ignore if conversion fails or no "elevation" layer
    warn once if m.header.frame_id != odometryFrameId
    terrain = convertGridMapToTerrainMap( gridMap ); terrainTime = now()

planningTimerCallback():                                    // 100 Hz
    if no schedule, no odometry or empty schedule: return
    if computeAge( gaitScheduleTime ) > inputTimeout or computeAge( odometryTime ) > inputTimeout: return
    currentTerrain = terrain if computeAge( terrainTime ) <= terrainTimeout else emptyTerrain
    base = latestOdometry                                   // odom frame
    filteredBaseVelocity = computeFilteredBaseVelocity( filteredBaseVelocity, base.v, planningPeriod, velocityFilterTime )
    targetTwist = latestCmdVel if fresh ( <= cmdVelTimeout ) else zero
    heading = ( base.p, computeHeadingOrientation( base.q ), filteredBaseVelocity )
    footholdsInHeading = raibertHeuristics.computeNominalFootholds( targetTwist, heading, computeStanceDuration( schedule ) )
    contacts = computeContactsAt( schedule, now() )
    fallbackHeight = base.p.z - nominalHeight
    for leg in FL, FR, RL, RR:
        if isLegInStance( contacts, leg ): previousSelections[leg] = none
        nominal = computeWorldPosition( heading.p, heading.q, footholdsInHeading[leg] )
        latestFootholds[leg] = footholdSelector.solveFoothold( nominal.xy, currentTerrain, previousSelections[leg], fallbackHeight )
        if not in stance: previousSelections[leg] = latestFootholds[leg].position.xy
    publish convertFootholdsToFootholdsMessage( latestFootholds )
    publish convertFootholdsToFootholdPlanMessage( latestFootholds, now(), odometryFrameId or "odom" )
```

### 5.3 `SwingLegControllerNode`

```text
SwingLegControllerNode( options ):
    controlPeriod, swingTimeFraction, inputTimeout, ik.*, swing.height, topics = declare_parameter( swing.yaml )
    urdfPath = urdf_path or <go2_description>/urdf/robot.urdf
    jointNames (12, geometry.yaml), footFrames (4)
    robotKinematics = RobotKinematics( urdfPath, jointNames, footFrames, ik settings )
    swingTrajectory = SwingTrajectory( swing.height )
    publisher joint positions (1); subscriptions gait schedule (1), footholds (1), odometry (1), joint states (10)
    controlTimer = timer( controlPeriod, controlTimerCallback )

footholdsCallback( m ):    ignore unless 12 values; footholds = convertFootholdsMessageToFootholds( m ); footholdsTime = now()
jointStatesCallback( m ):  q = convertJointStateMessageToJointVector( m, jointNames ); if q: measuredJointPositions = q; jointStatesTime = now()
(gaitScheduleCallback, odometryCallback as in FootholdPlanner)

controlTimerCallback():                                     // 200 Hz
    if any input missing or older than inputTimeout: return
    t = now(); p_b, q_b = latestOdometry
    q_out = measuredJointPositions
    contacts = computeContactsAt( schedule, t )
    for leg:
        if isLegInStance( contacts, leg ):
            if isSwinging[leg]: isSwinging[leg] = false; plantedPositions[leg] = lastSwingTargets[leg]     // touchdown
            target = plantedPositions[leg]                  // none before the first swing
        else:
            if not isSwinging[leg]:                         // lift-off
                isSwinging[leg] = true; liftOffTimes[leg] = t
                liftOffPositions[leg] = plantedPositions[leg] or computeWorldPosition( p_b, q_b, robotKinematics.computeFootPosition( leg, measuredJointPositions ) )
            t_td = computeNextTouchdownTime( schedule, leg, t ) or t
            T_sw = computeSwingDuration( liftOffTimes[leg], t_td, swingTimeFraction, controlPeriod )
            t_sw = computeSwingTime( t, liftOffTimes[leg], T_sw )
            ref  = swingTrajectory.computeFootReference( liftOffPositions[leg], footholds[leg], t_sw, T_sw )
            lastSwingTargets[leg] = ref.position; target = ref.position     // ref.velocity, ref.acceleration discarded
        if target:
            q_out[leg] = robotKinematics.solveInverseKinematics( leg, computeFramePosition( p_b, q_b, target ), measuredJointPositions, &residual )
            warn if residual > ik.warn_residual
    publish convertJointVectorToJointPositionsMessage( q_out )
```

---

## 6. Data contracts with the MPC and WBC

### 6.1 `GaitSchedule.msg` (exists)

```text
uint8 TROT_FL_RR = 9     # 0b1001
uint8 TROT_FR_RL = 6     # 0b0110
uint8 STANCE     = 15    # 0b1111
std_msgs/Header header   # stamp = time the schedule was computed; frame_id empty
float64 horizon          # window length, s (= gait period, 0.6)
float64[] event_times    # event_times[k] = start of contacts[k]; event_times[0] = header.stamp
uint8[] contacts         # same length; contacts[k] holds until event_times[k+1] (last until stamp + horizon)
                         # bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance; leg i: (contacts[k] >> (3 - i)) & 1
```

The mask equals the OCS2 mode number. The MPC stub (`terrain_aware_legged_mpc`, pseudocode only) has two options for its contact schedule:

- **Option A** (`MessageConversions` block 8 `convertGaitScheduleMessageToPlannedContactSchedule`, `ReferenceManager` block 3 `buildModeSchedule`): drop `event_times[0]` to get switch times, decode flags with `computeContactFlags`, re-encode with `computeContactMode` (mode = mask). OCS2's `ModeSchedule` has one more mode than events; dropping event 0 gives that. The 0.6 s schedule is shorter than the 1 s MPC horizon: the stub says "repeat its last period until $t_f$, or raise the gait scheduler's window".
- **Option B** (`MessageConversions` block 10, `ReferenceManager` block 4 `buildModeScheduleFromTemplate`): an OCS2 gait template (`ocs2_msgs/ModeSchedule` on `<robot>_mpc_mode_schedule`), tiled from $t = 0$ so the phase equals $\lfloor t/(T/2)\rfloor$ and agrees with this package.

Open: the stub's only real subscription is the OCS2 template topic; its pseudocode converts `GaitSchedule`. The MPC node uses a wall timer while event times are in sim time.

### 6.2 Footholds `Float64MultiArray` (exists)

12 doubles, `[FL x y z, FR x y z, RL x y z, RR x y z]`, odom, m, foot-frame height (terrain + 0.02 m). No header, no touchdown time, one foothold per leg (the next touchdown; for a stance leg, the touchdown after its coming swing). The MPC stub's `convertFootholdsMessageToFootholds` (block 9) sets $\mathbf n_i = (0,0,1)$ "the message carries no normal yet" (**stale** since the `FootholdPlan` commit).

### 6.3 `FootholdPlan` / `Foothold` (used by code, message files missing)

From `convertFootholdsToFootholdPlanMessage` the code expects (field names exact; types inferred):

```text
# FootholdPlan.msg (inferred)
std_msgs/Header header           # stamp = planning time; frame_id = odometry frame ("odom" if empty)
Foothold[4] footholds            # FL, FR, RL, RR; indexed footholds[leg] without resize, so a fixed-size array
# Foothold.msg (inferred)
geometry_msgs/Point position     # touchdown foot-frame position, odom, m (x, y, z fields)
geometry_msgs/Vector3 normal     # unit terrain normal, odom, +z up; (0,0,1) when unknown or fallback
bool is_valid                    # = isFromMap: false when the flat-ground fallback was used
```

`FootholdResult::cost` is computed but not published. The diagram's "Future Contact Geometry" also asks for $\mathbf R_{WC,i} = [\mathbf t_1\ \mathbf t_2\ \mathbf n]$ and $\mu_i$ (not implemented), and "Foothold Plan Validity" from feasibility tests (today `is_valid` only means "the map answered").

### 6.4 Swing and joint references

| Output | Today | Planned consumer expectation |
|---|---|---|
| Swing foot $(\mathbf p, \mathbf v, \mathbf a)$ | Computed in odom, only $\mathbf p$ used for IK; nothing published | MPC (08.03 / 09.01, `Diagram Description` §3.5): swing tracking $\mathbf e_i = FK_i(\mathbf q) - \mathbf p^{\mathrm{ref}}_i(t)$ and clearance $p_{i,z} - h(\mathbf p_{i,xy}) \ge d(t)$ at arbitrary horizon times, plus touchdown $\mathbf p_i(\mathbf x(t_{\mathrm{td}})) = \mathbf p_{\mathrm{td},i}$: needs parametric segments, not samples |
| `/swing_leg_controller/joint_positions` | 12 rad at 200 Hz, no subscriber | WBC subscribes only to `mpc_policy`, `odom`, `joint_states`; it takes swing targets from FK of the MPC plan and has its own Cartesian PD (`computeSwingFootAccelerationCommand`, stub). `execution_interface` takes torques only |

Who consumes what: today nobody outside the package. Planned (pseudocode): MPC consumes the schedule (option A or B) and footholds (with normals now available); WBC consumes the MPC policy only.

---

## 7. Known issues and limitations

1. **Build blocker**: `FootholdPlan.msg` / `Foothold.msg` missing (§1.2).
2. **OCS2 odometry height on slopes and stairs** (open, not being fixed; decided Dec 5). The simulation's odometry is legubiao's `linear_kalman` filter, whose measurement pins every stance foot at $z = 0$ (`feet_heights_` all zero, `footHeightSensorNoise` 0.01 vs `footSensorNoisePosition` 0.005). So odom $z$ is "base height above the stance feet": exact on flat ground (within 2 mm), but it does not rise when climbing: error −0.13 m after a 0.12 m climb, −0.26 m after 0.22 m on a 12° ramp. The map is built in odom, so terrain mapped before a climb sits 0.07–0.13 m too high relative to the feet afterwards; foothold $z$ inherits it. Ruled out: loosening the noise to 1000 (height unobservable: odom drifted +0.13 m in 30 s and OCS2 lowered the real body from 0.345 to 0.244 m), ground truth as odometry (not allowed; the real Go2 has none), folding into `foot_height_offset` (error grows with height climbed). Options for later: fill `feet_heights_` with map height under stance feet; odometry from the team `state_estimation` holding touchdown heights; stance-foot map anchor (P1 below); keep elevation-mapping drift compensation (on, `alpha` 0.1, `max_drift` 0.1 m). Same filter under-reads horizontal distance about 20 %; yaw is exact. Any change to odom $z$ moves the real robot, because OCS2 tracks base height in odom.
3. **Elevation map camera bias**: the simulated map reads 2–4 cm below the true surface (raw D435 cloud already low, falls with range; one drift-compensation run slid to −0.12 m). Footholds were 4–6 cm below the foot frame before the offset fix; 2–4 cm remain.
4. **Open-loop schedule**: touchdown is decided by time, not contact. Early touchdowns keep the swing reference; late ones do not search downward. `state_estimation` does not publish contact flags yet.
5. **Trot only**: any other `duty_factor` or `phi` throws at start. Horizon one period.
6. **Moving touchdown target**: no hip prediction, footholds recomputed every 10 ms and read every swing tick; during the hold ($s = 1$) the foot is commanded to slide with the base, and the published velocity ignores $d\mathbf p_{\mathrm{td}}/dt$.
7. **Twist frame assumption**: `convertOdometryMessageToBaseState` assumes a base-frame twist; `state_estimation` with `twist_frame: world` would be misread.
8. **No yaw-rate term**, no reach/steppability tests, slopes penalised by the spread term like edges.
9. **Unwired functions** listed in §4.6; `geometry.yaml` duplicates the URDF (and its link parameters are read by nothing).
10. **Lift-off detected up to one control period late**, shortening $T_{\mathrm{sw}}$ by up to 5 ms; large lift-off acceleration (39 m/s²).
11. **Three launch commands**, three single-threaded containers; team rule is "one command starts everything".
12. **Lookups extrapolate** past `stamp + horizon`; `convertFootholdsMessageToFootholds` has no size check; the gait timer's only clock guard is `t == 0`.

---

## 8. Proposed additions (decisions to make)

From `rough_terrain_proposals.md` (priorities P1 fixes a measured error, P2 needed before rough terrain, P3 improves rough terrain), the code review, and the equation reference. None implemented except where marked.

| # | Priority | Proposal | Equation / content | Decision needed |
|---|---|---|---|---|
| 1 | P1 | Foot radius in the touchdown target | $\mathbf p_{\mathrm{td},i} = (\mathbf p_{\mathrm{sel},i},\ h(\mathbf p_{\mathrm{sel},i}) + r_f)$, $r_f$ = 0.02 m | **Done in code** (`foot_height_offset`); update 08.02; on slopes along the normal ($+r_f\mathbf n$)?; read $r_f$ from URDF? |
| 2 | P1 | Stance-foot map height anchor | $b_k = \frac{1}{|\mathcal S_k|}\sum_{i\in\mathcal S_k}(p^{\mathrm{foot}}_{i,z} - r_f - h(\mathbf p^{\mathrm{foot}}_{i,xy}))$, $\hat b_k = \hat b_{k-1} + \alpha_b(b_k - \hat b_{k-1})$, $|\hat b| \le b_{\max}$, $h_{\mathrm{corr}} = h + \hat b$ | Here or in elevation mapping? Needs FK of measured joints in the foothold planner |
| 3 | P2 | Predict the hip at touchdown | 08.02 Step 1 integrals with $t_{\mathrm{td},i}$ from the schedule; adds yaw-rate | Also latch target? Duplicates the MPC base trajectory |
| 4 | P2 | Hard feasibility set and failure | $\mathcal F_i$ with `selector.max_reach`, `max_variance`, `require_steppable`; report failure | Fail vs fallback-with-flag (today: flag) |
| 5 | P2 | Plane fit, normal, steppability | $\boldsymbol\Sigma$, $\mathbf n = \mathbf v_{\min}$, $\sigma_n = \sqrt{\lambda_{\min}}$, steppable $= \mathbb 1[\sigma_n \le 0.02]\,\mathbb 1[n_z \ge 0.82]$ | Normal now exists by central differences: keep, replace, or read the mapper's `normal_*` layers? |
| 6 | P2 | Schedule covers the MPC horizon | `gait.horizon` (≥ 1.0 s; OCS2 wants $[t_0 - T_h, t_f + T_h]$) | Horizon value; option A vs B |
| 7 | P3 | Swing apex from the map | wire `computeSwingApexHeight` with `swing.clearance`, `swing.maximum_height`; OCS2 end velocities 0.05 / −0.1 m/s | Who owns the map for the swing (foothold planner publishes apex?) |
| 8 | P3 | Freeze the touchdown target | latch $\mathbf p_{\mathrm{td}}$ at lift-off, update only above a threshold or early in swing (cf. OCS2 `filterFoothold`) | Threshold rule |
| 9 | P3 | Event-based timing (08.A4 option 2) | early touchdown → stance; late → search down; lost contact → swing | Needs contact flags from `state_estimation` |
| 10 | P3 | Terrain-relative base reference (MPC side) | $h_{\mathrm{support}} = \tfrac14\sum_i p_{\mathrm{td},i,z} - r_f$; pitch/roll of the foothold plane | Only after P1 fixes |
| 11 | (review A1) | Consumable outputs | stamped foothold plan per **touchdown** (leg, $t_{\mathrm{td}}$, position, normal, validity, schedule stamp); swing **segments** $(\mathbf p_{\mathrm{lo}}, \mathbf p_{\mathrm{td}}, t_{\mathrm{lo}}, t_{\mathrm{td}}, h)$ | Message design |
| 12 | (review A4) | Swing state machine into a ROS-free core | e.g. `SwingLegPlanner::update( t, schedule, footholds, basePose, measuredJoints )`; take $t_{\mathrm{lo}}$ from the schedule event | Name and owner |
| 13 | (review A7, 08.A3) | Smoother vertical profile | two Hermite cubics (target) or quintic $b_5 = 10s^3 - 15s^4 + 6s^5$ per half (zero end acceleration); finite-difference test | Curve choice |
| 14 | (review A6) | `twist_frame` parameter for odometry conversion | | |
| 15 | (review A9) | One launch, one `component_container_mt`, intra-process | | |
| 16 | alternatives | Capture point (08.A1), footstep optimisation (MIQP, TAMOLS, Grandia projection, 08.A2), adaptive gait (Froude switch, optimised timing, 08.A4) | | Out of scope or later |

Hardcoded values the proposals want in YAML: `fallback.base_height` (today reuses `raibert.nominal_height`); layer names `terrain.elevation_layer` etc. (today `"elevation"`, `"variance"`, `"traversability"` in `FootholdPlanner.cpp` and `MessageConversions.cpp`, which blocks using the filtered `inpaint` or `smooth` layers); apex constants (0.15, 0.85, 15, 256); swing end velocities (new); geometry from the URDF instead of `geometry.yaml`. Also hardcoded: `LegKinematics` IK constants (20, 1e-6, 1e-3), `BIAS_DIFFERENCE_STEP` 1e-4, `FALLBACK_FRAME_ID` "odom". Leave in code: tolerances, `GRAVITY`, `NUM_LEGS`, trot masks, polynomial coefficients.

---

## 9. Decisions for Aidan

1. **Naming.** Keep the prefix scheme (§3.5)? Candidate renames: `computeFilteredBaseVelocity` → `updateFilteredBaseVelocity`; `computeContactsAt` / `computeNextTouchdownTime` → `get…`?; split `computeNominalFootholds` into building blocks (`computeRaibertGain`, `computeFeedforwardDisplacement`, `computeFeedbackDisplacement`, as in the engineering-workflow Raibert example); `terrainCallback` → `elevationMapCallback`; `SwingLegControllerNode` vs `GaitScheduler`/`FootholdPlanner` (suffix consistency); `solveFoothold` → `selectFoothold`?; `FootholdResult::isFromMap` vs message `is_valid` (one name).
2. **Grouping.** Move `computeSwingApexHeight` out of `FootholdSelector.hpp` (into `SwingTrajectory` or a new `SwingApex` file); move `computeFilteredBaseVelocity` to `FrameTransforms`-like utilities or a `BaseVelocityFilter`; split `TerrainMap` queries vs geometry (normal, spread) if plane fit is added; `FootReference` into `Types.hpp`?
3. **File split / node count.** Options (code review): (i) one node one timer (rejected: couples 5 Hz map, 100 Hz plan, 200 Hz loop); (ii) three nodes, three containers (today); (iii) three nodes in one `component_container_mt` with intra-process comms (recommended now, no code change); (iv) move the swing core (and later the foothold selection) into the MPC reference manager as a library, as OCS2 / legged_control / QRC do, and retire the swing node or keep it for debugging. Keep `gait_scheduler` as the single schedule owner.
4. **Hardcoded values to YAML**: §8 list; and whether geometry comes from the URDF.
5. **Swing ownership.** Here (node publishing joint angles, as now), MPC (parametric swing in the reference manager, evaluated at any horizon time), or WBC (Cartesian PD from MPC plan)? Decides the fate of `swing_leg_controller`, `LegKinematics`, `buildJointReference`, the PD laws and the joint-positions topic.
6. **Swing curve**: bump (today), two Hermite cubics (target, OCS2), or quintic; hold fraction $\alpha$ keep or drop; nonzero end velocities.
7. **Raibert feedforward**: $\mathbf v_{\mathrm{cmd}}$ (code, static-walk evidence) or measured $\mathbf v$ (08.02)? Add yaw rate and hip prediction?
8. **Foothold scoring**: keep the five soft terms; add hard reach/variance/steppability; replace spread by plane residual $\sigma_n$; failure vs flagged fallback; publish `cost`.
9. **Surface normal downstream**: who uses it (MPC friction cone and contact frame $\mathbf R_{WC}$, WBC, swing touchdown direction, $+r_f\mathbf n$ offset)? Central differences vs plane fit vs mapper layers. Commit the missing message files and update the MPC converter.
10. **Schedule contract**: horizon length, boundary convention (new vs earlier mode at $t_k$), option A (`GaitSchedule`) vs option B (OCS2 template), shared clock with the MPC.
11. **Equation reference and diagrams**: rewrite 08.I1 for this package; add $+r_f$ to 08.02; add the heading frame, filter, stickiness and edge terms; fix status colours (Hermite, apex, failure branch, variance threshold); fix "no IK" in `Diagram Description.md`.

---

## 10. Suggested visualisations to ask ChatGPT for

1. **Gait timing diagram**: four horizontal bars (FL, FR, RL, RR) over 1.2 s with $T = 0.6$ s, stance shaded, FL+RR on even half-periods; mark a schedule window from $t = 1.0$ s (events 1.0, 1.2, 1.5; masks 6, 9, 6); overlay the MPC's 1 s horizon to show the gap.
2. **Raibert geometry in the heading frame**: top view of the Go2 with hip offsets $(\pm0.1934, \pm0.142)$, $\mathbf v_{\mathrm{cmd}}$ and $\mathbf v$ arrows, the $\tfrac{T_{\mathrm{st}}}{2}\mathbf v_{\mathrm{cmd}}$ and $k_v(\mathbf v - \mathbf v_{\mathrm{cmd}})$ displacements, the 0.10 m search disc on a 0.05 m grid, and a step edge.
3. **Swing curve with derivatives**: $p_z(s)$, $\dot p_z$, $\ddot p_z$ for the bump (today, $T_{\mathrm{sw}} = 0.255$ s, hold to 0.3 s), the OCS2 Hermite pair (0.05 / −0.1 m/s) and the quintic, all with $h = 0.08$ m; show the 39 m/s² jump at lift-off.
4. **Data flow between nodes**: the mermaid in §2.1 with rates, QoS and staleness rules on each edge, and the planned MPC/WBC edges dashed.
5. **Terrain normal on a slope**: a 3×3 cell patch, the four bilinear samples at $\pm\delta$, the resulting $\mathbf n$, versus a plane-fit normal.
6. **Odometry height error on the ramp**: odom $z$ vs true $z$ during a climb, and the resulting map-vs-foot offset.

---

## 11. Glossary of symbols

| Symbol | Meaning | Unit / space | Frame | Code name |
|---|---|---|---|---|
| $t$ | current time | s (ROS time) | – | `t`, `tNow` |
| $T$ | gait period | s | – | `period` (`gait.period`) |
| $T/2$ | half period (trot phase) | s | – | `halfPeriod` |
| $T_{\mathrm{hor}}$ | schedule horizon | s | – | `horizon` |
| $k$ | trot phase index | $\mathbb Z$ | – | `k`, `computeTrotPhaseIndex` |
| $\epsilon$ | boundary epsilon | $10^{-9}$ | – | `PHASE_BOUNDARY_EPSILON` |
| $\beta$, $\delta_i$ | duty factor, phase offset | – | – | `dutyFactor`, `phi` |
| $t_k$, $m_k$ | event time, contact mask | s, $\{0..15\}$ | – | `eventTimes`, `contacts` |
| $c_i$ | contact flag of leg $i$ | $\{0,1\}$ | – | `isLegInStance` |
| $T_{\mathrm{st}}$ | stance duration | s | – | `stanceDuration`, `T` |
| $\mathbf p_b$, $\mathbf R_{WB}$ ($\mathbf q_b$) | base position, orientation | m, $SO(3)$ | odom | `BaseState::p`, `q` |
| $\mathbf v_b$, $\boldsymbol\omega$ | base velocity, angular velocity | m/s, rad/s | odom (converted) | `BaseState::v`, `w` |
| $\mathbf v_{\mathrm{cmd}}$, $\boldsymbol\omega_{\mathrm{cmd}}$ | commanded twist | m/s, rad/s | body | `targetTwist.v`, `.w` |
| $\mathbf v_h$, $\mathbf v_f$ | horizontal velocity, filtered velocity | m/s | odom | `horizontalVelocity`, `filteredBaseVelocity` |
| $\Delta t$, $\tau_v$ | planning period, filter time constant | s | – | `planningPeriod`, `velocityFilterTime` |
| $\psi$, $\mathbf R_\psi$ | yaw, heading rotation | rad, $SO(3)$ | odom→H | `yaw`, `headingBaseState.q` |
| $\mathbf r_i$ | nominal foot (hip) offset | m, $\mathbb R^2$ | body/H | `hipOffsets[i]` |
| $h$ | nominal body height | 0.35 m | – | `nominalHeight` |
| $g$ | gravity | 9.81 m/s² | – | `GRAVITY` |
| $k_v$ | Raibert gain $\sqrt{h/g}$ | 0.18889 s | – | `gain` |
| $\mathbf p_{\mathrm{nom},i}$ | nominal foothold | m | odom | `nominal` |
| $\mathbf o$, $\delta$, $N_r$, $N_c$ | map origin, resolution, rows, columns | m, m, –, – | odom | `origin`, `resolution`, `getRows`, `getColumns` |
| $u$, $v$; $f_u$, $f_v$ | continuous cell coordinates; bilinear fractions | – | – | `rowCoordinate`, `colCoordinate`, `rowFraction`, `colFraction` |
| $z(\mathbf p)$, $\sigma^2$, $\tau$ | elevation, variance, traversability | m, m², [0,1] | odom | `computeElevation`, `getVariance`, `getTraversability` |
| $\Delta h(\mathbf p, r)$ | height spread | m | – | `computeElevationSpread` |
| $\mathbf n$ | unit terrain normal | $S^2$ | odom | `computeSurfaceNormal`, `FootholdResult::normal` |
| $r_s$, $r_e$, $\eta$ | search radius, edge radius, edge threshold | m | – | `searchRadius`, `edgeRadius`, `edgeSpreadThreshold` |
| $w_d, w_s, w_e, w_t, w_v$ | cost weights | m⁻², m⁻², m⁻¹, –, m⁻² | – | `distanceWeight` … `varianceWeight` |
| $J(\mathbf p)$, $\mathbf p^*$ | candidate cost, selected cell | –, m | odom | `computeCandidateCost`, `bestPosition` |
| $\mathbf p_{\mathrm{prev}}$ | previous selection (swing only) | m | odom | `previousSelections[leg]` |
| $z_{\mathrm{off}} = r_f$ | foot height offset (sphere radius) | 0.02 m | – | `footHeightOffset` |
| $z_{\mathrm{fb}}$ | fallback ground height $p_{b,z} - h$ | m | odom | `fallbackHeight` |
| $\mathbf p_{\mathrm{td}}$ | touchdown target (foot frame) | m | odom | `latestFootholds[leg].position` |
| $t_{\mathrm{lo}}$, $t_{\mathrm{td}}$ | lift-off, next touchdown time | s | – | `liftOffTimes[leg]`, `touchdownTime` |
| $\alpha$ | swing time fraction | 0.85 | – | `swingTimeFraction` |
| $T_{\mathrm{sw}}$, $t_{\mathrm{sw}}$, $s$ | swing duration, swing time, progress | s, s, [0,1] | – | `swingDuration`, `swingTime`, `s` |
| $b$, $\beta(s)$ | smoothstep blend, bump | – | – | `blend`, `bump` |
| $h_{\mathrm{sw}}$ | swing height above chord | 0.08 m | – | `swingHeight` |
| $\mathbf p_{\mathrm{lo}}$ | lift-off position | m | odom | `liftOffPositions[leg]` |
| $\mathbf p^{\mathrm{ref}}, \dot{\mathbf p}^{\mathrm{ref}}, \ddot{\mathbf p}^{\mathrm{ref}}$ | swing foot reference | m, m/s, m/s² | odom | `FootReference` |
| $c$, $h_{\min}$, $h_{\max}$ | apex clearance, limits | m | – | `clearance`, `minimumSwingHeight`, `maximumSwingHeight` |
| $\mathbf q$, $\mathbf q_m$ | joint angles, measured angles | rad, $\mathbb R^{12}$ | – | `JointVector`, `measuredJointPositions` |
| $\mathbf J$, $\lambda$ | leg Jacobian, DLS damping | m/rad, m | base | `legJacobian`, `damping` |
| $\mathrm{FK}_i$ | foot forward kinematics | m | base | `computeFootPosition` |
| $L_1$, $L_2$ | thigh, calf length | 0.213 m | – | `thighLength`, `calfLength` |
| $k_p$, $k_d$ | swing PD gains | 1/s², 1/s | – | `SwingLegGains` |
| $\kappa$, $v_{\mathrm{lo}}$, $v_{\mathrm{td}}$ | OCS2 swing time scale, end velocities | –, 0.05, −0.1 m/s | odom | OCS2 `swingTimeScale` etc. |

---

## 12. METADATA FOR AGENTS

### Repositories and branches

- `NMPC-WBC-legged-controller`: GitHub `ArcKnight01/NMPC-WBC-legged-controller` (SSH `git@github.com:ArcKnight01/NMPC-WBC-legged-controller.git`), branch `devel`, HEAD `41ad5cb` (merge of Matt's `0a636bf` "Updated locomotion reference to output surface normal", Dec 5 2026). Only checkout: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller`.
- `EECE555x_Project_Diagrams`: GitLab group `eece5554_rsn_project`, branch `main`, HEAD `c89d95e`. Path `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams`.
- `traversability` (superproject workspace): GitLab `eece5554_rsn_project/traversability`, branch `devel`. Path `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability`.

### Package sources (`locomotion_reference`)

Root: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/locomotion_reference`

- `README.md`, `CMakeLists.txt`, `package.xml`
- `docs/README.md`, `docs/gait_scheduler.md`, `docs/foothold_planner.md`, `docs/swing_leg_controller.md`, `docs/code_vs_design_review.md`, `docs/foothold_height_test.md`, `docs/rough_terrain_proposals.md`, `docs/known_issue_odom_height.md`
- `include/locomotion_reference/{Constants.hpp, Types.hpp, FrameTransforms.hpp, GaitScheduleLookup.hpp, design.md}`
- `include/locomotion_reference/gait_scheduler/{TrotGait.hpp, design.md}`
- `include/locomotion_reference/foothold_planner/{RaibertHeuristics.hpp, TerrainMap.hpp, FootholdSelector.hpp, design.md}`
- `include/locomotion_reference/swing_leg_controller/{SwingTrajectory.hpp, RobotKinematics.hpp, LegKinematics.hpp, SwingLegController.hpp, design.md}`
- `include/locomotion_reference/nodes/{GaitScheduler.hpp, FootholdPlanner.hpp, SwingLegControllerNode.hpp, MessageConversions.hpp, design.md}`
- `src/design.md`, `src/FrameTransforms.cpp`, `src/GaitScheduleLookup.cpp`, `src/gait_scheduler/TrotGait.cpp`, `src/foothold_planner/{RaibertHeuristics,TerrainMap,FootholdSelector}.cpp`, `src/swing_leg_controller/{SwingTrajectory,RobotKinematics,LegKinematics,SwingLegController}.cpp`, `src/nodes/{GaitScheduler,FootholdPlanner,SwingLegControllerNode,MessageConversions}.cpp`
- `pseudocode/{FootholdPlanner, FootholdSelector, FrameTransforms, GaitScheduleLookup, GaitScheduler, LegKinematics, MessageConversions, RaibertHeuristics, RobotKinematics, SwingLegController, SwingLegControllerNode, SwingTrajectory, TerrainMap, TrotGait}.md`
- `config/{gait,footholds,swing,geometry}.yaml`; `launch/{gait_scheduler,foothold_planner,swing_leg_controller}.launch.py`
- `test/TestGaitSchedule.cpp`, `test/foothold_planner/{TestTerrainMap,TestRaibertHeuristics,TestFootholdSelector}.cpp`, `test/swing_leg_controller/{TestSwingTrajectory,TestLegKinematics,TestRobotKinematics}.cpp`

### Interfaces and consumers

- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg`, `RigidBodyState.msg`, `../CMakeLists.txt` (FootholdPlan.msg and Foothold.msg absent)
- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/terrain_aware_legged_mpc/pseudocode/ReferenceManager.md`, `MessageConversions.md`
- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcCost.hpp` (swing task, `computeSwingFootAccelerationCommand`)
- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/docs/notes/ros_topics.md`
- Sibling handoffs (other agents): `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/docs/handoffs/mpc_handoff.md`, `wbc_handoff.md`, `README.md`

### Equation reference and diagrams (`EECE555x_Project_Diagrams`)

- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/{README.md, 01_gait_scheduler.md, 02_foothold_planner.md, 03_swing_trajectory.md}`
- `.../08_locomotion_reference/alternatives/{01_capture_point_and_lip.md, 02_footstep_optimization.md, 03_swing_curves.md, 04_adaptive_gait.md}`
- `.../08_locomotion_reference/implementation/{01_swing_leg_controller.md (stale: deleted package), 02_ocs2_gait_and_swing.md}`
- `.../equations_reference/00_foundations/01_notation_and_frames.md`
- `.../equations_reference/09_mpc/01_references_and_observation.md`
- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/high level/components/Locomotion_Reference/locomotion_reference.drawio` (+ `.svg`)
- `.../Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.drawio`
- `.../Locomotion_Reference/subcomponents/Foothold_Planner/locomotion_reference_foothold_planner.drawio`
- `.../Foothold_Planner/subcomponents/Terrain_Aware_Selection/locomotion_reference_foothold_planner_terrain_aware_selection.drawio`
- `.../Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.drawio`
- `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/Diagram Description.md` (§3.4 Locomotion Reference, §3.5 MPC)
- Diagrams are generated by `tools/diagram_gen/d_loco.py` and `d_detail.py` (edit there, not the `.drawio`).

### Third-party references

- legged_control: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/reference/legged_control/legged_interface/src/SwitchedModelReferenceManager.cpp`, `.../legged_interface/src/constraint/SwingTrajectoryPlanner.cpp` (also mirrored under `NMPC-WBC-legged-controller/docs/references/legged_control`)
- QRC port (legubiao): `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/interface/SwitchedModelReferenceManager.cpp`, `.../src/interface/constraint/SwingTrajectoryPlanner.cpp`, `.../src/control/GaitManager.cpp`; Go2 settings `quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/{task,gait,reference}.info`; estimator `controllers/ocs2_quadruped_controller/src/estimator/LinearKalmanFilter.cpp`
- OCS2: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/ocs2/ocs2_robotic_examples/ocs2_legged_robot/src/gait/{GaitSchedule,ModeSequenceTemplate}.cpp`, `.../src/foot_planner/{CubicSpline,SplineCpg,SwingTrajectoryPlanner}.cpp`; perceptive variant `.../ocs2_perceptive_anymal/ocs2_switched_model_interface/src/foot_planner/SwingTrajectoryPlanner.cpp`

### Coding standards and workflow

`/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/docs/coding-standards/`: `code_format.md` (naming prefixes §2), `companion-doc-format.md`, `design-doc-format.md`, `readme-format.md`, `engineering-workflow.md` (diagram → equations → pseudocode → stubs → review → implementation → hand-checked test; Raibert worked example §8).

### Changelog

`/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/docs/changelog/changelog.md` (every change gets an entry with commit hashes).
