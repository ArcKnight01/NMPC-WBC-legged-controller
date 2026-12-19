<h1 align="center">terrain_aware_legged_mpc</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Terrain-aware nonlinear model predictive control for the Unitree Go2: the optimal control problem formulation, its integration with OCS2 (SQP with HPIPM, the MPC-MRT interface) and generation of the optimized policy. The package builds the OCS2 problem from its own building blocks and runs one SQP iteration per tick in a composable node that publishes the policy. It is not yet in the Go2 Gazebo launch, and no WBC reads its policy yet.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [OCS2](https://github.com/leggedrobotics/ocs2/tree/ros2) (`ocs2_legged_robot`, `ocs2_sqp`, `ocs2_centroidal_model`, `ocs2_ros_interfaces`), [Pinocchio](https://github.com/stack-of-tasks/pinocchio), `go2_description`

<p align="center"><img src="../docs/diagrams/components/MPC/mpc.svg" width="100%" alt="MPC component diagram: centroidal observation, references, the optimal control problem, the OCS2 SQP solver and the MPC-MRT interface" /></p>

Frames: W is the world frame (z up, gravity-aligned); its ROS TF2 frame ID is `odom` (REP 105). The code and companions write W; topics and parameters keep `odom`.

**Implementation differences in this package** (December 5, 2026), against the diagram:

- Two interchangeable implementations of each step the diagram or equation reference spells out and OCS2 does in one call: OCS2's (CppAD) and this package's building blocks (finite differences inside the solver). All choices are in one block of the `MpcNode` constructor (REVIEW); defaults: building-block observation, OCS2 dynamics, cost and contact constraints, building-block friction cone (`config/mpc.yaml`), terrain-aware swing heights, terrain source T2. Pairs, tolerances and timings: [OCS2 equivalence audit](docs/ocs2_equivalence_audit.md); both stubs of each pair are in the companions.
- Terrain: a plane fitted through the four support points (FK at each foot's last stance; T2 replaces swing feet by their valid planned footholds; foot radius subtracted) sets the base height, pitch, roll and vertical velocity of the reference. Friction cone (`friction_cone: building_blocks`, the Go2 `config/mpc.yaml` choice since 2026-12-09): each foot's cone uses its own contact normal (eq:mpc-contact-normal), the planned foothold normal from the foot's first planned touchdown on, and the support-plane normal on the current stance or without a usable foothold. `friction_cone: ocs2` keeps the normal z. The foothold normal is the foothold planner's one-cell central difference (`TerrainMap::computeSurfaceNormal`), not a plane fit (open). Which terrain source to keep is open (REVIEW).
- The planned footholds reach OCS2's swing planner through `TerrainAwareReferenceManager` (`buildSwingHeightSequences`); the swing apex is still OCS2's min( lift-off, touchdown ) + swingHeight.
- Zero velocity: b = 0, A_v = I, plus A_x( 2, 2 ) = `positionErrorGain` when nonzero (0 in the Go2 `task.info`; REVIEW before raising it, it pulls the foot frame to z = 0).
- No measured-contact topic exists: `observation.mode` is the planned mode at t (warned once). Planned contact is not a substitute for measured contact.
- The gait schedule is merged with one horizon of history and prefixed with a stance phase, because each message starts mid-phase and OCS2's swing planner needs every lift-off time.
- One SQP iteration takes about 27 ms on the development laptop (LQ about 24 ms), so `mpc_rate: 100` gives about 37 Hz; the same path measured 11 ms (LQ 8 ms) earlier on December 5 and the cause of the slowdown is not found. All building blocks: LQ about 73 ms, about 13 Hz.
- No self-collision constraint (legubiao's controller has one).
- Foothold options, against the paper (Grandia et al., [arXiv:2208.08373](https://arxiv.org/abs/2208.08373)), which gives the MPC convex regions in which to choose the landing point plus a signed distance field (SDF) for collision avoidance. `foothold_mode` selects between: `selected_point` (default), where the foothold planner gives the MPC one selected point and the optional XY touchdown cost (`touchdown_xy_tracking`) tracks it; and `convex_region`, where a pre-jump soft constraint keeps the touchdown inside the planner's convex region (`Foothold.support_region`), eq:perceptive-region-constraint-value. `swing_collision_avoidance` adds the paper's SDF constraint on the foot and knee spheres of each swing leg, eq:perceptive-sdf-clearance-jacobian. Both options are off by default and have no commissioned values; neither is fed yet: the foothold planner does not fill `support_region`, and no node input sets the SDF, so both constraints stay inactive until those producers exist. Remaining differences: one region per touchdown chosen by the planner (the MPC does not choose among regions), no terrain-height equality at touchdown, and knee spheres active only during swing. Companions: `pseudocode/OptimalControlProblem.md` 7b–7c, `pseudocode/FootholdRegionConstraints.md` and `pseudocode/SwingCollisionConstraints.md`.

**Implementation differences in the Go2 Gazebo launch** (checked against the code on Dec 3rd, 2026). What runs in `launch/go2_planner.launch.py` (traversability) is not this package:

- The MPC that runs is legubiao's `ocs2_quadruped_controller` (OCS2 `SqpMpc` + HPIPM); its settings match the diagram (dt 0.015 s, 1 SQP iteration, RK2, 1 s horizon, 100 Hz).
- The observation comes from OCS2's linear Kalman filter, not the State Estimation component.
- The mode schedule comes from `GaitManager`'s `gait.info` templates, selected through `/control_input`; swing is vertical only (`SwingTrajectoryPlanner`, 0.08 m) and there is no foothold input.
- Perceptive mode is off, so the terrain inputs are unused and the OCP is flat-ground.
- The twist enters through `TargetManager`'s own `/cmd_vel` subscription, and the policy is open-loop (`useFeedbackPolicy false`).

## Nodes

`terrain_aware_legged_mpc::MpcNode` is a composable `rclcpp` node named `mpc_node`, also built as the executable `mpc_node`. The topic names below are relative and can be remapped.

- Subscribes to `odom` (`nav_msgs/msg/Odometry`) for the base estimate (pose in W, twist in the base frame).
- Subscribes to `joint_states` (`sensor_msgs/msg/JointState`) for joint positions and velocities.
- Subscribes to `cmd_vel` (`geometry_msgs/msg/Twist`) and passes all six components to reference assembly. The active trajectory uses heading-frame linear x and y and angular z. The fitted terrain plane supplies base height, vertical velocity, pitch, and roll.
- Subscribes to `/elevation_mapping_node/elevation_map_raw` (`grid_map_msgs/msg/GridMap`) when terrain preview is enabled in the map-based foothold mode. The preview applies rate-limited corrections to horizon height, vertical velocity, pitch, and roll from terrain under the nominal stance rectangle. Set `terrain_preview.enabled: false` to use the support plane alone. The map topic is configurable through `subscribers.terrain_preview.topic_name`.
- Subscribes to `stand_up` (`std_msgs/msg/Empty`, resolves to `/stand_up`) only with `stand_up.enabled`: the MPC stand-up trigger (09.01 "MPC stand-up").
- Subscribes to one contact schedule source, chosen in the `MpcNode` constructor by commenting out the other:
  - option A (active): `gait_scheduler/gait_schedule` (`traversability_aware_legged_interfaces/msg/GaitSchedule`), the schedule that `locomotion_reference`'s foothold planner and swing controller also use;
  - option B: `mpc_mode_schedule` (`ocs2_msgs/msg/ModeSchedule`), an OCS2 gait template ( event times 0..T, mode sequence ) as OCS2's gait keyboard publisher sends, tiled over the horizon from t = 0.
- Subscribes to `foothold_planner/foothold_plan` (`traversability_aware_legged_interfaces/msg/FootholdPlan`) when the terrain source is T2; a plan whose frame is not the odometry frame is dropped.
- Publishes `mpc_policy` (`ocs2_msgs/msg/MpcFlattenedController`), the whole policy, built by OCS2's `createMpcPolicyMsg`.

A wall timer at `mpc_rate` waits until odometry, joint states, the command and a schedule have all arrived, then builds the centroidal observation (yaw unwrapped against the previous one), updates the support positions and the terrain plane, builds the references and the mode schedule, hands the terrain references to the reference manager, initializes the MPC on the first tick, runs `updateMpc` and publishes the policy. A joint state with a missing joint, position or velocity is dropped with a throttled warning.

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `task_file` | `""` | OCS2 task file; empty means `<go2_description>/config/ocs2/task.info` |
| `sqp_threads` | 0 | SQP worker threads; 0 keeps the task file's `sqp.nThreads` |
| `stand_up.enabled` | false | MPC stand-up: hold the current pose with all feet in stance, then ramp the base clearance and joint posture from the pose at the `/stand_up` message to `comHeight` and `defaultJointState` (smoothstep, 09.01); `mpc.launch.py stand_up:=true` |
| `stand_up.duration` | 2.0 | Stand-up duration $T_{\mathrm{up}}$, s ( > 0 ) |
| `reference_file` | `""` | empty means `<go2_description>/config/ocs2/reference.info` |
| `urdf_file` | `""` | empty means `<go2_description>/urdf/robot.urdf` |
| `model_folder_cpp_ad` | `ocs2_cpp_ad/terrain_aware_legged_mpc` | CppAD library folder, relative to `$HOME`; the first start generates the libraries (minutes) |
| `joint_names`, `foot_names` | Go2 names, order FL, FR, RL, RR | model joint and foot frame order |
| `friction_cone_regularization` | 25.0 | N², ε² of the smoothed cone |
| `friction_cone` | `ocs2` (`building_blocks` in `config/mpc.yaml`) | `building_blocks`: per-foot contact normal (eq:mpc-contact-normal) \| `ocs2`: normal z for every foot |
| `swing_trajectory_source` | `ocs2` | Swing-height reference of the normal-velocity constraint: `ocs2` (OCS2's swing spline, apex `swingHeight` above the lower endpoint) \| `locomotion_reference` (our swing curve, `SwingTrajectory`, with the foothold plan's per-swing apex `Foothold.swing_apex_height`; eq:mpc-swing-height-reference-ours). `locomotion_reference` needs `contact_constraints: building_blocks` and the foothold plan's terrain heights; without them OCS2's spline is used |
| `mpc_rate` | 100.0 | Hz |
| `foot_radius` | 0.02 | m, foot-sphere radius: foot-frame heights minus this are terrain heights |
| `foothold_mode` | `selected_point` | `selected_point` (XY touchdown cost toward one point) or `convex_region` (touchdown inside the planner's convex region; needs `terrain_source: foothold_plan` and `touchdown_xy_tracking: false`) |
| `foothold_region_footprint_radius`, `foothold_region_edge_margin` | .nan | m, r_patch and m_edge of the region constraint; required by `convex_region` |
| `foothold_region_barrier_weight`, `foothold_region_barrier_relaxation` | .nan | relaxed barrier w and delta (m) of the region constraint; required by `convex_region` |
| `swing_collision_avoidance` | false | SDF collision constraint on the foot and knee spheres of swing legs (inactive until an SDF input exists) |
| `swing_collision_knee_frames` | `FL_calf`, `FR_calf`, `RL_calf`, `RR_calf` | knee sphere frames, order FL, FR, RL, RR |
| `swing_collision_foot_radius`, `swing_collision_knee_radius`, `swing_collision_clearance` | .nan | m, r_l of each sphere and m_clr; required by `swing_collision_avoidance` |
| `swing_collision_barrier_weight`, `swing_collision_barrier_relaxation` | .nan | relaxed barrier w and delta (m) of the collision constraint; required by `swing_collision_avoidance` |

Weights, solver and MPC settings come from the task file; R is built from `R_f`, `R_v` and the foot Jacobian at the nominal posture.

### `mpc_reference` (reference generator)

Builds the MPC references each cycle: anchored at the estimated base pose, the commanded twist extrapolated over the 1 s horizon in the world frame, the standing joints, gravity-compensating stance forces and the contact modes. Composable node `terrain_aware_legged_mpc::MpcReferenceNode`; the design and its assumptions are in [`docs/mpc_references.md`](docs/mpc_references.md).

**Executable:** `mpc_reference_node`

**Publishers:**

- `mpc_target_trajectories` (`ocs2_msgs/msg/MpcTargetTrajectories`): Knot times, $\mathbf{x}_{\mathrm{ref}} \in \mathbb{R}^{24}$ and $\mathbf{u}_{\mathrm{ref}} \in \mathbb{R}^{24}$ (OCS2 centroidal layout), 68 knots, 100 Hz; the launch file remaps it to `/mpc_reference/target_trajectories`.
- `mpc_mode_schedule` (`ocs2_msgs/msg/ModeSchedule`): Contact switching times and modes over the horizon; remapped to `/mpc_reference/mode_schedule`.
- `mpc_reference_path` (`nav_msgs/msg/Path`): Reference base poses, in the odometry frame, for RViz; remapped to `/mpc_reference/path`.

**Subscribers:**

- `odometry` (`nav_msgs/msg/Odometry`): Base estimate; only the pose and stamp are used; best effort. The launch file remaps it to `/state_estimation/odom` (`odometry_topic:=/odom` for the OCS2 controller's estimator).
- `cmd_vel` (`geometry_msgs/msg/Twist`): Commanded $v_x$, $v_y$, $\omega_z$ in the base frame; zero after `command_timeout` (0.2 s) without a message; reliable. Remapped to `/cmd_vel`.

Knot times are on the odometry stamp's clock (simulation time in Gazebo).

The node builds only when `swing_leg_controller` is found (it is not in this workspace); the `mpc_reference` library and `test_motion_reference` always build.

## Build

The OCS2 build has frozen the development laptop; build one package at a time with few jobs:

```bash
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j4 colcon build --packages-select terrain_aware_legged_mpc --parallel-workers 1
source install/setup.bash
```

## Run

```bash
ros2 launch terrain_aware_legged_mpc mpc.launch.py odometry_topic:=state_estimation/odom
```

Arguments: `use_sim_time`, `namespace`, `parameters_file` (default `config/mpc.yaml`), `odometry_topic` (remapped onto `odom`). The node runs in the component container `mpc_container`.

## Test

```bash
colcon test --packages-select terrain_aware_legged_mpc --parallel-workers 1
colcon test-result --verbose
```

- `test_reference_manager`: contact modes, schedule history merge and stance prefix, template tiling, base trajectory, pose step, force sharing, yaw unwrapping against `moduloAngleWithReference`, terrain plane fit, pitch/roll against the normal, trajectory on the plane, support points, swing heights.
- `test_constraints_and_cost`: contact frame, friction cone, barrier, tracking residuals, input weight.
- `test_centroidal_observation`: explicit and OCS2 centroidal state agree to 1e-9; Euler rates match OCS2.
- `test_prediction_model`: `buildStateDerivative` matches `PinocchioCentroidalDynamics` to 1e-8; closed-form base inverse; RK2 step; foot positions.
- `test_building_block_terms`: each building-block term against its OCS2 class (dynamics linearization 1e-5, tracking cost 1e-9, friction cone and zero force on flat ground, terrain-normal cone, zero velocity).
- `test_message_conversions`: Euler, quaternion and matrix round trips, base/world rotations, joint-state reordering and errors, foothold plan.

### Reference generator

```bash
ros2 launch terrain_aware_legged_mpc mpc_reference.launch.py
```

Arguments: `odometry_topic` (default `/state_estimation/odom`), `cmd_vel_topic` (`/cmd_vel`), `contact_schedule_source` (`stance` or `gait_scheduler`), `use_sim_time` (`true`), `config_file` ([`config/mpc_reference.yaml`](config/mpc_reference.yaml)). Tests: `test_motion_reference`, and `test_reference_generator` when `swing_leg_controller` is found.

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) and [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python): build system for the C++ and Python parts.
- [rclcpp](https://github.com/ros2/rclcpp), `rclcpp_components`, [rclpy](https://github.com/ros2/rclpy): ROS 2 client libraries.
- OCS2 (`ocs2_core`, `ocs2_sqp`, `ocs2_centroidal_model`, `ocs2_legged_robot`, `ocs2_ros_interfaces`, `ocs2_msgs`) and Pinocchio.
- `traversability_aware_legged_interfaces` for the gait schedule, foothold plan and rigid-body state messages; `go2_description` (run time) for the task files and URDF.
- Eigen for the reference core; [`swing_leg_controller`](../swing_leg_controller/) (optional, its `GaitScheduler`) for `mpc_reference_node`.

## File Structure

```text
terrain_aware_legged_mpc/
├── CMakeLists.txt
├── package.xml
├── README.md
├── docs/
│   └── mpc_references.md         (design note: what the references are, interfaces, assumptions, comparison with OCS2)
├── terrain_aware_legged_mpc/     (Python core module, no ROS imports)
│   └── __init__.py
├── scripts/                      (Python node scripts)
├── include/terrain_aware_legged_mpc/   (C++ headers, pseudocode in the Doxygen comments)
├── src/                          (C++ sources: mpc_core library, MpcNode component)
├── pseudocode/                   (companion docs, one numbered block per function)
├── docs/                         (reviews and the OCS2 equivalence audit)
├── launch/mpc.launch.py
├── config/mpc.yaml
└── test/                         (gtests)
```

## Key Files

- [`include/terrain_aware_legged_mpc/`](include/terrain_aware_legged_mpc/): one header per diagram subcomponent, plus `MpcProblemTerms.hpp` (the building-block dynamics, cost and constraint classes); [`pseudocode/`](pseudocode/) holds the matching companions, starting at [`CentroidalObservation.md`](pseudocode/CentroidalObservation.md).
- [`src/MpcNode.cpp`](src/MpcNode.cpp): the node and its MPC loop.
- [`docs/ocs2_equivalence_audit.md`](docs/ocs2_equivalence_audit.md): which building block has an OCS2 counterpart and how they compare.
- [`config/mpc.yaml`](config/mpc.yaml), [`launch/mpc.launch.py`](launch/mpc.launch.py).
- [`docs/mpc_references.md`](docs/mpc_references.md), [`src/design.md`](src/design.md): the MPC reference generator (`MotionReference`, `ReferenceGenerator`, `MpcReferenceNode`), [`config/mpc_reference.yaml`](config/mpc_reference.yaml), [`launch/mpc_reference.launch.py`](launch/mpc_reference.launch.py).

## References

<!-- - [OCS2 options mapped to Underactuated Robotics](../docs/notes/ocs2-options-underactuated.md): the transcription, solver, model and MPC-execution choices for this package. -->

## Authors and Contributors

- Aidan Carrier
- Andrew Schwebel (MPC reference generator)

## License

MIT; see the repository [`LICENSE`](../LICENSE).
