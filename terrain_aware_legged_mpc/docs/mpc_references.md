# MPC References

Design note for the reference generator in `terrain_aware_legged_mpc`: what the MPC references are in this project, the formulation they follow, where the code lives, its interfaces, and the assumptions to check. Symbol-level documentation (signatures, equations, pseudocode) is in [`../src/design.md`](../src/design.md).

Paths starting with `traversability/` are in the traversability workspace (`src/quadruped_ros2_control`, `src/ocs2`), which vendors the running OCS2 controller.

## 1. What "MPC references" means here

The References & Observation sub-component of the Terrain-Aware Legged MPC turns the commanded twist, the estimated base state and the planned contact schedule into the quantities the MPC cost tracks:

- **Quantities.** The Desired State Trajectory $\mathbf{x}_{\mathrm{ref}}(t) \in \mathbb{R}^{24}$ and the Desired Input Trajectory $\mathbf{u}_{\mathrm{ref}}(t) \in \mathbb{R}^{24}$, packed as `ocs2::TargetTrajectories`, plus the mode schedule. Evidence: `docs/diagrams/components/DATA_DICTIONARY.md:915-917` (`xref`, `uref`, `targets`), `:893` (Contact Schedule Adapter), `:889-892` (Nominal Body Motion, Terrain-Relative Height & Attitude, Gravity-Compensating Input Reference, Target Trajectory Construction); the running cost $\ell = \tfrac12\|\mathbf{x}-\mathbf{x}_{\mathrm{ref}}\|_Q^2 + \tfrac12\|\mathbf{u}-\mathbf{u}_{\mathrm{ref}}\|_R^2 + \dots$ in `docs/diagrams/diagram_description.md:304`.
- **Body reference.** "The body reference is the integrated command, with a tentative terrain-relative height" (`diagram_description.md:286-288`), and the target design replaces the baseline's two-knot `TargetManager` with a "shared nominal body prediction" (`diagram_description.md:395`; also `docs/references/legged_control/docs/architecture.md:295`: the baseline is "a two-knot target, not an integrated reference").
- **Input reference.** $\mathbf{f}_{\mathrm{ref},i} = -m\mathbf{g}/N_{\mathrm{st}}$ for stance feet and $\mathbf{0}$ for swing feet (`diagram_description.md:290`).
- **Horizon.** 1.0 s with a 0.015 s SQP time step (`diagram_description.md:457`; `traversability/src/quadruped_ros2_control/descriptions/unitree/go2_description/config/ocs2/task.info:30,59`). The reference therefore has $N = \lceil 1.0 / 0.015 \rceil = 67$ intervals, 68 knots.
- **Rate.** The MPC runs at 100 Hz (`diagram_description.md:458`, `task.info:65`). The baseline rebuilds its target on every controller tick, before handing the observation to the MPC (`traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/src/control/CtrlComponent.cpp:101-123`). The node publishes at 100 Hz; in-process use can call it every tick.

## 2. State and input formulation

The skeleton has no code yet (`terrain_aware_legged_mpc/README.md:11`, "an empty mixed C++ and Python skeleton"), so the formulation comes from the diagrams, which use OCS2's centroidal model as legged_control does:

$$\mathbf{x} = (\mathbf{l}_G/m,\ \mathbf{k}_G/m,\ \mathbf{p}_b,\ \boldsymbol{\theta}_b,\ \mathbf{q}_j) \in \mathbb{R}^{24}, \qquad \mathbf{u} = (\mathbf{f}_{FL}, \mathbf{f}_{FR}, \mathbf{f}_{RL}, \mathbf{f}_{RR}, \dot{\mathbf{q}}_j) \in \mathbb{R}^{24}$$

Evidence: `diagram_description.md:280-284`; `DATA_DICTIONARY.md:97` (`xc`: "task.info state layout; (l_G/m, k_G/m, p_b, θ_b ZYX, q_j)") and `:111` (`us`: "12 world-frame contact forces + 12 joint velocities"); `task.info:1` (`centroidalModelType 0`, full centroidal dynamics). $\boldsymbol{\theta}_b$ is ZYX Euler (yaw, pitch, roll), legs FL, FR, RL, RR, and the mode is $8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}$ (`diagram_description.md:250`, `:415`).

## 3. Where the code lives and in which language

- **Package.** Inside `terrain_aware_legged_mpc`: the README's own component diagram lists the references as part of this package (`terrain_aware_legged_mpc/README.md:15`), the Reference Manager is a sub-component of the Terrain-Aware Legged MPC (`DATA_DICTIONARY.md:848-860`), and the skeleton's `CMakeLists.txt` marks where C++ nodes and tests are added.
- **Language.** C++. The reference is rebuilt every MPC cycle on the real-time path, and the in-process form is what an OCS2 `ReferenceManager` would call. The core is a ROS-free static library (`mpc_reference`, Eigen only); the node is a thin composable `rclcpp` wrapper, following the pattern of `swing_leg_controller` (`swing_leg_controller/CMakeLists.txt:25-58`). No Python was needed; the Python module of the skeleton is untouched.

## 4. Interfaces

**Inputs**

- Estimated base pose, `nav_msgs/Odometry`, remapped from `odometry`. Default `/state_estimation/odom` (the state estimation node's output topic, `state_estimation/README.md:43` on `feat/state-estimation`); `/odom` for the OCS2 controller's own estimator. Only the pose and the stamp are used, so the twist frame (`base` or `world`) does not matter.
- Commanded twist, `geometry_msgs/Twist`, remapped from `cmd_vel` (default `/cmd_vel`, the trajectory follower's output, `diagram_description.md:42`). `linear.x`, `linear.y` and `angular.z` are used, as in the baseline (`TargetManager.cpp:51-55`).
- Planned contact schedule: `swing_leg_controller::GaitScheduler::buildLegPhases( time )` (`swing_leg_controller/include/swing_leg_controller/GaitScheduler.h:21-24`), sampled over the horizon when `contact_schedule_source` is `gait_scheduler`. No node publishes a contact schedule yet (the swing node publishes only `swing_joint_references`, `swing_leg_controller/src/SwingLegNode.cpp:147`).

**Outputs**

- `/mpc_reference/target_trajectories`, `ocs2_msgs/MpcTargetTrajectories`: knot times, $\mathbf{x}_{\mathrm{ref}}$ and $\mathbf{u}_{\mathrm{ref}}$. This is the message OCS2's `RosReferenceManager` subscribes to on `<prefix>_mpc_target` (`traversability/src/ocs2/ocs2_ros_interfaces/src/synchronized_module/RosReferenceManager.cpp:85-86`), so a remap is all an OCS2-based MPC node needs.
- `/mpc_reference/mode_schedule`, `ocs2_msgs/ModeSchedule`: switching times and modes over the horizon (`RosReferenceManager.cpp:67-68`, `<prefix>_mode_schedule`).
- `/mpc_reference/path`, `nav_msgs/Path`: the reference base poses, for RViz.

The same data is available in-process through `ReferenceGenerator::buildReferenceTrajectory`, which an OCS2 `ReferenceManager` can call directly without a topic.

## 5. How the reference is built

Each cycle, from the latest estimate $(t_0, \mathbf{p}_0, \psi_0, \theta_0, \phi_0)$ and command $(\mathbf{v}_H, \omega)$, at the knots $t_k = t_0 + kT/N$ with $s = t_k - t_0$:

- $\psi(s) = \psi_0 + \omega s$ (unwrapped yaw).
- $\mathbf{p}_{xy}(s) = \mathbf{p}_{0,xy} + s\,\mathrm{sinc}(\omega s/2)\,\mathbf{R}(\psi_0 + \omega s/2)\,\mathbf{v}_H$, the exact integral of the commanded twist (a straight line for $\omega = 0$, an arc otherwise).
- $(z, \theta, \phi)(s)$: a linear blend from the estimate to $(h_{\mathrm{support}} + z_{\mathrm{nom}}, \theta_{\mathrm{terrain}}, \phi_{\mathrm{terrain}})$ over `posture_convergence_time`.
- $\mathbf{l}_G/m = (\mathbf{R}(\psi(s))\mathbf{v}_H, 0)$, $\mathbf{k}_G/m = \mathbf{0}$, $\mathbf{q}_j = \mathbf{q}_{\mathrm{stand}}$.
- $\mathbf{u}_{\mathrm{ref}}$: $f_{i,z} = mg/N_{\mathrm{st}}$ on stance feet, zero on swing feet, $\dot{\mathbf{q}}_j = \mathbf{0}$.
- Modes at the knots from the contact schedule, and switching times refined between knots by bisection.

## 6. Terrain awareness

The design calls the terrain-relative height and attitude "tentative" (`DATA_DICTIONARY.md:890`, `diagram_description.md:286`) and stages terrain after a flat-ground baseline (`diagram_description.md:426`). Now: the core takes a `TerrainReference` (support height, pitch, roll) and the nominal height and attitude follow it; the node passes flat ground (height 0, pitch 0, roll 0), which reproduces the baseline's fixed 0.35 m height. Left as a hook: filling `TerrainReference` from the elevation map or the Terrain Processing component (support height under the base, slope along and across the heading), and time-varying terrain along the horizon. Terrain parameters for constraints (touchdown positions, contact frames) are out of scope here and belong with the foothold plan (`DATA_DICTIONARY.md:921`).

## 7. Comparison with the OCS2 controller's targets

Recorded run `ctrl_builtin_wp_1` (OCS2 controller with its own estimator, waypoint following, 90 s): its `/odom` and `/cmd_vel` were replayed through the node (8675 references at 100 Hz, sim time), and each reference was compared with a line-by-line port of `TargetManager::update` (`TargetManager.cpp:39-86`, `TargetManager.h:32-52`) on the same pose and command, interpolated linearly at the same knots as OCS2's `TargetTrajectories` does.

| Quantity | Difference (median / p95 / max) | Cause |
|---|---|---|
| Anchor $x, y, \psi$ at $t_0$ | < 2.4e-7 m or rad | none (float32 rounding of `MpcState`) |
| Yaw over the horizon | < 6.5e-7 rad | none |
| Joints | < 6e-8 rad | none |
| $x, y$, zero command | < 7.5e-9 m | none |
| $x, y$, turning | 3.8 mm / 34 mm / 35 mm | arc here; OCS2's end target is the straight tangent, $\approx v\omega T^2/2$ = 37.5 mm at 0.5 m/s, 0.15 rad/s |
| $\mathbf{l}_G/m$ | 7.5 mm/s / 68 mm/s / 70 mm/s | here the velocity turns with the reference yaw; OCS2 keeps the initial direction and rotates by the full ZYX attitude (a vertical component when pitched) |
| $z$, pitch, roll in the first 0.2 s | 3.1 mm / 11 mm / 282 mm; up to 0.06 rad | blend from the estimate here; OCS2 jumps to 0.35 m, 0, 0 (the 282 mm is the robot lying down at the start) |
| $z$, pitch, roll after 0.2 s | < 6e-9 | none |
| $\mathbf{u}_{\mathrm{ref}}$ | 148.1 N total vertical force here, zeros in `TargetManager` | OCS2's tracking cost ignores the target input and recomputes `weightCompensatingInput` from the contact flags (`traversability/src/quadruped_ros2_control/controllers/ocs2_quadruped_controller/include/ocs2_quadruped_controller/interface/cost/LeggedRobotQuadraticTrackingCost.h:64-67`), which is what this reference sends |

79 of 8675 references (0.9 %) used a different command from the bag's latest `/cmd_vel` within 0.2 s, because of message arrival timing at the timeout boundary; these were compared with the command the node actually used.

## 8. Assumptions

Each one is a guess from the repository, to be corrected in review.

1. "MPC references" means the References & Observation block's Target Trajectories ($\mathbf{x}_{\mathrm{ref}}, \mathbf{u}_{\mathrm{ref}}$) and mode schedule, not the observation (the Centroidal Observation and State Normalization stay with the MPC).
2. The MPC uses OCS2's 24-dimensional centroidal state and input, in OCS2's order, with legs FL, FR, RL, RR and ZYX Euler angles.
3. Horizon 1.0 s, knot spacing at most 0.015 s, published at 100 Hz, as the OCS2 Go2 configuration.
4. The reference is anchored at the estimate each cycle ($x$, $y$, yaw, and $z$, pitch, roll at $t_0$), with no memory of the previous reference. OCS2's `TargetManager` does the same for $x$, $y$, yaw.
5. Height, pitch and roll go from the estimate to nominal over 0.2 s, rather than jumping as OCS2 does; `posture_convergence_time: 0` restores OCS2's behaviour.
6. The command is planar ($v_x$, $v_y$, $\omega_z$) in the heading frame (the base frame rotated by yaw only); pitch and roll do not tilt it, and `linear.z`, `angular.x`, `angular.y` are ignored.
7. The commanded twist is held constant over the horizon (no acceleration limits or path preview from the trajectory follower).
8. A `cmd_vel` older than 0.2 s is replaced by zero, as OCS2's `TargetManager` does.
9. $\mathbf{k}_G/m$ is zero in the reference, as in OCS2's `TargetManager`, even when turning.
10. The standing joints are OCS2's `defaultJointState` (0, 0.72, -1.44 per leg) and the mass is the Go2 URDF total, 15.098 kg.
11. Knot times are on the odometry stamp's clock (ROS time; simulation time in Gazebo). The OCS2 controller counts its own observation time from zero, so a consumer must use the same clock.
12. The default estimate topic is `/state_estimation/odom`; only the pose is read.
13. The default contact schedule is all-stance, and `gait_scheduler` samples Matt's `GaitScheduler` with its own gait parameters. The gait clock starts at the first odometry stamp, so it is not synchronized with a running `swing_leg_node` (which starts at its own construction time).
14. Terrain enters only as a support height and nominal pitch and roll; flat ground until terrain processing exists.
15. The outputs use OCS2's messages (`ocs2_msgs`) rather than a new interface package, and float32 precision in `MpcState` is acceptable.
16. The branch is based on `main`, as asked, although `docs/coding-standards/devops.md` says feature branches start from `devel`.
