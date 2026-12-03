<h1 align="center">terrain_aware_legged_mpc</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Terrain-aware nonlinear model predictive control for the Unitree Go2: the optimal control problem formulation, its integration with OCS2 (SQP with HPIPM, the MPC-MRT interface) and generation of the optimized policy. The package is a mixed C++ and Python skeleton; so far it holds the MPC reference generator (the References block: target trajectories and mode schedule from the estimated state, the commanded twist and the contact schedule).

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python), [Eigen](https://eigen.tuxfamily.org/), [OCS2](https://github.com/leggedrobotics/ocs2) (`ocs2_msgs`), [`swing_leg_controller`](../swing_leg_controller/)

<p align="center"><img src="../docs/diagrams/components/Terrain_Aware_Legged_MPC/terrain_aware_legged_mpc.svg" width="100%" alt="Terrain-Aware Legged MPC component diagram: centroidal observation, references, the optimal control problem, the OCS2 SQP solver and the MPC-MRT interface" /></p>

**Implementation differences** (checked against the code on Dec 3rd, 2026). The diagram shows the target design; what runs in the Go2 Gazebo launch (`launch/go2_planner.launch.py` in traversability) differs:

- This package has no MPC yet, only the reference generator, and nothing launches it with the controller. The MPC that runs is legubiao's `ocs2_quadruped_controller` (OCS2 `SqpMpc` + HPIPM); its settings match the diagram (dt 0.015 s, 1 SQP iteration, RK2, 1 s horizon, 100 Hz).
- The observation comes from OCS2's linear Kalman filter, not the State Estimation component.
- The mode schedule comes from `GaitManager`'s `gait.info` templates, selected through `/control_input`; swing is vertical only (`SwingTrajectoryPlanner`, 0.08 m) and there is no foothold input.
- Perceptive mode is off, so the terrain inputs are unused and the OCP is flat-ground.
- The twist enters through `TargetManager`'s own `/cmd_vel` subscription, and the policy is open-loop (`useFeedbackPolicy false`).

## Nodes

### `mpc_reference`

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

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_aware_legged_mpc
source install/setup.bash
```

## Usage

```bash
ros2 launch terrain_aware_legged_mpc mpc_reference.launch.py
```

Arguments: `odometry_topic` (default `/state_estimation/odom`), `cmd_vel_topic` (`/cmd_vel`), `contact_schedule_source` (`stance` or `gait_scheduler`), `use_sim_time` (`true`), `config_file`. Unit tests, with no ROS running:

```bash
colcon test --packages-select terrain_aware_legged_mpc && colcon test-result --verbose
```

## Configuration

- [`config/mpc_reference.yaml`](config/mpc_reference.yaml): Rate, command timeout, horizon and time step, nominal height and posture convergence time, mass, standing joints, contact schedule source and gait (the values of the OCS2 Go2 configuration and of `swing_leg_controller/config/gait.yaml`).

## Launch Files

- [`launch/mpc_reference.launch.py`](launch/mpc_reference.launch.py): The `mpc_reference` node in a component container, with the topic remappings above.

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) and [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python): build system for the C++ and Python parts.
- [rclcpp](https://github.com/ros2/rclcpp) and [rclpy](https://github.com/ros2/rclpy): ROS 2 client libraries; [rclcpp_components](https://github.com/ros2/rclcpp/tree/jazzy/rclcpp_components) for the composable node.
- [Eigen](https://eigen.tuxfamily.org/): vectors and matrices in the reference core.
- [geometry_msgs and nav_msgs](https://github.com/ros2/common_interfaces): the twist, odometry and path messages.
- [ocs2_msgs](https://github.com/leggedrobotics/ocs2): `MpcTargetTrajectories` and `ModeSchedule`, built from the OCS2 sources in the traversability workspace.
- [`swing_leg_controller`](../swing_leg_controller/): its `GaitScheduler` library supplies the contact schedule.
- [ament_cmake_gtest](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_gtest): unit tests.

The OCS2 solver libraries and [Pinocchio](https://github.com/stack-of-tasks/pinocchio) are planned and not yet declared in `package.xml`.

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
├── include/terrain_aware_legged_mpc/   (C++ headers)
│   ├── ReferenceTypes.hpp
│   ├── MotionReference.hpp
│   ├── ReferenceGenerator.hpp
│   └── MpcReferenceNode.hpp
├── src/                          (C++ sources)
│   ├── design.md
│   ├── MotionReference.cpp
│   ├── ReferenceGenerator.cpp
│   └── MpcReferenceNode.cpp
├── launch/
│   └── mpc_reference.launch.py
├── config/
│   └── mpc_reference.yaml
└── test/
    ├── test_motion_reference.cpp
    └── test_reference_generator.cpp
```

Empty directories hold a `.gitkeep` so that git tracks them.

## Key Files

- [`package.xml`](package.xml): Package manifest.
- [`CMakeLists.txt`](CMakeLists.txt): Builds and installs the C++ and Python parts; commented lines show where nodes and tests are added.
- [`docs/mpc_references.md`](docs/mpc_references.md): What the MPC references are, their formulation and interfaces, the assumptions, and the comparison with OCS2's `TargetManager`.
- [`src/design.md`](src/design.md): Types, functions, equations and pseudocode of the reference generator and its node.
- [`include/terrain_aware_legged_mpc/ReferenceGenerator.hpp`](include/terrain_aware_legged_mpc/ReferenceGenerator.hpp): The ROS-free generator an OCS2 reference manager can call in-process; building blocks in [`MotionReference.hpp`](include/terrain_aware_legged_mpc/MotionReference.hpp).
- [`src/MpcReferenceNode.cpp`](src/MpcReferenceNode.cpp): The node.

## References

- [OCS2 options mapped to Underactuated Robotics](../docs/notes/ocs2-options-underactuated.md): the transcription, solver, model and MPC-execution choices for this package.

## Authors and Contributors

- Aidan Carrier
- Andrew Schwebel (MPC reference generator)

## License

MIT; see the repository [`LICENSE`](../LICENSE).
