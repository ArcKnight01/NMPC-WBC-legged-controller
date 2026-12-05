<h1 align="center">terrain_aware_legged_mpc</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Terrain-aware nonlinear model predictive control for the Unitree Go2: the optimal control problem formulation, its integration with OCS2 (SQP with HPIPM, the MPC-MRT interface) and generation of the optimized policy. The package contains a C++ ROS 2 component scaffold. It does not solve or publish policies yet.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python)

<p align="center"><img src="../docs/diagrams/components/MPC/mpc.svg" width="100%" alt="MPC component diagram: centroidal observation, references, the optimal control problem, the OCS2 SQP solver and the MPC-MRT interface" /></p>

**Implementation differences** (checked against the code on Dec 3rd, 2026). The diagram shows the target design; what runs in the Go2 Gazebo launch (`launch/go2_planner.launch.py` in traversability) differs:

- This package has no solver implementation yet. The MPC that runs is legubiao's `ocs2_quadruped_controller` (OCS2 `SqpMpc` + HPIPM); its settings match the diagram (dt 0.015 s, 1 SQP iteration, RK2, 1 s horizon, 100 Hz).
- The observation comes from OCS2's linear Kalman filter, not the State Estimation component.
- The mode schedule comes from `GaitManager`'s `gait.info` templates, selected through `/control_input`; swing is vertical only (`SwingTrajectoryPlanner`, 0.08 m) and there is no foothold input.
- Perceptive mode is off, so the terrain inputs are unused and the OCP is flat-ground.
- The twist enters through `TargetManager`'s own `/cmd_vel` subscription, and the policy is open-loop (`useFeedbackPolicy false`).

## Nodes

`terrain_aware_legged_mpc::MpcNode` is a composable `rclcpp` node named `mpc_node`. The topic names below are relative and can be remapped.

- Subscribes to `odom` (`nav_msgs/msg/Odometry`) for the base estimate.
- Subscribes to `joint_states` (`sensor_msgs/msg/JointState`) for joint positions and velocities.
- Subscribes to `cmd_vel` (`geometry_msgs/msg/Twist`) for the velocity command.
- Subscribes to one contact schedule source, chosen in the `MpcNode` constructor by commenting out the other:
  - option A (active): `gait_scheduler/gait_schedule` (`traversability_aware_legged_interfaces/msg/GaitSchedule`), the schedule that `locomotion_reference`'s foothold planner and swing controller also use;
  - option B: `mpc_mode_schedule` (`ocs2_msgs/msg/ModeSchedule`), an OCS2 gait template ( event times 0..T, mode sequence ) as OCS2's gait keyboard publisher sends, tiled over the horizon from t = 0.
- Advertises `mpc_policy` (`ocs2_msgs/msg/MpcFlattenedController`) for the whole policy.

Callbacks are empty. This scaffold does not create a timer, solve MPC, send torques, or publish placeholder policies. The measured-contact and foothold/swing subscriptions are deferred until their message contracts are defined. Planned contact mode is not a substitute for measured contact.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_aware_legged_mpc
source install/setup.bash
```

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) and [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python): build system for the C++ and Python parts.
- [rclcpp](https://github.com/ros2/rclcpp) and [rclpy](https://github.com/ros2/rclpy): ROS 2 client libraries.

Only the ROS message package `ocs2_msgs` is required by the scaffold. OCS2 solver libraries and Pinocchio are not linked.

## File Structure

```text
terrain_aware_legged_mpc/
├── CMakeLists.txt
├── package.xml
├── README.md
├── terrain_aware_legged_mpc/     (Python core module, no ROS imports)
│   └── __init__.py
├── scripts/                      (Python node scripts)
├── include/terrain_aware_legged_mpc/   (C++ headers)
├── src/                          (C++ sources)
├── launch/
├── config/
└── test/
```

Empty directories hold a `.gitkeep` so that git tracks them.

## Key Files

- [`package.xml`](package.xml): Package manifest.
- [`CMakeLists.txt`](CMakeLists.txt): Builds and installs the C++ and Python parts; commented lines show where nodes and tests are added.

## References

- [OCS2 options mapped to Underactuated Robotics](../docs/notes/ocs2-options-underactuated.md): the transcription, solver, model and MPC-execution choices for this package.

## Authors and Contributors

- Aidan Carrier

## License

MIT; see the repository [`LICENSE`](../LICENSE).
