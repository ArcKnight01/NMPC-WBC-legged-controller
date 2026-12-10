<h1 align="center">terrain_aware_legged_wbc</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Terrain-aware nonlinear model predictive control and whole-body control for the Unitree Go2. The package is a mixed C++ and Python skeleton with a ROS 2 component scaffold, `WbcNode`.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python)

<p align="center"><img src="../docs/diagrams/components/WBC/wbc.svg" width="100%" alt="WBC component diagram: model evaluation, hard constraints, tracking tasks, the weighted QP and torque extraction" /></p>

**Implementation differences** (checked against the code on Dec 3rd, 2026). The diagram shows the target design; what runs in the Go2 Gazebo launch (`launch/go2_planner.launch.py` in traversability) differs:

- This package has only the node scaffold below; no WBC is computed yet. The WBC that runs is legubiao's `WeightedWbc` (qpOASES); its tasks, constraints, torque limits, $\mu = 0.3$, weights and swing gains match the diagram.
- The measured state comes from OCS2's linear Kalman filter, not the State Estimation component.
- The friction pyramid uses world $z$ with plain $\mu$, not the terrain normal.
- Each task's rows are scaled by $w$ before $\mathbf{H} = \mathbf{A}^{\top}\mathbf{A}$, so the effective weight is $w^2$; the diagram stacks $\sqrt{w}\,\mathbf{A}$ (weight $w$).
- A new cold-started QP is built every tick (nWSR 20), and the return code of `init()` is ignored, so failed solves are not rejected (the Solve Validity Check is proposed).
- legubiao's `StateOCS2` packs $\boldsymbol{\tau}_{\mathrm{ff}}$ with the MPC's $\mathbf{q}^*$, $\dot{\mathbf{q}}^*$, $k_p = 0$ and $k_d = 5.5$; that is the Joint-Level Control that runs.

## Nodes

`terrain_aware_legged_wbc::WbcNode` is a composable `rclcpp` node named `wbc_node`. The topic names below are relative and can be remapped.

- Subscribes to `mpc_policy` (`ocs2_msgs/msg/MpcFlattenedController`), the MRT side of the MPC: the optimized state $\mathbf{x}^{*}$, the optimized input $\mathbf{u}^{*} = (\mathbf{f}^{*}, \dot{\mathbf{q}}_j^{*})$ and the mode schedule. Reliable, transient local, depth 1, matching `MpcNode`'s publisher.
- Subscribes to `odom` (`nav_msgs/msg/Odometry`) for the base estimate.
- Subscribes to `joint_states` (`sensor_msgs/msg/JointState`) for joint positions and velocities.
- Advertises `ctrl_msgs/joint_effort_command` (`traversability_aware_legged_interfaces/msg/JointEffortCommand`): `torque`, the 12 feedforward joint torques $\boldsymbol{\tau}_{\mathrm{ff}} = \mathbf{z}^{*}[30{:}42]$, and `joint_rate_reference`, the policy's 12 planned joint rates $\dot{\mathbf{q}}_j^{*}$, in one message. Best effort, depth 1, matching the subscription in `execution_interface`. `execution_interface` sends them as the velocity target of the hardware's joint damping (legubiao's `StateOCS2` does the same with `default_kd`).
- Parameter `control_rate` (default 200.0 Hz, the Gazebo controller rate) sets the timer that runs the control update.
- Parameter `contact_frame_fallback` (default and `config/wbc.yaml`: `world_up`): with `contact_geometry: terrain`, a leg the policy plans in stance but whose measured contact is missing, stale or in swing, or whose touchdown map or normal is unavailable, gets the flat-ground contact frame ($\mathbf R_{WC} = \mathbf I$) for that tick and the reason is published on `~/status`; `reject` rejects the whole tick, as before. A rejected tick sends no torque, and 0.1 s of rejections made the execution interface zero all torques at the hand-off and the trot onset (run `go2_goal_navigation_custom_planner_20261209_184325`, nine gaps, fall).
- Parameter `clock_skew_tolerance` (default 0.0 s; 0.005 in `config/wbc.yaml`): how far an input stamp may lie ahead of the node's clock and still count as fresh. In simulation, stamps from the Gazebo clock arrive up to a few milliseconds ahead of the node's `/clock`, and a zero tolerance rejected them as future stamps.

The node evaluates the policy, assembles and solves the QP with qpOASES and publishes the torques; its parameters are in `config/wbc.yaml` and `config/wbc_commissioning.yaml`. `launch/wbc.launch.py` also takes `overlay_parameters_file`, loaded after `wbc.yaml`; `legged_controller_bringup` passes a profile's files this way. The terrain contact geometry input (normals, contact frames, $\mu$) is not consumed yet (see `docs/notes/mpc_wbc_gap_map_and_sim_findings_2026-12-06.md`).

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_aware_legged_wbc
source install/setup.bash
```

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) and [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python): build system for the C++ and Python parts.
- [rclcpp](https://github.com/ros2/rclcpp), [rclcpp_components](https://github.com/ros2/rclcpp/tree/jazzy/rclcpp_components) and [rclpy](https://github.com/ros2/rclpy): ROS 2 client libraries and component registration.
- `nav_msgs`, `sensor_msgs`, `std_msgs` and `ocs2_msgs`: the node's message types. OCS2 solver libraries, Pinocchio and qpOASES are not linked yet.

## File Structure

```text
terrain_aware_legged_wbc/
├── CMakeLists.txt
├── package.xml
├── README.md
├── terrain_aware_legged_wbc/     (Python core module, no ROS imports)
│   └── __init__.py
├── scripts/                      (Python node scripts)
├── include/terrain_aware_legged_wbc/   (C++ headers: WbcNode.hpp)
├── src/                          (C++ sources: WbcNode.cpp)
├── launch/
├── config/
└── test/
```

Empty directories hold a `.gitkeep` so that git tracks them.

## Key Files

- [`src/WbcNode.cpp`](src/WbcNode.cpp): The WBC component scaffold; [`include/terrain_aware_legged_wbc/WbcNode.hpp`](include/terrain_aware_legged_wbc/WbcNode.hpp) alongside.
- [`package.xml`](package.xml): Package manifest.
- [`CMakeLists.txt`](CMakeLists.txt): Builds and installs the C++ and Python parts; commented lines show where nodes and tests are added.

## Authors and Contributors

- Aidan Carrier

## License

MIT; see the repository [`LICENSE`](../LICENSE).
