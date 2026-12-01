# Design

Contains an NMPC–WBC locomotion control stack for quadrupeds built on OCS2 and `ros_control`, with state estimation, simulation and Unitree hardware support.

This folder mirrors the package layout of [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control/tree/a7f381c0367e98e31c01336e678eef47e304d40d) at `a7f381c` and holds only its documentation; source links point to that commit on GitHub. A local checkout is at `traversability/src/reference/legged_control/` (gitignored, reference only).

## File Structure

```text
legged_control/
├── design.md
├── README.md
├── LICENSE
├── docs/
│   ├── architecture.md
│   ├── diagrams/
│   ├── system_diagram.png
│   └── tasks.png
├── legged_common/
├── legged_control/          (metapackage)
├── legged_controllers/
├── legged_estimation/
├── legged_examples/
│   └── legged_unitree/
│       ├── legged_unitree_description/
│       └── legged_unitree_hw/
├── legged_gazebo/
├── legged_hw/
├── legged_interface/
├── legged_wbc/
└── qpoases_catkin/          (third-party wrapper: fetches and builds qpOASES)
```

## Topics

### Subdirectories

- [`legged_common/`](legged_common/design.md): Defines the hybrid-joint and contact-sensor `ros_control` interfaces and the URDF generation script.
- `legged_control/`: Metapackage listing the stack; no source and no `design.md`.
- [`legged_controllers/`](legged_controllers/design.md): Hosts the NMPC–WBC `ros_control` controller and the goal / `cmd_vel` target publisher.
- [`legged_estimation/`](legged_estimation/design.md): Estimates the floating-base state (linear Kalman filter, or ground truth from a topic).
- [`legged_interface/`](legged_interface/design.md): Formulates the OCS2 optimal control problem (centroidal dynamics, costs, constraints, swing trajectories, gait schedule).
- [`legged_wbc/`](legged_wbc/design.md): Solves the weighted or hierarchical whole-body QP for accelerations, contact forces and torques.
- [`legged_hw/`](legged_hw/design.md): Provides the robot hardware base class and the real-time read–update–write loop.
- [`legged_gazebo/`](legged_gazebo/design.md): Implements the Gazebo `RobotHWSim` plugin for hybrid joints, IMU and contacts.
- [`legged_examples/legged_unitree/legged_unitree_hw/`](legged_examples/legged_unitree/legged_unitree_hw/design.md): Implements the Unitree A1 / Aliengo / Go1 hardware interface over the Unitree legged SDK.
- [`legged_examples/legged_unitree/legged_unitree_description/`](legged_examples/legged_unitree/legged_unitree_description/design.md): Contains the Unitree xacro descriptions, meshes and simulation launch file.
- `qpoases_catkin/`: Catkin package that downloads and builds qpOASES (`FetchContent`) for `legged_wbc`.

### Documentation

- [`docs/architecture.md`](docs/architecture.md): Package roles, data flow, mathematics and comparison with the project architecture.
- [`docs/diagrams/`](docs/diagrams/): High-level and per-component diagrams of this stack.
- [`README.md`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/README.md): Upstream installation, quick start and framework overview.

## Notes

- ROS 1 Noetic, built with catkin tools; nothing here builds in the ROS 2 workspace (`src/reference/COLCON_IGNORE`).
- Depends on OCS2 (`ocs2_legged_robot_ros` and its dependencies, `ocs2_sqp`, `ocs2_self_collision`), Pinocchio and hpp-fcl, and qpOASES.
- Upstream is no longer maintained (README notice); this checkout is github.com/qiayuanl/legged_control `master` at a7f381c, kept for reference only.
