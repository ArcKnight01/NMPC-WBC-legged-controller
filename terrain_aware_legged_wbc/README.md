<h1 align="center">terrain_aware_legged_wbc</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Terrain-aware nonlinear model predictive control and whole-body control for the Unitree Go2. The package is an empty mixed C++ and Python skeleton.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python)

<p align="center"><img src="../docs/diagrams/components/Terrain_Aware_Legged_WBC/terrain_aware_legged_wbc.svg" width="100%" alt="Terrain-Aware Legged WBC component diagram: model evaluation, hard constraints, tracking tasks, the weighted QP and torque extraction" /></p>

**Implementation differences** (checked against the code on Dec 3rd, 2026). The diagram shows the target design; what runs in the Go2 Gazebo launch (`launch/go2_planner.launch.py` in traversability) differs:

- This package has no code yet. The WBC that runs is legubiao's `WeightedWbc` (qpOASES); its tasks, constraints, torque limits, $\mu = 0.3$, weights and swing gains match the diagram.
- The measured state comes from OCS2's linear Kalman filter, not the State Estimation component.
- The friction pyramid uses world $z$ with plain $\mu$, not the terrain normal.
- Each task's rows are scaled by $w$ before $\mathbf{H} = \mathbf{A}^{\top}\mathbf{A}$, so the effective weight is $w^2$; the diagram stacks $\sqrt{w}\,\mathbf{A}$ (weight $w$).
- A new cold-started QP is built every tick (nWSR 20), and the return code of `init()` is ignored, so failed solves are not rejected (the Solve Validity Check is proposed).
- legubiao's `StateOCS2` packs $\boldsymbol{\tau}_{\mathrm{ff}}$ with the MPC's $\mathbf{q}^*$, $\dot{\mathbf{q}}^*$, $k_p = 0$ and $k_d = 5.5$; that is the Joint-Level Control that runs.

## Nodes

None yet.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_aware_legged_wbc
source install/setup.bash
```

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) and [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python): build system for the C++ and Python parts.
- [rclcpp](https://github.com/ros2/rclcpp) and [rclpy](https://github.com/ros2/rclpy): ROS 2 client libraries.

## File Structure

```text
terrain_aware_legged_wbc/
├── CMakeLists.txt
├── package.xml
├── README.md
├── terrain_aware_legged_wbc/     (Python core module, no ROS imports)
│   └── __init__.py
├── scripts/                      (Python node scripts)
├── include/terrain_aware_legged_wbc/   (C++ headers)
├── src/                          (C++ sources)
├── launch/
├── config/
└── test/
```

Empty directories hold a `.gitkeep` so that git tracks them.

## Key Files

- [`package.xml`](package.xml): Package manifest.
- [`CMakeLists.txt`](CMakeLists.txt): Builds and installs the C++ and Python parts; commented lines show where nodes and tests are added.

## Authors and Contributors

- Aidan Carrier

## License

MIT; see the repository [`LICENSE`](../LICENSE).
