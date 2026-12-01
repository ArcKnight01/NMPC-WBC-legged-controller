<h1 align="center">terrain_aware_legged_mpc</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3-3776AB" alt="Python 3" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Terrain-aware nonlinear model predictive control for the Unitree Go2: the optimal control problem formulation, its integration with OCS2 (SQP with HPIPM, the MPC-MRT interface) and generation of the optimized policy. The package is an empty mixed C++ and Python skeleton.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python)

## Nodes

None yet.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_aware_legged_mpc
source install/setup.bash
```

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html) and [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python): build system for the C++ and Python parts.
- [rclcpp](https://github.com/ros2/rclcpp) and [rclpy](https://github.com/ros2/rclpy): ROS 2 client libraries.

[OCS2](https://github.com/leggedrobotics/ocs2) and [Pinocchio](https://github.com/stack-of-tasks/pinocchio) are planned and not yet declared in `package.xml`.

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
