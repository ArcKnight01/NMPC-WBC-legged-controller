<h1 align="center">traversability_aware_legged_interfaces</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="../../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

Custom ROS 2 interfaces (messages, services, actions) shared by the traversability-aware legged controller packages. It is an interface-only `ament_cmake` package with no code, built as [Creating custom msg and srv files](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html) describes.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [rosidl_default_generators](https://github.com/ros2/rosidl_defaults/tree/jazzy), `std_msgs`, `geometry_msgs`

## Interfaces

### Messages

- `traversability_aware_legged_interfaces/msg/RigidBodyState`: the quadruped's rigid-body state as one `float64[36] state` vector. It is a placeholder, laid out like legged_control's `rbdState`: base ZYX orientation and position, 12 joint positions, then base angular and linear velocity and 12 joint velocities. The field comments in `msg/RigidBodyState.msg` give the index ranges.
- `traversability_aware_legged_interfaces/msg/GaitSchedule`: the planned contact schedule from `gait_scheduler`: event times from the stamp and a 4-bit contact mask per phase (bit 3 FL ... bit 0 RR).
- `traversability_aware_legged_interfaces/msg/Foothold`: one foot's planned touchdown: `geometry_msgs/Point position` (m, odom frame, foot-frame origin including the height offset), `geometry_msgs/Vector3 normal` (unit terrain normal in the same frame), and `bool is_valid` (false for the flat-ground fallback, whose normal is +z).
- `traversability_aware_legged_interfaces/msg/FootholdPlan`: `std_msgs/Header header` (planning stamp and odom frame) and `Foothold[4] footholds`, ordered FL, FR, RL, RR. Each `Foothold` carries an optional `support_region` (`geometry_msgs/Point[]`, odom frame, counter-clockwise convex polygon), read by the MPC's `foothold_mode: convex_region`; empty means no region, and the foothold planner leaves it empty for now. The foothold planner publishes it on `/foothold_planner/foothold_plan`; custom MPC subscribes in its FootholdPlan terrain mode. It carries one foothold per leg and no touchdown time or phase index, so associating it with the leg's next touchdown remains a consumer responsibility.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select traversability_aware_legged_interfaces
source install/setup.bash
ros2 interface show traversability_aware_legged_interfaces/msg/RigidBodyState
```

## Usage

A package that uses these interfaces declares `<depend>traversability_aware_legged_interfaces</depend>` in `package.xml` and `find_package(traversability_aware_legged_interfaces REQUIRED)` in `CMakeLists.txt`.

- C++: `#include "traversability_aware_legged_interfaces/msg/rigid_body_state.hpp"`
- Python: `from traversability_aware_legged_interfaces.msg import RigidBodyState`

## Adding an interface

1. Add the file under `msg/`, `srv/` or `action/` (UpperCamelCase name, snake_case fields).
2. List it in `interface_files` in `CMakeLists.txt`.
3. For a type from another package (for example `std_msgs/Header`), add the package to `DEPENDENCIES` in `rosidl_generate_interfaces` and as a `<depend>` in `package.xml`. Both places are needed.

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html): build system.
- [rosidl_default_generators](https://github.com/ros2/rosidl_defaults/tree/jazzy) / `rosidl_default_runtime`: generate and run the C++ and Python message code.
- [common_interfaces](https://github.com/ros2/common_interfaces): `std_msgs` (`Header`) and `geometry_msgs` (`Point`, `Vector3`), field types of the messages above.
