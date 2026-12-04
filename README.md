<h1 align="center">Model-Based Locomotion and Waypoint Tracking for a Unitree Go2 on Rough and Loose Terrain using a NMPC Whole-Body Controller in ROS2</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="docs/"><img src="https://img.shields.io/badge/docs-view-brightgreen" alt="Documentation" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

A nonlinear model predictive controller (NMPC) and whole-body controller (WBC) in ROS 2 for the Unitree Go2, tracking waypoints from the companion EECE5554 planner, [traversability](https://gitlab.com/eece5554_rsn_project/traversability), over rough and loose terrain. Created for the EECE5550 Mobile Robotics course final project at Northeastern University.

**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html)

**Documentation:** [docs/](docs/)

<p align="center"><img src="docs/diagrams/high_level/go2_highlevel_grouped.svg" width="100%" alt="High-level dataflow of the Go2 stack: sensors, state estimation, elevation mapping, path planning, trajectory following, locomotion reference, MPC, WBC and execution" /></p>

**Implementation differences** (checked against the code on Dec 3rd, 2026). The diagram shows the target design; what runs in the Go2 Gazebo launch (`launch/go2_planner.launch.py` in [traversability](https://gitlab.com/eece5554_rsn_project/traversability)) differs:

- **Locomotion:** legubiao's `ocs2_quadruped_controller` runs the MPC (OCS2 SQP + HPIPM), the WBC (`WeightedWbc`, qpOASES) and the joint command packing. The MPC (`terrain_aware_legged_mpc`) and WBC (`terrain_aware_legged_wbc`) packages have no code yet. Perceptive mode is off, so no terrain data reaches the controller.
- **State estimation:** OCS2's linear Kalman filter publishes `/odom` and, through its `QuadrupedVisualizer`, the odom → base TF. The error-state EKF is not merged, and no visual-inertial odometry runs.
- **odom_to_tf_ros2:** only `path_planner.launch.py use_odom_to_tf:=true` starts it; the Go2 planner launch does not.
- **Elevation mapping:** elevation_mapping_cupy runs (the `elevation_mapping_cupy` alternative diagram), and the planner reads the `traversability` layer of its raw map. `traversability_costmap` is not in the launch.
- **Trajectory Follower:** the Go2 default is `controller: pd`; curvature feedforward and predictive braking run only with `feedforward_pd`.
- **Locomotion Reference:** gait and swing come from OCS2's `GaitManager` and `SwingTrajectoryPlanner`, and `/cmd_vel` goes straight to OCS2's `TargetManager`. [`swing_leg_controller`](swing_leg_controller/) has a gait scheduler, Raibert footholds and swing trajectories, but no launch starts it and its foothold selector is empty. Terrain Processing and the granular contact model are not implemented.

## Table of Contents

- [Nodes](#nodes)
- [Installation](#installation)
- [Build](#build)
- [Usage](#usage)
- [Dependencies](#dependencies)
- [File Structure](#file-structure)
- [Key Files](#key-files)
- [References](#references)
- [Authors and Contributors](#authors-and-contributors)
- [License](#license)
- [Notes](#notes)

## Nodes

- [`state_estimation`](state_estimation/README.md#nodes): `state_estimation` (contact-aided EKF for the floating base; publishes `nav_msgs/Odometry` on `/odom` for the OCS2 controller's `FromOdomTopic`), `ground_truth` (Gazebo base pose as `/ground_truth/odom`), and the test drivers `drive_robot` and `waypoint_follower`.
- `swing_leg_controller` (package [`swing_leg_controller`](swing_leg_controller/)): a composable node (`swing_leg_controller::SwingLegNode`) that subscribes to `/odom`, `/cmd_vel`, `/joint_states` and `/control_input` and publishes the gait schedule and the swing-leg references on `/swing_leg_controller/gait_schedule` and `/swing_leg_controller/swing_references`, from a phase-offset gait scheduler, Raibert footholds and swing trajectories. The package also has a `FootholdSelector` and a `TerrainMap` (with tests) for non-flat terrain, not yet used by the node. Its messages come from `swing_leg_controller_interfaces`, which is not in this repository yet. No Go2 launch starts it yet.
- `execution_interface` (package [`execution_interface`](execution_interface/)): forwards the WBC torques from `/ctrl_msgs/torque_output` to the Gazebo effort controller on `/effort_controller/commands`; `scripts/connect_controller.sh` and `config/execution_interface.yaml` set up the controller.

[`terrain_aware_legged_mpc`](terrain_aware_legged_mpc/README.md) and [`terrain_aware_legged_wbc`](terrain_aware_legged_wbc/README.md) are package skeletons (mixed C++ and Python, `ament_cmake` with `ament_cmake_python`) with no nodes yet. [`traversability_aware_legged_interfaces`](interfaces/traversability_aware_legged_interfaces/README.md) is an interface-only package (no nodes) holding the custom messages, currently `msg/RigidBodyState` (a placeholder `float64[36]` state vector).

## Installation

### Requirements

- Ubuntu 24.04
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [colcon](https://colcon.readthedocs.io/)
- [rosdep](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html) (initialized before use)
- Git

### Clone Repository

Into a new colcon workspace:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/ArcKnight01/NMPC-WBC-legged-controller.git
```

Contributors with an SSH key on GitHub can clone with `git clone git@github.com:ArcKnight01/NMPC-WBC-legged-controller.git` instead.

Or as part of the [traversability](https://gitlab.com/eece5554_rsn_project/traversability) workspace, which lists this repository (on `main`) in its `traversability.repos`. From the root of a traversability clone:

```bash
vcs import src < traversability.repos
```

This clones it into `src/NMPC-WBC-legged-controller/`, where the traversability repository's `.gitignore` keeps it out of that repository.

### Install Dependencies

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-up-to swing_leg_controller terrain_aware_legged_mpc terrain_aware_legged_wbc traversability_aware_legged_interfaces
source install/setup.bash
```

In the traversability workspace, run the same `colcon build` command from the root of the traversability clone.

`state_estimation` needs `go2_description` from [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control) (vendored in the traversability workspace); from the root of the traversability clone:

```bash
colcon build --symlink-install --packages-up-to state_estimation
```

## Usage

- `state_estimation`: running the estimator, feeding the OCS2 controller (`estimator_type`), the shadow-mode comparison with the controller's own estimator and the scripted simulation runs are in [`state_estimation/README.md`](state_estimation/README.md#usage).

## Dependencies

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html): Build system (`swing_leg_controller/package.xml`).
- [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python), [rclcpp](https://github.com/ros2/rclcpp) and [rclpy](https://github.com/ros2/rclpy): Python build support and client libraries (`terrain_aware_legged_mpc/package.xml`, `terrain_aware_legged_wbc/package.xml`).
- [rosidl_default_generators](https://github.com/ros2/rosidl_defaults/tree/jazzy) and `rosidl_default_runtime`: Message code generation (`interfaces/traversability_aware_legged_interfaces/package.xml`).
- [ament_lint_auto](https://github.com/ament/ament_lint) and `ament_lint_common`: Linters, for tests only.
- [ament_python](https://docs.ros.org/en/jazzy/How-To-Guides/Developing-a-ROS-2-Package.html), [Pinocchio](https://github.com/stack-of-tasks/pinocchio), [NumPy](https://numpy.org/), `go2_description` and `ros_gz_bridge`: Build type and main dependencies of `state_estimation`; the full list is in [`state_estimation/README.md`](state_estimation/README.md#dependencies) and [`state_estimation/package.xml`](state_estimation/package.xml).

The EECE5550 proposal plans for [OCS2](https://github.com/leggedrobotics/ocs2), [Pinocchio](https://github.com/stack-of-tasks/pinocchio), [qpOASES](https://github.com/coin-or/qpOASES) and ROS 2 Control; of these only Pinocchio is declared in a manifest yet (`state_estimation/package.xml`).

## File Structure

```text
NMPC-WBC-legged-controller/
├── docs/
│   ├── changelog/            (changelog.md: one entry per change)
│   ├── claude-prompts.md
│   ├── coding-standards/     (copy of ArcKnight01/coding-standards: code, README, design-doc, diagram and devops format guides)
│   ├── diagrams/             (system_level/, high_level/, components/, low_level/, exports/; archive/ holds superseded diagrams)
│   ├── notes/                (ocs2-options-underactuated.md: OCS2 options mapped to Underactuated Robotics)
│   ├── references/
│   │   ├── legged_control/   (study of qiayuanl/legged_control: design.md per package, docs/architecture.md, docs/diagrams/)
│   │   ├── pdfs/
│   │   └── tex/              (eece5550/ and master/ bibliographies, each with a .tex listing every entry)
│   ├── researchpapers.md
│   └── Useful Information.md
├── execution_interface/       (C++ package: src/execution_interface.cpp, config/, scripts/connect_controller.sh)
├── interfaces/
│   └── traversability_aware_legged_interfaces/  (interface-only package: msg/RigidBodyState.msg)
├── state_estimation/          (contact-aided EKF for the Go2 base, ament_python: robot model, filter, nodes, launch, tools, tests)
├── swing_leg_controller/      (C++ package: include/, src/, config/ gait, geometry and swing YAML, launch/, test/)
├── terrain_aware_legged_mpc/  (mixed C++ and Python package skeleton: include/, src/, scripts/, Python module, launch/, config/, test/)
├── terrain_aware_legged_wbc/  (mixed C++ and Python package skeleton: include/, src/, scripts/, Python module, launch/, config/, test/)
├── LICENSE
└── README.md
```

## Key Files

- [`execution_interface/src/execution_interface.cpp`](execution_interface/src/execution_interface.cpp): The torque-forwarding node; [`config/execution_interface.yaml`](execution_interface/config/execution_interface.yaml) and [`scripts/connect_controller.sh`](execution_interface/scripts/connect_controller.sh) alongside.
- [`state_estimation/README.md`](state_estimation/README.md): Package README of the state estimator (nodes, `FromOdomTopic` integration, configuration); its robot model (URDF loading, forward and inverse kinematics) is in [`state_estimation/state_estimation/robot_model/`](state_estimation/state_estimation/robot_model/design.md).
- [`swing_leg_controller/src/SwingLegNode.cpp`](swing_leg_controller/src/SwingLegNode.cpp): The swing-leg node; [`launch/swing_leg_controller.launch.py`](swing_leg_controller/launch/swing_leg_controller.launch.py) and [`config/`](swing_leg_controller/config/) alongside.
- [`terrain_aware_legged_mpc/README.md`](terrain_aware_legged_mpc/README.md): Package README of the terrain-aware NMPC (OCP formulation, OCS2 integration with SQP / HPIPM and the MPC-MRT interface, optimized policy generation); [`package.xml`](terrain_aware_legged_mpc/package.xml) and [`CMakeLists.txt`](terrain_aware_legged_mpc/CMakeLists.txt) alongside.
- [`terrain_aware_legged_wbc/README.md`](terrain_aware_legged_wbc/README.md): Package README of the terrain-aware NMPC and whole-body controller; [`package.xml`](terrain_aware_legged_wbc/package.xml) and [`CMakeLists.txt`](terrain_aware_legged_wbc/CMakeLists.txt) alongside.
- [`interfaces/traversability_aware_legged_interfaces/msg/RigidBodyState.msg`](interfaces/traversability_aware_legged_interfaces/msg/RigidBodyState.msg): Placeholder rigid-body state message (`float64[36] state`, legged_control's `rbdState` layout); package [`README.md`](interfaces/traversability_aware_legged_interfaces/README.md), [`package.xml`](interfaces/traversability_aware_legged_interfaces/package.xml) and [`CMakeLists.txt`](interfaces/traversability_aware_legged_interfaces/CMakeLists.txt) alongside.
- [`docs/claude-prompts.md`](docs/claude-prompts.md): Claude Code prompts for onboarding (repository context and environment audit) and for pre-merge compliance review against the latest `main` standards.
- [`docs/coding-standards/code_format.md`](docs/coding-standards/code_format.md): Code format for Python, C++ and ROS 2; [`example_format.py`](docs/coding-standards/example_format.py) is a short example. The other guides there cover READMEs, design documents, diagrams and DevOps.
- [`docs/diagrams/system_level/go2_system_level.svg`](docs/diagrams/system_level/go2_system_level.svg): System-level Go2 diagram, one box per component with only the data passed between them; `.drawio` source alongside.
- [`docs/diagrams/high_level/go2_highlevel_grouped.svg`](docs/diagrams/high_level/go2_highlevel_grouped.svg): High-level Go2 dataflow for both courses (shown above); `.drawio` source alongside.
- [`docs/diagrams/low_level/go2_lowlevel_combined.svg`](docs/diagrams/low_level/go2_lowlevel_combined.svg): All low-level component diagrams combined.
- [`docs/diagrams/components/`](docs/diagrams/components/): One diagram per high-level group (Sensors through Execution Interface), named after the group; sub-component diagrams nest under `subcomponents/` and alternative designs under `alternatives/`. Its [`README.md`](docs/diagrams/components/README.md) gives the tree and naming rules; [`DATA_DICTIONARY.md`](docs/diagrams/components/DATA_DICTIONARY.md) lists every box and data object. EECE5550 blocks are orange.
- [`docs/diagrams/archive/`](docs/diagrams/archive/): Superseded diagrams, not used: the flat per-component set replaced on Dec 3rd, 2026 (`pre_hierarchy_revision_2026-12-02/`), the earlier dataflow diagrams and the EECE5550 and EECE5554 proposal diagrams.
- [`docs/diagrams/exports/`](docs/diagrams/exports/): PDF and PNG exports of every diagram, and `all_diagrams.pdf` with each diagram on its own landscape letter page.
- [`docs/diagrams/diagram_description.md`](docs/diagrams/diagram_description.md): What each diagram block does and the open design questions.
- [`docs/references/tex/eece5550/`](docs/references/tex/eece5550/): EECE5550 bibliography (`references_eece5550.bib`, `reference_eece5550.tex`); [`master/`](docs/references/tex/master/) holds the full project bibliography.
- [`docs/references/legged_control/docs/architecture.md`](docs/references/legged_control/docs/architecture.md): How qiayuanl/legged_control (the NMPC + WBC stack that `quadruped_ros2_control`'s `ocs2_quadruped_controller` ports to ROS 2) works, its mathematics, a comparison with our diagrams, and which `quadruped_ros2_control` packages to reuse. Per-package [`design.md`](docs/references/legged_control/design.md) files and [diagrams](docs/references/legged_control/docs/diagrams/README.md) alongside.
- [`docs/notes/ocs2-options-underactuated.md`](docs/notes/ocs2-options-underactuated.md): The transcription, solver, integrator, constraint, model, contact and MPC-execution options OCS2 offers, each mapped to Tedrake's Underactuated Robotics notes, and the MPC decisions they leave open.
- [`docs/researchpapers.md`](docs/researchpapers.md): Index of the Research Papers Drive folder, cited in IEEE style.
- [`docs/Useful Information.md`](docs/Useful%20Information.md): Links to related controllers, mapping, SLAM and planning projects.
- [`docs/changelog/changelog.md`](docs/changelog/changelog.md): One entry per change, newest first.

## References

- [legged_control](https://github.com/qiayuanl/legged_control): NMPC, WBC, state estimation and sim2real framework for legged robots based on OCS2 and ros-controls; the architecture this project follows.
- [Walking in Narrow Spaces: Safety-Critical Locomotion Control for Quadrupedal Robots with Duality-Based Optimization — Liao et al. (2023)](https://doi.org/10.1109/IROS55552.2023.10341896)
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control): ROS 2 control framework for quadruped robots, including the Unitree Go2; used for comparison.
- [OCS2](https://github.com/leggedrobotics/ocs2): Optimal control for switched systems.
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio): Rigid-body dynamics and their analytical derivatives.
- [qpOASES](https://github.com/coin-or/qpOASES): Parametric active-set quadratic programming.

The diagrams, format guides, bibliographies and shared documents in `docs/` are copies; their maintained versions are in [traversability](https://gitlab.com/eece5554_rsn_project/traversability) `docs/`, [EECE555x_Project_Diagrams](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams) and [coding-standards](https://github.com/ArcKnight01/coding-standards).

## Authors and Contributors

- Aidan Carrier
- Andrew Schwebel
- Matt Geisel

## License

This repository is licensed under the [MIT License](LICENSE).

## Notes

- The diagrams show the target design; the notes under the high-level diagram above list where the running stack differs.
