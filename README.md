<h1 align="center">Model-Based Locomotion and Waypoint Tracking for a Unitree Go2 on Rough and Loose Terrain using a NMPC Whole-Body Controller in ROS2</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="docs/"><img src="https://img.shields.io/badge/docs-view-brightgreen" alt="Documentation" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

A nonlinear model predictive controller (NMPC) and whole-body controller (WBC) in ROS 2 for the Unitree Go2, tracking waypoints from the companion EECE5554 planner, [traversability](https://gitlab.com/eece5554_rsn_project/traversability), over rough and loose terrain. Created for the EECE5550 Mobile Robotics course final project at Northeastern University.


**Key Dependencies:** [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/), [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html)

**Documentation:** The documentation for this collection of packages is located here in the [docs/](docs/) folder. Additional documentation is contained within those folders. The code in this repository aligns with a specific code format. Python methods and classes follow NumPy docstring convention, and C++ functions and classes have Doxygen code comments, which is for intellisense.

**High Level Diagram**
<p align="center"><img src="docs/diagrams/high_level/go2_highlevel_grouped.svg" width="100%" alt="High-level dataflow of the Go2 stack: sensors, state estimation, elevation mapping, path planning, trajectory following, locomotion reference, MPC, WBC and execution" /></p>

## Table of Contents

- [Nodes](#nodes)
- [Installation](#installation)
- [Build](#build)
- [Usage](#usage)
- [Dependencies](#dependencies)
- [File Structure](#file-structure)
- [Key Files](#key-files)
- [References](#references)
- [Demonstration Videos](#demonstration-videos)
- [Authors and Contributors](#authors-and-contributors)
- [License](#license)
- [Notes](#notes)
- [Related Repositories](#related-repositories)

## ROS2 Packages in this Repository

Packages in this repository are [Python C++ combined](https://roboticsbackend.com/ros2-package-for-both-python-and-cpp-nodes/)packages, meaning that they can contain both Python nodes or C++ nodes.

- [`state_estimation`](state_estimation/README.md#nodes): `state_estimation` (contact-aided EKF for the floating base; publishes `nav_msgs/Odometry` on `/odom` for the OCS2 controller's `FromOdomTopic`), `ground_truth` (Gazebo base pose as `/ground_truth/odom`), and the test drivers `drive_robot` and `waypoint_follower`.
- [`locomotion_reference`](locomotion_reference/): three composable nodes with standalone executables, each with its own launch file and YAML in `config/`; no Go2 launch starts them yet. See its [README](locomotion_reference/README.md).
  - `gait_scheduler`: publishes the planned contact schedule (`traversability_aware_legged_interfaces/GaitSchedule`) on `/gait_scheduler/gait_schedule`; stand, walk or trot (`gait.preset`, settable at run time); defaults to OCS2's trot.
  - `foothold_planner`: from the gait schedule, `/state_estimation/odom`, `/cmd_vel` and the elevation map (`/elevation_mapping_node/elevation_map_raw`), places a Raibert foothold per leg and moves it to the best nearby spot on the terrain (`RaibertHeuristics`, `FootholdSelector`, `TerrainMap`); publishes the next touchdown points (12 values, odom) on `/foothold_planner/footholds`.
  - `swing_leg_controller`: from the gait schedule, the footholds, `/state_estimation/odom` and `/joint_states`, builds swing trajectories and solves leg inverse kinematics (Pinocchio); publishes 12 joint angles on `/swing_leg_controller/joint_positions`.
- [`legged_controller_bringup`](legged_controller_bringup/README.md): no nodes of its own; `launch/controller_stack.launch.py` starts the estimator, gait scheduler, MPC, WBC and execution interface with a parameter profile of `config/presets/` (`default`, the tuned settings, named robust until 2026-12-17; `experimental`; `blind`; `baseline_legubiao`; `baseline_hybrid`) and per-run settings `odom_frame`, `foothold_planner` and `terrain` (retired profiles are archived in `legged_controller_bringup/docs/archive/`).
- `execution_interface` (package [`execution_interface`](execution_interface/)): forwards the WBC command from `ctrl_msgs/joint_effort_command` (`traversability_aware_legged_interfaces/JointEffortCommand`: 12 torques and 12 joint-rate references) to the Gazebo controllers on `/effort_controller/commands` and `/velocity_controller/commands`, and publishes the hardware PD gains on `/kp_controller/commands` and `/kd_controller/commands`; `scripts/connect_controller.sh` and `config/execution_interface.yaml` set up the controller.

- [`terrain_aware_legged_mpc`](terrain_aware_legged_mpc/README.md): composable node `terrain_aware_legged_mpc::MpcNode`. Subscribes to `odom`, `joint_states`, `cmd_vel`, and optionally `gait_scheduler/gait_schedule` and `foothold_planner/foothold_plan`, solves on a 100 Hz timer and publishes the policy (`ocs2_msgs/MpcFlattenedController`) on `mpc_policy`. Its headers declare the reference manager, observation, cost, constraints, prediction model, OCS2 problem and solver, with design companions in `pseudocode/`.
- [`terrain_aware_legged_wbc`](terrain_aware_legged_wbc/README.md): composable node `terrain_aware_legged_wbc::WbcNode`, a separate node from the MPC. Subscribes to `mpc_policy`, `odom`, `joint_states`, `state_estimation/measured_contact` and optionally the elevation map; publishes `ctrl_msgs/joint_effort_command` (`JointEffortCommand`) and `~/status`. Implements the constraints, cost and qpOASES QP assembly, with design companions in `pseudocode/`.
- `mpc_reference` (package [`terrain_aware_legged_mpc`](terrain_aware_legged_mpc/README.md), executable `mpc_reference_node`): subscribes to `odometry` (`/state_estimation/odom` in its launch file) and `cmd_vel`, and publishes the MPC target trajectories (`ocs2_msgs/MpcTargetTrajectories`), the mode schedule (`ocs2_msgs/ModeSchedule`) and the reference path at 100 Hz. No Go2 launch starts it yet. Builds only when `swing_leg_controller` is found.

[`traversability_aware_legged_interfaces`](interfaces/traversability_aware_legged_interfaces/README.md) is an interface-only package (no nodes) holding the custom messages: `msg/GaitSchedule` (event times and 4-bit contact masks) and `msg/RigidBodyState` (a placeholder `float64[36]` state vector).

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

Each package declares every dependency in its `package.xml`, so this installs the system ones (apt: ROS 2 packages, Eigen, Boost, Pinocchio, grid_map, Gazebo bridges, Python libraries). OCS2, `qpoases_colcon`, `control_input_msgs`, `go2_description` and `gz_quadruped_playground` have no rosdep key: they are built from source and must already be in `src/` (the traversability workspace's `vcs import` puts them there), or `rosdep install` stops at "Cannot locate rosdep definition". To see what would be installed without installing it:

```bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy --simulate
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-up-to locomotion_reference terrain_aware_legged_mpc terrain_aware_legged_wbc traversability_aware_legged_interfaces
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

- [ament_cmake](https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Documentation.html): Build system (every C++ package).
- [ament_cmake_python](https://github.com/ament/ament_cmake/tree/jazzy/ament_cmake_python), [rclcpp](https://github.com/ros2/rclcpp) and [rclpy](https://github.com/ros2/rclpy): Python build support and client libraries (`terrain_aware_legged_mpc/package.xml`, `terrain_aware_legged_wbc/package.xml`).
- [rosidl_default_generators](https://github.com/ros2/rosidl_defaults/tree/jazzy) and `rosidl_default_runtime`: Message code generation (`interfaces/traversability_aware_legged_interfaces/package.xml`).
- [ament_lint_auto](https://github.com/ament/ament_lint) and `ament_lint_common`: Linters, for tests only.
- [ament_python](https://docs.ros.org/en/jazzy/How-To-Guides/Developing-a-ROS-2-Package.html), [Pinocchio](https://github.com/stack-of-tasks/pinocchio), [NumPy](https://numpy.org/), `go2_description` and `ros_gz_bridge`: Build type and main dependencies of `state_estimation`; the full list is in [`state_estimation/README.md`](state_estimation/README.md#dependencies) and [`state_estimation/package.xml`](state_estimation/package.xml).

- [OCS2](https://github.com/leggedrobotics/ocs2) (`ocs2_core`, `ocs2_oc`, `ocs2_mpc`, `ocs2_sqp`, `ocs2_robotic_tools`, `ocs2_pinocchio_interface`, `ocs2_centroidal_model`, `ocs2_legged_robot`, `ocs2_msgs`), [Eigen](https://eigen.tuxfamily.org/) and Boost: MPC (`terrain_aware_legged_mpc/package.xml`); OCS2 is built from source. Boost is found explicitly because `ocs2_core` links Boost components without exporting them.
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio), [qpOASES](https://github.com/coin-or/qpOASES) (as `qpoases_colcon`, built from source) and Eigen: WBC (`terrain_aware_legged_wbc/package.xml`).
- Pinocchio, [grid_map](https://github.com/ANYbotics/grid_map), Eigen and `rclcpp_components`: `locomotion_reference/package.xml`.

## File Structure

```text
NMPC-WBC-legged-controller/
├── docs/
│   ├── changelog/            (changelog.md: one entry per change)
│   ├── docs/notes/agents/claude-prompts.md
│   ├── coding-standards/     (copy of ArcKnight01/coding-standards: code, README, design-doc, diagram and devops format guides)
│   ├── diagrams/             (system_level/, high_level/, components/, low_level/, exports/; archive/ holds superseded diagrams)
│   ├── notes/                (ocs2-options-underactuated.md: OCS2 options mapped to Underactuated Robotics)
│   ├── references/
│   │   ├── kinematics_dynamics/ (Python Pinocchio reference: fk/ik/id/fd for the Go2)
│   │   ├── legged_control/   (study of qiayuanl/legged_control: design.md per package, docs/architecture.md, docs/diagrams/)
│   │   ├── pdfs/
│   │   └── tex/              (eece5550/ and master/ bibliographies, each with a .tex listing every entry)
│   ├── researchpapers.md
│   └── Useful Information.md
├── execution_interface/       (C++ package: src/execution_interface.cpp, config/, scripts/connect_controller.sh)
├── interfaces/
│   └── traversability_aware_legged_interfaces/  (interface-only package: msg/GaitSchedule.msg, msg/RigidBodyState.msg)
├── legged_controller_bringup/ (launch/controller_stack.launch.py and config/profiles/<profile>/: named parameter profiles of the custom stack)
├── locomotion_reference/      (C++ package: gait_scheduler, foothold_planner and swing_leg_controller components in src/nodes/, their ROS-free cores in src/<node>/, docs/ and pseudocode/ companions, config/, launch/, test/)
├── state_estimation/          (contact-aided EKF for the Go2 base, ament_python: robot model, filter, nodes, launch, tools, tests)
├── terrain_aware_legged_mpc/  (mixed C++ and Python package: MpcNode and the MPC implementation in src/, headers in include/, pseudocode/ companions, scripts/, Python module, launch/, config/, test/)
├── terrain_aware_legged_wbc/  (mixed C++ and Python package: WbcNode and the WBC implementation in src/, headers in include/, pseudocode/ companions, scripts/, Python module, launch/, config/, test/)
├── LICENSE
└── README.md
```

## Key Files

- [`execution_interface/src/execution_interface.cpp`](execution_interface/src/execution_interface.cpp): The torque-forwarding node; [`config/execution_interface.yaml`](execution_interface/config/execution_interface.yaml) and [`scripts/connect_controller.sh`](execution_interface/scripts/connect_controller.sh) alongside.
- [`state_estimation/README.md`](state_estimation/README.md): Package README of the state estimator (nodes, `FromOdomTopic` integration, configuration); its robot model (URDF loading, forward and inverse kinematics) is in [`state_estimation/state_estimation/robot_model/`](state_estimation/state_estimation/robot_model/design.md).
- [`locomotion_reference/src/nodes/`](locomotion_reference/src/nodes/): The three locomotion reference nodes (`GaitScheduler.cpp`, `FootholdPlanner.cpp`, `SwingLegControllerNode.cpp`), each documenting its topics in its header; launch files in [`launch/`](locomotion_reference/launch/) and parameters in [`config/`](locomotion_reference/config/).
- [`terrain_aware_legged_mpc/README.md`](terrain_aware_legged_mpc/README.md): Package README of the terrain-aware NMPC (OCP formulation, OCS2 integration with SQP / HPIPM, optimized policy generation); [`package.xml`](terrain_aware_legged_mpc/package.xml) and [`CMakeLists.txt`](terrain_aware_legged_mpc/CMakeLists.txt) alongside.
- [`terrain_aware_legged_wbc/README.md`](terrain_aware_legged_wbc/README.md): Package README of the terrain-aware NMPC and whole-body controller; [`package.xml`](terrain_aware_legged_wbc/package.xml) and [`CMakeLists.txt`](terrain_aware_legged_wbc/CMakeLists.txt) alongside.
- [`interfaces/traversability_aware_legged_interfaces/msg/RigidBodyState.msg`](interfaces/traversability_aware_legged_interfaces/msg/RigidBodyState.msg): Placeholder rigid-body state message (`float64[36] state`, legged_control's `rbdState` layout); package [`README.md`](interfaces/traversability_aware_legged_interfaces/README.md), [`package.xml`](interfaces/traversability_aware_legged_interfaces/package.xml) and [`CMakeLists.txt`](interfaces/traversability_aware_legged_interfaces/CMakeLists.txt) alongside.
<!-- - [`docs/notes/agents/claude-prompts.md`](../../docs/notes/agents/claude-prompts.md): Claude Code prompts for onboarding (repository context and environment audit) and for pre-merge compliance review against the latest `main` standards. -->
- [`docs/coding-standards/code_format.md`](docs/coding-standards/code_format.md): Code format for Python, C++ and ROS 2; [`example_format.py`](docs/coding-standards/example_format.py) is a short example. The other guides there cover READMEs, design documents, diagrams and DevOps.
- [`docs/diagrams/system_level/go2_system_level.svg`](docs/diagrams/system_level/go2_system_level.svg): System-level Go2 diagram, one box per component with only the data passed between them; `.drawio` source alongside.
- [`docs/diagrams/high_level/go2_highlevel_grouped.svg`](docs/diagrams/high_level/go2_highlevel_grouped.svg): High-level Go2 dataflow for both courses (shown above); `.drawio` source alongside.
- [`docs/diagrams/low_level/go2_lowlevel_combined.svg`](docs/diagrams/low_level/go2_lowlevel_combined.svg): All low-level component diagrams combined.
- [`docs/diagrams/components/`](docs/diagrams/components/): One diagram per high-level group (Sensors through Execution Interface), named after the group; sub-component diagrams nest under `subcomponents/` and alternative designs under `alternatives/`. Its [`README.md`](docs/diagrams/components/README.md) gives the tree and naming rules; [`DATA_DICTIONARY.md`](docs/diagrams/components/DATA_DICTIONARY.md) lists every box and data object. EECE5550 blocks are orange.
- [`docs/diagrams/archive/`](docs/diagrams/archive/): Superseded diagrams, not used: the flat per-component set replaced on Dec 3rd, 2026 (`pre_hierarchy_revision_2026-12-02/`), the earlier dataflow diagrams and the EECE5550 and EECE5554 proposal diagrams.
- [`docs/diagrams/exports/`](docs/diagrams/exports/): PDF and PNG exports of every diagram, and `all_diagrams.pdf` with each diagram on its own landscape letter page.
- [`docs/diagrams/diagram_description.md`](docs/diagrams/diagram_description.md): What each diagram block does and the open design questions.
- [`docs/references/tex/eece5550/`](docs/references/tex/eece5550/): EECE5550 bibliography (`references_eece5550.bib`, `reference_eece5550.tex`); [`master/`](docs/references/tex/master/) holds the full project bibliography.
- [`docs/references/kinematics_dynamics/`](docs/references/kinematics_dynamics/README.md): Python (Pinocchio) reference for Go2 forward and inverse kinematics and dynamics (`fk_reference.py`, `ik_reference.py`, `id_reference.py`, `fd_reference.py`), based on the G1 IK in sslab_rl_deployment `PythonIK_Code`; each file runs a self-check.
- [`docs/references/legged_control/docs/architecture.md`](docs/references/legged_control/docs/architecture.md): How qiayuanl/legged_control (the NMPC + WBC stack that `quadruped_ros2_control`'s `ocs2_quadruped_controller` ports to ROS 2) works, its mathematics, a comparison with our diagrams, and which `quadruped_ros2_control` packages to reuse. Per-package [`design.md`](docs/references/legged_control/design.md) files and [diagrams](docs/references/legged_control/docs/diagrams/README.md) alongside.
<!-- - [`docs/notes/ocs2-options-underactuated.md`](docs/notes/ocs2-options-underactuated.md): The transcription, solver, integrator, constraint, model, contact and MPC-execution options OCS2 offers, each mapped to Tedrake's Underactuated Robotics notes, and the MPC decisions they leave open. -->
- [`docs/researchpapers.md`](docs/researchpapers.md): Index of the Research Papers Drive folder, cited in IEEE style.
<!-- - [`docs/Useful Information.md`](docs/Useful%20Information.md): Links to related controllers, mapping, SLAM and planning projects. -->
<!-- - [`docs/changelog/changelog.md`](docs/changelog/changelog.md): One entry per change, newest first. -->

## References

- [legged_control](https://github.com/qiayuanl/legged_control): NMPC, WBC, state estimation and sim2real framework for legged robots based on OCS2 and ros-controls; the architecture this project follows.
- [Walking in Narrow Spaces: Safety-Critical Locomotion Control for Quadrupedal Robots with Duality-Based Optimization — Liao et al. (2023)](https://doi.org/10.1109/IROS55552.2023.10341896)
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control): ROS 2 control framework for quadruped robots, including the Unitree Go2; used as a baseline comparison.
- [OCS2](https://github.com/leggedrobotics/ocs2): Optimal control for switched systems.
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio): Rigid-body dynamics and their analytical derivatives.
  - [Coal]()
- [qpOASES](https://github.com/coin-or/qpOASES): Parametric active-set quadratic programming.

The diagrams, format guides, bibliographies and shared documents in `docs/` are copies; their maintained versions are in [traversability](https://gitlab.com/eece5554_rsn_project/traversability) `docs/`, [EECE555x_Project_Diagrams](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams) and [coding-standards](https://github.com/ArcKnight01/coding-standards).

## Demonstration Videos
Below are simulation runs of the Unitree Go2. Each thumbnail links to the corresponding YouTube video:

| Run | Embedded Video | Summary |
|----|---|---|
| **Gazebo Simulation** | [![Gazebo Simulation](https://img.youtube.com/vi/nXRkz19xFPk/0.jpg)](https://www.youtube.com/watch?v=nXRkz19xFPk) | Terrain-aware locomotion with our MPC-WBC controller implementation in Gazebo |
| **RViz Simulation** | [![RViz Simulation](https://img.youtube.com/vi/U1N4qltKPI4/0.jpg)](https://www.youtube.com/watch?v=U1N4qltKPI4) | Terrain-aware locomotion with our MPC-WBC controller implementation, shown in RViz |
| **Ground Truth Comparison** | [![Ground Truth Comparison](https://img.youtube.com/vi/42eAqV6dmxg/0.jpg)](https://www.youtube.com/watch?v=42eAqV6dmxg) | Gazebo comparison against ground truth |
| **Baseline Comparison** | [![Baseline Comparison](https://img.youtube.com/vi/Q3RKv7Lc4uk/0.jpg)](https://www.youtube.com/watch?v=Q3RKv7Lc4uk) | Gazebo comparison against the Legubiao quadruped_ros2_control baseline |

## Authors and Contributors

- Aidan Carrier
- Andrew Schwebel
- Matt Geisel

## License

This repository is licensed under the [MIT License](LICENSE).


**Implementation differences** (checked against the code on Dec 3rd, 2026). The diagram shows the target design; what runs in the Go2 Gazebo launch (`launch/go2_planner.launch.py` in [traversability](https://gitlab.com/eece5554_rsn_project/traversability)) differs:

- **Locomotion:** legubiao's `ocs2_quadruped_controller` runs the MPC (OCS2 SQP + HPIPM), the WBC (`WeightedWbc`, qpOASES) and the joint command packing. Our own MPC (`terrain_aware_legged_mpc`, OCS2 SQP problem with solver tests) and WBC (`terrain_aware_legged_wbc`, qpOASES QP assembly, cost and constraints) are implemented and run through `legged_controller_bringup/launch/controller_stack.launch.py`, but the Go2 planner launch does not use them. Perceptive mode is off, so no terrain data reaches the controller.
- **State estimation:** OCS2's linear Kalman filter publishes `/odom` and, through its `QuadrupedVisualizer`, the odom → base TF. The error-state EKF is not merged, and no visual-inertial odometry runs.
- **odom_to_tf_ros2:** only `path_planner.launch.py use_odom_to_tf:=true` starts it; the Go2 planner launch does not.
- **Elevation mapping:** elevation_mapping_cupy runs (the `elevation_mapping_cupy` alternative diagram), and the planner reads the `traversability` layer of its raw map. `traversability_costmap` is not in the launch.
- **Trajectory Follower:** the Go2 default is `controller: pd`; curvature feedforward and predictive braking run only with `feedforward_pd`.
- **Locomotion Reference:** gait and swing come from OCS2's `GaitManager` and `SwingTrajectoryPlanner`, and `/cmd_vel` goes straight to OCS2's `TargetManager`. [`locomotion_reference`](locomotion_reference/) has its own gait scheduler, terrain-aware foothold planner and swing-leg controller, but no Go2 launch starts them. Terrain Processing and the granular contact model are not implemented.


## Notes

- The diagrams show the target design; the notes under the high-level diagram above list where the running stack differs.
- Each package keeps its open work in `<package>/docs/<package>.handoff.md` and its open review findings in
  `<package>/docs/<package>.audit.md` (traversability's `docs/handoffs/README.md` and `docs/audits/AUDIT.md` index both repositories).

Conventions shared by state estimation, the locomotion reference, the MPC and the WBC:

- **Frames.** `odom` is the world frame W (z up, drifting, REP 105); `base` is the body frame B. Footholds and the terrain map are planned in the level heading frame (yaw-only rotation of the base).
- **Leg order.** FL, FR, RL, RR everywhere. Joints per leg: hip, thigh, calf (12 joints).
- **Contact mask.** One integer per phase: bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. It equals the OCS2 mode number, so the `GaitSchedule` message and the MPC's mode schedule share it.
- **Rigid-body state (36),** the format of legged_control, quadruped_ros2_control and our `RigidBodyState.msg`: ( θ ZYX yaw-pitch-roll, p, q_j (12), ω in W, v in W, q̇_j (12) ).
- **MPC (OCS2 centroidal) state and input (24 each):** x = ( h_G/m linear and angular (6), p (3), θ ZYX (3), q_j (12) ); u = ( contact forces, 3 per foot (12), joint velocities (12) ).
- **Foot frame.** The Go2 foot frame is the centre of the 0.02 m foot sphere, so a foothold height is terrain height + 0.02 m.

## Related Repositories

- [traversability](https://gitlab.com/eece5554_rsn_project/traversability): Companion EECE5554 workspace with the elevation mapping, path planner and trajectory follower that feed this controller, and the Gazebo launches that run it.
- [EECE555x Project Diagrams](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams): Source of the architecture diagrams in [`docs/diagrams/`](docs/diagrams/) and the equation references, with their generator.

### Foothold and external odometry diagnostics

The state estimator can append the cumulative sequential external-odometry increment-gate rejection count to `/state_estimation/innovation`. Set `publishers.innovation.include_odometry_rejection_count` to `true` to enable the sixth field. See the topic contract.

The foothold planner can publish per-tick height-query and fallback counts on `/foothold_planner/query_counts`. Set `publishers.query_counts.topic_name` to enable it and `inferred_layer` to the matching mapper mask when available.
