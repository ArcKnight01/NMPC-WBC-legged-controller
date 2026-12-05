# Log

Newest first. One entry per commit on `main`; "no commit" marks work outside the repository or not yet committed.

- Dec 4th, 2026 (commit: 9b35784, merge of origin/devel ebe4be0 into local devel 0b317a8):
    - Merged without conflicts; the two sides touch different files.
    - ebe4be0 (geisel-m), "Add locomotion_reference: gait scheduler, footholds planner, swing leg controller": `swing_leg_controller/` replaced by `locomotion_reference/` with three nodes (`gait_scheduler`, `footholds_planner`, `swing_leg_controller`); new `traversability_aware_legged_interfaces/msg/GaitSchedule.msg`; `execution_interface` forwards only 12 finite torques and sends zero torques once if the WBC goes silent; `docs/notes/ros_topics.md` added.
    - 0b317a8, "mpc": `docs/references/pdfs/qpOASES_user_manual.pdf`; empty MPC headers (`CentroidalObservation`, `OptimalControlProblem`, `ReferenceManager`, `TrajectoryReferenceGeneration`) and a commented `ConstraintsManager.hpp` (friction-cone outline); `terrain_aware_legged_mpc/pseudocode/old_traj_ref`; `terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md` and `wbc_pseudo.py`; comment-only TODOs in `MpcNode.cpp` and `WbcNode.cpp`.
    - Not built or tested after the merge.

- Dec 4th, 2026 (commit: b4f6e4b, "Add the WbcNode component scaffold to terrain_aware_legged_wbc"):
    - `terrain_aware_legged_wbc/`: `include/terrain_aware_legged_wbc/WbcNode.hpp` and `src/WbcNode.cpp`, a composable node `wbc_node` scaffolded like `MpcNode`. Subscribes to `mpc_policy` (`ocs2_msgs/msg/MpcFlattenedController`, the MRT input: optimized state, optimized input and mode schedule; reliable, transient local, depth 1), `odom` and `joint_states`; advertises `ctrl_msgs/torque_output` (`std_msgs/msg/Float64MultiArray`, the 12 feedforward torques; best effort, depth 1, as `execution_interface` subscribes). A `control_rate` parameter (200 Hz) drives an empty `controlUpdate()`; all callbacks are empty. Inputs and outputs follow the WBC component diagram and its data dictionary; the terrain contact geometry and measured-contact inputs are TODOs.
    - `CMakeLists.txt` builds and registers `wbc_node_component`; `package.xml` adds `rclcpp_components`, `nav_msgs`, `sensor_msgs`, `std_msgs` and `ocs2_msgs`; `README.md` documents the node.
    - Checked: builds with colcon on Jazzy (no warnings) against the traversability workspace's `ocs2_msgs`; `ros2 component standalone` loads it, and `ros2 node info` lists the three subscriptions and the torque publisher; `control_rate` reads 200.0.

- Dec 4th, 2026 (no commit):
    - Added `interfaces/traversability_aware_legged_interfaces/`: an interface-only `ament_cmake` package created with `ros2 pkg create` and set up as in the Jazzy "Creating custom msg and srv files" tutorial. `package.xml` has `rosidl_default_generators` (buildtool), `rosidl_default_runtime` (exec) and `member_of_group rosidl_interface_packages`, MIT. `CMakeLists.txt` lists the interface files explicitly for `rosidl_generate_interfaces` and exports `rosidl_default_runtime`. The package has a `README.md`.
    - Added `msg/RigidBodyState.msg`: a placeholder `float64[36] state` vector. Its comments give the layout of legged_control's `rbdState` (`legged_estimation/StateEstimateBase`) for 12 joints: base ZYX orientation, base position, joint positions, then base angular velocity, base linear velocity and joint velocities.
    - `README.md`: the package added to Nodes, Build, Dependencies, File Structure and Key Files.
    - Before adding it, checked for existing interface packages for legged robots. None is in this repository or in `docs/references/legged_control`; the legged_control reference uses `ocs2_msgs`, and its `legged_interface` is OCS2 C++ code, not messages. The traversability workspace has `control_input_msgs` (quadruped_ros2_control, a keyboard/joystick `Inputs`), `ocs2_msgs` (`MpcObservation`, `MpcState` as `float32[]`) and `ocs2_switched_model_msgs` (gaits). None of these defines a fixed-size rigid-body state.
    - Checked: builds with colcon on Jazzy in a separate workspace; `ros2 interface show` prints the message; the Python class imports with a 36-element float64 array; the C++ header `msg/rigid_body_state.hpp` is generated; `colcon test` gives 4 tests, 0 failures; `rosdep check` reports all dependencies satisfied.

- Dec 3rd, 2026 (commit: eef3954, "Sync the denser Go2 diagrams from EECE555x_Project_Diagrams (9c4ee51)"):
    - `docs/diagrams/`: synced from EECE555x_Project_Diagrams (9c4ee51). Every diagram is regenerated denser: 16 px text, output data outside each dashed group, gaps compacted, and long chains wrapped into bands. MPC and WBC are the new names of the controller groups: `components/Terrain_Aware_Legged_MPC/` and `…_WBC/` are now `components/MPC/` and `components/WBC/`, and the `terrain_aware_legged_*` exports are now `mpc*` and `wbc*`. Also new: `system_level/go2_system_level.*`, the system-level diagram, with one box per component. `exports/` and `all_diagrams.pdf` are regenerated, with one landscape letter page per diagram.
    - `README.md`: MPC (`terrain_aware_legged_mpc`) and WBC (`terrain_aware_legged_wbc`) in the Locomotion note; `system_level/` in File Structure and a Key Files entry for the system-level diagram. The high-level image's alt text names MPC and WBC.
    - `docs/claude-prompts.md`: the onboarding prompt lists the system-level diagrams (`docs/diagrams/system_level/`).
    - `terrain_aware_legged_mpc/README.md`, `terrain_aware_legged_wbc/README.md`: the component diagram is now `docs/diagrams/components/MPC/mpc.svg` / `WBC/wbc.svg`.
    - Checked: every relative diagram link and image in the Markdown files resolves (outside `archive/`); no reference to the old MPC/WBC folders is left outside `archive/` and the changelog.

- Dec 3rd, 2026 (commit: 22a8929, "Sync the corrected diagram description from EECE555x_Project_Diagrams (8f543c9)"):
    - `docs/diagrams/diagram_description.md`, `docs/diagrams/components/DATA_DICTIONARY.md`: synced from EECE555x_Project_Diagrams (8f543c9). The odom → base TF is now credited to the OCS2 controller's `QuadrupedVisualizer` (`odom_to_tf_ros2` runs only with `use_odom_to_tf:=true`); the follower is described at 20 Hz, `pd` by default, rate limits in every mode, minimum forward speed off.

- Dec 3rd, 2026 (commit: 988ef63, "Update the Go2 diagrams to the component hierarchy"):
    - `docs/diagrams/`: the revised Go2 diagrams from EECE555x_Project_Diagrams (7896023): `high_level/`, `low_level/` (combined sheet), `components/` (one diagram per high-level group, sub-components under `subcomponents/`, alternatives under `alternatives/`, `README.md`, `DATA_DICTIONARY.md`), `diagram_description.md`, and `exports/` (PDF and PNG of every diagram; `all_diagrams.pdf` with one landscape letter page each). The previous flat set moved to `docs/diagrams/archive/pre_hierarchy_revision_2026-12-02/`.
    - `README.md`: the high-level diagram with an "Implementation differences" note; `swing_leg_controller` (renamed from `swing-leg-controller`, now with code) in Nodes, Build, Dependencies, File Structure and Key Files; the obsolete package-name note replaced.
    - `terrain_aware_legged_mpc/README.md`, `terrain_aware_legged_wbc/README.md`: the component diagram and a note on what runs instead (legubiao's `ocs2_quadruped_controller`) and where it differs.
    - Checked: every relative link and image in the three READMEs resolves; each note was verified against the source.

- Dec 2nd, 2026 (commit: 63da076, "state_estimation: default output_topic /state_estimation/odom; skip FK tests without Pinocchio"):
    - `state_estimation/`: the estimate now defaults to `/state_estimation/odom` (`config/state_estimation.yaml`, the `output_topic` argument of `launch/state_estimation.launch.py`, and the node's `DEFAULT_OUTPUT_TOPIC`), so the node no longer adds a second publisher to the controller's `/odom` by default. Feeding the OCS2 controller through `FromOdomTopic` needs `output_topic:=/odom` explicitly, as `scripts/run_ocs2_experiment.sh` (`ESTIMATOR=mine`) and the README already pass; shadow mode and the other scripts and tools already use `/state_estimation/odom`. README, `design.md` and `docs/team_integration.md` updated. Same change in the package's own repository.
    - `state_estimation/test/test_robot_model.py`: the tests that use `load_leg_kinematics_model` or the forward kinematics call `get_urdf_path()` first, so they skip instead of raising `NameError` when Pinocchio is missing.
    - Checked: `pytest` passes (39 tests); with Pinocchio's import blocked, `test/test_robot_model.py` gives 5 passed and 7 skipped (5 `NameError` failures before this change); `ros2 launch --show-args` shows the new default.

- Dec 2nd, 2026 (commit: 9534d14, "state_estimation: drop the ament_python buildtool_depend"):
    - `state_estimation/package.xml`: removed `<buildtool_depend>ament_python</buildtool_depend>`. `ament_python` is a build type, not a rosdep key, so `rosdep install` without `-r` (the README's command) failed on it; `<build_type>ament_python</build_type>` stays in `<export>`. Same change in the package's own repository.
    - Checked: in a fresh clone of this branch, the README's `rosdep install --from-paths src --ignore-src --rosdistro jazzy -y` reports no unresolvable keys with the quadruped_ros2_control packages the README requires already built and sourced (it failed on `ament_python` before this change); `state_estimation` builds with colcon and its 39 tests pass.

- Dec 2nd, 2026 (commit: ce4426b, "state_estimation REPORT: Level 2 Phase 3 and Phase 4 sections"):
    - `state_estimation/REPORT.md`: Level 2 Phase 3 (this branch: the merge of `main` at 1556ae6, checks, push) and Phase 4 (the team summary) sections, and a Level 2 summary.
    - Checked: the copy matches the package's own repository; no code changed.

- Dec 2nd, 2026 (commit: 32b7e97, "state_estimation: Level 2 shadow mode, orientation_source and sensor_qos_depth, results"):
    - `state_estimation/`: Level 2 shadow mode and the closed-loop falls. `scripts/run_ocs2_experiment.sh` gains `ESTIMATOR=shadow` (the controller keeps `linear_kalman`; this EKF publishes only `/state_estimation/odom`, no TF), optional CPU pinning (`SIM_CPUS`, `AUX_CPUS`) and `ORIENTATION_SOURCE` / `QOS_DEPTH`; new tools `tools/evaluate_shadow_run.py` (both estimators and an optional offline replay against ground truth, corner distances, distance error over time) and `tools/summarize_level2.py`; `bag_reader.load_odometry_log`. New node parameters, defaults unchanged: `orientation_source` (`filter`; `imu_tilt` and `imu_full` add the IMU's orientation output as an EKF measurement update with `noise.orientation_noise`) and `sensor_qos_depth` (50). Results in `state_estimation/results/level2/`; `REPORT.md` Level 2 sections; README, `design.md` and `docs/team_integration.md` updated.
    - `README.md`: the Usage line for `state_estimation` mentions the shadow-mode comparison.
    - Checked: `pytest` passes (39 tests, 6 new); the three launch files load; replay with the default `orientation_source: filter` is bit-identical to the previous version on 11 recorded bags. In headless Gazebo with OCS2 on this aarch64 VM: in shadow mode the built-in estimator under-reads distance by 12–20 % on the same runs where this EKF reads within 1 % (straight walks live, the square by offline replay); with this EKF in the loop, `orientation_source:=imu_full imu_decimation:=2 sensor_qos_depth:=2` completed 2 of 6 waypoint squares (every other setting 0 of 3). In Gazebo the IMU orientation is the true orientation, so the `imu_*` results are optimistic. Details in `state_estimation/REPORT.md` (Level 2).

- Dec 2nd, 2026 (commit: 4731d66, "Rename RohitThesis.pdf to its bib key, rajput2023m4.pdf"):
    - `docs/references/pdfs/RohitThesis.pdf` renamed `rajput2023m4.pdf`, after its key in `docs/references/tex/master/references_master.bib` and `eece5550/references_eece5550.bib` (Rajput, M.S. thesis, Northeastern 2023). Nothing linked the old name except the Dec 1st entry below, left as written.

- Dec 1st, 2026 (commit: 9283973, "state_estimation REPORT: wording of the Phase 5 review note"):
    - `state_estimation/REPORT.md`: wording of the Phase 5 review note.

- Dec 1st, 2026 (commit: 2b3b5f1, "state_estimation: correct the CppAD compile time in two comments"):
    - `state_estimation/launch/go2_ocs2_headless.launch.py`, `state_estimation/scripts/run_ocs2_experiment.sh`: comments corrected; the first-start CppAD compile takes about 3.5 min on the 4-core aarch64 VM, not 20.
    - Checked: the launch file loads and the script parses (`bash -n`); comments only.

- Dec 1st, 2026 (commit: 1c5d8fa, "state_estimation REPORT: Phase 5 and Phase 6 sections"):
    - `state_estimation/REPORT.md`: Phase 5 (the package in this repository: standards pass, checks, commits, open questions) and Phase 6 (leg inverse kinematics) sections, and a summary table.
    - Checked: the copy matches the package's own repository file for file; no code changed.

- Dec 1st, 2026 (commit: 66ac30e, "Add state_estimation: contact-aided EKF for the Go2 base, OCS2 FromOdomTopic integration"):
    - Added `state_estimation/` (`ament_python`, MIT): a contact-aided error-state EKF for the Go2 floating base (IMU prediction, leg-kinematics correction with foot-force contact at 15 N, optional rolling-foot term, no-contact hold while the robot lies down), its nodes (`state_estimation`, `ground_truth`, and the test drivers `drive_robot` and `waypoint_follower`), the robot model as a ROS-independent subpackage (`state_estimation/robot_model/`: URDF loading through Pinocchio, forward kinematics, analytic leg inverse kinematics with the URDF joint limits, rolling-contact geometry), launch files (estimator, headless unitree_guide simulation, headless OCS2 simulation with a controller parameter override), `config/ocs2_from_odom.yaml` (`estimator_type: "odom"`, so `ocs2_quadruped_controller` reads this package's `/odom` through `FromOdomTopic` without editing go2_description's `gazebo.yaml`), offline replay, evaluation and tuning tools, the scripted run harness `scripts/run_ocs2_experiment.sh`, 33 tests, `design.md` files, `docs/` and `REPORT.md`, and `results/` (metrics, plots and summaries of the recorded runs; the rosbags themselves are not included).
    - `README.md`: the package added to Nodes, Build, Usage, Dependencies, File Structure and Key Files; the planned-dependencies sentence now notes that Pinocchio is declared (`state_estimation/package.xml`).
    - Checked: builds with colcon on Jazzy in the traversability workspace and in a separate workspace; `rosdep check` reports all dependencies satisfied; `pytest` passes (33 tests); all three launch files load (`ros2 launch --show-args`); replay of 40 recorded bags is bit-identical before and after moving the robot model into its subpackage. With the OCS2 controller in headless Gazebo, on this aarch64 VM: with its own `linear_kalman` estimator the robot stands, walks straight and completes a 2 m square of waypoints; with this estimator through `FromOdomTopic` (`twist_frame:=world`, `imu_decimation:=2`) it stands (roll/pitch error 0.35°/0.22°) and walks straight (distance error −0.4 % against −12.7 % for `linear_kalman`), but fell in all three waypoint runs (two at `imu_decimation:=2`, one at 1). Details in `state_estimation/REPORT.md` (Phase 4).

- Dec 1st, 2026 (commit: ad2fcdf, "Add terrain_aware_legged_mpc mixed C++/Python package skeleton"):
    - Added `terrain_aware_legged_mpc/`: an empty mixed C++ and Python package for the terrain-aware NMPC (OCP formulation, OCS2 integration with SQP / HPIPM and the MPC-MRT interface, optimized policy generation), with the same layout as `terrain_aware_legged_wbc/`: `package.xml` (`ament_cmake`, `ament_cmake_python`, `rclcpp`, `rclpy`, MIT; OCS2 and Pinocchio not declared yet), `CMakeLists.txt`, the Python module `terrain_aware_legged_mpc/__init__.py` with the file header, `include/terrain_aware_legged_mpc/`, `src/`, `scripts/`, `launch/`, `config/` and `test/` (each with a `.gitkeep`), and a package `README.md` linking `docs/notes/ocs2-options-underactuated.md`.
    - `README.md`: the package added to Nodes, Build, Dependencies, File Structure and Key Files.
    - Checked: builds with colcon on Jazzy in a separate workspace; `ros2 pkg list` shows it, the Python module imports, `launch/` and `config/` install to `share/`, and `rosdep check` reports all dependencies satisfied. No nodes or tests to run yet.

- Dec 1st, 2026 (commit: 0775bdd, "Add terrain_aware_legged_wbc mixed C++/Python package skeleton"):
    - Added `terrain_aware_legged_wbc/`: an empty mixed C++ and Python package (`ament_cmake` with `ament_cmake_python`, `rclcpp`, `rclpy`, MIT), laid out as `code_format.md` section 6.2.3 describes: `package.xml`, `CMakeLists.txt` (C++17, compile commands exported, Python module installed, commented lines for C++ and Python nodes and tests), the Python module `terrain_aware_legged_wbc/__init__.py` with the file header, `include/terrain_aware_legged_wbc/`, `src/`, `scripts/`, `launch/`, `config/` and `test/` (each with a `.gitkeep`), and a package `README.md`.
    - `README.md`: the package added to Nodes, Build, Dependencies, File Structure and Key Files.
    - Checked: builds with colcon on Jazzy in a separate workspace; `ros2 pkg list` shows it, the Python module imports, `launch/` and `config/` install to `share/`, and `rosdep check` reports all dependencies satisfied. No nodes or tests to run yet.

- Dec 1st, 2026 (commit: 6dfade6, "commit"):
    - Added `docs/notes/ocs2-options-underactuated.md`: the options OCS2 (`ros2` at 88ce706) offers for the MPC (multiple shooting vs DDP rollouts; SQP + HPIPM, IPM, SLP + PIPG, SLQ / iLQR; integrators; hard, soft and augmented-Lagrangian constraints; `FullCentroidalDynamics` vs `SingleRigidBodyDynamics` vs user-defined models; fixed mode sequence; MRT, feedback policy, real-time iteration, terminal cost), each mapped to the corresponding section of Tedrake's Underactuated Robotics notes, and the three MPC decisions left open.
    - `README.md`: the note added to the file tree and Key Files.
    - `.vscode/settings.json` added in the same commit.
    - Checked: every OCS2 source link resolves at 88ce706 and the option names match the workspace copy in traversability `src/ocs2`. The Underactuated contact chapter was cited from its table of contents only.

- Dec 1st, 2026 (commit: ed9ad08, "Add legged_control study: design.md per package, architecture, diagrams"):
    - Added `docs/references/legged_control/`: documentation of [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control) at a7f381c, moved here from traversability `src/reference/legged_control/` (gitignored there). The folder mirrors the upstream package layout: a `design.md` at the root and per package (in the `design-doc-format.md` layout, KaTeX equations and pseudocode checked against the source; 213 source links rewritten to the pinned GitHub commit), `docs/architecture.md` (package roles, threads and topics, OCP / WBC / Kalman filter mathematics, comparison with our Go2 diagrams, `quadruped_ros2_control` reuse list), and `docs/diagrams/` (a copy of the EECE555x_Project_Diagrams generator with `diagrams.py` / `datatypes.py` rewritten and colours reassigned; one high-level and seven component diagrams as `.drawio` + `.svg`, PDF/PNG exports, `DATA_DICTIONARY.md`).
    - `README.md`: the folder added to the file tree and Key Files.
    - Checked: every local link resolves, a sample GitHub link returns 200, and the generator rebuilds from its new location (`build.py cmd`: ALL OK).
 "Synchronize Useful Information with shared project resources"):
    - `docs/Useful Information.md` replaced by the canonical copy from traversability `devel` (925794b, `docs/Useful Information.md`): 134 unique resource URLs (was 113), adding educational resources on underactuated robotics, MPC, path planning, whole-body control, the Raibert heuristic and gait planning, optimal control and OCS2, ETH Zürich Robot Learning, and TF2. No resource was unique to the old copy. SHA-256 of both: e49e2c2854a55526d0e5f5820ab736507d70b46cda37d97b83627c32bfadbf4a.

- Dec 1st, 2026 (commit: 9b73223, "README: cloning, installation and build instructions; full readme-format sections"):
    - `README.md` filled in per `docs/coding-standards/readme-format.md`: badges (ROS 2 Jazzy, Ubuntu 24.04, docs, MIT), Nodes (none yet), Installation with clone instructions (HTTPS, SSH, or `vcs import` from the traversability workspace), rosdep, Build, Usage, Dependencies (from `swing-leg-controller/package.xml`; OCS2, Pinocchio, qpOASES and ROS 2 Control noted as planned, not yet declared), File Structure, Key Files, References, Authors and Contributors, License, and a note on the hyphen in `swing-leg-controller` (REP 144).
    - Checked: the README's clone, rosdep and build commands run in a fresh workspace (rosdep reports nothing missing; `swing-leg-controller` builds); all local links resolve.

- Dec 1st, 2026 (commit: 9b187d4, "Add Claude Code prompts for this repository"):
    - Added `docs/claude-prompts.md`, adapted from the traversability repository's copy for this repository: EECE5550 Mobile Robotics, the GitHub repository and `main` branch (pull requests instead of merge requests), `swing-leg-controller/` and the root package directories as first-party code, legged_control, quadruped_ros2_control, OCS2, Pinocchio and qpOASES as external references, no GPU requirement, and the companion traversability repository for waypoints and example READMEs and design.md files.
    - `README.md`: `docs/claude-prompts.md` added to the file tree and Key Files.

- Dec 1st, 2026 (commit: 1823564, "Archive superseded diagrams; match traversability docs"):
    - Diagrams: only the high-level, low-level and component diagrams from EECE555x_Project_Diagrams (and their `exports/`) are in use. Superseded diagrams moved to `docs/diagrams/archive/`: the former `old/` and the EECE5550 and EECE5554 proposal dataflow diagrams (`archive/eece5550/`, `archive/eece5554/`). `README.md` updated.
    - `docs/coding-standards/example_format.py`: CRLF line endings converted to LF.
    - Checked: every shared file under `docs/` is byte-identical to the traversability repository's copy; the differences are per stack (`diagrams/rosgraph/` and the `eece5554`/`combined` bibliographies only there).

- Dec 1st, 2026 (commit: 6e869ed, "Populate docs: diagrams, format guides, bibliographies and shared documents"):
    - `docs/` populated to match the traversability repository's `docs/`, for the EECE5550 side:
        - `docs/diagrams/`: the Go2 diagrams (high level, low level, one per component, `diagram_description.md`, PNG/PDF `exports/` with `all_diagrams.pdf`, `old/`), copied from traversability `docs/diagrams/` (the same as the EECE555x_Project_Diagrams repository); `eece5550/` adds the EECE5550 proposal dataflow diagrams.
        - `docs/references/tex/eece5550/` and `master/`: bibliographies with a `.tex` each, copied from traversability `references/tex/`; `docs/references/pdfs/RohitThesis.pdf` from traversability `references/pdf/`.
        - `docs/researchpapers.md` and `docs/Useful Information.md`, copied from traversability `docs/`.
        - `docs/coding-standards/`: the format guides, plain copies of github.com/ArcKnight01/coding-standards at 1a64a60 (the maintained version); refresh by copying the files over.
        - `docs/notes/`: empty for now.
    - `README.md`: centered header, packages, file structure, key files, references and licence, following `docs/coding-standards/readme-format.md`.

- Dec 1st, 2026 (commit: 39d9b09, "Added a swing leg controller package", Matt Geisel):
    - `swing-leg-controller/`: `ament_cmake` package skeleton.

- Nov 10th, 2026 (commits: 9dfc359, 411b1e4, 0219a6a, Aidan Carrier):
    - Initial commit: `README.md`, `LICENSE` (MIT), `.gitignore`; project description and contributors.
