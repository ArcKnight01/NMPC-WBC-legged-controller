# Log

Newest first. One entry per commit on `main`; "no commit" marks work outside the repository or not yet committed.

- Dec 3rd, 2026 (commit: 92ed8ac, "terrain_aware_legged_mpc: MPC reference generator and node"; branch `feat/mpc-references`, not yet on `main`):
    - Added to `terrain_aware_legged_mpc/`: the MPC reference generator. A ROS-free C++ library `mpc_reference` (Eigen only: `ReferenceTypes.hpp`, `MotionReference.hpp / .cpp`, `ReferenceGenerator.hpp / .cpp`) builds the OCS2 target trajectories ($\mathbf{x}_{\mathrm{ref}}, \mathbf{u}_{\mathrm{ref}} \in \mathbb{R}^{24}$, centroidal layout, 68 knots over 1 s) and the mode schedule, anchored at the estimated pose each cycle, with the commanded twist integrated along an arc from the estimated heading, height / pitch / roll blended to nominal, standing joints, gravity-compensating stance forces, and contacts from `swing_leg_controller`'s `GaitScheduler` when selected. The composable node `mpc_reference` (`MpcReferenceNode.hpp / .cpp`, executable `mpc_reference_node`) reads `odometry` and `cmd_vel` and publishes `ocs2_msgs/MpcTargetTrajectories`, `ocs2_msgs/ModeSchedule` and `nav_msgs/Path` at 100 Hz; `launch/mpc_reference.launch.py`, `config/mpc_reference.yaml`, gtest unit tests in `test/`, the design note `docs/mpc_references.md` (meaning of the references with evidence, interfaces, assumptions, comparison with OCS2's `TargetManager`) and `src/design.md`.
    - Wiring in existing files: `terrain_aware_legged_mpc/CMakeLists.txt` (library, component, tests), `package.xml` (`eigen`, `rclcpp_components`, `geometry_msgs`, `nav_msgs`, `ocs2_msgs`, `swing_leg_controller`, `ament_cmake_gtest`), the package `README.md` (description line, implementation note, Nodes, Usage, Configuration, Launch Files, Dependencies, File Structure, Key Files, contributors) and one Nodes entry in the top-level `README.md`.
    - Checked: builds without warnings in the traversability workspace (Jazzy, OCS2 from source); 21 gtest cases pass; `rosdep check` satisfied. Replaying `ctrl_builtin_wp_1` (`/odom`, `/cmd_vel`) through the node gave 100 Hz output; against a port of `TargetManager::update` on the same inputs the anchor, yaw and joints agree to float32 rounding, and the differences (arc vs tangent up to 35 mm while turning, height / attitude blend in the first 0.2 s, gravity-compensating $\mathbf{u}_{\mathrm{ref}}$) are explained in `docs/mpc_references.md` §7.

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

- Dec 2nd, 2026 (commit: 4731d66, "Rename RohitThesis.pdf to its bib key, rajput2023m4.pdf"):
    - `docs/references/pdfs/RohitThesis.pdf` renamed `rajput2023m4.pdf`, after its key in `docs/references/tex/master/references_master.bib` and `eece5550/references_eece5550.bib` (Rajput, M.S. thesis, Northeastern 2023). Nothing linked the old name except the Dec 1st entry below, left as written.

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
