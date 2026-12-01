# DevOps Pipeline

**Companion document:** `code_format.md` is the development standard. It governs how code is written; this file defines how code is reviewed, built, tested, integrated, and released. All code entering the pipeline must follow `code_format.md`.

## 1. Pipeline at a glance

![DevOps pipeline diagram](devops-pipeline-diagram.svg)

---

## 2. Branches and collaboration

Three long-lived *protected* branches:

- `devel` — active development. All new features and fixes enter here first.
- `test` — integration and validation. Receives code from `devel` after passing initial CI. Full dataset regression, simulation, and cross-package testing occur here.
- `main` — released software. Receives only validated release candidates from `test`. Every published release is tagged on `main`.

Short-lived branches:

- `feat/<short-name>` and `fix/<short-name>`, created from `devel`.
- One GitHub Issue per branch. Delete the branch after merging.

All changes enter `devel`, `test`, or `main` through pull requests. No direct pushes or force pushes to the three long-lived branches; they are protected. Short-lived branches are deleted after merge, as above.

Every pull request requires at least one approving reviewer and passing required CI checks.

Branch protection must enforce these rules, prevent bypass where supported, and require the latest applicable checks to pass.

Reviewers verify compliance with `code_format.md`, correct dependencies, tests, and interface compatibility.

**Promotion**: `feat/*` or `fix/*` → `devel` → `test` → `main`.

Promotion reuses the reviewed changes rather than recreating them. No feature development occurs directly on `test` or `main`; fixes return through `devel`.

---

## 3. Pipeline stages

A required stage that fails blocks the next promotion. Independent checks may run in parallel, but no release proceeds with failing required checks.

1. **Issue tracking.** GitHub Issues define tasks, bugs, acceptance criteria, ownership, and milestones.
2. **Branching and development.** Create a short-lived branch from `devel`; implement changes according to `code_format.md`.
3. **Pull request and review.** Require at least one approving reviewer, passing CI, and verification of affected interfaces and tests.
4. **Dependency setup.** Prepare the pinned ROS 2 environment, resolve declared dependencies using `rosdep`, and fetch any separately managed source dependencies.
5. **Static analysis and formatting.** Run configured Python/C++ formatters, linters, and static checks without contradicting the conventions in `code_format.md`.
6. **Build.** Build the ROS 2 workspace using `colcon build`; verify package discovery, dependency resolution, compilation, and installation.
7. **Unit testing.** Run `pytest` for Python and GoogleTest for C++ on isolated algorithms: estimation, mapping, A*, optimization, and control. ROS-independent functions should be testable without launching ROS.
8. **ROS 2 integration testing.** Use `launch_testing` to verify node startup, topics, services, actions, message compatibility, and inter-node communication.
9. **Dataset regression testing.** Replay recorded rosbag2 datasets and compare estimation, mapping, planning, and tracking outputs against established baselines and tolerances.
10. **Simulation testing.** Run repeatable MuJoCo and Gazebo scenarios to assess locomotion stability, obstacle avoidance, waypoint tracking, and controller performance.
11. **Cross-package system testing.** Run both codebases together to verify perception-to-control dataflow, navigation, control timing, and end-to-end operation.
12. **Packaging and versioning.** Build a versioned ARM64-compatible artifact containing the tested software, its revision manifest, configuration, and required runtime dependencies.
13. **Staging and deployment.** Validate the release candidate in a Jetson-compatible environment, then deploy to the Go2's Jetson Orin only after explicit approval.
14. **Hardware validation.** Verify sensors, communication, actuator interfaces, safety controls, and bounded-motion performance before enabling autonomous locomotion.
15. **Monitoring and rollback.** Record diagnostics and performance during hardware operation. Restore the previous validated release if deployment or runtime validation fails.

**Cross-package contract:** The EECE5554–EECE5550 interface is versioned and tested. It defines message types, topic names, coordinate frames, timestamps, QoS policies, units, and waypoint/control semantics. Changes to this contract require corresponding updates in both codebases.

A release is valid only for the exact pair of source revisions tested together.

---

## 4. When each stage runs

**Every pull request into `devel`:**

- Formatting and static analysis.
- Dependency checks and clean compilation.
- Unit tests and lightweight ROS 2 integration tests.
- A small deterministic dataset regression suite.
- Required reviewer approval.

**Promotion from `devel` into `test`:**

- All pull-request checks.
- Full recorded-dataset regression.
- MuJoCo and Gazebo simulation suites.
- Cross-package integration and interface validation.
- Performance checks against recorded baselines.

**After merges and nightly:**

- Repeat the relevant integration and regression suites to catch changes introduced by merging or dependency updates.
- Upload test results, build logs, and failure artifacts.
- Record failures as GitHub Issues when they require investigation.

**Promotion from `test` into `main`:**

- All required release-candidate tests pass.
- The exact source-revision pair and dependency versions are recorded.
- ARM64 packaging and Jetson staging succeed.
- A release owner approves promotion.
- The release candidate is merged into `main`, verified, tagged, and published.

**Hardware deployment:**

- Requires explicit approval and an attended validation session.
- Never begins automatically because a pull request was merged or a release was published.

GitHub Actions runs CI workflows. Use `ros-tooling/setup-ros` and `ros-tooling/action-ros-ci` for ROS environment setup, dependency installation, building, and testing. Run the team's configured linters directly, or use `action-ros-lint` only where its checks match `code_format.md`.

`action-ros-ci` invokes `colcon build` and `colcon test`; it does not replace application-specific bag replay, simulation, or hardware tests. These require additional workflow jobs or scripts.

Use separate workflow files for fast PR checks, full integration tests, and release/deployment. Keep required checks clearly named and consistent across protected branches.

---

## 5. ROS 2 package best practices

These rules follow ROS 2 packaging conventions and support reliable CI, integration, and release.

### Package structure

- One package, one responsibility. Separate coherent components such as perception, mapping, navigation, control, interfaces, and bringup when they have distinct dependencies or purposes.
- Packages belong under the ROS 2 workspace `src/` directory. Do not nest ROS packages inside other ROS packages.
- Use `ros2 pkg create --build-type ament_python <name>` for pure Python packages.
- Use `ros2 pkg create --build-type ament_cmake <name>` for C++ and custom interface packages.
- Mixed Python/C++ packages may use `ament_cmake` with `ament_cmake_python`. Prefer separate packages when practical.
- Custom `.msg`, `.srv`, and `.action` definitions belong in a shared `ament_cmake` interface package, separate from application logic. Prefer standard ROS interfaces when suitable.
- Install launch files, configuration files, meshes, and other required runtime resources through the package's build configuration.

### Package manifests and dependencies

- `package.xml`, format 3. Every package declares its name, version, description, maintainer, license, build type, and dependencies.
- Use `<depend>` for dependencies required at build time and runtime. Use `<build_depend>`, `<build_export_depend>`, and `<exec_depend>` when their roles differ.
- Declare testing and lint dependencies with `<test_depend>`. Tests must also be registered through the appropriate ament or Python test configuration.
- Every direct dependency must be declared, including shared interface packages. Do not rely on another package's incidental dependencies.
- Use `rosdep` to resolve system dependencies from `package.xml`. Dependencies unavailable through `rosdep` require a documented installation method and version.
- Record external source dependencies in a `.repos` manifest with fixed commits or tags. `rosdep` alone does not guarantee exact dependency versions.

### Workspace builds

- Build from a clean workspace in CI. Do not rely on packages previously built or installed outside the declared ROS underlay.
- `colcon` uses package dependency metadata to determine build order and builds with isolated install prefixes by default.
- Do not use `--merge-install` in dependency-validation builds; merged installations can conceal undeclared dependencies.
- A sequential build changes scheduling but does not prove dependency completeness. Validate declarations through clean, isolated builds and package-level dependency checks.
- Use `--symlink-install` during local development to avoid unnecessary copying of supported files. Use a normal install for release packaging.

Typical development commands, from the workspace root:

```
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

`rosdep` must be initialized before use. The selected ROS distribution must be installed and `ROS_DISTRO` set correctly.

### Launch, configuration, and interfaces

- Use Python launch files (`*.launch.py`) for project bringup. ROS 2 also supports XML and YAML launch files; Python is a project convention, not a ROS 2 requirement.
- Keep simulation and hardware configurations separate. Use ROS parameters and launch arguments rather than hard-coded paths, addresses, or device settings.
- Follow REP 103 for units and coordinate conventions and REP 105 for mobile-robot frames (`map` → `odom` → `base_link`).
- Maintain a valid TF tree with one parent per frame. Use accurate timestamps, frame IDs, and covariance representations according to each message definition.
- Specify QoS compatibility for shared topics. Do not rely on defaults across independently developed nodes.
- Keep simulated time and hardware time configurations explicit. Use `use_sim_time` and `/clock` consistently when replaying simulation datasets.
- Document expected topic rates, coordinate frames, and interface behavior in the shared interface specification.

### Repository hygiene

- Exclude generated `build/`, `install/`, and `log/` directories using `.gitignore`.
- Keep a README with installation, build, launch, test, and hardware setup instructions.
- Provide repeatable launch configurations for individual subsystems and the complete robot.
- Keep large datasets, model weights, and generated artifacts out of ordinary Git history. Use Git LFS or external artifact storage where appropriate.
- Never commit credentials, private keys, device passwords, or machine-specific secrets.

---

## 6. Testing, reproducibility, and hardware safety

### Recorded datasets

- Each regression dataset has an identifier, acquisition conditions, sensor configuration, and checksum.
- Store datasets in versioned storage. Track their identifiers, locations, and checksums alongside the tests; do not duplicate large bags in every release.
- Record the rosbag2 storage format and required ROS 2/message dependencies.
- Keep ground-truth data and expected outputs separate from the recorded inputs.
- Define quantitative metrics and tolerances for each test. Examples include trajectory error, map consistency, path validity, tracking error, and execution time.
- Replaying a bag does not automatically reproduce the original timing. Configure playback rate, simulated time, and synchronization explicitly.

### Simulation and integration

- Fix simulation scenarios, initial conditions, model versions, and random seeds where supported.
- Record simulator versions, robot models, controller parameters, and relevant physics settings.
- Test both nominal behavior and failure cases: missing sensor data, stale estimates, unreachable waypoints, infeasible optimization, and communication loss.
- Use numerical tolerances for nondeterministic results rather than requiring bitwise-identical simulation output.
- Maintain an integration manifest containing the exact revisions of both codebases. If repositories are separate, check out those fixed revisions rather than whichever branch is newest.
- Establish baseline metrics before enforcing performance regression thresholds.

### Hardware safety

- Verify the emergency stop, communication watchdog, and safe-stop behavior before locomotion tests.
- Prevent accidental actuation from CI, simulation, bag replay, or developer workstations.
- Require explicit hardware-mode selection and operator approval before enabling commands.
- Begin with stationary and low-risk tests before bounded motion and full navigation.
- Record the Jetson, Go2 firmware, ROS distribution, and configuration used for each hardware validation.
- Keep hardware test logs associated with the tested release.

---

## 7. Release and deployment

The final software is delivered as a GitHub Release, not merely as the state of the `main` branch.

### Versioning

- Use semantic versioning (`vX.Y.Z`) for coordinated project releases.
- Each release has a unique project version and tag.
- Keep the `<version>` fields in released ROS package manifests accurate. Individual package versions may differ from the overall project release version.
- Maintain a concise `CHANGELOG.rst` for each released package. Generate entries from commits or pull requests where useful, then review them manually.

### Cutting a release

- Select a validated release candidate from `test` and freeze the pair of codebase revisions.
- Update versions, changelogs, release notes, and the integration manifest through the normal pull-request process.
- Build the ARM64 release candidate and complete staging validation.
- Open a promotion pull request from `test` to `main`; require approval and passing release checks.
- Merge the approved candidate and confirm that the resulting `main` source tree matches the validated candidate. Revalidate if the effective software changes.
- Tag the verified `main` commit as `vX.Y.Z`.
- Publish a GitHub Release from that tag, attaching the validated artifact, checksums, manifest, documentation, and release notes.
- Deploy the published artifact to the Jetson only after separate hardware-deployment approval.

Tagging occurs after promotion so the release tag identifies code reachable from `main`. If the promotion merge creates a new commit, verify source equivalence rather than assuming the commit hash remains unchanged.

### What a release contains

- Versioned ARM64-compatible software artifact and installation/deployment instructions.
- Exact source revisions of both codebases and the shared interface version.
- ROS distribution, operating system, JetPack, firmware compatibility, and runtime dependency information.
- Checksums for the artifact and required external datasets.
- Validation results, release notes, and known limitations.
- Project documentation: `code_format.md`, `devops.md`, proposal, and relevant setup instructions.
- Regression dataset manifest, with access to the exact bags used for validation.

The chosen artifact format must support repeatable installation and rollback. Do not treat a development workspace built with `--symlink-install` as a standalone deployable artifact.

### Deployment and rollback

- Deployment is explicit, approved, and performed with the robot in a safe state.
- Verify artifact checksums and platform compatibility before installation.
- Keep the previous validated release and its compatible configuration available.
- Install releases separately, switch the active version only after installation succeeds, and preserve logs from the previous version.
- Perform startup and sensor/communication checks before enabling actuators.
- Rollback means restoring the previous validated artifact and configuration, not reverting Git commits.
- Stop autonomous operation and investigate if hardware validation or runtime safety checks fail.

### Bloom: ROS ecosystem releases

The ROS-standard public distribution process uses `bloom`, a release repository, and the `rosdistro` index.

For an initial public release, a maintainer configures a release track and runs `bloom-release` for the target ROS distribution. Bloom generates release metadata and a `rosdistro` pull request. After approval and build-farm processing, packages become available through `ros-testing` and later through the distribution's main repositories.

This project does not publish packages to `rosdistro`. Its delivery mechanism is GitHub Releases, so `bloom` is not required. Use the `bloom` process only if the packages are later submitted for public ROS distribution.

---

## References

- `code_format.md` — companion development standard.
- ROS 2 documentation — packages, dependencies, launch, testing, and releasing.
- REP 149 — package manifest format 3.
- REP 103 — units and coordinate conventions.
- REP 105 — coordinate frames for mobile platforms.
- `colcon` documentation — builds, isolated workspaces, and testing.
- `ros-tooling/action-ros-ci` — ROS 2 GitHub Actions build and test.
- `ros-tooling/action-ros-lint` — ROS 2 static analysis.
- `ros-tooling/setup-ros` — ROS environment setup.
- GitHub protected branches — pull-request and status-check enforcement.
- GitHub deployment environments — deployment controls and approvals.
- ROS 2 releasing documentation — `bloom`, release repositories, and `rosdistro`.
- Prior DevOps research summary, November 9, 2026 — previous DevOps research and the initial pipeline outline.
