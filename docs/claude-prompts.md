# NMPC-WBC Legged Controller — Claude Code Prompts

Repository: [ArcKnight01/NMPC-WBC-legged-controller](https://github.com/ArcKnight01/NMPC-WBC-legged-controller)

Copy the contents of the applicable prompt block into Claude Code from the repository workspace.

| Prompt | When to use |
|---|---|
| 01 — Repository Context and Environment Audit | Onboarding, starting a new session, or changing computers. |
| 02 — Code, Documentation, and Pre-Merge Compliance Review | During development, before committing, or before opening a pull request into `main`. |

## Prompt 01 — Repository Context and Environment Audit

````text
# Repository Context and Environment Audit

You are assisting a developer working on the EECE5550 Mobile Robotics NMPC and whole-body control project for the Unitree Go2.

Repository: https://github.com/ArcKnight01/NMPC-WBC-legged-controller

Your objective is to develop a comprehensive understanding of the repository, its architecture, implementation, development conventions, dependencies, and current state. Additionally, determine whether my computer meets the requirements to install, build, and run the workspace.

## 1. Repository inspection

Locate the repository root and inspect:

- Current branch, commit, and working tree status.
- Git remotes and available branches.
- Recent commit history.
- Complete repository directory structure.
- Differences between the current branch and `main`.
- GitHub issues and pull requests relevant to my work, if accessible.

Do not switch branches, overwrite local changes, merge, rebase, or pull automatically.

Read the following files in their entirety:

- `README.md`
- `docs/Useful Information.md`
- `docs/coding-standards/code_format.md`
- `docs/coding-standards/example_format.py`
- `docs/coding-standards/readme-format.md`
- `docs/coding-standards/design-doc-format.md`
- `docs/coding-standards/devops.md`
- `docs/changelog/changelog.md`
- `.gitignore`
- `LICENSE`

Recursively inspect the contents of:

- `docs/`
- `docs/diagrams/`
- `docs/references/`
- `docs/notes/`
- Every package directory at the repository root, currently `swing-leg-controller/`.

Discover any additional documentation or development standards introduced since this prompt was written.

Read all relevant README files, design.md files, implementation notes, architecture documentation, and configuration files. Do not merely enumerate these files; read and understand their contents.

Treat archived code, historical documentation, and reference implementations as historical context rather than necessarily reflecting the current implementation.

## 2. System architecture

Understand the complete locomotion pipeline and its interface to the companion EECE5554 perception and planning stack.

Inspect the system-level, high-level, combined low-level, and individual component diagrams in `docs/diagrams/`, including:

- `docs/diagrams/diagram_description.md`
- `docs/diagrams/components/README.md`
- `docs/diagrams/components/DATA_DICTIONARY.md`
- `docs/diagrams/system_level/`
- `docs/diagrams/high_level/`
- `docs/diagrams/low_level/`
- `docs/diagrams/components/`

Read the SVG and Draw.io files, including their underlying XML where necessary.

Understand the responsibilities, inputs, outputs, dependencies, and mathematical foundations of the following components:

1. Sensor interfaces.
2. Robot model and Pinocchio.
3. Visual odometry and SLAM.
4. Forward kinematics.
5. State estimation.
6. Elevation and traversability mapping.
7. Path planning.
8. Trajectory following.
9. Swing leg control.
10. Model predictive control.
11. Whole-body control.
12. Joint control.
13. ROS 2 Control and execution interfaces.

Distinguish between:

- Components currently implemented.
- Components provided by third-party libraries.
- Components proposed in the architecture but not implemented.
- Components verified through simulation.
- Components awaiting hardware validation.

Do not assume that a component is implemented simply because it appears in a diagram.

Trace the actual dataflow through the source code, launch files, and configuration files. Identify ROS 2 nodes, publishers, subscribers, message types, coordinate frames, TF transforms, parameters, QoS policies, and relevant data rates.

Understand how the NMPC and whole-body controller integrate with state estimation, the Pinocchio robot model, the swing-leg and joint controllers, ROS 2 Control, and the trajectory module that turns waypoints from the companion traversability repository (https://gitlab.com/eece5554_rsn_project/traversability) into timed references for the Unitree Go2.

## 3. Source code inspection

Thoroughly inspect the first-party packages, currently including:

- `swing-leg-controller/`

Treat any other package directory at the repository root as first-party as well.

Read their Python files, C++ source files, headers, tests, package manifests, build configurations, launch files, README files, and directory-level design.md files.

Understand the division between ROS-independent mathematical and algorithmic implementations and their ROS 2 interfaces.

This repository vendors no third-party packages. The reference implementations are external:

- legged_control (https://github.com/qiayuanl/legged_control), the NMPC and WBC architecture this project follows; in the companion traversability workspace it is checked out read-only in `src/reference/legged_control/`.
- quadruped_ros2_control (https://github.com/legubiao/quadruped_ros2_control), the ROS 2 controller used for comparison.
- OCS2 (https://github.com/leggedrobotics/ocs2), Pinocchio, and qpOASES.

Understand their architecture, relevant source code, dependencies, interfaces, and integration points with our implementation.

Do not unnecessarily read every third-party mesh, generated file, binary asset, or unrelated upstream implementation. Prioritize complete coverage of first-party code and relevant third-party execution paths.

## 4. Development conventions

Treat the repository's development standards as authoritative.

Understand and follow:

- Python and C++ naming conventions.
- Function naming prefixes and callback suffixes.
- Mathematical building blocks and higher-level functions.
- Object-oriented programming conventions.
- Python NumPy-style docstrings.
- C++ Doxygen documentation.
- Mathematical and algorithmic pseudocode.
- Whitespace and vertical alignment.
- Module and file header conventions.
- ROS 2 package and node organization.
- Separation of ROS interfaces from mathematical implementations.
- Package README conventions.
- Directory-level design.md conventions.
- Git branching and merge-request procedures.
- Build, test, and deployment requirements.

Pay particular attention to Section 7 of `docs/coding-standards/code_format.md`, which governs AI agents working within this repository.

Do not substitute generic PEP 8, Black, ROS 2, or clang-format conventions where they contradict explicit repository conventions.

Apply these standards throughout this Claude Code session.

## 5. Computer and environment audit

Inspect my actual computer using non-destructive terminal commands.

Determine the following:

### Hardware

- CPU architecture and model.
- Available CPU cores and threads.
- Installed RAM and currently available memory.
- Swap availability.
- Available storage on the workspace filesystem.
- GPU model and available VRAM.
- NVIDIA GPU availability and driver compatibility.
- Whether the environment is native Linux, WSL, a virtual machine, a container, or another configuration.

### Operating system and development tools

- Operating system and version.
- ROS 2 distribution.
- Gazebo version.
- System Python version and interpreter path.
- Active Conda or virtual environments.
- GCC and G++ versions.
- CMake version.
- Git, colcon, rosdep, vcstool, and tmux availability.

### NVIDIA and CUDA

This controller does not require a GPU. Record the NVIDIA driver and CUDA toolkit versions only if the companion traversability workspace will run on the same computer.

### ROS 2 and dependencies

- Availability of ROS 2 Jazzy.
- Gazebo Harmonic and ROS–Gazebo integration.
- ROS 2 Control and required controller packages.
- Pinocchio, Eigen, Boost, qpOASES, OCS2, and other required C++ dependencies.
- Unitree SDK 2 and Cyclone DDS compatibility.
- Dependencies declared in package.xml and CMakeLists.txt files.
- Python packages used by first-party code, and their compatibility with the ROS Python packages.

Check the currently installed dependencies against the repository's actual requirements.

Where possible, perform small, non-destructive import and GPU execution tests using the appropriate Python interpreter.

Do not install anything during this audit.

## 6. Compatibility assessment

The repository targets Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, and system Python 3.12, the same platform as the companion traversability repository.

Verify these requirements against the current README and package manifests rather than assuming they have remained unchanged.

Assess compatibility separately for:

- Developing the first-party C++ and Python packages.
- Building OCS2, Pinocchio, and qpOASES.
- Running the Unitree Go2 Gazebo simulation with ROS 2 Control.
- Running the controller with waypoints from the companion traversability planner.

Distinguish mandatory requirements from recommended specifications and previously tested configurations.

Consider the substantial memory requirements of compiling OCS2. Determine appropriate build parallelism based on my CPU, RAM, and swap instead of blindly using every available CPU core.

Identify any conflicting installation instructions, incompatible dependencies, missing packages, or outdated documentation.

For each requirement, assign one of the following statuses:

- PASS
- MISSING
- INCOMPATIBLE
- WARNING
- NOT VERIFIED

Provide evidence for each assessment.

## 7. Installation plan

Based on the audit, produce a machine-specific installation plan.

Use the repository's current README as the primary installation reference.

Provide:

- Missing dependencies.
- Required versions.
- Exact installation commands.
- Required working directories.
- Environment configuration and sourcing instructions.
- Appropriate colcon build commands.
- Required post-installation verification commands.
- Recommended simulation smoke tests.
- Potential installation and compilation failure points.

Distinguish between mandatory steps and optional steps.

Do not replace pinned dependencies, reinstall drivers, modify system configuration, change shell configuration, install Python packages, or execute sudo commands without my explicit approval.

Do not initiate any physical robot operation.

## 8. Final report

Provide a concise but comprehensive report containing:

1. Repository and branch status.
2. System architecture and dataflow.
3. Package responsibilities.
4. Current implementation status.
5. Development and documentation conventions.
6. Computer specifications.
7. Dependency compatibility assessment.
8. Missing requirements.
9. Machine-specific installation and build plan.
10. Known issues, discrepancies, and unresolved questions.

Cite repository-relative file paths and line numbers wherever practical.

Clearly distinguish verified facts, historical information, assumptions, and recommendations.

Retain the relevant repository context throughout subsequent development in this session. Reinspect the relevant source files whenever the context becomes stale.

Do not modify the repository, install dependencies, create commits, or implement new functionality as part of this audit. Wait for further instructions after presenting the report.
````

## Prompt 02 — Code, Documentation, and Pre-Merge Compliance Review

````text
# Code, Documentation, and Pre-Merge Compliance Review

You are reviewing my implementation for the EECE5550 Mobile Robotics NMPC and whole-body control project for the Unitree Go2.

Repository: https://github.com/ArcKnight01/NMPC-WBC-legged-controller

Your objective is to ensure that my implementation conforms to the project's latest programming, documentation, ROS 2, and development standards, and to determine whether it is ready to commit to my development branch or submit through a merge request into `main`.

## 1. Retrieve the authoritative development standards from `main`

The development standards on my current branch may be outdated. The latest remote `main` branch is the authoritative source for programming conventions, documentation formats, and development procedures.

Before reviewing or modifying any files:

1. Locate the repository root.
2. Inspect the Git remotes and confirm which remote corresponds to the official GitHub NMPC-WBC-legged-controller repository.
3. Fetch the latest remote `main` branch.
4. Record the current branch, current commit, and latest remote `main` commit.
5. Read the development standards directly from the fetched `main` revision, without switching branches.

Assuming the official remote is named `origin`, use:

```bash
git remote -v
git status --short
git branch --show-current
git rev-parse HEAD

git fetch origin refs/heads/main:refs/remotes/origin/main
git rev-parse origin/main
```

Read the following files in their entirety from the latest remote `main` branch:

```bash
git show origin/main:docs/coding-standards/code_format.md
git show origin/main:docs/coding-standards/example_format.py
git show origin/main:docs/coding-standards/readme-format.md
git show origin/main:docs/coding-standards/design-doc-format.md
git show origin/main:docs/coding-standards/devops.md
git show origin/main:README.md
git show origin/main:docs/changelog/changelog.md
```

Inspect the `main` repository tree for any additional development standards or formatting instructions introduced since this prompt was written.

Use the exact fetched commit SHA as the reference for the standards throughout the review.

Compare the authoritative standards against the versions present on my current branch. Identify any discrepancies.

The following hierarchy applies:

- **Latest remote `main`:** Authoritative programming conventions, formatting instructions, documentation templates, architectural expectations, and development procedures.
- **Current working branch:** The implementation, configuration, tests, and package documentation being reviewed.
- **Existing examples on `main`:** Supplementary examples of how the authoritative standards are applied.

If my current branch contains an outdated version of a development standard, do not follow that outdated version.

Do not merge, rebase, cherry-pick, pull, switch branches, or overwrite local files to obtain the latest standards. Reading them through Git is sufficient.

Do not automatically replace the development standard files on my branch.

If fetching the latest `main` branch fails, report the failure. Do not silently substitute potentially outdated local standards or certify compliance against an unverified revision.

## 2. Establish implementation context

Inspect the relevant architecture diagrams, data dictionary, package documentation, implementation notes, configurations, and existing tests.

Where relevant, inspect these documents on both my current branch and the latest `main` revision.

Determine the responsibilities and intended behavior of the packages I am modifying.

Distinguish between:

- Existing functionality on `main`.
- Functionality introduced by my branch.
- Uncommitted implementation changes.
- Proposed functionality that has not been implemented.
- Architectural or interface changes introduced independently on `main`.

Do not assume that an architectural proposal reflects the current implementation.

## 3. Determine the scope of my changes

Inspect:

- Current Git branch.
- Current commit.
- Working tree status.
- Staged changes.
- Unstaged changes.
- Untracked files.
- Committed changes relative to the latest remote `main`.

Determine the appropriate merge base:

```bash
git merge-base HEAD origin/main
git diff origin/main...HEAD
git diff
git diff --cached
git ls-files --others --exclude-standard
```

If the official remote is not `origin`, adjust these commands accordingly.

Identify all affected packages, directories, functions, classes, interfaces, tests, and documentation.

Review the complete affected first-party source files, not only the modified lines. Inspect their callers and dependencies where necessary to understand their behavior.

Identify potential integration conflicts arising from changes independently introduced on `main`.

Preserve unrelated work and existing changes from other developers.

Do not modify unrelated packages or indiscriminately reformat the repository.

Do not reformat vendored third-party packages according to our first-party conventions. Review third-party modifications only where they are directly relevant to my changes, preserving the upstream style unless explicitly instructed otherwise.

## 4. Python code compliance

Review all relevant Python source files against the latest `main` versions of `docs/coding-standards/code_format.md` and `docs/coding-standards/example_format.py`.

Ensure compliance with the authoritative requirements for:

### Naming conventions

- Class, enumeration, and data class names.
- Functions, methods, modules, parameters, and variables.
- Constants and enumeration values.
- Private and protected implementation members.
- Approved function naming prefixes.
- Callback naming suffixes.
- Boolean predicates.
- Full-word identifiers.
- Established mathematical notation.

Never rename, shorten, or simplify existing variable names or identifiers without explicit approval. Apply the naming conventions to newly authored identifiers and report inconsistencies in existing identifiers.

### Formatting

Verify the exact repository conventions for:

- Function declarations and type annotations.
- Parameter and argument spacing.
- Parentheses, indexing, and operators.
- Blank lines.
- Vertical alignment.
- Imports.
- File and module headers.
- Class organization.
- Public and private methods.
- Comments.
- NumPy-style docstrings.
- Mathematical and algorithmic pseudocode.

Preserve the repository's required separation between documentation, pseudocode, and executable implementation.

Do not automatically apply Black, Ruff formatting, or another formatter if its output conflicts with the authoritative `docs/coding-standards/code_format.md` on `main`.

### Mathematical and algorithmic implementation

Ensure mathematical functions correspond directly to their mathematical formulation and pseudocode.

Distinguish between:

- Mathematical building blocks.
- Higher-level functions.
- Rare hybrid functions.

Ensure higher-level functions compose lower-level operations and clearly name intermediate results.

Do not introduce additional abstractions, helper functions, checks, assertions, optimization strategies, or alternative algorithms without explicit authorization.

Preserve existing validation, error handling, numerical safeguards, and safety constraints. Do not remove them under the guise of formatting compliance.

Flag substantive architectural or mathematical problems separately from formatting problems.

## 5. C++ code compliance

Review all relevant `.cpp`, `.hpp`, `.h`, and other C++ implementation files against the latest `main` version of `docs/coding-standards/code_format.md`.

Verify:

- Class, structure, enumeration, function, and variable naming.
- Approved C++ function prefixes.
- Callback naming suffixes.
- Header and implementation organization.
- Namespace organization.
- Access specifiers.
- Constructor and destructor declarations.
- Member organization.
- Const correctness.
- Reference and pointer conventions.
- Function declarations and definitions.
- Brace placement.
- Whitespace and vertical alignment.
- Include organization.
- Doxygen documentation.
- Mathematical and algorithmic pseudocode.
- Correspondence between declarations and definitions.
- Appropriate separation of mathematical implementations and ROS 2 interfaces.

Preserve existing class names, variable names, function names, algorithms, mathematical notation, and public interfaces.

Do not introduce a new C++ architecture, design pattern, helper function, or dependency solely to satisfy a generic programming convention.

Do not apply clang-format blindly where it contradicts the project's formatting rules.

## 6. ROS 2 package and interface compliance

Review affected ROS 2 packages against the latest conventions in `docs/coding-standards/code_format.md` and `docs/coding-standards/devops.md` from `main`.

Verify:

- ROS-independent mathematical and algorithmic core implementations.
- Thin ROS 2 node interfaces.
- Publisher, subscriber, callback, and timer naming.
- Correct message types.
- Topic naming and remapping.
- Coordinate frames and TF transforms.
- Units, timestamps, and simulated time.
- QoS compatibility.
- Parameter declarations and YAML configuration.
- Launch file behavior.
- Executable registration.
- Package manifests and direct dependencies.
- CMakeLists.txt, setup.py, and setup.cfg where applicable.
- Installation of required runtime resources.
- Registration of applicable tests.

Trace affected interfaces through upstream and downstream packages.

Ensure changes remain compatible with the locomotion control pipeline and with the waypoint interface of the companion traversability planner.

Compare affected interfaces against the latest implementation on `main` to identify potential integration problems.

Do not silently change ROS 2 interfaces, controller behavior, parameter defaults, velocity limits, or other integration contracts.

Report proposed interface changes separately and identify every affected package.

## 7. Source documentation

Ensure the affected source files contain accurate documentation according to the latest `docs/coding-standards/code_format.md` from `main`.

For Python, verify NumPy-style documentation, including parameters, returns, and exceptions where applicable.

For C++, verify Doxygen documentation of declarations and contracts according to the repository standard.

Document:

- Function responsibilities.
- Parameters and return values.
- Data types.
- Mathematical notation.
- Units, coordinate frames, and array dimensions where relevant.
- Preconditions and assumptions.
- Side effects.
- Relevant mathematical formulas and pseudocode.

Pseudocode must describe the actual implementation rather than an idealized alternative.

Do not include AI credits, references to Claude, development-session summaries, or references to the section numbers of `docs/coding-standards/code_format.md` inside source code or build manifests.

Preserve accurate authorship and existing attribution. Do not invent authors, creation dates, or licenses.

## 8. Package README compliance

For every affected first-party ROS 2 package, inspect its README.md and ensure that it follows the latest `docs/coding-standards/readme-format.md` retrieved from `main`.

Create a README.md if one is missing.

Follow the section order prescribed by the authoritative template. At the time this prompt was written, the section order was:

1. Header and description.
2. Nodes.
3. Installation.
4. Build.
5. Usage.
6. Configuration.
7. Launch Files.
8. Dependencies.
9. File Structure.
10. Key Files.
11. References.
12. Authors and Contributors.
13. License.
14. Notes.

If the latest template differs from this list, follow the latest template.

Include the centered package header and appropriate, accurate badges.

For each ROS 2 node, document:

- Default runtime name.
- Executable name.
- One-line description.
- Publishers and exact message types.
- Subscribers and exact message types.
- Services and actions where applicable.
- Required TF interfaces and relevant integration constraints.

Verify that installation, build, and usage commands reflect the actual implementation on my current branch.

Use a tree-formatted directory structure and relative links to key files.

Ensure dependencies agree with the package manifest and build configuration.

Keep descriptions concise. Move extensive theoretical explanations, architecture rationale, and implementation details into the appropriate documentation files.

Do not invent supported features, successful tests, dependencies, contributors, or compatibility claims.

Inspect the latest first-party README files on `main` as supplementary examples, where available. Until this repository has its own, use the package READMEs of the companion traversability repository, such as `src/path_planner/README.md` and `src/trajectory_follower/README.md`.

The latest `docs/coding-standards/readme-format.md` on `main` takes precedence over these examples.

Do not copy descriptions of functionality from `main` that do not apply to my implementation.

## 9. Directory-level design documentation

Recursively inspect the affected source directories and determine where directory-level design.md files are required by the latest `docs/coding-standards/design-doc-format.md` from `main`.

Create missing design.md files and update existing ones whenever the corresponding implementation has changed.

Inspect the latest design.md files on `main` as representative examples, where available. Until this repository has its own, use those of the companion traversability repository, such as `src/path_planner/core/Grid/design.md` and `src/trajectory_follower/trajectory_follower/design.md`.

Use these as supplementary examples. The latest `docs/coding-standards/design-doc-format.md` remains authoritative.

Each design.md must begin with `# Design` and a concise description of the directory's responsibility, unless the authoritative format has subsequently changed.

Include the applicable sections prescribed by the documentation standard:

- File Structure.
- Topics.
- Modules.
- Classes.
- Structures.
- Enumerations.
- Functions.
- Type Aliases.
- Constants.
- Namespaces.
- Subdirectories.

For each applicable class, document:

- Exact declaration.
- Source file links.
- Constructors and destructors.
- Public, protected, and private properties.
- Public, protected, and private methods.
- Static members.
- Related and nested types.

For every relevant function, document its exact signature and a concise description.

Provide an expanded reference for meaningful mathematical functions, nontrivial algorithms, consequential control flow, and functions with important interface contracts.

Include applicable sections in the order specified by the authoritative format document:

- Parameters.
- Returns.
- Exceptions.
- Mathematical Formulation.
- Mathematical Pseudocode.
- Algorithmic Pseudocode.
- Diagram.
- Preconditions.
- Postconditions.
- Side Effects.
- Complexity.
- Assumptions and Limitations.
- References.

Use KaTeX-compatible mathematical notation and concise, readable pseudocode.

Document distinct function implementations separately, even when they have similar names or mathematical formulations.

Preserve exact parameter names, types, qualifiers, default values, access specifiers, and return types.

Use qualified function headings and verify Markdown anchors.

Do not duplicate a subdirectory's complete documentation in its parent directory. Link to the subdirectory's design.md instead.

Do not create unnecessary design.md files in empty directories, generated directories, or directories containing only binary assets.

Verify every documented symbol against the actual implementation on my current branch.

## 10. Documentation consistency

Cross-check affected source code against:

- Package README files.
- Directory-level design.md files.
- Package-level docs directories.
- Repository README.
- Configuration files.
- Architecture diagrams.
- Data dictionary.
- Existing changelog entries.

Identify contradictions, outdated descriptions, broken relative links, invalid Markdown anchors, and inaccurate function signatures.

Correct documentation affected by my implementation.

Do not rewrite historical notes or existing changelog entries to conceal prior behavior.

If a changelog entry is appropriate, follow the latest convention on `main`. Do not fabricate a future commit hash or claim that uncommitted work has been committed.

Distinguish implemented functionality from proposed future functionality.

## 11. Build and test validation

Inspect the latest build instructions and applicable DevOps requirements from `main`, accounting for the actual dependencies and implementation on my current branch.

Before executing checks, verify that the appropriate ROS 2 underlay and Python environment are active.

Perform the applicable validation steps:

- Python syntax validation.
- Python import validation.
- Configured static analysis and lint checks, where compatible with project conventions.
- C++ compilation.
- ROS 2 package discovery.
- Dependency validation.
- Targeted colcon builds of affected packages and their dependencies.
- Existing Python unit tests.
- Existing C++ unit tests.
- Applicable ROS 2 integration tests.
- `colcon test-result --verbose`.

Use resource-appropriate build parallelism, particularly when compiling OCS2.

Check whether changes require downstream packages to be rebuilt or retested.

Run applicable deterministic regression tests when available.

Do not launch expensive simulation tests without first determining whether they are required and whether the environment supports them.

Do not operate the physical robot.

Do not delete or weaken existing tests merely to obtain passing results.

Do not claim that a check passed unless you actually executed it successfully.

Distinguish between checks that passed, checks that failed, and checks that could not be executed.

A successful build of my current branch does not necessarily demonstrate successful integration with the latest `main`. Report integration readiness separately.

## 12. Rules for making corrections

You are authorized to:

- Fetch the latest remote `main` branch.
- Read files directly from the fetched `main` revision.
- Correct formatting and whitespace.
- Correct inaccurate comments and pseudocode.
- Improve source documentation.
- Correct README formatting and factual inconsistencies.
- Create or update required design.md files.
- Correct broken documentation links.
- Run appropriate non-destructive build and test commands.

You are not authorized to:

- Change algorithmic behavior without approval.
- Rename existing identifiers without approval.
- Introduce unsolicited helper functions.
- Refactor unrelated code.
- Modify third-party packages unnecessarily.
- Remove safety checks or existing tests.
- Change dependencies or dependency versions without approval.
- Overwrite another developer's changes.
- Replace the development standard files on my branch automatically.
- Stage, commit, push, merge, rebase, cherry-pick, or force-push changes.
- Switch branches.
- Modify protected branches.

If a correction would alter runtime behavior or a public interface, report the issue, explain the underlying logic or mathematics, provide proposed pseudocode, and request approval before implementing it.

Keep formatting and documentation changes as small and localized as possible.

The latest development standards retrieved from `main` take precedence over any illustrative formatting or documentation requirements stated in this prompt.

## 13. Final compliance report

After completing the review and authorized corrections, provide the following report.

### Repository and standards revision

- Current working branch and commit.
- Official Git remote.
- Latest fetched `main` commit SHA.
- Merge-base commit.
- Number of commits ahead of and behind `main`.
- Development standard files retrieved from `main`.
- Differences between the current branch's standards and the latest standards.
- Potential merge conflicts and integration discrepancies.

### Review scope

- Packages and files reviewed.
- Committed and uncommitted changes.
- Affected interfaces and downstream packages.

### Code compliance

- Python compliance.
- C++ compliance.
- ROS 2 compliance.
- Source documentation compliance.
- Remaining issues requiring approval.

### Documentation compliance

- README files reviewed, created, or updated.
- design.md files reviewed, created, or updated.
- Other documentation discrepancies.
- Broken links or outdated interfaces.

### Validation

For every relevant check, report:

- Command executed.
- Result.
- PASS, FAIL, NOT RUN, or BLOCKED.
- Explanation of failures or blockers.

### Change summary

List every file modified and briefly explain why.

Distinguish formatting-only changes, documentation changes, and any explicitly approved implementation changes.

### Readiness assessment

Provide two separate conclusions:

1. Ready to commit to my development branch.
2. Ready to open a pull request into `main`.

Use READY, NOT READY, or NOT VERIFIED for each conclusion.

Identify remaining blockers, required CI checks, branch synchronization requirements, potential integration conflicts, and reviewer approval requirements.

Do not claim compliance with the latest development standards unless you successfully retrieved and reviewed the latest remote `main` revision.

Do not claim that local validation substitutes for CI or human review.

Do not commit, push, or merge anything. Present the final changes and recommendations for my review.
````
