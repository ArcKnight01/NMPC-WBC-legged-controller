# README Format

Prefer concise prose, diagrams, equations, code blocks and compact lists to tables in all project documentation. Reserve tables for genuine row-and-column comparisons or dense structured reference data when they materially improve readability. Do not add tables by default; preserve existing tables when useful.

Standard for `README.md` files in ROS 2 packages. The README is a concise overview of the package, its interfaces, and the steps required to install, build, run, and integrate it. Detailed technical documentation belongs in `docs/`.

## General Conventions

- Use Markdown and GitHub Flavored Markdown; use HTML only when needed for the centered header.
- Use one top-level heading, consistent section names, and the section order defined below.
- Keep descriptions to one line wherever possible. Prefer bullets and code blocks over tables.
- Use backticks for package, node, topic, parameter, executable, file, and directory names.
- Use relative links for repository files and direct links to external dependencies and references.
- Document actual interfaces, supported environments, and requirements; do not infer unverified functionality from filenames or advertise untested compatibility.
- Omit inapplicable sections and unused placeholders. For an existing node with no publishers or subscribers, write `None` under the corresponding label.
- Do not include AI credits, AI commentary, development-session summaries, or extraneous metadata. Preserve all required human and third-party attribution.
- Keep the README synchronized with the source code, `package.xml`, build configuration, launch files, and configuration files.

## Header

Inspired by [Pinocchio](https://github.com/stack-of-tasks/pinocchio/blob/devel/README.md) and [Coal](https://github.com/coal-library/coal/blob/devel/README.md).

1. Center the package name and optionally a project logo.
2. Place a centered row of compact, hyperlinked badges immediately below the title. Use Shields.io for static badges and the actual CI provider for dynamic build/test badges.
3. Include a one- or two-sentence package description.
4. List hyperlinked key dependencies and link to `docs/`.
5. Include a compact table of contents when useful; omit it for short READMEs.

Use only relevant, accurate badges: ROS distribution, operating system, language standard, CI status, documentation, license, and release version. Do not invent successful builds or tests. Link each badge to its corresponding resource. Avoid download counters, decorative badges, and AI-service badges. An optional logo should be stored in the repository and have descriptive alternative text.

## Section Order

1. Header and description
2. Nodes
3. Installation
4. Build
5. Usage
6. Configuration
7. Launch Files
8. Dependencies
9. File Structure
10. Key Files
11. References
12. Authors and Contributors
13. License
14. Notes (optional)

## Section Requirements

### Nodes

For each node, give its default runtime name and a one-line description. Include its executable name if different. List publishers and subscribers separately using the exact default topic names and message types. Preserve relative, absolute, and private naming; identify configurable or remapped names when relevant.

Use the same format for service servers/clients and action servers/clients where applicable. Include required and broadcast TF transforms where relevant. Include critical frame, timing, or QoS constraints briefly if they are necessary for integration; move complete interface specifications to `docs/`. Omit automatically generated infrastructure interfaces unless they are relevant.

### Installation and Build

Specify supported environments, prerequisites, clone commands, required branches or submodules, external repository imports, `rosdep` dependencies, and any mandatory manual dependency installation. Include commands with explicit working directories. Provide build and workspace-sourcing instructions and any required build options. Keep the primary installation procedure complete; move optional installation methods and troubleshooting to `docs/`.

### Usage

Include a minimal working `ros2 run` or `ros2 launch` example, as applicable. Document essential arguments. Move extended workflows, tutorials, simulation scenarios, and integration examples to `docs/`.

### Configuration and Launch Files

List relevant files as relative Markdown links, with one-line descriptions. Include only the parameters and launch arguments essential to basic operation. Move complete parameter specifications, tuning procedures, and detailed launch behavior to `docs/`.

### Dependencies

List direct ROS packages, external libraries, system dependencies, and external repositories where applicable. Link key dependencies to their official documentation or upstream repositories. Match `package.xml`, `CMakeLists.txt`, `setup.py`, and other applicable manifests. Required dependency installation must be covered in Installation. Do not enumerate all transitive dependencies.

### File Structure and Key Files

Show the main directory structure in a fenced `text` block, equivalent to `tree -L N` at the package root. Choose the depth necessary to show the main directories and significant files (usually 2–3). Exclude generated files, caches, and build artifacts. For example:

```bash
tree -L 3 -I 'build|install|log|__pycache__|.git|.venv'
```

List key implementation files with relative links and one-line descriptions. Move detailed class, function, and file-level architecture to `docs/`.

### References, Authors and Contributors, License

Link principal academic papers, original algorithm implementations, third-party repositories, and relevant documentation. Identify upstream implementations and forks accurately. List verified human authors, contributors, and maintainers. State the actual license and link to its license file (use the correct relative path for multi-package repositories). Preserve third-party licenses and required notices. Detailed literature reviews and derivations belong in `docs/`.

### Notes

Optional, at the end. Keep only concise, consequential known issues, compatibility limitations, essential workarounds, or version/commit requirements. Link to issue trackers, changelogs, or detailed documentation rather than duplicating histories. Do not relegate requirements necessary for installation or safe operation to Notes alone.

## README Template

Copy the contents of the following block into the package's `README.md`. Replace placeholders and remove examples, badges, or sections that do not apply. Jazzy, Ubuntu 24.04, and the C++ file structure below are examples, not mandatory compatibility requirements.

````markdown
<h1 align="center">package_name</h1>

<!-- Optional logo: include only if a real logo exists. -->
<!-- <p align="center"><img src="docs/assets/logo.png" width="400" alt="Package logo" /></p> -->

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="https://en.cppreference.com/w/cpp/17"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17" /></a>
  <a href="docs/"><img src="https://img.shields.io/badge/docs-view-brightgreen" alt="Documentation" /></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-LICENSE_NAME-blue" alt="License" /></a>
</p>

<!-- Optional CI badge: add inside the badge row only if the workflow exists.
<a href="https://github.com/OWNER/REPOSITORY/actions/workflows/WORKFLOW.yml"><img src="https://github.com/OWNER/REPOSITORY/actions/workflows/WORKFLOW.yml/badge.svg?branch=BRANCH" alt="Build status" /></a>
-->

One-line description of the package and its functionality.

**Key Dependencies:** [Dependency 1](DEPENDENCY_URL), [Dependency 2](DEPENDENCY_URL)

**Documentation:** [docs/](docs/)

## Table of Contents

- [Nodes](#nodes)
- [Installation](#installation)
- [Build](#build)
- [Usage](#usage)
- [Configuration](#configuration)
- [Launch Files](#launch-files)
- [Dependencies](#dependencies)
- [File Structure](#file-structure)
- [Key Files](#key-files)
- [References](#references)
- [Authors and Contributors](#authors-and-contributors)
- [License](#license)
- [Notes](#notes)

## Nodes

### `node_name`

One-line description of the node.

**Executable:** `executable_name`

**Publishers:**

- `/topic_name` (`message_package/msg/MessageType`): One-line description.

**Subscribers:**

- `/topic_name` (`message_package/msg/MessageType`): One-line description.
- `/another_topic_name` (`message_package/msg/MessageType`): One-line description.

**Service Servers:**

- `/service_name` (`service_package/srv/ServiceType`): One-line description.

**Service Clients:**

- `/service_name` (`service_package/srv/ServiceType`): One-line description.

**Action Servers:**

- `/action_name` (`action_package/action/ActionType`): One-line description.

**Action Clients:**

- `/action_name` (`action_package/action/ActionType`): One-line description.

**TF:**

- Required: `parent_frame` → `child_frame`: One-line description.
- Published: `parent_frame` → `child_frame`: One-line description.

## Installation

### Requirements

- Ubuntu 24.04
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/)
- [colcon](https://colcon.readthedocs.io/)
- [rosdep](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html) (initialized before use)

### Clone Repository

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <repository_url>
```

### Install Dependencies

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

<!-- Add required external repository imports, submodule initialization, and manual dependency installation in their actual execution order. -->

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-up-to package_name
source install/setup.bash
```

## Usage

```bash
ros2 run package_name executable_name
```

Or launch:

```bash
ros2 launch package_name example.launch.py
```

## Configuration

- [`config/parameters.yaml`](config/parameters.yaml): One-line description.

## Launch Files

- [`launch/example.launch.py`](launch/example.launch.py): One-line description.

## Dependencies

- [ROS package](DEPENDENCY_URL): One-line description.
- [External library](DEPENDENCY_URL): One-line description.

## File Structure

```text
package_name/
├── config/
│   └── parameters.yaml
├── docs/
├── include/
│   └── package_name/
├── launch/
│   └── example.launch.py
├── src/
│   └── node_name.cpp
├── test/
├── CMakeLists.txt
├── package.xml
├── README.md
└── LICENSE
```

## Key Files

- [`src/node_name.cpp`](src/node_name.cpp): One-line description.
- [`include/package_name/node_name.hpp`](include/package_name/node_name.hpp): One-line description.
- [`CMakeLists.txt`](CMakeLists.txt): Build configuration.
- [`package.xml`](package.xml): Package manifest and dependencies.

## References

- [Paper Title — Author et al. (Year)](PAPER_URL)
- [Upstream Repository](REPOSITORY_URL)

## Authors and Contributors

- [Author Name](PROFILE_URL): Author.
- [Contributor Name](PROFILE_URL): Contributor.
- [Maintainer Name](PROFILE_URL): Maintainer.

## License

This package is licensed under the [License Name](LICENSE).

## Notes

- [Known issue or relevant limitation](ISSUE_URL): One-line description.
````

## Formatting References

- [Markdown Guide](https://www.markdownguide.org/getting-started/)
- [GitHub Flavored Markdown](https://github.github.com/gfm/)
- [Shields.io](https://shields.io/docs/)
- [GitHub Actions workflow status badges](https://docs.github.com/en/actions/how-tos/monitor-workflows/add-a-status-badge)
- [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/)
- [ROS 2 package documentation](https://docs.ros.org/en/jazzy/How-To-Guides/Documenting-a-ROS-2-Package.html)
- [REP-149: Package Manifest Format Three](https://www.ros.org/reps/rep-0149.html)
