<h1 align="center">legged_controller_bringup</h1>

<p align="center">
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy" /></a>
  <a href="https://releases.ubuntu.com/24.04/"><img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04" /></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT License" /></a>
</p>

One launch file for the custom Go2 controller stack (state estimation, gait scheduler, MPC, WBC and execution interface), with named parameter profiles chosen by `profile:=` instead of edited YAML files.

**Key Dependencies:** [`state_estimation`](../state_estimation/), [`locomotion_reference`](../locomotion_reference/), [`terrain_aware_legged_mpc`](../terrain_aware_legged_mpc/), [`terrain_aware_legged_wbc`](../terrain_aware_legged_wbc/), [`execution_interface`](../execution_interface/)

**Documentation:** [`docs/notes/mpc_wbc_gap_map_and_sim_findings_2026-12-06.md`](../docs/notes/mpc_wbc_gap_map_and_sim_findings_2026-12-06.md) (the runs behind the sim profiles)

## Nodes

None of its own. The launch file starts `state_estimation` and `ground_truth` (with the foot force bridge), `gait_scheduler`, `mpc_node`, `wbc_node` and `execution_interface`; their topics are in each package's README.

## Installation

Part of the [NMPC-WBC-legged-controller](../README.md#installation) repository; no extra dependencies.

## Build

```bash
# from the traversability root
colcon build --packages-select legged_controller_bringup
source install/setup.bash
```

## Usage

With Gazebo, the Go2 and ros2_control already running (the launch does not start them, and it does not switch controllers):

```bash
ros2 launch legged_controller_bringup controller_stack.launch.py world_name:=empty
```

Arguments:

- `profile` (default `default`, the tuned settings): a folder of `config/presets/` (default, experimental, blind, baseline_legubiao, baseline_hybrid); empty uses each package's own config, so `wbc_node` refuses to start on the `.nan` commissioning values.
- `odom_frame` (default empty: the profile's `odom`): `world` for ground-truth odometry; set last on `mpc_node` and `wbc_node`.
- `foothold_planner` (default `auto`: start it when the profile has `footholds.yaml`): `false` when the run starts its own or has no map; `true` requires it.
- `terrain` (default empty: the profile's): `flat_ground` adds [`config/run_overlays/flat_ground_mpc.yaml`](config/run_overlays/flat_ground_mpc.yaml) and [`flat_ground_wbc.yaml`](config/run_overlays/flat_ground_wbc.yaml) for runs with no elevation map.
- `use_sim_time` (default `true`), `world_name` (Gazebo world for the ground truth node, default `empty`), `publish_tf` (default `false`), `odometry_topic`, `external_odometry_topic`, `gait_parameters_file`, `mpc_gait_file`, `mpc_stand_up`, `footholds_extra_parameters_file`.

## Configuration

A profile is a folder `config/presets/<profile>/`. Each file in it is optional:

- `mpc.yaml`, `wbc.yaml`: overlays on the MPC and WBC parameter files.
- `wbc_tuning.yaml`, `wbc_commissioning.yaml`: replace the WBC's tuning file and its all-`.nan` commissioning file.
- `footholds.yaml`: starts `foothold_planner` with this overlay (subject to `foothold_planner`).
- `execution_interface.yaml`, `state_estimation.yaml`: overlays on those packages' files.
- `profile.yaml`: `base`, a profile whose files are used where this one has none.

The live profiles (owner 2026-12-17; simulation trial values, never on hardware). Each one's settings table, with the
evidence for every value, is in traversability `docs/PROFILE_SETTINGS/`; its README compares them.

| Profile | What it is | Files of its own | `base` |
|---|---|---|---|
| [`default`](config/presets/default/profile.yaml) | the tuned settings: `sim_terrain_robust` (NMPC 54c6d58, 2026-12-06), the robust WBC of `sim_blind_robust` with the MPC reading the foothold plan, plus the 2026-12-17 tuning winners; named robust until 2026-12-17 | all nine | none |
| [`experimental`](config/presets/experimental/profile.yaml) | the tuning sandbox: exact copies of default's files, which the tuning runner edits one trial at a time and restores from default | five copies | `default` |
| [`blind`](config/presets/blind/profile.yaml) | default without the map, flat worlds only: flat-ground height reference, no plan swing heights, no touchdown tracking | `mpc.yaml` | `default` |
| [`baseline_legubiao`](config/presets/baseline_legubiao/profile.yaml) | our MPC-WBC controller implementation with the Legubiao quadruped_ros2_control baseline's settings, plus only what it needs to stay up in simulation | see `profile.yaml` | none |
| [`baseline_hybrid`](config/presets/baseline_hybrid/profile.yaml) | baseline_legubiao plus our swing leg controller (foothold plan swing heights and touchdown tracking) | see `profile.yaml` | `baseline_legubiao` |

The baselines run inside our MPC-WBC controller implementation (`stack:=custom`); the Legubiao controllers
themselves are `stack:=legubiao` (Legubiao quadruped_ros2_control baseline) and `stack:=hybrid` (Legubiao
quadruped_ros2_control with our swing leg controller), which take no profile.

`profile.yaml` of each profile lists its differences from its base or from Legubiao, with the record of each value.
The retired profiles, among them the earlier default (`legacy_default`, the 2026-12-14 `sim_cupy_rough` chain: our
swing curve, terrain contact normals, the inner friction pyramid and the map base preview), are archived in
[`docs/archive/`](docs/archive/README.md), which no launch file reads.

The odometry frame, the foothold planner and flat-ground terrain, which used to need separate profiles, are the run settings above.

## Launch Files

- [`launch/controller_stack.launch.py`](launch/controller_stack.launch.py): the stack with one profile (`default`, or any folder of `config/presets/`).

## Dependencies

`launch`, `launch_ros`, and the five stack packages listed above (`package.xml`).

## File Structure

```text
legged_controller_bringup/
├── config/
│   ├── presets/
│   │   ├── default/              (profile.yaml, mpc.yaml, wbc.yaml, wbc_tuning.yaml, wbc_commissioning.yaml,
│   │   │                          footholds.yaml, execution_interface.yaml, state_estimation.yaml, task.info)
│   │   ├── experimental/         (copies of default's footholds, mpc, state_estimation, wbc, wbc_commissioning)
│   │   ├── blind/                (profile.yaml, mpc.yaml; the rest from default)
│   │   ├── baseline_legubiao/
│   │   └── baseline_hybrid/      (the rest from baseline_legubiao)
│   └── run_overlays/             (flat_ground_mpc.yaml, flat_ground_wbc.yaml)
├── docs/archive/                (retired profiles, legacy_default among them; not read)
├── launch/
│   └── controller_stack.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Key Files

- [`launch/controller_stack.launch.py`](launch/controller_stack.launch.py): profile lookup (`get_profile_chain`, `get_profile_file`) and the stack's launch actions.
- [`config/presets/default/profile.yaml`](config/presets/default/profile.yaml): why these settings, and every difference from legacy_default.
- [`config/presets/default/wbc_commissioning.yaml`](config/presets/default/wbc_commissioning.yaml): the trial WBC ages, tolerances and weights our MPC-WBC controller implementation walked with in simulation.

## Authors and Contributors

- Aidan Carrier

## License

MIT, see [`LICENSE`](../LICENSE).
