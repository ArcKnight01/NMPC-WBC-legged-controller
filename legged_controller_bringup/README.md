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
cd ~/Repos/ROS2/EECE555x_Projects/traversability
colcon build --packages-select legged_controller_bringup
source install/setup.bash
```

## Usage

With Gazebo, the Go2 and ros2_control already running (the launch does not start them, and it does not switch controllers):

```bash
ros2 launch legged_controller_bringup controller_stack.launch.py profile:=sim_blind world_name:=empty
```

Arguments: `profile` (default empty: each package's own config, so `wbc_node` refuses to start on the `.nan` commissioning values), `use_sim_time` (default `true`), `world_name` (Gazebo world for the ground truth node, default `empty`), `publish_tf` (default `false`).

## Configuration

A profile is a folder `config/profiles/<profile>/`. Each file in it is optional:

- `mpc.yaml`: overlay on `terrain_aware_legged_mpc/config/mpc.yaml`.
- `wbc.yaml`: overlay on `terrain_aware_legged_wbc/config/wbc.yaml`.
- `wbc_commissioning.yaml`: replaces `terrain_aware_legged_wbc/config/wbc_commissioning.yaml`, which stays all `.nan`.
- `execution_interface.yaml`: overlay on `execution_interface/config/execution_interface.yaml`.
- `profile.yaml`: `base`, a profile whose files are used where this one has none.

A file the profile lacks comes from its base profile, then from the package's own config. To add a configuration, add a folder with only the files that differ, and name a base if it extends another profile.

Profiles (simulation trial values from the 2026-12-06 runs; never on hardware):

- [`sim_blind`](config/profiles/sim_blind/): Gazebo with no elevation map and no foothold plan; flat-ground MPC, 4 SQP threads, the trial WBC ages and weights. Our MPC-WBC controller implementation trotted in place 5 of 5 runs and finished the 2 m waypoint square with it.
- [`sim_terrain_robust_map`](config/profiles/sim_terrain_robust_map/): `sim_terrain_robust` (robust WBC, foothold_plan MPC, our estimator; terrain-course loop 16/16 on the exact ground truth height, 2026-12-06) plus a `footholds.yaml` on the mapper's `elevation_map_raw`, so it runs beside a mapper and path_planner. With traversability `foothold_height_source:=gt` the foothold planner reads `/ground_truth/elevation_map` instead.
- [`sim_blind_threads8`](config/profiles/sim_blind_threads8/): `sim_blind` with 8 SQP threads: faster solves (21 against 36.5 ms), but the CPU reached 91 °C with Gazebo on a 50 s run.

## Launch Files

- [`launch/controller_stack.launch.py`](launch/controller_stack.launch.py): the stack with one profile.

## Dependencies

`launch`, `launch_ros`, and the five stack packages listed above (`package.xml`).

## File Structure

```text
legged_controller_bringup/
├── config/
│   └── profiles/
│       ├── sim_blind/            (profile.yaml, mpc.yaml, wbc.yaml, wbc_commissioning.yaml)
│       └── sim_blind_threads8/   (profile.yaml, mpc.yaml)
├── launch/
│   └── controller_stack.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Key Files

- [`launch/controller_stack.launch.py`](launch/controller_stack.launch.py): profile lookup (`get_profile_chain`, `get_profile_file`) and the stack's launch actions.
- [`config/profiles/sim_blind/wbc_commissioning.yaml`](config/profiles/sim_blind/wbc_commissioning.yaml): the trial WBC ages, tolerances and weights our MPC-WBC controller implementation walked with in simulation.

## Authors and Contributors

- Aidan Carrier

## License

MIT, see [`LICENSE`](../LICENSE).
