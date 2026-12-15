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

- `profile` (default `default`): a folder of `config/presets/`; empty uses each package's own config, so `wbc_node` refuses to start on the `.nan` commissioning values.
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

There are two profiles (simulation trial values; never on hardware): [`default`](config/presets/default/) and the alternative [`robust`](config/presets/robust/).

[`default`](config/presets/default/) It is the earlier `sim_cupy_rough` with every file of its chain copied in, so nothing is inherited:

- the profile the launch defaults already gave our state estimator with the CuPy and our elevation map;
- our swing curve with the foothold plan's terrain-aware apex, which won the 2026-12-10 course-tour A/B on our estimator against OCS2's swing spline (2/27 waypoints, stuck);
- the fall-audit fixes of `sim_blind_robust` (continuous contact switches, ROS control clock, execution-interface timing) and the `sim_blind` WBC commissioning and tuning values.

[`robust`](config/presets/robust/) (2026-12-15, `base: default`) restores `sim_terrain_robust` (NMPC 195668d, 2026-12-06): the robust WBC of `sim_blind_robust` with the MPC reading the foothold plan, the profile of the circle-around-the-mound waypoint runs with exact ground truth height and our state estimator's odometry. Everything else, including `footholds.yaml`, is inherited from `default`:

| Setting | `default` | `robust` |
|---|---|---|
| `wbc_node` `contact_geometry` | `terrain` (foothold-plan normals) | `world_up` ($\mathbf R_{WC} = \mathbf I$) |
| `wbc_node` `friction_pyramid` | `inner` | `outer` (Legubiao quadruped_ros2_control baseline's pyramid) |
| `mpc_node` `contact_constraints` | `building_blocks` | `ocs2` |
| `mpc_node` `swing_trajectory_source` | `locomotion_reference` (our swing curve, terrain-aware apex) | `ocs2` (OCS2's swing spline) |
| `mpc_node` `terrain_preview.enabled` | `true` (base height and tilt from the elevation map, since 2026-12-13) | `false` (from the foothold plan only) |
| `mpc_node` `terrain_attitude.roll_weight` | `1.0` (reference roll aligned with the terrain) | `0.0` (reference roll held level; isolates the roll alignment, 2026-12-15) |

`default` is not Legubiao quadruped_ros2_control baseline's configuration: it shares the baseline's MPC cost diagonals (`task.info`, `Q_diagonal` and `R_diagonal` in `terrain_aware_legged_mpc/config/tuning_config.yaml`) and its ROS-clock control tick, but uses our swing curve, our contact constraints, terrain contact normals, the inner friction pyramid and the elevation-map base preview. `robust` is closer to the baseline (OCS2 swing spline and contact constraints, outer pyramid, world-up contacts) while keeping our state estimator, WBC and the foothold plan.

The odometry frame, the foothold planner and flat-ground terrain, which used to need separate profiles, are the run settings above. The 18 earlier profiles were deleted on 2026-12-14; git history keeps them.

## Launch Files

- [`launch/controller_stack.launch.py`](launch/controller_stack.launch.py): the stack with one profile (`default` or `robust`).

## Dependencies

`launch`, `launch_ros`, and the five stack packages listed above (`package.xml`).

## File Structure

```text
legged_controller_bringup/
├── config/
│   ├── presets/
│   │   ├── default/              (profile.yaml, mpc.yaml, wbc.yaml, wbc_tuning.yaml, wbc_commissioning.yaml,
│   │   │                          footholds.yaml, execution_interface.yaml)
│   │   └── robust/               (profile.yaml, mpc.yaml, wbc.yaml; the rest from default)
│   └── run_overlays/             (flat_ground_mpc.yaml, flat_ground_wbc.yaml)
├── launch/
│   └── controller_stack.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Key Files

- [`launch/controller_stack.launch.py`](launch/controller_stack.launch.py): profile lookup (`get_profile_chain`, `get_profile_file`) and the stack's launch actions.
- [`config/presets/default/profile.yaml`](config/presets/default/profile.yaml): why these settings, and what the run settings replace.
- [`config/presets/default/wbc_commissioning.yaml`](config/presets/default/wbc_commissioning.yaml): the trial WBC ages, tolerances and weights our MPC-WBC controller implementation walked with in simulation.

## Authors and Contributors

- Aidan Carrier

## License

MIT, see [`LICENSE`](../LICENSE).
