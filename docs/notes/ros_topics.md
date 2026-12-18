# ROS Topics

The ROS 2 topics in the Go2 simulation stack: who publishes each one, who reads it, and the conventions a new node has to follow to interface with them.

Nodes publish to topics, not to other nodes; any number of nodes can subscribe. Check the live graph with `ros2 topic list`, `ros2 topic info <topic>` (publisher and subscription counts) and `ros2 node info <node>`.

## Simulation and ros2_control

Started by `ros2 launch gz_quadruped_playground gazebo.launch.py`.

| Topic | Type | Publisher | Readers | Notes |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge` | every node with `use_sim_time:=true` | Sim time. `now()` is 0 until the first message arrives. |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` | `state_estimation_node`, `execution_interface`, `drive_robot` | About 1 kHz, reliable, depth 10. Joints in **alphabetical** order (`FL_calf, FL_hip, FL_thigh, FR_calf, ...`): always match by `name`, never by index. |
| `/imu_sensor_broadcaster/imu` | `sensor_msgs/Imu` | `imu_sensor_broadcaster` | `state_estimation_node` | In Gazebo the orientation field is the true orientation. |
| `/control_input` | `control_input_msgs/Inputs` | keyboard / joystick input, `drive_robot`, `waypoint_follower` | `unitree_guide_controller`, `ocs2_quadruped_controller` | `command` selects controller states or gaits (0 = no command). `lx`, `ly`, `rx`, `ry` are velocity sticks. For Go2 OCS2, full stick on `ly` commands 0.5 m/s forward. |
| `/effort_controller/commands` | `std_msgs/Float64MultiArray` | `execution_interface` | `effort_controller` (`effort_controllers/JointGroupEffortController`) | 12 joint torques, N·m, in the controller's YAML order (below). Exists only after `effort_controller` is spawned, which must be redone after every Gazebo restart (`execution_interface/scripts/`). |

## state_estimation

Started by `ros2 launch state_estimation state_estimation.launch.py`.

| Topic | Type | Publisher | Readers | Notes |
|---|---|---|---|---|
| `/Odometry` | `nav_msgs/Odometry` | `fast_lio` (`fastlio_mapping`, frame `camera_init`, child `body`) | `state_estimation_node` when `external_odometry_topic:=/Odometry` | Optional: started by the traversability fixed-route tests with `fast_lio:=true`. Fused by the delayed, DOF-selected sequential update (set `external_odometry_covariance_layout:=fast_lio` for this source; `external_odometry_dof: position_yaw` by default); any `nav_msgs/Odometry` source (VIO, localizer) works the same way. |
| `/foot_force/{FL,FR,RL,RR}` | `geometry_msgs/WrenchStamped` | `foot_force_bridge` (`ros_gz_bridge`) | `state_estimation_node` | Bridged from the Gazebo foot sensors `/<LEG>_foot_force`. Stance above 15 N. |
| `/state_estimation/odom` (param `output_topic`) | `nav_msgs/Odometry` | `state_estimation_node` | `waypoint_follower`; the swing-leg / gait nodes once wired | EKF base estimate with covariances, one message per IMU sample (about 1 kHz). Reliable, depth 10. `frame_id: odom`, `child_frame_id: base`. Twist in the **base** frame by default (`twist_frame: base`), in the odom frame with `twist_frame: world`. |
| `/state_estimation/measured_contact` | `traversability_aware_legged_interfaces/MeasuredFootContact` | `state_estimation_node` | WBC, `contact_height_node` | Per-foot measured contact and touchdown stamp; on a change, else at most every `measured_contact_period`; reliable, depth 10. |
| `/contact_points` | `sensor_msgs/PointCloud2` | `contact_height_node` (`elevation_mapping_custom`, traversability; started by the Go2 launch with `odometry_source:=state_estimation` and a mapper) | RViz (minimal view) | One point per confirmed touchdown: foot frame origin lowered by `foot_radius`, in `map_frame` (odom); evidence only, not fused by any mapper; reliable, depth 10. |
| `/state_estimation/innovation` | `std_msgs/Float64MultiArray` | `state_estimation_node` | analysis (consistency) | `[t, NIS_kin, dof_kin, NIS_odo, dof_odo]` per correction tick; `nan`, `0` when an update did not run. Optional sixth field with `publishers.innovation.include_odometry_rejection_count=true`: cumulative sequential external-odometry increment-gate rejections, reset on node-clock rewind. |
| `/tf` (`odom → base`) | `tf2_msgs/TFMessage` | `state_estimation_node` | | Only with `publish_tf: true` (default false). |
| `/tf_static` (`odom → camera_init`) | `tf2_msgs/TFMessage` | `state_estimation_node` | | The external odometry anchor $\mathbf T_{WO}$, re-sent at every re-anchor; with an external odometry topic and `publish_odometry_anchor_tf: true` (default). |
| `/ground_truth/odom` | `nav_msgs/Odometry` | `ground_truth_node` | evaluation, `waypoint_follower` (upper-bound runs) | True base state from Gazebo transport, about 60 Hz, reliable, depth 50. `frame_id: world`, twist in the base frame. Never published as TF. |
| `/drive_robot/segment` | `std_msgs/String` | `drive_robot` | logs | Name of the active scripted segment. |
| `/waypoint_follower/events` | `std_msgs/String` | `waypoint_follower` | logs, evaluation | One JSON object per event: start, reached, dwell_done, timeout, done. |

## Go2 path planning

| Topic | Type | Publisher | Readers | Notes |
|---|---|---|---|---|
| `/elevation_mapping_node/elevation_map_terrain` | `grid_map_msgs/GridMap` | elevation mapper | `traversability_costmap` | Go2 planner launches use geometric traversability, elevation and variance; the CNN `traversability` layer (also published) is read only when `cnn_traversability_weight` > 0. Under `mapping_profile:=default_gpu_configuration` it also carries `filled_elevation`, `filled_variance` and `inferred`, which the costmap reads as `elevation_layer`, `variance_layer` and `inferred_layer` (filled cells at most provisional). |
| `/elevation_mapping_node/elevation_map_filtered` | `grid_map_msgs/GridMap` | `elevation_mapping_custom` (`mapping_profile:=default_gpu_configuration` only) | RViz | Spike, hole-fill and plane-fill layers (`despiked_median`, `filled_elevation`, `inferred`, `plane_elevation` and their variances), 2 Hz. In this profile `elevation_map_terrain`'s features come from `filled_elevation`; `elevation` stays raw. |
| `/elevation_mapping_node/elevation_map_filter` | `grid_map_msgs/GridMap` | `elevation_mapping_cupy` (`mapping_source:=cupy`) | `foothold_planner` (CuPy overlay), RViz | CuPy's filtered maps from its plugins (`min_filter`, `smooth`, `inpaint`, `elevation`) plus, since 2026-12-17, the foothold planner's layers `foothold_smooth` (two 3×3 box passes of the despiked, hole-filled height, `eq:em-cupy-foothold-height-layer`), `variance` and `geometric_traversability`; 10 Hz. |
| `/costmap` | `grid_map_msgs/GridMap` | `traversability_costmap` | `path_planner`, `waypoint_follower` | Go2 default (`use_costmap:=true`; was `/sim/costmap`). Preserves map source time; `path_planner` runs `terrain_a_star`, `navigation_policy: staged`, on `footprint_traversability`, `footprint_cost_<deg>` and `footprint_class_<deg>` (`unknown_cost_policy: unknown_aware`); the follower reads `corridor_free` and `corridor_free_recovery`. |
| `/cost_image` | `sensor_msgs/Image` | `traversability_costmap` | RViz (CostImage) | Debug only: rgb8 image of `cost_image_layer`; white cheap, dark costly, red lethal, blue unknown; published only while subscribed. |
| `/path` | `nav_msgs/Path` | `path_planner` | waypoint follower | The path retains horizontal turns, terrain changes above the vertical pruning tolerance, and boundaries of unknown elevation. Waypoint z is the containing cell's finite ground elevation in the map frame when available, with a zero fallback. The follower uses planar tracking. Empty on arrival or planning failure, including stale map data or failed transforms. The Go2 source-age ceiling is 2 s. An empty path requests zero follower velocity through existing limits. |
| `/recovery_path` | `nav_msgs/Path` | `path_planner` (`navigation_policy: staged`) | waypoint follower | A stage C recovery path to the nearest assessed configuration, not to the goal. The follower caps the speed at `recovery_max_speed` and, with `reference: bspline`, uses `corridor_free_recovery` with the stop fallback. A path on `/path` ends recovery. Volatile. |

With `allow_unknown_start`, the Go2 costmap planner can route `/path` through unobserved cells in the fixed spawn disc or within `unknown_robot_radius` (1.0 m) of the current robot position. When the robot is at most `unknown_goal_distance` (1.5 m) from the goal, the planner also admits unobserved cells within `unknown_goal_zone_radius` (0.5 m) of the goal. In that range, `frontier_subgoal` plans directly to an unobserved in-map goal. Known lethal cells remain blocked. All three new parameters default to 0.0 m (off) outside the Go2 terrain overlay.

## Locomotion reference and execution

| Topic | Type | Publisher | Readers | Notes |
|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | waypoint follower or teleoperation | MPC, foothold planner, controller adapter | Our MPC preserves all six components until reference assembly. Active tracking uses heading-frame linear x and y and angular z. The support plane and optional elevation preview supply height, vertical velocity, and body tilt. |
| `/gait_scheduler/gait_schedule` | `traversability_aware_legged_interfaces/GaitSchedule` | `gait_scheduler` (`locomotion_reference`) | `foothold_planner`, `swing_leg_controller`, MPC, WBC | Planned contact schedule over one gait period (see below). Republished on a timer because the window slides with time; reliable, depth 1. Stand, walk or trot (`gait.preset`; a change raises `gait_revision`); trot by default. |
| `/stand_up` | `std_msgs/Empty` | `fixed_route_test` (`stand_up_source:=mpc`) or by hand | MPC (`stand_up.enabled` only) | MPC stand-up trigger (09.01): the MPC holds the current pose with all feet in stance until the first message, then ramps the base clearance and posture to standing over `stand_up.duration` (2 s). |
| `/foothold_planner/footholds` | `std_msgs/Float64MultiArray` | `foothold_planner` (`locomotion_reference`) | `swing_leg_controller`, MPC, WBC | Next touchdown point of each leg, odom frame, m: 12 values, `[x, y, z]` per leg in the order FL, FR, RL, RR (`layout.dim`: `legs` 4 × `xyz` 3). Raibert foothold moved onto the elevation map by `FootholdSelector`; where the map has no data, z is the base height minus 0.35 m. About 100 Hz, reliable, depth 1. Not published while the gait schedule or odometry is older than `input_timeout` (0.1 s). No header, so no stamp or frame id in the message. |
| `/foothold_planner/foothold_plan` | `traversability_aware_legged_interfaces/FootholdPlan` | `foothold_planner` (`locomotion_reference`) | MPC (planned: friction cones tilted to the terrain normal) | The same footholds as `/foothold_planner/footholds`, each with the unit terrain surface normal there and a validity flag (see below). Published right after it on every planning tick, so also about 100 Hz, reliable, depth 1, and not published while an input is stale. `header.stamp`: when computed; `header.frame_id`: the odometry's frame (`odom`). Parameter `foothold_plan_topic`. Each foothold also has `support_region` (`geometry_msgs/Point[]`, odom, counter-clockwise convex polygon) for the MPC's `foothold_mode: convex_region`; the planner leaves it empty for now. |
| `/foothold_planner/query_counts` | `std_msgs/Float64MultiArray` | `foothold_planner` | analysis | Opt-in per-planning-tick fields `[plan_time_s, admitted_terrain_time_s, bilinear, nearest, direct, missing, fallback_legs, measured, inferred, unknown_support]`. Zero terrain time means the header failed admission. Counts include scoring queries only. Strict direct queries use the containing cell for provenance. |
| `/elevation_mapping_node/elevation_map_raw` | `grid_map_msgs/GridMap` | `elevation_mapping_node` (CuPy or custom mapper), or `terrain_height_map` in exact-height simulation | `foothold_planner`, `mpc_node` in terrain-preview mode, `path_planner` in raw-map mode | The map carries `elevation`, `traversability` and `variance`. MPC samples `elevation` from a fresh grid in its odometry frame. The exact-height diagnostic supplies unit traversability and zero variance. |
| `/ctrl_msgs/joint_effort_command` | `traversability_aware_legged_interfaces/JointEffortCommand` | `wbc_node` (`terrain_aware_legged_wbc`) | `execution_interface` | `torque` (12 N·m) and `joint_rate_reference` (12 rad/s) in the controller's YAML order (FL, FR, RL, RR; hip, thigh, calf). Best effort, depth 1. `execution_interface` forwards them to `/effort_controller/commands` and `/velocity_controller/commands`, and publishes gains on `/kp_controller/commands` and `/kd_controller/commands`. |
| `/swing_leg_controller/joint_positions` | `std_msgs/Float64MultiArray` | `swing_leg_controller` (`locomotion_reference`) | WBC | 12 joint angle references, rad, in the `/effort_controller/commands` order (FL, FR, RL, RR; hip, thigh, calf). Swing legs follow `SwingTrajectory` from the lift-off point to their foothold, solved by Pinocchio IK from go2_description's URDF; stance legs hold the foot where its swing ended (measured angles before a leg's first swing). 200 Hz (sim time), reliable, depth 1. Not published while any input is older than `input_timeout` (0.1 s). Reads `/gait_scheduler/gait_schedule`, `/foothold_planner/footholds`, `/state_estimation/odom` and `/joint_states`. |


### `traversability_aware_legged_interfaces/GaitSchedule`

Defined in `interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg`. Read it with the helpers in `locomotion_reference/include/locomotion_reference/GaitScheduleLookup.hpp` (`computeContactsAt`, `computeNextTouchdownTime`, `isLegInStance`), so every node agrees on which legs are in stance.

| Field | Type | Meaning |
|---|---|---|
| `header` | `std_msgs/Header` | `stamp`: when the schedule was computed |
| `horizon` | `float64` | Length of the planned window from `header.stamp`, s: one gait period (0.6 s) |
| `event_times` | `float64[]` | Start time of each phase, s, ROS time (sim time in Gazebo), sorted. `event_times[0]` is `header.stamp`; the rest are the contact switches inside the window |
| `contacts` | `uint8[]` | Same length as `event_times`. `contacts[k]` holds from `event_times[k]` until `event_times[k+1]`, the last one until `header.stamp + horizon` |

Constants: `TROT_FL_RR = 9`, `TROT_FR_RL = 6`, `STANCE = 15`.

A contact mask has bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR (1 = stance), the same numbering as OCS2's legged modes: 9 = FL + RR (`LF_RH`), 6 = FR + RL (`RF_LH`), 15 = all four (`STANCE`). Leg `i`'s contact is `(contacts[k] >> (3 - i)) & 1`. The trot (T = 0.6 s, duty factor 0.5, the only gait implemented) switches every T/2, alternating 9 and 6; at t = 0.1 s:

```
event_times: [0.1, 0.3, 0.6]
contacts:    [9,   6,   9]
```

For OCS2's `ModeSchedule` (n event times, n + 1 modes), drop `event_times[0]` and copy the rest.

### `traversability_aware_legged_interfaces/FootholdPlan`

Defined in `interfaces/traversability_aware_legged_interfaces/msg/FootholdPlan.msg` and `Foothold.msg`; built by `convertFootholdsToFootholdPlanMessage` in `locomotion_reference/include/locomotion_reference/nodes/MessageConversions.hpp`.

| Field | Type | Meaning |
|---|---|---|
| `header` | `std_msgs/Header` | `stamp`: when the plan was computed; `frame_id`: the odom frame of every position and normal (the odometry's frame, `odom` when it names none) |
| `footholds` | `Foothold[4]` | One per leg, in the order FL, FR, RL, RR |
| `footholds[i].position` | `geometry_msgs/Point` | Touchdown point, m, odom frame; the same values as `/foothold_planner/footholds`, so z is the ground height (terrain, or the flat-ground fallback) + `selector.foot_height_offset` (0.02 m) |
| `footholds[i].normal` | `geometry_msgs/Vector3` | Unit terrain surface normal at the touchdown point, odom frame, +z up: central differences of the elevation map one cell (0.05 m) to either side, one-sided where a sample is unknown |
| `footholds[i].swing_apex_height` | `float64` | Swing apex height h, m, for the swing that lands on this foothold: `computeSwingApexHeight` over the straight segment from the foot's last planted foothold to this one, clamped to [`swing_apex.minimum_height`, `swing_apex.maximum_height`] (0.08-0.20 m) with `swing_apex.clearance` (0.05 m) over the highest terrain on the way; the minimum before the foot's first touchdown. 0 = not computed. Used by the MPC only with `swing_trajectory_source: locomotion_reference` |
| `footholds[i].is_valid` | `bool` | True when position and normal came from the elevation map; false when the flat-ground fallback was used (no map data, or the map is older than `terrain_timeout`), and then `normal` = (0, 0, 1) |

## Conventions

- **Leg order** in arrays and mode bits (`GaitSchedule.contacts`, foot-force topics, footholds): FL, FR, RL, RR, the same as OCS2's LF, RF, LH, RH.
- **Joint order** in torque arrays (`effort_controller`'s `joints:` list in `execution_interface/config/execution_interface.yaml`): FL, FR, RL, RR; hip, thigh, calf within each leg. `effort_controller` maps `data[i]` to the i-th listed joint and never looks at names, so every node that writes torques must use this order.
- **Twist frame on odometry:** `state_estimation_node` defaults to the base frame (REP 105), and `foothold_planner` rotates the twist from base to world, so it expects that. OCS2's `FromOdomTopic` expects the world frame (`twist_frame:=world`). Two consumers of one topic must agree, or one of them rotates the velocity twice.
- **Sim time:** run every node with `-p use_sim_time:=true` in Gazebo, or stamps and timers will not line up.
- **QoS compatibility:** a best-effort subscriber receives from a reliable publisher, not the reverse. A transient-local subscriber gets the latched message only if the publisher is transient local too.
