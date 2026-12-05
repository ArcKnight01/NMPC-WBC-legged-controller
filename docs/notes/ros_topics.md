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
| `/control_input` | `control_input_msgs/Inputs` | keyboard / joystick input, `drive_robot`, `waypoint_follower` | `unitree_guide_controller`, `ocs2_quadruped_controller` | `command` selects controller states or gaits (0 = no command); `lx`, `ly`, `rx`, `ry` are velocity sticks. |
| `/effort_controller/commands` | `std_msgs/Float64MultiArray` | `execution_interface` | `effort_controller` (`effort_controllers/JointGroupEffortController`) | 12 joint torques, N·m, in the controller's YAML order (below). Exists only after `effort_controller` is spawned, which must be redone after every Gazebo restart (`execution_interface/scripts/`). |

## state_estimation

Started by `ros2 launch state_estimation state_estimation.launch.py`.

| Topic | Type | Publisher | Readers | Notes |
|---|---|---|---|---|
| `/foot_force/{FL,FR,RL,RR}` | `geometry_msgs/WrenchStamped` | `foot_force_bridge` (`ros_gz_bridge`) | `state_estimation_node` | Bridged from the Gazebo foot sensors `/<LEG>_foot_force`. Stance above 15 N. |
| `/state_estimation/odom` (param `output_topic`) | `nav_msgs/Odometry` | `state_estimation_node` | `waypoint_follower`; the swing-leg / gait nodes once wired | EKF base estimate with covariances, one message per IMU sample (about 1 kHz). Reliable, depth 10. `frame_id: odom`, `child_frame_id: base`. Twist in the **base** frame by default (`twist_frame: base`), in the odom frame with `twist_frame: world`. |
| `/tf` (`odom → base`) | `tf2_msgs/TFMessage` | `state_estimation_node` | | Only with `publish_tf: true` (default false). |
| `/ground_truth/odom` | `nav_msgs/Odometry` | `ground_truth_node` | evaluation, `waypoint_follower` (upper-bound runs) | True base state from Gazebo transport, about 60 Hz, reliable, depth 50. `frame_id: world`, twist in the base frame. Never published as TF. |
| `/drive_robot/segment` | `std_msgs/String` | `drive_robot` | logs | Name of the active scripted segment. |
| `/waypoint_follower/events` | `std_msgs/String` | `waypoint_follower` | logs, evaluation | One JSON object per event: start, reached, dwell_done, timeout, done. |

## Locomotion reference and execution

| Topic | Type | Publisher | Readers | Notes |
|---|---|---|---|---|
| `/gait_scheduler/gait_schedule` | `traversability_aware_legged_interfaces/GaitSchedule` | `gait_scheduler` (`locomotion_reference`) | `footholds_planner`, `swing_leg_controller`, MPC, WBC | Planned contact schedule over one gait period (see below). Republished on a timer because the window slides with time; reliable, depth 1. For now always trotting. |
| `/footholds_planner/footholds` | `std_msgs/Float64MultiArray` | `footholds_planner` (`locomotion_reference`) | `swing_leg_controller`, MPC, WBC | Next touchdown point of each leg, odom frame, m: 12 values, `[x, y, z]` per leg in the order FL, FR, RL, RR (`layout.dim`: `legs` 4 × `xyz` 3). Raibert foothold moved onto the elevation map by `FootholdSelector`; where the map has no data, z is the base height minus 0.35 m. About 100 Hz, reliable, depth 1. Not published while the gait schedule or odometry is older than `input_timeout` (0.1 s). No header, so no stamp or frame id in the message. |
| `/elevation_mapping_node/elevation_map_raw` | `grid_map_msgs/GridMap` | `elevation_mapping_node` (`elevation_mapping_cupy`) | `footholds_planner` | Layers `elevation`, `traversability`, `variance`, 8 × 8 m at 0.05 m, odom frame, 5 Hz. `/elevation_mapping_node/elevation_map_filter` (3 Hz) has `min_filter`, `smooth`, `inpaint`, `elevation`. Published only while subscribed. |
| `/ctrl_msgs/torque_output` | `std_msgs/Float64MultiArray` | WBC (planned) | `execution_interface` | 12 torques in the controller's YAML order. `execution_interface` subscribes best effort, depth 1, and checks the length before forwarding. |
| `/swing_leg_controller/joint_positions` | `std_msgs/Float64MultiArray` | `swing_leg_controller` (`locomotion_reference`) | WBC | 12 joint angle references, rad, in the `/effort_controller/commands` order (FL, FR, RL, RR; hip, thigh, calf). Swing legs follow `SwingTrajectory` from the lift-off point to their foothold, solved by Pinocchio IK from go2_description's URDF; stance legs hold the foot where its swing ended (measured angles before a leg's first swing). 200 Hz (sim time), reliable, depth 1. Not published while any input is older than `input_timeout` (0.1 s). Reads `/gait_scheduler/gait_schedule`, `/footholds_planner/footholds`, `/state_estimation/odom` and `/joint_states`. |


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

## Conventions

- **Leg order** in arrays and mode bits (`GaitSchedule.contacts`, foot-force topics, footholds): FL, FR, RL, RR, the same as OCS2's LF, RF, LH, RH.
- **Joint order** in torque arrays (`effort_controller`'s `joints:` list in `execution_interface/config/execution_interface.yaml`): FL, FR, RL, RR; hip, thigh, calf within each leg. `effort_controller` maps `data[i]` to the i-th listed joint and never looks at names, so every node that writes torques must use this order.
- **Twist frame on odometry:** `state_estimation_node` defaults to the base frame (REP 105), and `footholds_planner` rotates the twist from base to world, so it expects that. OCS2's `FromOdomTopic` expects the world frame (`twist_frame:=world`). Two consumers of one topic must agree, or one of them rotates the velocity twice.
- **Sim time:** run every node with `-p use_sim_time:=true` in Gazebo, or stamps and timers will not line up.
- **QoS compatibility:** a best-effort subscriber receives from a reliable publisher, not the reverse. A transient-local subscriber gets the latched message only if the publisher is transient local too.
