# Level 2 results (simulation only)

The method and the full discussion are in [REPORT.md](../../REPORT.md), section "Level 2".

| File | Contents |
|---|---|
| [`level2_results.md`](level2_results.md), [`.csv`](level2_results.csv) | **Main table.** Shadow mode: the controller's built-in estimator in control, this EKF alongside on `/state_estimation/odom`; 1 stand, 2 straight, 3 waypoint runs; both against ground truth, plus this EKF replayed offline over the same recordings |
| [`level2_corners.csv`](level2_corners.csv) | Waypoint corners of those runs |
| [`complete_squares/`](complete_squares/level2_results.md) | The four completed squares with the built-in estimator in control (one live shadow run and three runs scored by offline replay), with corner distances |
| [`runs/`](runs/) | Per-run metrics, corners and the four-panel figure (paths, distance error over time, position and attitude errors) |
| [`orientation_source_replay.md`](orientation_source_replay.md) | `orientation_source` × IMU decimation, offline, on the four complete squares |
| [`closed_loop/`](closed_loop/closed_loop_summary.md) | This EKF in the loop through `FromOdomTopic`: outcome per setting, the two completed squares, the state before each fall |

Figures to show: [`runs/pin_wp_1_shadow.png`](runs/pin_wp_1_shadow.png) (paths and distance error over time, waypoint
square), [`runs/pin_straight_1_shadow.png`](runs/pin_straight_1_shadow.png) (straight walk) and
[`closed_loop/cl_full_d2_q2_5_ocs2_waypoints.png`](closed_loop/cl_full_d2_q2_5_ocs2_waypoints.png) (a square completed
with this EKF in the loop).

In Gazebo the IMU orientation output is the true orientation, so the built-in estimator's attitude and every
`imu_tilt` / `imu_full` result are optimistic.
