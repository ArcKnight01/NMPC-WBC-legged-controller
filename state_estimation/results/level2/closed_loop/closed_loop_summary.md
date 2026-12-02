# Closed loop: this EKF feeding `ocs2_quadruped_controller` through `FromOdomTopic` (Level 2, Phase 2)

Aidan's 2 m waypoint square (`trajectory_follower` with `go2.yaml`, follower on `/odom`), headless Gazebo, flat ground,
`scripts/run_ocs2_experiment.sh waypoints` with `ESTIMATOR=mine` (`estimator_type: "odom"`, this node on `/odom` with
`twist_frame:=world`). **In Gazebo the IMU orientation output is the true orientation** (checked: within 0.06°), so
every `imu_tilt` / `imu_full` result here is optimistic; on the Go2 it comes from the IMU's onboard filter.

## Outcome per setting

| Setting | CPU | Runs | Square completed | Where the robot fell |
|---|---|---|---|---|
| `filter`, decimation 2 (Phase 4) | unpinned | 2 | 0 | 10 s into the first side; during stand-up |
| `filter`, decimation 1 (Phase 4) | unpinned | 1 | 0 | 1.6 s into the walk |
| `filter`, decimation 2 | pinned | 1 | 0 | before trotting (stand-up) |
| `imu_tilt`, decimation 2 | pinned | 3 | 0 | trotting in place; 2.2 s and 5.3 s into the walk |
| `imu_full`, decimation 2 | pinned | 3 | 0 | at the start (0.3 m walked in 20 s); twice at or after the first corner (2.4 m walked) |
| `imu_full`, decimation 1 | pinned | 3 | 0 | twice near the start (11–13 s, under 0.2 m walked); once during stand-up |
| `imu_full`, decimation 2, `sensor_qos_depth` 2 | unpinned | 6 | **2** | 3.3 s and 6.8 s into the walk; at the first corner; trotting in place |

"Pinned": `SIM_CPUS=0-2 AUX_CPUS=3` (gz, OCS2 and the follower on cores 0–2; this node, the bridges, ground truth and the
recorder on core 3). Pinning added `/odom` gaps of 70–310 ms in the last 2 s of 9 of the 10 pinned runs (Phase 4 unpinned: under 20 ms), so the
pinned rows are a worse test of the estimate than intended.

## The two completed squares (`imu_full`, decimation 2, `sensor_qos_depth` 2)

True distance from the robot to each corner when the follower declared it reached (within 0.2 m on `/odom`), and the
estimator's error at that instant:

| Run | (2,0) | (2,2) | (0,2) | (0,0) | End | Estimator error at the corners |
|---|---|---|---|---|---|---|
| cl_full_d2_q2_1 | 0.21 m | 0.12 m | 0.24 m | 0.18 m | 0.16 m | 0.09, 0.14, 0.08, 0.05 m |
| cl_full_d2_q2_5 | 0.20 m | 0.22 m | 0.22 m | 0.26 m | 0.25 m | 0.01, 0.02, 0.07, 0.07 m |
| built-in, for comparison (4 runs) | 0.29–0.44 m | 0.61–0.91 m | 0.67–0.72 m | 0.15–0.30 m | 0.10–0.31 m | 0.47–0.78 m at (2,2) |

Estimator error over those runs: distance −0.3 % and −0.5 % (true path 8.9 and 9.6 m; with the built-in estimate the robot
walks 10.6–11.1 m, because the square comes out too large), final xy 0.06 and 0.08 m, velocity RMSE 0.082 and 0.087 m/s,
roll/pitch RMS ≤ 0.16°, final yaw −0.6° and −1.1°.

## Before each fall

`falls_diagnosis.md`: the 2 s before the first truth height below 0.25 m. Summary:

- `filter`: roll or pitch errors of 4–6° RMS (max 8°) before the falls, as in Phase 4.
- `imu_tilt` / `imu_full`: roll/pitch errors 0.04–1.2° RMS, heading within 2.1° for `imu_full` (one `imu_tilt` run
  14.5°), but vertical-velocity errors of 0.48–2.2 m/s RMS (against a true 0.2–0.4 m/s) in 10 of 16 falls, which may
  be the fall itself, not its cause. Two pinned `imu_full` falls had every error small right up to the fall.
- **Latency**: with the default 50-message sensor queues, `/odom` was typically 30–57 ms old at p50 and 50–80 ms at p95.
  `sensor_qos_depth` 2 cut that to 3–4 ms p50 and 8 ms p95, and the first two completed squares followed.
- Several falls came after the robot trotted near the start for 10–20 s without making progress (under 0.3 m walked).
  The built-in estimator showed the same stall-then-fall when this node ran unpinned alongside it (shadow mode, 0 of 4),
  so CPU load on this 4-core VM is a confound that is not removed in any closed-loop row.

## Recommendation

No setting completes the square reliably (best: 2 of 6), so the defaults stay `orientation_source: filter`,
`imu_decimation: 1`, `sensor_qos_depth: 50`. The most promising closed-loop setting is `orientation_source:=imu_full
imu_decimation:=2 sensor_qos_depth:=2`. The remaining gap is latency and CPU, which a C++ `StateEstimateBase` port would
remove (`docs/team_integration.md`, option B).
