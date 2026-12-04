# This EKF replayed offline with each `orientation_source` and IMU decimation (Level 2, Phase 2)

Same four complete waypoint squares (built-in estimator in control, all sensors recorded), replayed through `replay.run_replay` with the node's config and `orientation_source`, `imu_decimation` overridden; scored like `tools/evaluate_shadow_run.py`. Corner errors: the estimate's horizontal error when the follower reached each corner (odom tied to the world at the walk start). **In Gazebo the IMU orientation is the true orientation**, so the `imu_*` rows are optimistic.

| Bag | Setting | Distance error | Final xy | Velocity RMSE (v_z) | Roll / pitch RMS | Roll / pitch max | Final yaw / max | Corner errors (2,0) (2,2) (0,2) (0,0) end |
|---|---|---|---|---|---|---|---|---|
| pin_wp_1 | `filter`, decimation 1 | +0.3 % | 0.11 m | 0.044 (0.041) m/s | 0.45° / 0.45° | 0.9° / 1.3° | +2.0° / 4.3° | 0.03 0.01 0.04 0.08 0.12 |
| pin_wp_1 | `filter`, decimation 2 | +0.4 % | 0.29 m | 0.064 (0.061) m/s | 0.43° / 0.50° | 1.3° / 1.1° | +5.0° / 8.2° | 0.03 0.05 0.15 0.26 0.29 |
| pin_wp_1 | `imu_tilt`, decimation 1 | +0.1 % | 0.11 m | 0.043 (0.041) m/s | 0.03° / 0.03° | 0.3° / 0.4° | +1.8° / 4.8° | 0.02 0.02 0.05 0.11 0.12 |
| pin_wp_1 | `imu_tilt`, decimation 2 | +0.6 % | 0.30 m | 0.064 (0.061) m/s | 0.03° / 0.03° | 0.3° / 0.4° | +5.6° / 8.0° | 0.02 0.01 0.10 0.28 0.31 |
| pin_wp_1 | `imu_full`, decimation 1 | -0.6 % | 0.03 m | 0.043 (0.041) m/s | 0.03° / 0.03° | 0.3° / 0.4° | +0.1° / 1.4° | 0.02 0.03 0.01 0.02 0.02 |
| pin_wp_1 | `imu_full`, decimation 2 | -0.6 % | 0.04 m | 0.064 (0.061) m/s | 0.03° / 0.03° | 0.3° / 0.4° | +0.3° / 1.8° | 0.03 0.04 0.02 0.03 0.03 |
| ctrl_builtin_wp_1 | `filter`, decimation 1 | -0.3 % | 0.18 m | 0.052 (0.050) m/s | 0.77° / 0.50° | 1.7° / 1.2° | -6.6° / 6.6° | 0.05 0.04 0.13 0.19 0.18 |
| ctrl_builtin_wp_1 | `filter`, decimation 2 | -0.4 % | 0.19 m | 0.065 (0.062) m/s | 0.29° / 1.01° | 0.7° / 1.8° | +9.0° / 10.2° | 0.07 0.23 0.20 0.20 0.19 |
| ctrl_builtin_wp_1 | `imu_tilt`, decimation 1 | +0.2 % | 0.09 m | 0.052 (0.050) m/s | 0.02° / 0.02° | 0.2° / 0.2° | -2.8° / 5.4° | 0.04 0.10 0.07 0.09 0.09 |
| ctrl_builtin_wp_1 | `imu_tilt`, decimation 2 | +0.5 % | 0.20 m | 0.065 (0.062) m/s | 0.03° / 0.03° | 0.2° / 0.2° | +8.4° / 9.3° | 0.03 0.04 0.12 0.23 0.20 |
| ctrl_builtin_wp_1 | `imu_full`, decimation 1 | -0.7 % | 0.03 m | 0.052 (0.050) m/s | 0.02° / 0.02° | 0.2° / 0.2° | -0.1° / 0.6° | 0.04 0.04 0.03 0.03 0.03 |
| ctrl_builtin_wp_1 | `imu_full`, decimation 2 | -0.6 % | 0.02 m | 0.065 (0.062) m/s | 0.03° / 0.03° | 0.2° / 0.2° | -0.1° / 0.9° | 0.04 0.04 0.01 0.02 0.02 |
| ocs2_builtin_wp_1 | `filter`, decimation 1 | +3.4 % | 0.52 m | 0.120 (0.115) m/s | 1.03° / 0.94° | 2.3° / 6.6° | +4.5° / 16.1° | 0.13 0.39 0.58 0.56 0.55 |
| ocs2_builtin_wp_1 | `filter`, decimation 2 | +9.0 % | 1.19 m | 0.261 (0.232) m/s | 5.29° / 4.29° | 9.8° / 9.8° | +24.7° / 25.2° | 0.48 0.72 1.35 1.21 1.25 |
| ocs2_builtin_wp_1 | `imu_tilt`, decimation 1 | +3.3 % | 1.07 m | 0.119 (0.115) m/s | 0.09° / 0.05° | 1.9° / 0.8° | -42.2° / 43.5° | 0.02 0.56 1.03 1.03 1.05 |
| ocs2_builtin_wp_1 | `imu_tilt`, decimation 2 | +2.7 % | 0.69 m | 0.258 (0.235) m/s | 0.08° / 0.07° | 1.6° / 0.8° | -30.0° / 32.9° | 0.05 0.14 0.45 0.59 0.60 |
| ocs2_builtin_wp_1 | `imu_full`, decimation 1 | +1.1 % | 0.01 m | 0.119 (0.115) m/s | 0.09° / 0.06° | 1.9° / 0.8° | +0.3° / 15.6° | 0.09 0.12 0.10 0.04 0.04 |
| ocs2_builtin_wp_1 | `imu_full`, decimation 2 | +1.9 % | 0.07 m | 0.259 (0.235) m/s | 0.08° / 0.07° | 1.6° / 0.8° | +0.3° / 15.0° | 0.10 0.12 0.11 0.04 0.04 |
| ocs2_builtin_wp_2 | `filter`, decimation 1 | +5.9 % | 0.86 m | 0.132 (0.098) m/s | 2.23° / 4.45° | 11.4° / 8.9° | +47.9° / 48.0° | 0.15 0.79 0.92 0.91 0.86 |
| ocs2_builtin_wp_2 | `filter`, decimation 2 | +6.3 % | 1.28 m | 0.171 (0.124) m/s | 4.49° / 2.25° | 10.6° / 15.6° | +34.0° / 49.6° | 0.07 0.59 0.81 1.25 1.28 |
| ocs2_builtin_wp_2 | `imu_tilt`, decimation 1 | +5.1 % | 1.26 m | 0.125 (0.099) m/s | 0.23° / 0.15° | 5.8° / 2.7° | -37.9° / 38.0° | 0.08 0.02 0.10 1.34 1.26 |
| ocs2_builtin_wp_2 | `imu_tilt`, decimation 2 | +7.2 % | 0.72 m | 0.166 (0.124) m/s | 0.13° / 0.29° | 4.0° / 4.5° | -25.3° / 25.3° | 0.02 0.16 0.17 0.78 0.72 |
| ocs2_builtin_wp_2 | `imu_full`, decimation 1 | +2.7 % | 0.31 m | 0.125 (0.099) m/s | 0.23° / 0.15° | 5.8° / 2.7° | +0.1° / 4.8° | 0.01 0.03 0.02 0.30 0.30 |
| ocs2_builtin_wp_2 | `imu_full`, decimation 2 | +2.4 % | 0.27 m | 0.167 (0.124) m/s | 0.13° / 0.29° | 4.0° / 4.5° | -0.5° / 6.6° | 0.01 0.03 0.03 0.27 0.27 |

**Means over the four squares**

| Setting | Distance error (mean of abs.) | Final xy | Velocity RMSE | Roll / pitch RMS | Final yaw (mean of abs.) | Corner error (mean) |
|---|---|---|---|---|---|---|
| `filter`, decimation 1 | 2.5 % | 0.42 m | 0.087 m/s | 1.12° / 1.59° | 15.3° | 0.31 m |
| `filter`, decimation 2 | 4.0 % | 0.74 m | 0.140 m/s | 2.63° / 2.01° | 18.2° | 0.48 m |
| `imu_tilt`, decimation 1 | 2.2 % | 0.63 m | 0.085 m/s | 0.09° / 0.06° | 21.2° | 0.29 m |
| `imu_tilt`, decimation 2 | 2.7 % | 0.48 m | 0.138 m/s | 0.07° / 0.11° | 17.3° | 0.20 m |
| `imu_full`, decimation 1 | 1.3 % | 0.09 m | 0.085 m/s | 0.09° / 0.06° | 0.2° | 0.06 m |
| `imu_full`, decimation 2 | 1.4 % | 0.10 m | 0.139 m/s | 0.07° / 0.10° | 0.3° | 0.06 m |
