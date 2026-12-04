# Level 2: built-in estimator vs this EKF on the same runs (shadow mode)

Errors against Gazebo ground truth over the run window (1 s after trotting starts to the trot stop; the stand segment for the standing run), estimates aligned once at the window start by translation and yaw. Distance error: (estimated - true) path length / true path length.

## Per run

| Run | Estimator | Distance error | Final xy error | Final 3D error | Velocity RMSE | Roll RMS | Pitch RMS | Final yaw error | Yaw RMS |
|---|---|---|---|---|---|---|---|---|---|
| pin_wp_1 | built-in (live) | -19.3 % | 0.111 m | 0.111 m | 0.083 m/s | 0.01° | 0.02° | -0.0° | 0.0° |
| pin_wp_1 | this EKF (live shadow) | +3.9 % | 0.383 m | 0.383 m | 0.155 m/s | 2.73° | 1.75° | +11.5° | 4.9° |
| pin_wp_1 | this EKF (replay, all samples) | +0.3 % | 0.111 m | 0.111 m | 0.044 m/s | 0.45° | 0.45° | +2.0° | 1.8° |
| ctrl_builtin_wp_1 | built-in (live) | -19.8 % | 0.068 m | 0.068 m | 0.083 m/s | 0.02° | 0.01° | -0.0° | 0.0° |
| ctrl_builtin_wp_1 | this EKF (replay, all samples) | -0.3 % | 0.181 m | 0.182 m | 0.052 m/s | 0.77° | 0.50° | -6.6° | 3.7° |
| ocs2_builtin_wp_1 | built-in (live) | -18.4 % | 0.156 m | 0.156 m | 0.135 m/s | 0.03° | 0.04° | +0.0° | 0.6° |
| ocs2_builtin_wp_1 | this EKF (replay, all samples) | +3.4 % | 0.516 m | 0.520 m | 0.120 m/s | 1.03° | 0.94° | +4.5° | 4.6° |
| ocs2_builtin_wp_2 | built-in (live) | -19.7 % | 0.108 m | 0.108 m | 0.153 m/s | 0.27° | 0.20° | -0.0° | 0.5° |
| ocs2_builtin_wp_2 | this EKF (replay, all samples) | +5.9 % | 0.856 m | 1.333 m | 0.132 m/s | 2.23° | 4.45° | +47.9° | 26.7° |

## Means of the absolute errors

| Group | Estimator | Distance error | Final xy error | Final 3D error | Velocity RMSE | Roll RMS | Pitch RMS | Final yaw error | Yaw RMS |
|---|---|---|---|---|---|---|---|---|---|
| mean of abs., waypoints (4 runs) | built-in (live) | 19.3 % | 0.111 m | 0.111 m | 0.113 m/s | 0.08° | 0.06° | 0.0° | 0.3° |
| mean of abs., waypoints (1 runs) | this EKF (live shadow) | 3.9 % | 0.383 m | 0.383 m | 0.155 m/s | 2.73° | 1.75° | 11.5° | 4.9° |
| mean of abs., waypoints (4 runs) | this EKF (replay, all samples) | 2.5 % | 0.416 m | 0.536 m | 0.087 m/s | 1.12° | 1.59° | 15.3° | 9.2° |
| mean of abs., all (4 runs) | built-in (live) | 19.3 % | 0.111 m | 0.111 m | 0.113 m/s | 0.08° | 0.06° | 0.0° | 0.3° |
| mean of abs., all (1 runs) | this EKF (live shadow) | 3.9 % | 0.383 m | 0.383 m | 0.155 m/s | 2.73° | 1.75° | 11.5° | 4.9° |
| mean of abs., all (4 runs) | this EKF (replay, all samples) | 2.5 % | 0.416 m | 0.536 m | 0.087 m/s | 1.12° | 1.59° | 15.3° | 9.2° |

## Waypoint corners

`corner_dist`: true distance from the robot to the corner when the follower (on the built-in /odom) declared it reached (within 0.2 m), odom tied to the world at the start of the walk. The other columns: each estimate's horizontal error at that instant.

| Run | Corner | Event | Time (s) | Corner distance | built-in (live) error | this EKF (live shadow) error | this EKF (replay, all samples) error |
|---|---|---|---|---|---|---|---|
| pin_wp_1 | (2, 0) | reached | 6.4 | 0.285 m | 0.469 m | 0.086 m | 0.025 m |
| pin_wp_1 | (2, 2) | reached | 25.3 | 0.831 m | 0.700 m | 0.368 m | 0.009 m |
| pin_wp_1 | (0, 2) | reached | 38.3 | 0.705 m | 0.508 m | 0.470 m | 0.043 m |
| pin_wp_1 | (0, 0) | reached | 49.9 | 0.203 m | 0.081 m | 0.385 m | 0.082 m |
| pin_wp_1 | (0, 0) | end | 63.4 | 0.128 m | 0.103 m | 0.378 m | 0.121 m |
| ctrl_builtin_wp_1 | (2, 0) | reached | 8.4 | 0.365 m | 0.557 m | – | 0.047 m |
| ctrl_builtin_wp_1 | (2, 2) | reached | 25.9 | 0.909 m | 0.775 m | – | 0.043 m |
| ctrl_builtin_wp_1 | (0, 2) | reached | 36.7 | 0.704 m | 0.511 m | – | 0.128 m |
| ctrl_builtin_wp_1 | (0, 0) | reached | 48.8 | 0.153 m | 0.053 m | – | 0.186 m |
| ctrl_builtin_wp_1 | (0, 0) | end | 60.8 | 0.100 m | 0.056 m | – | 0.182 m |
| ocs2_builtin_wp_1 | (2, 0) | reached | 10.9 | 0.437 m | 0.470 m | – | 0.131 m |
| ocs2_builtin_wp_1 | (2, 2) | reached | 34.3 | 0.612 m | 0.582 m | – | 0.392 m |
| ocs2_builtin_wp_1 | (0, 2) | reached | 47.1 | 0.671 m | 0.495 m | – | 0.579 m |
| ocs2_builtin_wp_1 | (0, 0) | reached | 59.2 | 0.284 m | 0.130 m | – | 0.561 m |
| ocs2_builtin_wp_1 | (0, 0) | end | 75.0 | 0.314 m | 0.142 m | – | 0.549 m |
| ocs2_builtin_wp_2 | (2, 0) | reached | 8.7 | 0.336 m | 0.535 m | – | 0.153 m |
| ocs2_builtin_wp_2 | (2, 2) | reached | 24.4 | 0.846 m | 0.757 m | – | 0.790 m |
| ocs2_builtin_wp_2 | (0, 2) | reached | 39.2 | 0.715 m | 0.516 m | – | 0.920 m |
| ocs2_builtin_wp_2 | (0, 0) | reached | 55.7 | 0.295 m | 0.100 m | – | 0.914 m |
| ocs2_builtin_wp_2 | (0, 0) | end | 67.6 | 0.308 m | 0.106 m | – | 0.858 m |
