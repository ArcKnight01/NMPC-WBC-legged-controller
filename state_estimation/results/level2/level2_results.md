# Level 2: built-in estimator vs this EKF on the same runs (shadow mode)

Errors against Gazebo ground truth over the run window (1 s after trotting starts to the trot stop; the stand segment for the standing run), estimates aligned once at the window start by translation and yaw. Distance error: (estimated - true) path length / true path length.

## Per run

| Run | Estimator | Distance error | Final xy error | Final 3D error | Velocity RMSE | Roll RMS | Pitch RMS | Final yaw error | Yaw RMS |
|---|---|---|---|---|---|---|---|---|---|
| pin_stand_1 | built-in (live) | – | 0.003 m | 0.003 m | 0.020 m/s | 0.00° | 0.00° | -0.0° | 0.0° |
| pin_stand_1 | this EKF (live shadow) | – | 0.000 m | 0.000 m | 0.001 m/s | 0.48° | 0.28° | +0.3° | 0.7° |
| pin_stand_1 | this EKF (replay, all samples) | – | 0.000 m | 0.000 m | 0.001 m/s | 0.51° | 0.51° | +0.1° | 0.3° |
| pin_straight_1 | built-in (live) | -12.5 % | 0.218 m | 0.218 m | 0.049 m/s | 0.01° | 0.01° | -0.0° | 0.0° |
| pin_straight_1 | this EKF (live shadow) | +0.1 % | 0.013 m | 0.019 m | 0.086 m/s | 0.50° | 0.32° | +0.8° | 0.5° |
| pin_straight_1 | this EKF (replay, all samples) | -0.1 % | 0.051 m | 0.060 m | 0.025 m/s | 0.47° | 0.59° | -2.1° | 1.4° |
| pin_straight_2 | built-in (live) | -12.9 % | 0.220 m | 0.220 m | 0.044 m/s | 0.01° | 0.03° | +0.0° | 0.0° |
| pin_straight_2 | this EKF (live shadow) | +1.0 % | 0.034 m | 0.067 m | 0.054 m/s | 0.33° | 1.07° | +0.3° | 0.7° |
| pin_straight_2 | this EKF (replay, all samples) | +0.7 % | 0.033 m | 0.088 m | 0.069 m/s | 0.95° | 1.04° | -1.2° | 0.8° |
| pin_wp_1 | built-in (live) | -19.3 % | 0.111 m | 0.111 m | 0.083 m/s | 0.01° | 0.02° | -0.0° | 0.0° |
| pin_wp_1 | this EKF (live shadow) | +3.9 % | 0.383 m | 0.383 m | 0.155 m/s | 2.73° | 1.75° | +11.5° | 4.9° |
| pin_wp_1 | this EKF (replay, all samples) | +0.3 % | 0.111 m | 0.111 m | 0.044 m/s | 0.45° | 0.45° | +2.0° | 1.8° |
| pin_wp_2 | built-in (live) | -11.6 % | 0.124 m | 0.124 m | 0.058 m/s | 0.06° | 0.01° | -0.0° | 0.4° |
| pin_wp_2 | this EKF (live shadow) | +107.8 % | 0.094 m | 0.553 m | 0.130 m/s | 0.60° | 1.46° | +91.6° | 39.5° |
| pin_wp_3 | built-in (live) | -13.6 % | 0.558 m | 0.558 m | 0.037 m/s | 0.01° | 0.01° | -0.0° | 0.2° |
| pin_wp_3 | this EKF (live shadow) | +105.2 % | 2.433 m | 2.475 m | 0.088 m/s | 1.36° | 5.33° | -125.0° | 110.1° |

## Means of the absolute errors

| Group | Estimator | Distance error | Final xy error | Final 3D error | Velocity RMSE | Roll RMS | Pitch RMS | Final yaw error | Yaw RMS |
|---|---|---|---|---|---|---|---|---|---|
| mean of abs., stand (1 runs) | built-in (live) | – | 0.003 m | 0.003 m | 0.020 m/s | 0.00° | 0.00° | 0.0° | 0.0° |
| mean of abs., stand (1 runs) | this EKF (live shadow) | – | 0.000 m | 0.000 m | 0.001 m/s | 0.48° | 0.28° | 0.3° | 0.7° |
| mean of abs., stand (1 runs) | this EKF (replay, all samples) | – | 0.000 m | 0.000 m | 0.001 m/s | 0.51° | 0.51° | 0.1° | 0.3° |
| mean of abs., straight (2 runs) | built-in (live) | 12.7 % | 0.219 m | 0.219 m | 0.046 m/s | 0.01° | 0.02° | 0.0° | 0.0° |
| mean of abs., straight (2 runs) | this EKF (live shadow) | 0.6 % | 0.024 m | 0.043 m | 0.070 m/s | 0.41° | 0.70° | 0.5° | 0.6° |
| mean of abs., straight (2 runs) | this EKF (replay, all samples) | 0.4 % | 0.042 m | 0.074 m | 0.047 m/s | 0.71° | 0.82° | 1.7° | 1.1° |
| mean of abs., waypoints (3 runs) | built-in (live) | 14.8 % | 0.264 m | 0.264 m | 0.059 m/s | 0.03° | 0.01° | 0.0° | 0.2° |
| mean of abs., waypoints (3 runs) | this EKF (live shadow) | 72.3 % | 0.970 m | 1.137 m | 0.124 m/s | 1.56° | 2.85° | 76.0° | 51.5° |
| mean of abs., waypoints (1 runs) | this EKF (replay, all samples) | 0.3 % | 0.111 m | 0.111 m | 0.044 m/s | 0.45° | 0.45° | 2.0° | 1.8° |
| mean of abs., all (6 runs) | built-in (live) | 14.0 % | 0.206 m | 0.206 m | 0.049 m/s | 0.02° | 0.01° | 0.0° | 0.1° |
| mean of abs., all (6 runs) | this EKF (live shadow) | 43.6 % | 0.493 m | 0.583 m | 0.086 m/s | 1.00° | 1.70° | 38.2° | 26.0° |
| mean of abs., all (4 runs) | this EKF (replay, all samples) | 0.4 % | 0.049 m | 0.065 m | 0.035 m/s | 0.60° | 0.65° | 1.4° | 1.1° |

## Waypoint corners

`corner_dist`: true distance from the robot to the corner when the follower (on the built-in /odom) declared it reached (within 0.2 m), odom tied to the world at the start of the walk. The other columns: each estimate's horizontal error at that instant.

| Run | Corner | Event | Time (s) | Corner distance | built-in (live) error | this EKF (live shadow) error | this EKF (replay, all samples) error |
|---|---|---|---|---|---|---|---|
| pin_wp_1 | (2, 0) | reached | 6.4 | 0.285 m | 0.469 m | 0.086 m | 0.025 m |
| pin_wp_1 | (2, 2) | reached | 25.3 | 0.831 m | 0.700 m | 0.368 m | 0.009 m |
| pin_wp_1 | (0, 2) | reached | 38.3 | 0.705 m | 0.508 m | 0.470 m | 0.043 m |
| pin_wp_1 | (0, 0) | reached | 49.9 | 0.203 m | 0.081 m | 0.385 m | 0.082 m |
| pin_wp_1 | (0, 0) | end | 63.4 | 0.128 m | 0.103 m | 0.378 m | 0.121 m |
| pin_wp_2 | (2, 0) | not_reached | 681.4 | 2.244 m | 0.678 m | 4.381 m | – |
| pin_wp_2 | (0, 0) | end | 681.4 | 2.233 m | 0.678 m | 4.381 m | – |
| pin_wp_3 | (2, 0) | not_reached | 701.1 | 4.800 m | 0.930 m | 3.740 m | – |
| pin_wp_3 | (0, 0) | end | 701.1 | 2.877 m | 0.930 m | 3.740 m | – |
