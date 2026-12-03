# Before each closed-loop fall (the 2 s before the first truth height below 0.25 m)

Errors are estimate (`/odom`) minus truth; yaw relative to the start of the walk; latency = recorder receive time minus header stamp.

| Run | Fell at | Phase | True position at the fall (from walk start) | Roll err RMS / max | Pitch err RMS / max | Yaw err (from walk start) | v_xy err RMS | v_z err RMS (truth v_z RMS) | Latency p50 / p95 | Max /odom gap |
|---|---|---|---|---|---|---|---|---|---|---|
| cl_tilt_d2_1 | 0.7 s after trot start | trotting in place | (+0.04, +0.03) m | 0.99° / 6.26° | 0.79° / 3.52° | +2.1° | 1.691 m/s | 2.014 m/s (0.298) | 41 / 81 ms | 235 ms |
| cl_tilt_d2_2 | 8.9 s after trot start | walking 2.2 s after the walk start | (+0.04, +0.19) m | 0.98° / 5.31° | 0.46° / 1.81° | +14.5° | 0.533 m/s | 1.505 m/s (0.374) | 29 / 52 ms | 234 ms |
| cl_tilt_d2_3 | 11.9 s after trot start | walking 5.3 s after the walk start | (+1.18, +0.52) m | 0.84° / 3.63° | 0.70° / 3.24° | +3.7° | 0.297 m/s | 1.230 m/s (0.216) | 36 / 57 ms | 182 ms |
| cl_full_d2_1 | 29.4 s after trot start | walking 20.8 s after the walk start | (-0.16, +0.00) m | 0.17° / 0.81° | 0.47° / 1.53° | +0.6° | 0.063 m/s | 0.929 m/s (0.276) | 9 / 57 ms | 212 ms |
| cl_full_d2_2 | 26.9 s after trot start | walking 19.9 s after the walk start | (+2.36, -0.07) m | 0.04° / 0.35° | 0.15° / 0.69° | -2.1° | 0.013 m/s | 0.030 m/s (0.177) | 44 / 60 ms | 207 ms |
| cl_full_d2_3 | 27.1 s after trot start | walking 20.0 s after the walk start | (+2.36, +0.74) m | 0.27° / 1.98° | 0.24° / 1.23° | -0.4° | 0.277 m/s | 0.109 m/s (0.146) | 35 / 51 ms | 134 ms |
| cl_full_d1_1 | 19.0 s after trot start | walking 12.8 s after the walk start | (-0.15, -0.02) m | 1.15° / 6.71° | 0.27° / 1.32° | +1.1° | 0.718 m/s | 2.159 m/s (0.369) | 43 / 62 ms | 73 ms |
| cl_full_d1_2 | 17.6 s after trot start | walking 11.1 s after the walk start | (-0.06, -0.01) m | 0.05° / 0.24° | 0.14° / 0.45° | +0.2° | 0.015 m/s | 0.035 m/s (0.184) | 52 / 61 ms | 235 ms |
| cl_full_d1_3 | -0.2 s after trot start | standing up / standing | (+0.09, -0.03) m | 0.35° / 1.52° | 0.15° / 0.94° | +1.4° | 0.235 m/s | 0.560 m/s (0.197) | 57 / 258 ms | 310 ms |
| cl_filter_d2_1 | -1.3 s after trot start | standing up / standing | (-0.04, -0.33) m | 4.91° / 8.19° | 4.16° / 6.38° | -3.0° | 0.267 m/s | 0.822 m/s (0.197) | 6 / 13 ms | 10 ms |
| ocs2_mine_wp_1 | 17.2 s after trot start | walking 10.2 s after the walk start | (+0.85, -0.74) m | 1.02° / 5.04° | 4.80° / 8.11° | -5.3° | 0.228 m/s | 0.335 m/s (0.196) | 47 / 63 ms | 13 ms |
| ocs2_mine_wp_dec1_1 | 8.6 s after trot start | walking 1.6 s after the walk start | (+0.28, +0.47) m | 2.98° / 6.36° | 5.79° / 7.52° | -1.5° | 0.151 m/s | 0.326 m/s (0.219) | 50 / 60 ms | 18 ms |
| cl_full_d2_q2_1 | did not fall |
| cl_full_d2_q2_2 | 10.7 s after trot start | walking 3.3 s after the walk start | (-0.32, +0.07) m | 0.38° / 1.23° | 0.48° / 1.38° | -1.1° | 0.083 m/s | 0.111 m/s (0.249) | 4 / 8 ms | 12 ms |
| cl_full_d2_q2_3 | 29.0 s after trot start | walking 21.8 s after the walk start | (+2.44, +0.10) m | 0.37° / 1.35° | 0.20° / 1.00° | -0.5° | 0.285 m/s | 0.481 m/s (0.168) | 4 / 8 ms | 14 ms |
| cl_full_d2_q2_4 | 13.2 s after trot start | walking 6.8 s after the walk start | (+0.96, -0.31) m | 0.45° / 3.52° | 0.55° / 3.90° | -0.2° | 0.759 m/s | 1.985 m/s (0.262) | 4 / 8 ms | 12 ms |
| cl_full_d2_q2_5 | did not fall |
| cl_full_d2_q2_6 | 6.3 s after trot start | trotting in place | (-0.14, -0.34) m | 0.55° / 3.25° | 0.61° / 3.06° | -0.1° | 0.305 m/s | 1.031 m/s (0.317) | 3 / 8 ms | 188 ms |
