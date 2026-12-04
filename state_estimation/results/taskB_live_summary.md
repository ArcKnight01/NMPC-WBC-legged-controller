| run | estimate | window (s) | dist truth (m) | dist EKF (m) | dist err (%) | mean speed err (%) | projected speed err (%) | final xy err (m) | final z err (m) | vel RMSE (m/s) | roll RMS (°) | pitch RMS (°) | final yaw err (°) | truth yaw turned (°) | fell |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| box_tuned_live | live | 36 | 10.36 | 9.73 | -6.1 | -1.6 | -1.9 | 0.066 | -0.134 | 0.042 | 0.44 | 0.61 | -0.13 | -1 | no |
| box_noroll_live_2 | live | 36 | 9.10 | 8.54 | -6.2 | -0.9 | -2.8 | 0.168 | -0.232 | 0.121 | 0.76 | 0.22 | +3.24 | +1 | no |
| box_roll_live_1 | live | 36 | 9.13 | 9.20 | +0.7 | +0.5 | +0.0 | 0.320 | +0.003 | 0.070 | 0.80 | 0.34 | +18.92 | -1 | no |
| box_roll_live_2 | live | 36 | 10.17 | 10.21 | +0.4 | +0.5 | +0.2 | 0.069 | -0.080 | 0.048 | 0.35 | 0.48 | -1.37 | +3 | no |
| straight_roll_live_1 | live | 5 | 0.70 | 0.74 | +5.7 | +1.9 | +1.7 | 0.048 | -0.016 | 0.022 | 0.62 | 0.33 | +0.14 | -1 | yes (window cut) |
