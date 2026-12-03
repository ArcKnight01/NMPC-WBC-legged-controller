| run | estimate | window (s) | dist truth (m) | dist EKF (m) | dist err (%) | mean speed err (%) | final xy err (m) | final z err (m) | vel RMSE (m/s) | roll RMS (°) | pitch RMS (°) | final yaw err (°) | truth yaw turned (°) | fell |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| square_1 | live | 14 | 3.25 | 3.33 | +2.2 | -5.9 | 0.269 | +0.066 | 0.039 | 0.60 | 0.53 | -1.88 | +71 | yes (window cut) |
| square_2 | live | 13 | 3.18 | 3.08 | -3.3 | -5.5 | 0.188 | +0.019 | 0.039 | 0.43 | 0.56 | -6.44 | +55 | yes (window cut) |
| square_tuned_live | live | 14 | 3.51 | 3.21 | -8.6 | -2.9 | 0.237 | +0.103 | 0.062 | 0.54 | 0.42 | -1.15 | +81 | yes (window cut) |
| box_1 | live | 36 | 9.70 | 9.94 | +2.4 | -4.7 | 0.121 | -0.049 | 0.040 | 0.40 | 0.51 | +0.20 | +1 | no |
| box_2 | live | 36 | 9.79 | 10.10 | +3.2 | -4.3 | 0.170 | -0.017 | 0.038 | 0.40 | 0.63 | -2.79 | -0 | no |
| box_tuned_live | live | 36 | 10.36 | 9.73 | -6.1 | -1.6 | 0.066 | -0.134 | 0.042 | 0.44 | 0.61 | -0.13 | -1 | no |
