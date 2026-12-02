| run | feedback | corner 1 |e| (along) | corner 2 | corner 3 | corner 4 (back at start) | mean |e| | max |e| | estimator error at corners |
|---|---|---|---|---|---|---|---|---|
| wp_est_1 | EKF | 0.140 (+0.134) | 0.216 (+0.052) | 0.176 (-0.146) | 0.201 (-0.006) | 0.183 | 0.216 | 0.180 |
| wp_est_2 | EKF | 0.132 (+0.132) | 0.250 (+0.166) | 0.118 (-0.067) | 0.203 (+0.032) | 0.176 | 0.250 | 0.189 |
| wp_est_3 | EKF | 0.120 (+0.116) | 0.188 (+0.086) | 0.110 (-0.054) | 0.268 (+0.092) | 0.172 | 0.268 | 0.179 |
| wp_gt_1 | ground truth | 0.041 (+0.033) | 0.046 (-0.039) | 0.041 (-0.010) | 0.047 (-0.019) | 0.044 | 0.047 | 0.000 |

EKF runs pooled (12 corners): mean |e| 0.177 m, max 0.268 m; along-track mean +0.045 m (positive = past the corner), min -0.146, max +0.166
