# Trimmed run bags (committed)

Selected runs kept in git. The full bags in `../data/` are about 300 MB each (GitHub rejects files over 100 MB, and
`data/` is git-ignored), so these are trimmed, zstd-compressed copies (about 18 MB) holding only the topics the
analysis reads: `/path`, `/cmd_vel`, `/ground_truth/odom`, `/state_estimation/odom`, `/odom`, `/trajectory/*`,
`/fixed_route_test/result`, `/gait_scheduler/gait_schedule`, `/foothold_planner/foothold_plan`. Each has its
`<bag>.run.yaml` next to it (git revisions, settings, result; `trajectory_analysis.py` reads `feedback_odometry` from it).

| Bag | Run | Result |
| --- | --- | --- |
| `loop_terrain_custom_20261206_202916` | our MPC-WBC, terrain-aware (`sim_terrain_robust`), our estimator, exact height map, 16-waypoint terrain-course loop | COMPLETED 16/16, 73.6 s |
| `loop_legubiao_legubiao_20261206_190323` | Legubiao baseline (its own estimator), same loop | COMPLETED 16/16, 76.3 s |

Made with `ros2 bag convert` (output `storage_preset_profile: zstd_small`, the topic list above). Plot them with:

```bash
python3 scripts/trajectory_analysis.py runs/loop_terrain_custom_20261206_202916 runs/loop_legubiao_legubiao_20261206_190323 --labels "our stack" baseline
```
