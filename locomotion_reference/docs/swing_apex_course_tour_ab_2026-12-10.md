# Swing-apex branch vs devel on the course tour (A/B), 2026-12-10

> **Status (2026-12-14):** record, moved here from `docs/handoffs/active/` when the handoffs were consolidated per package. Kept for §2-§4, the evidence behind the default swing setting (cited by `legged_controller_bringup/config/presets/default/mpc.yaml`). Open work from it is now in [`locomotion_reference.handoff.md`](locomotion_reference.handoff.md); the stairs items and the recent-work diagram item are done or obsolete.

> **Status (2026-12-10): active.** One run per arm on the 27-goal course tour. The NMPC branch `feat/terrain-swing-apex` is merged into NMPC devel. `sim_cupy_rough` now defaults to our swing curve, and `sim_cupy_rough_ocs2_swing` keeps the previous settings. Open items are in §6.

## 1. What was compared

The test is the course tour, `ros2 launch launch/go2_course_tour.launch.py rviz:=true rqt:=false` (`config/go2_course_tour.yaml`):

- 27 goal poses, from easy to hard, ending on the stair lane, at 1 m/s;
- our state estimator alone (no FAST-LIO);
- `elevation_mapping_custom` for the planner and the footholds;
- MPC stand-up and trot.

The only difference between the arms is the MPC profile.

| Arm | NMPC code | Profile | MPC settings that differ |
|---|---|---|---|
| A, **devel** | devel caf5e0f (install built from 08c565e, same code) | `sim_cupy_rough` (before this change) | `contact_constraints: ocs2`, `swing_trajectory_source: ocs2`: OCS2's swing spline, apex $\min(z_{lo}, z_{td}) + h_{swing}$ |
| B, **ours** | `feat/terrain-swing-apex` ac4bbba | `sim_cupy_rough_swing_ours` (renamed in d3e00ca; its settings are now `sim_cupy_rough`) | `contact_constraints: building_blocks`, `swing_trajectory_source: locomotion_reference`: our swing curve, with the apex from the foothold plan (`Foothold.swing_apex_height`, 08.03 `alg:locomotion-select-swing-apex-height`, `eq:mpc-swing-height-reference-ours`) |

Arm B changes **two** settings at once, because our swing curve requires our contact constraints. A third arm with only `contact_constraints: building_blocks` would separate the two effects; see §6.

**Bags** (NMPC `analysis/data/`):

- A: `go2_course_tour_custom_planner_20261210_154040`. Stopped by the owner after 234 s because it was stuck.
- B: `go2_course_tour_custom_planner_20261210_155658`. FELL; the run exited on the result.

**Figures:** NMPC `analysis/figures/course_tour_devel_vs_swing/`:

- `goal_trajectories.png`, `goals.csv`
- `trajectory_xy.png`, `tracking_error.png`, `velocity_tracking.png`, `attitude_height.png`, `summary.csv`

Commands:

```bash
cd ~/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/analysis/scripts
python3 goal_trajectory_analysis.py go2_course_tour_custom_planner_20261210_154040 go2_course_tour_custom_planner_20261210_155658 --labels devel swing_ours --tolerance 0.6 --output-dir ../figures/course_tour_devel_vs_swing
python3 trajectory_analysis.py go2_course_tour_custom_planner_20261210_154040 go2_course_tour_custom_planner_20261210_155658 --labels devel swing_ours --output-dir ../figures/course_tour_devel_vs_swing
```

## 2. Results

Ground truth is used for evaluation only.

| Metric | A, devel | B, ours | Better |
|---|---|---|---|
| Waypoints (test driver, 0.6 m pass radius) | 2/27 in 234 s, not finished | 3/27, then FELL at 97.9 s | B (more goals, but it fell) |
| Goals reached by ground truth (`goals.csv`, 0.6 m) | 0/3 (closest 0.71, 1.85, 3.57 m) | 2/4 (0.40, 0.40; then 0.71, 0.80 m) | B |
| Time to waypoint 2 | 91.2 s | 43.6 s | B |
| Final / maximum estimator position drift | 3.83 / 5.25 m | 1.02 / 1.57 m | B |
| Estimator heading error, final / maximum | 152° / 203° | 14° / 33° | B |
| Cross-track RMS / maximum (estimate vs path) | 1.75 / 2.83 m | 0.40 / 0.94 m | B |
| Forward-speed tracking RMS | 0.178 m/s | 0.164 m/s | B, slightly |
| Yaw-rate tracking RMS | 0.324 rad/s | 0.364 rad/s | **A** |
| Stumbles (ground-truth base z < 0.38 m, nominal about 0.45) | 11 in 233 s (2.8 per min) | 3 in 96 s (1.9 per min) | B |
| Roll / pitch std while walking | 3.7° / 3.3° | 3.5° / 2.8° | B, slightly |
| `Foothold unusable` warnings | 189 in 234 s (0.81/s) | 83 in 98 s (0.85/s) | about the same |
| Fall | none (stuck, stopped by hand) | yes, at (4.09, −1.19) m from the spawn | **A** |

## 3. Where ours improved

- **The robot stayed localised.**
  - Devel's estimated heading drifted to 152° (up to 203°). Its estimate walked south while the robot actually walked north (`goal_trajectories.png`, left), so the follower chased goals from a wrong pose. That is why it was "stuck".
  - With our swing curve the heading error stayed within 33°, and both goals 1 and 2 were reached by ground truth.
  - The estimator only uses on-robot data (IMU and leg kinematics), so the likely cause is fewer foot slips and scuffs from the swing and contact settings. This is an inference: the bags do not show slip directly. See §6.
- **Fewer stumbles.** Base-height dips below 0.38 m happened 1.9 times per minute instead of 2.8. Pitch spread fell from 3.3° to 2.8°.
- **Faster progress.** Waypoint 2 came at 43.6 s instead of 91.2 s, with cross-track RMS 0.40 m instead of 1.75 m.

## 4. Where ours got worse

- **It fell.** 20 s after goal 4 was sent, the robot was turning sharply to a goal behind it (goal yaw 2.39 rad, about 140° of turn). The fall happened on the gentle rise east of x = 4 m, at (4.09, −1.19) m. Before the fall:
  - the base rose to about 0.55 m;
  - the pitch went to −27°;
  - then the robot rolled over.

  **Devel never reached this spot**, because it was lost in the first 3 m, so this run does not show whether devel would survive the same turn. There is no like-for-like evidence that ours is worse here, only that ours fell where devel never went.
- **Yaw-rate tracking is slightly worse**: 0.364 vs 0.324 rad/s RMS. That is consistent with the turn before the fall.
- Map and planner warnings were the same in both runs: `rejected stamped cloud` from l1_lidar and d435; foothold fallbacks at about 0.8/s. They do not explain the difference.

## 5. Changes made in this work (NMPC)

| Commit | Change |
|---|---|
| aacd508 | New profile `sim_cupy_rough_swing_ours` (arm B) |
| ac4bbba | **Build fix on the branch.** `find_package(locomotion_reference)` brings in grid_map_core's `EIGEN_FUNCTORS_PLUGIN` define for every target in `terrain_aware_legged_mpc`, but those targets lacked grid_map_core's headers. The fix adds the headers to every target in the package (CMake) and declares `grid_map_core` in `package.xml`. The branch had never been built before. Tests: `terrain_aware_legged_mpc` 96/96 pass; `locomotion_reference` gtests pass, and its only 8 failures are flake8 and pep257 style checks. |
| d3e00ca | **Defaults.** `sim_cupy_rough` (used by the course tour, goal navigation, the rough trot and the cupy stairs configs, and `go2_custom_perceptive_controller.launch.py`) now uses `contact_constraints: building_blocks` and `swing_trajectory_source: locomotion_reference`. `sim_cupy_rough_swing_ours` is renamed `sim_cupy_rough_ocs2_swing` and holds the previous settings. |
| merge | `feat/terrain-swing-apex` merged into NMPC devel. The only conflict was in the changelog. |

**How to switch for comparison:**

- `profile:=sim_cupy_rough` gives ours (the new default); `profile:=sim_cupy_rough_ocs2_swing` gives the earlier settings. Both work on any fixed-route launch, for example:

  ```bash
  ros2 launch launch/go2_course_tour.launch.py rviz:=true rqt:=false profile:=sim_cupy_rough_ocs2_swing
  ```

- The parameters themselves: `swing_trajectory_source: ocs2 | locomotion_reference` and `contact_constraints: ocs2 | building_blocks` (MPC). The apex values are under `swing_apex:` in `locomotion_reference/config/footholds.yaml`:
  - `minimum_height` 0.08 m
  - `maximum_height` 0.20 m
  - `clearance` 0.05 m
- The package default in `terrain_aware_legged_mpc/config/mpc.yaml` stays `ocs2`, as do all other profiles. Untested cases keep their old behaviour.

**Not changed, because those cases were not tested on the branch:**

- the stairs profiles `diag_board_strict` and `diag_cupy_rough_gt_odom`;
- the flat and blind profiles.

The stairs A/B profiles `diag_board_strict_bb` and `diag_board_strict_swing_ours` are on devel now but have not been run.

## 6. Open items

1. **Repeat each arm at least twice.** One run per arm cannot separate a controller effect from run-to-run variation; the Gazebo real-time factor varied between 0.44 and 0.52.
2. **The fall in a sharp turn on a rise** (§4): replay goal 4 alone from x ≈ 4 m with both profiles.
3. **Separate the two settings**: add an arm with `contact_constraints: building_blocks` and `swing_trajectory_source: ocs2`.
4. **Foot slip**: measure stance-foot speed from ground truth in both bags, to test the localisation explanation in §3.
5. **Stairs**: run `diag_board_strict_bb` vs `diag_board_strict_swing_ours` (ground-truth odometry) and the custom-mapper stairs with both `sim_cupy_rough` arms. Until then, the stairs profiles keep OCS2's swing spline. The latest result on devel: custom mapper FELL after riser 3/8 (6 cm).
6. **Diagrams**: merged into main as e31b710 on 2026-12-10, and the branch is deleted (the NMPC branch is deleted too). No diagram box was added or changed:
   - the generator (`tools/diagram_gen`) has not changed since Dec 7;
   - 4bb47bb only regenerated the combined diagram, the data dictionary and the figures from main's sources of Dec 6;
   - the Dec 9–10 work exists only as equation-reference text.

   The diagrams are therefore still pure proposed design. **Owner's decision:** a separate "recent implementation work" diagram is a follow-up task. It needs a new generated view with boxes for the swing apex, our swing curve, the MPC stand-up, the gait presets, the odometry gate, the per-foot contact normal and the WBC contact-frame fallback, plus the BOXES/VIEWS lookup rows.
