# Go2 with our MPC-WBC controller implementation: stand-up, gaits, speed limits, and what remains (Dec 9th, 2026, late)

> **Status (2026-12-14):** record, moved here from `docs/handoffs/active/` when the handoffs were consolidated per package. Kept for §2, the forward-speed-limit table (flat ground, trot). Open work from it is now in [`terrain_aware_legged_mpc.handoff.md`](terrain_aware_legged_mpc.handoff.md); 9 of its items are done or obsolete; §4.7, §6 and §7 duplicate the Dec 9 record.

Continues [`dec9_fixes_and_fast_lio_gate_2026-12-09.md`](../../../go2_bringup/docs/dec9_fixes_and_fast_lio_gate_2026-12-09.md). Its §3–§5 lists still hold, except where this file closes or updates an item. Every result here is from Gazebo with the GUI.

```mermaid
flowchart LR
    A[lying] -->|"/stand_up"| B["MPC stand-up 09.01 (mode 15, smoothstep)"]
    B -->|"gait.preset"| C["gait scheduler 08.01 (stand, walk, trot, pace, bound)"]
    C --> D[MPC] --> E[WBC] --> F[joints]
    G[waypoint_follower] -->|cmd_vel| D
```

## 1. Done today

| Item | Commits | Evidence |
|---|---|---|
| **MPC stand-up from lying** (09.01, `eq:mpc-stand-up-*`): $u=\mathrm{clamp}((t-t_a)/T_{up},0,1)$, $\sigma=3u^2-2u^3$; the clearance and joint references blend from the anchor to nominal; mode 15 is held until $t_a+T_{up}$. Option `stand_up_source:=mpc`. | NMPC `66bf4ac`; traversability `11c97f9`; Diagrams `27b30ae` | GT z 0.167 to 0.44 m in about 2 s; roll and pitch under 1 deg. Bug fixed before commit: a gait-revision change re-armed the stand-up (run 225634 FELL); now only a clock reset re-arms it (run 230125 COMPLETED). |
| **General gait schedule** (08.01): $c_i=\mathbb 1[\operatorname{frac}(t/T-\delta_i)<\beta]$; event phases from the offsets; presets stand, walk, trot, and now pace and bound; run-time switch `ros2 param set /gait_scheduler gait.preset <name>`. | NMPC `66bf4ac`, pace and bound `030646a`; traversability `17f3472` | `test_gait_schedule` 13/13, including `PaceAndBoundAlternateTheirPairs` (pace modes 10/5, bound 12/3). |
| **Stance duration from the schedule** (`eq:locomotion-stance-duration-from-schedule`, $T_{st}=\beta T$), used by the foothold planner | NMPC `66bf4ac` | unit test |
| **Speed tests:** `go2_speed_test.launch.py` (18 m flat) and `go2_rough_speed_test.launch.py` (11.5 m across west_rough and rolling ground, exact ground truth height, ground-truth odometry) | traversability `17f3472` | §2 |
| **`bag_dir`**: empty keeps NMPC `analysis/data` for runs kept for comparison; `tmp` writes to `~/bags/tmp` for runs analysed once | traversability `948a9d7` | |
| Custom mapper `normal_radius` 0.20 m; mapper A/B; goal reaching on odometry only (owner decision) | traversability `cd33ddc`, `994cf7c` | earlier Dec 9 handoff §2c–§2d |

## 2. Forward speed limit (flat ground, ground-truth odometry, trot)

Follower acceleration and braking were 0.5 m/s². In every fall, the estimate matched ground truth until the flip.

| Command (m/s) | T (s) | Result | Notes |
|---|---|---|---|
| 1.00 | 0.5 | COMPLETED | cruise 0.93 m/s, roll and pitch under 6.3 deg |
| 1.25 | 0.5 | COMPLETED | cruise 1.16 m/s, under 10 deg |
| 1.50 | 0.5 | COMPLETED | cruise 1.30 m/s, pitch peak 37 deg |
| 1.75 | 0.5 | COMPLETED | stumbles: roll 20, pitch 25 deg; cruise 0.54 m/s |
| 2.00 | 0.5 | FELL | while accelerating (1.65 to 1.99 m/s command, 1.66 m/s true): roll 10 deg and yaw 19 deg within 1 s, then a flip |
| 2.25 | 0.5 | COMPLETED | only 1.6 s at the top command |
| 2.50 | 0.5 | FELL | true peak 1.81 m/s |
| 1.75 / 2.00 / 2.25 / 2.50 | 0.357 / 0.3125 / 0.278 / 0.25 | FELL / FELL / FELL / COMPLETED | speed-matched period $T(v)=s/(\beta v)$ with stroke $s=0.3125$ m |

- **Reading.** The clean limit is about 1.5 m/s, and marginal up to 1.75.
- The fixed-period stance stroke $s=v\beta T$ is 0.5 m at 2 m/s, beyond the leg's reach. That is the likely cause of the falls, but it is not proven.
- Shortening the period made things worse. At T = 0.278 s the base collapsed at about 1 m/s, a speed that is clean at T = 0.5 s.
- Hypothesis, not checked: the swing lasts only 0.14–0.16 s, against an MPC solve of about 50 ms.
- **Estimated odometry, 1.0 m/s:** FELL. The estimator height drifted 8.5 cm below ground truth, and the MPC lifted the real base until the robot rolled.

## 3. Tests in progress (queue, each bag analysed after its sim closes)

1. Existing goal policies and the costmap A/B, on the custom mapper with FAST-LIO:
   - a goal behind the robot (unknown) with `refuse` (r_g 0.5 m), then with `frontier_subgoal`;
   - a goal beyond the 8 m map with each policy;
   - a known route with `use_costmap` false and true.
2. Walk, pace, bound and trot at 1 m/s on flat ground, then on the rough lane.
3. The stairs:
   - trot and walk with exact ground truth height and GT odometry;
   - trot with exact ground truth height and estimated odometry;
   - trot with the custom mapper and estimated odometry, then with FAST-LIO added;
   - the CuPy baseline.
4. The rough trot speed sweep (0.5–2.0 m/s), the custom mapper with FAST-LIO at 1 m/s on the rough lane, and the 3 m terrain loop.

## 4. Remaining issues

1. **Estimator at speed:** the height drifts (8.5 cm at 1 m/s) and xy error reaches 2–4 m by 18 m of travel, so estimated odometry fails at 1 m/s. Fixes may use on-robot data only. FAST-LIO fusion is not yet tested at speed (queued).
2. **Speed above 1.5 m/s:** the stride is limited by leg reach at T = 0.5 s, and shorter periods destabilise the gait (§2). Next diagnostics:
   - MPC solve time per phase;
   - foot position against reach at the fall;
   - WBC swing tracking.
3. **Walk run 230409:** the sim clock froze about 4 s after the switch to walk, then Gazebo aborted in `gz_quadruped_hardware`. Not reproduced (the walk runs are queued).
4. **Swing height is fixed at 0.08 m in our stack** (§5).
5. **Goal in unknown space** (§6): the `unknown_goal_radius` substitute keeps measuring goal tolerance to the original goal, so the robot can stop at the substitute without "goal reached". `frontier_subgoal` was switched off in `1934f92` with no reason recorded.
6. **Leftover Gazebo after a launch exits** (`gz sim` survives; seen in the sweeps). The scripts reap it now; the launch should end it.
7. Still open from the earlier Dec 9 handoff §3:
   - N1, the start-up tilt;
   - #2, flat ground lethal;
   - the robot walking away from the goal;
   - #7, yaw drift;
   - #4, no path means trotting in place instead of a safe stand;
   - the costmap docs being stale;
   - duplicate `/joint_states` stamps;
   - estimator audit findings;
   - shutdown crashes;
   - log noise;
   - planning fallbacks;
   - Pinocchio FK;
   - the merged PDF;
   - lint;
   - CPU temperature.
8. Jitter and spiky terrain far out (the stairs at range), noted by the owner during visual runs.

## 5. Swing height: where it is set

- **Our stack (MPC-WBC):** the WBC tracks the MPC's swing-foot reference. OCS2's `SwingTrajectoryPlanner` builds that reference from `swing_trajectory_config` in the task file:
  - `swingHeight 0.08`;
  - `liftOffVelocity 0.05`;
  - `touchDownVelocity -0.1`;
  - `swingTimeScale 0.15`.
- (Corrected 2026-12-10: earlier text said "the higher".) The apex sits `swingHeight` above the **lower** of the lift-off and touchdown heights (OCS2 `SwingTrajectoryPlanner`: `midHeight = min(liftOff, touchDown) + scaling * swingHeight`), so on a 10 cm step up with `swingHeight` 0.08 the mid-swing foot is 2 cm below the tread; the touchdown height comes from the foothold when `terrain_swing_heights: true`. A step up is therefore already added, but the clearance over an obstacle in mid-swing is only 8 cm.
- It is not a ROS parameter. It changes only through the MPC's `task_file` argument, which defaults to Legubiao's `go2_description/config/ocs2/task.info`. The owner's rule is not to edit third-party descriptions, so a raise needs our own task file in NMPC, or a new MPC parameter. **For review.**
- **`swing_leg_controller` `swing.height`** (0.08 m, `locomotion_reference/config/swing.yaml`) is a ROS parameter, but that node drives only the hybrid option (Legubiao with our swing leg controller), not our MPC-WBC.
- **`computeSwingApexHeight`** (`alg:locomotion-compute-swing-apex-height`, `FootholdSelector.cpp:203`) raises the apex to keep a clearance above the terrain along the swing, clamped to a maximum. It is implemented and unit-tested, but nothing calls it. Wiring it into the MPC swing heights is the terrain-aware option. **For review.**

## 6. For review, later (owner's list)

1. **Goal in unknown space goes to the nearest traversable, collision-free cell.** Do it on its own branch, after a commit. Options: the nearest cell along the start-to-goal line, or the true nearest.
   - Existing work: `frontier_subgoal` (`b66ef27`) and the `unknown_goal_radius` substitute (`1934f92`, never run in sim, the tolerance flaw in §4).
   - Neither checks collision beyond the cell's own traversability.
2. **Test `traversability_costmap` and list its issues,** now that the estimator memory growth is fixed.
   - Not wired by default (`use_costmap` false).
   - Wiring it changes four things at once (Dec 9 handoff N3, N4).
   - Open merge-audit items: `terrain_a_star` has no start zone; a missing layer throws; the two YAMLs drift apart; the `cuda` scope is overstated.
3. **Test the constrained B-spline follower** (`reference: bspline`, 07.A6). It has never run in Gazebo and needs the costmap's `corridor_free`.
4. **Configurable swing height** (§5).

## 7. Remaining implementation

1. Commit and push:
   - pace and bound in NMPC, with the Diagrams 08.01 table rows;
   - Diagrams `bb7cce8` and `27b30ae`, not pushed;
   - NMPC `66bf4ac` / `753773b` and traversability `11c97f9` onward, not pushed.
2. An estimator height and velocity fix at speed (five passes; on-robot data only).
3. A safe stand when there is no path (#4); the stand gait now exists.
4. Swing height and apex wiring (§5), after review.
5. The goal policy rework and the costmap fixes (§6), after review.
6. From the earlier handoff §5:
   - the N1 fix;
   - the Legubiao-style joint-PD stand (debug option);
   - a launch path without `ocs2_quadruped_controller`, now possible with the MPC stand-up;
   - the costmap status topic and bagging;
   - Pinocchio FK;
   - the shutdown fixes.

## 8. Scratch analysis tools

In `/tmp/claude-1000/s/805629548847/scratchpad/` (may be wiped):
- `analyze_run.py <launch log>`: the per-run report, also written to `<log>.analysis`. It covers result, stand-up and gait lines, planner reasons, deaths, the GT path, speed, height, attitude, goal distances, estimator error, and the 3 s before a fall.
- `speed.py`, `fall.py`, `policy_z.py`.
- The queue scripts.
