# Why the custom MPC + WBC falls where legubiao's controller walks (2026-12-06)

Sources:
- 15 headless waypoint-square runs from `traversability/log/terrain_waypoints/` (bags, logs, driver CSVs; local, not in git);
- the code at NMPC `1fbd175`;
- legubiao's `ocs2_quadruped_controller` at the committed QRC HEAD;
- `go2_description` `task.info` and `reference.info`.

Ground truth was used only to evaluate the runs, never in a fix.

## 1. Results

Stacks:
- **A:** our MPC + WBC + EKF + execution_interface.
- **B:** legubiao's controller, unmodified.
- **C:** legubiao's controller with its WBC swing-leg task fed by our `swing_leg_controller` (the uncommitted, sim-only hybrid patch).

The route is the 2 m square [2,0] [2,2] [0,2] [0,0].

| World | A (ours) | B (legubiao) | C (hybrid) |
|---|---|---|---|
| Flat | 1 of 2 completed (smokeA, smokeA2 fell) | completed | completed |
| Rough tiles 5–30 mm | fell (roughA) | completed | completed |
| Multi-terrain | 1 of 2 completed (multiA fell, multiA2 completed) | completed | completed |
| Scattered boards 12–65 mm | fell twice (boardsA, boardsA2) | fell after waypoint 1 | fell after waypoint 1 |

Stack C keeps legubiao's MPC, WBC and estimator, so its results say nothing about our MPC or WBC. On boards all three stacks fall: the swing is blind (flat-ground swing height 0.08 m) and trips on board edges. Boards are a terrain-perception task, not a controller-parity one.

## 2. How each custom-stack fall happened

1. **smokeA2 (flat, while walking at 0.15 m/s).** The estimator's height rose about 1.5 cm/s relative to the truth, from 0 to +14.5 cm over 10 s, while its velocity matched the truth. The MPC tracks an absolute height (`flat_ground`: plane z = 0, plus `comHeight` 0.35 m), so the real base sank from 0.36 m to 0.23 m and the robot collapsed. The estimator was not starved: it published at about 460 Hz with 1 ms latency.
2. **roughA (tiles).** The height estimate ran 5 cm low, so the body rode high. The estimated forward velocity was about 30 % short of the truth (foot slip on tile edges), and planned/measured contact disagreements rose to 300 per second. The base collapsed from 0.39 m to 0.22 m within 1 s.
3. **multiA (cmd_vel zero, trotting in place).** Every topic froze for about 0.3 s, twice, about 1 s apart; the machine peaked at 88–89 °C running the other session's batch. After the second freeze the WBC rejected ticks ("Stale policy or odometry / joint-state skew"), and execution_interface zeroed the torques 25.7 and 26.7 s after the switch on its wall-clock watchdog (50 zeroings in this run, 1 in the run that completed). The robot rolled from 2° to 113° in 0.6 s.
4. **boardsA, boardsA2 (boards).** A forward lurch: true velocity 0.35–0.42 m/s against 0.21–0.28 m/s estimated, then a collapse at a board. In boardsA the estimated height was 5–9 cm low beforehand, and its watchdog zeroed the torques at about the moment of the fall.

In every custom run, at every contact switch:
- about one WBC tick is rejected as "Derivative history primed";
- about one more is rejected at the dispatch gate (3–5 per second each).

## 3. Differences from legubiao, ranked by likely effect on the falls

1. **The height is unobservable in our estimator, and the MPC tracks it absolutely.**
    - **Legubiao:** the linear KF measures every stance foot's height as 0 (`LinearKalmanFilter.cpp` `feet_heights_`, `footHeightSensorNoise`), which pins the base height to the start plane.
    - **Ours:** the EKF (`ekf_core.py`) has foot positions as free states and no height measurement, so base and feet height drift together. The MPC on `flat_ground` (MpcNode.cpp:615) and its swing planner at terrain height 0 (ReferenceManager.cpp:1062-1065) use that drifting height as absolute.
    - **Effect:** the body sinks or rises by the drift, and touchdowns land early or late. This explains smokeA2 and contributes to roughA and boardsA.
2. **The WBC dispatches nothing on 1–2 ticks at every contact switch.**
    - **Legubiao:** writes a torque on every update (StateOCS2.cpp `run`), with the joint acceleration differenced every tick, even across events (WbcBase.cpp:210-211).
    - **Ours:** three paths reject a tick at a switch:
        - the derivative history refuses a pair across a mode change or event (WbcTick.cpp:85-90);
        - the measurement bracket refuses to interpolate across an event (WbcSampling.hpp:140-144);
        - the dispatch gate refuses when an event falls between the sample and dispatch (WbcNode.cpp:680-686).

      On a rejected tick the effort controller keeps the previous torque, so for 5–10 ms a leg that just touched down keeps its swing torque and the other diagonal keeps its stance torque.
    - **Effect:** a periodic disturbance at every touchdown, every 0.3 s.
3. **Our pipeline is not synchronous with the simulation, and its watchdog uses the wall clock.**
    - **Legubiao:** estimate, policy evaluation, WBC and command all happen in one controller update on the simulation's clock.
    - **Ours:**
        - the WBC ticks on a wall timer (WbcNode.cpp:294);
        - execution_interface zeroes torques after 0.1 s of wall time without a command (execution_interface.cpp:210-229).

      When the simulation or the ROS graph stalls (multiA), wall time runs on while simulated time does not. The WBC then sees stale inputs and the watchdog limps the robot, which resumes falling. At RTF < 1 the wall timer also re-ticks on unchanged stamps ("Repeated or regressed derivative time").
4. **Our WBC friction pyramid is tighter than the MPC's cone.**
    - **Ours:** inner pyramid, μ/√2 = 0.212 per axis (WbcConstraints.cpp:255-257).
    - **Legubiao:** outer pyramid, μ = 0.3 per axis (WbcBase.cpp:182-187).
    - **Effect:** the MPC plans with a 0.3 cone, so any planned tangential ratio between 0.212 and 0.3 cannot be followed, and the base acceleration leaves the plan. This matters most in push-off, braking and slips.
5. **The MPC observation is not time-matched.** It pairs the latest odometry stamp with the latest joint state (MpcNode.cpp:483, 517-518). Legubiao builds the observation from one update. Low effect.
6. **qpOASES regularisation is off** (WbcQpAssembly.cpp:231). It is probably harmless (the reduced Hessian is positive definite), but any solver failure becomes a dropped tick, as in item 2.
7. **Negligible for straight walking:**
    - no soft self-collision term in our MPC;
    - the velocity reference is rotated by yaw only (legubiao: full ZYX);
    - the command timeout is 0.5 s (legubiao: 0.2 s);
    - `TrajectoryReferenceGeneration.cpp` is empty;
    - 16 % of joint-state messages repeat the previous stamp with newer data, and the WBC drops those.

Matches (checked):
- **Same in both:**
    - base reference from the measured XY and yaw, z 0.35 m;
    - trot timing and leg order;
    - OCS2 dynamics, cost, constraints and SQP settings;
    - swing planner settings;
    - WBC task set, gains (350/37) and weights (our sqrt(w) with w = legubiao's row multipliers squared);
    - planned (not measured) contact selecting stance and swing in both WBCs;
    - kp 0 / kd 5.5 joint law.
- **Policy evaluation:** both WBCs evaluate the nominal policy state at the evaluation time.

## 4. Recommendations

Each item is a startup selection, so the old behaviour stays available. The sim profile `sim_blind_robust` turns the fixes on; the repository defaults keep the earlier behaviour until review.

| # | Change | Where | Selection | Review item |
|---|---|---|---|---|
| F1 | Height relative to the stance feet in the MPC | MpcNode (existing T1 path) | `terrain_source: measured_stance_feet` | — |
| F2 | Stance-foot height pseudo-measurement in the EKF (legubiao parity, flat start plane) | `ekf_core.py`, node | `foot_height_measurement`, `noise.foot_height_noise` | — |
| F3 | Keep dispatching across contact switches: q̈* = 0 without a predecessor, the previous q̈* on a repeated stamp, interpolation across events, no phase check at dispatch | WbcTick, WbcSampling, WbcNode | `contact_switch_handling: strict \| continuous` | R14, R26 |
| F4 | Tick the WBC on the node clock (simulated time in Gazebo) | WbcNode | `control_clock: steady \| ros` | R10 |
| F5 | Watchdog on the node clock | execution_interface | `watchdog_clock: steady \| ros` | R26 |
| F6 | Outer friction pyramid (μ per axis) | WbcConstraints | `friction_pyramid: inner \| outer` | R07 |

Flagged for review, not changed:
- what the WBC should send on a rejected tick (hold, stance-hold, or zero), R26;
- a time-matched MPC observation;
- qpOASES regularisation, R21;
- accepting equal joint-state stamps as a replacement;
- the dispatch gate's phase test counts events before a time (`lower_bound`), the derivative history's events up to it (`upper_bound`);
- the 2 cm between the EKF's start plane (foot centres at z = 0) and the MPC's flat plane (terrain z = 0 with a 0.02 m foot radius);
- terrain-aware swing for boards (`foothold_plan` with the elevation map).

The stubs are in the companion documents:
- F2: [`state_estimation/pseudocode/ekf_core.md`](../../state_estimation/pseudocode/ekf_core.md), blocks 46–48;
- F3 and F4: [`terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md`](../../terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md), "Fall-audit selections";
- F6: [`terrain_aware_legged_wbc/pseudocode/WbcConstraints.md`](../../terrain_aware_legged_wbc/pseudocode/WbcConstraints.md), block 8;
- F5: below.

### F5 stub: execution_interface watchdog clock

$$
\Delta t = t_{\mathrm{now}}^{\mathrm{clock}} - t_{\mathrm{last\ command}}^{\mathrm{clock}}, \qquad \text{zero torques when } \Delta t > T_{\mathrm{timeout}}
$$

- Inputs: the clock (steady, or the node clock that follows `/clock` with `use_sim_time`); $T_{\mathrm{timeout}}$ (s), `command_timeout`.
- Outputs: whether to send zero torques.

```cpp
bool isCommandTimedOut( const rclcpp::Time & now, const rclcpp::Time & lastCommandTime, double commandTimeout )
{


    // pseudo-code:
    // return now - lastCommandTime > commandTimeout        (both stamps from the same clock: steady or the node clock)
}
```

In simulation the node clock stops when the simulation stalls, and so does the physics. The watchdog then no longer fires during a stall that the robot itself cannot feel. On hardware keep `steady`.

## 5. Results with the fixes (2026-12-06, afternoon)

Runs:
- headless waypoint square, 2 runs per cell;
- harness `log/terrain_waypoints/run_twp.sh` (local), which starts the custom stack from `legged_controller_bringup` with `PROFILE=<name>`;
- every run peaked at 87–91 °C.

| World | Before (A, sim_blind values) | `sim_blind_robust` (F1, F3–F6 on) |
|---|---|---|
| Flat | 1 of 2 | 2 of 2 (74 s and 77 s following, against 126 s before) |
| Rough tiles 5–30 mm | 0 of 1 | 2 of 2 (waypoint errors 0.06–0.33 m, end drift 9–13 cm) |
| Scattered boards | 0 of 2 | 0 of 2 (falls at a board, as legubiao's controller does: blind swing) |
| Baylands | 1 of 1 (errors 0.4–0.9 m) | 1 of 2 (errors 0.06–0.30 m); the other fell at the hand-off, before the path was sent |

**Contact switches.** The fixes removed the WBC tick drops there: zero "Derivative history primed" and zero dispatch-gate rejections, against 620 and 300 per flat run before.

**Drop-one bisect on rough tiles** (`sim_blind_robust` with one fix turned off):

| Fix off | Result |
|---|---|
| F1 (MPC height from the stance feet) | 1 of 2. Run 2 fell 2 s after the hand-off, with qpOASES status 64 and physical-row violations. |
| F3 (continuous across switches) | 2 of 2 |
| F6 (outer pyramid) | 1 of 1 valid. The other run was stopped by the 91 °C thermal watchdog, upright, before any waypoint. |
| F4 + F5 (simulated-time WBC timer and watchdog) | 2 of 2 (one slow, 119 s) |

F1 is the fix that matters on rough tiles. F3–F6 do no harm, but 2 runs per cell cannot separate them, and heat limits the batch size. F4 and F5 only act during a simulation stall, and none happened in these runs.

**Open:**
- **Boards** need terrain-aware swing: `foothold_plan` with the elevation map.
- **Baylands run 1** fell at the hand-off. In the second before it, odometry dropped from about 425 to 277 Hz, and the WBC reported "Stale policy or odometry / joint-state skew".
- **Joint-state stamps:** about 9 000 joint-state messages per run still repeat a stamp.
- **Contact disagreement:** planned and measured contact disagree about 400 times per second; this is diagnostic only.
