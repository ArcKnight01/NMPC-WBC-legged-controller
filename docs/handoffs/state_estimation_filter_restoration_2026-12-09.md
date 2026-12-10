# State estimation: restore the filter implementation

**Status (2026-12-09): restoration required; not started.** This handoff records the requested follow-up. It does not restore, switch, or verify a filter.

**Target:** `NMPC-WBC-legged-controller`, branch `devel`. The audited controller revision was [`95624bf`](https://github.com/ArcKnight01/NMPC-WBC-legged-controller/commit/95624bf657907c2f170134dd9ad08f1386dd57a8).

## Restore the intended filter

1. Identify the known-good revision and launch profile, and record precisely which behaviour or implementation must be restored. The current `devel` checkout contains a contact-aided error-state EKF core, and the node imports it; the presence of the core does not establish that a given launch uses the intended configuration or that the current behaviour is correct.
2. Compare the known-good and current estimator code, effective launch parameters, and input/output contracts. Trace nominal-state prediction, covariance propagation, contact and kinematic correction, and odometry publication. Preserve the intended mathematics, frame conventions, joint ordering, and output interface. Compare against the same recorded inputs before attributing a difference to the filter itself rather than to timing, configuration, or integration.
3. Restore only the verified regression. Follow the [engineering workflow](../coding-standards/engineering-workflow.md) and keep the equation references, pseudocode and implementation in agreement. Do not replace the EKF with upstream `legged_control`’s linear Kalman filter by inference; any estimator-model change requires a separate decision.

## Separate issue: joint-state history growth

In `joint_state_matching: at_or_before`, repeated or frozen joint timestamps can defeat the 0.1-second time-window pruning and leave the joint-state list growing. A separate, unmerged patch adds a 512-sample cap after time-based pruning; it was checked against the audited revision and exercised with repeated timestamps outside a live ROS run. The default `latest` mode bypasses this history. That patch does not change the filter equations, restore the filter, or establish the cause of the live memory symptom. Keep its review separate.

### Why the stamps repeat: diagnosed mechanism, open source

- **Confirmed memory mechanism.** The callback appends every message and prunes by the newest message's source timestamp. If incoming messages keep the same stamp, the cutoff stops advancing. A publisher that stops sending altogether does not trigger this accumulation. The cap bounds the history even if source time stalls.
- **Observed in simulation.** The [board-test handoff](https://gitlab.com/eece5554_rsn_project/traversability/-/blob/devel/docs/handoffs/archive/mpc_wbc_codex_handoff_2026-12-06.md) reports about 14.9% duplicate joint-state stamps at roughly 982 Hz, with a 1 ms median stamp interval and no regressions in that capture. These were intermittent duplicates; the sustained freeze in the memory test was injected. The bag does not establish the source of the duplicates or the cause of the laptop's memory growth.
- **Trace the publisher first.** The stock Jazzy [joint-state broadcaster](https://github.com/ros-controls/ros2_controllers/blob/jazzy/joint_state_broadcaster/src/joint_state_broadcaster.cpp#L397-L417) stamps from its controller update time. The [Gazebo integration](https://github.com/ros-controls/gz_ros2_control/blob/jazzy/gz_ros2_control/src/gz_ros2_control_plugin.cpp#L470-L486) passes simulation time to that update. Confirm which publishers actually feed `/joint_states`. In a reproduction, capture `/clock`, the joint header stamp, subscriber receipt time, and publisher identity. If source stamps repeat while simulation time advances, inspect publisher ownership and per-publisher update times; observed receipt order alone cannot distinguish delayed delivery from repeated stamping. If simulation time also stalls while messages continue, inspect pause/step behaviour and the component that keeps publishing.
- **Regression check.** Replay normal, intermittent-duplicate, sustained-frozen and delayed-joint inputs against the same estimator profile before and after the cap. Compare retained samples, process memory, selected joint stamps, odometry rate/age, and MPC input gaps. Verify that normal estimates are unchanged and identify any delayed update that can no longer find a causal joint sample.

## Verification before closure

- Use the same input recording and time base for both revisions. Compare estimated pose, twist, covariance, contact transitions, and timestamp/frame behaviour. Use ground truth for evaluation only; keep it out of the estimator input.
- Confirm the effective estimator profile, the sole intended transform publisher, and the downstream odometry consumer. Record runtime memory separately; distinguish a callback retention regression from process-level growth.
- Record the restored revision, what changed, which checks ran, and what remains unverified. Build, simulation and hardware verification were not performed for this handoff.

## Starting points

- [State estimation README](../../state_estimation/README.md)
- [ROS node and sensor matching](../../state_estimation/state_estimation/state_estimation_node.py)
- [EKF core](../../state_estimation/state_estimation/ekf_core.py)
- [EKF companion pseudocode](../../state_estimation/pseudocode/ekf_core.md)
- [Go2 state-estimation equation references](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/tree/main/equations_reference/03_state_estimation)
