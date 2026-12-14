# state_estimation handoff

The living handoff for `state_estimation`: the work left on this package, gathered from the per-session handoffs on 2026-12-14
and checked against the code then. The session handoffs it replaces were deleted or moved into this folder as records
(git history keeps them). Update a row when the work moves; delete it when it is done.

- Open review findings (robustness, tests, documentation drift): [`state_estimation.audit.md`](state_estimation.audit.md).
- Tracked issues: [`ISSUES.md`](../../../../ISSUES.md) (NMPC items: [`ISSUES.md`](../../ISSUES.md) of this repository).
- Cross-package work and the index of all packages: [`docs/handoffs/README.md`](../../../../docs/handoffs/README.md).

**Status:** Open (to implement or fix), Decision (owner to decide), Sim (needs a Gazebo run or a bag replay).

## Open work

| Item | Status | Issue | Evidence |
|---|---|---|---|
| Heading drift and uncommanded yaw slips | Open | [EST-03](../../../../ISSUES.md#est-03) |  |
| Height and xy drift at 1 m/s | Sim | [EST-01](../../../../ISSUES.md#est-01) | [`stand_up_gaits_speed_2026-12-09.md`](../../terrain_aware_legged_mpc/docs/stand_up_gaits_speed_2026-12-09.md) §4 |
| Fuse the FAST-LIO yaw only (a new `external_odometry_dof`) | Decision | [EST-01](../../../../ISSUES.md#est-01) | FAST-LIO gate table, traversability `src/go2_bringup/docs/dec9_fixes_and_fast_lio_gate_2026-12-09.md` §2b N5 |
| Estimator code audit C1, C2, C5-C11, P1-P3; should a rejected jump re-anchor? | Decision |  | [`state_estimation_code_audit_2026-12-09.md`](state_estimation_code_audit_2026-12-09.md) |
| Calibrate `foot_force_release_threshold` (still -1, off) | Open |  | `state_estimation/state_estimation_node.py:232` |
| Duplicate `/joint_states` stamps (about 40%); publisher not identified | Open | [CTRL-02](../../../../ISSUES.md#ctrl-02) | `joint_state_duplicate_stamps: reject|replace` |
| Finite-difference tests of the live F, H and reset; NIS logging (code audit T2) | Open |  | `docs/state_estimation_code_audit_2026-12-09.md:461` |
| Error reset after the update (code audit M3): `ekf_core.py` now calls it; re-verify | Open |  | `state_estimation/ekf_core.py:1270-1291,1394` |
| Choose the filter architecture only after a same-replay comparison | Decision | [EST-03](../../../../ISSUES.md#est-03) | `math_and_sensor_fusion_review_2026-12-09.md` §3 |

## Records

Measurements, designs and derivations kept from the session handoffs. Each has a dated status banner; parts are out of date.
- [`math_and_sensor_fusion_review_2026-12-09.md`](math_and_sensor_fusion_review_2026-12-09.md): from Allan coefficients to Q and R (exact discrete Q_d, Kalibr √3 factor, Gauss-Markov bias, foot R) and candidate architectures.
- [`heading_drift_review_2026-12-09.md`](heading_drift_review_2026-12-09.md): heading drift traced to gyro z chatter of the simulated IMU; fixes and decisions D1-D6 (for review).
- [`state_estimation_code_audit_2026-12-09.md`](state_estimation_code_audit_2026-12-09.md): estimator code audit (C, M, P, T findings).
