# terrain_aware_legged_mpc handoff

The living handoff for `terrain_aware_legged_mpc`: the work left on this package, gathered from the per-session handoffs on 2026-12-14
and checked against the code then. The session handoffs it replaces were deleted or moved into this folder as records
(git history keeps them). Update a row when the work moves; delete it when it is done.

- Open review findings (robustness, tests, documentation drift): [`terrain_aware_legged_mpc.audit.md`](terrain_aware_legged_mpc.audit.md).
- Tracked issues: [`ISSUES.md`](../../../../ISSUES.md) (NMPC items: [`ISSUES.md`](../../ISSUES.md) of this repository).
- Cross-package work and the index of all packages: [`docs/handoffs/README.md`](../../../../docs/handoffs/README.md).

**Status:** Open (to implement or fix), Decision (owner to decide), Sim (needs a Gazebo run or a bag replay).

## Open work

| Item | Status | Issue | Evidence |
|---|---|---|---|
| Swing collision SDF input | Open | [CTRL-04](../../../../ISSUES.md#ctrl-04), NMPC MPC-03 | `src/MpcNode.cpp:294` |
| Recovery agreement: slower gait and measured-contact gating | Open |  | the MPC uses the planned mode; `CentroidalObservation.cpp:248` takes only the measured flags |
| Timed 3D waypoint reference; frame for the spatial twist integration | Decision | [NAV-03](../../../../ISSUES.md#nav-03), NMPC MPC-04 |  |
| MPC horizon reference from the follower | Decision | [NAV-03](../../../../ISSUES.md#nav-03) |  |
| Lookup TSVs lack the terrain-preview functions | Open |  | `TerrainPreview` in `include/.../ReferenceManager.h:247`; 0 hits in `GO2_TRACEABILITY_FUNCTIONS.tsv` |
| Name the Eigen `.x()/.y()/.z()` correction vector | Decision |  |  |
| Speed above 1.5 m/s (leg reach, solve time) | Sim | [CTRL-03](../../../../ISSUES.md#ctrl-03) | `stand_up_gaits_speed_2026-12-09.md` §2 |
| Joint-PD stand-up option (low priority; the MPC stand-up exists, 66bf4ac) | Open |  |  |
| Joint position and velocity limits and self-collision in the MPC (D8) | Open |  | no joint-limit, `SoftBox` or self-collision term in `src/OptimalControlProblem.cpp` or the config |
| Terminal cost or constraint; recursive feasibility (D9) | Decision |  | `src/CostManager.cpp:165` "(no terminal cost)" |
| HPIPM/SQP failure: catch, reset, cold start, safe stance (D10) | Open |  | `src/MpcNode.cpp:1154-1178`: an unsolved tick only skips publishing; no try/catch around `updateMpc` |
| MPC timer: wall timer or node clock in simulation (D11); the WBC has `control_clock` | Decision |  | `src/MpcNode.cpp:594` `create_wall_timer` |
| Per-foot friction coefficient from terrain or one global μ (D5; also the WBC) | Decision |  | `src/MpcNode.cpp:473`, WBC `src/WbcNode.cpp:217`: one `task.info` value each |
| Cone barrier δ = 5 N not normalised to the stance force (D5) | Decision |  | `task.info` `frictionConeSoftConstraint` |
| Rename `mpcUpdate` to `*TimerCallback` (D14) | Decision |  | `include/.../MpcNode.hpp:58` |
| Robot mass hard-coded 15.098 kg or read from Pinocchio (D16) | Decision |  | `ReferenceTypes.hpp:74`, `config/core/core_param.yaml:70`, `MpcReferenceNode.cpp:22` |
| A foothold sets only its leg's next touchdown; later swings of that leg in the horizon keep its height | Decision |  | `src/ReferenceManager.cpp:1405-1436` |
| OCS2 swing apex is min(lift-off, touchdown) + swingHeight, so higher steps clip; `swing_trajectory_source` default | Sim |  | `config/design_config.yaml`; see the locomotion_reference swing A/B rows |
| Stale comment: no measured-contact topic (the estimator publishes `state_estimation/measured_contact`) | Open |  | `src/MpcNode.cpp:977-980` |
| Where a shared `computeUnwrappedAngle` should live across packages | Decision |  |  |
| Diagram-label suggestions still marked REVIEW | Decision | NMPC MPC-02 | `docs/diagram_suggestions.md` |
| Check the base reference against Grandia IV-E | Open |  | [`grandia_plane_footholds_review_2026-12-07.md`](../../locomotion_reference/docs/grandia_plane_footholds_review_2026-12-07.md) |
| Hardware commissioning: `touchdown_xy_weight` still `.nan` (only the sim default profile is filled) | Decision |  | `config/presets/touchdown_xy/tuning_config.yaml:6` |

## Records

Measurements and designs kept from the session handoffs. Each has a dated status banner; parts are out of date.

- [`stand_up_gaits_speed_2026-12-09.md`](stand_up_gaits_speed_2026-12-09.md): MPC stand-up, gait schedule and the forward-speed-limit table (flat ground, trot).
