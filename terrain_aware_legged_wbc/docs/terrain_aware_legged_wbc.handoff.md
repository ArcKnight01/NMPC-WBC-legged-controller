# terrain_aware_legged_wbc handoff

The living handoff for `terrain_aware_legged_wbc`: the work left on this package, gathered from the per-session handoffs on 2026-12-14
and checked against the code then. The session handoffs it replaces were deleted or moved into this folder as records
(git history keeps them). Update a row when the work moves; delete it when it is done.

- Open review findings (robustness, tests, documentation drift): [`terrain_aware_legged_wbc.audit.md`](terrain_aware_legged_wbc.audit.md).
- Tracked issues: [`ISSUES.md`](../../../../ISSUES.md) (NMPC items: [`ISSUES.md`](../../ISSUES.md) of this repository).
- Cross-package work and the index of all packages: [`docs/handoffs/README.md`](../../../../docs/handoffs/README.md).

**Status:** Open (to implement or fix), Decision (owner to decide), Sim (needs a Gazebo run or a bag replay).

## Open work

| Item | Status | Issue | Evidence |
|---|---|---|---|
| Root-cause the WBC joint-state rejections; record the publishers with `ros2 node info` before the run | Open | [CTRL-02](../../../../ISSUES.md#ctrl-02) | `src/WbcTick.cpp:89` |
| Phase-guard blending | Decision |  | audit CX-wbc F5 |
| Log `footInBase` against the map height | Sim |  | audit CX-wbc F3 |
| Solve-time budget: a cold-start `QProblem` is built every tick; measure the worst case per contact mode against `control_deadline` (R23) | Sim |  | `src/WbcQpAssembly.cpp:249`, `src/WbcNode.cpp:232` |
| qpOASES hot start (`SQProblem`) or cold `QProblem` (9.9) | Decision |  | `src/WbcQpAssembly.cpp:249` |
| Regression test of a rectangular non-symmetric matrix through the row-major qpOASES adapter (R22) | Open |  | no RowMajor test in `test/` |
| Base task is feedforward only; add feedback and gains? (R15) | Decision |  | `pseudocode/wbc_pseudo.md:49` |
| Stance stabilisation with an anchor instead of zero acceleration (R05) | Decision |  | `pseudocode/wbc_pseudo.md` |
| Extra tasks: posture, torque, limits (R18) | Decision |  | `src/WbcCost.cpp` has three tasks |
| Torque elimination, direct momentum-rate task, hierarchical QP; all unselected (R27-R29) | Decision |  | Dg `equations_reference/10_wbc/alternatives/01_hierarchical_qp.md` |
| `WbcTypes`/`WbcModelEvaluation` split and math shared with the MPC (R01, R13; may be superseded by WbcTick/WbcSampling) | Decision |  |  |
| Rename `computeQpGradient` to `computeQpLinearTerm` (R20) | Decision |  | `src/WbcQpAssembly.cpp:151` |
| Measured-contact arbitration: early, late, lost (R04; with the MPC "Recovery agreement" row) | Decision |  | MPC `src/CentroidalObservation.cpp:248` |
| Stale Phase-1 decision table (R07, R21, R26 and the contact geometry are now startup parameters) | Open |  | `pseudocode/wbc_pseudo.md:3,41-55`; `config/design_config.yaml:9-15` |
| Hardware commissioning values still `.nan`: ages, tolerances, deadline, task weights, torque limits (R09) | Decision |  | `config/core/wbc_commissioning.yaml`, `config/tuning_config.yaml:11-13` |

## Records

Measurements, designs and derivations kept from the session handoffs. Each has a dated status banner; parts are out of date.
- [`wbc_teaching_notes.md`](wbc_teaching_notes.md): floating-base dynamics tutorial (one-leg hopper example), the alternative decision vector and the 2026-12 disagreement table.
