# locomotion_reference handoff

The living handoff for `locomotion_reference`: the work left on this package, gathered from the per-session handoffs on 2026-12-14
and checked against the code then. The session handoffs it replaces were deleted or moved into this folder as records
(git history keeps them). Update a row when the work moves; delete it when it is done.

- Open review findings (robustness, tests, documentation drift): [`locomotion_reference.audit.md`](locomotion_reference.audit.md).
- Tracked issues: [`ISSUES.md`](../../../../ISSUES.md) (NMPC items: [`ISSUES.md`](../../ISSUES.md) of this repository).
- Cross-package work and the index of all packages: [`docs/handoffs/README.md`](../../../../docs/handoffs/README.md).

**Status:** Open (to implement or fix), Decision (owner to decide), Sim (needs a Gazebo run or a bag replay).

## Open work

| Item | Status | Issue | Evidence |
|---|---|---|---|
| Carry `isProvisional` in the Foothold message | Open | [LOC-01](../../../../ISSUES.md#loc-01) | only in `FootholdSelector.hpp:40`, in no `.msg` |
| Swing A/B: repeat each arm at least twice (the OCS2-swing arm now needs parameter overrides) | Sim |  | `swing_apex_course_tour_ab_2026-12-10.md` §6 |
| Fall in a sharp turn on a rise (goal 4) | Sim |  | same |
| Third arm: building_blocks contacts with the OCS2 swing | Sim |  | same |
| Foot-slip measurement from the two A/B bags | Open |  | same |
| Covariance plane fit at the foothold instead of the finite-difference normal; mapper normal layers unused (9.9, proposal 5) | Decision |  | `src/foothold_planner/TerrainMap.cpp:473-510`, `TerrainMap.hpp:188` |
| Footholds on segmented planes, filling `support_region`, keeping the cell search as a mode | Decision | [CTRL-04](../../../../ISSUES.md#ctrl-04) | no writer of `support_region` in `src/` |
| Hard feasibility (reach, variance, steppable): fail or flagged fallback (9.8, proposal 4) | Decision | [LOC-01](../../../../ISSUES.md#loc-01) | `src/FootholdSelector.cpp:196,205` only flags `isProvisional` |
| Raibert feedforward: commanded or measured velocity; yaw rate and hip prediction at touchdown (9.7, proposal 3) | Decision |  | `RaibertHeuristics.hpp:40` uses v_cmd |
| Freeze the touchdown target at lift-off (proposal 8) | Open |  | no latch in `src/` |
| Event-based timing from measured contact (proposal 9; with the MPC "Recovery agreement" row) | Open |  |  |
| Elevation and variance layer names hard-coded; only traversability is a parameter (9.4) | Open |  | `FootholdPlanner.cpp:409,415` |
| Renames: `solveFoothold`, `computeFilteredBaseVelocity`, `terrainCallback`, `isFromMap` vs `is_valid` (9.1) | Decision |  | `FootholdSelector.hpp`, `FootholdPlanner.hpp:140` |
| Move `computeSwingApexHeight` out of `FootholdSelector.hpp` (9.2) | Decision |  |  |
| Run the nodes in one `component_container_mt` with intra-process communication (9.3) | Decision |  | no container in `legged_controller_bringup/launch/` |

## Records

Measurements and designs kept from the session handoffs. Each has a dated status banner; parts are out of date.

- [`swing_apex_course_tour_ab_2026-12-10.md`](swing_apex_course_tour_ab_2026-12-10.md): course tour A/B of the OCS2 swing spline against our swing curve; evidence for the default swing setting.
- [`grandia_plane_footholds_review_2026-12-07.md`](grandia_plane_footholds_review_2026-12-07.md): foothold contact planes after grandia2023perceptive: current code vs the paper, proposed changes and tests (for review).
