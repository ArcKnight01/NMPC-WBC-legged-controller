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

## Records

Measurements and designs kept from the session handoffs. Each has a dated status banner; parts are out of date.

- [`stand_up_gaits_speed_2026-12-09.md`](stand_up_gaits_speed_2026-12-09.md): MPC stand-up, gait schedule and the forward-speed-limit table (flat ground, trot).
