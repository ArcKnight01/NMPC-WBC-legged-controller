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

## Records

Measurements and designs kept from the session handoffs. Each has a dated status banner; parts are out of date.

- [`swing_apex_course_tour_ab_2026-12-10.md`](swing_apex_course_tour_ab_2026-12-10.md): course tour A/B of the OCS2 swing spline against our swing curve; evidence for the default swing setting.
