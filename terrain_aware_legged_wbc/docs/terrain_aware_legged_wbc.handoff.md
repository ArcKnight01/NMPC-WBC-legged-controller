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
