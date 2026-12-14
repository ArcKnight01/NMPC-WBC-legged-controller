# terrain_aware_legged_mpc audit

The living list of open review findings for `terrain_aware_legged_mpc`, split out of the consolidated audit on 2026-12-14. Each row was
checked against the code then; fixed and obsolete findings are not listed. Behaviour bugs tracked on their own are in
[`ISSUES.md`](../../../../ISSUES.md). The cross-package findings, the index of all packages and the key to the **Source** column
(the audits these findings came from, deleted on 2026-12-14; git history keeps them) are in
[`docs/audits/AUDIT.md`](../../../../docs/audits/AUDIT.md). Open work and owner decisions from the handoffs: [`terrain_aware_legged_mpc.handoff.md`](terrain_aware_legged_mpc.handoff.md).

**Status:** Open (true in the code now), Decision (owner to decide), Sim (needs a simulation or replay to settle).
Paths are relative to the package unless they name another; NMPC is `src/NMPC-WBC-legged-controller/`, Dg is
`../EECE555x_Project_Diagrams/`.

| Source | Status | Finding | Evidence |
|---|---|---|---|
| CR M1/D5, CX-mpc F8 | Open | No CCW or convexity check of the foothold region; exact `!=` on event times; no zero-normal guard | `terrain_aware_legged_mpc/src/FootholdRegionConstraints.cpp:51-96`, `MpcNode.cpp:1045`, `MessageConversions.cpp:262` |
| CR M3 | Open | Returns 1 on failure (failure itself unconfirmed) | `OptimalControlProblem.cpp:406-409` |
| CR M4 | Open | Grid edge gives a silent 0-row constraint | `OptimalControlProblem.cpp:423-426` |
| CR M5 | Open | `SWING_PHASE_MARGIN` defined twice | `OptimalControlProblem.cpp:132,366` |
| CR M6 | Open | No constraint-class tests, no d = xy test, no tilted-region test | `test/TestConstraintsAndCost.cpp` |
| PG MPC-02, CX-mpc F6 | Open | `setSignedDistanceField` has no caller ([CTRL-04](../../../../ISSUES.md#ctrl-04), NMPC MPC-03) | `MpcNode.cpp:294` |
| CX-mpc F7 | Decision | Paper fidelity choices | |
| CX-mpc F9, F10 | Open | `controlTimerCallback` still holds the state machine | `MpcNode.cpp:316` |
| HR 5 | Open | MPC LQ solve time ([CTRL-03](../../../../ISSUES.md#ctrl-03)) | |
