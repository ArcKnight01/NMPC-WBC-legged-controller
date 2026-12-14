# locomotion_reference audit

The living list of open review findings for `locomotion_reference`, split out of the consolidated audit on 2026-12-14. Each row was
checked against the code then; fixed and obsolete findings are not listed. Behaviour bugs tracked on their own are in
[`ISSUES.md`](../../../../ISSUES.md). The cross-package findings, the index of all packages and the key to the **Source** column
(the audits these findings came from, deleted on 2026-12-14; git history keeps them) are in
[`docs/audits/AUDIT.md`](../../../../docs/audits/AUDIT.md). Open work and owner decisions from the handoffs: [`locomotion_reference.handoff.md`](locomotion_reference.handoff.md).

**Status:** Open (true in the code now), Decision (owner to decide), Sim (needs a simulation or replay to settle).
Paths are relative to the package unless they name another; NMPC is `src/NMPC-WBC-legged-controller/`, Dg is
`../EECE555x_Project_Diagrams/`.

| Source | Status | Finding | Evidence |
|---|---|---|---|
| CX-mpc F1, CX-wbc F2 | Open | Map frame compared by name only | `locomotion_reference/src/FootholdPlanner.cpp:491` |
| CX-mpc F2 | Open | Height fallback is `p_z - nominalHeight` | `FootholdPlanner.cpp:529` |
| CX-mpc F3 | Open | Planted point is the last swing target | `SwingLegControllerNode.cpp:324` |
