# terrain_aware_legged_wbc audit

The living list of open review findings for `terrain_aware_legged_wbc`, split out of the consolidated audit on 2026-12-14. Each row was
checked against the code then; fixed and obsolete findings are not listed. Behaviour bugs tracked on their own are in
[`ISSUES.md`](../../../../ISSUES.md). The cross-package findings, the index of all packages and the key to the **Source** column
(the audits these findings came from, deleted on 2026-12-14; git history keeps them) are in
[`docs/audits/AUDIT.md`](../../../../docs/audits/AUDIT.md). Open work and owner decisions from the handoffs: [`terrain_aware_legged_wbc.handoff.md`](terrain_aware_legged_wbc.handoff.md).

**Status:** Open (true in the code now), Decision (owner to decide), Sim (needs a simulation or replay to settle).
Paths are relative to the package unless they name another; NMPC is `src/NMPC-WBC-legged-controller/`, Dg is
`../EECE555x_Project_Diagrams/`.

| Source | Status | Finding | Evidence |
|---|---|---|---|
| CX-wbc F3 | Sim | Log `footInBase` against the map height | |
| CX-wbc F5 | Decision | Phase-guard blending | |
| CX-wbc F7 | Open | Row tolerance added, bounds still exact | `terrain_aware_legged_wbc/src/WbcQpAssembly.cpp:286` |
| CX-wbc F8 | Open | Lift-off time `t_lo = t` | `WbcQpAssembly.cpp:325` |
| CX-wbc F9 | Open | The 08 implementation doc still says 1.2 s | Dg 08 implementation doc:14 |
| HR 3 | Open | WBC joint-state rejections ([CTRL-02](../../../../ISSUES.md#ctrl-02)) | `src/WbcTick.cpp:89` |
