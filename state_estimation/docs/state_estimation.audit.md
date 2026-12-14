# state_estimation audit

The living list of open review findings for `state_estimation`, split out of the consolidated audit on 2026-12-14. Each row was
checked against the code then; fixed and obsolete findings are not listed. Behaviour bugs tracked on their own are in
[`ISSUES.md`](../../../../ISSUES.md). The cross-package findings, the index of all packages and the key to the **Source** column
(the audits these findings came from, deleted on 2026-12-14; git history keeps them) are in
[`docs/audits/AUDIT.md`](../../../../docs/audits/AUDIT.md). Open work and owner decisions from the handoffs: [`state_estimation.handoff.md`](state_estimation.handoff.md).

**Status:** Open (true in the code now), Decision (owner to decide), Sim (needs a simulation or replay to settle).
Paths are relative to the package unless they name another; NMPC is `src/NMPC-WBC-legged-controller/`, Dg is
`../EECE555x_Project_Diagrams/`.

| Source | Status | Finding | Evidence |
|---|---|---|---|
| CR S4 | Open | Increment gate is a fixed 0.05, not scaled by dt | `state_estimation/.../state_estimation_node.py:302` |
| CR S5 | Open | "Covariance intersection" wording; no descriptor on the increment parameters | `state_estimation_node.py:192,302-303` |
| ST §3 | Open | Code defaults (`DEFAULT_*` 0.0) differ from `core_param.yaml` (0.005, 0.02) | `state_estimation/config/core/core_param.yaml:34,46` |
| HR 7 | Open | `foot_force_release_threshold` still -1 | `state_estimation_node.py:232` |
| CX-wbc F6 | Open | `ExternalShutdownException` not caught | `state_estimation/.../ground_truth_node.py:224` |
| DT §3.1, §3.2 | Open | Estimator heading drift and uncommanded yaw slips | [EST-03](../../../../ISSUES.md#est-03) |
