# NMPC-WBC controller issues

## Active

### [Review] CTL-TRC-WBC-0001 · Timer callback companion contract
<a id="ctl-trc-wbc-0001"></a>
<a id="wbc-01"></a>

- Type: TRC
- Package: `terrain_aware_legged_wbc`
- Path: `terrain_aware_legged_wbc/`
- Priority: P2
- Legacy ID: `WBC-01` in the NMPC-WBC-legged-controller register

**Question or problem:** Timer callback companion contract

**Evidence:** Original report and references.

The WBC timer callback companion link in source differs from the canonical
lookup. Resolve the intended dispatch or rejected-tick contract and update both
directions of the trace.

[WBC companion](terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md)
· [WBC node](terrain_aware_legged_wbc/src/WbcNode.cpp)

<!-- go2-decision: wbc-control-timer-companion -->

**Required outcome:** Verify that the timer callback and companion point to the same approved contract in both directions.

**Close when:** Verify that the timer callback and companion point to the same approved contract in both directions.

### [Review] CTL-DR-MPC-0002 · Friction derivative and terrain normal diagram
<a id="ctl-dr-mpc-0002"></a>
<a id="mpc-02"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2
- Legacy ID: `MPC-02` in the NMPC-WBC-legged-controller register

**Question or problem:** Friction derivative and terrain normal diagram

**Evidence:** Original report and references.

The building-block comparison view describes finite differences and a plane
normal. Current code uses an analytic derivative and a per-foot contact normal.
Confirm which behavior the Design view should specify.

[Building-block MPC terms](terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp)

<!-- go2-decision: diagram-labels-vs-code -->

**Required outcome:** Record the selected design and rationale.

**Close when:** Record the selected derivative and normal convention and align the diagram and links.

### [Open] CTL-FEAT-MPC-0003 · Swing collision needs an SDF input
<a id="ctl-feat-mpc-0003"></a>
<a id="mpc-03"></a>

- Type: FEAT
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2
- Legacy ID: `MPC-03` in the NMPC-WBC-legged-controller register

**Question or problem:** Swing collision needs an SDF input

**Evidence:** Original report and references.

The formulation and implementation are indexed, but the MPC node has no wired
signed-distance-field input for the optional path. Close when the upstream data
is wired and a scoped activation check passes.

[MPC node](terrain_aware_legged_mpc/src/MpcNode.cpp)

**Required outcome:** Wire the stamped signed-distance field and verify that the optional collision path activates.

**Close when:** Wire the stamped signed-distance field and verify that the optional collision path activates.

### [Review] CTL-DR-MPC-0004 · Spatial base-reference convention
<a id="ctl-dr-mpc-0004"></a>
<a id="mpc-04"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2
- Legacy ID: `MPC-04` in the NMPC-WBC-legged-controller register

**Question or problem:** Spatial base-reference convention

**Evidence:** Original report and references.

The live MPC carries all six `cmd_vel` components to reference assembly and
projects the command for the active base trajectory. The map-based mode now
applies bounded height and attitude preview around a nominal stance footprint.
Choose the full twist frame, pose integration convention, and timed pose
reference contract before activating spatial command fields. Verify the chosen behavior
with frame and trajectory tests, then compare estimated and commanded attitude
in simulation.

[Reference manager](terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#buildmpcreferences-pseudocode)

**Required outcome:** Record the selected design and rationale.

**Close when:** Record the selected twist frame and trajectory convention with frame and trajectory evidence.

### [Review] CTL-CR-ROOT-0001 · Disposition of controller code review findings
<a id="ctl-cr-root-0001"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `.`
- Priority: P2

**Question or problem:** The audit identified deprecated controller paths, proposed blocks without a runtime caller, and coding-standard gaps.

**Evidence:** [Controller code review](CODE_REVIEW.md) records the symbols and caller evidence.

**Required outcome:** Decide the disposition of the findings and link independently scoped changes.

**Close when:** Each review item has a verified correction, a linked follow-up issue, or an accepted rationale.


### [Review] CTL-CR-ROOT-0005 · Findings and unverified descriptions from the documentation audit
<a id="ctl-cr-root-0005"></a>

- Type: CR
- Package: `Repository-wide`
- Path: `docs/reviews/documentation_audit_2026-12-15.md`
- Priority: P2

**Question or problem:** The documentation audit found places where code and documented intent disagree. It also found suspected defects: launch-argument defaults in the state-estimation launch file that always override design and overlay files, a covariance-intersection fusion branch that skips the shared preprocessing, and foothold timing that mixes header stamps with node-clock arrival. Some symbols have meanings the sources do not establish.

**Evidence:** [Documentation audit findings](docs/reviews/documentation_audit_2026-12-15.md) lists each candidate, with path, line, severity and proposed fix, plus the unverified symbols.

**Required outcome:** Confirm or reject each candidate against the implementation. Route confirmed defects to their owning package. Supply or approve meanings for the unverified symbols. Behaviour, equation and pseudocode changes need owner approval.

**Close when:** Each listed item has a verified correction, a linked follow-up issue, or an accepted rationale.
### [Review] CTL-DR-MPC-0001 · Decide how to expose the alternative mode schedule
<a id="ctl-dr-mpc-0001"></a>

- Type: DR
- Package: `terrain_aware_legged_mpc`
- Path: `terrain_aware_legged_mpc/`
- Priority: P2

**Question or problem:** The alternative subscription and schedule construction are disabled in source comments.

**Evidence:** [MPC node implementation](terrain_aware_legged_mpc/src/MpcNode.cpp) and [controller review](CODE_REVIEW.md).

**Required outcome:** Record the intended dispatch contract and decide whether to retain the alternative as a supported option.

**Close when:** The selected alternative and rationale are recorded and any implementation work has a linked issue.

## Closed

### [Closed] CTL-DR-CB-0001 · Swing and contact settings in derived presets
<a id="ctl-dr-cb-0001"></a>
<a id="mpc-01"></a>

- Type: DR
- Package: `legged_controller_bringup`
- Path: `legged_controller_bringup/config/presets/`
- Priority: P3
- Legacy ID: `MPC-01` in the NMPC-WBC-legged-controller register

**Question or problem:** Swing and contact settings in derived presets

**Evidence:** Original report and references.

Verify the intended settings for diag_cupy_rough_gt_odom and
sim_cupy_rough_touchdown_xy. The audit found that the derived MPC files replaced
the inherited files and retained OCS2 selections. Confirm intent before changing
the values.

[Controller preset loader](legged_controller_bringup/launch/controller_stack.launch.py)

<!-- go2-decision: derived-profile-mpc-inheritance -->

**Required outcome:** Record the selected design and rationale.

**Close when:** The retired profiles are absent from the active preset index and the default profile loads.

**Resolution (2026-12-14):** The two named profiles were retired with the other derived profiles. The controller continues with the default profile.

**Verification:** [Default profile](legged_controller_bringup/config/presets/default/profile.yaml).
