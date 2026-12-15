# NMPC-WBC controller issues

## Active

### [Decision] MPC-01 · Swing and contact settings in derived presets

Verify the intended settings for diag_cupy_rough_gt_odom and
sim_cupy_rough_touchdown_xy. The audit found that the derived MPC files replaced
the inherited files and retained OCS2 selections. Confirm intent before changing
the values.

[Controller preset loader](legged_controller_bringup/launch/controller_stack.launch.py)

<!-- go2-decision: derived-profile-mpc-inheritance -->

### [Decision] WBC-01 · Timer callback companion contract

The WBC timer callback companion link in source differs from the canonical
lookup. Resolve the intended dispatch or rejected-tick contract and update both
directions of the trace.

[WBC companion](terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md)
· [WBC node](terrain_aware_legged_wbc/src/WbcNode.cpp)

<!-- go2-decision: wbc-control-timer-companion -->

### [Decision] MPC-02 · Friction derivative and terrain normal diagram

The building-block comparison view describes finite differences and a plane
normal. Current code uses an analytic derivative and a per-foot contact normal.
Confirm which behavior the Design view should specify.

[Building-block MPC terms](terrain_aware_legged_mpc/src/BuildingBlockTerms.cpp)

<!-- go2-decision: diagram-labels-vs-code -->

### [Open] MPC-03 · Swing collision needs an SDF input

The formulation and implementation are indexed, but the MPC node has no wired
signed-distance-field input for the optional path. Close when the upstream data
is wired and a scoped activation check passes.

[MPC node](terrain_aware_legged_mpc/src/MpcNode.cpp)

### [Decision] MPC-04 · Spatial base-reference convention

The live MPC carries all six `cmd_vel` components to reference assembly and
projects the command for the active base trajectory. The map-based mode now
applies bounded height and attitude preview around a nominal stance footprint.
Choose the full twist frame, pose integration convention, and timed pose
reference contract before activating spatial command fields. Verify the chosen behavior
with frame and trajectory tests, then compare estimated and commanded attitude
in simulation.

[Reference manager](terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#buildmpcreferences-pseudocode)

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
