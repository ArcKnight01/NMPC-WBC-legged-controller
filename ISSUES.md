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
