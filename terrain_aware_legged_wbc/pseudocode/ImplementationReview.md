# WBC implementation review

23 numerical/model/assembly functions are implemented in the three corresponding source files. The ROS callbacks remain empty. No control loop or torque publishing has been enabled.

## Phase 1 design status

See [the control-tick design](wbc_pseudo.md) for the proposed snapshot, branch and supervision ownership, and [the runtime decision register](wbc_pseudo.md#runtime-decisions-awaiting-approval) for the thirteen flagged items. The Gram Hessian and full primal validity contract are the approved design baseline. Solver strategy, tolerances, timing, and command supervision remain open.

## Implemented contracts

The model must use the OCS2 18-position/18-velocity Euler root and Go2 frames FL_foot, FR_foot, RL_foot, RR_foot, in that order (matching the MPC). Measured and desired Pinocchio data must be separate. Translational Jacobians are LOCAL_WORLD_ALIGNED. All API parameter names, state/input slices, matrix signs, torque limits supplied by the caller, and approved function names are preserved.
