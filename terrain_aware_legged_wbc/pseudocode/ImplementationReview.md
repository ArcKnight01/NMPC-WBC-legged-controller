# WBC implementation review

23 numerical/model/assembly functions are implemented in the three corresponding source files. The ROS callbacks remain empty. No control loop or torque publishing has been enabled.

## Decisions required before completing the controller

- `computeQpHessian` remains declaration-only: choose explicit epsilon regularization versus the unregularized task Hessian with solver-internal regularization.
- `solveWeightedQp` remains declaration-only: settle rejection/retrieval order, retrieval status handling, and failure policy.
- `isQpSolutionValid` remains declaration-only: decide variable-bound validation, supply necessary inputs, and define the empty inequality case.
- Overview weights (100, 1, 0.05) conflict with cost weights (10000, 1, 0.0025). `computeWeightedTask` implements the agreed sqrt(weight) formula only; no runtime weights are selected.
- Diagrams must not weight already weighted rows again. `buildStackedTask` only concatenates.
- Diagrams route torque limits through inequality rows; implemented bounds follow the current headers and equation reference.
- The standing-force check must use sum(f) = -m*g. No overview equations were changed by this implementation.
- Desired velocity requires a preliminary centroidal map at qStar. Model evaluation is implemented, but orchestration remains unwired.
- `computeDesiredJointAcceleration` preserves the documented history mutation. The caller must initialize/reset history to the current desired velocity before differencing, and provide a positive period.
- Inverse-based centroidal formulas assume nonsingular ZYX coordinates. No new singularity policy is introduced.
- Measured-contact arbitration, per-foot friction coefficients, terrain-capability constraints, and downstream hybrid commands remain design work.

## Implemented contracts

The model must use the OCS2 18-position/18-velocity Euler root and Go2 frames FL_foot, FR_foot, RL_foot, RR_foot, in that order (matching the MPC). Measured and desired Pinocchio data must be separate. Translational Jacobians are LOCAL_WORLD_ALIGNED. All API parameter names, state/input slices, matrix signs, torque limits supplied by the caller, and approved function names are preserved.
