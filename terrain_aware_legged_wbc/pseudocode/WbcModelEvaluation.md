# WbcModelEvaluation

Proposed source boundary. The existing measured and desired aggregators live in [WbcConstraints](WbcConstraints.md#1-compute-the-measured-model-terms) and [WbcCost](WbcCost.md#3-compute-the-desired-model-terms). Diagram key `wbc_model` under `wbc`. See [10.01](../../../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/01_model_evaluation_and_constraints.md#model-evaluation).

## Coordinate and workspace contract

`WbcTypes.hpp` is the proposed owner of ROS-free value types, including existing `Task`, `InequalityTask`, `VariableBounds`, `ContactFlags`, `MeasuredModelTerms` and `DesiredModelTerms`. The model and its workspaces belong to model evaluation, with separate mutable Pinocchio `Data` for each branch. Resolve `FL_foot, FR_foot, RL_foot, RR_foot` to four validated frame IDs at setup and reuse them. Match their order to force slots and verify the model joint-name order against execution.

The intended model is translation + SphericalZYX + 12 joints, with $n_q=n_v=18$. In $q=(p_B,\theta_B,q_j)$, odom translation is in m and yaw, pitch, roll and joint coordinates are in rad. $v=\dot q$ and $a=\dot v$ use those same coordinate slots per s and per s². Convert world angular velocity to Euler rates with the ZYX rate map. Its pitch singularity, supported operating envelope and actual WBC model construction remain verification gates. $W$ denotes odom. Foot linear quantities use the foot origin with axes parallel to $W$ (Pinocchio `LOCAL_WORLD_ALIGNED`).

The signatures below use `VectorN` and `MatrixRxC` as fixed-size Eigen contract notation. `Model`, `Data` and `FrameIndex` denote Pinocchio types. State vectors passed to existing aggregators use `Eigen::VectorXd` as declared.

## WBC-M1 Measured model

`computeMeasuredModelTerms(const pinocchio::Model &, pinocchio::Data &, const Eigen::VectorXd & q, const Eigen::VectorXd & qdot) -> MeasuredModelTerms` is implemented as a single body. Proposed extraction keeps these callable operations available. Each proposed primitive below extracts existing math. The wrapper prepares prerequisites and snapshots results before subsequent Pinocchio routines can overwrite cache fields.

| Proposed signature | Operation and output | Caller |
|---|---|---|
| `computeMassMatrix(const Model &, Data &, const Vector18 & q) -> Matrix18x18` | CRBA at $q$, mirror upper triangle. $M a$ is generalized force, with translation in N and Euler/joint rows in N·m. Each entry carries that row unit divided by the column acceleration unit. | `computeMeasuredModelTerms` |
| `computeNonlinearEffects(const Model &, Data &, const Vector18 & q, const Vector18 & qdot) -> Vector18` | `nonLinearEffects` at $(q,v)$ gives gravity, Coriolis and centrifugal bias $b$ in the same generalized force units. | `computeMeasuredModelTerms` |
| `computeFootPosition(const Data &, FrameIndex footFrame) -> Vector3` | Read the prepared frame translation $p_i$ in $W$, m. | Both model aggregators |
| `computeFootJacobian(const Model &, const Data &, FrameIndex footFrame) -> Matrix3x18` | Linear rows of the prepared LOCAL_WORLD_ALIGNED Jacobian. Each column maps its generalized rate to m/s at the foot origin. | Both model aggregators |
| `computeFootVelocity(const Matrix3x18 & footJacobian, const Vector18 & qdot) -> Vector3` | $\dot p_i=J_i v$ in $W$, m/s. | Both model aggregators |
| `computeFootJacobianRateTimesVelocity(const Model &, const Data &, FrameIndex footFrame, const Vector18 & qdot) -> Vector3` | Linear frame Jacobian time-variation rows times $v$, yielding world drift $d_i$ in m/s². | `computeMeasuredModelTerms` |

Evaluate dynamics at $(q,v)$ and prepare FK, joint Jacobians, frame placements and joint Jacobian time variation at the same sample. Establish the Pinocchio cache prerequisites and reuse the prepared results across all four feet. Stack $J_i$ into $J\in\mathbb R^{12\times18}$ and $d_i$ into a 12-vector. Return $M,b,J,d,p_i,\dot p_i$ to `runWbc`. Before runtime use, verify $J_i a+d_i$ against classical linear acceleration at the same foot origin and compare drift against a centered difference along model integration.

## WBC-M2 Desired reconstruction

1. `getDesiredConfigurationFromPlannedState(const Eigen::VectorXd & plannedState) -> Eigen::VectorXd` is implemented. Return $q^*=x^*[6:24]$ in the 18-slot chart above.
2. Proposed WBC `computeCentroidalMomentumMatrix(const Model &, Data &, const Vector18 & qStar) -> Matrix6x18` computes configuration-only $A_G(q^*)=[A_b\ A_j]$ using Pinocchio `ccrba` with a zero velocity argument for the map, or the verified equivalent configuration-only library call. $A_b$ is $6\times6$, $A_j$ is $6\times12$. The map outputs kg·m/s then kg·m²/s in $W$, angular about the CoM. Matrix entries carry row momentum units divided by column rate units. An MPC function with this name already exists with a different interface. Stateless reuse depends on verified conventions.
3. Proposed extraction `computeDesiredBaseVelocity(const Vector6 & normalizedMomentum, const Vector12 & desiredJointVelocity, const Matrix6x18 & centroidalMomentumMatrix, double totalMass) -> Vector6`. Compute the current expression $v_b^*=A_b^{-1}(m\bar h_G^*-A_j\dot q_j^*)$. Inputs use m/s and m²/s for normalized momentum, rad/s for joint rates and kg for mass. Output is odom m/s then ZYX rad/s. A conditioned solve and ill-conditioning response require approval.
4. Implemented `computeDesiredGeneralizedVelocity(const Eigen::VectorXd & plannedState, const Eigen::VectorXd & plannedInput, const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix, double totalMass) -> Eigen::VectorXd` currently performs the base expression inline. The proposed wrapper extracts $\bar h_G^*=x^*[0:6]$, $\dot q_j^*=u^*[12:24]$, calls the base helper and joins $(v_b^*,\dot q_j^*)$ as $v^*$.

`runWbc` calls these stages in order before invoking the velocity-dependent evaluation.

## WBC-M3 Desired model after reconstruction

- Proposed `computeCentroidalMomentumMatrixRate(const Model &, Data &, const Vector18 & qStar, const Vector18 & qdotStar) -> Matrix6x18` extracts the existing `dccrba` operation and copies `data.dAg` at $(q^*,v^*)$. Units match $A_G$ with an additional division by seconds.
- Proposed `computeCenterOfMass(const Model &, Data &, const Vector18 & qStar) -> Vector3` extracts the existing Pinocchio CoM operation. $p_G^*$ is the mass-weighted position in odom, m.
- Use the shared prepared-frame position, Jacobian and velocity operations above to obtain the four $p_i^*,\dot p_i^*$ in odom, m and m/s.

Implemented `computeDesiredModelTerms(const pinocchio::Model &, pinocchio::Data &, const Eigen::VectorXd & qStar, const Eigen::VectorXd & qdotStar) -> DesiredModelTerms` currently performs these operations together and returns `data.Ag` after `dccrba`. In the proposed wrapper, the configuration-only map from WBC-M2 supplies the join with its original $A_G$, alongside $\dot A_G,p_G^*,p_i^*,\dot p_i^*$. Prepare and read the FK/Jacobian cache with validated call order. `runWbc` passes the desired geometry and maps to desired motion, and the foot motion to the swing task.
