# terrain_aware_legged_mpc: reference candidate companions

**Status:** proposals only. No runtime calls. C++ types in the disabled declarations are conceptual; select existing package types before any implementation.

**Destination:** PredictionModel.hpp for centroidal reconstruction checks; MpcSolver.hpp for solver telemetry; proposed MpcSolveDiagnostics.hpp rather than new ROS node.

**Equation section:** [§09.08 MPC feasible-step diagnostics and linearization candidates](../../../../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/08_optimization_reference_candidates.md)

Process identifiers below are proposed trace keys, not existing diagram boxes.

<a id="eq:mpc-centroidal-reconstruction-residual"></a>
## Check centroidal momentum reconstruction

**Source:** Sleiman et al., robot modeling [@sleiman2021unified]; derived residual, see WBC state reconstruction.
**Trace:** proposed process `ref_mpc_centroidal_reconstruction_residual` ↔ [eq:mpc-centroidal-reconstruction-residual](../../../../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/08_optimization_reference_candidates.md#eq:mpc-centroidal-reconstruction-residual) ↔ `ReferenceEquationStubs.hpp` (`computeCentroidalMomentumReconstructionResidual`). C++ candidate: computeCentroidalMomentumReconstructionResidual.

Let $\mathbf A_b\in\mathbb R^{6\times6}$ and $\mathbf A_j\in\mathbb R^{6\times12}$ be base and joint blocks of the centroidal map, $\boldsymbol\nu_b\in\mathbb R^6$ base rate (linear and angular components in model order), and $\dot{\mathbf q}_j\in\mathbb R^{12}$ actuated rates. Let $\mathbf h^\star,\mathbf r_h\in\mathbb R^6$ denote desired momentum and residual in identical angular/linear order and units.

$$
\mathbf r_h=\mathbf A_b\boldsymbol\nu_b+\mathbf A_j\dot{\mathbf q}_j-\mathbf h^\star.
$$

```text
multiply both map blocks by the matching rate; sum; subtract target in the same momentum convention
```

Evaluate unnormalized or mass-normalized consistently; this is a diagnostic, not a proposal to change the selected inverse. For the WBC use the corresponding model state, see eqref{eq:wbc-desired-generalized-velocity}.

<a id="eq:mpc-predicted-objective-reduction"></a>
## Check local quadratic predicted reduction

**Source:** EECE5550 Lecture 11 Optimization, PDF pp. 27–31; Grandia et al. §V [@grandia2023perceptive]. This is an SQP diagnostic, not the filter acceptance rule.
**Trace:** proposed process `ref_mpc_predicted_objective_reduction` ↔ [eq:mpc-predicted-objective-reduction](../../../../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/08_optimization_reference_candidates.md#eq:mpc-predicted-objective-reduction) ↔ `ReferenceEquationStubs.hpp` (`computePredictedQuadraticCostReduction`). C++ candidate: computePredictedQuadraticCostReduction.

For decision dimension $n\in\mathbb Z_{>0}$ let $\mathbf g,\Delta\mathbf z\in\mathbb R^n$ be gradient and trial update, $\mathbf H\in\mathbb S^n$ a symmetric quadratic model in compatible scaled coordinates, and $\Delta J_{\rm pred}\in\mathbb R$ predicted cost reduction.

$$
\Delta J_{\rm pred}=-\mathbf g^\top\Delta\mathbf z-\tfrac12\Delta\mathbf z^\top\mathbf H\Delta\mathbf z.
$$

```text
validate common order and dimensions; return minus (gradient dot step + one half step^T hessian step)
```

Report actual constraint residual and actual cost change separately. A positive model reduction does not imply a valid policy.
