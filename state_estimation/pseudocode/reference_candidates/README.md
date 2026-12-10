# state_estimation: reference candidate companions

**Status:** proposals only. No runtime calls. Production code is Python; these C++ sketches meet the requested inventory format and do not propose a port.

**Destination:** state_estimation/ekf_core.py for residuals, state_estimation/evaluation.py for replay; proposed innovation_diagnostics.py if a shared pure module is justified.

**Equation section:** [§03.04 Innovation consistency diagnostics](../../../../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/04_reference_diagnostics.md)

Process identifiers below are proposed trace keys, not existing diagram boxes.

<a id="eq:se-normalized-innovation"></a>
## Score a measurement innovation

**Source:** EECE5550 Lecture 07 Bayes Filter Implementations, PDF pp. 15–18; derived Kalman consistency diagnostic, not a new rejection gate.
**Trace:** proposed process `ref_se_normalized_innovation` ↔ [eq:se-normalized-innovation](../../../../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/04_reference_diagnostics.md#eq:se-normalized-innovation) ↔ `ReferenceEquationStubs.hpp` (`computeNormalizedInnovationSquared`). Python candidate name: compute_normalized_innovation_squared; C++ documentation sketch: computeNormalizedInnovationSquared.

Let $m\in\mathbb Z_{>0}$ be the residual dimension, $\mathbf r\in\mathbb R^m$ an innovation, $\mathbf S\in\mathbb S_{>0}^{m}$ its covariance (with matching component units), and $\eta\in\mathbb R_{\ge0}$ the dimensionless normalized innovation squared.

$$
\eta=\mathbf r^\top\mathbf S^{-1}\mathbf r .
$$

```text
validate dimensions and positive-definite covariance; solve S y = innovation; return innovation dot y
```

Under a correctly specified Gaussian model, compare to a chi-square distribution with the effective innovation dimension. Record rank and factorization failures rather than silently using a pseudoinverse.

<a id="eq:se-bias-increment"></a>
## Compare random-walk covariance growth across rates

**Source:** EECE5554 IMU Part Three discusses drift; EECE5550 Lecture 07 separates process and measurement uncertainty. This is a continuous white-noise random-walk specialization.
**Trace:** proposed process `ref_se_bias_increment` ↔ [eq:se-bias-increment](../../../../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/04_reference_diagnostics.md#eq:se-bias-increment) ↔ `ReferenceEquationStubs.hpp` (`computeBiasRandomWalkIncrement`). Python candidate name: compute_bias_random_walk_increment; C++ documentation sketch: computeBiasRandomWalkIncrement.

Let $\mathbf b\in\mathbb R^3$ be a sensor bias in its sensor units, $\mathbf Q_{b,c}\in\mathbb S_{\succeq0}^3$ its continuous random-walk density in bias-unit squared per second, $\Delta t\in\mathbb R_{\ge0}$ elapsed seconds, and $\Delta\mathbf P_b\in\mathbb S_{\succeq0}^3$ the resulting covariance increase.

$$
\Delta\mathbf P_b=\mathbf Q_{b,c}\Delta t.
$$

```text
validate PSD density and nonnegative elapsed time; return spectralDensity * dt for the isolated bias block
```

This is exact for an isolated bias block, not the complete coupled IMU discretization and not a numerical noise recommendation.
