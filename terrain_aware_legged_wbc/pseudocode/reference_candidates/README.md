# terrain_aware_legged_wbc: reference candidate companions

**Status:** proposals only. No runtime calls. C++ types in the disabled declarations are conceptual; select existing package types before any implementation.

**Destination:** WbcConstraints.hpp for candidate rows and WbcQpAssembly.hpp for residual validation; do not split solver code just to move one scalar helper.

**Equation section:** [§10.03 WBC joint reach and solution diagnostics](../../../../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/03_feasibility_reference_candidates.md)

Process identifiers below are proposed trace keys, not existing diagram boxes.

<a id="eq:wbc-relative-degree-two-joint-reserve"></a>
## Compute joint position barrier row margins

**Source:** Grandia et al. §VI-B, Eqs. (37)–(38) [@grandia2023perceptive]; Liao et al. [@liao2023walking] is related safety-barrier background, not this row formulation.
**Trace:** proposed process `ref_wbc_relative_degree_two_joint_reserve` ↔ [eq:wbc-relative-degree-two-joint-reserve](../../../../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/03_feasibility_reference_candidates.md#eq:wbc-relative-degree-two-joint-reserve) ↔ `ReferenceEquationStubs.hpp` (`computeJointPositionBarrierMargins`). C++ candidate: computeJointPositionBarrierMargins.

Let $q,\dot q,\ddot q\in\mathbb R$ denote one joint angle, velocity and candidate acceleration (rad, rad/s, rad/s$^2$), $q_{\min},q_{\max}\in\mathbb R$ angle bounds, $\gamma_1,\gamma_2\in\mathbb R_{>0}$ rates in $\mathrm s^{-1}$, and $r_{\min},r_{\max}\in\mathbb R$ row reserves in rad/s$^2$.

$$
\begin{aligned}r_{\min}&=\ddot q+(\gamma_1+\gamma_2)\dot q+\gamma_1\gamma_2(q-q_{\min}),\\ r_{\max}&=-\ddot q-(\gamma_1+\gamma_2)\dot q+\gamma_1\gamma_2(q_{\max}-q).\end{aligned}
$$

```text
form lower and upper margins using opposite velocity and acceleration signs; require each to be nonnegative for the candidate constraints
```

Positive gains and row satisfaction alone do not prove sampled, saturated hardware safety. Check viability, update rate, model error and hard-row interactions; no new runtime constraint is approved.

<a id="eq:wbc-two-sided-primal-reserve"></a>
## Check both faces of a WBC inequality

**Source:** EECE5550 Lecture 11 Optimization, constrained optimization material, and Grandia et al. §VI-B [@grandia2023perceptive]. Derived diagnostic.
**Trace:** proposed process `ref_wbc_two_sided_primal_reserve` ↔ [eq:wbc-two-sided-primal-reserve](../../../../../../EECE555x_Project_Diagrams/equations_reference/10_wbc/03_feasibility_reference_candidates.md#eq:wbc-two-sided-primal-reserve) ↔ `ReferenceEquationStubs.hpp` (`computeTwoSidedPrimalViolation`). C++ candidate: computeTwoSidedPrimalViolation.

Let $y\in\mathbb R$ be one row value, $\ell\in\mathbb R\cup\{-\infty\}$ and $u\in\mathbb R\cup\{+\infty\}$ ordered bounds in the row units, and $v\in\mathbb R_{\ge0}$ its scalar violation in those units.

$$
v=\max\{0,\ell-y,y-u\}.
$$

```text
validate finite value and ordered bounds; evaluate finite lower and upper faces only; return maximum positive violation
```

Keep units per block and check equalities, status and finite variables independently. The unscaled max across heterogeneous physical blocks is not a useful safety threshold.
