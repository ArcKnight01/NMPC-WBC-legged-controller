# execution_interface: reference candidate companions

**Status:** proposals only. No runtime calls. C++ types in the disabled declarations are conceptual; select existing package types before any implementation.

**Destination:** execution_interface.cpp owns dispatch; proposed EffortCommandDiagnostics.hpp only if computation is reused in replay or tests.

**Equation section:** [§11.02 Actuator command reserve diagnostics](../../../../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/02_effort_reference_diagnostics.md)

Process identifiers below are proposed trace keys, not existing diagram boxes.

<a id="eq:exec-final-effort-reserve"></a>
## Account for downstream effort and clipping

**Source:** EECE5550 Lecture 14 feedback and Lecture 16 feedforward, PDF pp. 6–9; Grandia et al. §VI-B [@grandia2023perceptive] illustrates downstream correction, not this Go2 PD law.
**Trace:** proposed process `ref_exec_final_effort_reserve` ↔ [eq:exec-final-effort-reserve](../../../../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/02_effort_reference_diagnostics.md#eq:exec-final-effort-reserve) ↔ `ReferenceEquationStubs.hpp` (`computeFinalEffortReserve`). C++ candidate: computeFinalEffortReserve.

Let $q^\star,q\in\mathbb R$ be desired and measured joint angles in rad and $\dot q^\star,\dot q\in\mathbb R$ their rates in rad/s; $k_p,k_d\in\mathbb R_{\ge0}$ have units N m/rad and N m s/rad. Let $\tau_{\rm ff},\tau_{\rm req},\tau_{\max},s_\tau\in\mathbb R$ be feedforward, requested, limit and reserve in N m, with $\tau_{\max}>0$.

$$
\tau_{\rm req}=\tau_{\rm ff}+k_p(q^\star-q)+k_d(\dot q^\star-\dot q),\qquad s_\tau=\tau_{\max}-|\tau_{\rm req}|.
$$

```text
form requested feedback-inclusive torque; compare absolute requested torque with active limit; separately report measured or simulated applied effort
```

Compare request to measured or simulated applied effort using matched timestamps. Negative reserve flags requested clipping or excess; it does not identify actual actuator torque without telemetry. Do not use this diagnostic to modify controller gains.
