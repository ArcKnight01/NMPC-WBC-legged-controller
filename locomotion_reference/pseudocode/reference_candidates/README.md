# locomotion_reference: reference candidate companions

**Status:** proposals only. No runtime calls. C++ types in the disabled declarations are conceptual; select existing package types before any implementation.

**Destination:** Existing FootholdSelector and TerrainMap grouping; proposed FootholdRegionGeometry.hpp or mapper/segmentation sidecar only after ownership review.

**Equation section:** [§08.04 Foothold ranking and terminal error candidates](../../../../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/04_foothold_reference_candidates.md)

Process identifiers below are proposed trace keys, not existing diagram boxes.

<a id="eq:loco-minimum-landing-reserve"></a>
## Report nearest eroded patch edge

**Source:** Grandia et al., §IV-F and Eq. (21) [@grandia2023perceptive]; min-reserve diagnostic derived from our patch equation.
**Trace:** proposed process `ref_loco_minimum_landing_reserve` ↔ [eq:loco-minimum-landing-reserve](../../../../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/04_foothold_reference_candidates.md#eq:loco-minimum-landing-reserve) ↔ `ReferenceEquationStubs.hpp` (`computeMinimumFootholdEdgeReserve`). C++ candidate: computeMinimumFootholdEdgeReserve.

Let $N\in\mathbb Z_{>0}$, $\mathbf a_j\in\mathbb R^2$ outward unit edge normals, $\mathbf u,\mathbf u_j\in\mathbb R^2$ tangent-chart candidate and edge points in metres, $r,m\in\mathbb R_{\ge0}$ foot radius and extra margin in metres, and $s_{\min}\in\mathbb R$ the minimum reserve in metres.

$$
s_{\min}=\min_{1\le j\le N}\big[-\mathbf a_j^\top(\mathbf u-\mathbf u_j)-r-m\big].
$$

```text
validate region and normalized outward normals; evaluate reserve on each edge; return minimum; negative is outside
```

This scores a mechanically eligible patch; it does not test kinematics, phase age, clearance, or source validity. Use the stable canonical patch formula in eqref{eq:perceptive-eroded-patch}.

<a id="eq:loco-touchdown-frame-error"></a>
## Measure terminal position error by axis

**Source:** Grandia et al. Fig. 5, touchdown terrain frame [@grandia2023perceptive]; derived analysis observable.
**Trace:** proposed process `ref_loco_touchdown_frame_error` ↔ [eq:loco-touchdown-frame-error](../../../../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/04_foothold_reference_candidates.md#eq:loco-touchdown-frame-error) ↔ `ReferenceEquationStubs.hpp` (`computeTouchdownFramePositionError`). C++ candidate: computeTouchdownFramePositionError.

Let $\mathbf R_{WC}\in SO(3)$ map contact to world, $\mathbf p_a,\mathbf p_d\in\mathbb R^3$ actual and desired foot centers in world metres, $\mathbf e_C=(\mathbf e_t,e_n)\in\mathbb R^3$ contact-frame error with $\mathbf e_t\in\mathbb R^2$ and $e_n\in\mathbb R$ in metres.

$$
\mathbf e_C=\mathbf R_{WC}^{\top}(\mathbf p_a-\mathbf p_d).
$$

```text
verify proper rotation and same-event point association; rotate actual minus target into contact frame; split tangent and normal
```

Log by foot and phase; geometric association requires matching time and frame. A small normal error does not establish a good XY landing.
