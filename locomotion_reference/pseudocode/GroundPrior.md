# GroundPrior

[`GroundPrior.hpp`](../include/locomotion_reference/foothold_planner/GroundPrior.hpp)

## 1. Compute a contact point

<a id="computecontactpoint-pseudocode"></a>

[eq:lr-foot-ground-prior-contact](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-contact) · [`locomotion_reference::computeContactPoint()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
\mathbf p_k = \mathbf p_k^{\mathrm{contact}} - r_f\,\hat{\mathbf z}
$$

- Inputs: $\mathbf p_k^{\mathrm{contact}} \in \mathbb R^3$, foot frame origin, odom frame, m; $r_f$, foot radius, m.
- Outputs: $\mathbf p_k$, contact point, odom frame, m.

```cpp
Eigen::Vector3d computeContactPoint( const Eigen::Vector3d & footPosition, double footRadius )
{


    // Reference: eq:lr-foot-ground-prior-contact
    // Companion: ../../pseudocode/GroundPrior.md#computecontactpoint-pseudocode
    // pseudo-code:
    // p_k = p_k^contact - r_f z_hat
}
```

The foot frame of the Go2 URDF sits at the centre of the foot sphere.

## 2. Select a foot into the contact set

<a id="iscontactselected-pseudocode"></a>

[eq:lr-foot-ground-prior-contact](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-contact) · [`locomotion_reference::isContactSelected()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
k \in \mathcal K \iff \begin{cases} t - t_k^{\mathrm{td}} \le T_c, & \texttt{latest\_touchdown} \\ k \text{ in stance at } t, & \texttt{stance\_only} \end{cases}
$$

- Inputs: source; stance flag; $t_k^{\mathrm{td}}$, s (none if never in stance); $t$, s; $T_c$, s.
- Outputs: membership of $k$ in $\mathcal K$.

```cpp
bool isContactSelected( GroundPriorContactSource contactSource, bool isInStance, const std::optional<double> & touchdownTime, double time, double contactTimeout )
{


    // Reference: eq:lr-foot-ground-prior-contact
    // Companion: ../../pseudocode/GroundPrior.md#iscontactselected-pseudocode
    // pseudo-code:
    // latest_touchdown:  k in K  iff  t_k^td known and t - t_k^td <= T_c
    // stance_only:       k in K  iff  k in stance at t
}
```

$t_k^{\mathrm{td}}$ is the latest planning time foot $k$ was in stance, so a foot standing still never times out.

## 3. Fit the ground plane

<a id="fitgroundplane-pseudocode"></a>

[eq:lr-foot-ground-prior-plane-fit](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-plane-fit) · [`locomotion_reference::fitGroundPlane()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
\boldsymbol\theta = \operatorname*{arg\,min}_{\boldsymbol\theta} \sum_{k \in \mathcal K} \big(z_k - [x_k\ y_k\ 1]\,\boldsymbol\theta\big)^2,\quad |\mathcal K| \ge 3
$$

- Inputs: $\mathbf p_k$, $k \in \mathcal K$, odom frame, m.
- Outputs: $\boldsymbol\theta = [a\ b\ c]^\top$, or none.

```cpp
std::optional<Eigen::Vector3d> fitGroundPlane( const std::vector<Eigen::Vector3d> & contactPoints )
{


    // Reference: eq:lr-foot-ground-prior-plane-fit
    // Companion: ../../pseudocode/GroundPrior.md#fitgroundplane-pseudocode
    // pseudo-code:
    // if |K| < 3: none
    // A = rows [ x_k y_k 1 ],  z = ( z_k )
    // theta = argmin |z - A theta|^2      (none when A has rank < 3: collinear feet)
    //
    // Direct: column-pivoting QR of A. Robust alternative (not applied): an orthogonal (total least squares) fit by SVD.
}
```

Collinear feet (rank of $A$ below 3) give no plane, the conservative reading of "needs $|\mathcal K| \ge 3$".

## 4. Compute the RMS fit residual

<a id="computeplanefitresidual-pseudocode"></a>

[eq:lr-foot-ground-prior-coplanarity](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-coplanarity) · [`locomotion_reference::computePlaneFitResidual()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
\rho = \sqrt{\tfrac{1}{|\mathcal K|}\textstyle\sum_{k} r_k^2},\quad r_k = z_k - [x_k\ y_k\ 1]\,\boldsymbol\theta
$$

- Inputs: $\mathbf p_k$; $\boldsymbol\theta$.
- Outputs: $\rho$, m.

```cpp
double computePlaneFitResidual( const std::vector<Eigen::Vector3d> & contactPoints, const Eigen::Vector3d & plane )
{


    // Reference: eq:lr-foot-ground-prior-coplanarity
    // Companion: ../../pseudocode/GroundPrior.md#computeplanefitresidual-pseudocode
    // pseudo-code:
    // r_k = z_k - [ x_k y_k 1 ] theta
    // rho = sqrt( 1/|K| sum_k r_k^2 )
}
```

With exactly three feet the plane interpolates them and $\rho = 0$.

## 5. Apply the coplanarity gate

<a id="isgroundplanecoplanar-pseudocode"></a>

[eq:lr-foot-ground-prior-coplanarity](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-coplanarity) · [`locomotion_reference::isGroundPlaneCoplanar()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
\rho \le \rho_{\max}
$$

- Inputs: $\rho$, m; $\rho_{\max}$, m.
- Outputs: admission of the prior.

```cpp
bool isGroundPlaneCoplanar( double residual, double maximumResidual )
{


    // Reference: eq:lr-foot-ground-prior-coplanarity
    // Companion: ../../pseudocode/GroundPrior.md#isgroundplanecoplanar-pseudocode
    // pseudo-code:
    // admitted = rho <= rho_max
}
```

Feet straddling a step fail the gate, so no prior is applied.

## 6. Compute the prior height of a cell

<a id="computepriorheight-pseudocode"></a>

[eq:lr-foot-ground-prior-cell-prior](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-cell-prior) · [`locomotion_reference::computePriorHeight()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
h_p(c) = [x_c\ y_c\ 1]\,\boldsymbol\theta
$$

- Inputs: $(x_c, y_c)$, odom frame, m; $\boldsymbol\theta$.
- Outputs: $h_p$, m.

```cpp
double computePriorHeight( const Eigen::Vector2d & cellCentre, const Eigen::Vector3d & plane )
{


    // Reference: eq:lr-foot-ground-prior-cell-prior
    // Companion: ../../pseudocode/GroundPrior.md#computepriorheight-pseudocode
    // pseudo-code:
    // h_p = [ x_c y_c 1 ] theta
}
```

The contact plane extrapolated to the cell centre.

## 7. Compute the distance to the nearest contact

<a id="computedistancetonearestcontact-pseudocode"></a>

[eq:lr-foot-ground-prior-cell-prior](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-cell-prior) · [`locomotion_reference::computeDistanceToNearestContact()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
d(c) = \min_{k \in \mathcal K} \|(x_c, y_c) - (x_k, y_k)\|_2
$$

- Inputs: $(x_c, y_c)$, m; $\mathbf p_k$, m.
- Outputs: $d$, m.

```cpp
double computeDistanceToNearestContact( const Eigen::Vector2d & cellCentre, const std::vector<Eigen::Vector3d> & contactPoints )
{


    // Reference: eq:lr-foot-ground-prior-cell-prior
    // Companion: ../../pseudocode/GroundPrior.md#computedistancetonearestcontact-pseudocode
    // pseudo-code:
    // d = min_k | ( x_c, y_c ) - ( x_k, y_k ) |
}
```

Horizontal distance only.

## 8. Compute the prior variance of a cell

<a id="computepriorvariance-pseudocode"></a>

[eq:lr-foot-ground-prior-cell-prior](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-cell-prior) · [`locomotion_reference::computePriorVariance()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
\sigma_p^2(c) = \sigma_0^2 + \sigma_g^2\, d(c)^2
$$

- Inputs: $\sigma_0$, m; $\sigma_g^2$, dimensionless; $d$, m.
- Outputs: $\sigma_p^2$, m².

```cpp
double computePriorVariance( double priorStd, double gradientVariance, double distance )
{


    // Reference: eq:lr-foot-ground-prior-cell-prior
    // Companion: ../../pseudocode/GroundPrior.md#computepriorvariance-pseudocode
    // pseudo-code:
    // sigma_p^2 = sigma_0^2 + sigma_g^2 d^2
}
```

The prior is trusted less the farther the cell is from a foot.

## 9. Fuse the heights

<a id="computefusedheight-pseudocode"></a>

[eq:lr-foot-ground-prior-fusion](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-fusion) · [`locomotion_reference::computeFusedHeight()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
h^+ = \frac{\sigma_p^2\, h + P\, h_p}{P + \sigma_p^2}
$$

- Inputs: $h$, m; $P$, m²; $h_p$, m; $\sigma_p^2$, m².
- Outputs: $h^+$, m.

```cpp
double computeFusedHeight( double height, double variance, double priorHeight, double priorVariance )
{


    // Reference: eq:lr-foot-ground-prior-fusion
    // Companion: ../../pseudocode/GroundPrior.md#computefusedheight-pseudocode
    // pseudo-code:
    // h+ = ( sigma_p^2 h + P h_p ) / ( P + sigma_p^2 )
}
```

Inverse-variance weighting (product of two Gaussians).

## 10. Fuse the variances

<a id="computefusedvariance-pseudocode"></a>

[eq:lr-foot-ground-prior-fusion](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-fusion) · [`locomotion_reference::computeFusedVariance()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
P^+ = \frac{P\,\sigma_p^2}{P + \sigma_p^2}
$$

- Inputs: $P$, m²; $\sigma_p^2$, m².
- Outputs: $P^+$, m².

```cpp
double computeFusedVariance( double variance, double priorVariance )
{


    // Reference: eq:lr-foot-ground-prior-fusion
    // Companion: ../../pseudocode/GroundPrior.md#computefusedvariance-pseudocode
    // pseudo-code:
    // P+ = P sigma_p^2 / ( P + sigma_p^2 )
}
```

An empty cell takes $h^+ = h_p$, $P^+ = \sigma_p^2$ in `applyGroundPrior`.

## 11. Collect the contact points

<a id="selectcontactpoints-pseudocode"></a>

[eq:lr-foot-ground-prior-contact](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:lr-foot-ground-prior-contact) · [`locomotion_reference::selectContactPoints()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
\{\mathbf p_k : k \in \mathcal K\}
$$

- Inputs: $\mathbf p_k^{\mathrm{contact}}$, $t_k^{\mathrm{td}}$ and stance per foot; $t$; parameters.
- Outputs: $\mathbf p_k$, $k \in \mathcal K$.

```cpp
std::vector<Eigen::Vector3d> selectContactPoints( const std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> & footPositions, const std::array<std::optional<double>, NUM_LEGS> & touchdownTimes, const std::array<bool, NUM_LEGS> & isInStance, double time, const GroundPriorParameters & parameters )
{


    // Reference: eq:lr-foot-ground-prior-contact
    // Companion: ../../pseudocode/GroundPrior.md#selectcontactpoints-pseudocode
    // pseudo-code:
    // K = { k : isContactSelected( source, stance_k, t_k^td, t, T_c ) and p_k^contact known }
    // return { computeContactPoint( p_k^contact, r_f ) : k in K }
}
```

Higher-level: `isContactSelected` and `computeContactPoint` per foot.

## 12. Apply the ground prior to the planner's map

<a id="applygroundprior-pseudocode"></a>

[alg:lr-foot-ground-prior](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:lr-foot-ground-prior) · [`locomotion_reference::applyGroundPrior()`](../src/foothold_planner/GroundPrior.cpp) · Exact.

$$
(h, P) \leftarrow \begin{cases} (h_p, \sigma_p^2), & h \text{ unknown} \\ (h^+, P^+), & h, P \text{ known} \\ (h, P), & \text{otherwise} \end{cases},\quad \|(x_c,y_c) - \mathbf p_{b,xy}\| \le R
$$

- Inputs: the planner's `TerrainMap`; $\mathbf p_k$; base $xy$, m; parameters.
- Outputs: the fused `TerrainMap` (changed cells marked inferred).

```cpp
TerrainMap applyGroundPrior( const TerrainMap & terrain, const std::vector<Eigen::Vector3d> & contactPoints, const Eigen::Vector2d & basePosition, const GroundPriorParameters & parameters )
{


    // Reference: alg:lr-foot-ground-prior
    // Companion: ../../pseudocode/GroundPrior.md#applygroundprior-pseudocode
    // pseudo-code:
    // if not g_G or |K| < 3: return terrain
    // theta = fitGroundPlane( K );  if none: return terrain
    // if not isGroundPlaneCoplanar( computePlaneFitResidual( K, theta ), rho_max ): return terrain
    // for each cell c with | c.xy - base.xy | <= R:
    //     h_p = computePriorHeight( c, theta );  sigma_p^2 = computePriorVariance( sigma_0, sigma_g^2, computeDistanceToNearestContact( c, K ) )
    //     h unknown:   h, P = h_p, sigma_p^2;                                               inferred = 1
    //     P known:     h, P = computeFusedHeight( h, P, h_p, sigma_p^2 ), computeFusedVariance( P, sigma_p^2 );  inferred = 1
    //     otherwise:   unchanged                    (conservative: the weight of h is undefined without P)
    // return the new map (traversability unchanged)
}
```

Higher-level. A cell with a height but no variance is left unchanged (conservative). Efficiency alternative (not applied): loop over the index box of radius $R$ only.

## Sources

- Owner-approved stance-foot ground prior, 2026-12-16 (08.02 `alg:lr-foot-ground-prior`).

## Notes

- Off by default (`ground_prior.enabled: false`); the node then uses the received map unchanged and needs no robot model.
