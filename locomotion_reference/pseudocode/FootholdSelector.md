# FootholdSelector

[`FootholdSelector.hpp`](../include/locomotion_reference/foothold_planner/FootholdSelector.hpp)

![Foothold Planner: Terrain-Aware Selection](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Foothold_Planner/subcomponents/Terrain_Aware_Selection/locomotion_reference_foothold_planner_terrain_aware_selection.svg)

## 1. Store the search tuning

$$
(r_s, w_d, w_s, r_e, \sigma_0, w_e, w_t, w_v, z_f) \leftarrow \text{parameters}
$$

- Inputs: the search radius $r_s$ (m), the cost weights, the edge radius $r_e$ (m) and threshold $\sigma_0$ (m), and the foot height offset $z_f$ (m).
- Outputs: the stored parameters.

<!-- CODE src/foothold_planner/FootholdSelector.cpp FootholdSelector::FootholdSelector -->

```cpp
FootholdSelector::FootholdSelector( const FootholdSelectorParameters & parameters )
{


    // pseudo-code:
    // parameters = search radius, cost weights and foot height offset


    this->parameters = parameters;
}
```

The node fills them from the `selector.*` parameters.

## 2. Select the cheapest foothold near the nominal one

<a id="solvefoothold-pseudocode"></a>

[alg:locomotion-solve-foothold](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-solve-foothold) · [`foothold_sel` / `arg`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-solvefoothold) · [`locomotion_reference::FootholdSelector::solveFoothold()`](../src/foothold_planner/FootholdSelector.cpp#L42) · Exact · terrain-aware foothold path.

With `parameters.requireTraversability`, admit only candidates with finite raw elevation and a positive traversability score in the same containing cell. Use that raw height for touchdown. The permissive path uses interpolated elevation with its existing neighboring-cell fallback.



$$
J(\mathbf p) = w_d\|\mathbf p - \mathbf n\|^2 + w_s\|\mathbf p - \mathbf s\|^2 + w_e\max\big(0, \sigma(\mathbf p) - \sigma_0\big) + w_t\,q_\tau(\mathbf p) + w_v\,\tilde\sigma_z^2(\mathbf p)
$$

$$
q_\tau(\mathbf p) = \begin{cases} 1 - \tau(\mathbf p), & \tau(\mathbf p) \text{ known} \\ q_{\mathrm{missing}}, & \text{otherwise} \end{cases}, \qquad
\tilde\sigma_z^2(\mathbf p) = \begin{cases} \sigma_z^2(\mathbf p), & \text{known} \\ P_{\mathrm{missing}}, & \text{otherwise} \end{cases}
$$

$$
\pi = \big[\, \tau(\mathbf p^*) \text{ or } \sigma_z^2(\mathbf p^*) \text{ missing} \,\big] \ \vee\ \big[\text{no candidate known}\big]
$$

$$
\mathbf p^* = \operatorname*{arg\,min}_{\mathbf p \in \{\mathbf n\} \cup \{\mathbf c_{ij} : \|\mathbf c_{ij} - \mathbf n\| \le r_s\},\ z(\mathbf p) \text{ known}} J(\mathbf p)
$$

$$
\boldsymbol\nu^* = \boldsymbol\nu(\mathbf p^*)
$$

$$
u = \big[\, z(\mathbf p) \text{ unknown for every candidate } \mathbf p \,\big]
$$

- Inputs: $\mathbf n$ (m), nominal foothold, world $x, y$; the terrain map; $\mathbf s$ (m), the previous selection, or none at lift-off; the fallback height (m).
- Outputs: $(\mathbf p^*, z(\mathbf p^*) + z_f)$ (m, world), the unit terrain normal $\boldsymbol\nu^*$ there (`TerrainMap::computeSurfaceNormal`, $\mathbf e_z$ when unknown), whether it came from the map, $u$, true when no candidate has a known height (no map data; a candidate with a known height that the traversability requirement rejects still counts as known), and $J(\mathbf p^*)$; $(\mathbf n, \text{fallback})$ with normal $\mathbf e_z$ and cost 0 when no candidate has a known height.

<!-- CODE src/foothold_planner/FootholdSelector.cpp FootholdSelector::solveFoothold -->

```cpp
FootholdResult FootholdSelector::solveFoothold( const Eigen::Vector2d &                 nominal,
                                                 const TerrainMap &                      terrain,
                                                 const std::optional<Eigen::Vector2d> & previousSelection,
                                                 double                                  fallbackHeight, FootholdQueryCounts * queryCounts ) const
{


    // pseudo-code:
    // candidates = { nominal }  plus every cell centre c with |c - nominal| <= searchRadius
    // for each candidate p with a known elevation z( p ):
    //     if requireTraversability: use raw cell elevation and require a positive score in that cell
    //     cost( p ) = w_d |p - nominal|^2
    //               + w_s |p - previous|^2                                   when previous is given
    //               + w_e max( 0, spread( p, edgeRadius ) - threshold )      when the spread is known
    //               + w_t ( 1 - traversability( p ) )   when known, else w_t q_missing   (missing never lowers the cost)
    //               + w_v variance( p )                 when known, else w_v P_missing
    // best = argmin cost, ties keep the earlier candidate (the nominal point comes first)
    // result = ( best.x, best.y, z( best ) + footHeightOffset ), or ( nominal, fallbackHeight + footHeightOffset ) when no candidate is known
    // normal = computeSurfaceNormal( best ), or +z when it is unknown or no candidate is known
    // isUnknown = no candidate has a known elevation z( p )                  (known but rejected by traversability is not unknown)
    // isProvisional = traversability( best ) or variance( best ) missing, or no candidate known (fallback)


    // In strict mode the score and the touchdown height describe the same raw cell.
    const auto getCandidateElevation = [ & ]( const Eigen::Vector2d & candidate )
    {
        return parameters.requireTraversability ? terrain.getRawElevation( candidate ) : terrain.computeElevation( candidate );
    };


    bool hasKnownCandidate = false;


    // score one candidate; nothing when its elevation is unknown
    auto computeCandidateCost = [ & ]( const Eigen::Vector2d & candidate ) -> std::optional<double>
    {
        if ( !getCandidateElevation( candidate ) )
        {
            return std::nullopt;
        }
        hasKnownCandidate = true;

        double cost = parameters.distanceWeight * ( candidate - nominal ).squaredNorm();

        if ( previousSelection )
        {
            cost += parameters.stickinessWeight * ( candidate - *previousSelection ).squaredNorm();
        }

        const std::optional<double> spread = terrain.computeElevationSpread( candidate, parameters.edgeRadius );

        if ( spread )
        {
            cost += parameters.edgeWeight * std::max( 0.0, *spread - parameters.edgeSpreadThreshold );
        }

        const std::optional<double> traversability = terrain.getTraversability( candidate );

        if ( parameters.requireTraversability && ( !traversability || *traversability <= 0.0 ) )
        {
            return std::nullopt;
        }
        cost += parameters.traversabilityWeight * ( traversability ? 1.0 - *traversability : parameters.missingTraversabilityScore );

        const std::optional<double> variance = terrain.getVariance( candidate );

        cost += parameters.varianceWeight * ( variance ? *variance : parameters.missingVariance );

        return cost;
    };


    bool            hasBest      = false;
    Eigen::Vector2d bestPosition = nominal;
    double          bestCost     = 0.0;


    // the nominal point itself
    const std::optional<double> nominalCost = computeCandidateCost( nominal );

    if ( nominalCost )
    {
        hasBest      = true;
        bestPosition = nominal;
        bestCost     = *nominalCost;
    }


    // every cell centre inside the search disc; index box clamped to the map before converting to int
    if ( !terrain.isEmpty() )
    {
        const int             rows          = terrain.getRows();
        const int             cols          = terrain.getColumns();
        const double          resolution    = terrain.getResolution();
        const Eigen::Vector2d origin        = terrain.getOrigin();
        const double          radiusInCells = parameters.searchRadius / resolution;
        const double          rowCoordinate = ( nominal.x() - origin.x() ) / resolution;
        const double          colCoordinate = ( nominal.y() - origin.y() ) / resolution;
        const int             rowMinimum    = static_cast<int>( std::clamp( std::ceil( rowCoordinate - radiusInCells - SEARCH_TOLERANCE ), 0.0, static_cast<double>( rows ) ) );
        const int             rowMaximum    = static_cast<int>( std::clamp( std::floor( rowCoordinate + radiusInCells + SEARCH_TOLERANCE ), -1.0, static_cast<double>( rows - 1 ) ) );
        const int             colMinimum    = static_cast<int>( std::clamp( std::ceil( colCoordinate - radiusInCells - SEARCH_TOLERANCE ), 0.0, static_cast<double>( cols ) ) );
        const int             colMaximum    = static_cast<int>( std::clamp( std::floor( colCoordinate + radiusInCells + SEARCH_TOLERANCE ), -1.0, static_cast<double>( cols - 1 ) ) );
        const double          squaredRadius = ( parameters.searchRadius + SEARCH_TOLERANCE ) * ( parameters.searchRadius + SEARCH_TOLERANCE );

        for ( int i = rowMinimum; i <= rowMaximum; ++i )
        {
            for ( int j = colMinimum; j <= colMaximum; ++j )
            {
                const Eigen::Vector2d cellCentre = origin + resolution * Eigen::Vector2d( i, j );

                if ( ( cellCentre - nominal ).squaredNorm() > squaredRadius )
                {
                    continue;
                }

                const std::optional<double> cellCost = computeCandidateCost( cellCentre );

                if ( cellCost && ( !hasBest || *cellCost < bestCost ) )
                {
                    hasBest      = true;
                    bestPosition = cellCentre;
                    bestCost     = *cellCost;
                }
            }
        }
    }


    FootholdResult result;

    if ( hasBest )
    {
        const double bestHeight = *getCandidateElevation( bestPosition );

        result.position  = Eigen::Vector3d( bestPosition.x(), bestPosition.y(), bestHeight + parameters.footHeightOffset );
        result.normal    = terrain.computeSurfaceNormal( bestPosition ).value_or( Eigen::Vector3d::UnitZ() );
        result.isFromMap = true;
        result.isUnknown = false;
        result.cost      = bestCost;
        result.isProvisional = !terrain.getTraversability( bestPosition ) || !terrain.getVariance( bestPosition );
    }
    else
    {
        result.position  = Eigen::Vector3d( nominal.x(), nominal.y(), fallbackHeight + parameters.footHeightOffset );
        result.normal    = Eigen::Vector3d::UnitZ();
        result.isFromMap = false;
        result.isUnknown = !hasKnownCandidate;
        result.cost      = 0.0;
        result.isProvisional = true;
    }


    return result;
}
```

A term is dropped when its input is unknown, and ties keep the earlier candidate, so the nominal point wins a tie.

## 3. Size the swing apex to clear the terrain

<a id="computeswingapexheight-pseudocode"></a>

[alg:locomotion-compute-swing-apex-height](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#alg:locomotion-compute-swing-apex-height) · [`swing_clearance` / `h`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeswingapexheight) · [`locomotion_reference::computeSwingApexHeight()`](../src/foothold_planner/FootholdSelector.cpp#L203) · Exact · terrain clearance path.


$$
h_k = \frac{T_k + z_f - \big(p_{0,z} + (p_{1,z} - p_{0,z})\,b(s_k)\big)}{\beta(s_k)} + c
$$

$$
h = \min\!\Big(\max\big(h_{min}, \max_k h_k\big),\ h_{max}\Big)
$$

- Inputs: the terrain map; $\mathbf p_0$, $\mathbf p_1$ (m), lift-off and touchdown positions, world; $h_{min}$, $h_{max}$ (m); $c$ (m), clearance; $z_f$ (m); $b(s) = 3s^2 - 2s^3$ and $\beta(s) = 16s^2(1 - s)^2$, the swing curve's blend and bump; $T_k$ (m), the terrain height under the curve at $s_k \in [0.15, 0.85]$.
- Outputs: $h$ (m), the apex height; $\min(h_{min}, h_{max})$ on an empty map.

<!-- CODE src/foothold_planner/FootholdSelector.cpp computeSwingApexHeight -->

```cpp
double computeSwingApexHeight( const TerrainMap &      terrain,
                               const Eigen::Vector3d & start,
                               const Eigen::Vector3d & end,
                               double                  minimumSwingHeight,
                               double                  maximumSwingHeight,
                               double                  clearance,
                               double                  footHeightOffset )
{


    // pseudo-code:
    // the swing curve (same as SwingTrajectory):
    //     b( s )      = 3 s^2 - 2 s^3,  bump( s ) = 16 s^2 ( 1 - s )^2
    //     xy( s )     = start.xy + ( end.xy - start.xy ) b( s )
    //     line_z( s ) = start.z  + ( end.z  - start.z  ) b( s )
    //     z( s )      = line_z( s ) + h bump( s )
    // for s_k evenly spaced in [ 0.15, 0.85 ] with a known terrain height T_k = terrain( xy( s_k ) ):
    //     z( s_k ) >= T_k + footHeightOffset + clearance bump( s_k )   <=>   h >= ( T_k + footHeightOffset - line_z( s_k ) ) / bump( s_k ) + clearance
    // (the clearance fades with bump( s ) toward lift-off and touchdown, so flat ground needs only the clearance at the apex)
    // h = min( max( minimumSwingHeight, max_k needed_k ), maximumSwingHeight )
    //
    // sample count: the xy speed is at most 1.5 |end.xy - start.xy| per unit s (at s = 1/2), so
    // n - 1 >= 0.7 * 1.5 * length / ( resolution / 2 ) keeps the samples within half a cell of each other


    if ( terrain.isEmpty() )
    {
        return std::min( minimumSwingHeight, maximumSwingHeight );
    }


    const double horizontalLength = ( end.head<2>() - start.head<2>() ).norm();
    const double progressRange    = LAST_CHECKED_PROGRESS - FIRST_CHECKED_PROGRESS;
    const double denseSampleCount = std::ceil( progressRange * 1.5 * horizontalLength / ( 0.5 * terrain.getResolution() ) ) + 1.0;
    const int    sampleCount      = static_cast<int>( std::clamp( denseSampleCount,
                                                                  static_cast<double>( MINIMUM_APEX_SAMPLE_COUNT ),
                                                                  static_cast<double>( MAXIMUM_APEX_SAMPLE_COUNT ) ) );

    double neededHeight = minimumSwingHeight;

    for ( int k = 0; k < sampleCount; ++k )
    {
        const double s     = FIRST_CHECKED_PROGRESS + progressRange * k / ( sampleCount - 1 );
        const double blend = 3.0 * s * s - 2.0 * s * s * s;
        const double bump  = 16.0 * s * s * ( 1.0 - s ) * ( 1.0 - s );

        const Eigen::Vector2d       samplePosition = start.head<2>() + ( end.head<2>() - start.head<2>() ) * blend;
        const double                lineHeight     = start.z() + ( end.z() - start.z() ) * blend;
        const std::optional<double> terrainHeight  = terrain.computeElevation( samplePosition );

        if ( !terrainHeight )
        {
            continue;
        }

        neededHeight = std::max( neededHeight, ( *terrainHeight + footHeightOffset - lineHeight ) / bump + clearance );
    }


    return std::min( std::max( neededHeight, minimumSwingHeight ), maximumSwingHeight );
}
```

Implemented and tested, but the swing leg controller node still uses the fixed `swing.height`.

## 4. Plant the foothold at touchdown

<a id="updateplantedfoothold-pseudocode"></a>

[alg:locomotion-update-planted-foothold](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#alg:locomotion-update-planted-foothold) · [`locomotion_reference::updatePlantedFoothold()`](../src/foothold_planner/FootholdSelector.cpp) · Exact.

$$
\mathbf p^{\mathrm{pl}}_i \leftarrow \mathbf p^{\mathrm{td}}_i \quad \text{at the swing-to-stance change of leg } i
$$

- Inputs: the planted foothold so far (none before the first swing); the leg's contact at the previous and the current tick; the foothold it swung to (last tick's selection), world, m.
- Output: the planted foothold, world, m.

<!-- CODE src/foothold_planner/FootholdSelector.cpp updatePlantedFoothold -->

```cpp
std::optional<Eigen::Vector3d> updatePlantedFoothold( const std::optional<Eigen::Vector3d> & planted,
                                                      bool                                   wasInStance,
                                                      bool                                   isInStance,
                                                      const Eigen::Vector3d &                swingTarget )
{


    // pseudo-code:
    // return swingTarget   if wasInStance is false and isInStance is true      (swing-to-stance change)
    // return planted       otherwise


    if ( !wasInStance && isInStance )
    {
        return swingTarget;
    }
    return planted;
}
```

## 5. Apex of the next swing

<a id="selectswingapexheight-pseudocode"></a>

[alg:locomotion-select-swing-apex-height](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#alg:locomotion-select-swing-apex-height) · [`locomotion_reference::selectSwingApexHeight()`](../src/foothold_planner/FootholdSelector.cpp) · Exact · sent as `Foothold.swing_apex_height`.

$$
h^{\mathrm{ap}}_i = \begin{cases}\mathrm{computeSwingApexHeight}(h, \mathbf p^{\mathrm{pl}}_i, \mathbf p^{\mathrm{td}}_i, h_{\min}, h_{\max}, d_c, \delta), & \mathbf p^{\mathrm{pl}}_i \text{ known}\\ h_{\min}, & \text{otherwise}\end{cases}
$$

- Inputs: the terrain map; the planted foothold (none before the first swing) and the planned foothold, world, m; $h_{\min}$, $h_{\max}$, $d_c$, $\delta$ (m; `swing_apex.*`, `selector.foot_height_offset`).
- Output: $h^{\mathrm{ap}}_i$ (m), the apex above the straight line at mid-swing.

<!-- CODE src/foothold_planner/FootholdSelector.cpp selectSwingApexHeight -->

```cpp
double selectSwingApexHeight( const TerrainMap &                     terrain,
                              const std::optional<Eigen::Vector3d> & planted,
                              const Eigen::Vector3d &                foothold,
                              double                                 minimumSwingHeight,
                              double                                 maximumSwingHeight,
                              double                                 clearance,
                              double                                 footHeightOffset )
{


    // pseudo-code:
    // h_ap = computeSwingApexHeight( terrain, planted, foothold, h_min, h_max, d_c, delta )   if planted is known
    // h_ap = h_min                                                                           otherwise


    if ( !planted )
    {
        return minimumSwingHeight;
    }
    return computeSwingApexHeight( terrain, *planted, foothold, minimumSwingHeight, maximumSwingHeight, clearance, footHeightOffset );
}
```

## 6. Confidence order and outer ring of the foothold search

[alg:locomotion-solve-foothold-confidence-ring](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-solve-foothold-confidence-ring) · [`locomotion_reference::FootholdSelector::solveFoothold()`](../src/foothold_planner/FootholdSelector.cpp) · Exact · opt-in, defaults reproduce §2.

```text
admitted( p ) = existing admission of §2 and a_P( p )                         (§7)
I( p )        = computeSupportClass( provenance( p ), g_I )                   (§8)
best          = none
for p in { nominal } then disc cells |c - nominal| <= r_1:                     (existing order)
    if admitted( p ) and ( best is none or isPreferredCandidate( I( p ), J( p ), I( best ), J( best ) ) ):  best = p
r_2 = computeOuterSearchRadius( r_1, Delta r, rho )                            (§10)
if best is none and r_2 > r_1:
    for p in cells with isInOuterRing( p, nominal, r_1, r_2 ): same update   (§11)
result = best with z( best ) read at best.xy, or the existing fallback when best is none
```

With $g_P = g_I = 0$ every $a_P = 1$ and every $I = 0$, so $\prec$ reduces to the existing strict $J < J_{\mathrm{best}}$; with $\Delta r = 0$ or $\rho \le r_1$ no ring is searched. Ring queries are counted in the query diagnostics like disc queries.

## 7. Variance bound

<a id="iswithinvariancebound-pseudocode"></a>

[eq:locomotion-variance-admission](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:locomotion-variance-admission) · [`locomotion_reference::isWithinVarianceBound()`](../src/foothold_planner/FootholdSelector.cpp) · Exact.

$$
a_P = \begin{cases} [\,P \text{ finite} \wedge 0 \le P \le P_{\max}\,], & g_P \\ 1, & \text{otherwise} \end{cases}
$$

```text
a_P = P finite and 0 <= P <= P_max   if g_P      (missing P is not finite: excluded)
a_P = true                           otherwise
```

## 8. Support class

<a id="computesupportclass-pseudocode"></a>

[eq:locomotion-support-class](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:locomotion-support-class) · [`locomotion_reference::computeSupportClass()`](../src/foothold_planner/FootholdSelector.cpp) · Exact.

```text
I = 1   if g_I and the support is known to contain an inferred cell
I = 0   otherwise (all measured, unknown provenance ranked with measured, or g_I false)
```

## 9. Measured-first order

<a id="ispreferredcandidate-pseudocode"></a>

[eq:locomotion-preferred-candidate](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:locomotion-preferred-candidate) · [`locomotion_reference::isPreferredCandidate()`](../src/foothold_planner/FootholdSelector.cpp) · Exact.

```text
return I < I_best  or  ( I == I_best and J < J_best )      (ties keep the earlier candidate)
```

## 10. Outer ring radius

<a id="computeoutersearchradius-pseudocode"></a>

[eq:locomotion-outer-ring](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:locomotion-outer-ring) · [`locomotion_reference::computeOuterSearchRadius()`](../src/foothold_planner/FootholdSelector.cpp) · Exact.

```text
r_2 = min( r_1 + Delta r, rho )
```

## 11. Outer ring membership

<a id="isinouterring-pseudocode"></a>

[eq:locomotion-outer-ring](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#eq:locomotion-outer-ring) · [`locomotion_reference::isInOuterRing()`](../src/foothold_planner/FootholdSelector.cpp) · Exact.

```text
return r_1 < |c - n| <= r_2
```

The disc search calls the same test with $r_1 < 0$, so the disc is $\|c - n\| \le r_1$ plus the existing $10^{-9}$ m tolerance; the ring's inner radius is that tolerant disc radius, so no cell is scored twice.

## Sources

- F. Jenelten, T. Miki, A. E. Vijayan, M. Bjelonic, M. Hutter, "Perceptive Locomotion in Rough Terrain: Online Foothold Optimization," IEEE RA-L, 5(4), 2020. doi:10.1109/LRA.2020.3012462
- P. Fankhauser, M. Bloesch, M. Hutter, "Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization," IEEE RA-L, 3(4), 2018. doi:10.1109/LRA.2018.2849506
- C. Gehring et al., "Practice Makes Perfect: An Optimization-Based Approach to Controlling Agile Motions for a Quadruped Robot," IEEE Robotics & Automation Magazine, 23(1), 2016. doi:10.1109/MRA.2015.2505910
- [foothold_planner.md](../docs/foothold_planner.md), the component document with the derivations and hand-checked examples.

## Notes

- Candidate scoring is a local search on map cells, not the optimization of the cited work.

### Query diagnostics

Optional diagnostics count the height lookup used to score each candidate. They exclude the repeated winner lookup, normal and swing-apex samples. A missing query records a candidate without height. A fallback records a leg without a selected candidate. Strict containing-cell queries use the mask at that cell when available.
