# Design

Computes the nominal (Raibert) footholds, holds the terrain map, moves each foothold to the best nearby cell on the map, reads the terrain surface normal there and sizes the swing apex so the foot clears the terrain.

See [foothold_planner.md](../../../docs/foothold_planner.md) for the diagram, the contracts and the hand-worked verification.

## File Structure

```text
foothold_planner/
├── design.md
├── RaibertHeuristics.hpp     (src/foothold_planner/RaibertHeuristics.cpp)
├── TerrainMap.hpp            (src/foothold_planner/TerrainMap.cpp)
└── FootholdSelector.hpp      (src/foothold_planner/FootholdSelector.cpp)
```

## Topics

### Classes

- [`RaibertHeuristics`](#raibertheuristics): Computes the nominal foothold of every leg.
- [`TerrainMap`](#terrainmap): Stores an axis-aligned height map in the world frame and answers height queries.
- [`FootholdSelector`](#footholdselector): Moves a nominal foothold to the cheapest nearby map cell.

### Structures

- [`RaibertParameters`](#raibertparameters): Stores the hip offsets and the nominal height.
- [`FootholdSelectorParameters`](#footholdselectorparameters): Stores the search radius, the cost weights and the foot height offset.
- [`FootholdResult`](#footholdresult): Stores the chosen touchdown point and the terrain normal there.

### Functions

- [`computeFilteredBaseVelocity()`](#locomotion_referencecomputefilteredbasevelocity): Computes one step of the low-pass filter on the horizontal base velocity.
- [`computeSwingApexHeight()`](#locomotion_referencecomputeswingapexheight): Computes the swing apex height that keeps the foot above the terrain.

## Structures

### RaibertParameters

Stores the hip offsets and the nominal height of the Raibert heuristic.

**Declaration:** `struct RaibertParameters`

**File:** [RaibertHeuristics.hpp](RaibertHeuristics.hpp)

#### Properties

- `hipOffsets` (`std::array<Eigen::Vector2d, NUM_LEGS>`): $\mathbf h_i$, hip position of each leg relative to the body centre, body frame, m.
- `nominalHeight` (`double`): $h$, the body height the robot holds, m.

### FootholdSelectorParameters

Stores the tuning of the foothold search. The defaults are starting values for the Go2 on the rough course.

**Declaration:** `struct FootholdSelectorParameters`

**File:** [FootholdSelector.hpp](FootholdSelector.hpp)

#### Properties

- `searchRadius` (`double`): $r_s$, candidates lie within this distance of the nominal foothold, m. Default 0.10.
- `distanceWeight` (`double`): $w_d$, cost per m² of distance from the nominal foothold. Default 100.
- `stickinessWeight` (`double`): $w_s$, cost per m² of distance from the previous selection. Default 50.
- `edgeRadius` (`double`): $r_e$, neighbourhood used to detect step edges, m. Default 0.05.
- `edgeSpreadThreshold` (`double`): $\sigma_0$, height spread above which a candidate counts as near an edge, m. Default 0.015.
- `edgeWeight` (`double`): $w_e$, cost per m of spread above the threshold. Default 20.
- `traversabilityWeight` (`double`): $w_t$, cost per unit of $1 - \text{traversability}$. Default 1.
- `varianceWeight` (`double`): $w_v$, cost per m² of height variance. Default 100.
- `footHeightOffset` (`double`): $z_f$, added to the terrain height (the foot frame sits above the contact point), m. Default 0.

### FootholdResult

Stores the chosen touchdown point and the terrain surface normal there.

**Declaration:** `struct FootholdResult`

**File:** [FootholdSelector.hpp](FootholdSelector.hpp)

#### Properties

- `position` (`Eigen::Vector3d`): World x, y, z, m.
- `normal` (`Eigen::Vector3d`): $\boldsymbol\nu$, unit terrain surface normal at the touchdown point, world frame, $+z$ up; $+z$ when not from the map or when the normal is unknown.
- `isFromMap` (`bool`): False when the map had no data and the fallback height was used.
- `cost` (`double`): Score of the chosen candidate; 0 when not from the map.

## Classes

### RaibertHeuristics

Computes the nominal foothold of every leg from the commanded and measured velocities, in the body frame.

**Declaration:** `class RaibertHeuristics`

**Files:** [RaibertHeuristics.hpp](RaibertHeuristics.hpp), [RaibertHeuristics.cpp](../../../src/foothold_planner/RaibertHeuristics.cpp)

#### Constructors

- `RaibertHeuristics(const RaibertParameters & parameters)`: Stores the hip offsets (m, body frame) and the nominal body height (m).

#### Public Methods

- [`computeNominalFootholds(const Twist & targetTwist, const BaseState & state, double stanceDuration) const`](#raibertheuristicscomputenominalfootholds) → `std::array<Eigen::Vector3d, NUM_LEGS>`: Computes the body-frame nominal foothold of every leg.

#### Private Properties

- `parameters` (`RaibertParameters`): Hip offsets and nominal height.

### TerrainMap

Stores an axis-aligned height map in the world (odom) frame, with no ROS types. Cell $(i, j)$ has its centre at $\mathbf o + r\,(i, j)$, so the row index grows with $+x$ and the column index with $+y$. Unknown cells hold NaN in every layer. Converting grid_map's own index convention into this one is the caller's job ([`convertGridMapToTerrainMap`](../nodes/design.md#locomotion_referenceconvertgridmaptoterrainmap)).

**Declaration:** `class TerrainMap`

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

#### Constructors

- `TerrainMap()`: Builds an empty map; every query returns `std::nullopt`.
- `TerrainMap(const Eigen::Vector2d & origin, double resolution, const Eigen::MatrixXf & elevation, const Eigen::MatrixXf & variance, const Eigen::MatrixXf & traversability)`: Stores the centre of cell $(0, 0)$ (m), the cell size (m) and the layers; `variance` and `traversability` may be 0×0.

#### Public Methods

- `isEmpty() const` → `bool`: True when the elevation layer is empty.
- [`isInside(const Eigen::Vector2d & position) const`](#terrainmapisinside) → `bool`: Determines whether a position lies inside the map.
- [`computeElevation(const Eigen::Vector2d & position) const`](#terrainmapcomputeelevation) → `std::optional<double>`: Computes the terrain height at a position.
- [`getVariance(const Eigen::Vector2d & position) const`](#terrainmapgetvariance) → `std::optional<double>`: Gets the height variance of the cell containing a position.
- [`getTraversability(const Eigen::Vector2d & position) const`](#terrainmapgettraversability) → `std::optional<double>`: Gets the traversability of the cell containing a position.
- [`computeElevationSpread(const Eigen::Vector2d & position, double radius) const`](#terrainmapcomputeelevationspread) → `std::optional<double>`: Computes the height spread within a radius.
- [`computeMaximumElevationAlongSegment(const Eigen::Vector2d & start, const Eigen::Vector2d & end) const`](#terrainmapcomputemaximumelevationalongsegment) → `std::optional<double>`: Computes the highest terrain point along a segment.
- [`computeSurfaceNormal(const Eigen::Vector2d & position) const`](#terrainmapcomputesurfacenormal) → `std::optional<Eigen::Vector3d>`: Computes the unit terrain surface normal at a position.
- `getResolution() const` → `double`: Cell size, m.
- `getOrigin() const` → `Eigen::Vector2d`: Centre of cell $(0, 0)$, m.
- `getRows() const` → `int`: Number of rows (cells along $x$).
- `getColumns() const` → `int`: Number of columns (cells along $y$).

#### Private Properties

- `origin` (`Eigen::Vector2d`): $\mathbf o$, world position of the centre of cell $(0, 0)$, m.
- `resolution` (`double`): $r$, cell size, m.
- `elevation` (`Eigen::MatrixXf`): $z_{ij}$, terrain height, m, world z; NaN where unknown.
- `variance` (`Eigen::MatrixXf`): Height variance, m²; NaN where unknown; may be empty.
- `traversability` (`Eigen::MatrixXf`): Traversability in $[0, 1]$, 1 = easy; NaN where unknown; may be empty.

### FootholdSelector

Moves a nominal (Raibert) foothold to the best nearby spot on the terrain map and sets its height.

**Declaration:** `class FootholdSelector`

**Files:** [FootholdSelector.hpp](FootholdSelector.hpp), [FootholdSelector.cpp](../../../src/foothold_planner/FootholdSelector.cpp)

#### Constructors

- `explicit FootholdSelector(const FootholdSelectorParameters & parameters)`: Stores the search radius, the cost weights and the foot height offset.

#### Public Methods

- [`solveFoothold(const Eigen::Vector2d & nominal, const TerrainMap & terrain, const std::optional<Eigen::Vector2d> & previousSelection, double fallbackHeight) const`](#footholdselectorsolvefoothold) → `FootholdResult`: Computes the cheapest touchdown point near the nominal foothold.

#### Private Properties

- `parameters` (`FootholdSelectorParameters`): Search radius, cost weights and foot height offset.

## Functions

### RaibertHeuristics::computeNominalFootholds

Computes the nominal foothold of every leg: the hip, half a stance of commanded travel ahead, plus a correction on the velocity error.

**Files:** [RaibertHeuristics.hpp](RaibertHeuristics.hpp), [RaibertHeuristics.cpp](../../../src/foothold_planner/RaibertHeuristics.cpp)

**Declaration:**

```cpp
std::array<Eigen::Vector3d, NUM_LEGS> computeNominalFootholds( const Twist &     targetTwist,
                                                               const BaseState & state,
                                                               double            stanceDuration ) const;
```

#### Parameters

- `targetTwist` (`const Twist &`): Commanded twist, body frame; only its linear velocity $\mathbf v_{cmd}$ (m/s) is used.
- `state` (`const BaseState &`): Base state, world frame; its orientation $q$ and velocity $\mathbf v_w$ (m/s) are used.
- `stanceDuration` (`double`): Stance duration $T_{st}$, s.

#### Returns

- `std::array<Eigen::Vector3d, NUM_LEGS>`: $\mathbf p_i$, body-frame footholds, m, FL FR RL RR.

#### Mathematical Formulation

**Pendulum gain**

$$
k = \sqrt{\frac{h}{g}}
$$

**Body-frame velocity**

$$
\mathbf v = q^{-1}\,\mathbf v_w
$$

**Horizontal foothold**

$$
\mathbf p_{i,xy} = \mathbf h_i + \frac{T_{st}}{2}\,\mathbf v_{cmd,xy} + k\,\big(\mathbf v - \mathbf v_{cmd}\big)_{xy}
$$

**Foothold height**

$$
p_{i,z} = -h
$$

#### Mathematical Pseudocode

```text
k = sqrt( h / g )
v = inverse( q ) v_world
foreach leg i
    p_i = ( hip_i + ( T / 2 ) v_cmd.xy + k ( v - v_cmd ).xy,  -h )
return p
```

#### Assumptions and Limitations

- The gain uses the nominal height, not the measured one, so it stays steady over rough ground.
- The node passes the level heading orientation and the filtered velocity ([foothold_planner.md](../../../docs/foothold_planner.md#31-velocity-filter-and-heading-frame)), so "body frame" here means the heading frame.

### TerrainMap::isInside

Determines whether a position lies inside the map: within half a cell of the outermost cell centres.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
bool isInside( const Eigen::Vector2d & position ) const;
```

#### Parameters

- `position` (`const Eigen::Vector2d &`): World x, y, m.

#### Returns

- `bool`: True when the map is not empty and the position lies inside it.

#### Mathematical Formulation

**Continuous cell index**

$$
(u, v) = \frac{\mathbf p - \mathbf o}{r}
$$

**Inside test**

$$
-\tfrac12 \le u \le n_r - \tfrac12 \;\wedge\; -\tfrac12 \le v \le n_c - \tfrac12
$$

#### Mathematical Pseudocode

```text
( u, v ) = ( position - origin ) / resolution                 continuous cell index, cell centres at integers
inside   = -1/2 <= u <= rows - 1/2  and  -1/2 <= v <= cols - 1/2
```

### TerrainMap::computeElevation

Computes the terrain height at a position: bilinear interpolation of the four surrounding cell centres, or the nearest valid cell among the containing cell and its eight neighbours when one of the four is unknown.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
std::optional<double> computeElevation( const Eigen::Vector2d & position ) const;
```

#### Parameters

- `position` (`const Eigen::Vector2d &`): World x, y, m.

#### Returns

- `std::optional<double>`: Height, m, or `std::nullopt` when outside the map or no valid cell is near.

#### Mathematical Formulation

**Bilinear height**

$$
z(\mathbf p) = (1 - f_u)(1 - f_v)\,z_{ij} + f_u(1 - f_v)\,z_{i+1,j} + (1 - f_u)f_v\,z_{i,j+1} + f_u f_v\,z_{i+1,j+1}
$$

with $(u, v)$ clamped to the outermost cell centres, $(i, j)$ the lower corner of the surrounding 2×2 block and $(f_u, f_v)$ the fractions inside it. The fallback is in [foothold_planner.md](../../../docs/foothold_planner.md).

#### Algorithmic Pseudocode

```text
if position is not inside
    return nothing
( u, v ) = clamp( ( position - origin ) / resolution, 0, size - 1 )
( i, j ) = lower corner,  ( fu, fv ) = fractions
if the four heights are finite
    return bilinear( fu, fv )
return height of the nearest finite cell among round( u, v ) and its 8 neighbours, or nothing
```

### TerrainMap::getVariance

Gets the height variance of the cell containing a position.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
std::optional<double> getVariance( const Eigen::Vector2d & position ) const;
```

#### Parameters

- `position` (`const Eigen::Vector2d &`): World x, y, m.

#### Returns

- `std::optional<double>`: $\operatorname{variance}_{ij}$ at $(i, j) = \operatorname{round}((\mathbf p - \mathbf o) / r)$, m², or `std::nullopt` when outside, NaN, or the layer is missing.

#### Mathematical Pseudocode

```text
( i, j )  = round( ( position - origin ) / resolution )      the containing cell
variance  = variance_ij, or nothing when outside, NaN or the layer is missing
```

### TerrainMap::getTraversability

Gets the traversability of the cell containing a position, by the same lookup as `getVariance`.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
std::optional<double> getTraversability( const Eigen::Vector2d & position ) const;
```

#### Parameters

- `position` (`const Eigen::Vector2d &`): World x, y, m.

#### Returns

- `std::optional<double>`: Traversability in $[0, 1]$, or `std::nullopt` when outside, NaN, or the layer is missing.

#### Mathematical Pseudocode

```text
( i, j )        = round( ( position - origin ) / resolution )      the containing cell
traversability  = traversability_ij, or nothing when outside, NaN or the layer is missing
```

### TerrainMap::computeElevationSpread

Computes the height spread (maximum minus minimum of the valid cells) within a radius; it is large near step edges.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
std::optional<double> computeElevationSpread( const Eigen::Vector2d & position, double radius ) const;
```

#### Parameters

- `position` (`const Eigen::Vector2d &`): World x, y, m.
- `radius` (`double`): Neighbourhood radius, m.

#### Returns

- `std::optional<double>`: Spread, m, or `std::nullopt` when no valid cell lies within the radius.

#### Mathematical Formulation

**Neighbourhood**

$$
\mathcal C = \{(i, j) : \|\mathbf c_{ij} - \mathbf p\| \le \rho,\ z_{ij} \text{ finite}\} \cup \{\text{containing cell, if finite}\}
$$

**Spread**

$$
\sigma(\mathbf p) = \max_{\mathcal C} z_{ij} - \min_{\mathcal C} z_{ij}
$$

#### Mathematical Pseudocode

```text
cells  = { valid cells whose centre c has |c - position| <= radius }  plus the cell containing position
spread = max( z over cells ) - min( z over cells ), or nothing when cells is empty
```

### TerrainMap::computeMaximumElevationAlongSegment

Computes the highest valid terrain point along a straight horizontal segment, sampled at most half a cell apart.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
std::optional<double> computeMaximumElevationAlongSegment( const Eigen::Vector2d & start,
                                                            const Eigen::Vector2d & end ) const;
```

#### Parameters

- `start` (`const Eigen::Vector2d &`): Start of the segment, world x, y, m.
- `end` (`const Eigen::Vector2d &`): End of the segment, world x, y, m.

#### Returns

- `std::optional<double>`: Maximum height, m, or `std::nullopt` when no sample is valid.

#### Mathematical Pseudocode

```text
n = max( 1, ceil( | end - start | / ( resolution / 2 ) ) )
return max over k = 0 .. n of computeElevation( start + ( end - start ) k / n ), skipping unknown samples
```

#### Notes

- Not called by the nodes; kept for the terrain-aware swing.

### TerrainMap::computeSurfaceNormal

Computes the unit terrain surface normal at a position from central differences of `computeElevation` one cell to either side in $x$ and in $y$, falling back to a one-sided difference when a central sample is unknown.

**Files:** [TerrainMap.hpp](TerrainMap.hpp), [TerrainMap.cpp](../../../src/foothold_planner/TerrainMap.cpp)

**Declaration:**

```cpp
std::optional<Eigen::Vector3d> computeSurfaceNormal( const Eigen::Vector2d & position ) const;
```

#### Parameters

- `position` (`const Eigen::Vector2d &`): World x, y, m.

#### Returns

- `std::optional<Eigen::Vector3d>`: $\boldsymbol\nu$, unit normal, world frame, $+z$ up, or `std::nullopt` when the slope along $x$ or $y$ cannot be formed (outside the map, or unknown heights on both sides and at the centre).

#### Mathematical Formulation

**Surface normal** of the height field $z(x, y)$

$$
\boldsymbol\nu = \frac{\left(-\dfrac{\partial z}{\partial x},\ -\dfrac{\partial z}{\partial y},\ 1\right)}{\left\|\left(-\dfrac{\partial z}{\partial x},\ -\dfrac{\partial z}{\partial y},\ 1\right)\right\|}
$$

**Central difference** (one cell $r$ to either side)

$$
\frac{\partial z}{\partial x} \approx \frac{z(\mathbf p + r\,\mathbf e_x) - z(\mathbf p - r\,\mathbf e_x)}{2r}
$$

**One-sided difference** (when one of the two samples is unknown)

$$
\frac{\partial z}{\partial x} \approx \frac{z(\mathbf p + r\,\mathbf e_x) - z(\mathbf p)}{r} \quad\text{or}\quad \frac{z(\mathbf p) - z(\mathbf p - r\,\mathbf e_x)}{r}
$$

$\partial z / \partial y$ is the same with $\mathbf e_y$; $z(\cdot)$ is `computeElevation`.

#### Mathematical Pseudocode

```text
z_0   = computeElevation( position )
dz/dx = ( z( x + r ) - z( x - r ) ) / 2r                          central difference, one cell r to either side
      = ( z( x + r ) - z_0 ) / r  or  ( z_0 - z( x - r ) ) / r      one-sided when a central sample is unknown
dz/dy = the same along y
n     = normalize( -dz/dx, -dz/dy, 1 ), or nothing when the slope along x or y cannot be formed
```

#### Postconditions

- On a plane $z = a x + b y$ the bilinear heights are exact, so $\boldsymbol\nu = (-a, -b, 1) / \sqrt{a^2 + b^2 + 1}$.

### FootholdSelector::solveFoothold

Scores the nominal point and every map cell centre within the search radius, skips those with an unknown height, and returns the cheapest with the terrain normal there.

**Files:** [FootholdSelector.hpp](FootholdSelector.hpp), [FootholdSelector.cpp](../../../src/foothold_planner/FootholdSelector.cpp)

**Declaration:**

```cpp
FootholdResult solveFoothold( const Eigen::Vector2d &                 nominal,
                              const TerrainMap &                      terrain,
                              const std::optional<Eigen::Vector2d> & previousSelection,
                              double                                  fallbackHeight ) const;
```

#### Parameters

- `nominal` (`const Eigen::Vector2d &`): $\mathbf n$, Raibert foothold, world x, y, m.
- `terrain` (`const TerrainMap &`): Height map, world frame.
- `previousSelection` (`const std::optional<Eigen::Vector2d> &`): $\mathbf s$, last tick's selection for this leg, world x, y, m, or `std::nullopt` at lift-off.
- `fallbackHeight` (`double`): World z of the ground used when the map cannot answer, m; the offset is added to it.

#### Returns

- `FootholdResult`: The cheapest candidate with $z = z(\mathbf p^*) + z_f$, normal $\boldsymbol\nu(\mathbf p^*)$ ($+z$ when unknown) and `isFromMap` true, or $(\mathbf n, \text{fallbackHeight} + z_f)$ with normal $+z$, `isFromMap` false and cost 0 when no candidate has a known height.

#### Mathematical Formulation

**Candidates**

$$
\mathcal P = \{\mathbf n\} \cup \{\mathbf c_{ij} : \|\mathbf c_{ij} - \mathbf n\| \le r_s\}
$$

**Candidate cost**

$$
J(\mathbf p) = w_d\|\mathbf p - \mathbf n\|^2 + w_s\|\mathbf p - \mathbf s\|^2 + w_e\max\big(0, \sigma(\mathbf p) - \sigma_0\big) + w_t\big(1 - \tau(\mathbf p)\big) + w_v\,\operatorname{var}(\mathbf p)
$$

A term is dropped when its input ($\mathbf s$, $\sigma$, $\tau$, $\operatorname{var}$) is unknown.

**Selection**

$$
\mathbf p^* = \operatorname*{arg\,min}_{\mathbf p \in \mathcal P,\ z(\mathbf p) \text{ known}} J(\mathbf p)
$$

**Touchdown normal**

$$
\boldsymbol\nu^* = \boldsymbol\nu(\mathbf p^*)
$$

from [`TerrainMap::computeSurfaceNormal`](#terrainmapcomputesurfacenormal), or $+z$ when it is unknown.

#### Algorithmic Pseudocode

```text
best = nothing
foreach candidate p in [ nominal ] + cell centres within searchRadius of nominal
    if z( p ) is known and cost( p ) < best.cost
        best = p
if best is nothing
    return ( nominal, fallbackHeight + footHeightOffset ), normal +z, not from the map, cost 0
return ( best, z( best ) + footHeightOffset ), computeSurfaceNormal( best ) or +z, from the map, cost( best )
```

#### Postconditions

- Ties keep the earlier candidate, so the nominal point wins a tie.

### locomotion_reference::computeFilteredBaseVelocity

Computes one step of the first-order low-pass filter on the horizontal base velocity, the Raibert feedback term.

**Files:** [RaibertHeuristics.hpp](RaibertHeuristics.hpp), [RaibertHeuristics.cpp](../../../src/foothold_planner/RaibertHeuristics.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeFilteredBaseVelocity( const Eigen::Vector3d & filteredVelocity,
                                             const Eigen::Vector3d & baseVelocity,
                                             double                  period,
                                             double                  timeConstant );
```

#### Parameters

- `filteredVelocity` (`const Eigen::Vector3d &`): $\mathbf v_f$, the filtered velocity before this step, m/s, world frame.
- `baseVelocity` (`const Eigen::Vector3d &`): $\mathbf v$, the measured base velocity, m/s, world frame.
- `period` (`double`): $\Delta t$, time since the previous step, s.
- `timeConstant` (`double`): $\tau$, the filter time constant, s.

#### Returns

- `Eigen::Vector3d`: $\mathbf v_f^+$, m/s, world frame, with zero z.

#### Mathematical Formulation

**Horizontal velocity**

$$
\mathbf v_h = (v_x, v_y, 0)
$$

**Filter step**

$$
\mathbf v_f^+ = \mathbf v_f + \min\!\left(\frac{\Delta t}{\tau}, 1\right)(\mathbf v_h - \mathbf v_f)
$$

#### Mathematical Pseudocode

```text
v_h = ( v.x, v.y, 0 )
return v_f + min( dt / tau, 1 ) ( v_h - v_f )
```

### locomotion_reference::computeSwingApexHeight

Computes the smallest apex height at or above the minimum that keeps the swing curve above the terrain plus a clearance, clamped to the maximum.

**Files:** [FootholdSelector.hpp](FootholdSelector.hpp), [FootholdSelector.cpp](../../../src/foothold_planner/FootholdSelector.cpp)

**Declaration:**

```cpp
double computeSwingApexHeight( const TerrainMap &      terrain,
                               const Eigen::Vector3d & start,
                               const Eigen::Vector3d & end,
                               double                  minimumSwingHeight,
                               double                  maximumSwingHeight,
                               double                  clearance,
                               double                  footHeightOffset );
```

#### Parameters

- `terrain` (`const TerrainMap &`): Height map, world frame.
- `start` (`const Eigen::Vector3d &`): $\mathbf p_0$, lift-off foot position, world, m.
- `end` (`const Eigen::Vector3d &`): $\mathbf p_1$, touchdown foot position, world, m.
- `minimumSwingHeight` (`double`): $h_{min}$, nominal apex height, m.
- `maximumSwingHeight` (`double`): $h_{max}$, upper limit, m.
- `clearance` (`double`): $c$, required gap between foot and terrain at the apex, m.
- `footHeightOffset` (`double`): $z_f$, m.

#### Returns

- `double`: Apex height $h$, m; $\min(h_{min}, h_{max})$ on an empty map.

#### Mathematical Formulation

**Blend and bump**

$$
b(s) = 3s^2 - 2s^3
$$

$$
\beta(s) = 16\,s^2(1 - s)^2
$$

**Required height at a sample**

$$
h_k = \frac{T_k + z_f - \big(p_{0,z} + (p_{1,z} - p_{0,z})\,b(s_k)\big)}{\beta(s_k)} + c
$$

with $T_k$ the terrain height at $\mathbf p_{0,xy} + (\mathbf p_{1,xy} - \mathbf p_{0,xy})\,b(s_k)$ and $s_k$ evenly spaced in $[0.15, 0.85]$.

**Apex height**

$$
h = \min\!\Big(\max\big(h_{min}, \max_k h_k\big),\ h_{max}\Big)
$$

#### Algorithmic Pseudocode

```text
if terrain is empty
    return min( h_min, h_max )
n = clamp( ceil( 0.7 * 1.5 * | end.xy - start.xy | / ( resolution / 2 ) ) + 1, 15, 256 )
needed = h_min
foreach s_k evenly spaced in [ 0.15, 0.85 ], n samples
    if T_k is known
        needed = max( needed, h_k )
return min( needed, h_max )
```

#### Notes

- Implemented and tested but not called by the swing leg controller node, which uses the fixed `swing_height`.

## Notes

- Compiled into the `foothold_planner_core` static library; used by [`FootholdPlanner`](../nodes/design.md#footholdplanner).
- Constants local to `FootholdSelector.cpp`: `SEARCH_TOLERANCE` ($10^{-9}$ m of slack on the search radius), `FIRST_CHECKED_PROGRESS` and `LAST_CHECKED_PROGRESS` (0.15 and 0.85), `MINIMUM_APEX_SAMPLE_COUNT` and `MAXIMUM_APEX_SAMPLE_COUNT` (15 and 256).
