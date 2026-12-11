# TerrainMap

[`TerrainMap.hpp`](../include/locomotion_reference/foothold_planner/TerrainMap.hpp)

![Foothold Planner: Terrain-Aware Selection](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Foothold_Planner/subcomponents/Terrain_Aware_Selection/locomotion_reference_foothold_planner_terrain_aware_selection.svg)

## 1. Build an empty map

$$
\mathcal M = \varnothing
$$

- Inputs: none.
- Outputs: a map with no cells; every query returns nothing.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::TerrainMap -->

```cpp
TerrainMap::TerrainMap()
    : TerrainMap( Eigen::Vector2d::Zero(), 0.0, Eigen::MatrixXf(), Eigen::MatrixXf(), Eigen::MatrixXf() )
{


    // pseudo-code:
    // map = TerrainMap( origin 0, resolution 0, no elevation, no variance, no traversability )      every query answers nothing
}
```

The node holds an empty map until the first elevation map arrives and while the map is stale.

## 2. Build a map from its layers

$$
\mathbf c_{ij} = \mathbf o + r\,(i, j)
$$

- Inputs: $\mathbf o$ (m), world position of the centre of cell $(0, 0)$; $r$ (m), cell size; $z_{ij}$ (m), elevation; variance (m²) and traversability, either of which may be 0×0; NaN marks an unknown cell.
- Outputs: the map, with cell centres $\mathbf c_{ij}$, rows along $+x$ and columns along $+y$.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::TerrainMap#2 -->

```cpp
TerrainMap::TerrainMap( const Eigen::Vector2d & origin,
                        double                  resolution,
                        const Eigen::MatrixXf & elevation,
                        const Eigen::MatrixXf & variance,
                        const Eigen::MatrixXf & traversability )
{


    // pseudo-code:
    // map = ( origin, resolution, elevation, variance, traversability )


    this->origin         = origin;
    this->resolution     = resolution;
    this->elevation      = elevation;
    this->variance       = variance;
    this->traversability = traversability;
}
```

Converting grid_map's own index convention into this one is done by `convertGridMapToTerrainMap`.

## 3. Test whether the map is empty

$$
\text{empty} \iff n_r\,n_c = 0
$$

- Inputs: the elevation layer, $n_r \times n_c$.
- Outputs: true when it has no cells.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::isEmpty -->

```cpp
bool TerrainMap::isEmpty() const
{


    // pseudo-code:
    // empty = no elevation cells


    return elevation.size() == 0;
}
```

Every other query checks this first, directly or through `isInside`.

## 4. Test whether a position is inside the map

$$
(u, v) = \frac{\mathbf p - \mathbf o}{r}
$$

$$
\text{inside} \iff -\tfrac12 \le u \le n_r - \tfrac12 \;\wedge\; -\tfrac12 \le v \le n_c - \tfrac12
$$

- Inputs: $\mathbf p$ (m), world $x, y$.
- Outputs: true when $\mathbf p$ lies within half a cell of the outermost cell centres.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::isInside -->

```cpp
bool TerrainMap::isInside( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // ( u, v ) = ( position - origin ) / resolution                 continuous cell index, cell centres at integers
    // inside   = -1/2 <= u <= rows - 1/2  and  -1/2 <= v <= cols - 1/2


    if ( isEmpty() )
    {
        return false;
    }


    const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
    const double colCoordinate = ( position.y() - origin.y() ) / resolution;


    return rowCoordinate >= -0.5 && rowCoordinate <= getRows() - 0.5
        && colCoordinate >= -0.5 && colCoordinate <= getColumns() - 0.5;
}
```

$(u, v)$ is the continuous cell index, with cell centres at the integers.

## 5. Interpolate the terrain height

<a id="computeelevation-pseudocode"></a>

[alg:locomotion-compute-elevation](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-compute-elevation) · [`foothold_terrain_queries` / `h`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeelevation) · [`locomotion_reference::TerrainMap::computeElevation()`](../src/foothold_planner/TerrainMap.cpp#L87) · Exact · terrain query.


$$
z(\mathbf p) = (1 - f_u)(1 - f_v)\,z_{ij} + f_u(1 - f_v)\,z_{i+1,j} + (1 - f_u)f_v\,z_{i,j+1} + f_u f_v\,z_{i+1,j+1}
$$

- Inputs: $\mathbf p$ (m), world $x, y$; $(i, j)$, the lower corner of the 2×2 block of cell centres around the clamped $(u, v)$; $(f_u, f_v)$, the fractions inside it.
- Outputs: $z(\mathbf p)$ (m), or nothing when outside the map or no valid cell is near.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeElevation -->

```cpp
std::optional<double> TerrainMap::computeElevation( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // ( u, v )   = ( position - origin ) / resolution, clamped to the outermost cell centres
    // ( i, j )   = lower corner of the 2 x 2 block of cell centres around ( u, v ), ( fu, fv ) = fractions inside it
    // if all four heights are valid:
    //     z = ( 1 - fu )( 1 - fv ) z_ij + fu ( 1 - fv ) z_i+1,j + ( 1 - fu ) fv z_i,j+1 + fu fv z_i+1,j+1
    // else:
    //     z = height of the nearest valid cell among the containing cell and its 8 neighbours


    if ( !isInside( position ) )
    {
        return std::nullopt;
    }


    const int    rows          = getRows();
    const int    cols          = getColumns();
    const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
    const double colCoordinate = ( position.y() - origin.y() ) / resolution;


    // bilinear interpolation; positions in the half cell beyond the outermost centres take the edge value
    const double clampedRow    = std::clamp( rowCoordinate, 0.0, static_cast<double>( rows - 1 ) );
    const double clampedCol    = std::clamp( colCoordinate, 0.0, static_cast<double>( cols - 1 ) );
    const int    lowerRow      = std::min( static_cast<int>( std::floor( clampedRow ) ), std::max( rows - 2, 0 ) );
    const int    lowerCol      = std::min( static_cast<int>( std::floor( clampedCol ) ), std::max( cols - 2, 0 ) );
    const int    upperRow      = std::min( lowerRow + 1, rows - 1 );
    const int    upperCol      = std::min( lowerCol + 1, cols - 1 );
    const double rowFraction   = clampedRow - lowerRow;
    const double colFraction   = clampedCol - lowerCol;

    const double heightLowerLower = elevation( lowerRow, lowerCol );
    const double heightUpperLower = elevation( upperRow, lowerCol );
    const double heightLowerUpper = elevation( lowerRow, upperCol );
    const double heightUpperUpper = elevation( upperRow, upperCol );

    if ( std::isfinite( heightLowerLower ) && std::isfinite( heightUpperLower )
        && std::isfinite( heightLowerUpper ) && std::isfinite( heightUpperUpper ) )
    {
        return ( 1.0 - rowFraction ) * ( 1.0 - colFraction ) * heightLowerLower
             + rowFraction           * ( 1.0 - colFraction ) * heightUpperLower
             + ( 1.0 - rowFraction ) * colFraction           * heightLowerUpper
             + rowFraction           * colFraction           * heightUpperUpper;
    }


    // some neighbours unknown: nearest valid cell within one cell of the containing cell
    const int containingRow = std::clamp( static_cast<int>( std::lround( rowCoordinate ) ), 0, rows - 1 );
    const int containingCol = std::clamp( static_cast<int>( std::lround( colCoordinate ) ), 0, cols - 1 );

    std::optional<double> nearestHeight;
    double                nearestSquaredDistance = 0.0;

    for ( int i = std::max( containingRow - 1, 0 ); i <= std::min( containingRow + 1, rows - 1 ); ++i )
    {
        for ( int j = std::max( containingCol - 1, 0 ); j <= std::min( containingCol + 1, cols - 1 ); ++j )
        {
            const double height = elevation( i, j );

            if ( !std::isfinite( height ) )
            {
                continue;
            }

            const Eigen::Vector2d cellCentre      = origin + resolution * Eigen::Vector2d( i, j );
            const double          squaredDistance = ( cellCentre - position ).squaredNorm();

            if ( !nearestHeight || squaredDistance < nearestSquaredDistance )
            {
                nearestHeight          = height;
                nearestSquaredDistance = squaredDistance;
            }
        }
    }


    return nearestHeight;
}
```

When any of the four heights is NaN, the height of the nearest valid cell among the containing cell and its eight neighbours is returned instead.

## 6. Look up the height variance

<a id="getvariance-pseudocode"></a>

[alg:locomotion-get-variance](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-get-variance) · [`foothold_terrain_queries` / `v`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getvariance) · [`locomotion_reference::TerrainMap::getVariance()`](../src/foothold_planner/TerrainMap.cpp#L198) · Exact · terrain query.


$$
\sigma_z^2(\mathbf p) = \operatorname{var}_{ij}
$$

$$
(i, j) = \operatorname{round}(u, v)
$$

- Inputs: $\mathbf p$ (m), world $x, y$.
- Outputs: $\sigma_z^2$ (m²) of the containing cell, or nothing when outside, NaN or the layer is missing.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::getVariance -->

```cpp
std::optional<double> TerrainMap::getVariance( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // ( i, j )  = round( ( position - origin ) / resolution )      the containing cell
    // variance  = variance_ij, or nothing when outside, NaN or the layer is missing


    if ( !isInside( position ) || variance.rows() != elevation.rows() || variance.cols() != elevation.cols() )
    {
        return std::nullopt;
    }


    const int    containingRow = std::clamp( static_cast<int>( std::lround( ( position.x() - origin.x() ) / resolution ) ), 0, getRows() - 1 );
    const int    containingCol = std::clamp( static_cast<int>( std::lround( ( position.y() - origin.y() ) / resolution ) ), 0, getColumns() - 1 );
    const double value         = variance( containingRow, containingCol );


    return std::isfinite( value ) ? std::optional<double>( value ) : std::nullopt;
}
```

A missing layer is one whose size differs from the elevation layer's, including 0×0.

## 7. Look up the traversability

<a id="gettraversability-pseudocode"></a>

[alg:locomotion-get-traversability](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-get-traversability) · [`foothold_terrain_queries` / `t`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-gettraversability) · [`locomotion_reference::TerrainMap::getTraversability()`](../src/foothold_planner/TerrainMap.cpp#L224) · Exact · terrain query.


$$
\tau(\mathbf p) = \tau_{ij}
$$

$$
(i, j) = \operatorname{round}(u, v)
$$

- Inputs: $\mathbf p$ (m), world $x, y$.
- Outputs: $\tau \in [0, 1]$ of the containing cell, 1 = easy, or nothing when outside, NaN or the layer is missing.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::getTraversability -->

```cpp
std::optional<double> TerrainMap::getTraversability( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // ( i, j )        = round( ( position - origin ) / resolution )      the containing cell
    // traversability  = traversability_ij, or nothing when outside, NaN or the layer is missing


    if ( !isInside( position ) || traversability.rows() != elevation.rows() || traversability.cols() != elevation.cols() )
    {
        return std::nullopt;
    }


    const int    containingRow = std::clamp( static_cast<int>( std::lround( ( position.x() - origin.x() ) / resolution ) ), 0, getRows() - 1 );
    const int    containingCol = std::clamp( static_cast<int>( std::lround( ( position.y() - origin.y() ) / resolution ) ), 0, getColumns() - 1 );
    const double value         = traversability( containingRow, containingCol );


    return std::isfinite( value ) ? std::optional<double>( value ) : std::nullopt;
}
```

The same containing-cell lookup as block 6.

## 8. Measure the height spread around a position

$$
\sigma(\mathbf p) = \max_{\mathcal C} z_{ij} - \min_{\mathcal C} z_{ij}
$$

- Inputs: $\mathbf p$ (m), world $x, y$; $\rho$ (m), radius; $\mathcal C$, the valid cells with $\|\mathbf c_{ij} - \mathbf p\| \le \rho$, plus the containing cell.
- Outputs: $\sigma$ (m), large near step edges, or nothing when $\mathcal C$ is empty.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeElevationSpread -->

```cpp
std::optional<double> TerrainMap::computeElevationSpread( const Eigen::Vector2d & position, double radius ) const
{


    // pseudo-code:
    // cells  = { valid cells whose centre c has |c - position| <= radius }  plus the cell containing position
    // spread = max( z over cells ) - min( z over cells ), or nothing when cells is empty


    if ( isEmpty() )
    {
        return std::nullopt;
    }


    const int rows = getRows();
    const int cols = getColumns();

    double minimumHeight = 0.0;
    double maximumHeight = 0.0;
    bool   hasValidCell  = false;


    // the containing cell counts even when the radius is smaller than half a cell
    if ( isInside( position ) )
    {
        const int    containingRow = std::clamp( static_cast<int>( std::lround( ( position.x() - origin.x() ) / resolution ) ), 0, rows - 1 );
        const int    containingCol = std::clamp( static_cast<int>( std::lround( ( position.y() - origin.y() ) / resolution ) ), 0, cols - 1 );
        const double height        = elevation( containingRow, containingCol );

        if ( std::isfinite( height ) )
        {
            minimumHeight = height;
            maximumHeight = height;
            hasValidCell  = true;
        }
    }


    // index box around the disc, clamped to the map before converting to int
    const double radiusInCells = radius / resolution;
    const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
    const double colCoordinate = ( position.y() - origin.y() ) / resolution;
    const int    rowMinimum    = static_cast<int>( std::clamp( std::ceil( rowCoordinate - radiusInCells - TOLERANCE ), 0.0, static_cast<double>( rows ) ) );
    const int    rowMaximum    = static_cast<int>( std::clamp( std::floor( rowCoordinate + radiusInCells + TOLERANCE ), -1.0, static_cast<double>( rows - 1 ) ) );
    const int    colMinimum    = static_cast<int>( std::clamp( std::ceil( colCoordinate - radiusInCells - TOLERANCE ), 0.0, static_cast<double>( cols ) ) );
    const int    colMaximum    = static_cast<int>( std::clamp( std::floor( colCoordinate + radiusInCells + TOLERANCE ), -1.0, static_cast<double>( cols - 1 ) ) );
    const double squaredRadius = ( radius + TOLERANCE ) * ( radius + TOLERANCE );

    for ( int i = rowMinimum; i <= rowMaximum; ++i )
    {
        for ( int j = colMinimum; j <= colMaximum; ++j )
        {
            const double height = elevation( i, j );

            if ( !std::isfinite( height ) )
            {
                continue;
            }

            const Eigen::Vector2d cellCentre = origin + resolution * Eigen::Vector2d( i, j );

            if ( ( cellCentre - position ).squaredNorm() > squaredRadius )
            {
                continue;
            }

            minimumHeight = hasValidCell ? std::min( minimumHeight, height ) : height;
            maximumHeight = hasValidCell ? std::max( maximumHeight, height ) : height;
            hasValidCell  = true;
        }
    }


    return hasValidCell ? std::optional<double>( maximumHeight - minimumHeight ) : std::nullopt;
}
```

The containing cell counts even when $\rho$ is smaller than half a cell, so a small radius still sees the cell under the foot.

## 9. Find the highest terrain point along a segment

$$
z_{max} = \max_{k = 0..n} z\!\left(\mathbf a + (\mathbf b - \mathbf a)\,\frac{k}{n}\right)
$$

$$
n = \max\!\left(1, \left\lceil \frac{2\,\|\mathbf b - \mathbf a\|}{r} \right\rceil\right)
$$

- Inputs: $\mathbf a$, $\mathbf b$ (m), start and end, world $x, y$.
- Outputs: $z_{max}$ (m), skipping unknown samples, or nothing when no sample is known.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeMaximumElevationAlongSegment -->

```cpp
std::optional<double> TerrainMap::computeMaximumElevationAlongSegment( const Eigen::Vector2d & start,
                                                                        const Eigen::Vector2d & end ) const
{


    // pseudo-code:
    // n       = max( 1, ceil( |end - start| / ( resolution / 2 ) ) )     samples at most half a cell apart
    // p_k     = start + ( end - start ) k / n,  k = 0 .. n              both ends included
    // maximum = max over k of computeElevation( p_k ), skipping unknown samples


    if ( isEmpty() )
    {
        return std::nullopt;
    }


    const double segmentLength = ( end - start ).norm();
    const int    intervalCount = std::max( 1, static_cast<int>( std::ceil( segmentLength / ( 0.5 * resolution ) ) ) );

    std::optional<double> maximumHeight;

    for ( int k = 0; k <= intervalCount; ++k )
    {
        const Eigen::Vector2d       sample = start + ( end - start ) * ( static_cast<double>( k ) / intervalCount );
        const std::optional<double> height = computeElevation( sample );

        if ( height && ( !maximumHeight || *height > *maximumHeight ) )
        {
            maximumHeight = height;
        }
    }


    return maximumHeight;
}
```

The samples are at most half a cell apart, both ends included; the nodes do not call it.

## 10. Estimate the terrain surface normal

<a id="computesurfacenormal-pseudocode"></a>

[alg:locomotion-compute-surface-normal](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-compute-surface-normal) · [`foothold_terrain_queries` / `n`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computesurfacenormal) · [`locomotion_reference::TerrainMap::computeSurfaceNormal()`](../src/foothold_planner/TerrainMap.cpp#L366) · Exact · terrain query.


**Analytical (continuous).**

$$
\boldsymbol\nu(\mathbf p) = \frac{\left(-\dfrac{\partial z}{\partial x},\ -\dfrac{\partial z}{\partial y},\ 1\right)}{\left\|\left(-\dfrac{\partial z}{\partial x},\ -\dfrac{\partial z}{\partial y},\ 1\right)\right\|}
$$

**Discrete (as computed, central differences of $z(\mathbf p)$ one cell to either side).**

$$
\frac{\partial z}{\partial x} \approx \frac{z(\mathbf p + r\,\mathbf e_x) - z(\mathbf p - r\,\mathbf e_x)}{2r}
$$

When one of the two samples is unknown, the one-sided difference to the centre height is used instead:

$$
\frac{\partial z}{\partial x} \approx \frac{z(\mathbf p + r\,\mathbf e_x) - z(\mathbf p)}{r} \quad\text{or}\quad \frac{z(\mathbf p) - z(\mathbf p - r\,\mathbf e_x)}{r}
$$

$\partial z / \partial y$ is the same with $\mathbf e_y$.

- Inputs: $\mathbf p$ (m), world $x, y$; $r$ (m), cell size; $z(\cdot)$ (m), the interpolated height of block 5.
- Outputs: $\boldsymbol\nu$, unit terrain surface normal, world frame, $+z$ up, or nothing when the slope along $x$ or $y$ cannot be formed.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeSurfaceNormal -->

```cpp
std::optional<Eigen::Vector3d> TerrainMap::computeSurfaceNormal( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // z_0   = computeElevation( position )
    // dz/dx = ( z( x + r ) - z( x - r ) ) / 2r                          central difference, one cell r to either side
    //       = ( z( x + r ) - z_0 ) / r  or  ( z_0 - z( x - r ) ) / r      one-sided when a central sample is unknown
    // dz/dy = the same along y
    // n     = normalize( -dz/dx, -dz/dy, 1 ), or nothing when the slope along x or y cannot be formed


    const std::optional<double> centreHeight = computeElevation( position );


    // slope along one axis; nothing when neither the central nor a one-sided difference can be formed
    auto computeSlope = [ & ]( const Eigen::Vector2d & step ) -> std::optional<double>
    {
        const std::optional<double> forwardHeight  = computeElevation( position + step );
        const std::optional<double> backwardHeight = computeElevation( position - step );

        if ( forwardHeight && backwardHeight )
        {
            return ( *forwardHeight - *backwardHeight ) / ( 2.0 * resolution );
        }

        if ( forwardHeight && centreHeight )
        {
            return ( *forwardHeight - *centreHeight ) / resolution;
        }

        if ( backwardHeight && centreHeight )
        {
            return ( *centreHeight - *backwardHeight ) / resolution;
        }

        return std::nullopt;
    };


    const std::optional<double> slopeX = computeSlope( Eigen::Vector2d( resolution, 0.0 ) );
    const std::optional<double> slopeY = computeSlope( Eigen::Vector2d( 0.0, resolution ) );

    if ( !slopeX || !slopeY )
    {
        return std::nullopt;
    }


    return Eigen::Vector3d( -*slopeX, -*slopeY, 1.0 ).normalized();
}
```

The bilinear heights reproduce a plane exactly, so on $z = a x + b y$ the result is $(-a, -b, 1) / \sqrt{a^2 + b^2 + 1}$; the foothold selector reads it at the chosen touchdown point.

## 11. Get the cell size

$$
r
$$

- Inputs: none.
- Outputs: $r$ (m).

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::getResolution -->

```cpp
double TerrainMap::getResolution() const
{


    // pseudo-code:
    // resolution


    return resolution;
}
```

Used by `computeSwingApexHeight` to space its samples.

## 12. Get the origin

$$
\mathbf o
$$

- Inputs: none.
- Outputs: $\mathbf o$ (m), world position of the centre of cell $(0, 0)$.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::getOrigin -->

```cpp
Eigen::Vector2d TerrainMap::getOrigin() const
{


    // pseudo-code:
    // origin


    return origin;
}
```

Used by the selector to enumerate cell centres around a nominal foothold.

## 13. Get the number of rows

$$
n_r
$$

- Inputs: none.
- Outputs: $n_r$, cells along world $x$.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::getRows -->

```cpp
int TerrainMap::getRows() const
{


    // pseudo-code:
    // rows = rows of the elevation layer


    return static_cast<int>( elevation.rows() );
}
```

Read from the elevation layer.

## 14. Get the number of columns

$$
n_c
$$

- Inputs: none.
- Outputs: $n_c$, cells along world $y$.

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::getColumns -->

```cpp
int TerrainMap::getColumns() const
{


    // pseudo-code:
    // columns = columns of the elevation layer


    return static_cast<int>( elevation.cols() );
}
```

Read from the elevation layer.

## Sources

- P. Fankhauser, M. Bloesch, M. Hutter, "Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization," IEEE RA-L, 3(4), 2018. doi:10.1109/LRA.2018.2849506
- [foothold_planner.md](../docs/foothold_planner.md), the component document with the derivations and hand-checked examples.

## Notes

- `TOLERANCE` ($10^{-9}$) is slack on distance and index comparisons, so cell centres exactly on a radius are kept.

<a id="getrawelevation-pseudocode"></a>

## Get raw elevation

Use the same containing-cell convention as `getTraversability`.

```text
if position is outside the map: return no height
( i, j ) = round( ( position - origin ) / resolution ), clamped to the map
return elevation[ i, j ] if finite, otherwise return no height
```
