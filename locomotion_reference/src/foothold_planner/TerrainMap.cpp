/**
This class holds the terrain height map that the foothold selector and the swing height planner query

It takes in a regular grid of heights (plus optional variance and traversability layers) and answers
height, roughness and clearance questions at arbitrary world positions
*/

#include "locomotion_reference/foothold_planner/TerrainMap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>


namespace locomotion_reference
{

    /// Slack on distance and index comparisons, so cell centres lying exactly on a radius are not lost to rounding.
    constexpr double TOLERANCE = 1e-9;


    TerrainMap::TerrainMap()
        : TerrainMap( Eigen::Vector2d::Zero(), 0.0, Eigen::MatrixXf(), Eigen::MatrixXf(), Eigen::MatrixXf() )
    {


        // pseudo-code:
        // map = TerrainMap( origin 0, resolution 0, no elevation, no variance, no traversability )      every query answers nothing
    }


    TerrainMap::TerrainMap( const Eigen::Vector2d & origin,
                            double                  resolution,
                            const Eigen::MatrixXf & elevation,
                            const Eigen::MatrixXf & variance,
                            const Eigen::MatrixXf & traversability,
                            const Eigen::MatrixXf & inferred )
    {


        // pseudo-code:
        // map = ( origin, resolution, elevation, variance, traversability )


        this->origin         = origin;
        this->resolution     = resolution;
        this->elevation      = elevation;
        this->variance       = variance;
        this->traversability = traversability;
        this->inferred       = inferred;
    }


    bool TerrainMap::isEmpty() const
    {


        // pseudo-code:
        // empty = no elevation cells


        return elevation.size() == 0;
    }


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


    Eigen::Vector4d computeBilinearWeights( double rowFraction, double colFraction )
    {


        // Reference: eq:locomotion-bilinear-weights
        // Companion: ../../pseudocode/TerrainMap.md#computebilinearweights-pseudocode
        // pseudo-code:
        // w = ( (1-fu)(1-fv), fu(1-fv), (1-fu)fv, fu fv )


        return Eigen::Vector4d( ( 1.0 - rowFraction ) * ( 1.0 - colFraction ), rowFraction * ( 1.0 - colFraction ),
                                ( 1.0 - rowFraction ) * colFraction, rowFraction * colFraction );
    }


    std::optional<double> computeSupportVariance( const Eigen::VectorXd & weights, const Eigen::VectorXd & variances )
    {


        // Reference: eq:locomotion-support-variance
        // Companion: ../../pseudocode/TerrainMap.md#computesupportvariance-pseudocode
        // pseudo-code:
        // nothing if any P_k with w_k > 0 is missing;  else P = sum_k w_k P_k


        double variance = 0.0;
        for ( Eigen::Index k = 0; k < weights.size(); ++k )
        {
            if ( weights( k ) <= 0.0 ) continue;
            if ( !std::isfinite( variances( k ) ) ) return std::nullopt;
            variance += weights( k ) * variances( k );
        }


        return variance;
    }


    std::optional<double> computeSupportTraversability( const Eigen::VectorXd & weights, const Eigen::VectorXd & traversabilities )
    {


        // Reference: eq:locomotion-support-traversability
        // Companion: ../../pseudocode/TerrainMap.md#computesupporttraversability-pseudocode
        // pseudo-code:
        // nothing if any tau_k with w_k > 0 is missing;  else tau = min over w_k > 0 of tau_k


        std::optional<double> traversability;
        for ( Eigen::Index k = 0; k < weights.size(); ++k )
        {
            if ( weights( k ) <= 0.0 ) continue;
            if ( !std::isfinite( traversabilities( k ) ) ) return std::nullopt;
            traversability = traversability ? std::min( *traversability, traversabilities( k ) ) : traversabilities( k );
        }


        return traversability;
    }


    std::optional<double> TerrainMap::computeElevation( const Eigen::Vector2d & position ) const
    {


        // Reference: alg:locomotion-compute-elevation
        // Companion: ../../pseudocode/TerrainMap.md#computeelevation-pseudocode
        // pseudo-code:
        // z = queryTerrainEstimate( position ).height        (one support rule for height, variance and traversability)


        return queryTerrainEstimate( position ).height;
    }


    TerrainEstimate TerrainMap::queryTerrainEstimate( const Eigen::Vector2d & position ) const
    {


        // Reference: alg:locomotion-query-terrain-estimate
        // Companion: ../../pseudocode/TerrainMap.md#queryterrainestimate-pseudocode
        // pseudo-code:
        // ( u, v )   = ( position - origin ) / resolution, clamped to the outermost cell centres
        // ( i, j )   = lower corner of the 2 x 2 block of cell centres around ( u, v ), ( fu, fv ) = fractions inside it
        // if all four heights are valid:  S = the block, w = computeBilinearWeights( fu, fv ), provenance interpolated
        // else:  S = { nearest valid cell among the containing cell and its 8 neighbours }, w = ( 1 ), provenance nearest_cell
        //        (none: return an empty estimate)
        // z = sum_k w_k z_k;  P = computeSupportVariance( w, P_S );  tau = computeSupportTraversability( w, tau_S )
        // (a missing variance or traversability layer gives no P or tau)
        // diagnostic provenance: any inferred cell with positive weight -> inferred;
        // all positive-weight cells explicitly measured -> measured; otherwise unknown


        TerrainEstimate estimate;

        if ( !isInside( position ) )
        {
            return estimate;
        }


        const int    rows          = getRows();
        const int    cols          = getColumns();
        const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
        const double colCoordinate = ( position.y() - origin.y() ) / resolution;


        // the support: the bilinear block (positions in the half cell beyond the outermost centres take the edge value)
        const double clampedRow  = std::clamp( rowCoordinate, 0.0, static_cast<double>( rows - 1 ) );
        const double clampedCol  = std::clamp( colCoordinate, 0.0, static_cast<double>( cols - 1 ) );
        const int    lowerRow    = std::min( static_cast<int>( std::floor( clampedRow ) ), std::max( rows - 2, 0 ) );
        const int    lowerCol    = std::min( static_cast<int>( std::floor( clampedCol ) ), std::max( cols - 2, 0 ) );
        const int    upperRow    = std::min( lowerRow + 1, rows - 1 );
        const int    upperCol    = std::min( lowerCol + 1, cols - 1 );

        std::vector<Eigen::Vector2i> support = { { lowerRow, lowerCol }, { upperRow, lowerCol }, { lowerRow, upperCol }, { upperRow, upperCol } };
        Eigen::VectorXd              weights = computeBilinearWeights( clampedRow - lowerRow, clampedCol - lowerCol );

        bool isBlockValid = true;
        for ( const Eigen::Vector2i & cell : support )
        {
            isBlockValid = isBlockValid && std::isfinite( elevation( cell( 0 ), cell( 1 ) ) );
        }

        if ( isBlockValid )
        {
            estimate.provenance = TerrainProvenance::interpolated;
        }
        else
        {

            // some neighbours unknown: nearest valid cell within one cell of the containing cell
            const int containingRow = std::clamp( static_cast<int>( std::lround( rowCoordinate ) ), 0, rows - 1 );
            const int containingCol = std::clamp( static_cast<int>( std::lround( colCoordinate ) ), 0, cols - 1 );

            std::optional<Eigen::Vector2i> nearestCell;
            double                         nearestSquaredDistance = 0.0;

            for ( int i = std::max( containingRow - 1, 0 ); i <= std::min( containingRow + 1, rows - 1 ); ++i )
            {
                for ( int j = std::max( containingCol - 1, 0 ); j <= std::min( containingCol + 1, cols - 1 ); ++j )
                {
                    if ( !std::isfinite( elevation( i, j ) ) )
                    {
                        continue;
                    }

                    const Eigen::Vector2d cellCentre      = origin + resolution * Eigen::Vector2d( i, j );
                    const double          squaredDistance = ( cellCentre - position ).squaredNorm();

                    if ( !nearestCell || squaredDistance < nearestSquaredDistance )
                    {
                        nearestCell            = Eigen::Vector2i( i, j );
                        nearestSquaredDistance = squaredDistance;
                    }
                }
            }

            if ( !nearestCell )
            {
                return estimate;
            }

            support             = { *nearestCell };
            weights             = Eigen::VectorXd::Ones( 1 );
            estimate.provenance = TerrainProvenance::nearest_cell;
        }


        // the three values on the same support
        const Eigen::Index n = static_cast<Eigen::Index>( support.size() );
        const float        nan = std::numeric_limits<float>::quiet_NaN();
        const bool         hasVariance       = variance.rows() == elevation.rows() && variance.cols() == elevation.cols();
        const bool         hasTraversability = traversability.rows() == elevation.rows() && traversability.cols() == elevation.cols();
        const bool         hasInferenceMask = inferred.rows() == elevation.rows() && inferred.cols() == elevation.cols();
        Eigen::VectorXd    heights( n ), variances( n ), traversabilities( n );
        bool               hasInferredSupport = false;
        bool               isSupportClassified = hasInferenceMask;

        for ( Eigen::Index k = 0; k < n; ++k )
        {
            const int i = support[ k ]( 0 );
            const int j = support[ k ]( 1 );
            heights( k )          = elevation( i, j );
            variances( k )        = hasVariance       ? variance( i, j )       : nan;
            traversabilities( k ) = hasTraversability ? traversability( i, j ) : nan;
            if ( hasInferenceMask && weights( k ) > 0.0 )
            {
                hasInferredSupport = hasInferredSupport || inferred( i, j ) == 1.0f;
                isSupportClassified = isSupportClassified && ( inferred( i, j ) == 0.0f || inferred( i, j ) == 1.0f );
            }
        }

        estimate.height         = weights.dot( heights );
        estimate.variance       = computeSupportVariance( weights, variances );
        estimate.traversability = computeSupportTraversability( weights, traversabilities );
        if ( hasInferredSupport || isSupportClassified )
        {
            estimate.hasInferredSupport = hasInferredSupport;
        }


        return estimate;
    }


    std::optional<double> TerrainMap::getRawElevation( const Eigen::Vector2d & position, std::optional<bool> * hasInferredSupport ) const
    {


        // Companion: ../../pseudocode/TerrainMap.md#getrawelevation-pseudocode
        // pseudo-code:
        // ( i, j ) = round( ( position - origin ) / resolution ), clamped to the map
        // return elevation_ij if position is inside the map and elevation_ij is finite
        // optionally report explicit measured/inferred provenance at the same cell


        if ( hasInferredSupport )
        {
            hasInferredSupport->reset();
        }
        if ( !isInside( position ) )
        {
            return std::nullopt;
        }


        const int    containingRow = std::clamp( static_cast<int>( std::lround( ( position.x() - origin.x() ) / resolution ) ), 0, getRows() - 1 );
        const int    containingCol = std::clamp( static_cast<int>( std::lround( ( position.y() - origin.y() ) / resolution ) ), 0, getColumns() - 1 );
        const double value         = elevation( containingRow, containingCol );

        if ( hasInferredSupport && std::isfinite( value ) &&
             inferred.rows() == elevation.rows() && inferred.cols() == elevation.cols() )
        {
            const float provenance = inferred( containingRow, containingCol );
            if ( provenance == 0.0f || provenance == 1.0f )
            {
                *hasInferredSupport = provenance == 1.0f;
            }
        }


        return std::isfinite( value ) ? std::optional<double>( value ) : std::nullopt;
    }


    std::optional<double> TerrainMap::getVariance( const Eigen::Vector2d & position ) const
    {


        // Reference: alg:locomotion-get-variance
        // Companion: ../../pseudocode/TerrainMap.md#getvariance-pseudocode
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


    std::optional<double> TerrainMap::getTraversability( const Eigen::Vector2d & position ) const
    {


        // Reference: alg:locomotion-get-traversability
        // Companion: ../../pseudocode/TerrainMap.md#gettraversability-pseudocode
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


    std::optional<Eigen::Vector3d> TerrainMap::computeSurfaceNormal( const Eigen::Vector2d & position ) const
    {


        // Reference: alg:locomotion-compute-surface-normal
        // Companion: ../../pseudocode/TerrainMap.md#computesurfacenormal-pseudocode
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


    double TerrainMap::getResolution() const
    {


        // pseudo-code:
        // resolution


        return resolution;
    }


    Eigen::Vector2d TerrainMap::getOrigin() const
    {


        // pseudo-code:
        // origin


        return origin;
    }


    int TerrainMap::getRows() const
    {


        // pseudo-code:
        // rows = rows of the elevation layer


        return static_cast<int>( elevation.rows() );
    }


    int TerrainMap::getColumns() const
    {


        // pseudo-code:
        // columns = columns of the elevation layer


        return static_cast<int>( elevation.cols() );
    }


    const Eigen::MatrixXf & TerrainMap::getElevationLayer() const
    {


        // pseudo-code:
        // the elevation layer, as stored


        return elevation;
    }


    const Eigen::MatrixXf & TerrainMap::getVarianceLayer() const
    {


        // pseudo-code:
        // the variance layer, as stored


        return variance;
    }


    const Eigen::MatrixXf & TerrainMap::getTraversabilityLayer() const
    {


        // pseudo-code:
        // the traversability layer, as stored


        return traversability;
    }


    const Eigen::MatrixXf & TerrainMap::getInferredLayer() const
    {


        // pseudo-code:
        // the inferred layer, as stored


        return inferred;
    }

}
