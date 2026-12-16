/**
The foothold search: moves the nominal foothold to a nearby spot of the terrain map that is cheap to stand on

It takes in the target (Raibert) foot position and the terrain map, and returns the best nearby spot with its height.
It also holds the swing apex height planner, which raises the swing so the foot clears the terrain on the way.
*/

#include "locomotion_reference/foothold_planner/FootholdSelector.hpp"

#include <algorithm>
#include <cmath>


namespace locomotion_reference
{

    /// Slack on the search radius, so cell centres lying exactly on it are not lost to rounding.
    constexpr double SEARCH_TOLERANCE = 1e-9;

    // Swing progress range checked by computeSwingApexHeight; outside it the foot is lifting off or touching down
    /// First swing progress s checked by computeSwingApexHeight, 1.
    constexpr double FIRST_CHECKED_PROGRESS = 0.15;

    /// Last swing progress s checked by computeSwingApexHeight, 1.
    constexpr double LAST_CHECKED_PROGRESS  = 0.85;

    // Sample counts for computeSwingApexHeight: at least the minimum, more on long swings so the samples
    // stay about half a cell apart, never more than the maximum so the cost per call stays bounded
    /// Fewest swing samples checked by computeSwingApexHeight.
    constexpr int MINIMUM_APEX_SAMPLE_COUNT = 15;

    /// Most swing samples checked by computeSwingApexHeight.
    constexpr int MAXIMUM_APEX_SAMPLE_COUNT = 256;


    FootholdSelector::FootholdSelector( const FootholdSelectorParameters & parameters )
    {


        // pseudo-code:
        // parameters = search radius, cost weights and foot height offset


        this->parameters = parameters;
    }


    FootholdResult FootholdSelector::solveFoothold( const Eigen::Vector2d &                 nominal,
                                                     const TerrainMap &                      terrain,
                                                     const std::optional<Eigen::Vector2d> & previousSelection,
                                                     double                                  fallbackHeight,
                                                     FootholdQueryCounts *                   queryCounts ) const
    {


        // Reference: alg:locomotion-solve-foothold
        // Companion: ../../pseudocode/FootholdSelector.md#solvefoothold-pseudocode
        // pseudo-code:
        // candidates = { nominal }  plus every cell centre c with |c - nominal| <= searchRadius
        // for each candidate p with a known elevation z( p ):
        //     estimate( p ) = queryTerrainEstimate( p ): height, variance, traversability on one support
        //                     (requireTraversability: the raw containing cell for all three, and a positive score required)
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


        // One support for height, variance and score: the raw containing cell in strict mode, else queryTerrainEstimate.
        const auto getCandidateEstimate = [ & ]( const Eigen::Vector2d & candidate, bool countQuery )
        {
            TerrainEstimate estimate;
            if ( parameters.requireTraversability )
            {
                estimate.height         = terrain.getRawElevation( candidate, queryCounts && countQuery ? &estimate.hasInferredSupport : nullptr );
                estimate.variance       = terrain.getVariance( candidate );
                estimate.traversability = terrain.getTraversability( candidate );
                estimate.provenance     = estimate.height ? TerrainProvenance::nearest_cell : TerrainProvenance::none;
            }
            else
            {
                estimate = terrain.queryTerrainEstimate( candidate );
            }

            // Count the scoring query once, including a strict containing-cell query.
            if ( queryCounts && countQuery )
            {
                if ( !estimate.height )
                {
                    ++queryCounts->missing;
                }
                else
                {
                    if ( parameters.requireTraversability )
                    {
                        ++queryCounts->direct;
                    }
                    else if ( estimate.provenance == TerrainProvenance::interpolated )
                    {
                        ++queryCounts->bilinear;
                    }
                    else
                    {
                        ++queryCounts->nearest;
                    }

                    if ( !estimate.hasInferredSupport.has_value() )
                    {
                        ++queryCounts->unknownSupport;
                    }
                    else if ( *estimate.hasInferredSupport )
                    {
                        ++queryCounts->inferred;
                    }
                    else
                    {
                        ++queryCounts->measured;
                    }
                }
            }
            return estimate;
        };


        bool hasKnownCandidate = false;


        // score one candidate; nothing when its elevation is unknown
        auto computeCandidateCost = [ & ]( const Eigen::Vector2d & candidate ) -> std::optional<double>
        {
            const TerrainEstimate estimate = getCandidateEstimate( candidate, true );

            if ( !estimate.height )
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

            const std::optional<double> traversability = estimate.traversability;

            if ( parameters.requireTraversability && ( !traversability || *traversability <= 0.0 ) )
            {
                return std::nullopt;
            }
            cost += parameters.traversabilityWeight * ( traversability ? 1.0 - *traversability : parameters.missingTraversabilityScore );

            const std::optional<double> variance = estimate.variance;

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
            const TerrainEstimate bestEstimate = getCandidateEstimate( bestPosition, false );
            const double          bestHeight   = *bestEstimate.height;

            result.position  = Eigen::Vector3d( bestPosition.x(), bestPosition.y(), bestHeight + parameters.footHeightOffset );
            result.normal    = terrain.computeSurfaceNormal( bestPosition ).value_or( Eigen::Vector3d::UnitZ() );
            result.isFromMap = true;
            result.isUnknown = false;
            result.cost      = bestCost;
            result.isProvisional = !bestEstimate.traversability || !bestEstimate.variance;
        }
        else
        {
            if ( queryCounts )
            {
                ++queryCounts->fallback;
            }
            result.position  = Eigen::Vector3d( nominal.x(), nominal.y(), fallbackHeight + parameters.footHeightOffset );
            result.normal    = Eigen::Vector3d::UnitZ();
            result.isFromMap = false;
            result.isUnknown = !hasKnownCandidate;
            result.cost      = 0.0;
            result.isProvisional = true;
        }


        return result;
    }


    double computeSwingApexHeight( const TerrainMap &      terrain,
                                   const Eigen::Vector3d & start,
                                   const Eigen::Vector3d & end,
                                   double                  minimumSwingHeight,
                                   double                  maximumSwingHeight,
                                   double                  clearance,
                                   double                  footHeightOffset )
    {


        // Reference: alg:locomotion-compute-swing-apex-height
        // Companion: ../../pseudocode/FootholdSelector.md#computeswingapexheight-pseudocode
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



    std::optional<Eigen::Vector3d> updatePlantedFoothold( const std::optional<Eigen::Vector3d> & planted,
                                                          bool                                   wasInStance,
                                                          bool                                   isInStance,
                                                          const Eigen::Vector3d &                swingTarget )
    {


        // Reference: alg:locomotion-update-planted-foothold
        // Companion: ../../pseudocode/FootholdSelector.md#updateplantedfoothold-pseudocode
        // pseudo-code:
        // return swingTarget   if wasInStance is false and isInStance is true      (swing-to-stance change)
        // return planted       otherwise


        if ( !wasInStance && isInStance )
        {
            return swingTarget;
        }
        return planted;
    }


    double selectSwingApexHeight( const TerrainMap &                     terrain,
                                  const std::optional<Eigen::Vector3d> & planted,
                                  const Eigen::Vector3d &                foothold,
                                  double                                 minimumSwingHeight,
                                  double                                 maximumSwingHeight,
                                  double                                 clearance,
                                  double                                 footHeightOffset )
    {


        // Reference: alg:locomotion-select-swing-apex-height
        // Companion: ../../pseudocode/FootholdSelector.md#selectswingapexheight-pseudocode
        // pseudo-code:
        // h_ap = computeSwingApexHeight( terrain, planted, foothold, h_min, h_max, d_c, delta )   if planted is known
        // h_ap = h_min                                                                           otherwise


        if ( !planted )
        {
            return minimumSwingHeight;
        }
        return computeSwingApexHeight( terrain, *planted, foothold, minimumSwingHeight, maximumSwingHeight, clearance, footHeightOffset );
    }

}
