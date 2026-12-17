/**
The stance-foot ground prior: feet in contact measure the ground under them; a plane through three or more of them
gives a height prior that is fused into the planner's copy of the terrain map near the robot.
*/

#include "locomotion_reference/foothold_planner/GroundPrior.hpp"

#include <cmath>
#include <limits>


namespace locomotion_reference
{

    Eigen::Vector3d computeContactPoint( const Eigen::Vector3d & footPosition, double footRadius )
    {


        // Reference: eq:lr-foot-ground-prior-contact
        // Companion: ../../pseudocode/GroundPrior.md#computecontactpoint-pseudocode
        // pseudo-code:
        // p_k = p_k^contact - r_f z_hat


        return footPosition - footRadius * Eigen::Vector3d::UnitZ();
    }


    bool isContactSelected( GroundPriorContactSource contactSource, bool isInStance, const std::optional<double> & touchdownTime,
                            double time, double contactTimeout )
    {


        // Reference: eq:lr-foot-ground-prior-contact
        // Companion: ../../pseudocode/GroundPrior.md#iscontactselected-pseudocode
        // pseudo-code:
        // latest_touchdown:  k in K  iff  t_k^td known and t - t_k^td <= T_c
        // stance_only:       k in K  iff  k in stance at t


        if ( contactSource == GroundPriorContactSource::stance_only )
        {
            return isInStance;
        }
        return touchdownTime && time - *touchdownTime <= contactTimeout;
    }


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


        const int count = static_cast<int>( contactPoints.size() );
        if ( count < 3 )
        {
            return std::nullopt;
        }

        Eigen::MatrixXd A( count, 3 );
        Eigen::VectorXd z( count );
        for ( int k = 0; k < count; ++k )
        {
            A.row( k ) << contactPoints[ k ].x(), contactPoints[ k ].y(), 1.0;
            z( k )     = contactPoints[ k ].z();
        }

        const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> decomposition( A );
        if ( decomposition.rank() < 3 )
        {
            return std::nullopt;
        }
        return Eigen::Vector3d( decomposition.solve( z ) );
    }


    double computePlaneFitResidual( const std::vector<Eigen::Vector3d> & contactPoints, const Eigen::Vector3d & plane )
    {


        // Reference: eq:lr-foot-ground-prior-coplanarity
        // Companion: ../../pseudocode/GroundPrior.md#computeplanefitresidual-pseudocode
        // pseudo-code:
        // r_k = z_k - [ x_k y_k 1 ] theta
        // rho = sqrt( 1/|K| sum_k r_k^2 )


        double sumOfSquares = 0.0;
        for ( const Eigen::Vector3d & point : contactPoints )
        {
            const double r = point.z() - Eigen::Vector3d( point.x(), point.y(), 1.0 ).dot( plane );
            sumOfSquares  += r * r;
        }
        return std::sqrt( sumOfSquares / static_cast<double>( contactPoints.size() ) );
    }


    bool isGroundPlaneCoplanar( double residual, double maximumResidual )
    {


        // Reference: eq:lr-foot-ground-prior-coplanarity
        // Companion: ../../pseudocode/GroundPrior.md#isgroundplanecoplanar-pseudocode
        // pseudo-code:
        // admitted = rho <= rho_max


        return residual <= maximumResidual;
    }


    double computePriorHeight( const Eigen::Vector2d & cellCentre, const Eigen::Vector3d & plane )
    {


        // Reference: eq:lr-foot-ground-prior-cell-prior
        // Companion: ../../pseudocode/GroundPrior.md#computepriorheight-pseudocode
        // pseudo-code:
        // h_p = [ x_c y_c 1 ] theta


        return Eigen::Vector3d( cellCentre.x(), cellCentre.y(), 1.0 ).dot( plane );
    }


    double computeDistanceToNearestContact( const Eigen::Vector2d & cellCentre, const std::vector<Eigen::Vector3d> & contactPoints )
    {


        // Reference: eq:lr-foot-ground-prior-cell-prior
        // Companion: ../../pseudocode/GroundPrior.md#computedistancetonearestcontact-pseudocode
        // pseudo-code:
        // d = min_k | ( x_c, y_c ) - ( x_k, y_k ) |


        double d = std::numeric_limits<double>::infinity();
        for ( const Eigen::Vector3d & point : contactPoints )
        {
            d = std::min( d, ( cellCentre - point.head<2>() ).norm() );
        }
        return d;
    }


    double computePriorVariance( double priorStd, double gradientVariance, double distance )
    {


        // Reference: eq:lr-foot-ground-prior-cell-prior
        // Companion: ../../pseudocode/GroundPrior.md#computepriorvariance-pseudocode
        // pseudo-code:
        // sigma_p^2 = sigma_0^2 + sigma_g^2 d^2


        return priorStd * priorStd + gradientVariance * distance * distance;
    }


    double computeFusedHeight( double height, double variance, double priorHeight, double priorVariance )
    {


        // Reference: eq:lr-foot-ground-prior-fusion
        // Companion: ../../pseudocode/GroundPrior.md#computefusedheight-pseudocode
        // pseudo-code:
        // h+ = ( sigma_p^2 h + P h_p ) / ( P + sigma_p^2 )


        return ( priorVariance * height + variance * priorHeight ) / ( variance + priorVariance );
    }


    double computeFusedVariance( double variance, double priorVariance )
    {


        // Reference: eq:lr-foot-ground-prior-fusion
        // Companion: ../../pseudocode/GroundPrior.md#computefusedvariance-pseudocode
        // pseudo-code:
        // P+ = P sigma_p^2 / ( P + sigma_p^2 )


        return variance * priorVariance / ( variance + priorVariance );
    }


    std::vector<Eigen::Vector3d> selectContactPoints( const std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> & footPositions,
                                                      const std::array<std::optional<double>, NUM_LEGS> &          touchdownTimes,
                                                      const std::array<bool, NUM_LEGS> &                          isInStance,
                                                      double                                                       time,
                                                      const GroundPriorParameters &                                parameters )
    {


        // Reference: eq:lr-foot-ground-prior-contact
        // Companion: ../../pseudocode/GroundPrior.md#selectcontactpoints-pseudocode
        // pseudo-code:
        // K = { k : isContactSelected( source, stance_k, t_k^td, t, T_c ) and p_k^contact known }
        // return { computeContactPoint( p_k^contact, r_f ) : k in K }


        std::vector<Eigen::Vector3d> contactPoints;
        for ( int k = 0; k < NUM_LEGS; ++k )
        {
            if ( footPositions[ k ] && isContactSelected( parameters.contactSource, isInStance[ k ], touchdownTimes[ k ], time, parameters.contactTimeout ) )
            {
                contactPoints.push_back( computeContactPoint( *footPositions[ k ], parameters.footRadius ) );
            }
        }
        return contactPoints;
    }


    TerrainMap applyGroundPrior( const TerrainMap & terrain, const std::vector<Eigen::Vector3d> & contactPoints,
                                 const Eigen::Vector2d & basePosition, const GroundPriorParameters & parameters )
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


        if ( !parameters.enabled || terrain.isEmpty() || contactPoints.size() < 3 )
        {
            return terrain;
        }

        const std::optional<Eigen::Vector3d> plane = fitGroundPlane( contactPoints );
        if ( !plane || !isGroundPlaneCoplanar( computePlaneFitResidual( contactPoints, *plane ), parameters.maximumResidual ) )
        {
            return terrain;
        }


        // the planner-local copy; a missing variance or inference layer starts as all unknown (NaN)
        const int       rows      = terrain.getRows();
        const int       cols      = terrain.getColumns();
        constexpr float nan       = std::numeric_limits<float>::quiet_NaN();
        Eigen::MatrixXf elevation = terrain.getElevationLayer();
        Eigen::MatrixXf variance  = terrain.getVarianceLayer();
        Eigen::MatrixXf inferred  = terrain.getInferredLayer();
        if ( variance.rows() != rows || variance.cols() != cols )
        {
            variance.setConstant( rows, cols, nan );
        }
        if ( inferred.rows() != rows || inferred.cols() != cols )
        {
            inferred.setConstant( rows, cols, nan );
        }

        const Eigen::Vector2d origin     = terrain.getOrigin();
        const double          resolution = terrain.getResolution();

        for ( int i = 0; i < rows; ++i )
        {
            for ( int j = 0; j < cols; ++j )
            {
                const Eigen::Vector2d cellCentre = origin + resolution * Eigen::Vector2d( i, j );
                if ( ( cellCentre - basePosition ).norm() > parameters.radius )
                {
                    continue;
                }

                const double priorHeight   = computePriorHeight( cellCentre, *plane );
                const double priorVariance = computePriorVariance( parameters.priorStd, parameters.gradientVariance,
                                                                   computeDistanceToNearestContact( cellCentre, contactPoints ) );
                const double height        = elevation( i, j );
                const double P             = variance( i, j );

                if ( !std::isfinite( height ) )
                {
                    elevation( i, j ) = static_cast<float>( priorHeight );
                    variance( i, j )  = static_cast<float>( priorVariance );
                    inferred( i, j )  = 1.0f;
                }
                else if ( std::isfinite( P ) )
                {
                    elevation( i, j ) = static_cast<float>( computeFusedHeight( height, P, priorHeight, priorVariance ) );
                    variance( i, j )  = static_cast<float>( computeFusedVariance( P, priorVariance ) );
                    inferred( i, j )  = 1.0f;
                }
            }
        }

        return TerrainMap( origin, resolution, elevation, variance, terrain.getTraversabilityLayer(), inferred );
    }
}
