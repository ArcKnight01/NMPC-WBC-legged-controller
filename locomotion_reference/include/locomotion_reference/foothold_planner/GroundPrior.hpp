#pragma once
#include <array>
#include <optional>
#include <vector>
#include <Eigen/Dense>
#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/foothold_planner/TerrainMap.hpp"


namespace locomotion_reference
{

    /**
     * Selects which feet supply contact points to the stance-foot ground prior (ground_prior.contact_source).
     */
    enum class GroundPriorContactSource
    {
        /// Every foot whose latest stance observation is at most contact_timeout old.
        latest_touchdown,

        /// Only the feet in stance now.
        stance_only
    };


    /**
     * Represents the tuning of the stance-foot ground prior (ground_prior.*). Defaults leave the prior off.
     *
     * Reference: alg:lr-foot-ground-prior (08.02)
     *
     * @see ../../../pseudocode/GroundPrior.md
     */
    struct GroundPriorParameters
    {

        /// g_G: apply the prior; false leaves the map as received.
        bool                     enabled             = false;

        /// Which feet give contact points.
        GroundPriorContactSource contactSource       = GroundPriorContactSource::latest_touchdown;

        /// R, m: cells within this horizontal distance of the base receive the prior.
        double                   radius              = 0.5;

        /// r_f, m: foot sphere radius, from the foot frame origin down to the contact point.
        double                   footRadius          = 0.022;

        /// T_c, s: a foot's latest touchdown counts for this long after it was last in stance (latest_touchdown).
        double                   contactTimeout      = 2.0;

        /// sigma_0, m: prior standard deviation at a contact point.
        double                   priorStd            = 0.01;

        /// sigma_g^2, dimensionless: growth of the prior variance per m^2 of distance from the nearest contact.
        double                   gradientVariance    = 0.01;

        /// rho_max, m: largest RMS plane-fit residual for which the feet count as coplanar.
        double                   maximumResidual     = 0.01;
    };


    /**
     * Compute a contact point from a foot frame position: one foot radius straight down.
     *
     * pseudo-code (eq:lr-foot-ground-prior-contact):
     *     p_k = p_k^contact - r_f z_hat
     *
     * @param footPosition  p_k^contact, foot frame origin, odom frame, m.
     * @param footRadius    r_f, m.
     * @return              p_k, odom frame, m.
     */
    Eigen::Vector3d computeContactPoint( const Eigen::Vector3d & footPosition, double footRadius );


    /**
     * Decide whether one foot belongs to the contact set K.
     *
     * pseudo-code (eq:lr-foot-ground-prior-contact):
     *     latest_touchdown:  k in K  iff  t_k^td known and t - t_k^td <= T_c
     *     stance_only:       k in K  iff  k in stance at t
     *
     * @param contactSource   Which rule applies.
     * @param isInStance      Whether foot k is in stance at t.
     * @param touchdownTime   t_k^td, s: the latest time foot k was in stance; none if never.
     * @param time            t, s.
     * @param contactTimeout  T_c, s.
     * @return                True when foot k is in K.
     */
    bool isContactSelected( GroundPriorContactSource contactSource, bool isInStance, const std::optional<double> & touchdownTime,
                            double time, double contactTimeout );


    /**
     * Fit the plane z = a x + b y + c to the contact points by least squares.
     *
     * pseudo-code (eq:lr-foot-ground-prior-plane-fit):
     *     if |K| < 3: none
     *     A = rows [ x_k y_k 1 ],  z = ( z_k )
     *     theta = argmin |z - A theta|^2      (none when A has rank < 3: collinear feet)
     *
     * @param contactPoints  p_k, k in K, odom frame, m.
     * @return               theta = [ a b c ]^T, or none.
     */
    std::optional<Eigen::Vector3d> fitGroundPlane( const std::vector<Eigen::Vector3d> & contactPoints );


    /**
     * Compute the RMS residual of the plane fit.
     *
     * pseudo-code (eq:lr-foot-ground-prior-coplanarity):
     *     r_k = z_k - [ x_k y_k 1 ] theta
     *     rho = sqrt( 1/|K| sum_k r_k^2 )
     *
     * @param contactPoints  p_k, k in K, odom frame, m; nonempty.
     * @param plane          theta.
     * @return               rho, m.
     */
    double computePlaneFitResidual( const std::vector<Eigen::Vector3d> & contactPoints, const Eigen::Vector3d & plane );


    /**
     * Apply the coplanarity gate.
     *
     * pseudo-code (eq:lr-foot-ground-prior-coplanarity):
     *     admitted = rho <= rho_max
     *
     * @param residual         rho, m.
     * @param maximumResidual  rho_max, m.
     * @return                 True when the prior is admitted.
     */
    bool isGroundPlaneCoplanar( double residual, double maximumResidual );


    /**
     * Compute the prior height of a cell from the plane.
     *
     * pseudo-code (eq:lr-foot-ground-prior-cell-prior):
     *     h_p = [ x_c y_c 1 ] theta
     *
     * @param cellCentre  ( x_c, y_c ), odom frame, m.
     * @param plane       theta.
     * @return            h_p, m.
     */
    double computePriorHeight( const Eigen::Vector2d & cellCentre, const Eigen::Vector3d & plane );


    /**
     * Compute the horizontal distance from a cell centre to the nearest contact point.
     *
     * pseudo-code (eq:lr-foot-ground-prior-cell-prior):
     *     d = min_k | ( x_c, y_c ) - ( x_k, y_k ) |
     *
     * @param cellCentre     ( x_c, y_c ), odom frame, m.
     * @param contactPoints  p_k, k in K, odom frame, m; nonempty.
     * @return               d, m.
     */
    double computeDistanceToNearestContact( const Eigen::Vector2d & cellCentre, const std::vector<Eigen::Vector3d> & contactPoints );


    /**
     * Compute the prior variance of a cell.
     *
     * pseudo-code (eq:lr-foot-ground-prior-cell-prior):
     *     sigma_p^2 = sigma_0^2 + sigma_g^2 d^2
     *
     * @param priorStd          sigma_0, m.
     * @param gradientVariance  sigma_g^2, dimensionless.
     * @param distance          d, m.
     * @return                  sigma_p^2, m^2.
     */
    double computePriorVariance( double priorStd, double gradientVariance, double distance );


    /**
     * Fuse the map height with the prior height (product of two Gaussians).
     *
     * pseudo-code (eq:lr-foot-ground-prior-fusion):
     *     h+ = ( sigma_p^2 h + P h_p ) / ( P + sigma_p^2 )
     *
     * @param height         h, m.
     * @param variance       P, m^2.
     * @param priorHeight    h_p, m.
     * @param priorVariance  sigma_p^2, m^2.
     * @return               h+, m.
     */
    double computeFusedHeight( double height, double variance, double priorHeight, double priorVariance );


    /**
     * Fuse the map variance with the prior variance.
     *
     * pseudo-code (eq:lr-foot-ground-prior-fusion):
     *     P+ = P sigma_p^2 / ( P + sigma_p^2 )
     *
     * @param variance       P, m^2.
     * @param priorVariance  sigma_p^2, m^2.
     * @return               P+, m^2.
     */
    double computeFusedVariance( double variance, double priorVariance );


    /**
     * Collect the contact points of the selected feet. Higher-level: isContactSelected and computeContactPoint per foot.
     *
     * pseudo-code (eq:lr-foot-ground-prior-contact):
     *     K = { k : isContactSelected( source, stance_k, t_k^td, t, T_c ) and p_k^contact known }
     *     return { computeContactPoint( p_k^contact, r_f ) : k in K }
     *
     * @param footPositions   p_k^contact per foot (FL FR RL RR), odom frame, m: the position at t_k^td; none if never in stance.
     * @param touchdownTimes  t_k^td per foot, s; none if never in stance.
     * @param isInStance      Stance flag per foot at t.
     * @param time            t, s.
     * @param parameters      contactSource, contactTimeout and footRadius are used.
     * @return                p_k, k in K.
     */
    std::vector<Eigen::Vector3d> selectContactPoints( const std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> & footPositions,
                                                      const std::array<std::optional<double>, NUM_LEGS> &          touchdownTimes,
                                                      const std::array<bool, NUM_LEGS> &                          isInStance,
                                                      double                                                       time,
                                                      const GroundPriorParameters &                                parameters );


    /**
     * Apply the stance-foot ground prior to a copy of the terrain map. Higher-level: calls the blocks above.
     *
     * Reference: alg:lr-foot-ground-prior (08.02)
     *
     * pseudo-code:
     *     if not g_G or |K| < 3: return terrain
     *     theta = fitGroundPlane( K );  if none: return terrain
     *     if not isGroundPlaneCoplanar( computePlaneFitResidual( K, theta ), rho_max ): return terrain
     *     for each cell c with | c.xy - base.xy | <= R:
     *         h_p = computePriorHeight( c, theta );  sigma_p^2 = computePriorVariance( sigma_0, sigma_g^2, computeDistanceToNearestContact( c, K ) )
     *         h unknown:   h, P = h_p, sigma_p^2;                                                inferred = 1
     *         P known:     h, P = computeFusedHeight( h, P, h_p, sigma_p^2 ), computeFusedVariance( P, sigma_p^2 );  inferred = 1
     *         otherwise:   unchanged
     *     return the new map (traversability unchanged)
     *
     * @param terrain        The planner's map.
     * @param contactPoints  p_k, k in K, odom frame, m.
     * @param basePosition   Base x, y, odom frame, m.
     * @param parameters     The ground prior tuning.
     * @return               The fused map, or a copy of terrain when no prior applies.
     */
    TerrainMap applyGroundPrior( const TerrainMap & terrain, const std::vector<Eigen::Vector3d> & contactPoints,
                                 const Eigen::Vector2d & basePosition, const GroundPriorParameters & parameters );
}
