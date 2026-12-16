#pragma once
#include <optional>
#include <Eigen/Dense>
#include "locomotion_reference/foothold_planner/TerrainMap.hpp"


namespace locomotion_reference
{

    /**
     * Represents the tuning of the foothold search: the search radius, the cost weights, the missing-data charges and
     * the foot height offset.
     *
     * Defaults are starting values for the Go2 on the rough course; foothold_planner overwrites every field from its
     * parameters (selector.*).
     *
     * @see design.md
     * @see ../../../pseudocode/FootholdSelector.md
     */
    struct FootholdSelectorParameters
    {

        /// Candidates lie within this distance of the nominal foothold, m.
        double searchRadius          = 0.10;

        /// Cost per m^2 of distance from the nominal foothold.
        double distanceWeight        = 100.0;

        /// Cost per m^2 of distance from the previous selection.
        double stickinessWeight      = 50.0;

        /// Neighbourhood radius used to detect step edges, m.
        double edgeRadius            = 0.05;

        /// Height spread above which a candidate counts as near an edge, m.
        double edgeSpreadThreshold   = 0.015;

        /// Cost per m of spread above the threshold.
        double edgeWeight            = 20.0;

        /// Cost per unit of ( 1 - traversability ).
        double traversabilityWeight  = 1.0;

        /// Cost per m^2 of height variance.
        double varianceWeight        = 100.0;

        /// Strict mode: score only the raw containing cell and reject candidates whose traversability is missing or <= 0.
        bool   requireTraversability = false;

        /// q_missing: ( 1 - traversability ) charged where the score is missing (1: as bad as 0).
        double missingTraversabilityScore = 1.0;

        /// P_missing: variance charged where the variance is missing, m^2.
        double missingVariance       = 0.01;

        /// Added to the terrain height: the foot frame's height above the contact point, m (selector.foot_height_offset).
        double footHeightOffset      = 0.0;

        /// g_P: exclude candidates whose support variance is missing or above maximumVariance (eq:locomotion-variance-admission).
        bool   enableVarianceBound   = false;

        /// P_max: largest admissible support variance when enableVarianceBound is set, m^2.
        double maximumVariance       = 0.01;

        /// g_I: rank candidates with inferred support after measured ones, cost J within each class (eq:locomotion-support-class).
        bool   preferMeasuredSupport = false;

        /// Delta r: outer ring width searched only when the disc has no admissible candidate, m; 0 disables it (eq:locomotion-outer-ring).
        double outerRadiusExtension  = 0.0;

        /// rho: largest horizontal distance a selection may move from the nominal foothold, caps the outer ring, m.
        double maximumReach          = 0.0;
    };


    /**
     * Represents the outcome of one foothold search: the touchdown point, the terrain normal there and how far the map
     * supports them.
     *
     * Every field is set by solveFoothold on both of its branches (map candidate or fallback).
     *
     * @see design.md
     * @see ../../../pseudocode/FootholdSelector.md
     */
    struct FootholdResult
    {

        /// Touchdown point, m, world x, y, z.
        Eigen::Vector3d position;

        /// Unit terrain surface normal at the touchdown point, world frame, +z up; +z when not from the map or unknown.
        Eigen::Vector3d normal;

        /// True when no candidate had a known height (no map data); false when known candidates were rejected.
        bool            isUnknown;

        /// False when the map had no data and the fallback height was used.
        bool            isFromMap;

        /// Score of the chosen candidate; 0 when not from the map.
        double          cost;

        /// True when the chosen cell lacks traversability or variance, or for the fallback: not a verified contact.
        bool            isProvisional = true;
    };


    /// Candidate-height lookups and fallback selections within one planning tick.
    struct FootholdQueryCounts
    {
        unsigned int bilinear = 0;
        unsigned int nearest = 0;
        unsigned int direct = 0;
        unsigned int missing = 0;
        unsigned int fallback = 0;
        unsigned int measured = 0;
        unsigned int inferred = 0;
        unsigned int unknownSupport = 0;
    };


    /**
     * Implements the foothold search: moves a nominal (Raibert) foothold to the cheapest nearby cell of the terrain map
     * and sets its height and terrain normal.
     *
     * Holds only its parameters; foothold_planner rebuilds it when a weight is tuned live. ROS-free.
     *
     * @see design.md
     * @see ../../../pseudocode/FootholdSelector.md
     */
    class FootholdSelector
    {
        public:

            /**
             * Store the search tuning.
             *
             * @param parameters  Search radius, cost weights and foot height offset.
             */
            explicit FootholdSelector( const FootholdSelectorParameters & parameters );


            /**
             * Score every map cell within searchRadius of the nominal foothold (plus the nominal point itself) by
             *     distanceWeight * |p - nominal|^2
             *   + stickinessWeight * |p - previous|^2           (only when previousSelection is given)
             *   + edgeWeight * max( 0, spread( p, edgeRadius ) - edgeSpreadThreshold )
             *   + traversabilityWeight * ( 1 - traversability( p ) )     (missing: missingTraversabilityScore)
             *   + varianceWeight * variance( p )                         (missing: missingVariance)
             * (the edge term only where the spread is known), skip candidates whose elevation is unknown, and return the
             * cheapest, with
             *     z = elevation( p ) + footHeightOffset,  normal = terrain surface normal at p (+z when unknown).
             * With requireTraversability, height, variance and score come from the raw containing cell and a candidate
             * whose traversability is missing or <= 0 is rejected; otherwise they come from queryTerrainEstimate.
             * When no candidate is accepted (empty map, unmapped area, or every known candidate rejected), return the
             * nominal x, y with z = fallbackHeight + footHeightOffset, normal = +z, isFromMap = false.
             *
             * @param nominal            Raibert foothold, world x, y, m.
             * @param terrain            Height map, world frame.
             * @param previousSelection  Last tick's selection for this leg, world x, y, m, or std::nullopt at lift-off.
             * @param fallbackHeight     World z of the ground to use when the map cannot answer, m (the offset is added to it).
             * @param queryCounts        Optional counters for candidate queries and fallback selections.
             * @return                   The chosen touchdown point (world x, y, z, m), the unit terrain normal there (world
             *                           frame), whether it came from the map, and its cost.
             */
            FootholdResult solveFoothold( const Eigen::Vector2d &                 nominal,
                                           const TerrainMap &                      terrain,
                                           const std::optional<Eigen::Vector2d> & previousSelection,
                                           double                                  fallbackHeight,
                                           FootholdQueryCounts *                   queryCounts = nullptr ) const;

        private:

            /// Search radius, cost weights and foot height offset of the search.
            FootholdSelectorParameters parameters;
    };


    /**
     * Check the optional variance bound of one candidate.
     *
     * pseudo-code (eq:locomotion-variance-admission):
     *     a_P = P finite and 0 <= P <= P_max   if g_P
     *     a_P = true                           otherwise
     *
     * @param variance         P, the candidate's support variance, m^2; none when missing.
     * @param isBoundEnabled   g_P.
     * @param maximumVariance  P_max, m^2.
     * @return                 a_P: whether the candidate stays admissible.
     */
    bool isWithinVarianceBound( const std::optional<double> & variance, bool isBoundEnabled, double maximumVariance );


    /**
     * Classify the support of one candidate for the measured-first preference.
     *
     * pseudo-code (eq:locomotion-support-class):
     *     I = 1   if g_I and the support is known to contain an inferred cell
     *     I = 0   otherwise (all measured, unknown provenance, or g_I false)
     *
     * @param hasInferredSupport  True: inferred support; false: all measured; none: unknown provenance.
     * @param isPreferenceEnabled g_I.
     * @return                    I, 0 or 1.
     */
    int computeSupportClass( const std::optional<bool> & hasInferredSupport, bool isPreferenceEnabled );


    /**
     * Compare a candidate with the best so far by support class, then cost.
     *
     * pseudo-code (eq:locomotion-preferred-candidate):
     *     return I < I_best  or  ( I == I_best and J < J_best )
     *
     * @param supportClass      I of the candidate.
     * @param cost              J of the candidate.
     * @param bestSupportClass  I of the best so far.
     * @param bestCost          J of the best so far.
     * @return                  Whether the candidate replaces the best (ties keep the earlier).
     */
    bool isPreferredCandidate( int supportClass, double cost, int bestSupportClass, double bestCost );


    /**
     * Compute the outer radius of the candidate ring.
     *
     * pseudo-code (eq:locomotion-outer-ring):
     *     r_2 = min( r_1 + Delta r, rho )
     *
     * @param searchRadius          r_1, m.
     * @param outerRadiusExtension  Delta r, m.
     * @param maximumReach          rho, m.
     * @return                      r_2, m; r_2 <= r_1 means no ring.
     */
    double computeOuterSearchRadius( double searchRadius, double outerRadiusExtension, double maximumReach );


    /**
     * Check whether a candidate lies in the outer ring.
     *
     * pseudo-code (eq:locomotion-outer-ring):
     *     return r_1 < |c - n| <= r_2
     *
     * @param candidate     c, world x, y, m.
     * @param nominal       n, world x, y, m.
     * @param innerRadius   r_1, m.
     * @param outerRadius   r_2, m.
     * @return              Whether c is in the ring.
     */
    bool isInOuterRing( const Eigen::Vector2d & candidate, const Eigen::Vector2d & nominal, double innerRadius, double outerRadius );


    /**
     * Compute the swing apex height that keeps the foot above the terrain along the whole swing.
     *
     * The swing curve (SwingTrajectory) is the straight line from start to end, blended with
     * b( s ) = 3 s^2 - 2 s^3, plus h * 16 s^2 ( 1 - s )^2 on z. For samples s in [ 0.15, 0.85 ] this returns the
     * smallest h >= minimumSwingHeight such that
     *     line_z( s ) + h * bump( s ) >= terrain( line_xy( s ) ) + footHeightOffset + clearance * bump( s ),
     * clamped to maximumSwingHeight. The clearance fades toward lift-off and touchdown, so flat ground returns the
     * minimum whenever clearance <= minimumSwingHeight. Unknown terrain samples are ignored.
     *
     * @param terrain             Height map, world frame.
     * @param start               Lift-off foot position, world, m.
     * @param end                 Touchdown foot position, world, m.
     * @param minimumSwingHeight  Nominal apex height, m (the old fixed swing height).
     * @param maximumSwingHeight  Upper limit, m.
     * @param clearance           Required gap between foot and terrain, m.
     * @param footHeightOffset    Same meaning as FootholdSelectorParameters::footHeightOffset, m.
     * @return                    Apex height h, m.
     */
    double computeSwingApexHeight( const TerrainMap &      terrain,
                                   const Eigen::Vector3d & start,
                                   const Eigen::Vector3d & end,
                                   double                  minimumSwingHeight,
                                   double                  maximumSwingHeight,
                                   double                  clearance,
                                   double                  footHeightOffset );


    /**
     * Update the planted foothold of one leg: at its swing-to-stance change the foot stands on the foothold it swung to.
     *
     * pseudo-code (alg:locomotion-update-planted-foothold):
     *     return swingTarget   if wasInStance is false and isInStance is true
     *     return planted       otherwise
     *
     * @param planted      The leg's planted foothold so far, world, m; none before its first swing.
     * @param wasInStance  Whether the leg was in stance at the previous planning tick.
     * @param isInStance   Whether the leg is in stance now.
     * @param swingTarget  The foothold the leg was swinging to (last tick's selection), world, m.
     * @return             The planted foothold, world, m; none before the first swing ends.
     */
    std::optional<Eigen::Vector3d> updatePlantedFoothold( const std::optional<Eigen::Vector3d> & planted,
                                                          bool                                   wasInStance,
                                                          bool                                   isInStance,
                                                          const Eigen::Vector3d &                swingTarget );


    /**
     * Select the apex height of the swing from the planted foothold to the planned one.
     *
     * pseudo-code (alg:locomotion-select-swing-apex-height):
     *     h_ap = computeSwingApexHeight( terrain, planted, foothold, h_min, h_max, d_c, delta )   if planted is known
     *     h_ap = h_min                                                                           otherwise
     *
     * @param terrain             Height map, world frame (empty: computeSwingApexHeight returns h_min).
     * @param planted             Lift-off foothold, world, m; none before the leg's first swing.
     * @param foothold            Planned touchdown foothold, world, m.
     * @param minimumSwingHeight  h_min, m.
     * @param maximumSwingHeight  h_max, m.
     * @param clearance           d_c, m.
     * @param footHeightOffset    delta, m.
     * @return                    Apex height h_ap above the straight lift-off-to-touchdown line at mid-swing, m.
     */
    double selectSwingApexHeight( const TerrainMap &                     terrain,
                                  const std::optional<Eigen::Vector3d> & planted,
                                  const Eigen::Vector3d &                foothold,
                                  double                                 minimumSwingHeight,
                                  double                                 maximumSwingHeight,
                                  double                                 clearance,
                                  double                                 footHeightOffset );
}
