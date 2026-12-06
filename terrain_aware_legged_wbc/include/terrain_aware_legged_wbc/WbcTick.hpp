/**
 * @file WbcTick.hpp
 * @brief Declarations of one WBC control tick, with no ROS: the desired joint-rate history, the flat-ground contact
 *        frames and runWbc, which joins the measured model, the desired motion, the hard constraints and the
 *        weighted tasks into the QP and accepts or rejects its solution. The node owns the inputs, the model
 *        workspaces and the history, and lends them to the tick.
 */

#pragma once

#include <array>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_wbc/WbcQpAssembly.hpp"
#include "terrain_aware_legged_wbc/WbcSampling.hpp"


namespace terrain_aware_legged_wbc{


    using JointVector = Eigen::Matrix<double, 12, 1>;

    /** The previous admitted policy sample, kept by the node for the joint-rate backward difference. */
    struct DesiredJointVelocityHistory{
        bool        hasSample = false;    // false at startup and after a session, epoch or clock reset
        double      time      = 0.0;      // s, evaluation time of the previous sample
        size_t      mode      = 0;        // planned mode of the previous sample
        JointVector velocity  = JointVector::Zero();    // rad/s, qdot_j* of the previous sample
        JointVector acceleration = JointVector::Zero(); // rad/s^2, qddot_j* returned for the previous sample
    };

    /** The desired joint acceleration of one tick, or the reason it is unavailable. */
    struct DesiredJointAccelerationResult{
        bool        isAvailable = false;
        std::string reason;
        JointVector acceleration = JointVector::Zero();    // rad/s^2, qddot_j*
    };

    /** Non-owning pointers to the separate measured and desired Pinocchio models (and their data) of the node. */
    struct WbcModelWorkspaces{
        ocs2::PinocchioInterface * measuredModel;    // evaluated at the measured state
        ocs2::PinocchioInterface * desiredModel;     // evaluated at the planned state
    };

    /** Residual tolerances, one per physical row block, used to accept a reconstruction or a QP solution. */
    struct WbcAcceptanceTolerances{
        double minimumReciprocalCondition;    // rcond floor of A_b and |cos pitch| floor of the measured chart
        double linearMomentum;                // kg m/s
        double angularMomentum;               // kg m^2/s
        double linearMomentumRate;            // N
        double angularMomentumRate;           // N m
        double baseForce;                     // N, dynamics rows 0-2
        double generalizedTorque;             // N m, dynamics rows 3-17
        double stanceAcceleration;            // m/s^2, planned-stance rows
        double swingForce;                    // N, planned-swing rows
        double frictionForce;                 // N, friction-pyramid rows
    };

    /** Fixed parameters of every tick, read once at startup. */
    struct WbcTickParameters{
        double                  mass;                              // kg, total model mass
        double                  frictionCoefficient;               // mu, dimensionless
        bool                    isOuterFrictionPyramid = false;    // friction_pyramid: outer (mu per face) | inner (mu / sqrt( 2 ))
        JointVector             torqueLimits;                      // N m, controller joint order
        WbcTaskSettings         taskSettings;                      // swing gains and task weights
        WbcAcceptanceTolerances tolerances;
        int                     maximumWorkingSetRecalculations;   // qpOASES nWSR
        bool                    isQpRegularised = false;           // qp_regularisation: qpoases | none
    };

    /** The frozen inputs of one tick. */
    struct WbcTickInputs{
        double                                   time;                // s, evaluation time of the sample and state
        terrain_aware_legged_mpc::RigidBodyState measuredState;       // s, OCS2 rigid-body order
        NominalSample                            sample;              // x*, u*, planned mode
        JointVector                              jointAcceleration;   // rad/s^2, qddot_j* from the history
        std::array<Eigen::Matrix3d, 4>           contactFrames;       // R_WC,i, FL, FR, RL, RR
    };

    /** The outcome of one tick: accepted torques, or the reason for rejection. */
    struct WbcTickResult{
        bool        isAccepted = false;
        std::string reason;
        JointVector torque = JointVector::Zero();    // N m, tau_ff, controller joint order
    };


    /**
     * Build the flat-ground (world-up) contact frames: every R_WC,i is the identity.
     *
     * pseudo-code:
     *     return [ I_3, I_3, I_3, I_3 ]
     *
     * @return  R_WC for FL, FR, RL, RR, dimensionless.
     */
    std::array<Eigen::Matrix3d, 4> buildFlatGroundContactFrames();

    /**
     * Decide whether the previous sample and the current one give a usable backward difference of the planned joint rates.
     *
     * pseudo-code:
     *     usable = previous exists and t - t_prev <= maximumInterval and mode = mode_prev and k( t ) = k( t_prev )
     *     k( t ) = number of event times <= t
     *
     * @param previous         The history before this sample.
     * @param time             s, the evaluation time of the current sample.
     * @param mode             Planned mode of the current sample.
     * @param eventTimes       s, event times of the current policy's mode schedule.
     * @param maximumInterval  s, the largest interval accepted for the difference.
     * @return                 Whether ( qdot_j* - qdot_j,prev* ) / ( t - t_prev ) is a valid qddot_j*.
     */
    bool isDesiredJointVelocityPairUsable( const DesiredJointVelocityHistory & previous,
                                           double                              time,
                                           size_t                              mode,
                                           const std::vector<double> &         eventTimes,
                                           double                              maximumInterval );

    /**
     * Update the joint-rate history with an admitted policy sample and return the backward-difference acceleration.
     * The history advances on every admitted sample, whether or not the tick's QP is later accepted.
     *
     * pseudo-code:
     *     reject t < t_prev, and t = t_prev unless continuous (repeated or regressed time); the history is not changed
     *     continuous and t = t_prev: return the previous qddot_j*
     *     previous = history;  history = { t, mode, qdot_j* }
     *     isDesiredJointVelocityPairUsable( previous, t, mode, eventTimes, maximumInterval ):
     *         qddot_j* = computeDesiredJointAcceleration( qdot_j*, qdot_j,prev, t - t_prev )
     *     else strict: unavailable;  continuous: qddot_j* = 0
     *
     * @param history          The node's history, updated in place.
     * @param time             s, the evaluation time of the sample.
     * @param sample           The admitted nominal sample (u* holds qdot_j* in its last 12 entries).
     * @param eventTimes       s, event times of the current policy's mode schedule.
     * @param maximumInterval  s, the largest interval accepted for the difference.
     * @param isContinuousAcrossSwitches  contact_switch_handling continuous: never unavailable for a missing predecessor.
     * @return                 qddot_j*, or the reason it is unavailable.
     */
    DesiredJointAccelerationResult updateDesiredJointVelocityHistory( DesiredJointVelocityHistory & history,
                                                                      double                        time,
                                                                      const NominalSample &         sample,
                                                                      const std::vector<double> &   eventTimes,
                                                                      double                        maximumInterval,
                                                                      bool                          isContinuousAcrossSwitches );

    /**
     * Pack one residual tolerance per QP constraint row, in the row order of buildQpConstraintRows.
     *
     * pseudo-code:
     *     tol = [ baseForce * 1_3, generalizedTorque * 1_15,               (18 dynamics rows)
     *             stanceAcceleration * 1_( 3 n_st ), swingForce * 1_( 12 - 3 n_st ),
     *             frictionForce * 1_( remaining friction rows ) ]
     *
     * @param contactFlags  Planned contact flags.
     * @param rowCount      Number of constraint rows.
     * @param tolerances    The per-block tolerances.
     * @return              One tolerance per row, shape ( rowCount, ).
     */
    Eigen::VectorXd packQpRowTolerances( const ContactFlags &            contactFlags,
                                         Eigen::Index                    rowCount,
                                         const WbcAcceptanceTolerances & tolerances );

    /**
     * Run one WBC tick: measured model, desired reconstruction and motion, constraints, tasks, QP, acceptance.
     *
     * pseudo-code:
     *     flags    = computeContactFlagsFromMode( mode );  reject |cos( pitch )| <= rcond
     *     measured = computeMeasuredModelTerms( q, v )
     *     A_G      = computeCentroidalMomentumMatrix( q* );  reject rank( A_b ) < 6 or rcond( A_b ) < floor
     *     v*       = computeDesiredGeneralizedVelocity( x*, u*, A_G, m );  reject | A_G v* - m h_bar* | above tolerance
     *     desired  = computeDesiredModelTerms( q*, v* )
     *     hdot*    = computeDesiredCentroidalMomentumRateFromPlannedContactForces( u*, p_i*, p_G*, m )
     *     a_b*     = computeDesiredBaseAcceleration( hdot*, A_G, Adot_G, v*, qddot_j* );  reject the rate residual
     *     qp       = buildWeightedQp( buildWbcCost( ... ), buildWbcConstraints( measured, flags, R_WC, mu, outer, tau_max ) )
     *     z*       = solveWeightedQp( qp );  accept only if isQpSolutionValid( z*, rows, bounds, packQpRowTolerances )
     *     return getFeedforwardTorque( z* )
     *
     * @param inputs      Frozen inputs of the tick.
     * @param parameters  Fixed parameters.
     * @param workspaces  Measured and desired models; their data are overwritten.
     * @return            Accepted torques, or the reason the tick was rejected.
     */
    WbcTickResult runWbc( const WbcTickInputs &     inputs,
                          const WbcTickParameters & parameters,
                          WbcModelWorkspaces &      workspaces );


}  // namespace terrain_aware_legged_wbc
