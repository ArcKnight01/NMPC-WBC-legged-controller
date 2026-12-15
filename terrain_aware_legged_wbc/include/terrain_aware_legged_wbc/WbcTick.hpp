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


    /// One value per joint in the controller joint order FL, FR, RL, RR (hip, thigh, calf).
    using JointVector = Eigen::Matrix<double, 12, 1>;

    /**
     * Represents the previous admitted policy sample, from which the next tick forms qddot_j* by a backward difference.
     *
     * Owned by WbcNode and advanced by updateDesiredJointVelocityHistory on every admitted sample, whether or not that
     * tick's QP is later accepted; cleared by a new policy writer or reset epoch and by an input reset.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct DesiredJointVelocityHistory{

        /// Whether a previous sample is stored; false at startup, after a new writer or epoch, and after a clock reset.
        bool        hasSample = false;

        /// Evaluation time of the previous sample, s.
        double      time      = 0.0;

        /// Planned mode of the previous sample.
        size_t      mode      = 0;

        /// Planned joint rates qdot_j* of the previous sample, rad/s.
        JointVector velocity  = JointVector::Zero();

        /// Joint acceleration qddot_j* returned for the stored sample, rad/s^2; zero when no difference was formed.
        JointVector acceleration = JointVector::Zero();
    };

    /**
     * Represents the desired joint acceleration of one tick, or the reason it could not be formed.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct DesiredJointAccelerationResult{

        /// Whether qddot_j* could be formed this tick; false rejects the tick.
        bool        isAvailable = false;

        /// Plain-text cause when the acceleration is unavailable, published on ~/status; empty otherwise.
        std::string reason;

        /// Desired joint acceleration qddot_j*, rad/s^2.
        JointVector acceleration = JointVector::Zero();
    };

    /**
     * Represents non-owning access to the node's two Pinocchio models, one evaluated at the measured state and one at
     * the planned state.
     *
     * The models are kept apart so that neither evaluation overwrites the other's data; runWbc overwrites both data
     * objects on every tick. WbcNode owns the models.
     */
    struct WbcModelWorkspaces{

        /// Model evaluated at the measured state.
        ocs2::PinocchioInterface * measuredModel;

        /// Model evaluated at the planned state.
        ocs2::PinocchioInterface * desiredModel;
    };

    /**
     * Represents the acceptance tolerances of one tick: a conditioning floor, the reconstruction residuals of the
     * desired motion, and one QP residual per physical row block, each in that block's unit.
     *
     * Read once at startup from the commissioning parameters; all are positive, and the conditioning floor lies in (0, 1].
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct WbcAcceptanceTolerances{

        /// rcond floor of A_b and |cos pitch| floor of the measured chart, dimensionless, in (0, 1].
        double minimumReciprocalCondition;

        /// Velocity reconstruction residual | A_G v* - m h_bar* |, linear rows, kg m/s.
        double linearMomentum;

        /// Velocity reconstruction residual, angular rows, kg m^2/s.
        double angularMomentum;

        /// Acceleration reconstruction residual, linear rows, N.
        double linearMomentumRate;

        /// Acceleration reconstruction residual, angular rows, N m.
        double angularMomentumRate;

        /// QP residual of dynamics rows 0-2 (base translation), N.
        double baseForce;

        /// QP residual of dynamics rows 3-17 (base rotation and joints), N m.
        double generalizedTorque;

        /// QP residual of the planned-stance zero-acceleration rows, m/s^2.
        double stanceAcceleration;

        /// QP residual of the planned-swing zero-force rows, N.
        double swingForce;

        /// QP residual of the friction-pyramid rows (upper side), N.
        double frictionForce;
    };

    /**
     * Represents the parameters shared by every tick: model mass, friction, torque limits, task settings, tolerances
     * and solver options.
     *
     * Read once at startup; only mu and the task settings (gains and weights) are rewritten afterwards, by the node's
     * live-tuning callback between ticks.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct WbcTickParameters{

        /// Total model mass, kg.
        double                  mass;

        /// Friction coefficient mu, dimensionless.
        double                  frictionCoefficient;

        /// friction_pyramid: outer (mu per face) | inner (mu / sqrt( 2 )).
        bool                    isOuterFrictionPyramid = false;

        /// Joint torque limits tau_max, N m, controller joint order.
        JointVector             torqueLimits;

        /// Swing gains and task weights.
        WbcTaskSettings         taskSettings;

        /// Residual tolerances that accept a reconstruction or a QP solution.
        WbcAcceptanceTolerances tolerances;

        /// qpOASES nWSR, the active-set iteration budget of one solve; positive.
        int                     maximumWorkingSetRecalculations;

        /// qp_regularisation: qpoases (true, qpOASES enableRegularisation) | none (false).
        bool                    isQpRegularised = false;
    };

    /**
     * Represents the frozen inputs of one tick, all taken at one evaluation time from one snapshot of the node's buffers.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct WbcTickInputs{

        /// Evaluation time of the sample and state, s.
        double                                   time;

        /// Measured rigid-body state s at time, OCS2 rigid-body order.
        terrain_aware_legged_mpc::RigidBodyState measuredState;

        /// Policy sample at time: x*, u* and the planned mode.
        NominalSample                            sample;

        /// Desired joint acceleration qddot_j* from the history, rad/s^2.
        JointVector                              jointAcceleration;

        /// Contact frames R_WC,i = [ t_1 t_2 n ] in odom, order FL, FR, RL, RR; identity for world_up and planned swing.
        std::array<Eigen::Matrix3d, 4>           contactFrames;
    };

    /**
     * Represents the outcome of one tick: the accepted feedforward torques, or the reason the tick was rejected.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct WbcTickResult{

        /// Whether the QP solution passed every acceptance check; only then is the torque dispatched.
        bool        isAccepted = false;

        /// Plain-text cause of a rejection; published on ~/status.
        std::string reason;

        /// Feedforward joint torques tau_ff, N m, controller joint order.
        JointVector torque = JointVector::Zero();
    };


    /**
     * Build the flat-ground (world-up) contact frames: every R_WC,i is the identity.
     *
     * pseudo-code:
     *     return [ I_3, I_3, I_3, I_3 ]
     *
     * @return  R_WC per foot, order FL, FR, RL, RR, each the 3x3 identity.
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
     * @param contactFlags  Planned contact flags, order FL, FR, RL, RR.
     * @param rowCount      Number of constraint rows, 30 + 5 n_st as built by buildQpConstraintRows.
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
