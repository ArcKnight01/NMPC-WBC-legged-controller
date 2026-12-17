/**
 * @file CostManager.hpp
 * @brief Declarations of the MPC cost: quadratic tracking of the state and input references, the
 *        foot-space input weight, the soft friction cone penalty, and the cost over the horizon.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <array>
#include <vector>

#include <Eigen/Dense>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{
    //TODO: Move swing foot cost related functions to their own Cpp/Hpp file(s)

    /**
     * Holds the two parameters of one relaxed log-barrier penalty (ocs2::RelaxedBarrierPenalty and
     * computeRelaxedBarrierPenalty). One instance each serves the friction cone, terrain clearance, foothold region
     * and swing collision soft constraints (OptimalControlProblemParameters).
     */
    struct PenaltyParameters{

        /// Relaxed-barrier weight w, in cost per unit of -ln( h ) (friction cone: frictionConeSoftConstraint.mu of task.info, 0.1 for the Go2).
        double barrierWeight; 

        /// Relaxed-barrier threshold delta below which the log is replaced by a quadratic, in the unit of h (friction cone: frictionConeSoftConstraint.delta of task.info).
        double barrierRelaxation;
    };


    // 1. Tracking cost

    /**
     * Compute the state deviation from the state reference.
     *
     * pseudo-code:
     *     dx = x - x_ref( t )
     *
     * @param state           x, shape (24,).
     * @param stateReference  x_ref( t ), shape (24,), same order.
     * @return                dx, shape (24,).
     */
    Eigen::VectorXd computeStateTrackingResidual( const Eigen::VectorXd & state,
                                           const Eigen::VectorXd & stateReference );

    /**
     * Compute the input deviation from the nominal input.
     *
     * pseudo-code:
     *     du = u - u_nom( t )
     *
     * @param input           u, shape (24,).
     * @param inputReference  u_nom( t ), shape (24,), the weight-compensating input.
     * @return                du, shape (24,).
     */
    Eigen::VectorXd computeInputTrackingResidual( const Eigen::VectorXd & input,
                                           const Eigen::VectorXd & inputReference );

    /**
     * Compute the input weight, with the joint-velocity block mapped from foot velocities.
     *
     * pseudo-code:
     *     R = [ R_f   0           ]
     *         [ 0     J^T R_v J   ]
     *
     *     J = [ J_1; J_2; J_3; J_4 ]        (12 x 12, foot Jacobians at the nominal posture)
     *
     * @param forceWeight         R_f, shape (12, 12).
     * @param footVelocityWeight  R_v, shape (12, 12).
     * @param footJacobian        J, shape (12, 12), rows in foot order, columns in joint order.
     * @return                    R, shape (24, 24).
     */
    Eigen::MatrixXd computeInputWeightMatrix( const Eigen::MatrixXd & forceWeight,
                                        const Eigen::MatrixXd & footVelocityWeight,
                                        const Eigen::MatrixXd & footJacobian );

    /**
     * Compute the quadratic tracking stage cost at one time.
     *
     * pseudo-code:
     *     l = 1/2 * dx^T Q dx + 1/2 * du^T R du
     *
     * @param stateDeviation  dx, shape (24,).
     * @param inputDeviation  du, shape (24,).
     * @param stateWeight     Q, shape (24, 24).
     * @param inputWeight     R, shape (24, 24).
     * @return                l, the stage cost.
     */
    double computeTrackingStageCost( const Eigen::VectorXd & stateDeviation,
                             const Eigen::VectorXd & inputDeviation,
                             const Eigen::MatrixXd & stateWeight,
                             const Eigen::MatrixXd & inputWeight );

    /**
     * Compute the swing-foot position tracking cost at one time (tentative).
     *
     * pseudo-code:
     *     l_swing = 1/2 * sum over i with c_i = 0 of ( p_i - p_i_ref )^T W_i ( p_i - p_i_ref )
     *
     * p_i comes from the candidate base pose and joint angles through computeFootPositions (PredictionModel.hpp)
     * or buildFootKinematics (OptimalControlProblem.hpp); this cost consumes the positions and does no FK itself.
     *
     * @param footPositions           m, FK_i( q ) of the four feet, W.
     * @param referenceFootPositions  m, swing-curve positions p_i_ref( t ), W.
     * @param contactFlags            Planned contact flags at this time.
     * @param footPositionWeight      W_i, shape (3, 3), the same for every foot.
     * @return                        l_swing.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): no caller. See CODE_REVIEW.md" )]]
    double computeSwingFootCost( const std::array<Eigen::Vector3d, 4> & footPositions,
                                 const std::array<Eigen::Vector3d, 4> & referenceFootPositions,
                                 const ContactFlags &                   contactFlags,
                                 const Eigen::Matrix3d &                footPositionWeight );


    // 2. Soft constraints as cost

    /**
     * Compute the relaxed log-barrier penalty of one inequality value h >= 0.
     *
     * pseudo-code:
     *     p( h ) = -w * ln( h ),                                                        h > delta
     *     p( h ) =  w * ( -ln( delta ) + 1/2 * ( ( h - 2*delta ) / delta )^2 - 1/2 ),   h <= delta
     *
     * @param value              h, from the constraints (for example the friction cone value).
     * @param barrierWeight      w.
     * @param barrierRelaxation  delta.
     * @return                   p( h ), a cost.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; the live problem uses the OCS2 RelaxedBarrierPenalty. See CODE_REVIEW.md" )]]
    double computeRelaxedBarrierPenalty( double value, double barrierWeight, double barrierRelaxation );

    /**
     * Compute the friction cone cost at one time: the barrier penalties summed over the stance feet.
     *
     * pseudo-code:
     *     l_cone = sum over i with c_i = 1 of p( h_i )
     *
     * @param penalties     p( h_i ) of the four feet, order FL, FR, RL, RR.
     * @param contactFlags  Planned contact flags at this time.
     * @return              l_cone, a cost.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )]]
    double computeCombinedFrictionConeCost( const std::array<double, 4> & penalties,
                                    const ContactFlags &          contactFlags );


    // 3. Cost over the horizon

    /**
     * Compute the cost over the horizon from the stage costs at the nodes.
     *
     * pseudo-code:
     *     J = sum over k = 0, ..., N - 1 of dt_k * l_k        (no terminal cost)
     *
     * @param stageCosts  l_k = l + l_cone (+ l_swing) at each node, size N.
     * @param timeSteps   s, dt_k = t_(k+1) - t_k, size N.
     * @return            J, the cost of the horizon.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )]]
    double computeHorizonCost( const std::vector<double> & stageCosts, 
                               const std::vector<double> & timeSteps ); //TODO: Review this


}  // namespace terrain_aware_legged_mpc
