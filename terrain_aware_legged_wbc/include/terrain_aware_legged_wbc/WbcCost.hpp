/**
 * @file WbcCost.hpp
 * @brief Declarations of the WBC cost: the desired model from the MPC policy, the three tasks (base
 *        acceleration, swing foot, contact force) and their weighting. The MPC and WBC are two nodes,
 *        so x*( t ), u*( t ) and mode*( t ) come from the WBC node evaluating the received mpc_policy
 *        message at its own tick.
 */

#pragma once

#include <array>

#include <Eigen/Dense>

#include <pinocchio/multibody/fwd.hpp>

#include "terrain_aware_legged_wbc/WbcConstraints.hpp"


namespace terrain_aware_legged_wbc{


    /**
     * Represents the rigid-body model evaluated at the desired state ( q*, qdot* ) reconstructed from the policy sample,
     * used by the desired motion and the swing-foot task.
     *
     * Built once per tick by computeDesiredModelTerms on the desired model's own data; vectors are in odom axes, feet
     * ordered FL, FR, RL, RR.
     *
     * @see ../../pseudocode/WbcCost.md
     */
    struct DesiredModelTerms{

        /// Centroidal momentum matrix A_G( q* ), shape ( 6, 18 ).
        Eigen::Matrix<double, 6, 18>   centroidalMomentumMatrix;

        /// Centroidal momentum matrix rate Adot_G( q*, qdot* ), shape ( 6, 18 ).
        Eigen::Matrix<double, 6, 18>   centroidalMomentumMatrixRate;

        /// Desired centre of mass p_G*, m, odom frame.
        Eigen::Vector3d                comPosition;

        /// Desired foot positions p_i* = FK_i( q* ), m, odom frame.
        std::array<Eigen::Vector3d, 4> footPositions;

        /// Desired foot velocities pdot_i* = J_i( q* ) qdot*, m/s, odom frame.
        std::array<Eigen::Vector3d, 4> footVelocities;
    };


    // 1. Desired model

    /**
     * Compute the desired configuration from the planned centroidal state.
     *
     * pseudo-code:
     *     q_star = x_star.segment( 6, 18 )        (base position, ZYX Euler angles, 12 joints)
     *
     * @param plannedState  x*( t ), the planned centroidal state at the WBC tick, shape (24,).
     * @return              q*, shape (18,).
     */
    Eigen::VectorXd getDesiredConfigurationFromPlannedState( const Eigen::VectorXd & plannedState );

    /**
     * Compute the desired base velocity from the planned normalized momentum and joint rates.
     *
     * pseudo-code:
     *     v_b* = inverse( A_b ) * ( m * h_bar* - A_j * qdot_j* )
     *
     *     robust alternative: A_b.partialPivLu().solve( ... ); runWbc checks rank and rcond of A_b first
     *
     * @param normalizedMomentum  h_bar* = h_G / m, shape (6,), m/s then m^2/s, odom.
     * @param jointVelocity       qdot_j*, rad/s.
     * @param map                 A_G( q* ), shape (6, 18).
     * @param mass                kg, m.
     * @return                    v_b*, odom m/s then ZYX rad/s.
     */
    Eigen::Matrix<double, 6, 1> computeDesiredBaseVelocity( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                                            const Eigen::Matrix<double, 12, 1> & jointVelocity,
                                                            const Eigen::Matrix<double, 6, 18> & map,
                                                            double                               mass );

    /**
     * Compute the centroidal momentum matrix rate.
     *
     * pseudo-code:
     *     Adot_G = ( A_G( q + h v ) - A_G( q - h v ) ) / ( 2 h ),  h = 1e-6 s      (pinocchio::computeCentroidalMap)
     *     data.Ag = A_G( q )
     *
     *     Design change (2026-12-06): the design used pinocchio::dccrba's data.dAg. On the translation + ZYX composite
     *     root of the OCS2 model, dAg (and computeCentroidalMapTimeVariation) disagree with the derivative of A_G
     *     (max entry error 7, |( dAg - Adot ) v| = 1.2), while on a free-flyer model they agree to 1e-9.
     *
     * @param model  Pinocchio model.
     * @param data   Pinocchio data, overwritten (data.Ag is also set).
     * @param q      Generalized position, shape (18,).
     * @param v      Generalized velocity, shape (18,).
     * @return       Adot_G, shape (6, 18).
     */
    Eigen::Matrix<double, 6, 18> computeCentroidalMomentumMatrixRate( const pinocchio::Model & model,
                                                                      pinocchio::Data &        data,
                                                                      const Eigen::VectorXd &  q,
                                                                      const Eigen::VectorXd &  v );

    /**
     * Compute the centre of mass.
     *
     * pseudo-code:
     *     p_G = pinocchio::centerOfMass( model, data, q )
     *
     * @param model  Pinocchio model.
     * @param data   Pinocchio data, overwritten.
     * @param q      Generalized position, shape (18,).
     * @return       m, p_G, odom.
     */
    Eigen::Vector3d computeCenterOfMass( const pinocchio::Model & model,
                                         pinocchio::Data &        data,
                                         const Eigen::VectorXd &  q );


    /**
     * Compute the desired generalized velocity from the planned state and input.
     *
     * pseudo-code:
     *     A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
     *     qdot_j_star = u_star.segment( 12, 12 )
     *
     *     qdot_b_star = A_b.inverse() * ( m * x_star.segment( 0, 6 ) - A_j * qdot_j_star )
     *
     *     return [ qdot_b_star, qdot_j_star ]
     *
     * @param plannedState              x*( t ), shape (24,); its first six entries are h_G / m.
     * @param plannedInput              u*( t ), shape (24,): four contact forces, then joint velocities.
     * @param centroidalMomentumMatrix  A_G( q* ), from pinocchio::computeCentroidalMap.
     * @param totalMass                 kg, m.
     * @return                          qdot*, shape (18,).
     */
    Eigen::VectorXd computeDesiredGeneralizedVelocity( const Eigen::VectorXd &              plannedState,
                                            const Eigen::VectorXd &              plannedInput,
                                            const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                            double                               totalMass );

    /**
     * Compute the model terms at the desired state.
     *
     * pseudo-code:
     *     pinocchio::forwardKinematics( model, data, q_star, qdot_star )
     *     pinocchio::computeJointJacobians( model, data, q_star )
     *     pinocchio::updateFramePlacements( model, data )
     *
     *     pinocchio::dccrba( model, data, q_star, qdot_star )
     *     A_G    = data.Ag
     *     Adot_G = data.dAg
     *     p_G    = pinocchio::centerOfMass( model, data, q_star )
     *
     *     for each foot i ( FL, FR, RL, RR ):
     *         p_i_star    = data.oMf[ footFrame_i ].translation()
     *         pdot_i_star = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED ) * qdot_star
     *
     *     Implementation: Adot_G from computeCentroidalMomentumMatrixRate (central difference, not dccrba) and
     *     centerOfMass run first and the kinematics pass last, so the frame Jacobians are read from fresh joint
     *     Jacobians (checked in TestWbcModel).
     *
     * @param model     Pinocchio model of the robot.
     * @param data      Pinocchio data for the desired state, kept apart from the measured one.
     * @param qStar     q*, Pinocchio order.
     * @param qdotStar  qdot*, Pinocchio order.
     * @return          A_G, Adot_G, p_G*, p_i*, pdot_i*.
     */
    DesiredModelTerms computeDesiredModelTerms( const pinocchio::Model & model,
                                                pinocchio::Data &        data,
                                                const Eigen::VectorXd &  qStar,
                                                const Eigen::VectorXd &  qdotStar );

    /**
     * Compute the desired linear momentum rate from the planned contact forces.
     *
     * pseudo-code:
     *     hdot_lin* = m g_W + sum_i f_i*
     *
     * @param plannedInput  u*, shape (24,); forces in its first 12 entries, N, odom.
     * @param totalMass     kg, m.
     * @param gravity       g_W, m/s^2, odom.
     * @return              N, hdot_lin*.
     */
    Eigen::Vector3d computeDesiredLinearMomentumRate( const Eigen::VectorXd & plannedInput,
                                                      double                  totalMass,
                                                      const Eigen::Vector3d & gravity );

    /**
     * Compute the desired angular momentum rate about the CoM from the planned contact forces.
     *
     * pseudo-code:
     *     hdot_ang* = sum_i ( p_i* - p_G* ) x f_i*
     *
     * @param plannedInput          u*, shape (24,).
     * @param desiredFootPositions  p_i*, m, odom.
     * @param desiredComPosition    p_G*, m, odom.
     * @return                      N m, hdot_ang*.
     */
    Eigen::Vector3d computeDesiredAngularMomentumRate( const Eigen::VectorXd &                plannedInput,
                                                       const std::array<Eigen::Vector3d, 4> & desiredFootPositions,
                                                       const Eigen::Vector3d &                desiredComPosition );


    /**
     * Compute the desired centroidal momentum rate from the planned contact forces.
     *
     * pseudo-code:
     *     hdot_lin = m * g
     *     hdot_ang = 0
     *
     *     for each foot i:
     *         f_i       = u_star.segment( 3*i, 3 )
     *         hdot_lin += f_i
     *         hdot_ang += ( p_i_star - p_G_star ).cross( f_i )
     *
     *     return [ hdot_lin, hdot_ang ]
     *
     * @param plannedInput          u*( t ), shape (24,).
     * @param desiredFootPositions  p_i*, m, odom.
     * @param desiredComPosition    p_G*, m, odom.
     * @param totalMass             kg, m.
     * @return                      hdot_G*, shape (6,): linear rate (N), then angular rate about the CoM (N m); unnormalized.
     */
    Eigen::Matrix<double, 6, 1> computeDesiredCentroidalMomentumRateFromPlannedContactForces( const Eigen::VectorXd &                plannedInput,
                                                            const std::array<Eigen::Vector3d, 4> & desiredFootPositions,
                                                            const Eigen::Vector3d &                desiredComPosition,
                                                            double                                 totalMass );

    /**
     * Compute the desired joint acceleration by a backward difference of the planned joint velocity.
     *
     * pseudo-code:
     *     qddot_j_star = ( qdot_j_star - qdot_j_star_prev ) / dt
     *
     *     qdot_j_star_prev = qdot_j_star        (history; reset to qdot_j_star at startup and on a new reset epoch)
     *
     *     return qddot_j_star
     *
     * @param desiredJointVelocity          rad/s, qdot_j*( t ) = u*( t )[ 12 : 24 ].
     * @param previousDesiredJointVelocity  rad/s, qdot_j*( t_prev ); read only (updateDesiredJointVelocityHistory owns the history).
     * @param period                        s, dt = t - t_prev between the two admitted samples; positive.
     * @return                              rad/s^2, qddot_j*.
     */
    Eigen::Matrix<double, 12, 1> computeDesiredJointAcceleration( const Eigen::Matrix<double, 12, 1> & desiredJointVelocity,
                                                                  const Eigen::Matrix<double, 12, 1> & previousDesiredJointVelocity,
                                                                  double                               period );

    /**
     * Compute the desired base acceleration that reproduces the planned momentum rate.
     *
     * pseudo-code:
     *     A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
     *
     *     qddot_b_star = A_b.inverse() * ( hdot_G_star - Adot_G * qdot_star - A_j * qddot_j_star )
     *
     * @param desiredMomentumRate           hdot_G*, shape (6,), N then N m.
     * @param centroidalMomentumMatrix      A_G( q* ).
     * @param centroidalMomentumMatrixRate  Adot_G( q*, qdot* ).
     * @param desiredVelocity               qdot*, shape (18,).
     * @param desiredJointAcceleration      qddot_j*, shape (12,).
     * @return                              qddot_b*, shape (6,): base linear acceleration (m/s^2, odom), then ZYX angle
     *                                      accelerations (rad/s^2).
     */
    Eigen::Matrix<double, 6, 1> computeDesiredBaseAcceleration( const Eigen::Matrix<double, 6, 1> &  desiredMomentumRate,
                                                                const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                                                const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrixRate,
                                                                const Eigen::VectorXd &              desiredVelocity,
                                                                const Eigen::Matrix<double, 12, 1> & desiredJointAcceleration );


    // 2. Tasks

    /**
     * Build the base acceleration task, qddot_b = qddot_b*.
     *
     * pseudo-code:
     *     A = zeros( 6, 42 )
     *     A.block( 0, 0, 6, 6 ) = I_6
     *
     *     b = qddot_b_star
     *
     *     return Task{ A, b }
     *
     * @param desiredBaseAcceleration  qddot_b*, shape (6,).
     * @return                         6 task rows.
     */
    Task buildBaseAccelerationTrackingTask( const Eigen::Matrix<double, 6, 1> & desiredBaseAcceleration );

    /**
     * Compute the commanded acceleration of a swing foot (Cartesian PD).
     *
     * pseudo-code:
     *     a_cmd = kp * ( p_i_star - p_i ) + kd * ( pdot_i_star - pdot_i )        (no feedforward pddot_i_star)
     *
     * @param desiredFootPosition  m, p_i*, odom.
     * @param desiredFootVelocity  m/s, pdot_i*, odom.
     * @param footPosition         m, p_i, measured, odom.
     * @param footVelocity         m/s, pdot_i, measured, odom.
     * @param kp                   1/s^2, position gain (350 on the Go2).
     * @param kd                   1/s, velocity gain (37 on the Go2).
     * @return                     m/s^2, a_cmd_i.
     */
    Eigen::Vector3d computeSwingFootAccelerationCommand( const Eigen::Vector3d & desiredFootPosition,
                                                         const Eigen::Vector3d & desiredFootVelocity,
                                                         const Eigen::Vector3d & footPosition,
                                                         const Eigen::Vector3d & footVelocity,
                                                         double                  kp,
                                                         double                  kd );

    /**
     * Build the swing foot task, J_i qddot = a_cmd_i - Jdot_i qdot for each swing foot.
     *
     * pseudo-code:
     *     A = zeros( 3*( 4 - N_st ), 42 ), b = zeros( 3*( 4 - N_st ) )
     *
     *     row = 0
     *     for each foot i with c_i = 0:
     *         A.block( row, 0, 3, 18 ) = J_i
     *         b.segment( row, 3 )      = a_cmd_i - JdotQdot_i
     *         row += 3
     *
     *     return Task{ A, b }
     *
     * @param measured              Model terms at the measured state.
     * @param accelerationCommands  m/s^2, a_cmd_i for each foot; only swing feet are read.
     * @param contactFlags          Contact flags of the planned mode at the current time.
     * @return                      3 ( 4 - N_st ) task rows.
     */
    Task buildSwingFootAccelerationTrackingTask( const MeasuredModelTerms &              measured,
                             const std::array<Eigen::Vector3d, 4> &  accelerationCommands,
                             const ContactFlags &                    contactFlags );

    /**
     * Build the contact force task, f = f*.
     *
     * pseudo-code:
     *     A = zeros( 12, 42 )
     *     A.block( 0, 18, 12, 12 ) = I_12
     *
     *     b = u_star.segment( 0, 12 )
     *
     *     return Task{ A, b }
     *
     * @param plannedInput  u*( t ), shape (24,).
     * @return              12 task rows.
     */
    Task buildContactForceTrackingTask( const Eigen::VectorXd & plannedInput );


    // 3. Weighting

    /**
     * Build a weighted task: both sides scaled by sqrt( w ), so its cost is w || A z - b ||^2.
     *
     * pseudo-code:
     *     s = sqrt( w_r )
     *
     *     return Task{ s * A_r, s * b_r }
     *
     * @param task    The task ( A_r, b_r ).
     * @param weight  w_r >= 0, the cost weight; no approved Go2 value (tuning_config.yaml lists task.info's equivalents
     *                swing foot 1e4, base acceleration 1, contact force 0.0025 for comparison).
     * @return        The weighted task.
     */
    Task computeWeightedTask( const Task & task, double weight );


}  // namespace terrain_aware_legged_wbc
