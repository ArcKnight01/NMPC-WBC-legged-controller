/**
 * @file WbcConstraints.hpp
 * @brief Declarations of the WBC hard constraints on z = ( qddot, f, tau ) in R^42, from the model
 *        evaluated at the measured state: floating-base dynamics, stance no-acceleration, swing zero
 *        force, friction pyramid and torque limits. Also the task and row types shared by the WBC.
 */

#pragma once

#include <array>

#include <Eigen/Dense>

#include <pinocchio/multibody/fwd.hpp>


namespace terrain_aware_legged_wbc{


    /// Planned contact of each foot, order FL, FR, RL, RR; true in stance.
    using ContactFlags = std::array<bool, 4>;

    /**
     * Represents a block of linear rows A z = b on the decision vector z = ( qddot, f, tau ) in R^42.
     *
     * The same type carries a hard equality constraint and a soft task, whose squared residual || A z - b ||^2 the QP
     * minimizes after scaling by sqrt( w ).
     *
     * @see ../../pseudocode/WbcConstraints.md
     */
    struct Task{

        /// Row matrix acting on z = ( qddot, f, tau ), shape ( rows, 42 ).
        Eigen::MatrixXd A;

        /// Right-hand side of A z = b, shape ( rows, ).
        Eigen::VectorXd b;
    };

    /**
     * Represents a block of one-sided linear rows A z <= b on the decision vector z = ( qddot, f, tau ).
     *
     * @see ../../pseudocode/WbcConstraints.md
     */
    struct InequalityTask{

        /// Row matrix acting on z = ( qddot, f, tau ), shape ( rows, 42 ).
        Eigen::MatrixXd A;

        /// Upper side of A z <= b, shape ( rows, ).
        Eigen::VectorXd b;
    };

    /**
     * Represents the independent bounds lower <= z <= upper on the decision vector z = ( qddot, f, tau ).
     *
     * Only the 12 torques are bounded; qpOASES treats +-qpOASES::INFTY as no bound.
     *
     * @see ../../pseudocode/WbcConstraints.md
     */
    struct VariableBounds{

        /// Lower bound on z = ( qddot, f, tau ), -qpOASES::INFTY where unbounded; -tau_max on the 12 torques.
        Eigen::Matrix<double, 42, 1> lower;

        /// Upper bound on z, qpOASES::INFTY where unbounded; tau_max on the 12 torques.
        Eigen::Matrix<double, 42, 1> upper;
    };

    /**
     * Represents the rigid-body model evaluated at the measured state ( q, qdot ), used by the hard constraints and the
     * swing-foot task.
     *
     * Built once per tick by computeMeasuredModelTerms; vectors and Jacobian rows are in odom axes, feet ordered FL,
     * FR, RL, RR.
     *
     * @see ../../pseudocode/WbcConstraints.md
     */
    struct MeasuredModelTerms{

        /// Joint-space mass matrix M( q ), shape ( 18, 18 ).
        Eigen::Matrix<double, 18, 18> massMatrix;

        /// Nonlinear effects b( q, qdot ): Coriolis, centrifugal and gravity terms, shape ( 18, ).
        Eigen::Matrix<double, 18, 1>  nonlinearEffects;

        /// Stacked foot Jacobian J: four 3x18 translational Jacobians, world-aligned, order FL, FR, RL, RR.
        Eigen::Matrix<double, 12, 18> footJacobian;

        /// Drift Jdot qdot of the stacked foot Jacobian, m/s^2, same foot order.
        Eigen::Matrix<double, 12, 1>  footJacobianRateTimesVelocity;

        /// Measured foot positions p_i, m, odom frame.
        std::array<Eigen::Vector3d, 4> footPositions;

        /// Measured foot velocities pdot_i = J_i qdot, m/s, odom frame.
        std::array<Eigen::Vector3d, 4> footVelocities;
    };


    // 1. Measured model

    /**
     * Compute the joint-space mass matrix.
     *
     * pseudo-code:
     *     M = pinocchio::crba( model, data, q ), upper triangle mirrored to the lower
     *
     * @param model  Pinocchio model.
     * @param data   Pinocchio data, overwritten.
     * @param q      Generalized position, shape (18,).
     * @return       M, shape (18, 18); row units N (translation) or N m (rotation, joints) per column acceleration.
     */
    Eigen::Matrix<double, 18, 18> computeMassMatrix( const pinocchio::Model & model,
                                                     pinocchio::Data &        data,
                                                     const Eigen::VectorXd &  q );

    /**
     * Compute the nonlinear effects (gravity, Coriolis, centrifugal).
     *
     * pseudo-code:
     *     b = pinocchio::nonLinearEffects( model, data, q, v )
     *
     * @param model  Pinocchio model.
     * @param data   Pinocchio data, overwritten.
     * @param q      Generalized position, shape (18,).
     * @param v      Generalized velocity, shape (18,).
     * @return       b, shape (18,): N on rows 0-2 (base translation), N m on rows 3-17.
     */
    Eigen::VectorXd computeNonlinearEffects( const pinocchio::Model & model,
                                             pinocchio::Data &        data,
                                             const Eigen::VectorXd &  q,
                                             const Eigen::VectorXd &  v );

    /**
     * Get a foot position from the prepared frame placements.
     *
     * pseudo-code:
     *     p_i = data.oMf[ frame ].translation()
     *
     * @param data   Pinocchio data with updated frame placements.
     * @param frame  Foot frame index.
     * @return       Foot position p_i, m, odom frame.
     */
    Eigen::Vector3d computeFootPosition( const pinocchio::Data & data,
                                         pinocchio::FrameIndex   frame );

    /**
     * Compute a foot's translational Jacobian, LOCAL_WORLD_ALIGNED (foot origin, odom axes).
     *
     * pseudo-code:
     *     J_i = rows 0:3 of pinocchio::getFrameJacobian( model, data, frame, LOCAL_WORLD_ALIGNED )
     *
     * @param model  Pinocchio model.
     * @param data   Pinocchio data with prepared joint Jacobians (mutable: Pinocchio's getter requires it).
     * @param frame  Foot frame index.
     * @return       J_i, shape (3, 18), m/s per generalized rate.
     */
    Eigen::Matrix<double, 3, 18> computeFootJacobian( const pinocchio::Model & model,
                                                      pinocchio::Data &        data,
                                                      pinocchio::FrameIndex    frame );

    /**
     * Compute a foot velocity.
     *
     * pseudo-code:
     *     pdot_i = J_i * v
     *
     * @param jacobian  J_i, shape (3, 18).
     * @param velocity  v, shape (18,).
     * @return          Foot velocity pdot_i, m/s, odom axes.
     */
    Eigen::Vector3d computeFootVelocity( const Eigen::Matrix<double, 3, 18> & jacobian,
                                         const Eigen::VectorXd &              velocity );

    /**
     * Compute a foot's Jacobian time variation times the velocity (the drift d_i of J_i a + d_i).
     *
     * pseudo-code:
     *     a_bias   = pinocchio::getFrameAcceleration( model, data, frame, LOCAL_WORLD_ALIGNED ).linear()   (at a = 0)
     *     [ pdot_i; omega_i ] = pinocchio::getFrameJacobian( model, data, frame, LOCAL_WORLD_ALIGNED ) * v
     *     d_i      = a_bias + omega_i x pdot_i        (classical foot acceleration at a = 0, so J_i a + d_i = pddot_i)
     *
     *     Design change (2026-12-06): the design used rows 0:3 of getFrameJacobianTimeVariation( LOCAL_WORLD_ALIGNED ) * v.
     *     On the translation + ZYX composite root of the OCS2 model that product disagrees with the finite difference
     *     d/dt( J_i( q + t v ) ) v by up to 0.24 m/s^2, while the classical acceleration above matches it to 1e-9.
     *
     * @param model     Pinocchio model.
     * @param data      Pinocchio data after forwardKinematics( q, v, 0 ), computeJointJacobians and updateFramePlacements.
     * @param frame     Foot frame index.
     * @param velocity  v, shape (18,).
     * @return          m/s^2, d_i, odom.
     */
    Eigen::Vector3d computeFootJacobianRateTimesVelocity( const pinocchio::Model & model,
                                                          pinocchio::Data &        data,
                                                          pinocchio::FrameIndex    frame,
                                                          const Eigen::VectorXd &  velocity );


    /**
     * Compute the model terms at the measured state.
     *
     * pseudo-code:
     *     pinocchio::forwardKinematics( model, data, q, qdot )
     *     pinocchio::computeJointJacobians( model, data, q )
     *     pinocchio::updateFramePlacements( model, data )
     *
     *     M = pinocchio::crba( model, data, q )        (upper triangle only: copy it to the lower triangle)
     *     b = pinocchio::nonLinearEffects( model, data, q, qdot )
     *
     *     pinocchio::computeJointJacobians( model, data, q );  pinocchio::forwardKinematics( model, data, q, qdot, 0 )
     *     for each foot i ( FL, FR, RL, RR ):
     *         J_i    = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
     *         J.rows( 3*i, 3 )           = J_i
     *         JdotQdot.segment( 3*i, 3 ) = computeFootJacobianRateTimesVelocity( footFrame_i, qdot )   (classical drift;
     *                                      replaces Jdot_i * qdot from getFrameJacobianTimeVariation, see that function)
     *         p_i    = data.oMf[ footFrame_i ].translation()
     *         pdot_i = J_i * qdot
     *
     * @param model  Pinocchio model of the robot (floating base, 12 joints).
     * @param data   Pinocchio data, overwritten.
     * @param q      Measured generalized position, Pinocchio order, from odometry and joint states.
     * @param qdot   Measured generalized velocity, Pinocchio order.
     * @return       M, b, J, Jdot qdot, foot positions and velocities.
     */
    MeasuredModelTerms computeMeasuredModelTerms( const pinocchio::Model & model,
                                                  pinocchio::Data &        data,
                                                  const Eigen::VectorXd &  q,
                                                  const Eigen::VectorXd &  qdot );


    // 2. Equality constraints

    /**
     * Build the floating-base dynamics constraint, M qddot + b = S^T tau + J^T f.
     *
     * pseudo-code:
     *     A = zeros( 18, 42 )
     *     A.block( 0, 0, 18, 18 )  =  M
     *     A.block( 0, 18, 18, 12 ) = -J^T
     *     A.block( 6, 30, 12, 12 ) = -I_12        (-S^T: the base rows have no actuation)
     *
     *     b = -b_nle
     *
     *     return Task{ A, b }
     *
     * @param measured  Model terms at the measured state.
     * @return          18 equality rows.
     */
    Task buildRigidBodyDynamicsConstraint( const MeasuredModelTerms & measured );

    /**
     * Build the stance no-acceleration constraint, J_i qddot = -Jdot_i qdot for each stance foot.
     *
     * pseudo-code:
     *     N_st = number of feet with c_i = 1
     *     A = zeros( 3*N_st, 42 ), b = zeros( 3*N_st )
     *
     *     row = 0
     *     for each foot i with c_i = 1:
     *         A.block( row, 0, 3, 18 ) =  J_i
     *         b.segment( row, 3 )      = -JdotQdot_i
     *         row += 3
     *
     *     return Task{ A, b }
     *
     * @param measured      Model terms at the measured state.
     * @param contactFlags  Contact flags of the planned mode at the current time.
     * @return              3 N_st equality rows.
     */
    Task buildPlannedStanceZeroAccelerationConstraint( const MeasuredModelTerms & measured, const ContactFlags & contactFlags );

    /**
     * Build the swing zero-force constraint, f_i = 0 for each swing foot.
     *
     * pseudo-code:
     *     A = zeros( 3*( 4 - N_st ), 42 ), b = zeros( 3*( 4 - N_st ) )
     *
     *     row = 0
     *     for each foot i with c_i = 0:
     *         A.block( row, 18 + 3*i, 3, 3 ) = I_3        (E_i)
     *         row += 3
     *
     *     return Task{ A, b }
     *
     * @param contactFlags  Contact flags of the planned mode at the current time.
     * @return              3 ( 4 - N_st ) equality rows.
     */
    Task buildPlannedSwingZeroForceConstraint( const ContactFlags & contactFlags );


    // 3. Inequality constraints and bounds

    /**
     * Build the friction pyramid matrix in the contact frame.
     *
     * pseudo-code:
     *     mu_tilde = mu / sqrt( 2 )
     *
     *     D = [  1,  0, -mu_tilde ]        (+t1 face)
     *         [ -1,  0, -mu_tilde ]        (-t1 face)
     *         [  0,  1, -mu_tilde ]        (+t2 face)
     *         [  0, -1, -mu_tilde ]        (-t2 face)
     *         [  0,  0, -1        ]        (f_n >= 0)
     *
     * @param frictionCoefficient  mu, Coulomb friction coefficient (0.3 on the Go2).
     * @return                     D, shape (5, 3); the pyramid lies inside the Coulomb cone.
     */
    Eigen::Matrix<double, 5, 3> computeFrictionPyramidMatrix( double frictionCoefficient );

    /**
     * Build the outer friction pyramid matrix in the contact frame (legubiao's WbcBase pyramid).
     *
     * pseudo-code:
     *     D = [  1,  0, -mu ]        (+t1 face)
     *         [ -1,  0, -mu ]        (-t1 face)
     *         [  0,  1, -mu ]        (+t2 face)
     *         [  0, -1, -mu ]        (-t2 face)
     *         [  0,  0, -1  ]        (f_n >= 0)
     *
     * @param frictionCoefficient  mu, Coulomb friction coefficient (0.3 on the Go2).
     * @return                     D, shape (5, 3); the pyramid encloses the Coulomb cone.
     */
    Eigen::Matrix<double, 5, 3> computeOuterFrictionPyramidMatrix( double frictionCoefficient );

    /**
     * Build the friction pyramid constraint, D R_WC_i^T f_i <= 0 for each stance foot.
     *
     * pseudo-code:
     *     A = zeros( 5*N_st, 42 ), b = zeros( 5*N_st )
     *
     *     row = 0
     *     for each foot i with c_i = 1:
     *         A.block( row, 18 + 3*i, 5, 3 ) = D * R_WC_i^T
     *         row += 5
     *
     *     return InequalityTask{ A, b }        (A z <= b)
     *
     * @param D              Friction pyramid matrix, shape (5, 3).
     * @param contactFrames  R_WC_i = [ t1 t2 n ] of each foot, odom; identity gives the world-aligned pyramid.
     * @param contactFlags   Contact flags of the planned mode at the current time.
     * @return               5 N_st inequality rows.
     */
    InequalityTask buildPlannedStanceFrictionPyramidConstraint( const Eigen::Matrix<double, 5, 3> &     D,
                                                   const std::array<Eigen::Matrix3d, 4> &  contactFrames,
                                                   const ContactFlags &                    contactFlags );

    /**
     * Build the torque limit bounds on z.
     *
     * pseudo-code:
     *     lower = -qpOASES::INFTY * ones( 42 ), upper = qpOASES::INFTY * ones( 42 )
     *
     *     lower.segment( 30, 12 ) = -tau_max
     *     upper.segment( 30, 12 ) =  tau_max
     *
     *     return VariableBounds{ lower, upper }
     *
     * @param torqueLimits  N*m, tau_max, order FL, FR, RL, RR (hip, thigh, calf); Go2 23.7, 23.7, 35.5.
     * @return              Bounds on z; unbounded for qddot and f.
     */
    VariableBounds buildTorqueLimitBounds( const Eigen::Matrix<double, 12, 1> & torqueLimits );


}  // namespace terrain_aware_legged_wbc
