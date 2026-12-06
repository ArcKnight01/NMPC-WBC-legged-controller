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


    /** Planned contact of each foot, order FL, FR, RL, RR; true in stance. */
    using ContactFlags = std::array<bool, 4>;

    /** Rows A z = b: a hard equality, or a task whose squared error is minimized. */
    struct Task{
        Eigen::MatrixXd A;    // shape ( rows, 42 )
        Eigen::VectorXd b;    // shape ( rows, )
    };

    /** Rows A z <= b. */
    struct InequalityTask{
        Eigen::MatrixXd A;    // shape ( rows, 42 )
        Eigen::VectorXd b;    // shape ( rows, )
    };

    /** Bounds lower <= z <= upper on the decision vector. */
    struct VariableBounds{
        Eigen::Matrix<double, 42, 1> lower;
        Eigen::Matrix<double, 42, 1> upper;
    };

    /** Model terms at the measured state, used by the constraints and the swing task. */
    struct MeasuredModelTerms{
        Eigen::Matrix<double, 18, 18> massMatrix;         // M( q )
        Eigen::Matrix<double, 18, 1>  nonlinearEffects;   // b( q, qdot ): Coriolis, centrifugal, gravity
        Eigen::Matrix<double, 12, 18> footJacobian;       // J, four 3x18 foot Jacobians, world-aligned, FL, FR, RL, RR
        Eigen::Matrix<double, 12, 1>  footJacobianRateTimesVelocity;    // Jdot qdot, same order
        std::array<Eigen::Vector3d, 4> footPositions;     // p_i, odom
        std::array<Eigen::Vector3d, 4> footVelocities;    // pdot_i = J_i qdot, odom
    };


    // 1. Measured model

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
     *     pinocchio::computeJointJacobiansTimeVariation( model, data, q, qdot )
     *     for each foot i ( FL, FR, RL, RR ):
     *         J_i    = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
     *         Jdot_i = rows 0:3 of pinocchio::getFrameJacobianTimeVariation( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
     *         J.rows( 3*i, 3 )           = J_i
     *         JdotQdot.segment( 3*i, 3 ) = Jdot_i * qdot
     *         p_i    = data.oMf[ footFrame_i ].translation()
     *         pdot_i = J_i * qdot
     *
     * @param model  Pinocchio model of the robot (floating base, 12 joints).
     * @param data   Pinocchio data, overwritten.
     * @param q      Measured generalized position, Pinocchio order, from odometry and joint states.
     * @param qdot   Measured generalized velocity, Pinocchio order.
     * @return       M, b, J, Jdot qdot, foot positions and velocities.
     */
    Eigen::Matrix<double,18,18> computeMassMatrix(const pinocchio::Model &model, pinocchio::Data &data, const Eigen::VectorXd &q);
    Eigen::VectorXd computeNonlinearEffects(const pinocchio::Model &model, pinocchio::Data &data, const Eigen::VectorXd &q, const Eigen::VectorXd &v);
    Eigen::Vector3d computeFootPosition(const pinocchio::Data &data, pinocchio::FrameIndex frame);
    Eigen::Matrix<double,3,18> computeFootJacobian(const pinocchio::Model &model, pinocchio::Data &data, pinocchio::FrameIndex frame);
    Eigen::Vector3d computeFootVelocity(const Eigen::Matrix<double,3,18> &jacobian, const Eigen::VectorXd &velocity);
    Eigen::Vector3d computeFootJacobianRateTimesVelocity(const pinocchio::Model &model, pinocchio::Data &data, pinocchio::FrameIndex frame, const Eigen::VectorXd &velocity);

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
