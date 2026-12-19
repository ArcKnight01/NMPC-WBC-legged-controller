/**
 * @file WbcConstraints.cpp
 * @brief Definitions of the WBC measured model terms and hard constraints: dynamics, stance no-acceleration, swing zero
 *        force, friction pyramid and torque limits.
 */

#include "terrain_aware_legged_wbc/WbcConstraints.hpp"
#include <cmath>
#include <qpOASES.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>


namespace terrain_aware_legged_wbc{


    Eigen::Matrix<double, 18, 18> computeMassMatrix( const pinocchio::Model & model,
                                                     pinocchio::Data &        data,
                                                     const Eigen::VectorXd &  q )
    {


        // pseudo-code:
        //     M = crba( q ), upper triangle mirrored to the lower


        return pinocchio::crba( model, data, q ).selfadjointView<Eigen::Upper>();
    }


    Eigen::VectorXd computeNonlinearEffects( const pinocchio::Model & model,
                                             pinocchio::Data &        data,
                                             const Eigen::VectorXd &  q,
                                             const Eigen::VectorXd &  v )
    {


        // pseudo-code:
        //     b = nonLinearEffects( q, v )        (gravity, Coriolis, centrifugal)


        return pinocchio::nonLinearEffects( model, data, q, v );
    }


    Eigen::Vector3d computeFootPosition( const pinocchio::Data & data,
                                         pinocchio::FrameIndex   frame )
    {


        // pseudo-code:
        //     p_i = oMf[ foot ].translation        (prepared frame placement, odom)


        return data.oMf[ frame ].translation();
    }


    Eigen::Matrix<double, 3, 18> computeFootJacobian( const pinocchio::Model & model,
                                                      pinocchio::Data &        data,
                                                      pinocchio::FrameIndex    frame )
    {


        // pseudo-code:
        //     J_i = linear rows of the LOCAL_WORLD_ALIGNED frame Jacobian (prepared joint Jacobians)


        Eigen::Matrix<double, 6, 18> jacobian = Eigen::Matrix<double, 6, 18>::Zero();
        pinocchio::getFrameJacobian( model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED, jacobian );


        return jacobian.topRows<3>();
    }


    Eigen::Vector3d computeFootVelocity( const Eigen::Matrix<double, 3, 18> & jacobian,
                                         const Eigen::VectorXd &              velocity )
    {


        // pseudo-code:
        //     pdot_i = J_i * v


        return jacobian * velocity;
    }


    Eigen::Vector3d computeFootJacobianRateTimesVelocity( const pinocchio::Model & model,
                                                          pinocchio::Data &        data,
                                                          pinocchio::FrameIndex    frame,
                                                          const Eigen::VectorXd &  velocity )
    {


        // pseudo-code:
        //     a_bias = linear part of the frame's spatial acceleration at a = 0 (LOCAL_WORLD_ALIGNED)
        //     omega_i, pdot_i = frame Jacobian (LOCAL_WORLD_ALIGNED) * v
        //     d_i = a_bias + omega_i x pdot_i                    (classical acceleration of the foot point at a = 0)


        // getFrameJacobianTimeVariation is not used: on the translation + ZYX composite root it disagrees with the
        // finite-difference derivative of J v (TestWbcModel.FootDriftMatchesFiniteDifferenceAlongTheVelocity)
        Eigen::Matrix<double, 6, 18> jacobian = Eigen::Matrix<double, 6, 18>::Zero();
        pinocchio::getFrameJacobian( model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED, jacobian );
        const Eigen::Matrix<double, 6, 1> twist = jacobian * velocity;
        const Eigen::Vector3d             bias  = pinocchio::getFrameAcceleration( model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED ).linear();


        return bias + twist.tail<3>().cross( twist.head<3>() );
    }


    MeasuredModelTerms computeMeasuredModelTerms( const pinocchio::Model & model,
                                                  pinocchio::Data &        data,
                                                  const Eigen::VectorXd &  q,
                                                  const Eigen::VectorXd &  qdot )
    {


        // Reference: contract:wbc-measured-model
        // Companion: ../pseudocode/WbcConstraints.md#computemeasuredmodelterms-pseudocode
        // pseudo-code:
        //     M = computeMassMatrix( q ),  b = computeNonlinearEffects( q, qdot )
        //     pinocchio::computeJointJacobians( model, data, q )
        //     pinocchio::forwardKinematics( model, data, q, qdot, 0 )        (velocities and bias accelerations at a = 0)
        //     pinocchio::updateFramePlacements( model, data )
        //     for each foot i ( FL, FR, RL, RR ):
        //         J_i    = computeFootJacobian( frame_i ),  p_i = computeFootPosition( frame_i )
        //         pdot_i = computeFootVelocity( J_i, qdot ),  d_i = computeFootJacobianRateTimesVelocity( frame_i, qdot )
        //         J.rows( 3 i, 3 ) = J_i,  JdotQdot.segment( 3 i, 3 ) = d_i


        MeasuredModelTerms                terms;
        const std::array<const char *, 4> footFrames = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };
        terms.massMatrix       = computeMassMatrix( model, data, q );
        terms.nonlinearEffects = computeNonlinearEffects( model, data, q, qdot );


        // the dynamics routines leave data in their own state: prepare J, then velocities and bias accelerations
        // (a = 0) at ( q, qdot ), then the frame placements
        pinocchio::computeJointJacobians( model, data, q );
        pinocchio::forwardKinematics( model, data, q, qdot, Eigen::VectorXd::Zero( model.nv ) );
        pinocchio::updateFramePlacements( model, data );


        for ( size_t i = 0; i < footFrames.size(); ++i )
        {
            const pinocchio::FrameIndex        frame    = model.getFrameId( footFrames[ i ] );
            const Eigen::Matrix<double, 3, 18> jacobian = computeFootJacobian( model, data, frame );
            terms.footPositions[ i ]                                   = computeFootPosition( data, frame );
            terms.footVelocities[ i ]                                  = computeFootVelocity( jacobian, qdot );
            terms.footJacobian.middleRows<3>( 3 * i )                  = jacobian;
            terms.footJacobianRateTimesVelocity.segment<3>( 3 * i )    = computeFootJacobianRateTimesVelocity( model, data, frame, qdot );
        }


        return terms;
    }


    Task buildRigidBodyDynamicsConstraint( const MeasuredModelTerms & measured )
    {


        // Reference: eq:wbc-floating-base-eom-constraint
        // Companion: ../pseudocode/WbcConstraints.md#buildrigidbodydynamicsconstraint-pseudocode
        // pseudo-code:
        //     A = zeros( 18, 42 )
        //     A.block( 0, 0, 18, 18 )  =  M
        //     A.block( 0, 18, 18, 12 ) = -J^T
        //     A.block( 6, 30, 12, 12 ) = -I_12        (-S^T: the base rows have no actuation)
        //     b = -b_nle
        //     return Task{ A, b }


        Task task{ Eigen::MatrixXd::Zero( 18, 42 ), -measured.nonlinearEffects };
        task.A.block( 0, 0, 18, 18 ) = measured.massMatrix;
        task.A.block( 0, 18, 18, 12 ) = -measured.footJacobian.transpose();
        task.A.block( 6, 30, 12, 12 ) = -Eigen::Matrix<double, 12, 12>::Identity();
        return task;
    }


    Task buildPlannedStanceZeroAccelerationConstraint( const MeasuredModelTerms & measured, const ContactFlags & contactFlags )
    {


        // Reference: eq:wbc-stance-foot-zero-acceleration
        // Companion: ../pseudocode/WbcConstraints.md#buildplannedstancezeroaccelerationconstraint-pseudocode
        // pseudo-code:
        //     N_st = number of feet with c_i = 1
        //     A = zeros( 3*N_st, 42 ), b = zeros( 3*N_st )
        //     row = 0
        //     for each foot i with c_i = 1:
        //         A.block( row, 0, 3, 18 ) =  J_i
        //         b.segment( row, 3 )      = -JdotQdot_i
        //         row += 3
        //     return Task{ A, b }


        int count = 0;
        for( bool contact : contactFlags ){
            if( contact == true ) ++count;
        }
        Task task{ Eigen::MatrixXd::Zero( 3 * count, 42 ), Eigen::VectorXd::Zero( 3 * count ) };
        int row = 0;
        for( int i = 0; i < 4; ++i ){
            if( contactFlags[ i ] == true ){
                task.A.block( row, 0, 3, 18 ) = measured.footJacobian.middleRows( 3 * i, 3 );
                task.b.segment( row, 3 ) = -measured.footJacobianRateTimesVelocity.segment( 3 * i, 3 );
                row += 3;
            }
        }
        return task;
    }


    Task buildPlannedSwingZeroForceConstraint( const ContactFlags & contactFlags )
    {


        // Reference: eq:wbc-swing-force
        // Companion: ../pseudocode/WbcConstraints.md#buildplannedswingzeroforceconstraint-pseudocode
        // pseudo-code:
        //     A = zeros( 3*( 4 - N_st ), 42 ), b = zeros( 3*( 4 - N_st ) )
        //     row = 0
        //     for each foot i with c_i = 0:
        //         A.block( row, 18 + 3*i, 3, 3 ) = I_3        (E_i)
        //         row += 3
        //     return Task{ A, b }


        int count = 0;
        for( bool contact : contactFlags ){
            if( contact == false ) ++count;
        }
        Task task{ Eigen::MatrixXd::Zero( 3 * count, 42 ), Eigen::VectorXd::Zero( 3 * count ) };
        int row = 0;
        for( int i = 0; i < 4; ++i ){
            if( contactFlags[ i ] == false ){
                task.A.block( row, 18 + 3 * i, 3, 3 ).setIdentity();
                row += 3;
            }
        }
        return task;
    }


    Eigen::Matrix<double, 5, 3> computeFrictionPyramidMatrix( double frictionCoefficient )
    {


        // Reference: eq:wbc-inner-pyramid-matrix
        // Companion: ../pseudocode/WbcConstraints.md#computefrictionpyramidmatrix-pseudocode
        // pseudo-code:
        //     mu_tilde = mu / sqrt( 2 )
        //     D = [  1,  0, -mu_tilde ]        (+t1 face)
        //         [ -1,  0, -mu_tilde ]        (-t1 face)
        //         [  0,  1, -mu_tilde ]        (+t2 face)
        //         [  0, -1, -mu_tilde ]        (-t2 face)
        //         [  0,  0, -1        ]        (f_n >= 0)


        const double mu_tilde = frictionCoefficient / std::sqrt( 2.0 );
        Eigen::Matrix<double, 5, 3> D;
        D << 1, 0, -mu_tilde, -1, 0, -mu_tilde, 0, 1, -mu_tilde, 0, -1, -mu_tilde, 0, 0, -1;
        return D;
    }


    Eigen::Matrix<double, 5, 3> computeOuterFrictionPyramidMatrix( double frictionCoefficient )
    {


        // Reference: eq:wbc-outer-pyramid
        // Companion: ../pseudocode/WbcConstraints.md#computeouterfrictionpyramidmatrix-pseudocode
        // pseudo-code:
        //     D = [  1,  0, -mu ]        (+t1 face)
        //         [ -1,  0, -mu ]        (-t1 face)
        //         [  0,  1, -mu ]        (+t2 face)
        //         [  0, -1, -mu ]        (-t2 face)
        //         [  0,  0, -1  ]        (f_n >= 0)


        const double mu = frictionCoefficient;
        Eigen::Matrix<double, 5, 3> D;
        D << 1, 0, -mu, -1, 0, -mu, 0, 1, -mu, 0, -1, -mu, 0, 0, -1;
        return D;
    }


    InequalityTask buildPlannedStanceFrictionPyramidConstraint( const Eigen::Matrix<double, 5, 3> &     D,
                                                   const std::array<Eigen::Matrix3d, 4> &  contactFrames,
                                                   const ContactFlags &                    contactFlags )
    {


        // Reference: contract:wbc-friction-rows
        // Companion: ../pseudocode/WbcConstraints.md#buildplannedstancefrictionpyramidconstraint-pseudocode
        // pseudo-code:
        //     A = zeros( 5*N_st, 42 ), b = zeros( 5*N_st )
        //     row = 0
        //     for each foot i with c_i = 1:
        //         A.block( row, 18 + 3*i, 5, 3 ) = D * R_WC_i^T
        //         row += 5
        //     return InequalityTask{ A, b }        (A z <= b)


        int count = 0;
        for( bool contact : contactFlags ){
            if( contact == true ) ++count;
        }
        InequalityTask task{ Eigen::MatrixXd::Zero( 5 * count, 42 ), Eigen::VectorXd::Zero( 5 * count ) };
        int row = 0;
        for( int i = 0; i < 4; ++i ){
            if( contactFlags[ i ] == true ){
                task.A.block( row, 18 + 3 * i, 5, 3 ) = D * contactFrames[ i ].transpose();
                row += 5;
            }
        }
        return task;
    }


    VariableBounds buildTorqueLimitBounds( const Eigen::Matrix<double, 12, 1> & torqueLimits )
    {


        // Reference: eq:wbc-joint-torque-bounds
        // Companion: ../pseudocode/WbcConstraints.md#buildtorquelimitbounds-pseudocode
        // pseudo-code:
        //     lower = -qpOASES::INFTY * ones( 42 ), upper = qpOASES::INFTY * ones( 42 )
        //     lower.segment( 30, 12 ) = -tau_max
        //     upper.segment( 30, 12 ) =  tau_max
        //     return VariableBounds{ lower, upper }


        VariableBounds bounds;
        bounds.lower.setConstant( -qpOASES::INFTY );
        bounds.upper.setConstant( qpOASES::INFTY );
        bounds.lower.tail( 12 ) = -torqueLimits;
        bounds.upper.tail( 12 ) = torqueLimits;
        return bounds;
    }

}  // namespace terrain_aware_legged_wbc
