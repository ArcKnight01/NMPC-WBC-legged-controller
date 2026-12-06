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


    MeasuredModelTerms computeMeasuredModelTerms( const pinocchio::Model & model,
                                                  pinocchio::Data &        data,
                                                  const Eigen::VectorXd &  q,
                                                  const Eigen::VectorXd &  qdot )
    {


        // pseudo-code:
        //     pinocchio::forwardKinematics( model, data, q, qdot )
        //     pinocchio::computeJointJacobians( model, data, q )
        //     pinocchio::updateFramePlacements( model, data )
        //     M = pinocchio::crba( model, data, q )        (upper triangle only: copy it to the lower triangle)
        //     b = pinocchio::nonLinearEffects( model, data, q, qdot )
        //     pinocchio::computeJointJacobiansTimeVariation( model, data, q, qdot )
        //     for each foot i ( FL, FR, RL, RR ):
        //         J_i    = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
        //         Jdot_i = rows 0:3 of pinocchio::getFrameJacobianTimeVariation( model, data, footFrame_i, LOCAL_WORLD_ALIGNED )
        //         J.rows( 3*i, 3 )           = J_i
        //         JdotQdot.segment( 3*i, 3 ) = Jdot_i * qdot
        //         p_i    = data.oMf[ footFrame_i ].translation()
        //         pdot_i = J_i * qdot


        MeasuredModelTerms terms;
        const std::array<const char *, 4> footFrames = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };
        pinocchio::forwardKinematics( model, data, q, qdot );
        pinocchio::computeJointJacobians( model, data, q );
        pinocchio::updateFramePlacements( model, data );
        terms.massMatrix = pinocchio::crba( model, data, q );
        terms.massMatrix.triangularView<Eigen::StrictlyLower>() = terms.massMatrix.transpose().triangularView<Eigen::StrictlyLower>();
        terms.nonlinearEffects = pinocchio::nonLinearEffects( model, data, q, qdot );
        pinocchio::computeJointJacobiansTimeVariation( model, data, q, qdot );
        for( int i = 0; i < 4; ++i ){
            const pinocchio::FrameIndex footFrame = model.getFrameId( footFrames[ i ] );
            Eigen::Matrix<double, 6, 18> J = Eigen::Matrix<double, 6, 18>::Zero();
            pinocchio::getFrameJacobian( model, data, footFrame, pinocchio::LOCAL_WORLD_ALIGNED, J );
            terms.footPositions[ i ] = data.oMf[ footFrame ].translation();
            terms.footVelocities[ i ] = J.topRows( 3 ) * qdot;
            Eigen::Matrix<double, 6, 18> Jdot = Eigen::Matrix<double, 6, 18>::Zero();
            pinocchio::getFrameJacobianTimeVariation( model, data, footFrame, pinocchio::LOCAL_WORLD_ALIGNED, Jdot );
            terms.footJacobian.middleRows( 3 * i, 3 ) = J.topRows( 3 );
            terms.footJacobianRateTimesVelocity.segment( 3 * i, 3 ) = Jdot.topRows( 3 ) * qdot;
        }
        return terms;
    }


    Task buildRigidBodyDynamicsConstraint( const MeasuredModelTerms & measured )
    {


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


    InequalityTask buildPlannedStanceFrictionPyramidConstraint( const Eigen::Matrix<double, 5, 3> &     D,
                                                   const std::array<Eigen::Matrix3d, 4> &  contactFrames,
                                                   const ContactFlags &                    contactFlags )
    {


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
