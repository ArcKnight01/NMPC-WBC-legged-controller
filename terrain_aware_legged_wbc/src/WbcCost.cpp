/**
 * @file WbcCost.cpp
 * @brief Definitions of the WBC desired model, desired motion, the three tasks and their weighting.
 */

#include "terrain_aware_legged_wbc/WbcCost.hpp"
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


    namespace
    {

        // The root is translation + ZYX, so q + h v is the exact integration along the motion. Central difference
        // error ~ h^2 |v|^3 (1e-12 for |v| ~ 10) against rounding ~ 1e-16 / h (1e-10).
        /// Step h of the central difference ( A_G( q + h v ) - A_G( q - h v ) ) / ( 2 h ) that forms Adot_G, s.
        constexpr double MOMENTUM_RATE_TIME_STEP = 1e-6;
    }


    Eigen::VectorXd getDesiredConfigurationFromPlannedState( const Eigen::VectorXd & plannedState )
    {


        // Reference: eq:wbc-desired-configuration
        // Companion: ../pseudocode/WbcCost.md#getdesiredconfigurationfromplannedstate-pseudocode
        // pseudo-code:
        //     q_star = x_star.segment( 6, 18 )        (base position, ZYX Euler angles, 12 joints)


        return plannedState.segment( 6, 18 );
    }


    Eigen::Matrix<double, 6, 1> computeDesiredBaseVelocity( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                                            const Eigen::Matrix<double, 12, 1> & jointVelocity,
                                                            const Eigen::Matrix<double, 6, 18> & map,
                                                            double                               mass )
    {


        // Reference: contract:wbc-desired-base-velocity
        // Companion: ../pseudocode/wbc_pseudo.md#computedesiredbasevelocity-pseudocode
        // pseudo-code:
        //     v_b* = inverse( A_b ) * ( m * h_bar* - A_j * qdot_j* )
        //
        //     robust alternative: A_b.partialPivLu().solve( ... ); the caller checks rank and rcond first


        return map.leftCols<6>().inverse() * ( mass * normalizedMomentum - map.rightCols<12>() * jointVelocity );
    }


    Eigen::Matrix<double, 6, 18> computeCentroidalMomentumMatrixRate( const pinocchio::Model & model,
                                                                      pinocchio::Data &        data,
                                                                      const Eigen::VectorXd &  q,
                                                                      const Eigen::VectorXd &  v )
    {


        // Reference: contract:wbc-desired-map-rate
        // Companion: ../pseudocode/wbc_pseudo.md#computecentroidalmomentummatrixrate-pseudocode
        // pseudo-code:
        //     Adot_G = ( A_G( q + h v ) - A_G( q - h v ) ) / ( 2 h )        (central difference along the motion)
        //     A_G    = computeCentroidalMap( q )                               (leaves data.Ag at q, as dccrba did)


        // dccrba is not used: on the translation + ZYX composite root its dAg disagrees with the derivative of A_G
        // (TestWbcModel.MomentumMatrixRateMatchesFiniteDifference); A_G itself is exact
        const Eigen::Matrix<double, 6, 18> plus  = pinocchio::computeCentroidalMap( model, data, q + MOMENTUM_RATE_TIME_STEP * v );
        const Eigen::Matrix<double, 6, 18> minus = pinocchio::computeCentroidalMap( model, data, q - MOMENTUM_RATE_TIME_STEP * v );
        pinocchio::computeCentroidalMap( model, data, q );


        return ( plus - minus ) / ( 2.0 * MOMENTUM_RATE_TIME_STEP );
    }


    Eigen::Vector3d computeCenterOfMass( const pinocchio::Model & model,
                                         pinocchio::Data &        data,
                                         const Eigen::VectorXd &  q )
    {


        // Reference: contract:wbc-desired-centre-of-mass
        // Companion: ../pseudocode/wbc_pseudo.md#computecenterofmass-pseudocode
        // pseudo-code:
        //     p_G* = centerOfMass( q* )


        return pinocchio::centerOfMass( model, data, q );
    }


    Eigen::VectorXd computeDesiredGeneralizedVelocity( const Eigen::VectorXd &              plannedState,
                                            const Eigen::VectorXd &              plannedInput,
                                            const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                            double                               totalMass )
    {


        // Reference: eq:wbc-desired-generalized-velocity
        // Companion: ../pseudocode/WbcCost.md#computedesiredgeneralizedvelocity-pseudocode
        // pseudo-code:
        //     A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
        //     qdot_j_star = u_star.segment( 12, 12 )
        //     qdot_b_star = computeDesiredBaseVelocity( x_star.segment( 0, 6 ), qdot_j_star, A_G, m )
        //     return [ qdot_b_star, qdot_j_star ]


        Eigen::VectorXd qdot_star( 18 );
        qdot_star.tail( 12 ) = plannedInput.segment( 12, 12 );
        qdot_star.head( 6 )  = computeDesiredBaseVelocity( plannedState.head<6>(), qdot_star.tail<12>(), centroidalMomentumMatrix, totalMass );


        return qdot_star;
    }


    DesiredModelTerms computeDesiredModelTerms( const pinocchio::Model & model,
                                                pinocchio::Data &        data,
                                                const Eigen::VectorXd &  qStar,
                                                const Eigen::VectorXd &  qdotStar )
    {


        // Reference: contract:wbc-desired-model
        // Companion: ../pseudocode/WbcCost.md#computedesiredmodelterms-pseudocode
        // pseudo-code:
        //     Adot_G = computeCentroidalMomentumMatrixRate( q_star, qdot_star ),  A_G = data.Ag
        //     p_G    = computeCenterOfMass( q_star )
        //     pinocchio::forwardKinematics, computeJointJacobians, updateFramePlacements at ( q_star, qdot_star )
        //     for each foot i ( FL, FR, RL, RR ):
        //         p_i_star    = computeFootPosition( frame_i )
        //         pdot_i_star = computeFootVelocity( computeFootJacobian( frame_i ), qdot_star )


        DesiredModelTerms                 terms;
        const std::array<const char *, 4> footFrames = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };
        terms.centroidalMomentumMatrixRate = computeCentroidalMomentumMatrixRate( model, data, qStar, qdotStar );
        terms.centroidalMomentumMatrix     = data.Ag;
        terms.comPosition                  = computeCenterOfMass( model, data, qStar );


        // frame placements and joint Jacobians are prepared last, so no later routine overwrites them
        pinocchio::forwardKinematics( model, data, qStar, qdotStar );
        pinocchio::computeJointJacobians( model, data, qStar );
        pinocchio::updateFramePlacements( model, data );
        for ( size_t i = 0; i < footFrames.size(); ++i )
        {
            const pinocchio::FrameIndex footFrame = model.getFrameId( footFrames[ i ] );
            terms.footPositions[ i ]  = computeFootPosition( data, footFrame );
            terms.footVelocities[ i ] = computeFootVelocity( computeFootJacobian( model, data, footFrame ), qdotStar );
        }


        return terms;
    }


    Eigen::Vector3d computeDesiredLinearMomentumRate( const Eigen::VectorXd & plannedInput,
                                                      double                  totalMass,
                                                      const Eigen::Vector3d & gravity )
    {


        // Reference: contract:wbc-linear-momentum-rate
        // Companion: ../pseudocode/wbc_pseudo.md#computedesiredlinearmomentumrate-pseudocode
        // pseudo-code:
        //     hdot_lin* = m g_W + sum_i f_i*


        Eigen::Vector3d rate = totalMass * gravity;
        for ( int i = 0; i < 4; ++i )
        {
            rate += plannedInput.segment<3>( 3 * i );
        }


        return rate;
    }


    Eigen::Vector3d computeDesiredAngularMomentumRate( const Eigen::VectorXd &                plannedInput,
                                                       const std::array<Eigen::Vector3d, 4> & desiredFootPositions,
                                                       const Eigen::Vector3d &                desiredComPosition )
    {


        // Reference: contract:wbc-angular-momentum-rate
        // Companion: ../pseudocode/wbc_pseudo.md#computedesiredangularmomentumrate-pseudocode
        // pseudo-code:
        //     hdot_ang* = sum_i ( p_i* - p_G* ) x f_i*


        Eigen::Vector3d rate = Eigen::Vector3d::Zero();
        for ( int i = 0; i < 4; ++i )
        {
            rate += ( desiredFootPositions[ i ] - desiredComPosition ).cross( plannedInput.segment<3>( 3 * i ) );
        }


        return rate;
    }


    Eigen::Matrix<double, 6, 1> computeDesiredCentroidalMomentumRateFromPlannedContactForces( const Eigen::VectorXd &                plannedInput,
                                                            const std::array<Eigen::Vector3d, 4> & desiredFootPositions,
                                                            const Eigen::Vector3d &                desiredComPosition,
                                                            double                                 totalMass )
    {


        // Reference: eq:wbc-desired-momentum-rate
        // Companion: ../pseudocode/WbcCost.md#computedesiredcentroidalmomentumratefromplannedcontactforces-pseudocode
        // pseudo-code:
        //     hdot_lin = computeDesiredLinearMomentumRate( u_star, m, g_W )        (g_W = ( 0, 0, -9.81 ))
        //     hdot_ang = computeDesiredAngularMomentumRate( u_star, p_i_star, p_G_star )
        //     return [ hdot_lin, hdot_ang ]


        Eigen::Matrix<double, 6, 1> hdot = Eigen::Matrix<double, 6, 1>::Zero();
        hdot.head<3>() = computeDesiredLinearMomentumRate( plannedInput, totalMass, Eigen::Vector3d( 0.0, 0.0, -9.81 ) );
        hdot.tail<3>() = computeDesiredAngularMomentumRate( plannedInput, desiredFootPositions, desiredComPosition );


        return hdot;
    }


    Eigen::Matrix<double, 12, 1> computeDesiredJointAcceleration( const Eigen::Matrix<double, 12, 1> & desiredJointVelocity,
                                                                  const Eigen::Matrix<double, 12, 1> & previousDesiredJointVelocity,
                                                                  double                               period )
    {


        // Reference: eq:wbc-joint-rate-difference
        // Companion: ../pseudocode/WbcCost.md#computedesiredjointacceleration-pseudocode
        // pseudo-code:
        //     qddot_j_star = ( qdot_j_star - qdot_j_star_prev ) / dt
        //     (pure: updateDesiredJointVelocityHistory owns the history and guarantees dt > 0)
        //     return qddot_j_star


        const Eigen::Matrix<double, 12, 1> qddot_j_star = ( desiredJointVelocity - previousDesiredJointVelocity ) / period;


        return qddot_j_star;
    }


    Eigen::Matrix<double, 6, 1> computeDesiredBaseAcceleration( const Eigen::Matrix<double, 6, 1> &  desiredMomentumRate,
                                                                const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                                                const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrixRate,
                                                                const Eigen::VectorXd &              desiredVelocity,
                                                                const Eigen::Matrix<double, 12, 1> & desiredJointAcceleration )
    {


        // Reference: eq:wbc-base-acceleration
        // Companion: ../pseudocode/WbcCost.md#computedesiredbaseacceleration-pseudocode
        // pseudo-code:
        //     A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
        //     qddot_b_star = A_b.inverse() * ( hdot_G_star - Adot_G * qdot_star - A_j * qddot_j_star )


        return centroidalMomentumMatrix.leftCols( 6 ).inverse() * ( desiredMomentumRate - centroidalMomentumMatrixRate * desiredVelocity - centroidalMomentumMatrix.rightCols( 12 ) * desiredJointAcceleration );
    }


    Task buildBaseAccelerationTrackingTask( const Eigen::Matrix<double, 6, 1> & desiredBaseAcceleration )
    {


        // Reference: eq:wbc-base-acceleration-task
        // Companion: ../pseudocode/WbcCost.md#buildbaseaccelerationtrackingtask-pseudocode
        // pseudo-code:
        //     A = zeros( 6, 42 )
        //     A.block( 0, 0, 6, 6 ) = I_6
        //     b = qddot_b_star
        //     return Task{ A, b }


        Task task{ Eigen::MatrixXd::Zero( 6, 42 ), desiredBaseAcceleration };
        task.A.block( 0, 0, 6, 6 ).setIdentity();
        return task;
    }


    Eigen::Vector3d computeSwingFootAccelerationCommand( const Eigen::Vector3d & desiredFootPosition,
                                                         const Eigen::Vector3d & desiredFootVelocity,
                                                         const Eigen::Vector3d & footPosition,
                                                         const Eigen::Vector3d & footVelocity,
                                                         double                  kp,
                                                         double                  kd )
    {


        // Reference: eq:wbc-swing-acceleration-command
        // Companion: ../pseudocode/WbcCost.md#computeswingfootaccelerationcommand-pseudocode
        // pseudo-code:
        //     a_cmd = kp * ( p_i_star - p_i ) + kd * ( pdot_i_star - pdot_i )        (no feedforward pddot_i_star)


        return kp * ( desiredFootPosition - footPosition ) + kd * ( desiredFootVelocity - footVelocity );
    }


    Task buildSwingFootAccelerationTrackingTask( const MeasuredModelTerms &              measured,
                             const std::array<Eigen::Vector3d, 4> &  accelerationCommands,
                             const ContactFlags &                    contactFlags )
    {


        // Reference: eq:wbc-swing-acceleration-task
        // Companion: ../pseudocode/WbcCost.md#buildswingfootaccelerationtrackingtask-pseudocode
        // pseudo-code:
        //     A = zeros( 3*( 4 - N_st ), 42 ), b = zeros( 3*( 4 - N_st ) )
        //     row = 0
        //     for each foot i with c_i = 0:
        //         A.block( row, 0, 3, 18 ) = J_i
        //         b.segment( row, 3 )      = a_cmd_i - JdotQdot_i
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
                task.A.block( row, 0, 3, 18 ) = measured.footJacobian.middleRows( 3 * i, 3 );
                task.b.segment( row, 3 ) = accelerationCommands[ i ] - measured.footJacobianRateTimesVelocity.segment( 3 * i, 3 );
                row += 3;
            }
        }
        return task;
    }


    Task buildContactForceTrackingTask( const Eigen::VectorXd & plannedInput )
    {


        // Reference: eq:wbc-contact-force-task
        // Companion: ../pseudocode/WbcCost.md#buildcontactforcetrackingtask-pseudocode
        // pseudo-code:
        //     A = zeros( 12, 42 )
        //     A.block( 0, 18, 12, 12 ) = I_12
        //     b = u_star.segment( 0, 12 )
        //     return Task{ A, b }


        Task task{ Eigen::MatrixXd::Zero( 12, 42 ), plannedInput.head( 12 ) };
        task.A.block( 0, 18, 12, 12 ).setIdentity();
        return task;
    }


    Task computeWeightedTask( const Task & task, double weight )
    {


        // Reference: eq:wbc-weighted-task-stack
        // Companion: ../pseudocode/WbcCost.md#computeweightedtask-pseudocode
        // pseudo-code:
        //     s = sqrt( w_r )
        //     return Task{ s * A_r, s * b_r }


        const double s = std::sqrt( weight );
        return Task{ s * task.A, s * task.b };
    }

}  // namespace terrain_aware_legged_wbc
