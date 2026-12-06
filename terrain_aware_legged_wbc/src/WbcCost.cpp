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


    Eigen::VectorXd getDesiredConfigurationFromPlannedState( const Eigen::VectorXd & plannedState )
    {


        // pseudo-code:
        //     q_star = x_star.segment( 6, 18 )        (base position, ZYX Euler angles, 12 joints)


        return plannedState.segment( 6, 18 );
    }


    Eigen::Matrix<double,6,1> computeDesiredBaseVelocity(const Eigen::Matrix<double,6,1> &normalizedMomentum, const Eigen::Matrix<double,12,1> &jointVelocity, const Eigen::Matrix<double,6,18> &map, double mass) {
        return map.leftCols<6>().inverse() * (mass * normalizedMomentum - map.rightCols<12>() * jointVelocity);
    }

    Eigen::Matrix<double,6,18> computeCentroidalMomentumMatrixRate(const pinocchio::Model &model, pinocchio::Data &data, const Eigen::VectorXd &q, const Eigen::VectorXd &v) {
        pinocchio::dccrba(model,data,q,v);
        return data.dAg;
    }

    Eigen::Vector3d computeCenterOfMass(const pinocchio::Model &model, pinocchio::Data &data, const Eigen::VectorXd &q) {
        return pinocchio::centerOfMass(model,data,q);
    }


    Eigen::VectorXd computeDesiredGeneralizedVelocity( const Eigen::VectorXd &              plannedState,
                                            const Eigen::VectorXd &              plannedInput,
                                            const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                            double                               totalMass )
    {


        // pseudo-code:
        //     A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
        //     qdot_j_star = u_star.segment( 12, 12 )
        //     qdot_b_star = A_b.inverse() * ( m * x_star.segment( 0, 6 ) - A_j * qdot_j_star )
        //     return [ qdot_b_star, qdot_j_star ]


        Eigen::VectorXd qdot_star( 18 );
        qdot_star.tail( 12 ) = plannedInput.segment( 12, 12 );
        qdot_star.head( 6 ) = computeDesiredBaseVelocity(plannedState.head<6>(), qdot_star.tail<12>(), centroidalMomentumMatrix, totalMass);
        return qdot_star;
    }


    DesiredModelTerms computeDesiredModelTerms( const pinocchio::Model & model,
                                                pinocchio::Data &        data,
                                                const Eigen::VectorXd &  qStar,
                                                const Eigen::VectorXd &  qdotStar )
    {


        // pseudo-code:
        //     pinocchio::forwardKinematics( model, data, q_star, qdot_star )
        //     pinocchio::computeJointJacobians( model, data, q_star )
        //     pinocchio::updateFramePlacements( model, data )
        //     pinocchio::dccrba( model, data, q_star, qdot_star )
        //     A_G    = data.Ag
        //     Adot_G = data.dAg
        //     p_G    = pinocchio::centerOfMass( model, data, q_star )
        //     for each foot i ( FL, FR, RL, RR ):
        //         p_i_star    = data.oMf[ footFrame_i ].translation()
        //         pdot_i_star = rows 0:3 of pinocchio::getFrameJacobian( model, data, footFrame_i, LOCAL_WORLD_ALIGNED ) * qdot_star


        DesiredModelTerms terms;
        const std::array<const char *, 4> footFrames = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };
        pinocchio::forwardKinematics( model, data, qStar, qdotStar );
        pinocchio::computeJointJacobians( model, data, qStar );
        pinocchio::updateFramePlacements( model, data );
        terms.centroidalMomentumMatrixRate = computeCentroidalMomentumMatrixRate(model,data,qStar,qdotStar);
        terms.centroidalMomentumMatrix = data.Ag;

        terms.comPosition = computeCenterOfMass(model,data,qStar);
        for( int i = 0; i < 4; ++i ){
            const pinocchio::FrameIndex footFrame = model.getFrameId( footFrames[ i ] );
            terms.footPositions[i] = computeFootPosition(data, footFrame);
            terms.footVelocities[i] = computeFootVelocity(computeFootJacobian(model, data, footFrame), qdotStar);
        }
        return terms;
    }


    Eigen::Vector3d computeDesiredLinearMomentumRate(const Eigen::VectorXd &plannedInput, double totalMass, const Eigen::Vector3d &gravity) {
        Eigen::Vector3d rate = totalMass * gravity;
        for (int i=0; i<4; ++i) rate += plannedInput.segment<3>(3*i);
        return rate;
    }

    Eigen::Vector3d computeDesiredAngularMomentumRate(const Eigen::VectorXd &plannedInput, const std::array<Eigen::Vector3d,4> &desiredFootPositions, const Eigen::Vector3d &desiredComPosition) {
        Eigen::Vector3d rate = Eigen::Vector3d::Zero();
        for (int i=0; i<4; ++i) rate += (desiredFootPositions[i]-desiredComPosition).cross(plannedInput.segment<3>(3*i));
        return rate;
    }


    Eigen::Matrix<double, 6, 1> computeDesiredCentroidalMomentumRateFromPlannedContactForces( const Eigen::VectorXd &                plannedInput,
                                                            const std::array<Eigen::Vector3d, 4> & desiredFootPositions,
                                                            const Eigen::Vector3d &                desiredComPosition,
                                                            double                                 totalMass )
    {


        // pseudo-code:
        //     hdot_lin = m * g
        //     hdot_ang = 0
        //     for each foot i:
        //         f_i       = u_star.segment( 3*i, 3 )
        //         hdot_lin += f_i
        //         hdot_ang += ( p_i_star - p_G_star ).cross( f_i )
        //     return [ hdot_lin, hdot_ang ]


        Eigen::Matrix<double, 6, 1> hdot = Eigen::Matrix<double, 6, 1>::Zero();
        hdot.head<3>() = computeDesiredLinearMomentumRate(plannedInput,totalMass,{0,0,-9.81});
        hdot.tail<3>() = computeDesiredAngularMomentumRate(plannedInput,desiredFootPositions,desiredComPosition);
        return hdot;
    }


    Eigen::Matrix<double, 12, 1> computeDesiredJointAcceleration( const Eigen::Matrix<double, 12, 1> & desiredJointVelocity,
                                                                  const Eigen::Matrix<double, 12, 1> & previousDesiredJointVelocity,
                                                                  double                               period )
    {


        // pseudo-code:
        //     qddot_j_star = ( qdot_j_star - qdot_j_star_prev ) / dt
        //     qdot_j_star_prev = qdot_j_star        (history; reset to qdot_j_star at startup and on a new reset epoch)
        //     return qddot_j_star


        if (!std::isfinite(period) || period <= 0) throw std::invalid_argument("Invalid derivative interval");
        const Eigen::Matrix<double, 12, 1> qddot_j_star = ( desiredJointVelocity - previousDesiredJointVelocity ) / period;

        return qddot_j_star;
    }


    Eigen::Matrix<double, 6, 1> computeDesiredBaseAcceleration( const Eigen::Matrix<double, 6, 1> &  desiredMomentumRate,
                                                                const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrix,
                                                                const Eigen::Matrix<double, 6, 18> & centroidalMomentumMatrixRate,
                                                                const Eigen::VectorXd &              desiredVelocity,
                                                                const Eigen::Matrix<double, 12, 1> & desiredJointAcceleration )
    {


        // pseudo-code:
        //     A_b = A_G.leftCols( 6 ), A_j = A_G.rightCols( 12 )
        //     qddot_b_star = A_b.inverse() * ( hdot_G_star - Adot_G * qdot_star - A_j * qddot_j_star )


        return centroidalMomentumMatrix.leftCols( 6 ).inverse() * ( desiredMomentumRate - centroidalMomentumMatrixRate * desiredVelocity - centroidalMomentumMatrix.rightCols( 12 ) * desiredJointAcceleration );
    }


    Task buildBaseAccelerationTrackingTask( const Eigen::Matrix<double, 6, 1> & desiredBaseAcceleration )
    {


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


        // pseudo-code:
        //     a_cmd = kp * ( p_i_star - p_i ) + kd * ( pdot_i_star - pdot_i )        (no feedforward pddot_i_star)


        return kp * ( desiredFootPosition - footPosition ) + kd * ( desiredFootVelocity - footVelocity );
    }


    Task buildSwingFootAccelerationTrackingTask( const MeasuredModelTerms &              measured,
                             const std::array<Eigen::Vector3d, 4> &  accelerationCommands,
                             const ContactFlags &                    contactFlags )
    {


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


        // pseudo-code:
        //     s = sqrt( w_r )
        //     return Task{ s * A_r, s * b_r }


        const double s = std::sqrt( weight );
        return Task{ s * task.A, s * task.b };
    }

}  // namespace terrain_aware_legged_wbc
