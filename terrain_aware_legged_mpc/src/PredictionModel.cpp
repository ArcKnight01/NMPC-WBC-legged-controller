/**
MPC prediction model: centroidal dynamics for the momentum, kinematics for the base pose and joints, and their
discretization over one interval
*/

#include "terrain_aware_legged_mpc/PredictionModel.hpp"

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"


namespace terrain_aware_legged_mpc
{

    // 1. Model quantities at a candidate state

    Eigen::VectorXd getConfigurationFromCentroidalState( const Eigen::VectorXd & state )
    {


        // Reference: contract:mpc-state-configuration
        // Companion: ../pseudocode/PredictionModel.md#getconfigurationfromcentroidalstate-pseudocode
        // pseudo-code:
        // q = [ p_b (3), theta_b (3), q_j (12) ] = x[ 6 : 24 ]


        return state.segment( 6, 18 );
    }


    std::array<Eigen::Vector3d, 4> computeFootPositions( ocs2::PinocchioInterface & pinocchioInterface,
                                                         const Eigen::VectorXd &    generalizedConfiguration )
    {


        // Reference: contract:mpc-model-foot-positions
        // Companion: ../pseudocode/PredictionModel.md#computefootpositions-pseudocode
        // pseudo-code:
        // pinocchio::forwardKinematics( model, data, q )
        // p_i = data.oMf[ foot frame i ].translation        (i = FL, FR, RL, RR)


        const pinocchio::Model & model = pinocchioInterface.getModel();
        pinocchio::Data &        data  = pinocchioInterface.getData();

        pinocchio::forwardKinematics( model, data, generalizedConfiguration );
        pinocchio::updateFramePlacements( model, data );


        std::array<Eigen::Vector3d, 4> footPositions;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            footPositions[ i ] = data.oMf[ model.getFrameId( FOOT_FRAME_NAMES[ i ] ) ].translation();
        }


        return footPositions;
    }


    Eigen::Matrix<double, 12, 12> computeFootJointJacobian( ocs2::PinocchioInterface & pinocchioInterface,
                                                            const Eigen::VectorXd &    generalizedConfiguration )
    {


        // Reference: contract:mpc-stacked-joint-jacobian
        // Companion: ../pseudocode/PredictionModel.md#computefootjointjacobian-pseudocode
        // pseudo-code:
        // pinocchio::computeJointJacobians( model, data, q ),  pinocchio::updateFramePlacements( model, data )
        // J_i = rows 0..2, joint columns 6..17 of pinocchio::getFrameJacobian( model, data, foot frame i, LOCAL_WORLD_ALIGNED )
        //
        // J = [ J_FL; J_FR; J_RL; J_RR ]        (12 x 12)


        const pinocchio::Model & model = pinocchioInterface.getModel();
        pinocchio::Data &        data  = pinocchioInterface.getData();

        pinocchio::computeJointJacobians( model, data, generalizedConfiguration );
        pinocchio::updateFramePlacements( model, data );


        Eigen::Matrix<double, 12, 12> footJointJacobian;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            Eigen::Matrix<double, 6, Eigen::Dynamic> frameJacobian = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero( 6, model.nv );
            pinocchio::getFrameJacobian( model, data, model.getFrameId( FOOT_FRAME_NAMES[ i ] ), pinocchio::LOCAL_WORLD_ALIGNED, frameJacobian );

            footJointJacobian.block<3, 12>( 3 * i, 0 ) = frameJacobian.block( 0, 6, 3, 12 );
        }


        return footJointJacobian;
    }


    Eigen::Matrix<double, 3, 18> computeFootJacobian( ocs2::PinocchioInterface & pinocchioInterface,
                                                      const Eigen::VectorXd &    generalizedConfiguration,
                                                      std::size_t                footIndex )
    {


        // Reference: contract:mpc-world-foot-jacobian
        // Companion: ../pseudocode/PredictionModel.md#computefootjacobian-predictionmodel-pseudocode
        // pseudo-code:
        // pinocchio::computeJointJacobians( model, data, q ),  pinocchio::updateFramePlacements( model, data )
        // J_i = rows 0..2 of pinocchio::getFrameJacobian( model, data, foot frame i, LOCAL_WORLD_ALIGNED )


        const pinocchio::Model & model = pinocchioInterface.getModel();
        pinocchio::Data &        data  = pinocchioInterface.getData();

        pinocchio::computeJointJacobians( model, data, generalizedConfiguration );
        pinocchio::updateFramePlacements( model, data );


        Eigen::Matrix<double, 6, Eigen::Dynamic> frameJacobian = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero( 6, model.nv );
        pinocchio::getFrameJacobian( model, data, model.getFrameId( FOOT_FRAME_NAMES[ footIndex ] ), pinocchio::LOCAL_WORLD_ALIGNED, frameJacobian );


        return frameJacobian.topRows<3>();
    }


    Eigen::Vector3d computeCenterOfMassPosition( ocs2::PinocchioInterface & pinocchioInterface,
                                                 const Eigen::VectorXd &    generalizedConfiguration )
    {


        // Reference: contract:mpc-model-centre-of-mass
        // Companion: ../pseudocode/PredictionModel.md#computecenterofmassposition-pseudocode
        // pseudo-code:
        // p_G = pinocchio::centerOfMass( model, data, q )


        return pinocchio::centerOfMass( pinocchioInterface.getModel(), pinocchioInterface.getData(), generalizedConfiguration );
    }


    // 2. Centroidal dynamics (the momentum)

    Eigen::Matrix<double, 6, 1> computeCentroidalMomentumRateFromContactForces( const std::array<Eigen::Vector3d, 4> & contactForces,
                                                                                const std::array<Eigen::Vector3d, 4> & footPositions,
                                                                                const Eigen::Vector3d &                centerOfMass,
                                                                                double                                 robotMass,
                                                                                const Eigen::Vector3d &                gravity )
    {


        // Reference: eq:mpc-centroidal-momentum-rate
        // Companion: ../pseudocode/PredictionModel.md#computecentroidalmomentumratefromcontactforces-pseudocode
        // pseudo-code:
        // d/dt( l_G/m ) = 1/m * ( m*g + sum_i f_i )
        // d/dt( k_G/m ) = 1/m * sum_i ( p_i - p_G ) x f_i


        Eigen::Vector3d forceSum  = Eigen::Vector3d::Zero();
        Eigen::Vector3d torqueSum = Eigen::Vector3d::Zero();
        for ( std::size_t i = 0; i < 4; i++ )
        {
            forceSum  += contactForces[ i ];
            torqueSum += ( footPositions[ i ] - centerOfMass ).cross( contactForces[ i ] );
        }


        Eigen::Matrix<double, 6, 1> normalizedMomentumRate;
        normalizedMomentumRate << ( robotMass * gravity + forceSum ) / robotMass,
                                  torqueSum / robotMass;


        return normalizedMomentumRate;
    }


    // 3. Kinematics (the base pose and joints)

    Eigen::Matrix<double, 6, 6> computeBaseMomentumMatrixInverse( const Eigen::Matrix<double, 6, 6> & baseMomentumMatrix,
                                                                  double                              robotMass )
    {


        // Reference: contract:mpc-inverse-base-block
        // Companion: ../pseudocode/PredictionModel.md#computebasemomentummatrixinverse-pseudocode
        // pseudo-code:
        // A_b = [ m*I_3   A_b12 ]
        //       [ 0       A_b22 ]
        //
        // A_b^-1 = [ 1/m*I_3   -1/m * A_b12 * A_b22^-1 ]
        //          [ 0          A_b22^-1               ]
        //
        // robust alternative: A_b.partialPivLu().solve( ... )


        const Eigen::Matrix3d A_b12         = baseMomentumMatrix.topRightCorner<3, 3>();
        const Eigen::Matrix3d A_b22_inverse = baseMomentumMatrix.bottomRightCorner<3, 3>().inverse();


        Eigen::Matrix<double, 6, 6> A_b_inverse = Eigen::Matrix<double, 6, 6>::Zero();
        A_b_inverse.topLeftCorner<3, 3>()     = Eigen::Matrix3d::Identity() / robotMass;
        A_b_inverse.topRightCorner<3, 3>()    = -A_b12 * A_b22_inverse / robotMass;
        A_b_inverse.bottomRightCorner<3, 3>() = A_b22_inverse;


        return A_b_inverse;
    }


    Eigen::Matrix<double, 6, 1> computeBasePoseRateFromCentroidalKinematics( const Eigen::Matrix<double, 6, 6> &  baseMomentumMatrixInverse,
                                                                             const Eigen::Matrix<double, 6, 12> & jointMomentumMatrix,
                                                                             const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                                                             const Eigen::Matrix<double, 12, 1> & jointVelocity,
                                                                             double                               robotMass )
    {


        // Reference: eq:mpc-base-pose-rate
        // Companion: ../pseudocode/PredictionModel.md#computebaseposeratefromcentroidalkinematics-pseudocode
        // pseudo-code:
        // [ pdot_b; thetadot_b ] = A_b^-1 * ( m * h_G/m - A_j * u_j )


        return baseMomentumMatrixInverse * ( robotMass * normalizedMomentum - jointMomentumMatrix * jointVelocity );
    }


    Eigen::Matrix<double, 12, 1> getJointRate( const Eigen::VectorXd & input )
    {


        // Reference: eq:mpc-joint-rate
        // Companion: ../pseudocode/PredictionModel.md#getjointrate-pseudocode
        // pseudo-code:
        // qdot_j = u_j = u[ 12 : 24 ]


        return input.segment<12>( 12 );
    }


    // 4. Flow map and discretization

    Eigen::VectorXd buildGeneralizedVelocityFromCentroidalState( const Eigen::VectorXd &    state,
                                                                 const Eigen::VectorXd &    input,
                                                                 ocs2::PinocchioInterface & pinocchioInterface,
                                                                 double                     robotMass )
    {


        // Reference: contract:mpc-velocity-reconstruction
        // Companion: ../pseudocode/PredictionModel.md#buildgeneralizedvelocityfromcentroidalstate-pseudocode
        // pseudo-code:
        // q      = getConfigurationFromCentroidalState( x )
        // A_G    = computeCentroidalMomentumMatrix( model, q )        (A_b, A_j its base and joint columns)
        // A_b^-1 = computeBaseMomentumMatrixInverse( A_b, m )
        // qdot_j = getJointRate( u )
        // qdot_b = computeBasePoseRateFromCentroidalKinematics( A_b^-1, A_j, h_G/m, qdot_j, m )
        //
        // qdot = [ qdot_b, qdot_j ]


        const Eigen::VectorXd              generalizedConfiguration = getConfigurationFromCentroidalState( state );
        const Eigen::MatrixXd              centroidalMomentumMatrix = computeCentroidalMomentumMatrix( pinocchioInterface, generalizedConfiguration );
        const Eigen::Matrix<double, 6, 6>  A_b_inverse              = computeBaseMomentumMatrixInverse( centroidalMomentumMatrix.leftCols<6>(), robotMass );
        const Eigen::Matrix<double, 12, 1> jointRate                = getJointRate( input );
        const Eigen::Matrix<double, 6, 1>  basePoseRate             = computeBasePoseRateFromCentroidalKinematics( A_b_inverse, centroidalMomentumMatrix.rightCols<12>(),
                                                                                                                  state.head<6>(), jointRate, robotMass );


        Eigen::VectorXd generalizedVelocity( 18 );
        generalizedVelocity << basePoseRate,
                               jointRate;


        return generalizedVelocity;
    }


    Eigen::VectorXd buildStateDerivative( const Eigen::VectorXd &    state,
                                          const Eigen::VectorXd &    input,
                                          ocs2::PinocchioInterface & pinocchioInterface,
                                          double                     robotMass,
                                          const Eigen::Vector3d &    gravity )
    {


        // Reference: eq:mpc-state-derivative
        // Companion: ../pseudocode/PredictionModel.md#buildstatederivative-pseudocode
        // pseudo-code:
        // q         = getConfigurationFromCentroidalState( x )
        // A_G       = computeCentroidalMomentumMatrix( model, q )        (A_b, A_j its base and joint columns)
        // p_i       = computeFootPositions( model, q )
        // p_G       = computeCenterOfMassPosition( model, q )
        //
        // hdot / m  = computeCentroidalMomentumRateFromContactForces( f_i, p_i, p_G, m, g )
        // A_b^-1    = computeBaseMomentumMatrixInverse( A_b, m )
        // qdot_b    = computeBasePoseRateFromCentroidalKinematics( A_b^-1, A_j, h_G/m, u_j, m )
        // qdot_j    = getJointRate( u )
        //
        // xdot = f( x, u ) = [ hdot/m, qdot_b, qdot_j ]


        const Eigen::VectorXd                generalizedConfiguration = getConfigurationFromCentroidalState( state );
        const Eigen::MatrixXd                centroidalMomentumMatrix = computeCentroidalMomentumMatrix( pinocchioInterface, generalizedConfiguration );
        const std::array<Eigen::Vector3d, 4> footPositions            = computeFootPositions( pinocchioInterface, generalizedConfiguration );
        const Eigen::Vector3d                centerOfMass             = computeCenterOfMassPosition( pinocchioInterface, generalizedConfiguration );

        const std::array<Eigen::Vector3d, 4> contactForces = { input.segment<3>( 0 ), input.segment<3>( 3 ), input.segment<3>( 6 ), input.segment<3>( 9 ) };
        const Eigen::Matrix<double, 6, 6>    A_b           = centroidalMomentumMatrix.leftCols<6>();
        const Eigen::Matrix<double, 6, 12>   A_j           = centroidalMomentumMatrix.rightCols<12>();
        const Eigen::Matrix<double, 6, 1>    h_G_over_m    = state.head<6>();


        const Eigen::Matrix<double, 6, 1>  normalizedMomentumRate = computeCentroidalMomentumRateFromContactForces( contactForces, footPositions, centerOfMass, robotMass, gravity );
        const Eigen::Matrix<double, 6, 6>  A_b_inverse            = computeBaseMomentumMatrixInverse( A_b, robotMass );
        const Eigen::Matrix<double, 12, 1> jointRate              = getJointRate( input );
        const Eigen::Matrix<double, 6, 1>  basePoseRate           = computeBasePoseRateFromCentroidalKinematics( A_b_inverse, A_j, h_G_over_m, jointRate, robotMass );


        Eigen::VectorXd stateDerivative( 24 );
        stateDerivative << normalizedMomentumRate,
                           basePoseRate,
                           jointRate;


        return stateDerivative;
    }


    Eigen::VectorXd computeRungeKutta2Step( const Eigen::VectorXd & state,
                                            const Eigen::VectorXd & firstStageDerivative,
                                            const Eigen::VectorXd & secondStageDerivative,
                                            double                  timeStep )
    {


        // pseudo-code:
        // k_1 = f( t, x, u )
        // k_2 = f( t + dt, x + dt * k_1, u )        (input held constant over the interval)
        //
        // F_k( x, u ) = x + dt/2 * ( k_1 + k_2 )


        return state + 0.5 * timeStep * ( firstStageDerivative + secondStageDerivative );
    }


    Eigen::VectorXd integrateStateDerivative( const Eigen::VectorXd &    state,
                                              const Eigen::VectorXd &    input,
                                              ocs2::PinocchioInterface & pinocchioInterface,
                                              double                     robotMass,
                                              const Eigen::Vector3d &    gravity,
                                              double                     timeStep )
    {


        // pseudo-code:
        // k_1 = buildStateDerivative( x, u, model, m, g )
        // k_2 = buildStateDerivative( x + dt * k_1, u, model, m, g )
        //
        // F_k( x, u ) = computeRungeKutta2Step( x, k_1, k_2, dt )


        const Eigen::VectorXd firstStageDerivative  = buildStateDerivative( state, input, pinocchioInterface, robotMass, gravity );
        const Eigen::VectorXd secondStageDerivative = buildStateDerivative( state + timeStep * firstStageDerivative, input, pinocchioInterface, robotMass, gravity );


        return computeRungeKutta2Step( state, firstStageDerivative, secondStageDerivative, timeStep );
    }


    Eigen::VectorXd computeShootingDefect( const Eigen::VectorXd & nextState,
                                           const Eigen::VectorXd & simulatedState )
    {


        // pseudo-code:
        // r_k = F_k( x_k, u_k ) - x_(k+1)        (OCS2's sign)


        return simulatedState - nextState;
    }

}  // namespace terrain_aware_legged_mpc
