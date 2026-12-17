/**
The MPC observation: the estimated rigid-body state converted to the centroidal state, assembled with the time,
the measured contact mode and the last input
*/

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"

#include <cmath>

#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/centroidal.hpp>


namespace terrain_aware_legged_mpc
{

    Eigen::VectorXd getGeneralizedConfigurationFromRigidBodyState( const RigidBodyState & rigidBodyState )
    {


        // Reference: contract:mpc-configuration-chart
        // Companion: ../pseudocode/CentroidalObservation.md#getgeneralizedconfigurationfromrigidbodystate-pseudocode
        // pseudo-code:
        // q = [ p_b (3), theta_b (3), q_j (12) ]        (position before orientation, as Pinocchio expects)


        Eigen::VectorXd generalizedConfiguration( 18 );
        generalizedConfiguration << rigidBodyState.segment<3>( 3 ),
                                    rigidBodyState.segment<3>( 0 ),
                                    rigidBodyState.segment<12>( 6 );


        return generalizedConfiguration;
    }


    Eigen::Vector3d computeZyxEulerRatesFromWorldAngularVelocity( const Eigen::Vector3d & baseOrientation,
                                                                  const Eigen::Vector3d & angularVelocity )
    {


        // Reference: contract:mpc-euler-rates
        // Companion: ../pseudocode/CentroidalObservation.md#computezyxeulerratesfromworldangularvelocity-pseudocode
        // pseudo-code:
        // T^-1( theta_b ) = [ c_psi*s_theta/c_theta   s_psi*s_theta/c_theta   1 ]
        //                   [ -s_psi                  c_psi                   0 ]
        //                   [ c_psi/c_theta           s_psi/c_theta           0 ]
        //
        // thetadot_b = T^-1( theta_b ) * omega_W        (singular at c_theta = 0)


        const double c_psi   = std::cos( baseOrientation( 0 ) );
        const double s_psi   = std::sin( baseOrientation( 0 ) );
        const double c_theta = std::cos( baseOrientation( 1 ) );
        const double s_theta = std::sin( baseOrientation( 1 ) );

        Eigen::Matrix3d T_inverse;
        T_inverse << c_psi * s_theta / c_theta,   s_psi * s_theta / c_theta,   1.0,
                     -s_psi,                      c_psi,                       0.0,
                     c_psi / c_theta,             s_psi / c_theta,             0.0;


        return T_inverse * angularVelocity;
    }


    Eigen::VectorXd buildGeneralizedVelocityFromRigidBodyState( const RigidBodyState & rigidBodyState )
    {


        // Reference: contract:mpc-model-velocity
        // Companion: ../pseudocode/CentroidalObservation.md#buildgeneralizedvelocityfromrigidbodystate-pseudocode
        // pseudo-code:
        // thetadot_b = computeZyxEulerRatesFromWorldAngularVelocity( theta_b, omega_W )
        //
        // v = [ pdot_b (3), thetadot_b (3), qdot_j (12) ]


        const Eigen::Vector3d eulerAngleRates = computeZyxEulerRatesFromWorldAngularVelocity( rigidBodyState.segment<3>( 0 ),
                                                                                              rigidBodyState.segment<3>( 18 ) );


        Eigen::VectorXd generalizedVelocity( 18 );
        generalizedVelocity << rigidBodyState.segment<3>( 21 ),
                               eulerAngleRates,
                               rigidBodyState.segment<12>( 24 );


        return generalizedVelocity;
    }


    Eigen::MatrixXd computeCentroidalMomentumMatrix( ocs2::PinocchioInterface & pinocchioInterface,
                                                     const Eigen::VectorXd &    generalizedConfiguration )
    {


        // Reference: contract:mpc-centroidal-map
        // Companion: ../pseudocode/CentroidalObservation.md#computecentroidalmomentummatrix-pseudocode
        // pseudo-code:
        // A_G( q ) = pinocchio::computeCentroidalMap( model, data, q )        (6 x 18)


        return pinocchio::computeCentroidalMap( pinocchioInterface.getModel(), pinocchioInterface.getData(), generalizedConfiguration );
    }


    Eigen::Matrix<double, 6, 1> computeCentroidalMomentum( const Eigen::MatrixXd & centroidalMomentumMatrix,
                                                           const Eigen::VectorXd & generalizedVelocity )
    {


        // Reference: eq:mpc-observed-momentum
        // Companion: ../pseudocode/CentroidalObservation.md#computecentroidalmomentum-pseudocode
        // pseudo-code:
        // h_G = A_G( q ) * v = A_b * qdot_b + A_j * qdot_j


        return centroidalMomentumMatrix * generalizedVelocity;
    }


    Eigen::Matrix<double, 6, 1> computeNormalizedMomentum( const Eigen::Matrix<double, 6, 1> & centroidalMomentum,
                                                           double                              robotMass )
    {


        // Reference: eq:mpc-observed-state
        // Companion: ../pseudocode/CentroidalObservation.md#computenormalizedmomentum-pseudocode
        // pseudo-code:
        // h_G / m


        return centroidalMomentum / robotMass;
    }


    double computeUnwrappedYaw( double measuredYaw, double previousYaw )
    {


        // Reference: contract:mpc-unwrap-yaw
        // Companion: ../pseudocode/CentroidalObservation.md#computeunwrappedyaw-pseudocode
        // pseudo-code:
        // psi_k = psi_(k-1) + wrap_(-pi, pi]( psi_measured - psi_(k-1) )
        //
        // wrap_(-pi, pi]( a ) = a - 2*pi * ceil( ( a - pi ) / ( 2*pi ) )


        const double difference = measuredYaw - previousYaw;


        return previousYaw + difference - 2.0 * M_PI * std::ceil( ( difference - M_PI ) / ( 2.0 * M_PI ) );
    }


    double computeUnwrappedAngle( double angle, double referenceAngle ) //MARK: move this to a utilities file, as this is a generic math util
    {


        // pseudo-code:
        // alpha_unwrapped = alpha_ref + wrap_(-pi, pi]( alpha - alpha_ref )
        //
        // wrap_(-pi, pi]( a ) = a - 2*pi * ceil( ( a - pi ) / ( 2*pi ) )


        const double difference = angle - referenceAngle;


        return referenceAngle + difference - 2.0 * M_PI * std::ceil( ( difference - M_PI ) / ( 2.0 * M_PI ) );
    }


    Eigen::VectorXd getCentroidalState( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                        const Eigen::Vector3d &              basePosition,
                                        const Eigen::Vector3d &              baseOrientation,
                                        const Eigen::Matrix<double, 12, 1> & jointPositions )
    {


        // Reference: eq:mpc-observed-state
        // Companion: ../pseudocode/CentroidalObservation.md#getcentroidalstate-pseudocode
        // pseudo-code:
        // x_est = [ h_G/m (6), p_b (3), theta_b (3), q_j (12) ]


        Eigen::VectorXd centroidalState( 24 );
        centroidalState << normalizedMomentum,
                           basePosition,
                           baseOrientation,
                           jointPositions;


        return centroidalState;
    }


    Eigen::VectorXd buildCentroidalState( const RigidBodyState &     rigidBodyState,
                                          double                     previousYaw,
                                          ocs2::PinocchioInterface & pinocchioInterface,
                                          double                     robotMass )
    {


        // Reference: eq:mpc-observed-state
        // Companion: ../pseudocode/CentroidalObservation.md#buildcentroidalstate-pseudocode
        // pseudo-code:
        // q       = getGeneralizedConfigurationFromRigidBodyState( s )
        // v       = buildGeneralizedVelocityFromRigidBodyState( s )
        // A_G     = computeCentroidalMomentumMatrix( model, q )
        // h_G     = computeCentroidalMomentum( A_G, v )
        // h_G / m = computeNormalizedMomentum( h_G, m )
        // psi     = computeUnwrappedYaw( psi_measured, psi_previous )
        //
        // x_est   = getCentroidalState( h_G/m, p_b, ( psi, theta, phi ), q_j )


        const Eigen::VectorXd             generalizedConfiguration = getGeneralizedConfigurationFromRigidBodyState( rigidBodyState );
        const Eigen::VectorXd             generalizedVelocity      = buildGeneralizedVelocityFromRigidBodyState( rigidBodyState );
        const Eigen::MatrixXd             centroidalMomentumMatrix = computeCentroidalMomentumMatrix( pinocchioInterface, generalizedConfiguration );
        const Eigen::Matrix<double, 6, 1> centroidalMomentum       = computeCentroidalMomentum( centroidalMomentumMatrix, generalizedVelocity );
        const Eigen::Matrix<double, 6, 1> normalizedMomentum       = computeNormalizedMomentum( centroidalMomentum, robotMass );
        const double                      unwrappedYaw             = computeUnwrappedYaw( rigidBodyState( 0 ), previousYaw );


        const Eigen::Vector3d baseOrientation( unwrappedYaw, rigidBodyState( 1 ), rigidBodyState( 2 ) );


        return getCentroidalState( normalizedMomentum, rigidBodyState.segment<3>( 3 ), baseOrientation, rigidBodyState.segment<12>( 6 ) );
    }


    Eigen::VectorXd convertRigidBodyStateToCentroidalState( const RigidBodyState &                rigidBodyState,
                                                            ocs2::CentroidalModelRbdConversions & rbdConversions )
    {


        // pseudo-code:
        // x = rbdConversions.computeCentroidalStateFromRbdModel( s )


        return rbdConversions.computeCentroidalStateFromRbdModel( rigidBodyState );
    }


    ocs2::SystemObservation buildOcs2SystemObservation( double                  time,
                                                        const Eigen::VectorXd & estimatedState,
                                                        const ContactFlags &    measuredContactFlags,
                                                        const Eigen::VectorXd & lastInput )
    {


        // Reference: contract:mpc-observation-packet
        // Companion: ../pseudocode/CentroidalObservation.md#buildocs2systemobservation-pseudocode
        // pseudo-code:
        // mode = computeContactModeFromFlags( measured contact flags )        (measured, not planned)
        //
        // observation.time  = t
        // observation.state = x_est
        // observation.input = u_last        (last evaluated policy input; nominal input before the first policy)
        // observation.mode  = mode


        const std::size_t measuredMode = computeContactModeFromFlags( measuredContactFlags );


        ocs2::SystemObservation observation;
        observation.time  = time;
        observation.state = estimatedState;
        observation.input = lastInput;
        observation.mode  = measuredMode;


        return observation;
    }

}  // namespace terrain_aware_legged_mpc
