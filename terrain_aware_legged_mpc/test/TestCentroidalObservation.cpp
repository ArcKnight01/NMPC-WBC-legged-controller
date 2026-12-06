/**
Comparison of the explicit rigid-body-to-centroidal conversion (buildCentroidalState) with the OCS2-backed one
(convertRigidBodyStateToCentroidalState, CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel) on
identical inputs and conventions: frames (W, ZYX Euler angles yaw-pitch-roll), state ordering and yaw handling
*/

#include <cmath>

#include <gtest/gtest.h>

#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>

#include "Go2TestModel.hpp"
#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"


namespace
{

    /** A walking-like rigid-body state with every block nonzero, so ordering mistakes show up. */
    terrain_aware_legged_mpc::RigidBodyState buildExampleRigidBodyState( double yaw )
    {
        terrain_aware_legged_mpc::RigidBodyState s;
        s << yaw, 0.08, -0.05,                                                       // theta_b: yaw, pitch, roll
             1.2, -0.4, 0.31,                                                        // p_b, W
             0.05, 0.75, -1.5, -0.04, 0.7, -1.4, 0.03, 0.8, -1.45, -0.02, 0.72, -1.5,  // q_j
             0.1, -0.2, 0.4,                                                         // omega_W
             0.6, 0.1, -0.05,                                                        // pdot_b, W
             0.5, -1.0, 2.0, -0.3, 0.8, -1.5, 0.2, -0.6, 1.2, 0.1, 0.4, -0.9;          // qdot_j
        return s;
    }

}


TEST( CentroidalObservation, EulerRatesMatchOcs2 )
{
    const Eigen::Vector3d theta( 0.7, 0.2, -0.1 );
    const Eigen::Vector3d omega( 0.3, -0.5, 0.9 );

    const Eigen::Vector3d explicitRates = terrain_aware_legged_mpc::computeZyxEulerRatesFromWorldAngularVelocity( theta, omega );
    const Eigen::Vector3d ocs2Rates     = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>( theta, omega );

    EXPECT_NEAR( ( explicitRates - ocs2Rates ).norm(), 0.0, 1e-12 );
}


TEST( CentroidalObservation, ExplicitAndOcs2ConversionsAgree )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    ocs2::CentroidalModelRbdConversions         rbdConversions( model.pinocchioInterface, model.centroidalModelInfo );

    const terrain_aware_legged_mpc::RigidBodyState s = buildExampleRigidBodyState( 0.9 );

    // previous yaw equal to the measured yaw: the unwrapping changes nothing, so the paths must agree exactly
    const Eigen::VectorXd explicitState = terrain_aware_legged_mpc::buildCentroidalState( s, 0.9, model.pinocchioInterface, model.centroidalModelInfo.robotMass );
    const Eigen::VectorXd ocs2State     = terrain_aware_legged_mpc::convertRigidBodyStateToCentroidalState( s, rbdConversions );

    ASSERT_EQ( explicitState.size(), 24 );
    ASSERT_EQ( ocs2State.size(), 24 );
    EXPECT_NEAR( ( explicitState - ocs2State ).norm(), 0.0, 1e-9 );
}


TEST( CentroidalObservation, OnlyTheExplicitPathUnwrapsYaw )
{
    terrain_aware_legged_mpc_test::Go2TestModel model = terrain_aware_legged_mpc_test::loadGo2TestModel( 0 );
    ocs2::CentroidalModelRbdConversions         rbdConversions( model.pinocchioInterface, model.centroidalModelInfo );

    // measured yaw -3.1 rad just after a wrap, previous yaw 3.1 rad: the explicit path keeps it near 3.1
    const terrain_aware_legged_mpc::RigidBodyState s = buildExampleRigidBodyState( -3.1 );

    const Eigen::VectorXd explicitState = terrain_aware_legged_mpc::buildCentroidalState( s, 3.1, model.pinocchioInterface, model.centroidalModelInfo.robotMass );
    const Eigen::VectorXd ocs2State     = terrain_aware_legged_mpc::convertRigidBodyStateToCentroidalState( s, rbdConversions );

    EXPECT_NEAR( explicitState( 9 ), 2.0 * M_PI - 3.1, 1e-12 );
    EXPECT_NEAR( ocs2State( 9 ), -3.1, 1e-12 );

    // everything else is identical
    Eigen::VectorXd difference = explicitState - ocs2State;
    difference( 9 ) = 0.0;
    EXPECT_NEAR( difference.norm(), 0.0, 1e-9 );
}
