/**
 * @file Go2WbcTestFixture.hpp
 * @brief The Go2 model and a standing operating point for the WBC tests: the Pinocchio model the WBC node builds
 *        (go2_description URDF, translation + ZYX root), its task.info limits, and a standing planned sample.
 */

#pragma once

#include <array>
#include <string>
#include <vector>

#include <pinocchio/fwd.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <pinocchio/algorithm/center-of-mass.hpp>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"
#include "terrain_aware_legged_wbc/WbcTick.hpp"


namespace terrain_aware_legged_wbc_test
{

    /** Controller joint order, as the WBC node requires. */
    inline const std::vector<std::string> GO2_JOINT_NAMES = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                                              "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };

    /** The Go2 model, its limits and the standing joint positions. */
    struct Go2WbcModel{
        ocs2::PinocchioInterface                  pinocchioInterface;
        Eigen::Matrix<double, 12, 1>              standingJoints;     // rad, reference.info defaultJointState
        terrain_aware_legged_wbc::JointVector     torqueLimits;       // N m, task.info torqueLimitsTask per leg
        double                                    mass;               // kg
        double                                    frictionCoefficient;
    };


    /**
     * Load the Go2 model as the WBC node does.
     *
     * @return  The model, standing joints and task.info limits.
     */
    inline Go2WbcModel loadGo2WbcModel()
    {
        const std::string share    = ament_index_cpp::get_package_share_directory( "go2_description" );
        const std::string taskFile = share + "/config/ocs2/task.info";

        ocs2::PinocchioInterface pinocchioInterface = ocs2::centroidal_model::createPinocchioInterface( share + "/urdf/robot.urdf", GO2_JOINT_NAMES );
        const ocs2::vector_t     standingJoints     = ocs2::centroidal_model::loadDefaultJointState( 12, share + "/config/ocs2/reference.info" );

        Eigen::Vector3d legTorqueLimits;
        ocs2::loadData::loadEigenMatrix( taskFile, "torqueLimitsTask", legTorqueLimits );
        terrain_aware_legged_wbc::JointVector torqueLimits;
        for ( int i = 0; i < 12; ++i )
        {
            torqueLimits[ i ] = legTorqueLimits[ i % 3 ];
        }
        double frictionCoefficient = 0.0;
        ocs2::loadData::loadCppDataType( taskFile, "frictionConeTask.frictionCoefficient", frictionCoefficient );

        const double mass = pinocchio::computeTotalMass( pinocchioInterface.getModel() );
        return { pinocchioInterface, standingJoints, torqueLimits, mass, frictionCoefficient };
    }


    /**
     * Build a measured rigid-body state (OCS2 order) at a base pose and joint positions, at rest.
     *
     * @param model        The Go2 model (standing joints).
     * @param baseHeight   m, base z in odom.
     * @param orientation  rad, ( yaw, pitch, roll ).
     * @return             RigidBodyState ( theta_b, p_b, q_j, omega_W, pdot_b, qdot_j ).
     */
    inline terrain_aware_legged_mpc::RigidBodyState buildStandingRigidBodyState( const Go2WbcModel &     model,
                                                                                 double                  baseHeight,
                                                                                 const Eigen::Vector3d & orientation = Eigen::Vector3d::Zero() )
    {
        terrain_aware_legged_mpc::RigidBodyState state = terrain_aware_legged_mpc::RigidBodyState::Zero();
        state.segment<3>( 0 )  = orientation;
        state.segment<3>( 3 )  = Eigen::Vector3d( 0.0, 0.0, baseHeight );
        state.segment<12>( 6 ) = model.standingJoints;
        return state;
    }


    /**
     * Build a standing planned sample: zero momentum, the measured configuration, the weight shared by the planned
     * stance feet, and zero joint rates.
     *
     * @param model  The Go2 model.
     * @param q      Planned configuration, shape (18,).
     * @param mode   OCS2 contact mode.
     * @return       x* = ( 0_6, q ), u* = ( f_i = m g / n_st on stance feet, 0_12 ).
     */
    inline terrain_aware_legged_wbc::NominalSample buildStandingSample( const Go2WbcModel & model, const Eigen::VectorXd & q, size_t mode )
    {
        const terrain_aware_legged_mpc::ContactFlags flags = terrain_aware_legged_mpc::computeContactFlagsFromMode( mode );
        int stanceCount = 0;
        for ( bool isStance : flags )
        {
            stanceCount += isStance ? 1 : 0;
        }

        terrain_aware_legged_wbc::NominalSample sample;
        sample.mode  = mode;
        sample.state = Eigen::VectorXd::Zero( 24 );
        sample.state.tail<18>() = q;
        sample.input = Eigen::VectorXd::Zero( 24 );
        for ( int i = 0; i < 4; ++i )
        {
            if ( flags[ i ] )
            {
                sample.input[ 3 * i + 2 ] = model.mass * 9.81 / stanceCount;
            }
        }
        return sample;
    }


    /**
     * Tight acceptance tolerances for the tests (the commissioning values are unknown; these test the mathematics).
     *
     * @return  Every residual tolerance 1e-6, rcond floor 1e-6.
     */
    inline terrain_aware_legged_wbc::WbcAcceptanceTolerances buildTestTolerances()
    {
        return { 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6 };
    }

}
