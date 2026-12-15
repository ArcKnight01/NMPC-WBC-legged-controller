/**
 * @file Go2TestModel.hpp
 * @brief The Go2 robot model for the tests that need one: the Pinocchio model and centroidal model info built
 *        from go2_description's URDF and OCS2 files, as the MPC node builds them.
 */

#pragma once

#include <string>
#include <vector>

#include <pinocchio/fwd.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>


namespace terrain_aware_legged_mpc_test
{

    /** Represents the Go2 model in the MPC's convention, built as MpcNode builds it (legs FL, FR, RL, RR). */
    struct Go2TestModel{

        /// Pinocchio model from go2_description's URDF, joints in the order FL, FR, RL, RR (hip, thigh, calf).
        ocs2::PinocchioInterface  pinocchioInterface;

        /// Centroidal model information (dimensions, mass, foot frames) with reference.info's standing joints.
        ocs2::CentroidalModelInfo centroidalModelInfo;
    };


    /**
     * Load the Go2 model from go2_description.
     *
     * @param centroidalModelType  0 for the full centroidal model (as in task.info), 1 for single rigid body.
     * @return                     The Pinocchio model and centroidal model info.
     */
    inline Go2TestModel loadGo2TestModel( int centroidalModelType = 0 )
    {
        const std::string              share      = ament_index_cpp::get_package_share_directory( "go2_description" );
        const std::vector<std::string> jointNames = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                                      "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };
        const std::vector<std::string> footNames  = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };

        ocs2::PinocchioInterface pinocchioInterface = ocs2::centroidal_model::createPinocchioInterface( share + "/urdf/robot.urdf", jointNames );
        const ocs2::vector_t     standingJoints     = ocs2::centroidal_model::loadDefaultJointState( 12, share + "/config/ocs2/reference.info" );

        ocs2::CentroidalModelInfo info = ocs2::centroidal_model::createCentroidalModelInfo( pinocchioInterface, static_cast<ocs2::CentroidalModelType>( centroidalModelType ),
                                                                                            standingJoints, footNames, {} );

        return { pinocchioInterface, info };
    }

}
