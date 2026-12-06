/**
This class computes the feet positions and the legs' inverse kinematics from the robot's URDF, with Pinocchio
*/

#include "locomotion_reference/swing_leg_controller/RobotKinematics.hpp"

#include <algorithm>
#include <stdexcept>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>


namespace locomotion_reference
{

    RobotKinematics::RobotKinematics( const std::string &                         urdfPath,
                                      const std::array<std::string, NUM_JOINTS> & jointNames,
                                      const std::array<std::string, NUM_LEGS> &   footFrames,
                                      const InverseKinematicsSettings &           settings )
    {


        // pseudo-code:
        // model = fixed-base model of the URDF
        // for each joint name i: q index_i, v index_i = its slots in Pinocchio's configuration and velocity vectors
        // for each foot: frame id = its frame in the model


        this->settings = settings;


        // fixed base: the URDF root link ( base ) is the model's world, so every position is in the base frame
        pinocchio::urdf::buildModel( urdfPath, model );
        data = pinocchio::Data( model );


        // Pinocchio orders the joints by the URDF tree, not by joint_names: map each name to its slot once
        for ( int i = 0; i < NUM_JOINTS; ++i )
        {
            if ( !model.existJointName( jointNames[ i ] ) )
            {
                throw std::invalid_argument( "Joint '" + jointNames[ i ] + "' is not in the URDF " + urdfPath );
            }
            const pinocchio::JointIndex jointId = model.getJointId( jointNames[ i ] );
            qIndices[ i ] = model.joints[ jointId ].idx_q();
            vIndices[ i ] = model.joints[ jointId ].idx_v();
        }


        for ( int leg = 0; leg < NUM_LEGS; ++leg )
        {
            if ( !model.existFrame( footFrames[ leg ] ) )
            {
                throw std::invalid_argument( "Foot frame '" + footFrames[ leg ] + "' is not in the URDF " + urdfPath );
            }
            footFrameIds[ leg ] = model.getFrameId( footFrames[ leg ] );
        }
    }


    Eigen::VectorXd RobotKinematics::convertJointVectorToPinocchioConfiguration( const JointVector & jointPositions ) const
    {


        // Reference: contract:locomotion-pinocchio-joint-order
        // Companion: ../../pseudocode/RobotKinematics.md#convertjointvectortopinocchioconfiguration-pseudocode
        // pseudo-code:
        // q = neutral configuration
        // q[ q index_i ] = jointPositions[ i ] for each of the 12 joints


        Eigen::VectorXd q = pinocchio::neutral( model );
        for ( int i = 0; i < NUM_JOINTS; ++i )
        {
            q[ qIndices[ i ] ] = jointPositions[ i ];
        }


        return q;
    }


    Eigen::Vector3d RobotKinematics::computeFootPosition( int leg, const JointVector & jointPositions ) const
    {


        // Reference: contract:locomotion-pinocchio-foot-position
        // Companion: ../../pseudocode/RobotKinematics.md#computefootposition-robotkinematics-pseudocode
        // pseudo-code:
        // p_foot = translation of the foot frame placement FK( q ), base frame


        const Eigen::VectorXd q = convertJointVectorToPinocchioConfiguration( jointPositions );


        pinocchio::forwardKinematics( model, data, q );


        return pinocchio::updateFramePlacement( model, data, footFrameIds[ leg ] ).translation();
    }


    Eigen::Vector3d RobotKinematics::solveInverseKinematics( int                     leg,
                                                             const Eigen::Vector3d & footPosition,
                                                             const JointVector &     seed,
                                                             double *                residual ) const
    {


        // Reference: alg:locomotion-solve-inverse-kinematics
        // Companion: ../../pseudocode/RobotKinematics.md#solveinversekinematics-pseudocode
        // pseudo-code:
        // q = seed
        // repeat up to maximumIterations:
        //     e  = p_target - FK( q )                           foot position error, base frame
        //     stop if |e| < tolerance
        //     J  = d FK / d q_leg                               3 x 3, the leg's columns of the foot frame Jacobian
        //     q_leg += J^T ( J J^T + lambda^2 I )^-1 e         damped least squares step
        //     clamp q_leg to the URDF joint limits
        // residual = | p_target - FK( q ) |
        //
        // robust alternative: ( J J^T + lambda^2 I ).ldlt().solve( e )


        Eigen::VectorXd             q             = convertJointVectorToPinocchioConfiguration( seed );
        Eigen::MatrixXd             frameJacobian = Eigen::MatrixXd::Zero( 6, model.nv );
        const pinocchio::FrameIndex frameId       = footFrameIds[ leg ];


        for ( int iteration = 0; iteration < settings.maximumIterations; ++iteration )
        {
            pinocchio::forwardKinematics( model, data, q );
            const Eigen::Vector3d error = footPosition - pinocchio::updateFramePlacement( model, data, frameId ).translation();
            if ( error.norm() < settings.tolerance )
            {
                break;
            }

            // linear rows of the Jacobian in the base axes ( LOCAL_WORLD_ALIGNED ), only this leg's three columns
            frameJacobian.setZero();
            pinocchio::computeFrameJacobian( model, data, q, frameId, pinocchio::LOCAL_WORLD_ALIGNED, frameJacobian );
            Eigen::Matrix3d legJacobian;
            for ( int joint = 0; joint < 3; ++joint )
            {
                legJacobian.col( joint ) = frameJacobian.block<3, 1>( 0, vIndices[ 3 * leg + joint ] );
            }

            const Eigen::Matrix3d damped = legJacobian * legJacobian.transpose() + settings.damping * settings.damping * Eigen::Matrix3d::Identity();
            const Eigen::Vector3d step   = legJacobian.transpose() * damped.inverse() * error;    // was damped.ldlt().solve( error )

            for ( int joint = 0; joint < 3; ++joint )
            {
                const int index = qIndices[ 3 * leg + joint ];
                q[ index ] = std::clamp( q[ index ] + step[ joint ], model.lowerPositionLimit[ index ], model.upperPositionLimit[ index ] );
            }
        }


        if ( residual != nullptr )
        {
            pinocchio::forwardKinematics( model, data, q );
            *residual = ( footPosition - pinocchio::updateFramePlacement( model, data, frameId ).translation() ).norm();
        }


        return Eigen::Vector3d( q[ qIndices[ 3 * leg ] ], q[ qIndices[ 3 * leg + 1 ] ], q[ qIndices[ 3 * leg + 2 ] ] );
    }

}
