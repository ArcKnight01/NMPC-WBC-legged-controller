/**
Changes of frame between the world (odom) frame, the base frame and the level heading frame
*/

#include "locomotion_reference/FrameTransforms.hpp"

#include <cmath>


namespace locomotion_reference
{

    Eigen::Quaterniond computeHeadingOrientation( const Eigen::Quaterniond & orientation )
    {


        // pseudo-code:
        // R     = rotation matrix of the orientation
        // psi   = atan2( R_10, R_00 )                      yaw: the heading of the body x axis in the world xy plane
        // q_psi = rotation about z by psi


        const Eigen::Matrix3d R   = orientation.toRotationMatrix();
        const double          yaw = std::atan2( R( 1, 0 ), R( 0, 0 ) );


        return Eigen::Quaterniond( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) );
    }


    Eigen::Vector3d computeWorldPosition( const Eigen::Vector3d &    framePosition,
                                          const Eigen::Quaterniond & frameOrientation,
                                          const Eigen::Vector3d &    positionInFrame )
    {


        // Reference: alg:locomotion-compute-world-position
        // Companion: ../pseudocode/FrameTransforms.md#computeworldposition-pseudocode
        // pseudo-code:
        // p_world = p_frame + R_frame p_in_frame


        return framePosition + frameOrientation * positionInFrame;
    }


    Eigen::Vector3d computeFramePosition( const Eigen::Vector3d &    framePosition,
                                          const Eigen::Quaterniond & frameOrientation,
                                          const Eigen::Vector3d &    worldPosition )
    {


        // Reference: alg:locomotion-compute-frame-position
        // Companion: ../pseudocode/FrameTransforms.md#computeframeposition-pseudocode
        // pseudo-code:
        // p_in_frame = inverse( R_frame ) ( p_world - p_frame )


        return frameOrientation.inverse() * ( worldPosition - framePosition );
    }
}
