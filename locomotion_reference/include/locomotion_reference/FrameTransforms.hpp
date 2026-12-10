#pragma once
#include <Eigen/Dense>


namespace locomotion_reference
{

    /**
     * Compute the heading orientation: the yaw of an orientation with its roll and pitch removed. The heading frame is
     * level, so footholds expressed in it do not tilt sideways or into the ground when the body rolls or pitches.
     *
     * @param orientation  Base orientation, world frame.
     * @return             Rotation about the world z axis by the base yaw.
     */
    Eigen::Quaterniond computeHeadingOrientation( const Eigen::Quaterniond & orientation );

    /**
     * Compute the world position of a point given in a moving frame.
     *
     * @param framePosition     Origin of the frame, world frame, m.
     * @param frameOrientation  Orientation of the frame, world frame.
     * @param positionInFrame   The point in the frame, m.
     * @return                  The point in the world frame, m.
     */
    Eigen::Vector3d computeWorldPosition( const Eigen::Vector3d &    framePosition,
                                          const Eigen::Quaterniond & frameOrientation,
                                          const Eigen::Vector3d &    positionInFrame );

    /**
     * Compute the position of a world point relative to a moving frame, in that frame's axes.
     *
     * @param framePosition     Origin of the frame, world frame, m.
     * @param frameOrientation  Orientation of the frame, world frame.
     * @param worldPosition     The point in the world frame, m.
     * @return                  The point in the frame, m.
     */
    Eigen::Vector3d computeFramePosition( const Eigen::Vector3d &    framePosition,
                                          const Eigen::Quaterniond & frameOrientation,
                                          const Eigen::Vector3d &    worldPosition );
}
