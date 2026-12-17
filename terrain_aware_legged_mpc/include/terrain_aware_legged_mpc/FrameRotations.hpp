/**
 * @file FrameRotations.hpp
 * @brief Declarations of the base orientation building blocks of the MPC: ZYX Euler angles, quaternions and rotation
 *        matrices of the base in W, and the re-expression of vectors between the base frame and W. ROS-free.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <Eigen/Dense>


namespace terrain_aware_legged_mpc{


    /**
     * Compute ZYX Euler angles from a unit quaternion.
     *
     * pseudo-code:
     *     psi   = atan2( 2*( w*z + x*y ), 1 - 2*( y^2 + z^2 ) )
     *     theta = asin( clip( 2*( w*y - z*x ), -1, 1 ) )
     *     phi   = atan2( 2*( w*x + y*z ), 1 - 2*( x^2 + y^2 ) )
     *
     * @param orientation  Unit quaternion ( w, x, y, z ), base in W.
     * @return             rad, theta_b = ( yaw, pitch, roll ).
     */
    Eigen::Vector3d convertQuaternionToZyxEulerAngles( const Eigen::Quaterniond & orientation ); 

    /**
     * Convert ZYX Euler angles to a unit quaternion (the inverse of convertQuaternionToZyxEulerAngles).
     *
     * pseudo-code:
     *     q = q_z( psi ) * q_y( theta ) * q_x( phi )        (R_WB = R_z( psi ) R_y( theta ) R_x( phi ))
     *
     * @param zyxEulerAngles  rad, ( yaw, pitch, roll ).
     * @return                Unit quaternion ( w, x, y, z ), base in W.
     */
    Eigen::Quaterniond convertZyxEulerAnglesToQuaternion( const Eigen::Vector3d & zyxEulerAngles );

    /**
     * Compute the rotation matrix R_WB from ZYX Euler angles.
     *
     * pseudo-code:
     *     R_WB = R_z( psi ) * R_y( theta ) * R_x( phi )
     *
     * @param zyxEulerAngles  rad, ( yaw, pitch, roll ).
     * @return                R_WB, rotation of the base frame B relative to W.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; use convertZyxEulerAnglesToQuaternion(...).toRotationMatrix(). See CODE_REVIEW.md" )]]
    Eigen::Matrix3d computeRotationMatrixFromZyxEulerAngles( const Eigen::Vector3d & zyxEulerAngles );

    /**
     * Convert a rotation matrix R_WB to ZYX Euler angles.
     *
     * pseudo-code:
     *     psi   = atan2( R( 1, 0 ), R( 0, 0 ) )
     *     theta = asin( clip( -R( 2, 0 ), -1, 1 ) )
     *     phi   = atan2( R( 2, 1 ), R( 2, 2 ) )
     *
     * @param rotation  R_WB.
     * @return          rad, ( yaw, pitch, roll ).
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; use convertQuaternionToZyxEulerAngles. See CODE_REVIEW.md" )]]
    Eigen::Vector3d convertRotationMatrixToZyxEulerAngles( const Eigen::Matrix3d & rotation );

    /**
     * Rotate a base-frame vector into W (the vector is the same quantity, re-expressed; nothing is translated).
     *
     * pseudo-code:
     *     v_W = R_WB( quaternion ) * v_B
     *
     * @param orientation  Unit quaternion of the base in W; it specifies the rotation, not the rotated quantity.
     * @param vector       v_B, a vector in the base frame (for example the odometry twist).
     * @return             v_W, the same vector in W.
     */
    Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Quaterniond & orientation,
                                             const Eigen::Vector3d &    vector );

    /**
     * Rotate a base-frame vector into W, rotation given as a matrix.
     *
     * pseudo-code:
     *     v_W = R_WB * v_B
     *
     * @param rotation  R_WB.
     * @param vector    v_B.
     * @return          v_W.
     */
    Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Matrix3d & rotation,
                                             const Eigen::Vector3d & vector );

    /**
     * Rotate a W vector into the base frame (the reverse of rotateBaseVectorToWorld).
     *
     * pseudo-code:
     *     v_B = R_WB( quaternion )^T * v_W
     *
     * @param orientation  Unit quaternion of the base in W.
     * @param vector       v_W.
     * @return             v_B.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )]]
    Eigen::Vector3d rotateWorldVectorToBase( const Eigen::Quaterniond & orientation,
                                             const Eigen::Vector3d &    vector );


}  // namespace terrain_aware_legged_mpc
