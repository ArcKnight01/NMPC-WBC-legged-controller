/**
Base orientation building blocks: ZYX Euler angles, quaternions and rotation matrices of the base in W, and vectors
re-expressed between the base frame and W
*/

#include "terrain_aware_legged_mpc/FrameRotations.hpp"

#include <algorithm>
#include <cmath>


namespace terrain_aware_legged_mpc
{

    Eigen::Vector3d convertQuaternionToZyxEulerAngles( const Eigen::Quaterniond & orientation )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#convertquaterniontozyxeulerangles-pseudocode
        // pseudo-code:
        // psi   = atan2( 2*( w*z + x*y ), 1 - 2*( y^2 + z^2 ) )
        // theta = asin( clip( 2*( w*y - z*x ), -1, 1 ) )
        // phi   = atan2( 2*( w*x + y*z ), 1 - 2*( x^2 + y^2 ) )


        const double w = orientation.w();
        const double x = orientation.x();
        const double y = orientation.y();
        const double z = orientation.z();


        const double psi   = std::atan2( 2.0 * ( w * z + x * y ), 1.0 - 2.0 * ( y * y + z * z ) );
        const double theta = std::asin( std::clamp( 2.0 * ( w * y - z * x ), -1.0, 1.0 ) );
        const double phi   = std::atan2( 2.0 * ( w * x + y * z ), 1.0 - 2.0 * ( x * x + y * y ) );


        return Eigen::Vector3d( psi, theta, phi );
    }


    Eigen::Quaterniond convertZyxEulerAnglesToQuaternion( const Eigen::Vector3d & zyxEulerAngles )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#convertzyxeuleranglestoquaternion-pseudocode
        // pseudo-code:
        // q = q_z( psi ) * q_y( theta ) * q_x( phi )        (R_WB = R_z( psi ) R_y( theta ) R_x( phi ))


        return Eigen::AngleAxisd( zyxEulerAngles( 0 ), Eigen::Vector3d::UnitZ() )
             * Eigen::AngleAxisd( zyxEulerAngles( 1 ), Eigen::Vector3d::UnitY() )
             * Eigen::AngleAxisd( zyxEulerAngles( 2 ), Eigen::Vector3d::UnitX() );
    }


    Eigen::Matrix3d computeRotationMatrixFromZyxEulerAngles( const Eigen::Vector3d & zyxEulerAngles )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#computerotationmatrixfromzyxeulerangles-pseudocode
        // pseudo-code:
        // R_WB = R_z( psi ) * R_y( theta ) * R_x( phi )


        return convertZyxEulerAnglesToQuaternion( zyxEulerAngles ).toRotationMatrix();
    }


    Eigen::Vector3d convertRotationMatrixToZyxEulerAngles( const Eigen::Matrix3d & rotation )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#convertrotationmatrixtozyxeulerangles-pseudocode
        // pseudo-code:
        // psi   = atan2( R( 1, 0 ), R( 0, 0 ) )
        // theta = asin( clip( -R( 2, 0 ), -1, 1 ) )
        // phi   = atan2( R( 2, 1 ), R( 2, 2 ) )


        const double psi   = std::atan2( rotation( 1, 0 ), rotation( 0, 0 ) );
        const double theta = std::asin( std::clamp( -rotation( 2, 0 ), -1.0, 1.0 ) );
        const double phi   = std::atan2( rotation( 2, 1 ), rotation( 2, 2 ) );


        return Eigen::Vector3d( psi, theta, phi );
    }


    Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Quaterniond & orientation,
                                             const Eigen::Vector3d &    vector )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#rotatebasevectortoworld-pseudocode
        // pseudo-code:
        // v_W = R_WB( quaternion ) * v_B


        return orientation.toRotationMatrix() * vector;
    }


    Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Matrix3d & rotation,
                                             const Eigen::Vector3d & vector )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#rotatebasevectortoworld-matrix-pseudocode
        // pseudo-code:
        // v_W = R_WB * v_B


        return rotation * vector;
    }


    Eigen::Vector3d rotateWorldVectorToBase( const Eigen::Quaterniond & orientation,
                                             const Eigen::Vector3d &    vector )
    {


        // Reference: Gap (ZYX convention of 00.01, no labelled equation yet)
        // Companion: ../pseudocode/FrameRotations.md#rotateworldvectortobase-pseudocode
        // pseudo-code:
        // v_B = R_WB( quaternion )^T * v_W


        return orientation.toRotationMatrix().transpose() * vector;
    }

}  // namespace terrain_aware_legged_mpc
