/**
Conversions between ROS 2 messages and the MPC core types, used only by the MPC node
*/

#include "terrain_aware_legged_mpc/MessageConversions.hpp"
#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <ocs2_ros_interfaces/mpc/MPC_ROS_Interface.h>


namespace
{

    // MPC_ROS_Interface::createMpcPolicyMsg is a protected static member. A using-declaration in a derived struct
    // makes it callable here without running an MPC_ROS_Interface (the struct is never instantiated), so the policy
    // message is built by OCS2's own serialization and validation rather than a copy of it.
    struct PolicyMessageBuilder : public ocs2::MPC_ROS_Interface
    {
        using ocs2::MPC_ROS_Interface::createMpcPolicyMsg;
    };

}


namespace terrain_aware_legged_mpc
{

    // 1. Time

    double convertTimeToSeconds( const builtin_interfaces::msg::Time & stamp )
    {


        // pseudo-code:
        // t = sec + nanosec * 1e-9


        return static_cast<double>( stamp.sec ) + static_cast<double>( stamp.nanosec ) * 1e-9;
    }


    // 2. State inputs

    std::vector<std::size_t> getMessageJointIndices( const std::vector<std::string> & messageJointNames,
                                                     const std::vector<std::string> & jointNames )
    {


        // pseudo-code:
        // for each model joint j:
        //     n[ j ] = index of jointNames[ j ] in messageJointNames
        //     if jointNames[ j ] is missing or repeated: error naming the joint


        std::vector<std::size_t> messageJointIndices;
        for ( const std::string & jointName : jointNames )
        {
            const auto found        = std::find( messageJointNames.begin(), messageJointNames.end(), jointName );
            const bool isMissing    = found == messageJointNames.end();
            const bool isDuplicated = !isMissing && std::find( std::next( found ), messageJointNames.end(), jointName ) != messageJointNames.end();
            if ( isMissing || isDuplicated )
            {
                throw std::runtime_error( "joint state message has no unique joint " + jointName );
            }
            messageJointIndices.push_back( static_cast<std::size_t>( found - messageJointNames.begin() ) );
        }


        return messageJointIndices;
    }


    JointVectors convertJointStateMessageToJointVectors( const sensor_msgs::msg::JointState & message,
                                                         const std::vector<std::string> &     jointNames )
    {


        // pseudo-code:
        // if message.position or message.velocity is shorter than message.name: error
        //
        // n = getMessageJointIndices( message.name, jointNames )
        // for each model joint j:
        //     q_j[ j ]    = message.position[ n[ j ] ]
        //     qdot_j[ j ] = message.velocity[ n[ j ] ]


        if ( message.position.size() < message.name.size() || message.velocity.size() < message.name.size() )
        {
            throw std::runtime_error( "joint state message has fewer positions or velocities than joint names" );
        }

        const std::vector<std::size_t> messageJointIndices = getMessageJointIndices( message.name, jointNames );


        JointVectors jointVectors;
        for ( std::size_t j = 0; j < jointNames.size(); j++ )
        {
            jointVectors.positions( j )  = message.position[ messageJointIndices[ j ] ];
            jointVectors.velocities( j ) = message.velocity[ messageJointIndices[ j ] ];
        }


        return jointVectors;
    }


    Eigen::Vector3d convertQuaternionToZyxEulerAngles( const Eigen::Quaterniond & orientation )
    {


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


        // pseudo-code:
        // q = q_z( psi ) * q_y( theta ) * q_x( phi )        (R_WB = R_z( psi ) R_y( theta ) R_x( phi ))


        return Eigen::AngleAxisd( zyxEulerAngles( 0 ), Eigen::Vector3d::UnitZ() )
             * Eigen::AngleAxisd( zyxEulerAngles( 1 ), Eigen::Vector3d::UnitY() )
             * Eigen::AngleAxisd( zyxEulerAngles( 2 ), Eigen::Vector3d::UnitX() );
    }


    Eigen::Matrix3d computeRotationMatrixFromZyxEulerAngles( const Eigen::Vector3d & zyxEulerAngles )
    {


        // pseudo-code:
        // R_WB = R_z( psi ) * R_y( theta ) * R_x( phi )


        return convertZyxEulerAnglesToQuaternion( zyxEulerAngles ).toRotationMatrix();
    }


    Eigen::Vector3d convertRotationMatrixToZyxEulerAngles( const Eigen::Matrix3d & rotation )
    {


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


        // pseudo-code:
        // v_W = R_WB( quaternion ) * v_B


        return orientation.toRotationMatrix() * vector;
    }


    Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Matrix3d & rotation,
                                             const Eigen::Vector3d & vector )
    {


        // pseudo-code:
        // v_W = R_WB * v_B


        return rotation * vector;
    }


    Eigen::Vector3d rotateWorldVectorToBase( const Eigen::Quaterniond & orientation,
                                             const Eigen::Vector3d &    vector )
    {


        // pseudo-code:
        // v_B = R_WB( quaternion )^T * v_W


        return orientation.toRotationMatrix().transpose() * vector;
    }


    RigidBodyState buildRigidBodyState( const nav_msgs::msg::Odometry & odometryMessage,
                                        const JointVectors &            jointVectors )
    {


        // pseudo-code:
        // theta_b = convertQuaternionToZyxEulerAngles( odometry.pose.orientation )
        // p_b     = odometry.pose.position
        // omega_W = rotateBaseVectorToWorld( orientation, odometry.twist.angular )        (twist is in child_frame_id)
        // pdot_b  = rotateBaseVectorToWorld( orientation, odometry.twist.linear )
        //
        // s = [ theta_b, p_b, q_j, omega_W, pdot_b, qdot_j ]


        const geometry_msgs::msg::Pose &  pose  = odometryMessage.pose.pose;
        const geometry_msgs::msg::Twist & twist = odometryMessage.twist.twist;

        const Eigen::Quaterniond orientation( pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z );
        const Eigen::Vector3d    basePosition( pose.position.x, pose.position.y, pose.position.z );


        const Eigen::Vector3d baseOrientation = convertQuaternionToZyxEulerAngles( orientation );
        const Eigen::Vector3d angularVelocity = rotateBaseVectorToWorld( orientation, Eigen::Vector3d( twist.angular.x, twist.angular.y, twist.angular.z ) );
        const Eigen::Vector3d linearVelocity  = rotateBaseVectorToWorld( orientation, Eigen::Vector3d( twist.linear.x, twist.linear.y, twist.linear.z ) );


        RigidBodyState rigidBodyState;
        rigidBodyState << baseOrientation,
                          basePosition,
                          jointVectors.positions,
                          angularVelocity,
                          linearVelocity,
                          jointVectors.velocities;


        return rigidBodyState;
    }


    RigidBodyState convertRigidBodyStateMessageToRigidBodyState( const traversability_aware_legged_interfaces::msg::RigidBodyState & message )
    {


        // pseudo-code:
        // s = message.state        (36 values, already in the OCS2 order)


        return Eigen::Map<const RigidBodyState>( message.state.data() );
    }


    // 3. Command and locomotion reference inputs

    VelocityCommand convertTwistMessageToVelocityCommand( const geometry_msgs::msg::Twist & message )
    {


        // pseudo-code:
        // v_cmd        = ( message.linear.x, message.linear.y )        (heading frame)
        // yaw_rate_cmd = message.angular.z


        return { Eigen::Vector2d( message.linear.x, message.linear.y ), message.angular.z };
    }


    SpatialVelocityCommand convertTwistMessageToSpatialVelocityCommand( const geometry_msgs::msg::Twist & message )
    {


        // pseudo-code:
        // v_cmd     = ( message.linear.x, message.linear.y, message.linear.z )
        // omega_cmd = ( message.angular.x, message.angular.y, message.angular.z )


        return { Eigen::Vector3d( message.linear.x, message.linear.y, message.linear.z ),
                 Eigen::Vector3d( message.angular.x, message.angular.y, message.angular.z ) };
    }


    PlannedContactSchedule convertGaitScheduleMessageToPlannedContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message )
    {


        // pseudo-code:
        // t_w          = message.event_times[ 0 ]          (the stamp: the window starts inside the first phase)
        // switch_times = message.event_times[ 1 : ]
        //
        // for each phase k:
        //     c_k = computeContactFlagsFromMode( message.contacts[ k ] )        (bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR)


        PlannedContactSchedule plannedContactSchedule;
        plannedContactSchedule.windowStartTime = message.event_times.front();
        plannedContactSchedule.switchTimes.assign( message.event_times.begin() + 1, message.event_times.end() );

        for ( const std::uint8_t contacts : message.contacts )
        {
            plannedContactSchedule.phaseContactFlags.push_back( computeContactFlagsFromMode( contacts ) );
        }


        return plannedContactSchedule;
    }


    std::vector<Foothold> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message )
    {


        // pseudo-code:
        // for each foot i ( FL, FR, RL, RR ):
        //     p_i = ( data[ 3*i ], data[ 3*i + 1 ], data[ 3*i + 2 ] )        (W, m)
        //     n_i = ( 0, 0, 1 )        (the message carries no normal)
        //     valid_i = true           (the message carries no validity)


        std::vector<Foothold> footholds;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            footholds.push_back( { Eigen::Vector3d( message.data[ 3 * i ], message.data[ 3 * i + 1 ], message.data[ 3 * i + 2 ] ),
                                   Eigen::Vector3d::UnitZ(), true } );
        }


        return footholds;
    }


    std::vector<Foothold> convertFootholdPlanMessageToFootholds( const traversability_aware_legged_interfaces::msg::FootholdPlan & message )
    {


        // pseudo-code:
        // for each foot i ( FL, FR, RL, RR ):
        //     p_i     = message.footholds[ i ].position        (W, m, foot-frame height: the centre of the foot sphere)
        //     n_i     = message.footholds[ i ].normal / | normal |
        //     valid_i = message.footholds[ i ].is_valid        (false: flat-ground fallback, not from the terrain map)
        //     unknown_i = message.footholds[ i ].is_unknown    (true: the map had no data there; p_i holds the nominal x, y)
        //     region_i  = buildFootholdRegion( message.footholds[ i ].support_region, p_i, n_i )        (none when empty or degenerate)
        //
        // the caller checks message.header.frame_id against the odometry frame and keeps message.header.stamp


        std::vector<Foothold> footholds;
        for ( const traversability_aware_legged_interfaces::msg::Foothold & foothold : message.footholds )
        {
            const Eigen::Vector3d position( foothold.position.x, foothold.position.y, foothold.position.z );
            const Eigen::Vector3d normal( foothold.normal.x, foothold.normal.y, foothold.normal.z );

            Foothold converted{ position, normal.normalized(), foothold.is_valid };
            converted.isUnknown = foothold.is_unknown;
            std::vector<Eigen::Vector3d> regionVertices;
            for ( const geometry_msgs::msg::Point & vertex : foothold.support_region )
            {
                regionVertices.emplace_back( vertex.x, vertex.y, vertex.z );
            }
            converted.region = buildFootholdRegion( regionVertices, position, converted.normal );
            footholds.push_back( converted );
        }


        return footholds;
    }


    ocs2::legged_robot::ModeSequenceTemplate convertModeScheduleMessageToModeSequenceTemplate( const ocs2_msgs::msg::ModeSchedule & message )
    {


        // pseudo-code:
        // switchingTimes = message.event_times        (from 0 to the gait period T, s; one more than the modes)
        // modeSequence   = message.mode_sequence      (OCS2 mode numbers, 8*c_FL + 4*c_FR + 2*c_RL + c_RR)
        //
        // the same as ocs2::legged_robot::readModeSequenceTemplateMsg, without depending on ocs2_legged_robot_ros


        const std::vector<double>      switchingTimes( message.event_times.begin(), message.event_times.end() );
        const std::vector<std::size_t> modeSequence( message.mode_sequence.begin(), message.mode_sequence.end() );


        return ocs2::legged_robot::ModeSequenceTemplate( switchingTimes, modeSequence );
    }


    // 4. Output

    ocs2_msgs::msg::MpcFlattenedController convertMpcPolicyToFlattenedControllerMessage( const MpcPolicy & policy,
                                                                                         std::uint64_t     resetEpoch,
                                                                                         std::uint64_t     policySequence )
    {


        // Reference: contract:mpc-policy-message
        // Companion: ../pseudocode/MessageConversions.md#convertmpcpolicytoflattenedcontrollermessage-pseudocode
        // pseudo-code:
        // return ocs2::MPC_ROS_Interface::createMpcPolicyMsg( policy.primalSolution, policy.commandData,
        //                                                     policy.performanceIndices,
        //                                                     resetEpoch, policySequence )


        return PolicyMessageBuilder::createMpcPolicyMsg( policy.primalSolution, policy.commandData, policy.performanceIndices,
                                                         resetEpoch, policySequence );
    }


    std::optional<std::size_t> selectJointStateAtOrBefore( const std::deque<sensor_msgs::msg::JointState::ConstSharedPtr> & history, double time )
    {


        // Reference: missing in the index (observation-timing contract; related: contract:mpc-node-tick)
        // Companion: terrain_aware_legged_mpc/pseudocode/mpc_pseudo.md#select-joint-state-at-or-before-pseudocode
        // pseudo-code:
        // j* = the last index whose stamp <= time ( the history is ordered by stamp ); none if there is none


        for ( std::size_t j = history.size(); j > 0; --j )
        {
            if ( convertTimeToSeconds( history[ j - 1 ]->header.stamp ) <= time )
            {
                return j - 1;
            }
        }
        return std::nullopt;
    }

}  // namespace terrain_aware_legged_mpc
