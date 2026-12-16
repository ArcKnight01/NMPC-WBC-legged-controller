/**
Conversions between the ROS messages the locomotion reference nodes use and the ROS-free core types

Every node that reads or writes one of these messages uses the same conversion, so they agree on frames and orders
*/

#include "locomotion_reference/nodes/MessageConversions.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>


namespace locomotion_reference
{

    ContactSchedule convertGaitScheduleMessageToContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message )
    {


        // Reference: contract:locomotion-gait-message-decode
        // Companion: ../../pseudocode/MessageConversions.md#convertgaitschedulemessagetocontactschedule-pseudocode
        // pseudo-code:
        // schedule = ( horizon, event_times, contacts )


        ContactSchedule schedule;
        schedule.horizon    = message.horizon;
        schedule.eventTimes = message.event_times;
        schedule.contacts   = message.contacts;


        return schedule;
    }


    traversability_aware_legged_interfaces::msg::GaitSchedule convertContactScheduleToGaitScheduleMessage( const ContactSchedule &               schedule,
                                                                                                             const builtin_interfaces::msg::Time & stamp )
    {


        // Reference: alg:locomotion-convert-contact-schedule-to-gait-schedule-message
        // Companion: ../../pseudocode/MessageConversions.md#convertcontactscheduletogaitschedulemessage-pseudocode
        // pseudo-code:
        // message = ( header.stamp = stamp, horizon, eventTimes, contacts )


        traversability_aware_legged_interfaces::msg::GaitSchedule message;
        message.header.stamp = stamp;
        message.horizon      = schedule.horizon;
        message.event_times  = schedule.eventTimes;
        message.contacts     = schedule.contacts;


        return message;
    }


    BaseState convertOdometryMessageToBaseState( const nav_msgs::msg::Odometry & message )
    {


        // Reference: contract:locomotion-odometry-base-state
        // Companion: ../../pseudocode/MessageConversions.md#convertodometrymessagetobasestate-pseudocode
        // pseudo-code:
        // p = pose position,  q = pose orientation                 odom frame
        // v = q v_body,       w = q w_body                         the twist is in the base frame


        BaseState state;
        state.p = Eigen::Vector3d( message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z );
        state.q = Eigen::Quaterniond( message.pose.pose.orientation.w,     // Eigen takes w first
                                      message.pose.pose.orientation.x,
                                      message.pose.pose.orientation.y,
                                      message.pose.pose.orientation.z );


        const Eigen::Vector3d linearVelocityBody( message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z );
        const Eigen::Vector3d angularVelocityBody( message.twist.twist.angular.x, message.twist.twist.angular.y, message.twist.twist.angular.z );
        state.v = state.q * linearVelocityBody;
        state.w = state.q * angularVelocityBody;


        return state;
    }


    Twist convertTwistMessageToTwist( const geometry_msgs::msg::Twist & message )
    {


        // pseudo-code:
        // twist = ( linear, angular ), body frame


        Twist twist;
        twist.v = Eigen::Vector3d( message.linear.x, message.linear.y, message.linear.z );
        twist.w = Eigen::Vector3d( message.angular.x, message.angular.y, message.angular.z );


        return twist;
    }


    TerrainMap convertGridMapToTerrainMap( const grid_map::GridMap & gridMap, const std::string & traversabilityLayer,
                                           const std::string & elevationLayer, const std::string & varianceLayer, const std::string & inferredLayer )
    {


        // Reference: contract:locomotion-grid-map-coordinate-order
        // Companion: ../../pseudocode/MessageConversions.md#convertgridmaptoterrainmap-pseudocode
        // pseudo-code:
        // origin = map centre - length / 2 + resolution / 2            centre of the minimum x, minimum y cell
        // for each buffer index ( r, c ) with a position ( x, y ):
        //     ( i, j ) = round( ( ( x, y ) - origin ) / resolution )
        //     copy layer elevationLayer, varianceLayer and traversabilityLayer of ( r, c ) into elevation, variance and
        //     traversability of ( i, j ); copy the optional inference mask in the same cell order


        const grid_map::Size  size       = gridMap.getSize();
        const int             rows       = size( 0 );
        const int             cols       = size( 1 );
        const double          resolution = gridMap.getResolution();
        const Eigen::Vector2d origin     = gridMap.getPosition() - 0.5 * gridMap.getLength().matrix() + 0.5 * resolution * Eigen::Vector2d::Ones();

        constexpr float nan               = std::numeric_limits<float>::quiet_NaN();
        const bool      hasVariance       = gridMap.exists( varianceLayer );
        const bool      hasTraversability = gridMap.exists( traversabilityLayer );


        Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( rows, cols, nan );
        Eigen::MatrixXf variance, traversability, inferred;
        if ( hasVariance )
        {
            variance.setConstant( rows, cols, nan );
        }
        if ( hasTraversability )
        {
            traversability.setConstant( rows, cols, nan );
        }

        const bool hasInferenceMask = !inferredLayer.empty() && gridMap.exists( inferredLayer );
        if ( hasInferenceMask )
        {
            inferred.setConstant( rows, cols, nan );
        }

        const grid_map::Matrix * inferredData       = hasInferenceMask ? &gridMap.get( inferredLayer ) : nullptr;
        const grid_map::Matrix & elevationData      = gridMap.get( elevationLayer );
        const grid_map::Matrix * varianceData       = hasVariance ? &gridMap.get( varianceLayer ) : nullptr;
        const grid_map::Matrix * traversabilityData = hasTraversability ? &gridMap.get( traversabilityLayer ) : nullptr;


        for ( int r = 0; r < rows; ++r )
        {
            for ( int c = 0; c < cols; ++c )
            {
                grid_map::Position position;
                if ( !gridMap.getPosition( grid_map::Index( r, c ), position ) )
                {
                    continue;
                }

                const long i = std::lround( ( position.x() - origin.x() ) / resolution );
                const long j = std::lround( ( position.y() - origin.y() ) / resolution );
                if ( i < 0 || i >= rows || j < 0 || j >= cols )
                {
                    continue;
                }

                elevation( i, j ) = elevationData( r, c );
                if ( varianceData != nullptr )
                {
                    variance( i, j ) = ( *varianceData )( r, c );
                }
                if ( traversabilityData != nullptr )
                {
                    traversability( i, j ) = ( *traversabilityData )( r, c );
                }
                if ( inferredData != nullptr )
                {
                    inferred( i, j ) = ( *inferredData )( r, c );
                }
            }
        }


        return TerrainMap( origin, resolution, elevation, variance, traversability, inferred );
    }


    std_msgs::msg::Float64MultiArray convertFootholdsToFootholdsMessage( const std::array<FootholdResult, NUM_LEGS> & footholds )
    {


        // pseudo-code:
        // data   = [ p_FL, p_FR, p_RL, p_RR ] flattened, x y z per leg
        // layout = legs ( 4, stride 12 ), xyz ( 3, stride 3 )


        std_msgs::msg::Float64MultiArray footholdsMessage;
        footholdsMessage.layout.dim.resize( 2 );
        footholdsMessage.layout.dim[ 0 ].label  = "legs";
        footholdsMessage.layout.dim[ 0 ].size   = NUM_LEGS;
        footholdsMessage.layout.dim[ 0 ].stride = NUM_LEGS * 3;
        footholdsMessage.layout.dim[ 1 ].label  = "xyz";
        footholdsMessage.layout.dim[ 1 ].size   = 3;
        footholdsMessage.layout.dim[ 1 ].stride = 3;


        footholdsMessage.data.reserve( NUM_LEGS * 3 );
        for ( int leg = 0; leg < NUM_LEGS; ++leg )
        {
            footholdsMessage.data.push_back( footholds[ leg ].position.x() );
            footholdsMessage.data.push_back( footholds[ leg ].position.y() );
            footholdsMessage.data.push_back( footholds[ leg ].position.z() );
        }


        return footholdsMessage;
    }


    traversability_aware_legged_interfaces::msg::FootholdPlan convertFootholdsToFootholdPlanMessage( const std::array<FootholdResult, NUM_LEGS> & footholds,
                                                                                                       const builtin_interfaces::msg::Time &        stamp,
                                                                                                       const std::string &                          frameId )
    {


        // Reference: contract:locomotion-foothold-plan-message
        // Companion: ../../pseudocode/MessageConversions.md#convertfootholdstofootholdplanmessage-pseudocode
        // pseudo-code:
        // header           = ( stamp, frameId )
        // footholds[ leg ] = ( position p_leg, normal n_leg, is_valid = isFromMap_leg, is_unknown = isUnknown_leg ),  leg = FL FR RL RR


        traversability_aware_legged_interfaces::msg::FootholdPlan footholdPlanMessage;
        footholdPlanMessage.header.stamp    = stamp;
        footholdPlanMessage.header.frame_id = frameId;


        for ( int leg = 0; leg < NUM_LEGS; ++leg )
        {
            traversability_aware_legged_interfaces::msg::Foothold & foothold = footholdPlanMessage.footholds[ leg ];
            foothold.position.x = footholds[ leg ].position.x();
            foothold.position.y = footholds[ leg ].position.y();
            foothold.position.z = footholds[ leg ].position.z();
            foothold.normal.x   = footholds[ leg ].normal.x();
            foothold.normal.y   = footholds[ leg ].normal.y();
            foothold.normal.z   = footholds[ leg ].normal.z();
            foothold.is_valid   = footholds[ leg ].isFromMap;
            foothold.is_unknown = footholds[ leg ].isUnknown;
        }


        return footholdPlanMessage;
    }


    std::array<Eigen::Vector3d, NUM_LEGS> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message )
    {


        // pseudo-code:
        // p_leg = ( data[ 3 leg ], data[ 3 leg + 1 ], data[ 3 leg + 2 ] )


        std::array<Eigen::Vector3d, NUM_LEGS> positions;
        for ( int leg = 0; leg < NUM_LEGS; ++leg )
        {
            positions[ leg ] = Eigen::Vector3d( message.data[ 3 * leg ], message.data[ 3 * leg + 1 ], message.data[ 3 * leg + 2 ] );
        }


        return positions;
    }


    std::optional<JointVector> convertJointStateMessageToJointVector( const sensor_msgs::msg::JointState &        message,
                                                                      const std::array<std::string, NUM_JOINTS> & jointNames )
    {


        // Reference: contract:locomotion-joint-state-admission
        // Companion: ../../pseudocode/MessageConversions.md#convertjointstatemessagetojointvector-pseudocode
        // pseudo-code:
        // for each joint i: q_i = position of the entry named jointNames[ i ]
        // return q only when all 12 were found


        JointVector positions = JointVector::Zero();
        int         found     = 0;

        for ( int i = 0; i < NUM_JOINTS; ++i )
        {
            const auto it = std::find( message.name.begin(), message.name.end(), jointNames[ i ] );
            if ( it == message.name.end() )
            {
                continue;
            }
            const std::size_t index = static_cast<std::size_t>( std::distance( message.name.begin(), it ) );
            if ( index < message.position.size() )
            {
                positions[ i ] = message.position[ index ];
                ++found;
            }
        }


        // only a complete message counts, so a partial one can neither mix old and new angles nor refresh the age
        if ( found != NUM_JOINTS )
        {
            return std::nullopt;
        }


        return positions;
    }


    std_msgs::msg::Float64MultiArray convertJointVectorToJointPositionsMessage( const JointVector & jointPositions )
    {


        // Reference: contract:locomotion-joint-target-message
        // Companion: ../../pseudocode/MessageConversions.md#convertjointvectortojointpositionsmessage-pseudocode
        // pseudo-code:
        // data   = the 12 angles in the joint_names order
        // layout = joints ( 12, stride 12 )


        std_msgs::msg::Float64MultiArray message;
        message.layout.dim.resize( 1 );
        message.layout.dim[ 0 ].label  = "joints";
        message.layout.dim[ 0 ].size   = NUM_JOINTS;
        message.layout.dim[ 0 ].stride = NUM_JOINTS;
        message.data.assign( jointPositions.data(), jointPositions.data() + NUM_JOINTS );


        return message;
    }
}
