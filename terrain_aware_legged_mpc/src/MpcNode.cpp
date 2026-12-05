/**
 * @file MpcNode.cpp
 * @brief ROS 2 component scaffold for the Go2 MPC.
 */


// Register the input subscriptions.
// Register the policy publisher.
// Run the MPC update at the MPC rate.
// Leave all callbacks empty until the MPC interfaces are connected.


#include "terrain_aware_legged_mpc/MpcNode.hpp"

#include <chrono>
#include <functional>

#include <rclcpp_components/register_node_macro.hpp>

namespace terrain_aware_legged_mpc{

    MpcNode::MpcNode( const rclcpp::NodeOptions& options )
        : rclcpp::Node( "mpc_node", options ){
        const auto stateQos = rclcpp::SensorDataQoS();
        const auto latestQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable();
        const auto policyQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local();

        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( "odom", stateQos, std::bind( &MpcNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( "joint_states", stateQos, std::bind( &MpcNode::jointStatesCallback, this, std::placeholders::_1 ) );
        cmdVelSubscription = create_subscription<geometry_msgs::msg::Twist>( "cmd_vel", latestQos, std::bind( &MpcNode::cmdVelCallback, this, std::placeholders::_1 ) );

        // Contact schedule source: keep exactly one of the two options (and the matching line in mpcUpdate).
        // Option A: locomotion_reference's gait_scheduler, the schedule its foothold planner and swing controller also use
        gaitScheduleSubscription = create_subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>( "gait_scheduler/gait_schedule", latestQos, std::bind( &MpcNode::gaitScheduleCallback, this, std::placeholders::_1 ) );
        // Option B: an OCS2 gait template ( event times 0..T, mode sequence ), as OCS2's gait keyboard publisher sends
        // modeScheduleSubscription = create_subscription<ocs2_msgs::msg::ModeSchedule>( "mpc_mode_schedule", latestQos, std::bind( &MpcNode::modeScheduleCallback, this, std::placeholders::_1 ) );

        policyPublisher = create_publisher<ocs2_msgs::msg::MpcFlattenedController>( "mpc_policy", policyQos );

        const double mpcRate = declare_parameter<double>( "mpc_rate", 100.0 );  // Hz; the MPC solves at about 100 Hz, slower than the 200 Hz controller
        mpcTimer = create_wall_timer( std::chrono::duration<double>( 1.0 / mpcRate ), std::bind( &MpcNode::mpcUpdate, this ) );
        
    }


    // Subscribers:
    
    // State Vector (36,) from state estimation
    void MpcNode::odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr ) {}

    void MpcNode::jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr ) {}

    // Twist command input
    void MpcNode::cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr ) {}

    // Contact schedule, option A: planned contact schedule from gait_scheduler
    void MpcNode::gaitScheduleCallback( traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr )
    {


        // pseudo-code:
        // plannedContactSchedule = convertGaitScheduleMessageToPlannedContactSchedule( message )
    }

    // Contact schedule, option B: OCS2 gait template
    void MpcNode::modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr )
    {


        // pseudo-code:
        // modeSequenceTemplate = convertModeScheduleMessageToModeSequenceTemplate( message )
    }

    // MPC loop
    void MpcNode::mpcUpdate()
    {


        // pseudo-code:
        // if the odometry, joint states, command or contact schedule ( option A or B ) has not arrived yet: return
        //
        // s           = buildRigidBodyState( odometry, convertJointStateMessageToJointVectors( joint states, names ) )
        // x_est       = buildEstimatedCentroidalState( s, previous yaw, model, m )
        // observation = buildSystemObservation( t, x_est, measured contacts, last input )
        //
        // keep the line of the contact schedule option chosen in the constructor:
        // modeSchedule = buildModeSchedule( plannedContactSchedule )                                          (option A)
        // modeSchedule = buildModeScheduleFromTemplate( modeSequenceTemplate, t, t + horizon )               (option B)
        //
        // references  = buildMpcReferences( base estimate, convertTwistMessageToVelocityCommand( cmd_vel ), modeSchedule,
        //                                   convertFootholdsMessageToFootholds( footholds ), parameters )
        // setReferenceManagerReferences( referenceManager, references )
        //
        // if updateMpc( mpc, observation ):
        //     policy = getMpcPolicy( mpc, observation )
        //     publish convertMpcPolicyToFlattenedControllerMessage( policy, resetEpoch, ++policySequence ) on mpc_policy
    }

    //TODO add support for recieving the normal forces (check if this is already in ocs2_msgs::msg::)


}  // namespace terrain_aware_legged_mpc

RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_mpc::MpcNode )
