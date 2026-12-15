/**
 * This node turns the footholds into joint angle references for the legs.
 *
 * Each control step:
 *   swing leg:   1. at lift-off, remember the time and the foot position (odom frame): where the foot was planted,
 *                   or, before its first touchdown, the measured foot (Pinocchio forward kinematics)
 *                2. SwingTrajectory: the desired foot position between the lift-off point and the foothold
 *                3. RobotKinematics (Pinocchio IK): the joint angles that put the foot there, seeded with the measured angles
 *   stance leg:  holds the foot where its swing ended (odom frame) through the same IK, so the reference is continuous
 *                at touchdown and lift-off; before the leg's first swing it repeats the measured angles
 * If any input is older than input_timeout, nothing is published (downstream must not act on a frozen reference).
 */

#include "locomotion_reference/nodes/SwingLegControllerNode.hpp"

#include <cmath>
#include <algorithm>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "locomotion_reference/FrameTransforms.hpp"
#include "locomotion_reference/GaitScheduleLookup.hpp"
#include "locomotion_reference/nodes/MessageConversions.hpp"


namespace locomotion_reference
{

    /// Default time between control steps: 200 Hz, the rate of the walking controller, s.
    constexpr double               DEFAULT_CONTROL_PERIOD        = 0.005;

    /// Default swing time fraction: swingTimeFraction in OCS2's task.info, 1.
    constexpr double               DEFAULT_SWING_TIME_FRACTION   = 0.85;

    /// Default input timeout: twenty control steps without any one input, s.
    constexpr double               DEFAULT_INPUT_TIMEOUT         = 0.1;

    /// Default IK warning residual: a foot target 1 cm out of reach is worth a warning, m.
    constexpr double               DEFAULT_IK_WARN_RESIDUAL      = 0.01;

    /// Default swing height: the Go2's swingHeight in OCS2's task.info, m.
    constexpr double               DEFAULT_SWING_HEIGHT          = 0.08;

    /// Default IK iteration limit: from the measured angles 2 to 3 Newton steps are enough.
    constexpr int                  DEFAULT_IK_MAXIMUM_ITERATIONS = 20;

    /// Default IK tolerance: far below the foot's size, m.
    constexpr double               DEFAULT_IK_TOLERANCE          = 1e-5;

    /// Default IK damping: keeps the step finite near a straight leg, m.
    constexpr double               DEFAULT_IK_DAMPING            = 1e-3;

    /// Default URDF path; empty: go2_description's urdf/robot.urdf.
    constexpr char                 DEFAULT_URDF_PATH[]           = "";

    /// Default foot frames, FL FR RL RR: the Go2 URDF's foot frames.
    const std::vector<std::string> DEFAULT_FOOT_FRAMES           = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };

    // Topics: relative, so a namespace or a remapping moves them without editing the code
    /// Default input topic of the gait schedule.
    constexpr char DEFAULT_GAIT_SCHEDULE_TOPIC[]   = "gait_scheduler/gait_schedule";

    /// Default input topic of the footholds.
    constexpr char DEFAULT_FOOTHOLDS_TOPIC[]       = "foothold_planner/footholds";

    /// Default input topic of the odometry.
    constexpr char DEFAULT_ODOMETRY_TOPIC[]        = "state_estimation/odom";

    /// Default input topic of the measured joint states.
    constexpr char DEFAULT_JOINT_STATES_TOPIC[]    = "joint_states";

    /// Default output topic of the joint angle references; resolves to /swing_leg_controller/joint_positions.
    constexpr char DEFAULT_JOINT_POSITIONS_TOPIC[] = "~/joint_positions";


    SwingLegControllerNode::SwingLegControllerNode( const rclcpp::NodeOptions & options ) : Node( "swing_leg_controller", options )
    {


        // pseudo-code:
        // periods, swing fraction, timeout, IK settings, swing height, topics = parameters ( swing.yaml )
        // joint names ( geometry.yaml ) and foot frames, refused unless 12 and 4
        // robotKinematics = RobotKinematics( URDF, joint names, foot frames, IK settings ),  swingTrajectory = SwingTrajectory( h )
        // create the joint positions publisher, the four subscriptions and the control timer ( every control period )


        RCLCPP_INFO( get_logger(), "swing_leg_controller started" );


        // Load the parameters (core_param.yaml and the robot setup file, which lists the joints)
        rcl_interfaces::msg::ParameterDescriptor descriptor;

        // update_rate (Hz) is the Legubiao quadruped_ros2_control baseline's name; control_period (s) is read for one release when set
        descriptor.description = "Rate of control steps, Hz.";
        controlPeriod = 1.0 / declare_parameter( "update_rate", 1.0 / DEFAULT_CONTROL_PERIOD, descriptor );
        descriptor.description = "Deprecated: time between control steps, s; use update_rate.";
        const double deprecatedControlPeriod = declare_parameter( "control_period", std::numeric_limits<double>::quiet_NaN(), descriptor );
        if ( std::isfinite( deprecatedControlPeriod ) )
        {
            RCLCPP_WARN( get_logger(), "control_period is deprecated; use update_rate (Hz)" );
            controlPeriod = deprecatedControlPeriod;
        }

        descriptor.description = "Fraction of the swing the foot trajectory takes, after which the foot holds the foothold.";
        swingTimeFraction = declare_parameter( "swing_time_fraction", DEFAULT_SWING_TIME_FRACTION, descriptor );

        descriptor.description = "Age of any input after which nothing is published, s.";
        inputTimeout = declare_parameter( "input_timeout", DEFAULT_INPUT_TIMEOUT, descriptor );

        descriptor.description = "Inverse kinematics residual above which a foot target is reported out of reach, m.";
        inverseKinematicsWarnResidual = declare_parameter( "ik.warn_residual", DEFAULT_IK_WARN_RESIDUAL, descriptor );

        descriptor.description = "How far the foot rises above the straight line from lift-off to touchdown at mid-swing, m.";
        const double swingHeight = declare_parameter( "swing.height", DEFAULT_SWING_HEIGHT, descriptor );


        descriptor.description = "Input topic of the gait schedule.";
        std::string gaitScheduleTopic = declare_parameter( "subscribers.gait_schedule.topic_name", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.gait_schedule.topic_name.";
        const std::string deprecatedGaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string(), descriptor );
        if ( !deprecatedGaitScheduleTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "gait_schedule_topic is deprecated; use subscribers.gait_schedule.topic_name" );
            gaitScheduleTopic = deprecatedGaitScheduleTopic;
        }

        descriptor.description = "Input topic of the footholds: [ x, y, z ] per leg, FL FR RL RR, odom frame.";
        std::string footholdsTopic = declare_parameter( "subscribers.footholds.topic_name", std::string( DEFAULT_FOOTHOLDS_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.footholds.topic_name.";
        const std::string deprecatedFootholdsTopic = declare_parameter( "footholds_topic", std::string(), descriptor );
        if ( !deprecatedFootholdsTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "footholds_topic is deprecated; use subscribers.footholds.topic_name" );
            footholdsTopic = deprecatedFootholdsTopic;
        }

        descriptor.description = "Input topic of the odometry: pose in the odom frame.";
        std::string odometryTopic = declare_parameter( "subscribers.odometry.topic_name", std::string( DEFAULT_ODOMETRY_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.odometry.topic_name.";
        const std::string deprecatedOdometryTopic = declare_parameter( "odometry_topic", std::string(), descriptor );
        if ( !deprecatedOdometryTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "odometry_topic is deprecated; use subscribers.odometry.topic_name" );
            odometryTopic = deprecatedOdometryTopic;
        }

        descriptor.description = "Input topic of the measured joint states.";
        std::string jointStatesTopic = declare_parameter( "subscribers.joint_states.topic_name", std::string( DEFAULT_JOINT_STATES_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.joint_states.topic_name.";
        const std::string deprecatedJointStatesTopic = declare_parameter( "joint_states_topic", std::string(), descriptor );
        if ( !deprecatedJointStatesTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "joint_states_topic is deprecated; use subscribers.joint_states.topic_name" );
            jointStatesTopic = deprecatedJointStatesTopic;
        }

        descriptor.description = "Output topic of the 12 joint angle references, rad, joint_names order.";
        std::string jointPositionsTopic = declare_parameter( "publishers.joint_positions.topic_name", std::string( DEFAULT_JOINT_POSITIONS_TOPIC ), descriptor );
        descriptor.description = "Most joint_positions messages per second, Hz; 0 publishes every one.";
        jointPositionsFps = declare_parameter( "publishers.joint_positions.fps", 0.0, descriptor );
        if ( !( std::isfinite( jointPositionsFps ) && jointPositionsFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.joint_positions.fps must be finite and nonnegative" );
        }
        descriptor.description = "Deprecated name of publishers.joint_positions.topic_name.";
        const std::string deprecatedJointPositionsTopic = declare_parameter( "joint_positions_topic", std::string(), descriptor );
        if ( !deprecatedJointPositionsTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "joint_positions_topic is deprecated; use publishers.joint_positions.topic_name" );
            jointPositionsTopic = deprecatedJointPositionsTopic;
        }


        // The robot model: the URDF (default: go2_description's), the joint order and the foot frames
        descriptor.description = "Path of the robot's URDF; empty for go2_description's urdf/robot.urdf.";
        std::string urdfPath = declare_parameter( "urdf_path", std::string( DEFAULT_URDF_PATH ), descriptor );
        if ( urdfPath.empty() )
        {
            urdfPath = ament_index_cpp::get_package_share_directory( declare_parameter( "robot_pkg", std::string( "go2_description" ) ) ) + "/urdf/robot.urdf";
        }

        // joints and feet are the Legubiao quadruped_ros2_control baseline's names; joint_names and foot_frames are read for one release when set
        descriptor.description = "The 12 joint names, FL FR RL RR, each hip thigh calf (legged_controller_bringup setups/go2/go2.yaml).";
        std::vector<std::string> jointNameList = declare_parameter<std::vector<std::string>>( "joints", std::vector<std::string>(), descriptor );
        descriptor.description = "Deprecated name of joints.";
        const std::vector<std::string> deprecatedJointNames = declare_parameter<std::vector<std::string>>( "joint_names", std::vector<std::string>(), descriptor );
        if ( !deprecatedJointNames.empty() )
        {
            RCLCPP_WARN( get_logger(), "joint_names is deprecated; use joints" );
            jointNameList = deprecatedJointNames;
        }
        if ( jointNameList.size() != NUM_JOINTS )
        {
            throw std::invalid_argument( "joints must list the 12 joints; is the robot setup file loaded?" );
        }
        std::copy( jointNameList.begin(), jointNameList.end(), jointNames.begin() );

        descriptor.description = "The 4 foot frame names in the URDF, FL FR RL RR.";
        std::vector<std::string> footFrameList = declare_parameter<std::vector<std::string>>( "feet", DEFAULT_FOOT_FRAMES, descriptor );
        descriptor.description = "Deprecated name of feet.";
        const std::vector<std::string> deprecatedFootFrames = declare_parameter<std::vector<std::string>>( "foot_frames", std::vector<std::string>(), descriptor );
        if ( !deprecatedFootFrames.empty() )
        {
            RCLCPP_WARN( get_logger(), "foot_frames is deprecated; use feet" );
            footFrameList = deprecatedFootFrames;
        }
        if ( footFrameList.size() != NUM_LEGS )
        {
            throw std::invalid_argument( "feet must list the 4 feet, FL FR RL RR" );
        }
        std::array<std::string, NUM_LEGS> footFrames;
        std::copy( footFrameList.begin(), footFrameList.end(), footFrames.begin() );


        InverseKinematicsSettings inverseKinematicsSettings;

        descriptor.description = "Damped least squares Newton iterations per leg and control step.";
        inverseKinematicsSettings.maximumIterations = declare_parameter( "ik.maximum_iterations", DEFAULT_IK_MAXIMUM_ITERATIONS, descriptor );

        descriptor.description = "Inverse kinematics stops when the foot is this close to its target, m.";
        inverseKinematicsSettings.tolerance = declare_parameter( "ik.tolerance", DEFAULT_IK_TOLERANCE, descriptor );

        descriptor.description = "Damping lambda of the least squares step, m; keeps steps bounded near singularities.";
        inverseKinematicsSettings.damping = declare_parameter( "ik.damping", DEFAULT_IK_DAMPING, descriptor );


        // Core objects (ROS-free)
        robotKinematics = std::make_unique<RobotKinematics>( urdfPath, jointNames, footFrames, inverseKinematicsSettings );
        swingTrajectory = std::make_unique<SwingTrajectory>( swingHeight );

        RCLCPP_INFO( get_logger(), "Loaded the robot model from %s", urdfPath.c_str() );


        // Publisher first, since the timer callback uses it: reliable with depth 1, only the latest reference matters
        jointPositionsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( jointPositionsTopic, rclcpp::QoS( 1 ).reliable() );


        // Subscriptions: each callback only stores the latest input and when it arrived; the timer does the work.
        // Depth 1 and reliable where only the latest matters; depth 10 for the joint states, which arrive at the
        // simulation's rate and may come in bursts
        gaitScheduleSubscription = create_subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>( gaitScheduleTopic, rclcpp::QoS( 1 ).reliable(),
            std::bind( &SwingLegControllerNode::gaitScheduleCallback, this, std::placeholders::_1 ) );
        footholdsSubscription = create_subscription<std_msgs::msg::Float64MultiArray>( footholdsTopic, rclcpp::QoS( 1 ).reliable(),
            std::bind( &SwingLegControllerNode::footholdsCallback, this, std::placeholders::_1 ) );
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odometryTopic, rclcpp::QoS( 1 ).reliable(),
            std::bind( &SwingLegControllerNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( jointStatesTopic, rclcpp::QoS( 10 ).reliable(),
            std::bind( &SwingLegControllerNode::jointStatesCallback, this, std::placeholders::_1 ) );


        // Timer on the node clock, so it follows sim time
        controlTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( controlPeriod ),
                                             std::bind( &SwingLegControllerNode::controlTimerCallback, this ) );
    }


    void SwingLegControllerNode::gaitScheduleCallback( const traversability_aware_legged_interfaces::msg::GaitSchedule::SharedPtr message )
    {


        // pseudo-code:
        // latestGaitSchedule = convert( message ),  arrival = now


        latestGaitSchedule = convertGaitScheduleMessageToContactSchedule( *message );
        gaitScheduleTime   = now();
    }


    void SwingLegControllerNode::footholdsCallback( const std_msgs::msg::Float64MultiArray::SharedPtr message )
    {


        // pseudo-code:
        // ignore the message unless it has 12 values
        // footholds = convert( message ) ( odom frame ),  arrival = now


        if ( message->data.size() != 3 * NUM_LEGS )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 2000, "Footholds message has %zu values, expected 12; ignored", message->data.size() );
            return;
        }


        footholds     = convertFootholdsMessageToFootholds( *message );
        footholdsTime = now();
    }


    void SwingLegControllerNode::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
    {


        // pseudo-code:
        // latestOdometry = convert( message ) ( odom frame ),  arrival = now


        latestOdometry = convertOdometryMessageToBaseState( *message );
        odometryTime   = now();
    }


    void SwingLegControllerNode::jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message )
    {


        // pseudo-code:
        // q = convert( message ) by joint name
        // when all 12 joints were found: measured q = q,  arrival = now


        // /joint_states is in its own (alphabetical) order: match by name into the joint_names order
        const std::optional<JointVector> positions = convertJointStateMessageToJointVector( *message, jointNames );


        // only a complete message counts, so a partial one can neither mix old and new angles nor refresh the age
        if ( positions )
        {
            measuredJointPositions = *positions;
            jointStatesTime        = now();
        }
    }


    double SwingLegControllerNode::computeAge( const rclcpp::Time & arrival ) const
    {


        // pseudo-code:
        // age = now - arrival, or infinity when it never arrived


        return arrival.nanoseconds() == 0 ? std::numeric_limits<double>::infinity() : ( now() - arrival ).seconds();
    }


    void SwingLegControllerNode::controlTimerCallback()
    {


        // Reference: alg:locomotion-control-timer-callback
        // Companion: ../../pseudocode/SwingLegControllerNode.md#controltimercallback-pseudocode
        // pseudo-code:
        // wait for every input; stop when any is older than input_timeout
        // for each leg i:
        //     stance: at touchdown planted_i = last swing target_i;  target_i = planted_i (none before the first swing)
        //     swing:  at lift-off t_lo_i = t, p_lo_i = planted_i or computeWorldPosition( p, q, FK_i( q_measured ) )
        //             T_swing   = computeSwingDuration( t_lo_i, next touchdown or t, swing_time_fraction, dt )
        //             t_swing   = computeSwingTime( t, t_lo_i, T_swing )
        //             target_i  = SwingTrajectory( p_lo_i, foothold_i, t_swing, T_swing ).position
        //     q_i = IK_i( computeFramePosition( p, q, target_i ), seed q_measured ) when there is a target, else q_measured_i
        // publish q


        // Wait for every input
        const bool hasJointStates = jointStatesTime.nanoseconds() != 0;
        if ( !latestGaitSchedule || !latestOdometry || !footholds || !hasJointStates || latestGaitSchedule->contacts.empty() )
        {
            RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 2000, "Waiting for %s%s%s%s",
                                  latestGaitSchedule ? "" : "the gait schedule, ", footholds ? "" : "the footholds, ",
                                  latestOdometry ? "" : "the odometry, ", hasJointStates ? "" : "the joint states" );
            return;
        }


        // Stop publishing when any input is lost: a reference built on a frozen input is wrong
        const double ages[ 4 ] = { computeAge( gaitScheduleTime ), computeAge( footholdsTime ), computeAge( odometryTime ), computeAge( jointStatesTime ) };
        if ( *std::max_element( ages, ages + 4 ) > inputTimeout )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing: gait schedule %.3f s, footholds %.3f s, "
                                  "odometry %.3f s, joint states %.3f s old (input_timeout %.3f s)", ages[ 0 ], ages[ 1 ], ages[ 2 ], ages[ 3 ], inputTimeout );
            return;
        }


        const double tNow = now().seconds();


        // Base pose, odom frame
        const Eigen::Vector3d    basePosition    = latestOdometry->p;
        const Eigen::Quaterniond baseOrientation = latestOdometry->q;

        JointVector   jointPositions = measuredJointPositions;
        const uint8_t contacts       = computeContactsAt( *latestGaitSchedule, tNow );


        for ( int leg = 0; leg < NUM_LEGS; ++leg )
        {
            std::optional<Eigen::Vector3d> footTarget;     // odom frame; none: repeat the measured angles

            if ( isLegInStance( contacts, leg ) )
            {

                // Touchdown: the foot is planted where its swing ended
                if ( isSwinging[ leg ] )
                {
                    isSwinging[ leg ]       = false;
                    plantedPositions[ leg ] = lastSwingTargets[ leg ];
                }
                footTarget = plantedPositions[ leg ];     // none before the leg's first swing
            }
            else
            {

                // 1. Lift-off: remember when, and where the foot left the ground (odom frame, so it stays fixed as the body moves)
                if ( !isSwinging[ leg ] )
                {
                    isSwinging[ leg ]       = true;
                    liftOffTimes[ leg ]     = tNow;
                    liftOffPositions[ leg ] = plantedPositions[ leg ].value_or(
                        computeWorldPosition( basePosition, baseOrientation, robotKinematics->computeFootPosition( leg, measuredJointPositions ) ) );
                }

                // 2. Desired foot position: the trajectory takes swing_time_fraction of the swing, then holds the foothold
                const std::optional<double> touchdownTime = computeNextTouchdownTime( *latestGaitSchedule, leg, tNow );
                const double                swingDuration = computeSwingDuration( liftOffTimes[ leg ], touchdownTime.value_or( tNow ), swingTimeFraction, controlPeriod );
                const double                swingTime     = computeSwingTime( tNow, liftOffTimes[ leg ], swingDuration );

                const FootReference footReference = swingTrajectory->computeFootReference(
                    liftOffPositions[ leg ], ( *footholds )[ leg ], swingTime, swingDuration );
                lastSwingTargets[ leg ] = footReference.position;
                footTarget              = footReference.position;
            }

            // 3. Joint angles (Pinocchio IK), with the target in the base frame
            if ( footTarget )
            {
                const Eigen::Vector3d footInBase = computeFramePosition( basePosition, baseOrientation, *footTarget );
                double                residual   = 0.0;
                jointPositions.segment<3>( 3 * leg ) = robotKinematics->solveInverseKinematics( leg, footInBase, measuredJointPositions, &residual );
                if ( residual > inverseKinematicsWarnResidual )
                {
                    RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Leg %d foot target out of reach: IK is %.3f m off "
                                          "(ik.warn_residual %.3f m)", leg, residual, inverseKinematicsWarnResidual );
                }
            }
        }


        // Publish the 12 angles in the joint_names order
        // publishers.joint_positions.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double jointPositionsClockTime = get_clock()->now().seconds();
        if ( !( jointPositionsFps > 0.0 && jointPositionsClockTime >= lastJointPositionsMessageTime && jointPositionsClockTime - lastJointPositionsMessageTime < 1.0 / jointPositionsFps ) )
        {
            lastJointPositionsMessageTime = jointPositionsClockTime;
            jointPositionsPublisher->publish( convertJointVectorToJointPositionsMessage( jointPositions ) );
        }
    }
}


RCLCPP_COMPONENTS_REGISTER_NODE( locomotion_reference::SwingLegControllerNode )
