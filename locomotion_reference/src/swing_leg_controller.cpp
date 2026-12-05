/**
 * This node turns the footholds into joint angle references for the legs.
 *
 * Subscribes
 *   /gait_scheduler/gait_schedule  traversability_aware_legged_interfaces/GaitSchedule  which legs swing, and until when
 *   /footholds_planner/footholds   std_msgs/Float64MultiArray  next touchdown point per leg, [ x, y, z ] x FL FR RL RR, odom frame
 *   /state_estimation/odom         nav_msgs/Odometry          base pose, odom frame
 *   /joint_states                  sensor_msgs/JointState     measured joint angles (IK seed, first lift-off positions)
 * Publishes
 *   /swing_leg_controller/joint_positions  std_msgs/Float64MultiArray  12 joint angles, rad, in the joint_names order
 *                                          (the same order as /effort_controller/commands)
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

#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "locomotion_reference/Constants.h"
#include "locomotion_reference/GaitScheduleLookup.hpp"
#include "locomotion_reference/swing_leg_controller/RobotKinematics.h"
#include "locomotion_reference/swing_leg_controller/SwingTrajectory.h"

using traversability_aware_legged_interfaces::msg::GaitSchedule;
using locomotion_reference::FootReference;
using locomotion_reference::InverseKinematicsSettings;
using locomotion_reference::JointVector;
using locomotion_reference::NUM_JOINTS;
using locomotion_reference::NUM_LEGS;
using locomotion_reference::RobotKinematics;
using locomotion_reference::SwingTrajectory;


class SwingLegControllerNode : public rclcpp::Node{
  public:
    SwingLegControllerNode() : Node( "swing_leg_controller" ){
        RCLCPP_INFO( get_logger(), "swing_leg_controller started" );

        // Load the parameters (swing.yaml and geometry.yaml)
        controlPeriod     = declare_parameter( "control_period", 0.005 );
        swingTimeFraction = declare_parameter( "swing_time_fraction", 0.85 );
        inputTimeout      = declare_parameter( "input_timeout", 0.1 );
        ikWarnResidual    = declare_parameter( "ik.warn_residual", 0.01 );
        const double swingHeight = declare_parameter( "swing.height", 0.08 );

        const std::string gaitScheduleTopic   = declare_parameter( "gait_schedule_topic", std::string( "/gait_scheduler/gait_schedule" ) );
        const std::string footholdsTopic      = declare_parameter( "footholds_topic", std::string( "/footholds_planner/footholds" ) );
        const std::string odometryTopic       = declare_parameter( "odometry_topic", std::string( "/state_estimation/odom" ) );
        const std::string jointStatesTopic    = declare_parameter( "joint_states_topic", std::string( "/joint_states" ) );
        const std::string jointPositionsTopic = declare_parameter( "joint_positions_topic", std::string( "/swing_leg_controller/joint_positions" ) );

        // The robot model: the URDF (default: go2_description's), the joint order and the foot frames
        std::string urdfPath = declare_parameter( "urdf_path", std::string( "" ) );
        if( urdfPath.empty() ){
            urdfPath = ament_index_cpp::get_package_share_directory( "go2_description" ) + "/urdf/robot.urdf";
        }

        const std::vector<std::string> jointNameList = declare_parameter<std::vector<std::string>>( "joint_names", std::vector<std::string>() );
        if( jointNameList.size() != NUM_JOINTS ){
            throw std::invalid_argument( "joint_names must list the 12 joints; is geometry.yaml loaded?" );
        }
        std::copy( jointNameList.begin(), jointNameList.end(), jointNames.begin() );

        const std::vector<std::string> footFrameList = declare_parameter<std::vector<std::string>>(
            "foot_frames", { "FL_foot", "FR_foot", "RL_foot", "RR_foot" } );
        if( footFrameList.size() != NUM_LEGS ){
            throw std::invalid_argument( "foot_frames must list the 4 feet, FL FR RL RR" );
        }
        std::array<std::string, NUM_LEGS> footFrames;
        std::copy( footFrameList.begin(), footFrameList.end(), footFrames.begin() );

        InverseKinematicsSettings ikSettings;
        ikSettings.maximumIterations = declare_parameter( "ik.maximum_iterations", ikSettings.maximumIterations );
        ikSettings.tolerance         = declare_parameter( "ik.tolerance", ikSettings.tolerance );
        ikSettings.damping           = declare_parameter( "ik.damping", ikSettings.damping );

        // Core objects (ROS-free)
        robotKinematics = std::make_unique<RobotKinematics>( urdfPath, jointNames, footFrames, ikSettings );
        swingTrajectory = std::make_unique<SwingTrajectory>( swingHeight );
        RCLCPP_INFO( get_logger(), "Loaded the robot model from %s", urdfPath.c_str() );

        // Publisher first, since the timer callback uses it: reliable with depth 1, only the latest reference matters
        jointPositionsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( jointPositionsTopic, rclcpp::QoS( 1 ).reliable() );

        // Subscriptions: each callback only stores the latest input and when it arrived; the timer does the work
        gaitScheduleSubscription = create_subscription<GaitSchedule>( gaitScheduleTopic, rclcpp::QoS( 1 ).reliable(),
            [ this ]( const GaitSchedule::SharedPtr msg ){ latestGaitSchedule = msg; gaitScheduleTime = now(); } );
        footholdsSubscription = create_subscription<std_msgs::msg::Float64MultiArray>( footholdsTopic, rclcpp::QoS( 1 ).reliable(),
            [ this ]( const std_msgs::msg::Float64MultiArray::SharedPtr msg ){ footholdsCallback( msg ); } );
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odometryTopic, rclcpp::QoS( 1 ).reliable(),
            [ this ]( const nav_msgs::msg::Odometry::SharedPtr msg ){ latestOdometry = msg; odometryTime = now(); } );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( jointStatesTopic, rclcpp::QoS( 10 ).reliable(),
            [ this ]( const sensor_msgs::msg::JointState::SharedPtr msg ){ jointStatesCallback( msg ); } );

        // Timer on the node clock, so it follows sim time
        timer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( controlPeriod ), [ this ]{
            onTimer();
        } );
    }

  private:
    // parameters
    double controlPeriod;
    double swingTimeFraction;
    double inputTimeout;
    double ikWarnResidual;
    std::array<std::string, NUM_JOINTS> jointNames;

    // core objects
    std::unique_ptr<RobotKinematics> robotKinematics;
    std::unique_ptr<SwingTrajectory> swingTrajectory;

    // latest inputs, and when each arrived (node clock)
    GaitSchedule::SharedPtr            latestGaitSchedule;
    nav_msgs::msg::Odometry::SharedPtr latestOdometry;
    std::optional<std::array<Eigen::Vector3d, NUM_LEGS>> footholds;   // odom frame
    JointVector  measuredJointPositions = JointVector::Zero();         // joint_names order
    rclcpp::Time gaitScheduleTime{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time footholdsTime{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time odometryTime{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time jointStatesTime{ 0, 0, RCL_ROS_TIME };              // only set when all 12 joints were found

    // per-leg state
    std::array<bool, NUM_LEGS>                           isSwinging{};
    std::array<double, NUM_LEGS>                         liftOffTimes{};
    std::array<Eigen::Vector3d, NUM_LEGS>                liftOffPositions;   // odom frame
    std::array<Eigen::Vector3d, NUM_LEGS>                lastSwingTargets;   // odom frame, the latest swing foot reference
    std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> plantedPositions;   // odom frame, where the last swing ended

    rclcpp::Subscription<GaitSchedule>::SharedPtr                      gaitScheduleSubscription;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr  footholdsSubscription;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr           odometrySubscription;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr      jointStatesSubscription;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr     jointPositionsPublisher;
    rclcpp::TimerBase::SharedPtr                                       timer;


    void footholdsCallback( const std_msgs::msg::Float64MultiArray::SharedPtr msg ){
        if( msg->data.size() != 3 * NUM_LEGS ){
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 2000, "Footholds message has %zu values, expected 12; ignored", msg->data.size() );
            return;
        }
        std::array<Eigen::Vector3d, NUM_LEGS> positions;
        for( int leg = 0; leg < NUM_LEGS; ++leg ){
            positions[ leg ] = Eigen::Vector3d( msg->data[ 3 * leg ], msg->data[ 3 * leg + 1 ], msg->data[ 3 * leg + 2 ] );
        }
        footholds     = positions;
        footholdsTime = now();
    }


    void jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr msg ){
        // /joint_states is in its own (alphabetical) order: match by name into the joint_names order
        JointVector positions = measuredJointPositions;
        int found = 0;
        for( int i = 0; i < NUM_JOINTS; ++i ){
            const auto it = std::find( msg->name.begin(), msg->name.end(), jointNames[ i ] );
            if( it == msg->name.end() ){ continue; }
            const std::size_t index = static_cast<std::size_t>( std::distance( msg->name.begin(), it ) );
            if( index < msg->position.size() ){
                positions[ i ] = msg->position[ index ];
                ++found;
            }
        }
        // only a complete message counts, so a partial one can neither mix old and new angles nor refresh the age
        if( found == NUM_JOINTS ){
            measuredJointPositions = positions;
            jointStatesTime        = now();
        }
    }


    /**
     * @return Age of an input that arrived at the given time, s; infinite when it never arrived.
     */
    double computeAge( const rclcpp::Time & arrival ) const{
        return arrival.nanoseconds() == 0 ? std::numeric_limits<double>::infinity() : ( now() - arrival ).seconds();
    }


    void onTimer(){
        // Wait for every input
        const bool hasJointStates = jointStatesTime.nanoseconds() != 0;
        if( !latestGaitSchedule || !latestOdometry || !footholds || !hasJointStates || latestGaitSchedule->contacts.empty() ){
            RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 2000, "Waiting for %s%s%s%s",
                latestGaitSchedule ? "" : "the gait schedule, ", footholds ? "" : "the footholds, ",
                latestOdometry ? "" : "the odometry, ", hasJointStates ? "" : "the joint states" );
            return;
        }

        // Stop publishing when any input is lost: a reference built on a frozen input is wrong
        const double ages[ 4 ] = { computeAge( gaitScheduleTime ), computeAge( footholdsTime ), computeAge( odometryTime ), computeAge( jointStatesTime ) };
        if( *std::max_element( ages, ages + 4 ) > inputTimeout ){
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing: gait schedule %.3f s, footholds %.3f s, "
                                  "odometry %.3f s, joint states %.3f s old (input_timeout %.3f s)", ages[ 0 ], ages[ 1 ], ages[ 2 ], ages[ 3 ], inputTimeout );
            return;
        }

        const double tNow = now().seconds();

        // Base pose, odom frame
        const auto &             pose            = latestOdometry->pose.pose;
        const Eigen::Vector3d    basePosition( pose.position.x, pose.position.y, pose.position.z );
        const Eigen::Quaterniond baseOrientation( pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z );

        JointVector   jointPositions = measuredJointPositions;
        const uint8_t contacts       = locomotion_reference::computeContactsAt( *latestGaitSchedule, tNow );

        for( int leg = 0; leg < NUM_LEGS; ++leg ){
            std::optional<Eigen::Vector3d> footTarget;     // odom frame; none: repeat the measured angles

            if( locomotion_reference::isLegInStance( contacts, leg ) ){
                // Touchdown: the foot is planted where its swing ended
                if( isSwinging[ leg ] ){
                    isSwinging[ leg ]       = false;
                    plantedPositions[ leg ] = lastSwingTargets[ leg ];
                }
                footTarget = plantedPositions[ leg ];     // none before the leg's first swing
            }
            else{
                // 1. Lift-off: remember when, and where the foot left the ground (odom frame, so it stays fixed as the body moves)
                if( !isSwinging[ leg ] ){
                    isSwinging[ leg ]       = true;
                    liftOffTimes[ leg ]     = tNow;
                    liftOffPositions[ leg ] = plantedPositions[ leg ].value_or(
                        basePosition + baseOrientation * robotKinematics->computeFootPosition( leg, measuredJointPositions ) );
                }

                // 2. Desired foot position: the trajectory takes swing_time_fraction of the swing, then holds the foothold
                const std::optional<double> touchdownTime = locomotion_reference::computeNextTouchdownTime( *latestGaitSchedule, leg, tNow );
                const double swingDuration = std::max( ( touchdownTime.value_or( tNow ) - liftOffTimes[ leg ] ) * swingTimeFraction, controlPeriod );
                const double swingTime     = std::min( tNow - liftOffTimes[ leg ], swingDuration );

                const FootReference footReference = swingTrajectory->computeFootReference(
                    liftOffPositions[ leg ], ( *footholds )[ leg ], swingTime, swingDuration );
                lastSwingTargets[ leg ] = footReference.position;
                footTarget              = footReference.position;
            }

            // 3. Joint angles (Pinocchio IK), with the target in the base frame
            if( footTarget ){
                const Eigen::Vector3d footInBase = baseOrientation.inverse() * ( *footTarget - basePosition );
                double residual = 0.0;
                jointPositions.segment<3>( 3 * leg ) = robotKinematics->solveInverseKinematics( leg, footInBase, measuredJointPositions, &residual );
                if( residual > ikWarnResidual ){
                    RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Leg %d foot target out of reach: IK is %.3f m off "
                                          "(ik.warn_residual %.3f m)", leg, residual, ikWarnResidual );
                }
            }
        }

        // Publish the 12 angles in the joint_names order
        std_msgs::msg::Float64MultiArray msg;
        msg.layout.dim.resize( 1 );
        msg.layout.dim[ 0 ].label  = "joints";
        msg.layout.dim[ 0 ].size   = NUM_JOINTS;
        msg.layout.dim[ 0 ].stride = NUM_JOINTS;
        msg.data.assign( jointPositions.data(), jointPositions.data() + NUM_JOINTS );
        jointPositionsPublisher->publish( msg );
    }
};


int main( int argc, char ** argv )
{
    rclcpp::init( argc, argv );
    rclcpp::spin( std::make_shared<SwingLegControllerNode>() );  // Block until Ctrl+C
    rclcpp::shutdown();
    return 0;
}
