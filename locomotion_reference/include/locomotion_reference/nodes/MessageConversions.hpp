#pragma once
#include <array>
#include <optional>
#include <string>

#include <Eigen/Dense>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <grid_map_core/GridMap.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/foothold_plan.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/foothold_planner/FootholdSelector.hpp"
#include "locomotion_reference/foothold_planner/TerrainMap.hpp"
#include "locomotion_reference/swing_leg_controller/RobotKinematics.hpp"


namespace locomotion_reference
{

    /**
     * Convert a GaitSchedule message into the ROS-free contact schedule.
     *
     * @param message  Gait schedule from gait_scheduler.
     * @return         Its horizon (s), event times (s, ROS time) and contact masks.
     */
    ContactSchedule convertGaitScheduleMessageToContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message );

    /**
     * Convert a contact schedule into a GaitSchedule message.
     *
     * @param schedule  Horizon (s), event times (s, ROS time) and contact masks.
     * @param stamp     Header stamp: the time the schedule was computed, eventTimes[ 0 ].
     * @return          The message, with no frame_id (the schedule is a timing, not a geometry).
     */
    traversability_aware_legged_interfaces::msg::GaitSchedule convertContactScheduleToGaitScheduleMessage( const ContactSchedule &               schedule,
                                                                                                             const builtin_interfaces::msg::Time & stamp );

    /**
     * Convert an odometry message into a base state in the odom frame. The estimator's twist is in the base frame
     * (state_estimation twist_frame: base), so it is rotated into the odom frame.
     *
     * @param message  Odometry: pose in the odom frame, twist in the base frame.
     * @return         Base position (m), orientation, velocity (m/s) and angular velocity (rad/s), odom frame.
     */
    BaseState convertOdometryMessageToBaseState( const nav_msgs::msg::Odometry & message );

    /**
     * Convert a commanded twist message into the core twist.
     *
     * @param message  Commanded base twist, body frame.
     * @return         Linear (m/s) and angular (rad/s) velocity, body frame.
     */
    Twist convertTwistMessageToTwist( const geometry_msgs::msg::Twist & message );

    /**
     * Convert elevation_mapping_cupy's grid map into the ROS-free TerrainMap.
     *
     * Note: adapted from TerrainMapReceiver::convert.
     *
     * grid_map: index ( 0, 0 ) of the unwrapped map is its maximum x, maximum y corner, and the data matrices are a
     * circular buffer starting at getStartIndex(). getPosition( buffer index ) accounts for both, so every cell is placed
     * by its centre: TerrainMap row i = ( x - x_min ) / resolution, column j = ( y - y_min ) / resolution, with
     * ( x_min, y_min ) the centre of the minimum corner cell. Missing variance / traversability layers stay empty (0 x 0),
     * which TerrainMap reads as "no layer".
     *
     * @param gridMap              Grid map with the height layer and optional variance and score layers, odom frame.
     * @param traversabilityLayer  Name of the layer copied as the traversability score (traversability_layer).
     * @param elevationLayer       Name of the layer copied as the height, m (elevation_layer).
     * @param varianceLayer        Name of the layer copied as the height variance, m^2 (variance_layer).
     * @param inferredLayer        Optional name of the inference mask.
     * @return                     The same cells as a TerrainMap, odom frame.
     */
    TerrainMap convertGridMapToTerrainMap( const grid_map::GridMap & gridMap, const std::string & traversabilityLayer = "traversability",
                                           const std::string & elevationLayer = "elevation", const std::string & varianceLayer = "variance",
                                           const std::string & inferredLayer = "" );

    /**
     * Convert the chosen footholds into the footholds message: a 4 x 3 table, row = leg (FL FR RL RR), column = x y z,
     * flattened row by row.
     *
     * @param footholds  Chosen touchdown point of each leg, odom frame, m.
     * @return           [ FL x, y, z,  FR x, y, z,  RL x, y, z,  RR x, y, z ] with its layout.
     */
    std_msgs::msg::Float64MultiArray convertFootholdsToFootholdsMessage( const std::array<FootholdResult, NUM_LEGS> & footholds );

    /**
     * Convert the chosen footholds into the foothold plan message: per leg, the touchdown position, the terrain surface
     * normal there, is_valid (from isFromMap) and is_unknown (from isUnknown). isProvisional and cost are not carried.
     *
     * @param footholds  Chosen touchdown point (m), unit terrain normal, isFromMap and isUnknown of each leg, odom frame.
     * @param stamp      Header stamp: the time the plan was computed.
     * @param frameId    Header frame_id: the odom frame of the positions and normals.
     * @return           The message, footholds in the order FL, FR, RL, RR.
     */
    traversability_aware_legged_interfaces::msg::FootholdPlan convertFootholdsToFootholdPlanMessage( const std::array<FootholdResult, NUM_LEGS> & footholds,
                                                                                                       const builtin_interfaces::msg::Time &        stamp,
                                                                                                       const std::string &                          frameId );

    /**
     * Convert a footholds message into one position per leg.
     *
     * @param message  Footholds message with exactly 12 values, [ x, y, z ] per leg, FL FR RL RR, odom frame, m.
     * @return         Foothold of each leg, odom frame, m.
     */
    std::array<Eigen::Vector3d, NUM_LEGS> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message );

    /**
     * Convert a joint state message into the 12 joint angles in the joint_names order. /joint_states is in its own
     * (alphabetical) order, so each joint is matched by name.
     *
     * @param message     Measured joint states.
     * @param jointNames  The 12 joint names in the order of the result.
     * @return            The 12 joint angles, rad, or std::nullopt when any joint is missing, so a partial message can
     *                    neither mix old and new angles nor refresh the age.
     */
    std::optional<JointVector> convertJointStateMessageToJointVector( const sensor_msgs::msg::JointState &        message,
                                                                      const std::array<std::string, NUM_JOINTS> & jointNames );

    /**
     * Convert the 12 joint angles into the joint positions message.
     *
     * @param jointPositions  The 12 joint angles, rad, joint_names order.
     * @return                The angles with a one-dimensional "joints" layout.
     */
    std_msgs::msg::Float64MultiArray convertJointVectorToJointPositionsMessage( const JointVector & jointPositions );
}
