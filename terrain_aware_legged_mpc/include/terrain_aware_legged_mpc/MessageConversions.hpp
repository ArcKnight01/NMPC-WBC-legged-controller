/**
 * @file MessageConversions.hpp
 * @brief Declarations of the conversions between ROS 2 messages and the MPC core types, used only by
 *        the MPC node: inputs (odometry, joint states, rigid-body state, twist, gait schedule,
 *        footholds, gait template) and output (the solved policy).
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <ocs2_msgs/msg/mpc_flattened_controller.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/foothold_plan.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>
#include <traversability_aware_legged_interfaces/msg/rigid_body_state.hpp>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/FrameRotations.hpp"
#include "terrain_aware_legged_mpc/MpcSolver.hpp"
#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{

    // TODO: Move to JointVectors.hpp 
    /** Joint positions and velocities in the model's joint order. */
    struct JointVectors{

        /// Joint positions, rad, order FL, FR, RL, RR (hip, thigh, calf).
        Eigen::Matrix<double, 12, 1> positions;

        /// Joint velocities, rad/s, same order.
        Eigen::Matrix<double, 12, 1> velocities;
    };


    // 1. Time

    /**
     * Compute a ROS time stamp in seconds.
     *
     * pseudo-code:
     *     t = sec + nanosec * 1e-9
     *
     * @param stamp  ROS time stamp.
     * @return       s, t, on the clock of the stamp (simulation time under use_sim_time).
     */
    double convertTimeToSeconds( const builtin_interfaces::msg::Time & stamp );


    // 2. State inputs

    /**
     * Get the index of each model joint in a joint state message (reorder only, no values read).
     *
     * pseudo-code:
     *     for each model joint j:
     *         n[ j ] = index of jointNames[ j ] in messageJointNames
     *         if jointNames[ j ] is missing: error naming the joint
     *
     * @param messageJointNames  message.name, joints in any order.
     * @param jointNames         The 12 model joint names, in the model's order.
     * @return                   n, the message index of each model joint, model order.
     * @throws std::runtime_error  if a model joint is missing from the message or listed more than once.
     */
    std::vector<std::size_t> getMessageJointIndices( const std::vector<std::string> & messageJointNames,
                                                     const std::vector<std::string> & jointNames );

    /**
     * Convert a joint state message to joint vectors in the model's joint order.
     *
     * pseudo-code:
     *     if message.position or message.velocity is shorter than message.name: error
     *
     *     n = getMessageJointIndices( message.name, jointNames )
     *     for each model joint j:
     *         q_j[ j ]    = message.position[ n[ j ] ]
     *         qdot_j[ j ] = message.velocity[ n[ j ] ]
     *
     * @param message     sensor_msgs/JointState, joints in any order.
     * @param jointNames  The 12 model joint names, in the model's order.
     * @return            Joint positions and velocities, model order.
     * @throws std::runtime_error  if a model joint is missing or repeated, or its position or velocity is missing.
     */
    JointVectors convertJointStateMessageToJointVectors( const sensor_msgs::msg::JointState & message,
                                                         const std::vector<std::string> &     jointNames ); //TODO : Specify its a ROS msg (convertJointStateROSMessageToJointVectors(...) )

    /**
     * Select the newest buffered joint state at or before a time (the odometry stamp).
     *
     * pseudo-code:
     *     j* = the last index whose stamp <= time ( the history is ordered by stamp ); none if there is none
     *
     * @param history  Joint states ordered by stamp (the last input_timeout seconds).
     * @param time     s, the odometry stamp.
     * @return         Index of the selected joint state, or none if every buffered joint state is newer.
     */
    std::optional<std::size_t> selectJointStateAtOrBefore( const std::deque<sensor_msgs::msg::JointState::ConstSharedPtr> & history, double time ); //MARK: Review this, may cause issues due to filtering out newer joint states, need to test whether this affects performance.

    /**
     * Build the rigid-body state from the odometry and joint state messages.
     *
     * pseudo-code:
     *     theta_b = convertQuaternionToZyxEulerAngles( odometry.pose.orientation )
     *     p_b     = odometry.pose.position
     *     omega_W = rotateBaseVectorToWorld( orientation, odometry.twist.angular )        (twist is in child_frame_id)
     *     pdot_b  = rotateBaseVectorToWorld( orientation, odometry.twist.linear )
     *
     *     s = [ theta_b, p_b, q_j, omega_W, pdot_b, qdot_j ]
     *
     * @param odometryMessage  nav_msgs/Odometry, pose in W, twist in the base frame.
     * @param jointVectors     Joint positions and velocities, model order.
     * @return                 The rigid-body state, OCS2 order.
     */
    RigidBodyState buildRigidBodyState( const nav_msgs::msg::Odometry & odometryMessage,
                                        const JointVectors &            jointVectors );

    /**
     * Convert a rigid-body state message to the rigid-body state.
     *
     * pseudo-code:
     *     s = message.state        (36 values, already in the OCS2 order)
     *
     * @param message  traversability_aware_legged_interfaces/RigidBodyState.
     * @return         The rigid-body state.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): nothing publishes or subscribes to RigidBodyState; the node builds the state from odometry and joint states. See CODE_REVIEW.md" )]]
    RigidBodyState convertRigidBodyStateMessageToRigidBodyState( const traversability_aware_legged_interfaces::msg::RigidBodyState & message ); ///MARK: Why isn't this wired in?


    // 3. Command and locomotion reference inputs

    /**
     * Convert a twist message to the velocity command.
     *
     * pseudo-code:
     *     v_cmd        = ( message.linear.x, message.linear.y )        (heading frame)
     *     yaw_rate_cmd = message.angular.z
     *
     * @param message  geometry_msgs/Twist from cmd_vel.
     * @return         The velocity command.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; the node uses convertTwistMessageToSpatialVelocityCommand. See CODE_REVIEW.md" )]]
    VelocityCommand convertTwistMessageToVelocityCommand( const geometry_msgs::msg::Twist & message );

    /**
     * Convert a twist message to the spatial velocity command, keeping all six components.
     *
     * pseudo-code:
     *     v_cmd     = ( message.linear.x, message.linear.y, message.linear.z )
     *     omega_cmd = ( message.angular.x, message.angular.y, message.angular.z )
     *
     * @param message  geometry_msgs/Twist from cmd_vel.
     * @return         The spatial velocity command (command frame not yet decided; see SpatialVelocityCommand).
     */
    SpatialVelocityCommand convertTwistMessageToSpatialVelocityCommand( const geometry_msgs::msg::Twist & message );

    /**
     * Convert a gait schedule message to the planned contact schedule.
     *
     * pseudo-code:
     *     t_w          = message.event_times[ 0 ]          (the stamp: the window starts inside the first phase)
     *     switch_times = message.event_times[ 1 : ]
     *
     *     for each phase k:
     *         c_k = computeContactFlagsFromMode( message.contacts[ k ] )        (bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR)
     *
     * @param message  traversability_aware_legged_interfaces/GaitSchedule.
     * @return         Switch times and contact flags per phase.
     */
    PlannedContactSchedule convertGaitScheduleMessageToPlannedContactSchedule( const traversability_aware_legged_interfaces::msg::GaitSchedule & message );

    /**
     * Convert the footholds message to the planned footholds.
     *
     * pseudo-code:
     *     for each foot i ( FL, FR, RL, RR ):
     *         p_i = ( data[ 3*i ], data[ 3*i + 1 ], data[ 3*i + 2 ] )        (W, m)
     *         n_i = ( 0, 0, 1 )        (the message carries no normal)
     *         valid_i = true           (the message carries no validity)
     *
     * @param message  std_msgs/Float64MultiArray, [ FL x, y, z, FR x, y, z, RL x, y, z, RR x, y, z ].
     * @return         The four planned footholds, order FL, FR, RL, RR.
     */
    std::vector<Foothold> convertFootholdsMessageToFootholds( const std_msgs::msg::Float64MultiArray & message );

    /**
     * Convert the foothold plan message to the planned footholds (terrain source option T2).
     *
     * pseudo-code:
     *     for each foot i ( FL, FR, RL, RR ):
     *         p_i     = message.footholds[ i ].position        (W, m, foot-frame height: the centre of the foot sphere)
     *         n_i     = message.footholds[ i ].normal / | normal |
     *         valid_i = message.footholds[ i ].is_valid        (false: flat-ground fallback, not from the terrain map)
     *         region_i = buildFootholdRegion( message.footholds[ i ].support_region, p_i, n_i )        (none when empty or degenerate)
     *
     *     the caller checks message.header.frame_id against the odometry frame and keeps message.header.stamp
     *
     * The implementation also copies is_unknown to Foothold::isUnknown (the map had no data at the touchdown) and
     * swing_apex_height to Foothold::swingApexHeight (m; 0 when the publisher does not set it, and the configured
     * swing height then applies). The message holds exactly four footholds (Foothold[4]), so no size check is needed.
     *
     * @param message  traversability_aware_legged_interfaces/FootholdPlan.
     * @return         The four planned footholds, order FL, FR, RL, RR.
     */
    std::vector<Foothold> convertFootholdPlanMessageToFootholds( const traversability_aware_legged_interfaces::msg::FootholdPlan & message );

    /**
     * Convert an OCS2 gait template message, as OCS2's gait keyboard publisher sends on <robot>_mpc_mode_schedule,
     * to the mode sequence template (contact schedule option B).
     *
     * pseudo-code:
     *     switchingTimes = message.event_times        (from 0 to the gait period T, s; one more than the modes)
     *     modeSequence   = message.mode_sequence      (OCS2 mode numbers, 8*c_FL + 4*c_FR + 2*c_RL + c_RR)
     *
     *     the same as ocs2::legged_robot::readModeSequenceTemplateMsg, without depending on ocs2_legged_robot_ros
     *
     * @param message  ocs2_msgs/ModeSchedule holding a gait template (times relative to the start of one cycle).
     * @return         ocs2::legged_robot::ModeSequenceTemplate( switching times, mode sequence ).
     */
    ocs2::legged_robot::ModeSequenceTemplate convertModeScheduleMessageToModeSequenceTemplate( const ocs2_msgs::msg::ModeSchedule & message );


    // 4. Output

    /**
     * Convert the solved policy to the policy message read by the WBC.
     *
     * pseudo-code:
     *     return ocs2::MPC_ROS_Interface::createMpcPolicyMsg( policy.primalSolution, policy.commandData,
     *                                                         policy.performanceIndices,
     *                                                         resetEpoch, policySequence )
     *
     * @param policy          The solved policy, its command data and performance indices.
     * @param resetEpoch      Number of the MPC reset that owns this policy.
     * @param policySequence  Increasing count of policies within the reset epoch.
     * @return                ocs2_msgs/MpcFlattenedController.
     */
    ocs2_msgs::msg::MpcFlattenedController convertMpcPolicyToFlattenedControllerMessage( const MpcPolicy & policy,
                                                                                         std::uint64_t     resetEpoch,
                                                                                         std::uint64_t     policySequence );


}  // namespace terrain_aware_legged_mpc
