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
#include "terrain_aware_legged_mpc/MpcSolver.hpp"
#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{


    /** Joint positions and velocities in the model's joint order. */
    struct JointVectors{
        Eigen::Matrix<double, 12, 1> positions;     // rad, order FL, FR, RL, RR (hip, thigh, calf)
        Eigen::Matrix<double, 12, 1> velocities;    // rad/s, same order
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
     * @throws std::runtime_error  if a model joint is not in the message.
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
                                                         const std::vector<std::string> &     jointNames );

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
    std::optional<std::size_t> selectJointStateAtOrBefore( const std::deque<sensor_msgs::msg::JointState::ConstSharedPtr> & history, double time );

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
    Eigen::Vector3d rotateWorldVectorToBase( const Eigen::Quaterniond & orientation,
                                             const Eigen::Vector3d &    vector );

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
    RigidBodyState convertRigidBodyStateMessageToRigidBodyState( const traversability_aware_legged_interfaces::msg::RigidBodyState & message );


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
