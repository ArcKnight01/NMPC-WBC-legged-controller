"""
Created on Tue Dec 01 05:49:15 2026

Conversions between ROS messages and the core's NumPy types (node layer).

The core modules never import ROS; the nodes and the bag reader convert
messages with these functions, then call the core. (Collected here from the
nodes, where they first appeared on Tue Dec 01 05:49:15 2026.)

@author: Andrew Schwebel
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from builtin_interfaces.msg import Time
from control_input_msgs.msg import Inputs
from geometry_msgs.msg import TransformStamped, WrenchStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Header

from state_estimation.ekf_core import EkfState, compute_quaternion_from_rotation, compute_rotation_from_quaternion
from state_estimation.ground_truth import GroundTruthSample
from state_estimation.odometry_output import TwistFrame, compute_pose_covariance, compute_twist, compute_twist_covariance


#: Nanoseconds in one second, for stamp conversions.
NANOSECONDS_PER_SECOND = 1_000_000_000


def convert_stamp_to_seconds( message : object ) -> float:
    """
    Convert a message's header stamp to seconds.

    Parameters
    ----------
    message : object, a stamped ROS message
        Message with a std_msgs/Header.

    Returns
    -------
    float
        sec + 1e-9 nanosec, s.
    """


    # pseudo-code:
    # t = sec + 1e-9 nanosec


    return message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec


def convert_seconds_to_stamp( seconds : float ) -> Time:
    """
    Convert seconds to a builtin_interfaces/Time.

    Parameters
    ----------
    seconds : float
        Time, s.

    Returns
    -------
    builtin_interfaces.msg.Time
        ( sec, nanosec ) = divmod( round( t * 1e9 ), 1e9 ).
    """


    # pseudo-code:
    # ( sec, nanosec ) = divmod( round( t 1e9 ), 1e9 )


    sec, nanosec = divmod( int( round( seconds * 1e9 ) ), NANOSECONDS_PER_SECOND )


    return Time( sec = sec, nanosec = nanosec )


def convert_imu_message_to_arrays( message : Imu ) -> tuple[ np.ndarray, np.ndarray, np.ndarray ]:
    """
    Convert an Imu message to arrays.

    Parameters
    ----------
    message : sensor_msgs.msg.Imu
        IMU sample.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray, np.ndarray ]
        Quaternion (w, x, y, z) (4,), linear acceleration (3,) m/s^2, angular velocity (3,) rad/s, body frame.
    """


    # pseudo-code:
    # q = ( w, x, y, z ) of the orientation ; a = linear acceleration ; w = angular velocity


    quat  = np.array( [ message.orientation.w, message.orientation.x, message.orientation.y, message.orientation.z ] )
    accel = np.array( [ message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z ] )
    gyro  = np.array( [ message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z ] )


    return quat, accel, gyro


def convert_joint_state_message_to_positions( message : JointState ) -> dict[ str, float ]:
    """
    Convert a JointState message to a joint-name -> angle dictionary.

    Parameters
    ----------
    message : sensor_msgs.msg.JointState
        Joint states.

    Returns
    -------
    dict[ str, float ]
        Joint angles, rad.
    """


    # pseudo-code:
    # q[ name_i ] = position_i


    return dict( zip( message.name, message.position ) )


def convert_joint_state_message_to_velocities( message : JointState ) -> dict[ str, float ]:
    """
    Convert a JointState message to a joint-name -> angular rate dictionary.

    Parameters
    ----------
    message : sensor_msgs.msg.JointState
        Joint states.

    Returns
    -------
    dict[ str, float ]
        Joint rates, rad/s; empty if the message carries no velocities.
    """


    # pseudo-code:
    # qdot[ name_i ] = velocity_i


    return dict( zip( message.name, message.velocity ) )


def convert_wrench_message_to_force( message : WrenchStamped ) -> np.ndarray:
    """
    Convert a WrenchStamped message to its force vector.

    Parameters
    ----------
    message : geometry_msgs.msg.WrenchStamped
        Foot force/torque.

    Returns
    -------
    ndarray, shape (3,)
        Force, N, in the message frame.
    """


    # pseudo-code:
    # f = ( f_x, f_y, f_z )


    force = message.wrench.force


    return np.array( [ force.x, force.y, force.z ] )


def convert_odometry_message_to_planar_pose( message : Odometry ) -> tuple[ float, np.ndarray, float ]:
    """
    Convert an Odometry message to (stamp, position xy, yaw).

    Parameters
    ----------
    message : nav_msgs.msg.Odometry
        Odometry.

    Returns
    -------
    tuple[ float, np.ndarray, float ]
        Stamp (s), position xy (2,) m, yaw rad = atan2( R10, R00 ).
    """


    # pseudo-code:
    # R = R( q ) ; yaw = atan2( R10, R00 )


    q   = message.pose.pose.orientation
    rot = compute_rotation_from_quaternion( np.array( [ q.w, q.x, q.y, q.z ] ) )


    return ( convert_stamp_to_seconds( message ),
             np.array( [ message.pose.pose.position.x, message.pose.pose.position.y ] ),
             float( np.arctan2( rot[ 1, 0 ], rot[ 0, 0 ] ) ) )


def convert_joint_state_message_to_position_array( message : JointState ) -> np.ndarray:
    """
    Convert a JointState message to its joint angles in the message's own order.

    Parameters
    ----------
    message : sensor_msgs.msg.JointState
        Joint states.

    Returns
    -------
    ndarray, shape (n,)
        Joint angles, rad, in the order of message.name.
    """


    # pseudo-code:
    # q = ( position_1, ..., position_n )


    return np.asarray( message.position, dtype = float )


def convert_sticks_to_inputs_message( lx : float = 0.0, ly : float = 0.0, rx : float = 0.0, command : int = 0 ) -> Inputs:
    """
    Convert stick values and a state-machine command to a control_input_msgs/Inputs message.

    Parameters
    ----------
    lx : float
        Left stick x (lateral), in [-1, 1].
    ly : float
        Left stick y (forward), in [-1, 1].
    rx : float
        Right stick x (yaw; negative turns left), in [-1, 1].
    command : int
        unitree_guide_controller command; 0 sends no state-machine transition.

    Returns
    -------
    control_input_msgs.msg.Inputs
        The control input.
    """


    # pseudo-code:
    # message = ( command, lx, ly, rx )


    message                            = Inputs()
    message.command                    = int( command )
    message.lx, message.ly, message.rx = float( lx ), float( ly ), float( rx )


    return message


def convert_state_to_odometry_message( state : EkfState, gyro : np.ndarray, stamp : Time, odom_frame : str, base_frame : str,
                                       twist_frame : TwistFrame, gyro_noise : float ) -> Odometry:
    """
    Convert the filter estimate to nav_msgs/Odometry.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    gyro : ndarray, shape (3,)
        Latest gyroscope sample, body frame, rad/s.
    stamp : builtin_interfaces.msg.Time
        Stamp of the estimate (the IMU sample's).
    odom_frame : str
        header.frame_id.
    base_frame : str
        child_frame_id.
    twist_frame : TwistFrame
        BASE: twist in base_frame (REP 105); WORLD: twist in odom_frame.
    gyro_noise : float
        Gyroscope white-noise standard deviation, rad/s.

    Returns
    -------
    nav_msgs.msg.Odometry
        Pose in odom_frame, twist in the twist frame, and their covariances.
    """


    # Reference: contract:se-odometry-message
    # Companion: ../pseudocode/ros_conversions.md#convert-state-to-odometry-message-pseudocode
    # pseudo-code:
    # pose  = ( p, quaternion( R ) ),        Sigma_pose  = compute_pose_covariance( state )
    # twist = compute_twist( state, w_m ),   Sigma_twist = compute_twist_covariance( state, twist_frame, sigma_g )


    linear, angular = compute_twist( state, gyro, twist_frame )


    odometry                 = Odometry()
    odometry.header.stamp    = stamp
    odometry.header.frame_id = odom_frame
    odometry.child_frame_id  = base_frame


    pose                                                                           = odometry.pose.pose
    pose.position.x, pose.position.y, pose.position.z                              = state.position
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = compute_quaternion_from_rotation( state.rotation )
    twist                                                                          = odometry.twist.twist
    twist.linear.x, twist.linear.y, twist.linear.z                                 = linear
    twist.angular.x, twist.angular.y, twist.angular.z                              = angular


    odometry.pose.covariance  = compute_pose_covariance( state ).reshape( -1 ).tolist()
    odometry.twist.covariance = compute_twist_covariance( state, twist_frame, gyro_noise ).reshape( -1 ).tolist()


    return odometry


def convert_odometry_message_to_transform( message : Odometry ) -> TransformStamped:
    """
    Convert an Odometry message to the header.frame_id -> child_frame_id transform.

    Parameters
    ----------
    message : nav_msgs.msg.Odometry
        Odometry.

    Returns
    -------
    geometry_msgs.msg.TransformStamped
        The pose as a transform, with the same stamp and frames.
    """


    # Reference: contract:se-odometry-transform
    # Companion: ../pseudocode/ros_conversions.md#convert-odometry-message-to-transform-pseudocode
    # pseudo-code:
    # T = ( header, child_frame_id, translation = position, rotation = orientation )


    transform                = TransformStamped()
    transform.header         = message.header
    transform.child_frame_id = message.child_frame_id
    position                 = message.pose.pose.position
    transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = position.x, position.y, position.z
    transform.transform.rotation                                                                        = message.pose.pose.orientation


    return transform


# 03_state_estimation/03_odometry_fusion_and_output.md (contract:se-odometry-anchor-transform-message), added 2026-12-15: the external odometry's frame in the TF tree
# REVIEW(2026-12-15): new conversion, odom -> external odometry frame anchor TF (NMPC cf31f5a)
def convert_anchor_transform_to_message( transform_world_odom : np.ndarray, stamp : Time, odom_frame : str, odometry_frame : str ) -> TransformStamped:
    """
    Convert the external odometry anchor T_WO to the odom_frame -> odometry_frame transform.

    Parameters
    ----------
    transform_world_odom : ndarray, shape (4, 4)
        T_WO, the external odometry's frame O in the filter's world frame W.
    stamp : builtin_interfaces.msg.Time
        Stamp of the transform (the external odometry sample's).
    odom_frame : str
        header.frame_id, the filter's world frame W.
    odometry_frame : str
        child_frame_id, the external odometry's frame O (its messages' header.frame_id, camera_init for FAST-LIO).

    Returns
    -------
    geometry_msgs.msg.TransformStamped
        T_WO as a transform: translation T_WO[ 0:3, 3 ], rotation quaternion( T_WO[ 0:3, 0:3 ] ).
    """


    # Reference: contract:se-odometry-anchor-transform-message
    # Companion: ../pseudocode/ros_conversions.md#convert-anchor-transform-to-message-pseudocode
    # pseudo-code:
    # T = ( stamp, parent = odom_frame, child = odometry_frame, translation = T_WO[ 0:3, 3 ], rotation = quaternion( T_WO[ 0:3, 0:3 ] ) )


    transform                 = TransformStamped()
    transform.header.stamp    = stamp
    transform.header.frame_id = odom_frame
    transform.child_frame_id  = odometry_frame
    translation               = transform.transform.translation
    rotation                  = transform.transform.rotation
    translation.x, translation.y, translation.z = transform_world_odom[ 0:3, 3 ]
    rotation.w, rotation.x, rotation.y, rotation.z = compute_quaternion_from_rotation( transform_world_odom[ 0:3, 0:3 ] )


    return transform


def convert_ground_truth_sample_to_odometry_message( sample : GroundTruthSample, world_frame : str, base_frame : str ) -> Odometry:
    """
    Convert a ground-truth sample to nav_msgs/Odometry.

    Parameters
    ----------
    sample : GroundTruthSample
        Pose in the Gazebo world frame and twist in the base frame.
    world_frame : str
        header.frame_id.
    base_frame : str
        child_frame_id.

    Returns
    -------
    nav_msgs.msg.Odometry
        Pose in world_frame, twist in base_frame, covariances zero.
    """


    # pseudo-code:
    # pose = ( p, quaternion( R ) ) ; twist = ( v_body, w_body ) ; stamp = t


    odometry                 = Odometry()
    odometry.header.stamp    = convert_seconds_to_stamp( sample.time )
    odometry.header.frame_id = world_frame
    odometry.child_frame_id  = base_frame


    pose                                                                           = odometry.pose.pose
    pose.position.x, pose.position.y, pose.position.z                              = sample.position
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = compute_quaternion_from_rotation( sample.rotation )
    twist                                                                          = odometry.twist.twist
    twist.linear.x, twist.linear.y, twist.linear.z                                 = sample.velocity_body
    twist.angular.x, twist.angular.y, twist.angular.z                              = sample.angular_velocity_body


    return odometry


# ---------------------------------------------------------------------------
# Proposed (implemented 2026-12-06, not wired; review): contact output and external odometry input.
# Not called by any node.
# ---------------------------------------------------------------------------


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly" (contact flags and mode); docs/state_output_review.md section 5, gap 1
def convert_contact_flags_to_message( contact_flags : np.ndarray, contact_mode : int, stamp : Time ) -> object:
    """
    Proposed, not wired. Convert the measured contact flags and mode to a contact message.

    The message type does not exist yet. Proposed:
    traversability_aware_legged_interfaces/msg/ContactFlags with
    std_msgs/Header header, bool[4] contact (FL, FR, RL, RR) and uint8 mode
    (8 c_FL + 4 c_FR + 2 c_RL + c_RR), published per processed IMU sample on
    a proposed topic state_estimation/contact_flags.

    Note (2026-12-06): measured contact is now published per foot as
    traversability_aware_legged_interfaces/msg/MeasuredFootContact on state_estimation/measured_contact
    (StateEstimationNode.foot_force_callback); this whole-robot ContactFlags proposal remains unwired.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_meas (or c_valid), order FL, FR, RL, RR.
    contact_mode : int
        mode_meas from contact.compute_contact_mode.
    stamp : builtin_interfaces.msg.Time
        Stamp of the estimate (the IMU sample's).

    Returns
    -------
    object
        The proposed ContactFlags message: until that type exists, a types.SimpleNamespace
        with its fields header (std_msgs/Header), contact (list of 4 bool) and mode (int).

    Notes
    -----
    message = ( header.stamp = t, contact = c_meas, mode = mode_meas ).
    Review: the message design (add float64[4] confidence?), measured or
    valid flags, the topic name, and adding the interfaces package to package.xml.
    """


    # Reference: contract:se-contact-flags-message
    # Companion: ../pseudocode/ros_conversions.md#convert-contact-flags-to-message-pseudocode
    # pseudo-code:
    # message = ( header.stamp = stamp, contact = ( c_FL, c_FR, c_RL, c_RR ), mode = mode_meas )
    #
    # The ContactFlags type does not exist, so the message is a SimpleNamespace with its proposed fields
    # ( std_msgs/Header header, bool[4] contact, uint8 mode ) until the interface is added.


    return SimpleNamespace( header  = Header( stamp = stamp ),
                            contact = [ bool( flag ) for flag in contact_flags ],
                            mode    = int( contact_mode ) )


# PROPOSED (implemented 2026-12-06, not wired; review): odometry-fusion diagram data object "External Odometry" (nav_msgs/msg/Odometry (?), T_odo and Sigma_odo)
def convert_odometry_message_to_pose( message : Odometry ) -> tuple[ float, np.ndarray, np.ndarray, np.ndarray ]:
    """
    Proposed, not wired. Convert an external odometry message to its stamp, pose and pose covariance.

    Parameters
    ----------
    message : nav_msgs.msg.Odometry
        External (visual- or lidar-inertial) odometry.

    Returns
    -------
    tuple[ float, np.ndarray, np.ndarray, np.ndarray ]
        Stamp (s); position (3,) in header.frame_id, m; rotation (3, 3),
        header.frame_id <- child_frame_id; pose covariance (6, 6) as in the message.

    Notes
    -----
    ( t, p_odo, R( q_odo ), Sigma_odo ) with q in (w, x, y, z) order and
    Sigma_odo the row-major 36-entry pose.covariance.
    Review: the input topic and the proposed callback name (external_odometry_callback in the node).
    """


    # Reference: contract:se-external-odometry-message
    # Companion: ../pseudocode/ros_conversions.md#convert-odometry-message-to-pose-pseudocode
    # pseudo-code:
    # t = stamp( message ) ; p = pose.position ; R = rotation( pose.orientation ) ; Sigma = reshape( pose.covariance, 6, 6 )


    pose       = message.pose.pose
    stamp      = convert_stamp_to_seconds( message )
    position   = np.array( [ pose.position.x, pose.position.y, pose.position.z ] )
    rotation   = compute_rotation_from_quaternion( np.array( [ pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z ] ) )
    covariance = np.asarray( message.pose.covariance, dtype = float ).reshape( 6, 6 )


    return stamp, position, rotation, covariance
