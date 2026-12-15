"""
Created on Tue Dec 01 10:50:10 2026

Read recorded rosbag2 runs into plain NumPy arrays.

This is the only offline module that touches ROS (rosbag2_py and message
deserialization). Everything downstream (evaluation, replay, tuning) works on
the arrays it returns. Times are header stamps (simulation time), s.

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from state_estimation.robot_model.go2_constants import FOOT_NAMES
from state_estimation.ros_conversions import convert_stamp_to_seconds


#: Default topic of each recorded stream; foot_force lists one topic per foot, order FL, FR, RL, RR.
DEFAULT_TOPICS = { "imu"          : "/imu_sensor_broadcaster/imu",
                   "joint_states" : "/joint_states",
                   "foot_force"   : [ f"/foot_force/{name}" for name in FOOT_NAMES ],
                   "estimate"     : "/state_estimation/odom",
                   "ground_truth" : "/ground_truth/odom",
                   "segment"      : "/drive_robot/segment" }

#: Number of IMU messages whose median (stamp - receive time) offset maps receive times to stamp time.
MAX_OFFSET_SAMPLES = 20000


@dataclass
class OdometryLog:
    """Odometry samples as arrays.

    Attributes
    ----------
    times : np.ndarray
        Header stamps, s, (N,).
    positions : np.ndarray
        Pose position, (N, 3).
    quaternions_wxyz : np.ndarray
        Pose orientation (w, x, y, z), (N, 4).
    linear_twist, angular_twist : np.ndarray
        Twist as published (frame given by child_frame_id convention), (N, 3).
    """

    #: Header stamps, s, shape (N,).
    times            : np.ndarray

    #: Pose position, shape (N, 3).
    positions        : np.ndarray

    #: Pose orientation as a quaternion (w, x, y, z), shape (N, 4).
    quaternions_wxyz : np.ndarray

    #: Linear twist as published (frame by the child_frame_id convention), shape (N, 3).
    linear_twist     : np.ndarray

    #: Angular twist as published (frame by the child_frame_id convention), shape (N, 3).
    angular_twist    : np.ndarray


@dataclass
class RunLog:
    """Everything recorded in one run.

    Attributes
    ----------
    imu_times : np.ndarray
        (N,).
    imu_quaternions_wxyz, imu_accel, imu_gyro : np.ndarray
        (N, 4), (N, 3), (N, 3).
    joint_times : np.ndarray
        (M,).
    joint_names : list[str]
    joint_positions : np.ndarray
        (M, J), columns follow joint_names.
    force_times : list[np.ndarray]
        Per foot FL, FR, RL, RR, (K_i,).
    force_vectors : list[np.ndarray]
        Per foot, (K_i, 3), N.
    joint_velocities : np.ndarray | None
        (M, J), rad/s, columns follow joint_names; None if the joint states
        carry no velocities. Used by the rolling-foot term.
    estimate, ground_truth : OdometryLog | None
    segments : list[tuple[float, str]]
        (stamp time, segment name) whenever the driver's segment changes. The
        segment topic has no header, so its receive time is mapped to stamp
        time with the median IMU (stamp - receive) offset.
    """

    #: IMU header stamps, s, shape (N,).
    imu_times            : np.ndarray

    #: IMU orientation as a quaternion (w, x, y, z), shape (N, 4).
    imu_quaternions_wxyz : np.ndarray

    #: IMU linear acceleration, shape (N, 3).
    imu_accel            : np.ndarray

    #: IMU angular velocity, shape (N, 3).
    imu_gyro             : np.ndarray

    #: Joint-state header stamps, s, shape (M,).
    joint_times          : np.ndarray

    #: Joint names; they order the columns of joint_positions and joint_velocities.
    joint_names          : list

    #: Joint positions, shape (M, J), columns follow joint_names.
    joint_positions      : np.ndarray

    #: Force-message stamps per foot, order FL, FR, RL, RR, s, each of shape (K_i,).
    force_times          : list

    #: Force vectors per foot, order FL, FR, RL, RR, N, each of shape (K_i, 3).
    force_vectors        : list

    #: Joint velocities, rad/s, shape (M, J); None if the joint states carry no velocities (used by the rolling-foot term).
    joint_velocities     : np.ndarray | None  = None

    #: Recorded state estimate, or None if the estimate topic is absent.
    estimate             : OdometryLog | None = None

    #: Recorded ground truth, or None if the ground-truth topic is absent.
    ground_truth         : OdometryLog | None = None

    #: (stamp time, segment name) at each driver segment change; receive times mapped to stamp time by the median IMU offset.
    segments             : list               = field( default_factory = list )


def convert_odometry_messages_to_log( messages : list ) -> OdometryLog | None:
    """
    Convert a list of nav_msgs/Odometry messages to an OdometryLog sorted by stamp.

    Parameters
    ----------
    messages : list[ nav_msgs.msg.Odometry ]
        Messages in any order.

    Returns
    -------
    OdometryLog | None
        Arrays, or None for an empty list.
    """


    # pseudo-code:
    # no messages: none
    # stack position, quaternion ( w, x, y, z ), linear and angular velocity and stamp per message ; sort all by stamp


    if not messages:
        return None


    pos   = np.array( [ [ m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z ] for m in messages ] )
    quat  = np.array( [ [ m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                          m.pose.pose.orientation.z ] for m in messages ] )
    lin   = np.array( [ [ m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z ] for m in messages ] )
    ang   = np.array( [ [ m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z ] for m in messages ] )
    times = np.array( [ convert_stamp_to_seconds( m ) for m in messages ] )
    order = np.argsort( times, kind = "stable" )


    return OdometryLog( times[ order ], pos[ order ], quat[ order ], lin[ order ], ang[ order ] )


def load_run_log( bag_path : str, topics : dict | None = None ) -> RunLog:
    """
    Load a rosbag2 directory into a RunLog.

    Parameters
    ----------
    bag_path : str
        Bag directory (as written by ``ros2 bag record -o``).
    topics : dict, optional
        Overrides for DEFAULT_TOPICS.

    Returns
    -------
    RunLog
        Arrays sorted by header stamp.
    """


    # pseudo-code:
    # read every wanted message ; segment names keep their receive time + median( IMU stamp - receive )
    # sort each stream by header stamp and stack into arrays


    topics        = { **DEFAULT_TOPICS, **( topics or {} ) }
    reader        = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    type_by_topic = { t.name : get_message( t.type ) for t in reader.get_all_topics_and_types() }


    wanted = { topics[ "imu" ], topics[ "joint_states" ], topics[ "estimate" ], topics[ "ground_truth" ], topics[ "segment" ],
               *topics[ "foot_force" ] }
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ t for t in wanted if t in type_by_topic ] ) )
    buckets        = { name : [] for name in wanted }
    segment_events = []
    imu_offsets    = []
    while reader.has_next():
        topic, data, receive_ns = reader.read_next()
        message                 = deserialize_message( data, type_by_topic[ topic ] )
        if topic == topics[ "segment" ]:
            if not segment_events or segment_events[ -1 ][ 1 ] != message.data:
                segment_events.append( ( receive_ns * 1e-9, message.data ) )
        else:
            buckets[ topic ].append( message )
            if topic == topics[ "imu" ] and len( imu_offsets ) < MAX_OFFSET_SAMPLES:
                imu_offsets.append( convert_stamp_to_seconds( message ) - receive_ns * 1e-9 )
    offset         = float( np.median( imu_offsets ) ) if imu_offsets else 0.0
    segment_events = [ ( t + offset, name ) for t, name in segment_events ]


    imu             = sorted( buckets[ topics[ "imu" ] ], key = convert_stamp_to_seconds )
    joints          = sorted( buckets[ topics[ "joint_states" ] ], key = convert_stamp_to_seconds )
    joint_names     = list( joints[ 0 ].name ) if joints else []
    joint_positions = np.array( [ [ dict( zip( m.name, m.position ) )[ n ] for n in joint_names ] for m in joints ] ) if joints else np.zeros( ( 0, 0 ) )

    # Joint velocities feed the rolling-foot term; a missing velocity counts as 0 rad/s
    joint_velocities = np.array( [ [ dict( zip( m.name, m.velocity ) ).get( n, 0.0 ) for n in joint_names ] for m in joints ] ) if joints and len( joints[ 0 ].velocity ) else None
    force_times, force_vectors = [], []
    for topic in topics[ "foot_force" ]:
        messages = sorted( buckets.get( topic, [] ), key = convert_stamp_to_seconds )
        force_times.append( np.array( [ convert_stamp_to_seconds( m ) for m in messages ] ) )
        force_vectors.append( np.array( [ [ m.wrench.force.x, m.wrench.force.y, m.wrench.force.z ] for m in messages ] ).reshape( -1, 3 ) )


    return RunLog( imu_times            = np.array( [ convert_stamp_to_seconds( m ) for m in imu ] ),
                   imu_quaternions_wxyz = np.array( [ [ m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z ] for m in imu ] ),
                   imu_accel            = np.array( [ [ m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z ] for m in imu ] ),
                   imu_gyro             = np.array( [ [ m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z ] for m in imu ] ),
                   joint_times          = np.array( [ convert_stamp_to_seconds( m ) for m in joints ] ),
                   joint_names          = joint_names,
                   joint_positions      = joint_positions,
                   force_times          = force_times,
                   force_vectors        = force_vectors,
                   joint_velocities     = joint_velocities,
                   estimate             = convert_odometry_messages_to_log( buckets[ topics[ "estimate" ] ] ),
                   ground_truth         = convert_odometry_messages_to_log( buckets[ topics[ "ground_truth" ] ] ),
                   segments             = segment_events )


def load_odometry_log( bag_path : str, topic : str ) -> OdometryLog | None:
    """
    Load one nav_msgs/Odometry topic of a rosbag2 directory.

    Parameters
    ----------
    bag_path : str
        Bag directory (as written by ``ros2 bag record -o``).
    topic : str
        Odometry topic, for example /state_estimation/odom.

    Returns
    -------
    OdometryLog | None
        Arrays sorted by header stamp, or None if the bag has no such messages.
    """


    # pseudo-code:
    # read every message of the topic ; sort by header stamp and stack into arrays


    reader        = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = bag_path, storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    type_by_topic = { t.name : get_message( t.type ) for t in reader.get_all_topics_and_types() }
    if topic not in type_by_topic:
        return None


    reader.set_filter( rosbag2_py.StorageFilter( topics = [ topic ] ) )
    messages = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        messages.append( deserialize_message( data, type_by_topic[ topic ] ) )


    return convert_odometry_messages_to_log( messages )


def get_segment_intervals( run : RunLog ) -> list[ tuple[ str, float, float ] ]:
    """
    Get (name, start, end) per driver segment.

    Parameters
    ----------
    run : RunLog
        Recorded run.

    Returns
    -------
    list[ tuple[ str, float, float ] ]
        Segment intervals in stamp time, s; the last one ends at infinity.
    """


    # pseudo-code:
    # segment k runs from t_k to t_{k+1} ; the last runs to infinity


    out = []
    for k, ( t, name ) in enumerate( run.segments ):
        end = run.segments[ k + 1 ][ 0 ] if k + 1 < len( run.segments ) else np.inf
        out.append( ( name, t, end ) )


    return out
