"""
Created on Tue Dec 01 05:49:15 2026

Conversions between ROS messages and the core's NumPy types (node layer).

The core modules never import ROS; the nodes and the bag reader convert
messages with these functions, then call the core. (Collected here from the
nodes, where they first appeared on Tue Dec 01 05:49:15 2026.)

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState

from state_estimation.ekf_core import compute_rotation_from_quaternion


NANOSECONDS_PER_SECOND = 1_000_000_000


def convert_stamp_to_seconds( message ) -> float:
    """
    Convert a message's header stamp to seconds.

    Parameters
    ----------
    message : stamped ROS message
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


    quat  = np.array( [ message.orientation.w, message.orientation.x, message.orientation.y, message.orientation.z ] )
    accel = np.array( [ message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z ] )
    gyro  = np.array( [ message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z ] )


    return quat, accel, gyro


def convert_joint_state_message_to_positions( message : JointState ) -> dict:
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


    return dict( zip( message.name, message.position ) )


def convert_joint_state_message_to_velocities( message : JointState ) -> dict:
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
