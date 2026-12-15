#!/usr/bin/env python3
"""
Created on Sun Dec  6 2026

Read the locomotion test rosbags (analysis/data/<launch>_<time>/, mcap, recorded by the traversability repository's
launch/bag_recording.py) into pandas DataFrames, one per topic. Same approach as eece5554 LAB4/analysis/read_bags.py
(rosbag2_py SequentialReader + deserialize_message), but generic: each topic's type comes from the bag, and the known
types below are flattened into columns. Topics whose message package is not importable (a custom message without a
sourced workspace) are skipped with a note.

Time: every row has bag_time_ns (receive time, sim time: the bags are recorded with --use-sim-time), header_time_ns
when the message has a header, and t = seconds since the first message read, of the topics selected (integers
subtracted before scaling); with a topic filter this can differ from the bag's starting_time in metadata.yaml.

    from read_bags import read_bag
    data = read_bag( "analysis/data/go2_terrain_course_loop_hybrid_20261206_173000" )
    data[ "/ground_truth/odom" ][ [ "t", "x", "y" ] ]
    data.paths[ "/path" ]          # last message of each nav_msgs/Path topic, as an ( N, 2 ) array

@author: Aidan Carrier
"""

import math
import pathlib

import numpy as np
import pandas as pd
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


#: Root folder of the analysis package (analysis/).
ANALYSIS_ROOT = pathlib.Path( __file__ ).resolve().parents[ 1 ]

#: Folder in which a bare bag name is looked up (analysis/data/).
DATA_DIR      = ANALYSIS_ROOT / "data"


class BagData( dict ):
    """
    Represents one bag read by read_bag: a dictionary topic -> DataFrame of flattened messages.

    Also holds the bag folder (uri) and, in paths, the last nav_msgs/Path message of each Path topic, since a path is a
    whole trajectory per message rather than one row. Every DataFrame shares the same time origin (column t).
    """


    def __init__( self, uri : pathlib.Path ) -> None:
        super().__init__()

        #: Bag folder the data was read from.
        self.uri   = uri

        #: Topic -> ( N, 2 ) x, y of the last nav_msgs/Path message on that topic.
        self.paths : dict[ str, np.ndarray ] = {}


def get_euler( q ) -> tuple[ float, float, float ]:
    """Compute roll, pitch, yaw ( rad ) of a quaternion message ( ZYX )."""


    roll  = math.atan2( 2.0 * ( q.w * q.x + q.y * q.z ), 1.0 - 2.0 * ( q.x * q.x + q.y * q.y ) )
    pitch = math.asin( max( -1.0, min( 1.0, 2.0 * ( q.w * q.y - q.z * q.x ) ) ) )
    yaw   = math.atan2( 2.0 * ( q.w * q.z + q.x * q.y ), 1.0 - 2.0 * ( q.y * q.y + q.z * q.z ) )
    return roll, pitch, yaw


def flatten( message_type : str, m ) -> dict | None:
    """
    Flatten one message of a known type into columns; None for types kept only as paths or not flattened.

    Odometry: x y z roll pitch yaw (pose), vx vy vz wx wy wz (twist, in child_frame_id: the body for both /odom and
    ground truth). PoseStamped: x y z yaw. Twist / TwistStamped: vx vy wz. JointState: <joint>_position/_velocity/_effort. Imu: wx wy wz ax ay az
    roll pitch yaw. Inputs (control_input_msgs): command lx ly rx ry.
    """


    if message_type == "nav_msgs/msg/Odometry":
        p, q = m.pose.pose.position, m.pose.pose.orientation
        v, w = m.twist.twist.linear, m.twist.twist.angular
        roll, pitch, yaw = get_euler( q )
        return { "x" : p.x, "y" : p.y, "z" : p.z, "roll" : roll, "pitch" : pitch, "yaw" : yaw,
                 "vx" : v.x, "vy" : v.y, "vz" : v.z, "wx" : w.x, "wy" : w.y, "wz" : w.z }
    if message_type in ( "geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped" ):
        t = m.twist if message_type.endswith( "Stamped" ) else m
        return { "vx" : t.linear.x, "vy" : t.linear.y, "wz" : t.angular.z }
    if message_type == "geometry_msgs/msg/PoseStamped":
        p = m.pose.position
        return { "x" : p.x, "y" : p.y, "z" : p.z, "yaw" : get_euler( m.pose.orientation )[ 2 ] }
    if message_type == "sensor_msgs/msg/JointState":
        row = {}
        for k, name in enumerate( m.name ):
            for field in ( "position", "velocity", "effort" ):
                values = getattr( m, field )
                if k < len( values ):
                    row[ f"{name}_{field}" ] = values[ k ]
        return row
    if message_type == "sensor_msgs/msg/Imu":
        roll, pitch, yaw = get_euler( m.orientation )
        return { "wx" : m.angular_velocity.x, "wy" : m.angular_velocity.y, "wz" : m.angular_velocity.z,
                 "ax" : m.linear_acceleration.x, "ay" : m.linear_acceleration.y, "az" : m.linear_acceleration.z,
                 "roll" : roll, "pitch" : pitch, "yaw" : yaw }
    if message_type == "control_input_msgs/msg/Inputs":
        return { "command" : m.command, "lx" : m.lx, "ly" : m.ly, "rx" : m.rx, "ry" : m.ry }
    return None


def get_header_time_ns( m ) -> int | None:
    """Return the header stamp of a message in ns, or None for a message without a header."""


    header = getattr( m, "header", None )
    if header is None:
        return None
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def read_bag( uri : str | pathlib.Path, topics : list[ str ] | None = None ) -> BagData:
    """
    Read a bag folder into a BagData ( topic -> DataFrame, and .paths ).

    Parameters
    ----------
    uri : str | pathlib.Path
        Bag folder ( holds metadata.yaml ); a bare name is looked up in analysis/data/.
    topics : list[ str ] | None
        Topics to read ( default: every topic whose message type is importable ). Only Path topics and the types
        flatten knows produce data; the others are read and dropped.

    Returns
    -------
    BagData
        One DataFrame per topic with at least one flattened row, and the last message of each Path topic.

    Raises
    ------
    FileNotFoundError
        When the folder has no metadata.yaml.
    """


    # pseudo-code:
    # for each message: deserialize with the bag's type; flatten known types into a row; keep the last Path per topic
    # t = ( bag_time_ns - first bag_time_ns ) * 1e-9


    uri = pathlib.Path( uri ).expanduser()
    if not uri.is_dir() and ( DATA_DIR / uri ).is_dir():
        uri = DATA_DIR / uri
    if not ( uri / "metadata.yaml" ).is_file():
        raise FileNotFoundError( f"not a bag folder (no metadata.yaml): {uri}" )

    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = str( uri ), storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    types = { t.name : t.type for t in reader.get_all_topics_and_types() }
    classes = {}
    for topic, message_type in types.items():
        if topics is not None and topic not in topics:
            continue
        try:
            classes[ topic ] = get_message( message_type )
        except ( ModuleNotFoundError, AttributeError, ValueError ):
            print( f"{uri.name}: skipping {topic} ({message_type} not importable: source the workspace that builds it)" )

    rows = { topic : [] for topic in classes }
    data = BagData( uri )
    origin = None
    while reader.has_next():
        topic, blob, bag_time_ns = reader.read_next()
        if topic not in classes:
            continue
        origin = bag_time_ns if origin is None else origin
        m = deserialize_message( blob, classes[ topic ] )
        if types[ topic ] == "nav_msgs/msg/Path":
            data.paths[ topic ] = np.array( [ [ p.pose.position.x, p.pose.position.y ] for p in m.poses ] ).reshape( -1, 2 )
            continue
        row = flatten( types[ topic ], m )
        if row is None:
            continue
        row[ "bag_time_ns" ] = bag_time_ns
        header_time_ns = get_header_time_ns( m )
        if header_time_ns is not None:
            row[ "header_time_ns" ] = header_time_ns
        rows[ topic ].append( row )

    for topic, topic_rows in rows.items():
        if topic_rows:
            frame = pd.DataFrame( topic_rows )
            frame[ "t" ] = ( frame[ "bag_time_ns" ] - origin ) * 1e-9
            data[ topic ] = frame
    return data


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser( description = "Summarise a bag: topics, message counts, duration." )
    parser.add_argument( "bags", nargs = "+", help = "bag folders (or names in analysis/data/)" )
    for bag in parser.parse_args().bags:
        data = read_bag( bag )
        print( f"{data.uri}" )
        for topic, frame in sorted( data.items() ):
            print( f"  {topic:<42} {len( frame ):>7} msgs  {frame[ 't' ].iloc[ -1 ]:7.1f} s" )
        for topic, path in sorted( data.paths.items() ):
            print( f"  {topic:<42} path, last message {len( path )} poses" )
