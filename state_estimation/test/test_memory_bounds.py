"""
Verify that the state estimation node's memory stays bounded.

Two mechanisms grew the node's resident memory (docs/memory_leak_code_review.md):

1. The joint-state history of ``joint_state_matching: at_or_before`` is trimmed by the newest source stamp; with
   repeated or frozen stamps the cutoff stops advancing. The count cap ``JOINT_STATE_HISTORY_CAPACITY`` bounds it.
   Checked without ROS running, on the callback itself.
2. The rclpy ``EventsExecutor`` queues one event per arriving message; while the callbacks fall behind, the queue
   grows without bound (42-57 MB/min in simulation, 2026-12-08). The default ``executor: single_threaded`` takes at
   most the newest sample per topic from DDS. Checked on the real node in a subprocess, flooded with foot forces.
"""

import os
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
from sensor_msgs.msg import JointState

from state_estimation.state_estimation_node import JOINT_STATE_HISTORY_CAPACITY, JOINT_STATE_HISTORY_SPAN, StateEstimationNode


#: Go2 joint names published by the joint-state stub.
JOINT_NAMES       = [ f"{leg}_{joint}_joint" for leg in ( "FL", "FR", "RL", "RR" ) for joint in ( "hip", "thigh", "calf" ) ]

#: ROS_DOMAIN_ID of the flood test, away from a running simulation (0).
FLOOD_DOMAIN_ID   = "91"

#: Foot force topics flooded by the test.
FLOOD_TOPICS      = [ f"/memory_bounds_test/foot_force_{name}" for name in ( "FL", "FR", "RL", "RR" ) ]

#: Flood time before the first memory reading (allocator and DDS warm-up), s.
FLOOD_WARMUP_S    = 3.0

#: Time between the two memory readings, s.
FLOOD_MEASURE_S   = 8.0

#: Largest resident-memory growth allowed over FLOOD_MEASURE_S for the bounded executor, MB.
MAX_GROWTH_MB     = 10.0


def make_joint_state_message( stamp : float ) -> JointState:
    """
    Make a joint state message with the given header stamp.

    Parameters
    ----------
    stamp : float
        Header stamp, s.

    Returns
    -------
    JointState
        Twelve Go2 joints at a standing pose, zero rates.
    """


    message = JointState( name = JOINT_NAMES, position = [ 0.0, 0.8, -1.5 ] * 4, velocity = [ 0.0 ] * 12 )
    message.header.stamp.sec     = int( stamp )
    message.header.stamp.nanosec = int( round( ( stamp - int( stamp ) ) * 1e9 ) )
    return message


def make_history_node() -> SimpleNamespace:
    """Make the node fields joint_states_callback reads and writes, with at_or_before matching."""
    return SimpleNamespace( _StateEstimationNode__is_joint_state_matched = True,
                            _StateEstimationNode__joint_state_history    = [],
                            _StateEstimationNode__joint_positions        = None,
                            _StateEstimationNode__joint_velocities       = {} )


def test_joint_state_history_is_bounded_when_stamps_freeze() -> None:
    """A frozen source stamp stops the span trim; the count cap still bounds the history."""
    node = make_history_node()
    for _ in range( 4 * JOINT_STATE_HISTORY_CAPACITY ):
        StateEstimationNode.joint_states_callback( node, make_joint_state_message( 10.0 ) )
    history = node._StateEstimationNode__joint_state_history
    assert len( history ) == JOINT_STATE_HISTORY_CAPACITY
    assert all( entry[ 0 ] == 10.0 for entry in history )


def test_joint_state_history_span_trim_is_unchanged_for_advancing_stamps() -> None:
    """With 1 kHz stamps the span trim alone sets the length, as before the cap."""
    node   = make_history_node()
    period = 0.001
    for k in range( 2000 ):
        StateEstimationNode.joint_states_callback( node, make_joint_state_message( 10.0 + k * period ) )
    history = node._StateEstimationNode__joint_state_history
    stamps  = np.array( [ entry[ 0 ] for entry in history ] )
    assert len( history ) < JOINT_STATE_HISTORY_CAPACITY

    # the trim keeps one entry at or before the cutoff, so the span is covered: stamps[ 1 ] >= cutoff > stamps[ 0 ]
    cutoff = stamps[ -1 ] - JOINT_STATE_HISTORY_SPAN
    assert stamps[ 0 ] < cutoff <= stamps[ 1 ]
    assert np.all( np.diff( stamps ) > 0.0 )


def get_urdf_path() -> str:
    """Get the installed Go2 URDF, or skip the test if go2_description is not sourced."""
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    except ImportError:
        pytest.skip( "ament_index_python is not available" )
    try:
        return os.path.join( get_package_share_directory( "go2_description" ), "urdf", "robot.urdf" )
    except PackageNotFoundError:
        pytest.skip( "go2_description is not installed" )


def get_resident_memory_mb( pid : int ) -> float:
    """
    Read a process's resident memory.

    Parameters
    ----------
    pid : int
        Process ID.

    Returns
    -------
    float
        VmRSS, MB.
    """


    with open( f"/proc/{pid}/status" ) as status:
        for line in status:
            if line.startswith( "VmRSS:" ):
                return float( line.split()[ 1 ] ) / 1024.0
    raise RuntimeError( f"no VmRSS for process {pid}" )


def measure_flood_growth( executor : str ) -> float:
    """
    Start the node with the given executor, flood its foot-force topics, and measure its memory growth.

    Parameters
    ----------
    executor : str
        Value of the node's executor parameter, single_threaded or events.

    Returns
    -------
    float
        Resident memory growth over FLOOD_MEASURE_S after FLOOD_WARMUP_S of flood, MB.
    """


    # pseudo-code:
    # start the node ( its main(), as installed ) in a subprocess on FLOOD_DOMAIN_ID with the flood topics
    # publish WrenchStamped on the four topics as fast as possible from a thread, once the node has subscribed
    # growth = rss( after FLOOD_WARMUP_S + FLOOD_MEASURE_S ) - rss( after FLOOD_WARMUP_S )


    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


    environment = dict( os.environ, ROS_DOMAIN_ID = FLOOD_DOMAIN_ID, PYTHONPATH = os.pathsep.join( sys.path ) )
    arguments   = [ sys.executable, "-c", "from state_estimation.state_estimation_node import main; main()", "--ros-args",
                    "-p", f"urdf_path:={get_urdf_path()}", "-p", f"executor:={executor}",
                    "-p", "foot_force_topics:=[" + ",".join( f"'{topic}'" for topic in FLOOD_TOPICS ) + "]",
                    "-p", "subscribers.imu.topic_name:=/memory_bounds_test/imu", "-p", "subscribers.joint_states.topic_name:=/memory_bounds_test/joint_states",
                    "-p", "publishers.odometry.topic_name:=/memory_bounds_test/odom" ]
    node_process = subprocess.Popen( arguments, env = environment, stdout = subprocess.DEVNULL, stderr = subprocess.DEVNULL )


    os.environ[ "ROS_DOMAIN_ID" ] = FLOOD_DOMAIN_ID
    context = rclpy.Context()
    rclpy.init( context = context )
    is_flooding = threading.Event()
    try:
        publisher_node = rclpy.create_node( "memory_bounds_flood", context = context )
        qos            = QoSProfile( reliability = ReliabilityPolicy.BEST_EFFORT, history = HistoryPolicy.KEEP_LAST, depth = 1 )
        publishers     = [ publisher_node.create_publisher( WrenchStamped, topic, qos ) for topic in FLOOD_TOPICS ]
        deadline       = time.monotonic() + 30.0
        while any( publisher.get_subscription_count() == 0 for publisher in publishers ):
            if time.monotonic() > deadline or node_process.poll() is not None:
                pytest.fail( "the state estimation node did not subscribe to the flood topics" )
            time.sleep( 0.1 )


        def flood() -> None:
            """Publish one force message on every flood topic per step until is_flooding is cleared."""
            message = WrenchStamped()
            message.wrench.force.z = 60.0
            step = 0
            while is_flooding.is_set():
                step += 1
                message.header.stamp.sec     = 1 + step // 1000
                message.header.stamp.nanosec = ( step % 1000 ) * 1000000
                for publisher in publishers:
                    publisher.publish( message )


        is_flooding.set()
        flooder = threading.Thread( target = flood, daemon = True )
        flooder.start()
        time.sleep( FLOOD_WARMUP_S )
        memory_start = get_resident_memory_mb( node_process.pid )
        time.sleep( FLOOD_MEASURE_S )
        memory_end   = get_resident_memory_mb( node_process.pid )
        is_flooding.clear()
        flooder.join()
        return memory_end - memory_start
    finally:
        is_flooding.clear()
        node_process.terminate()
        node_process.wait( timeout = 10 )
        rclpy.try_shutdown( context = context )


def test_default_executor_memory_is_bounded_under_flood() -> None:
    """The default single_threaded executor keeps the node's memory flat while it cannot keep up."""
    growth = measure_flood_growth( "single_threaded" )
    assert growth < MAX_GROWTH_MB, f"resident memory grew {growth:.1f} MB in {FLOOD_MEASURE_S} s of flood"


def test_events_executor_backlog_grows_under_flood() -> None:
    """The flood is heavy enough to show the EventsExecutor's unbounded queue (documents the mechanism the fix avoids)."""
    growth = measure_flood_growth( "events" )
    assert growth > MAX_GROWTH_MB, f"resident memory grew only {growth:.1f} MB: the flood did not overload the node"
