#!/usr/bin/env python3
"""
Created on Tue Dec 01 16:01:32 2026

Profile the state estimation node live (Task D). Needs a running simulation
with the foot-force bridge, and *no other* state_estimation node.

Usage: python3 tools/profile_node.py <seconds> <imu_decimation> <out.json> [--receive-only]

Runs the unmodified StateEstimationNode class in this process with the
package config, and wraps (without changing behavior) the filter's
prediction and correction steps and the forward kinematics with timers.
Measures, over `seconds` of wall time after a 5 s warm-up:
* IMU messages delivered to the callback per second (vs the 1 kHz stream);
* odometry published per second;
* wall time per IMU callback, per prediction, per correction, per FK call;
* latency from IMU stamp to publish (sim clock), and process CPU (% of one core).
--receive-only replaces the filter with a no-op, to measure what rclpy can deliver.

@author: Andrew Schwebel
"""

from __future__ import annotations

import json
import os
import sys
import time

import numpy as np
import rclpy  # noqa: E402
import state_estimation.ekf_core as ekf  # noqa: E402
import state_estimation.state_estimation_node as sen  # noqa: E402
from replay_bag import DEFAULT_CONFIG, DEFAULT_URDF  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

WARMUP_S = 5.0


def get_cpu_seconds() -> float:
    """User + system CPU time of this process, s."""


    t = os.times()


    return t.user + t.system


def main() -> None:


    seconds, decimation, out_path = float( sys.argv[ 1 ] ), int( sys.argv[ 2 ] ), sys.argv[ 3 ]
    receive_only = "--receive-only" in sys.argv
    timings = { "callback" : [], "prediction" : [], "correction" : [], "kinematics" : [], "latency" : [] }
    counts = { "imu" : 0, "published" : 0 }
    measuring = { "on" : False }

    def timed( name, fn ):
        def wrapper( *args, **kwargs ):
            t0 = time.perf_counter()
            result = fn( *args, **kwargs )
            if measuring[ "on" ]:
                timings[ name ].append( time.perf_counter() - t0 )


            return result


        return wrapper

    ekf.apply_imu_prediction = timed( "prediction", ekf.apply_imu_prediction )
    ekf.update_state_with_kinematics = timed( "correction", ekf.update_state_with_kinematics )
    sen.compute_foot_positions_body = timed( "kinematics", sen.compute_foot_positions_body )

    rclpy.init( args = [ "--ros-args", "--params-file", DEFAULT_CONFIG, "-p", f"urdf_path:={DEFAULT_URDF}",
                     "-p", "use_sim_time:=true", "-p", f"imu_decimation:={decimation}",
                     "-p", "output_topic:=/state_estimation/odom" ] )
    node = sen.StateEstimationNode()
    original_on_imu = node.imu_callback
    original_publish = node.publish_odometry

    def on_imu( msg ):
        t0 = time.perf_counter()
        if not receive_only:
            original_on_imu( msg )
        if measuring[ "on" ]:
            timings[ "callback" ].append( time.perf_counter() - t0 )
            counts[ "imu" ] += 1

    def publish( imu_msg, gyro ):
        original_publish( imu_msg, gyro )
        if measuring[ "on" ]:
            counts[ "published" ] += 1
            now = node.get_clock().now().nanoseconds * 1e-9
            timings[ "latency" ].append( now - sen.convert_stamp_to_seconds( imu_msg ) )

    node.publish_odometry = publish
    # re-create the IMU subscription so it calls the wrapper (the original is bound at construction)
    for sub in list( node.subscriptions ):
        if sub.topic_name == node.get_parameter( "imu_topic" ).value:
            node.destroy_subscription( sub )

    node.create_subscription( Imu, node.get_parameter( "imu_topic" ).value, on_imu, 50 )

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node( node )
    t_start = time.time()
    while time.time() - t_start < WARMUP_S:
        executor.spin_once( timeout_sec = 0.05 )
    sim0 = node.get_clock().now().nanoseconds * 1e-9
    cpu0, wall0 = get_cpu_seconds(), time.time()
    measuring[ "on" ] = True
    while time.time() - wall0 < seconds:
        executor.spin_once( timeout_sec = 0.05 )
    measuring[ "on" ] = False
    wall, cpu = time.time() - wall0, get_cpu_seconds() - cpu0
    sim = node.get_clock().now().nanoseconds * 1e-9 - sim0

    def stats( values ):
        v = np.array( values ) * 1e3


        return { "n" : int( len( v ) ), "mean_ms" : float( v.mean() ) if len( v ) else None,
                "p50_ms" : float( np.percentile( v, 50 ) ) if len( v ) else None,
                "p95_ms" : float( np.percentile( v, 95 ) ) if len( v ) else None,
                "max_ms" : float( v.max() ) if len( v ) else None }

    result = {
        "imu_decimation" : decimation, "receive_only" : receive_only, "wall_s" : wall, "sim_s" : sim,
        "real_time_factor" : sim / wall,
        "imu_delivered_per_sim_s" : counts[ "imu" ] / sim, "odom_published_per_sim_s" : counts[ "published" ] / sim,
        "imu_delivered_fraction_of_1kHz" : counts[ "imu" ] / ( sim * 1000.0 ),
        "cpu_percent_of_one_core" : 100.0 * cpu / wall,
        **{ k : stats( v ) for k, v in timings.items() },
    }
    with open( out_path, "w" ) as f:
        json.dump( result, f, indent = 2 )
    print( json.dumps( result, indent = 2 ) )
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
