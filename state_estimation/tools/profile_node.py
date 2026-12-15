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
from collections.abc import Callable
from typing import Any

import numpy as np
import rclpy  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

import state_estimation.ekf_core as ekf  # noqa: E402
import state_estimation.state_estimation_node as sen  # noqa: E402
from replay_bag import DEFAULT_CONFIG, DEFAULT_URDF  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.dirname( __file__ ) )

#: Wall time spun before the measurement starts, s.
WARMUP_S = 5.0


def get_cpu_seconds() -> float:
    """
    Get the user + system CPU time of this process, s.

    Returns
    -------
    float
        t_user + t_system, s.
    """


    # pseudo-code:
    # t_cpu = t_user + t_system


    t = os.times()


    return t.user + t.system


def main() -> None:
    """
    Profile a StateEstimationNode in this process and write the timing statistics as JSON.

    Command line: <seconds> <imu_decimation> <out.json> [--receive-only].
    """


    # pseudo-code:
    # wrap ekf.apply_imu_prediction, ekf.update_state_with_kinematics and sen.compute_foot_positions_body with timers
    # start the node with the package config, the URDF, sim time and the given IMU decimation
    # wrap publish_odometry (count, latency = t_sim,now - t_imu stamp) and re-subscribe the IMU through a timed wrapper
    # spin WARMUP_S s ;  then measure for `seconds` s of wall time:  wall, sim and CPU time spent
    # per timer:  n, mean, p50, p95, max in ms ;  rates per sim second, real-time factor, CPU % of one core
    # write and print the result as JSON


    seconds, decimation, out_path = float( sys.argv[ 1 ] ), int( sys.argv[ 2 ] ), sys.argv[ 3 ]
    receive_only                  = "--receive-only" in sys.argv
    timings                       = { "callback" : [], "prediction" : [], "correction" : [], "kinematics" : [], "latency" : [] }
    counts                        = { "imu" : 0, "published" : 0 }
    measuring                     = { "on" : False }


    def build_timed_function( name : str, fn : Callable ) -> Callable:
        """
        Wrap a function so that each call's wall time is recorded while measuring.

        Parameters
        ----------
        name : str
            Key of timings that receives the durations.
        fn : Callable
            Function to wrap; its arguments and result pass through unchanged.

        Returns
        -------
        Callable
            The wrapper.
        """


        # pseudo-code:
        # wrapper( args ) = fn( args ), appending its duration to timings[ name ] while measuring


        def run_timed_function( *args : Any, **kwargs : Any ) -> Any:
            """
            Call the wrapped function and record its wall time while measuring.

            Parameters
            ----------
            *args, **kwargs : Any
                Passed to the wrapped function unchanged.

            Returns
            -------
            Any
                The wrapped function's result.
            """


            # pseudo-code:
            # t0 = now ;  result = fn( args ) ;  if measuring: timings[ name ] += now - t0


            t0     = time.perf_counter()
            result = fn( *args, **kwargs )
            if measuring[ "on" ]:
                timings[ name ].append( time.perf_counter() - t0 )


            return result


        return run_timed_function


    ekf.apply_imu_prediction         = build_timed_function( "prediction", ekf.apply_imu_prediction )
    ekf.update_state_with_kinematics = build_timed_function( "correction", ekf.update_state_with_kinematics )
    sen.compute_foot_positions_body  = build_timed_function( "kinematics", sen.compute_foot_positions_body )


    rclpy.init( args = [ "--ros-args", *[ argument for path in DEFAULT_CONFIG for argument in ( "--params-file", path ) ], "-p", f"urdf_path:={DEFAULT_URDF}",
                         "-p", "use_sim_time:=true", "-p", f"imu_decimation:={decimation}",
                         "-p", "publishers.odometry.topic_name:=/state_estimation/odom" ] )
    node                  = sen.StateEstimationNode()
    original_imu_callback = node.imu_callback
    original_publish      = node.publish_odometry


    def imu_callback( message : Imu ) -> None:
        """
        Pass an IMU message to the node's callback (unless receive-only) and record the callback time while measuring.

        Parameters
        ----------
        message : sensor_msgs.msg.Imu
            Incoming IMU message.
        """


        # pseudo-code:
        # t0 = now ;  if not receive-only: imu_callback( message )
        # if measuring:  timings[ callback ] += now - t0 ;  imu count += 1


        t0 = time.perf_counter()
        if not receive_only:
            original_imu_callback( message )
        if measuring[ "on" ]:
            timings[ "callback" ].append( time.perf_counter() - t0 )
            counts[ "imu" ] += 1


    def publish_timed_odometry( imu_msg : Imu, gyro : np.ndarray ) -> None:
        """
        Publish through the node's original method and record the count and latency while measuring.

        Parameters
        ----------
        imu_msg : sensor_msgs.msg.Imu
            IMU message the estimate belongs to.
        gyro : array_like, shape (3,)
            Angular velocity passed through to publish_odometry, rad/s.
        """


        # pseudo-code:
        # publish_odometry( imu_msg, gyro ) ;  if measuring:  published count += 1 ;  latency += t_sim,now - t_imu stamp


        original_publish( imu_msg, gyro )
        if measuring[ "on" ]:
            counts[ "published" ] += 1
            now = node.get_clock().now().nanoseconds * 1e-9
            timings[ "latency" ].append( now - sen.convert_stamp_to_seconds( imu_msg ) )


    node.publish_odometry = publish_timed_odometry


    # re-create the IMU subscription so it calls the wrapper (the original is bound at construction)
    for sub in list( node.subscriptions ):
        if sub.topic_name == node.get_parameter( "subscribers.imu.topic_name" ).value:
            node.destroy_subscription( sub )

    # depth 50: about 50 ms of the 1 kHz IMU stream may queue before the oldest message is dropped
    node.create_subscription( Imu, node.get_parameter( "subscribers.imu.topic_name" ).value, imu_callback, 50 )


    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node( node )
    t_start  = time.time()
    while time.time() - t_start < WARMUP_S:
        executor.spin_once( timeout_sec = 0.05 )
    sim0              = node.get_clock().now().nanoseconds * 1e-9
    cpu0, wall0       = get_cpu_seconds(), time.time()
    measuring[ "on" ] = True
    while time.time() - wall0 < seconds:
        executor.spin_once( timeout_sec = 0.05 )
    measuring[ "on" ] = False
    wall, cpu         = time.time() - wall0, get_cpu_seconds() - cpu0
    sim               = node.get_clock().now().nanoseconds * 1e-9 - sim0


    def compute_duration_statistics( values : list[ float ] ) -> dict[ str, int | float | None ]:
        """
        Summarize a list of durations in milliseconds.

        Parameters
        ----------
        values : list[ float ]
            Durations, s.

        Returns
        -------
        dict[ str, int | float | None ]
            n and the mean, median, 95th percentile and maximum, ms (None when there are no values).
        """


        # pseudo-code:
        # v = 1000 values ;  n, mean( v ), p50( v ), p95( v ), max( v )


        v = np.array( values ) * 1e3


        return { "n"       : int( len( v ) ),
                 "mean_ms" : float( v.mean() ) if len( v ) else None,
                 "p50_ms"  : float( np.percentile( v, 50 ) ) if len( v ) else None,
                 "p95_ms"  : float( np.percentile( v, 95 ) ) if len( v ) else None,
                 "max_ms"  : float( v.max() ) if len( v ) else None }


    result = { "imu_decimation"                 : decimation,
               "receive_only"                   : receive_only,
               "wall_s"                         : wall,
               "sim_s"                          : sim,
               "real_time_factor"               : sim / wall,
               "imu_delivered_per_sim_s"        : counts[ "imu" ] / sim,
               "odom_published_per_sim_s"       : counts[ "published" ] / sim,
               "imu_delivered_fraction_of_1kHz" : counts[ "imu" ] / ( sim * 1000.0 ),
               "cpu_percent_of_one_core"        : 100.0 * cpu / wall,
               **{ k : compute_duration_statistics( v ) for k, v in timings.items() } }


    with open( out_path, "w" ) as f:
        json.dump( result, f, indent = 2 )

    print( json.dumps( result, indent = 2 ) )


    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
