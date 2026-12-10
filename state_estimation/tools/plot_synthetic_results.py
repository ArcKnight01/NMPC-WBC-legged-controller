#!/usr/bin/env python3
"""
Created on Tue Dec 01 05:49:15 2026

Plot EKF results on synthetic trotting data (no ROS needed).

Usage: python3 tools/plot_synthetic_results.py [output.png]

@author: Andrew Schwebel
"""

import os
import sys

import matplotlib

matplotlib.use( "Agg" )
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )
sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), "..", "test" ) )

from state_estimation.synthetic_data import run_imu_dead_reckoning, run_synthetic_trot  # noqa: E402
from test_ekf_core import compute_attitude_errors, compute_metrics, run_filter_on_log  # noqa: E402


def run_plot( output_path : str = "ekf_synthetic_results.png" ) -> dict:
    """
    Run the EKF on 10 s of synthetic trotting data, plot it against the truth and IMU-only dead reckoning, and save the figure.

    Parameters
    ----------
    output_path : str
        Output image path.

    Returns
    -------
    dict[ str, float ]
        Metrics from test_ekf_core.compute_metrics: velocity_rmse (m/s), roll_pitch_max_err (rad), final_xy_err and
        final_z_err (m), final_yaw_err (rad).
    """


    # pseudo-code:
    # log = synthetic trot (10 s) ;  x_hat = EKF over the log ;  v_imu = IMU-only dead reckoning
    # e_att = attitude error of R_hat vs R ;  metrics = compute_metrics( log, x_hat )
    # panels: forward velocity, | v_hat - v | and | v_imu - v | (log scale), roll / pitch / yaw error, top-down path


    log                          = run_synthetic_trot( duration = 10.0 )
    est_pos, est_vel, est_rot, _ = run_filter_on_log( log )
    imu_vel                      = run_imu_dead_reckoning( log )
    att_err                      = compute_attitude_errors( est_rot, log.rotations )
    metrics                      = compute_metrics( log, est_pos, est_vel, est_rot )
    t                            = log.times


    fig, axes = plt.subplots( 2, 2, figsize = ( 12, 7.5 ) )
    ax        = axes[ 0, 0 ]
    ax.plot( t, log.velocities[ :, 0 ], "k", lw = 2, label = "true" )
    ax.plot( t, est_vel[ :, 0 ], "C0", lw = 1, label = "EKF" )
    ax.plot( t, imu_vel[ :, 0 ], "C3--", lw = 1, label = "IMU only" )
    ax.set( title = "Forward velocity (world x)", xlabel = "time (s)", ylabel = "m/s", ylim = ( -0.5, 1.5 ) )
    ax.legend()


    ax = axes[ 0, 1 ]
    ax.plot( t, np.linalg.norm( est_vel - log.velocities, axis = 1 ), "C0", lw = 1, label = "EKF" )
    ax.plot( t, np.linalg.norm( imu_vel - log.velocities, axis = 1 ), "C3--", lw = 1, label = "IMU only" )
    ax.set( title = "Velocity error magnitude", xlabel = "time (s)", ylabel = "m/s", yscale = "log" )
    ax.legend()


    ax = axes[ 1, 0 ]
    ax.plot( t, np.degrees( att_err[ :, 0 ] ), label = "roll" )
    ax.plot( t, np.degrees( att_err[ :, 1 ] ), label = "pitch" )
    ax.plot( t, np.degrees( att_err[ :, 2 ] ), label = "yaw" )
    ax.set( title = "Orientation error (starts with 3° roll, 2° pitch error)", xlabel = "time (s)", ylabel = "deg" )
    ax.legend()


    ax = axes[ 1, 1 ]
    ax.plot( log.positions[ :, 0 ], log.positions[ :, 1 ], "k", lw = 2, label = "true" )
    ax.plot( est_pos[ :, 0 ], est_pos[ :, 1 ], "C0", lw = 1, label = "EKF" )
    ax.set( title = "Top-down path", xlabel = "x (m)", ylabel = "y (m)" )
    ax.axis( "equal" )
    ax.legend()


    fig.suptitle(
        "Contact-aided EKF on a synthetic Go2 trot (10 s, 0.3 m/s, IMU biases + noise)\n"
        f"velocity RMSE {metrics['velocity_rmse']:.3f} m/s, max roll/pitch error "
        f"{np.degrees( metrics['roll_pitch_max_err'] ):.2f}° after 1 s, final xy drift {metrics['final_xy_err']:.3f} m"
    )
    fig.tight_layout()
    fig.savefig( output_path, dpi = 130 )


    return metrics


if __name__ == "__main__":
    print( run_plot( sys.argv[ 1 ] if len( sys.argv ) > 1 else "ekf_synthetic_results.png" ) )
