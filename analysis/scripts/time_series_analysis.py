#!/usr/bin/env python3
"""
Created on Sun Dec 13 2026

Time series of one goal or waypoint run: body velocities (true, estimated, commanded), the estimate's error against
ground truth, attitude and height, and foothold validity.

    python3 time_series_analysis.py <bag> [--output-dir ../figures/time_<bag>] [--show]

A bag is a folder in analysis/data/ (or a path), recorded with record_bag:=true. t is seconds from the bag's first message.

    true body velocity   from /ground_truth/odom positions: v = R( psi )^T dp / dt, forward ( + x ) and left ( + y ): EVALUATION ONLY
    estimated velocity   the estimate topic's twist (body frame), forward vx and left vy; yaw rate wz
    commanded            /cmd_vel vx, vy, wz
    estimate error       the estimate aligned to ground truth at the first common sample (position and heading), then
                         e = p_est - p_truth in the true body frame (forward, left) and psi_est - psi_truth
    shaking              the part above about 1 Hz: v - centred moving mean over a 1 s window, as a rolling standard
                         deviation over the same window
    footholds            fraction of the four planned footholds that are invalid or unknown, per /foothold_planner/foothold_plan
                         message (plotted as a rolling mean over 50 plans), and the highest swing apex of the four

Figures: velocity.png, estimate_error.png, attitude_height.png, footholds.png (dpi 150); time_stats.csv.
"""

import argparse
import pathlib

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from plotting import get_plot_subplots, plot_time_series, plot_time_series_comparison
from read_bags import ANALYSIS_ROOT, read_bag
from trajectory_analysis import get_estimate_topic


def get_body_velocity( x : np.ndarray, y : np.ndarray, yaw : np.ndarray, t : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the forward and left body velocity from world positions: [ v_f, v_l ] = R( psi )^T [ dx/dt, dy/dt ].

    Parameters
    ----------
    x, y : ndarray, shape (N,)
        World position, m.
    yaw : ndarray, shape (N,)
        Heading psi, rad.
    t : ndarray, shape (N,)
        Sample times, s, strictly increasing (np.gradient divides by their differences).

    Returns
    -------
    tuple of ndarray, shape (N,) each
        Forward ( + x ) and left ( + y ) body velocity, m/s.
    """


    vx, vy = np.gradient( x, t ), np.gradient( y, t )
    return np.cos( yaw ) * vx + np.sin( yaw ) * vy, -np.sin( yaw ) * vx + np.cos( yaw ) * vy


def get_rolling_shake( v : np.ndarray, t : np.ndarray, window_s : float = 1.0 ) -> np.ndarray:
    """
    Compute the rolling standard deviation of v minus its moving mean: the velocity content above about 1 / window_s.

    Parameters
    ----------
    v : ndarray, shape (N,)
        Velocity, m/s.
    t : ndarray, shape (N,)
        Sample times, s; the window length in samples is window_s over the median sample interval, at least 3.
    window_s : float
        Window of both the centred moving mean and the centred rolling standard deviation, s.

    Returns
    -------
    ndarray, shape (N,)
        Rolling standard deviation, m/s; NaN where a window holds a single sample.
    """


    n = max( 3, int( round( window_s / np.median( np.diff( t ) ) ) ) )
    series = pd.Series( v )
    return ( series - series.rolling( n, center = True, min_periods = 1 ).mean() ).rolling( n, center = True, min_periods = 1 ).std().to_numpy()


def get_aligned_error( truth : pd.DataFrame, estimate : pd.DataFrame ) -> pd.DataFrame:
    """
    Compute the estimate error in the true body frame after aligning the estimate's start pose to the truth's.

    The estimate is rotated and translated so that its pose at the first common time t0 equals the truth's there; each
    estimate sample is compared with the first truth sample at or after its time (the last one past the end).

    Parameters
    ----------
    truth, estimate : DataFrame
        Columns t (s), x, y (m) and yaw (rad); truth in the world frame, estimate in its odometry frame.

    Returns
    -------
    DataFrame
        One row per estimate sample: t (s), forward and left ( e = p_est - p_truth in the true body frame, m) and
        heading_deg ( psi_est - psi_truth wrapped to [ -180, 180 ], deg ).
    """


    t0 = max( truth[ "t" ].iloc[ 0 ], estimate[ "t" ].iloc[ 0 ] )
    g0 = truth.iloc[ ( truth[ "t" ] - t0 ).abs().argmin() ]
    s0 = estimate.iloc[ ( estimate[ "t" ] - t0 ).abs().argmin() ]
    d_psi = g0[ "yaw" ] - s0[ "yaw" ]
    ex, ey = estimate[ "x" ] - s0[ "x" ], estimate[ "y" ] - s0[ "y" ]
    sx = g0[ "x" ] + np.cos( d_psi ) * ex - np.sin( d_psi ) * ey
    sy = g0[ "y" ] + np.sin( d_psi ) * ex + np.cos( d_psi ) * ey
    i  = np.clip( np.searchsorted( truth[ "t" ].to_numpy(), estimate[ "t" ].to_numpy() ), 0, len( truth ) - 1 )
    gx, gy, gpsi = truth[ "x" ].to_numpy()[ i ], truth[ "y" ].to_numpy()[ i ], truth[ "yaw" ].to_numpy()[ i ]
    dx, dy = sx.to_numpy() - gx, sy.to_numpy() - gy
    heading = np.degrees( np.angle( np.exp( 1j * ( estimate[ "yaw" ].to_numpy() + d_psi - gpsi ) ) ) )
    return pd.DataFrame( { "t" : estimate[ "t" ].to_numpy(),
                           "forward" : np.cos( gpsi ) * dx + np.sin( gpsi ) * dy,
                           "left" : -np.sin( gpsi ) * dx + np.cos( gpsi ) * dy,
                           "heading_deg" : heading } )


def read_foothold_invalid_fraction( bag : pathlib.Path, t_first_ns : int ) -> pd.DataFrame | None:
    """
    Read the fraction of invalid or unknown footholds and the highest swing apex of each /foothold_planner/foothold_plan message.

    Parameters
    ----------
    bag : pathlib.Path
        Bag folder.
    t_first_ns : int
        Bag start time, ns since the epoch; t is measured from it with the recording stamp.

    Returns
    -------
    DataFrame or None
        Columns t (s), invalid_fraction (1; a foothold counts when not is_valid or is_unknown) and max_swing_apex
        (m); None when the bag has no such topic.
    """


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = str( bag ), storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    types = { t.name : t.type for t in reader.get_all_topics_and_types() }
    topic = "/foothold_planner/foothold_plan"
    if topic not in types:
        return None
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ topic ] ) )
    rows = []
    while reader.has_next():
        _, data, stamp = reader.read_next()
        m = deserialize_message( data, get_message( types[ topic ] ) )
        rows.append( ( ( stamp - t_first_ns ) * 1e-9, np.mean( [ ( not f.is_valid ) or f.is_unknown for f in m.footholds ] ),
                       max( f.swing_apex_height for f in m.footholds ) ) )
    return pd.DataFrame( rows, columns = [ "t", "invalid_fraction", "max_swing_apex" ] )


def main() -> None:
    """Plot the velocity, estimate error, attitude, height and foothold time series of one bag and write the run statistics."""


    parser = argparse.ArgumentParser( description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "bag", help = "bag folder (analysis/data/<name> or a path)" )
    parser.add_argument( "--output-dir", type = pathlib.Path, default = None, help = "default: analysis/figures/time_<bag>" )
    parser.add_argument( "--show", action = "store_true" )
    arguments = parser.parse_args()

    bag            = pathlib.Path( arguments.bag ).expanduser()
    estimate_topic = get_estimate_topic( bag )
    data           = read_bag( bag, topics = [ "/ground_truth/odom", estimate_topic, "/cmd_vel" ] )
    truth, estimate, command = data.get( "/ground_truth/odom" ), data.get( estimate_topic ), data.get( "/cmd_vel" )
    if truth is None or estimate is None:
        raise SystemExit( f"{bag.name}: needs /ground_truth/odom and {estimate_topic}" )
    truth    = truth.drop_duplicates( "t" ).reset_index( drop = True )
    estimate = estimate.drop_duplicates( "t" ).reset_index( drop = True )

    v_f, v_l = get_body_velocity( truth[ "x" ].to_numpy(), truth[ "y" ].to_numpy(), truth[ "yaw" ].to_numpy(), truth[ "t" ].to_numpy() )
    t_true, t_est = truth[ "t" ].to_numpy(), estimate[ "t" ].to_numpy()
    output = arguments.output_dir or ANALYSIS_ROOT / "figures" / f"time_{bag.name}"
    output.mkdir( parents = True, exist_ok = True )

    # velocity: forward, left, yaw rate, shaking
    figure, axes = get_plot_subplots( f"Body velocity: {bag.name}", number_rows = 4, figure_size = ( 14.0, 14.0 ), share_x_axis = True )
    plot_time_series_comparison( ( t_true, t_est ), ( v_f, estimate[ "vx" ].to_numpy() ), "forward velocity", "t", "v_f", "s", "m/s",
                                 ( "true", f"estimated ({estimate_topic})" ), axes = axes[ 0, 0 ], linewidth = 0.6, alpha = 0.7 )
    plot_time_series_comparison( ( t_true, t_est ), ( v_l, estimate[ "vy" ].to_numpy() ), "lateral velocity (+ left)", "t", "v_l", "s", "m/s",
                                 ( "true", "estimated" ), axes = axes[ 1, 0 ], linewidth = 0.6, alpha = 0.7 )
    plot_time_series_comparison( ( t_true, t_est ), ( truth[ "wz" ].to_numpy(), estimate[ "wz" ].to_numpy() ), "yaw rate", "t", "omega_z", "s", "rad/s",
                                 ( "true", "estimated" ), axes = axes[ 2, 0 ], linewidth = 0.6, alpha = 0.7 )
    if command is not None:
        for row, column in ( ( 0, "vx" ), ( 1, "vy" ), ( 2, "wz" ) ):
            plot_time_series( command[ "t" ].to_numpy(), command[ column ].to_numpy(), axes[ row, 0 ].get_title(), "t", axes[ row, 0 ].get_ylabel().split( " " )[ 0 ],
                              "s", axes[ row, 0 ].get_ylabel().split( "(" )[ -1 ].rstrip( ")" ), legend_label = "commanded (/cmd_vel)", axes = axes[ row, 0 ], color = "k", linewidth = 1.2 )
    for ax in axes[ :2, 0 ]:
        ax.set_ylim( -0.5, 0.8 )
    plot_time_series_comparison( ( t_true, t_true, t_est ), ( get_rolling_shake( v_f, t_true ), get_rolling_shake( v_l, t_true ), get_rolling_shake( estimate[ "vy" ].to_numpy(), t_est ) ),
                                 "shaking: velocity above about 1 Hz, 1 s rolling std", "t", "std", "s", "m/s",
                                 ( "true forward", "true lateral", "estimated lateral" ), axes = axes[ 3, 0 ] )
    figure.savefig( output / "velocity.png", dpi = 150 )

    # estimate error
    error = get_aligned_error( truth, estimate )
    figure, axes = get_plot_subplots( f"Estimate error against ground truth (aligned at the start): {bag.name}", number_rows = 2,
                                      figure_size = ( 14.0, 9.0 ), share_x_axis = True )
    plot_time_series_comparison( ( error[ "t" ], error[ "t" ], error[ "t" ] ), ( np.hypot( error[ "forward" ], error[ "left" ] ), error[ "forward" ], error[ "left" ] ),
                                 "position error, true body frame", "t", "e", "s", "m", ( "|e|", "forward", "left (+ estimate left of truth)" ), axes = axes[ 0, 0 ] )
    plot_time_series( error[ "t" ].to_numpy(), error[ "heading_deg" ].to_numpy(), "heading error psi_est - psi_true", "t", "e_psi", "s", "deg",
                      axes = axes[ 1, 0 ], color = "k", linewidth = 0.8 )
    figure.savefig( output / "estimate_error.png", dpi = 150 )

    # attitude and height
    figure, axes = get_plot_subplots( f"Attitude and height: {bag.name}", number_rows = 2, figure_size = ( 14.0, 9.0 ), share_x_axis = True )
    plot_time_series_comparison( ( t_true, t_true, t_est, t_est ), ( np.degrees( truth[ "roll" ] ), np.degrees( truth[ "pitch" ] ),
                                 np.degrees( estimate[ "roll" ] ), np.degrees( estimate[ "pitch" ] ) ), "roll and pitch", "t", "angle", "s", "deg",
                                 ( "true roll", "true pitch", "estimated roll", "estimated pitch" ), axes = axes[ 0, 0 ], linewidth = 0.7 )
    plot_time_series_comparison( ( t_true, t_est ), ( truth[ "z" ].to_numpy(), estimate[ "z" ].to_numpy() ), "base height", "t", "z", "s", "m",
                                 ( "true (world)", "estimated (odom)" ), axes = axes[ 1, 0 ] )
    figure.savefig( output / "attitude_height.png", dpi = 150 )

    # footholds
    first_ns  = yaml.safe_load( ( bag / "metadata.yaml" ).read_text() )[ "rosbag2_bagfile_information" ][ "starting_time" ][ "nanoseconds_since_epoch" ]
    footholds = read_foothold_invalid_fraction( bag, first_ns )
    if footholds is not None and len( footholds ):
        figure, axes = get_plot_subplots( f"Footholds: {bag.name}", number_rows = 2, figure_size = ( 14.0, 8.0 ), share_x_axis = True )
        plot_time_series( footholds[ "t" ].to_numpy(), footholds[ "invalid_fraction" ].rolling( 50, min_periods = 1 ).mean().to_numpy(),
                          "invalid or unknown footholds (rolling mean over 50 plans)", "t", "fraction", "s", "-", axes = axes[ 0, 0 ] )
        plot_time_series( footholds[ "t" ].to_numpy(), footholds[ "max_swing_apex" ].to_numpy(), "highest swing apex of the four legs", "t", "h_apex", "s", "m",
                          axes = axes[ 1, 0 ], linewidth = 0.6 )
        figure.savefig( output / "footholds.png", dpi = 150 )

    stats = { "bag" : bag.name, "duration_s" : float( t_true[ -1 ] - t_true[ 0 ] ),
              "error_max_m" : float( np.hypot( error[ "forward" ], error[ "left" ] ).max() ),
              "error_final_m" : float( np.hypot( error[ "forward" ], error[ "left" ] ).iloc[ -1 ] ),
              "heading_error_max_abs_deg" : float( error[ "heading_deg" ].abs().max() ),
              "shake_true_forward_median" : float( np.nanmedian( get_rolling_shake( v_f, t_true ) ) ),
              "shake_true_lateral_median" : float( np.nanmedian( get_rolling_shake( v_l, t_true ) ) ),
              "command_forward_mean" : float( command[ "vx" ].mean() ) if command is not None else np.nan,
              "footholds_invalid_fraction" : float( footholds[ "invalid_fraction" ].mean() ) if footholds is not None else np.nan }
    pd.DataFrame( [ stats ] ).to_csv( output / "time_stats.csv", index = False )
    print( pd.Series( stats ).to_string() )
    print( f"figures: {output}" )
    if arguments.show:
        plt.show()


if __name__ == "__main__":
    main()
