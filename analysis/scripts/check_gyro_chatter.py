#!/usr/bin/env python3
"""
Created on Wed Dec  9 2026

Regression check for simulated gyro chatter: fail a bag whose IMU gyro carries a large tone near the 1 kHz sampling
rate (sign flips every 1 to 2 ms) while the robot stands (heading drift review, state_estimation/docs/heading_drift_review_2026-12-09.md, Section 3.1).

    python3 check_gyro_chatter.py <bag> [<bag> ...] [--threshold 0.05] [--window 5.0] [--standing-speed 0.05] [--halfwidth 0.005]

Per bag, with the IMU samples of /imu_sensor_broadcaster/imu kept once per stamp (duplicate stamps dropped):

    local mean       wbar_k = mean of the samples w_i with | t_i - t_k | <= --halfwidth ( s, default 5 ms ), rad/s
    residual         e_k = w_k - wbar_k: the content above about 100 Hz, which the 2 to 4 Hz gait does not reach
    window statistic m_c,j = rms of e_k over window j ( length --window, s ) for gyro channel c in x, y, z
    standing window  the median ground-truth speed | v_xy | ( /ground_truth/odom twist, body x and y, EVALUATION ONLY ) over the
                     window is below --standing-speed ( m/s ): standing or stepping in place; without ground truth every
                     window counts
    verdict          FAIL if m_c,j > --threshold ( rad/s ) for any channel c and standing window j

A white-noise gyro with standard deviation sigma gives m ~ sigma ( 1 - 1/n )^(1/2) with n ~ 11 samples in the local
mean, so the legacy Gazebo noise ( 2e-4 rad/s ) and the VN-100 noise ( 3.3e-3 to 4.5e-3 rad/s ) both pass; the chatter of
2026-12-09 ( amplitude 0.5 to 2.0 rad/s, alternating every sample at 500 Hz or every second sample at 250 Hz ) fails.
A median of 1 ms jumps would miss the 250 Hz form, whose every second jump is zero. Exit status 1 when any bag fails.

@author: Aidan Carrier
"""

import argparse
import pathlib
import sys

import numpy as np

from read_bags import read_bag


#: IMU topic whose gyro samples are checked for chatter.
IMU_TOPIC            = "/imu_sensor_broadcaster/imu"

#: Ground-truth odometry topic, used only to select standing windows (evaluation only).
TRUTH_TOPIC          = "/ground_truth/odom"

#: Default half width of the local mean (--halfwidth), s.
DEFAULT_HALFWIDTH    = 5e-3     # s: half width of the local mean ( 11 samples at 1 kHz )

#: Default largest accepted window rms of the high-frequency residual (--threshold), rad/s.
DEFAULT_THRESHOLD    = 0.05     # rad/s

#: Default window length (--window), s.
DEFAULT_WINDOW       = 5.0      # s

#: Default limit on the median horizontal ground-truth speed of a standing window (--standing-speed), m/s.
DEFAULT_STANDING_SPEED = 0.05   # m/s


def compute_gyro_high_frequency_residual( times : np.ndarray, rates : np.ndarray, halfwidth : float ) -> np.ndarray:
    """
    Compute e_k = w_k - wbar_k, the gyro rate minus its local mean over | t_i - t_k | <= halfwidth.

    Parameters
    ----------
    times : array_like, shape (n,)
        Sample stamps, s, strictly increasing.
    rates : array_like, shape (n,)
        Angular rate of one channel, rad/s.
    halfwidth : float
        Half width of the local mean, s.

    Returns
    -------
    ndarray, shape (n,)
        e_k, rad/s.
    """


    # pseudo-code:
    # wbar_k = mean { w_i : | t_i - t_k | <= halfwidth }   ( cumulative sums over the sorted stamps )
    # e_k    = w_k - wbar_k


    times      = np.asarray( times, dtype = float )
    rates      = np.asarray( rates, dtype = float )
    first      = np.searchsorted( times, times - halfwidth, side = "left" )
    last       = np.searchsorted( times, times + halfwidth, side = "right" )
    cumulative = np.r_[ 0.0, np.cumsum( rates ) ]
    local_mean = ( cumulative[ last ] - cumulative[ first ] ) / ( last - first )


    return rates - local_mean


def compute_window_rms( times : np.ndarray, values : np.ndarray, start : float, window : float, count : int ) -> np.ndarray:
    """
    Compute the root mean square of the values in each window [ start + j window, start + ( j + 1 ) window ).

    Parameters
    ----------
    times : array_like, shape (n,)
        Stamps of the values, s.
    values : array_like, shape (n,)
        Values, any unit.
    start : float
        Start of the first window, s.
    window : float
        Window length, s.
    count : int
        Number of windows.

    Returns
    -------
    ndarray, shape (count,)
        m_j, nan for a window without values.
    """


    # pseudo-code:
    # j_k = floor( ( t_k - start ) / window ) ; m_j = sqrt( mean { values_k^2 : j_k = j } )


    indices = np.floor( ( np.asarray( times ) - start ) / window ).astype( int )


    return np.array( [ np.sqrt( np.mean( np.square( values[ indices == j ] ) ) ) if np.any( indices == j ) else np.nan for j in range( count ) ] )


def is_window_standing( times : np.ndarray, speeds : np.ndarray, start : float, window : float, count : int, speed_max : float ) -> np.ndarray:
    """
    Decide for each window whether the robot stands or steps in place: the median speed in it is below speed_max.

    Parameters
    ----------
    times : array_like, shape (n,)
        Stamps of the speed samples, s.
    speeds : array_like, shape (n,)
        | v_xy |, m/s.
    start, window : float
        As compute_window_rms, s.
    count : int
        Number of windows.
    speed_max : float
        Standing speed limit, m/s.

    Returns
    -------
    ndarray of bool, shape (count,)
        True for a window with samples whose median is below speed_max.
    """


    # pseudo-code:
    # standing_j = window j has speed samples and median { | v_xy |_k : j_k = j } < speed_max


    indices = np.floor( ( np.asarray( times ) - start ) / window ).astype( int )


    return np.array( [ bool( np.any( indices == j ) ) and bool( np.median( speeds[ indices == j ] ) < speed_max ) for j in range( count ) ] )


def check_bag( bag : str, threshold : float, window : float, standing_speed : float, halfwidth : float ) -> bool:
    """
    Run the chatter check on one bag, print one line per channel, and return True when it passes.

    Parameters
    ----------
    bag : str
        Bag folder.
    threshold : float
        Largest accepted window rms of the high-frequency residual, rad/s.
    window : float
        Window length, s.
    standing_speed : float
        Standing speed limit, m/s.
    halfwidth : float
        Half width of the local mean, s.

    Returns
    -------
    bool
        True when no standing window exceeds the threshold on any channel.
    """


    # pseudo-code:
    # imu = IMU samples, once per stamp ; windows over [ t_0, t_end ]
    # standing = is_window_standing( ground truth | v | ) if ground truth is recorded, else all windows
    # for each channel: e = compute_gyro_high_frequency_residual ; m = compute_window_rms ; fail if any m_j > threshold with standing_j


    data  = read_bag( bag, topics = [ IMU_TOPIC, TRUTH_TOPIC ] )
    imu   = data[ IMU_TOPIC ]
    times = imu[ "header_time_ns" ].to_numpy() * 1e-9
    kept  = np.r_[ True, np.diff( times ) > 0 ]
    imu, times = imu[ kept ], times[ kept ]
    start = times[ 0 ]
    count = int( np.ceil( ( times[ -1 ] - start ) / window ) )


    truth = data.get( TRUTH_TOPIC )
    if truth is not None and len( truth ):
        speeds   = np.linalg.norm( truth[ [ "vx", "vy" ] ].to_numpy(), axis = 1 )
        standing = is_window_standing( truth[ "header_time_ns" ].to_numpy() * 1e-9, speeds, start, window, count, standing_speed )
    else:
        standing = np.ones( count, dtype = bool )


    passed = True
    print( f"{pathlib.Path( bag ).name}: {int( standing.sum() )}/{count} standing windows of {window:g} s" )
    for channel in ( "wx", "wy", "wz" ):
        residual = compute_gyro_high_frequency_residual( times, imu[ channel ].to_numpy(), halfwidth )
        rms      = compute_window_rms( times, residual, start, window, count )
        worst    = np.nanmax( np.where( standing, rms, np.nan ) ) if np.any( standing & np.isfinite( rms ) ) else np.nan
        failed   = bool( np.isfinite( worst ) and worst > threshold )
        passed   = passed and not failed
        print( f"  {channel}: largest standing-window high-frequency rms {worst:.4f} rad/s -> {'FAIL' if failed else 'pass'}" )


    return passed


def main() -> None:
    """Check every bag given on the command line and exit with status 1 when any bag fails."""


    parser = argparse.ArgumentParser( description = __doc__.split( "\n\n" )[ 1 ] )
    parser.add_argument( "bags", nargs = "+" )
    parser.add_argument( "--threshold", type = float, default = DEFAULT_THRESHOLD )
    parser.add_argument( "--window", type = float, default = DEFAULT_WINDOW )
    parser.add_argument( "--standing-speed", type = float, default = DEFAULT_STANDING_SPEED )
    parser.add_argument( "--halfwidth", type = float, default = DEFAULT_HALFWIDTH )
    args = parser.parse_args()
    results = [ check_bag( bag, args.threshold, args.window, args.standing_speed, args.halfwidth ) for bag in args.bags ]
    sys.exit( 0 if all( results ) else 1 )


if __name__ == "__main__":
    main()
