"""
Created on Tue Dec 01 11:41:39 2026

Estimation error versus ground truth.

ROS-independent. Inputs are time-stamped pose/twist arrays for the estimate
and the ground truth (e.g. from ``bag_reader.load_run_log``).

Alignment
---------
The estimator's ``odom`` frame starts under the base at filter
initialization, and x, y and yaw are unobservable, so the estimate is aligned
to the truth once, at the start of the evaluation window t_a, with a
translation and a yaw rotation only (roll and pitch are observable and are
not aligned):

    dpsi = yaw_gt(t_a) - yaw_est(t_a)
    p'(t) = Rz(dpsi) (p(t) - p(t_a)) + p_gt(t_a)
    R'(t) = Rz(dpsi) R(t)

Everything after t_a is then genuine drift.

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from state_estimation.ekf_core import compute_rotation_from_quaternion
from state_estimation.synthetic_data import compute_rotation_from_euler_zyx
from typing_extensions import deprecated


#: Path-length sampling period, about one gait cycle (0.45 s), so lateral sway does not inflate the length, s.
PATH_SAMPLE_PERIOD   = 0.5

#: Ground-truth distance below which distance percentages are not meaningful, m.
MIN_DISTANCE         = 0.2

#: Ground-truth mean speed below which speed percentages are not meaningful, m/s.
MIN_SPEED            = 0.05

#: Ground-truth speed below which samples are left out of the projected speed, m/s.
MOVING_SPEED         = 0.02

#: Time tolerance when building the path-length grid, s.
ENDPOINT_TOLERANCE   = 1e-9


@dataclass( frozen = True )
class Trajectory:
    """Poses and body-frame twist on a common time base.

    Attributes
    ----------
    times : np.ndarray
        (N,), s.
    positions : np.ndarray
        World/odom-frame positions, (N, 3).
    rotations : np.ndarray
        R_world_base, (N, 3, 3).
    velocity_body : np.ndarray
        Linear velocity in the base frame, (N, 3).
    """

    #: Sample times, s, shape (N,).
    times         : np.ndarray

    #: Base positions, m, world/odom frame, shape (N, 3).
    positions     : np.ndarray

    #: Base orientations R_world_base, shape (N, 3, 3).
    rotations     : np.ndarray

    #: Linear velocity, m/s, base frame, shape (N, 3).
    velocity_body : np.ndarray


@dataclass( frozen = True )
class ErrorSeries:
    """Per-sample errors on the ground-truth time base.

    Attributes
    ----------
    times : np.ndarray
        (N,), s, relative to the window start.
    position_error : np.ndarray
        p_est - p_gt, world frame, (N, 3).
    velocity_error_body : np.ndarray
        v_est - v_gt, each in its own base frame, (N, 3).
    euler_error : np.ndarray
        (roll, pitch, yaw)_est - (roll, pitch, yaw)_gt, wrapped, rad, (N, 3).
    truth, estimate : Trajectory
        The aligned, time-matched trajectories that produced the errors.
    """

    #: Sample times relative to the window start, s, shape (N,).
    times               : np.ndarray

    #: Position error p_est - p_gt, m, world frame, shape (N, 3).
    position_error      : np.ndarray

    #: Velocity error v_est - v_gt, each in its own base frame, m/s, shape (N, 3).
    velocity_error_body : np.ndarray

    #: Wrapped (roll, pitch, yaw) error, estimate minus truth, rad, shape (N, 3).
    euler_error         : np.ndarray

    #: Aligned, time-matched ground-truth trajectory that produced the errors.
    truth               : Trajectory

    #: Aligned, time-matched estimated trajectory that produced the errors.
    estimate            : Trajectory


def build_trajectory( times : np.ndarray, positions : np.ndarray, quaternions_wxyz : np.ndarray, velocity_body : np.ndarray ) -> Trajectory:
    """
    Build a Trajectory from odometry-style arrays.

    Parameters
    ----------
    times : array_like, shape (N,)
        Stamps, s.
    positions : array_like, shape (N, 3)
        Positions.
    quaternions_wxyz : array_like, shape (N, 4)
        Orientations (w, x, y, z).
    velocity_body : array_like, shape (N, 3)
        Linear velocity, base frame.

    Returns
    -------
    Trajectory
        With rotation matrices.
    """


    # pseudo-code:
    # R_k = R( q_k ) for each quaternion ; trajectory = ( t, p, R, v_b )


    rotations = np.array( [ compute_rotation_from_quaternion( q ) for q in quaternions_wxyz ] )


    return Trajectory( np.asarray( times, float ), np.asarray( positions, float ), rotations, np.asarray( velocity_body, float ) )


def compute_euler_zyx( rotation : np.ndarray ) -> np.ndarray:
    """
    Compute (roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll).

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (3,)
        (roll, pitch, yaw), rad.
    """


    # pseudo-code:
    # roll = atan2(R21, R22) ; pitch = -asin(R20) ; yaw = atan2(R10, R00)


    return np.array( [ np.arctan2( rotation[ 2, 1 ], rotation[ 2, 2 ] ),
                       -np.arcsin( np.clip( rotation[ 2, 0 ], -1.0, 1.0 ) ),
                       np.arctan2( rotation[ 1, 0 ], rotation[ 0, 0 ] ) ] )


def compute_wrapped_angle( angle : np.ndarray ) -> np.ndarray:
    """
    Wrap angles to (-pi, pi].

    Parameters
    ----------
    angle : array_like
        Angles, rad.

    Returns
    -------
    ndarray
        Wrapped angles, rad.
    """


    # pseudo-code:
    # a = ( a + pi ) mod 2 pi - pi


    return ( np.asarray( angle ) + np.pi ) % ( 2.0 * np.pi ) - np.pi


def compute_trajectory_at( traj : Trajectory, times : np.ndarray ) -> Trajectory:
    """
    Compute a trajectory sampled at given times.

    Positions and velocities are linearly interpolated; rotations use the
    nearest sample (the estimate is dense, about 1 ms, so this costs < 1 ms
    of timing error).

    Parameters
    ----------
    traj : Trajectory
        Source trajectory.
    times : array_like, shape (M,)
        Query times, s.

    Returns
    -------
    Trajectory
        Sampled trajectory.
    """


    # pseudo-code:
    # p(t), v(t) = linear interpolation ; R(t) = R at the nearest stamp


    pos  = np.stack( [ np.interp( times, traj.times, traj.positions[ :, k ] ) for k in range( 3 ) ], 1 )
    vel  = np.stack( [ np.interp( times, traj.times, traj.velocity_body[ :, k ] ) for k in range( 3 ) ], 1 )
    idx  = np.clip( np.searchsorted( traj.times, times ), 1, len( traj.times ) - 1 )
    idx -= ( times - traj.times[ idx - 1 ] ) < ( traj.times[ idx ] - times )


    return Trajectory( np.asarray( times, float ), pos, traj.rotations[ idx ], vel )


def compute_aligned_trajectory( estimate : Trajectory, truth : Trajectory, align_time : float ) -> Trajectory:
    """
    Align the estimate to the truth at one instant (translation + yaw only).

    Parameters
    ----------
    estimate, truth : Trajectory
        Raw trajectories.
    align_time : float
        t_a, s.

    Returns
    -------
    Trajectory
        Estimate expressed in the ground-truth world frame.
    """


    # pseudo-code:
    # dpsi = yaw_gt(t_a) - yaw_est(t_a)
    # p' = Rz(dpsi) ( p - p(t_a) ) + p_gt(t_a) ; R' = Rz(dpsi) R


    est_a     = compute_trajectory_at( estimate, np.array( [ align_time ] ) )
    gt_a      = compute_trajectory_at( truth, np.array( [ align_time ] ) )
    dpsi      = compute_euler_zyx( gt_a.rotations[ 0 ] )[ 2 ] - compute_euler_zyx( est_a.rotations[ 0 ] )[ 2 ]
    rz        = compute_rotation_from_euler_zyx( dpsi, 0.0, 0.0 )
    positions = ( estimate.positions - est_a.positions[ 0 ] ) @ rz.T + gt_a.positions[ 0 ]
    rotations = np.einsum( "ij,njk->nik", rz, estimate.rotations )


    return Trajectory( estimate.times, positions, rotations, estimate.velocity_body )


def compute_error_series( estimate : Trajectory, truth : Trajectory, t_start : float, t_end : float ) -> ErrorSeries:
    """
    Align at t_start and compute errors on the truth samples in [t_start, t_end].

    Parameters
    ----------
    estimate, truth : Trajectory
        Raw trajectories (estimate in odom, truth in world).
    t_start, t_end : float
        Evaluation window, s. Clipped to the overlap of both trajectories.

    Returns
    -------
    ErrorSeries
        Errors at each ground-truth sample.
    """


    # pseudo-code:
    # window = [ t_start, t_end ] clipped to both ; align at t_start
    # e_p = p_est - p_gt ; e_v = v_est - v_gt ; e_euler = wrap( euler_est - euler_gt )


    t_start   = max( t_start, estimate.times[ 0 ], truth.times[ 0 ] )
    t_end     = min( t_end, estimate.times[ -1 ], truth.times[ -1 ] )
    aligned   = compute_aligned_trajectory( estimate, truth, t_start )
    mask      = ( truth.times >= t_start ) & ( truth.times <= t_end )
    gt        = Trajectory( truth.times[ mask ], truth.positions[ mask ], truth.rotations[ mask ], truth.velocity_body[ mask ] )
    est       = compute_trajectory_at( aligned, gt.times )
    euler_est = np.array( [ compute_euler_zyx( r ) for r in est.rotations ] )
    euler_gt  = np.array( [ compute_euler_zyx( r ) for r in gt.rotations ] )


    return ErrorSeries( times               = gt.times - t_start,
                        position_error      = est.positions - gt.positions,
                        velocity_error_body = est.velocity_body - gt.velocity_body,
                        euler_error         = compute_wrapped_angle( euler_est - euler_gt ),
                        truth               = gt,
                        estimate            = est )


@deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )
def compute_normalized_estimation_error_squared( error : np.ndarray, covariance : np.ndarray ) -> float:
    """
    Compute the NEES of an estimation error against the filter's covariance (evaluation only: the error needs ground truth).

    Parameters
    ----------
    error : array_like, shape (n,)
        e = x_true boxminus x_hat, e.g. ( p_true - p_hat, Log( R_hat^T R_true ) ).
    covariance : array_like, shape (n, n)
        P of the same components.

    Returns
    -------
    float
        epsilon = e^T P^-1 e; chi^2_n distributed for a consistent filter (mean n).
    """


    # Reference: eq:se-normalized-estimation-error
    # Companion: ../pseudocode/evaluation.md#compute-normalized-estimation-error-squared-pseudocode
    # pseudo-code:
    # epsilon = e^T P^-1 e


    return float( error @ np.linalg.solve( covariance, error ) )


def compute_path_length( times : np.ndarray, positions : np.ndarray, period : float = PATH_SAMPLE_PERIOD ) -> float:
    """
    Compute the horizontal path length, summed over samples spaced by `period`.

    Parameters
    ----------
    times : array_like, shape (N,)
        Stamps, s.
    positions : array_like, shape (N, 3)
        Positions, m.
    period : float
        Sampling period of the path, s.

    Returns
    -------
    float
        sum_k |p_xy(t_k+1) - p_xy(t_k)|, t_k = t_0 + k * period, m.
    """


    # pseudo-code:
    # grid = t_0, t_0 + h, ... (+ t_N) ; L = sum_k | p_xy(grid_k+1) - p_xy(grid_k) |


    if len( times ) < 2:
        return 0.0


    grid = np.arange( times[ 0 ], times[ -1 ] + ENDPOINT_TOLERANCE, period )
    if times[ -1 ] - grid[ -1 ] > ENDPOINT_TOLERANCE:
        grid = np.append( grid, times[ -1 ] )  # keep the final partial interval
    xy = np.stack( [ np.interp( grid, times, positions[ :, k ] ) for k in range( 2 ) ], 1 )


    return float( np.sum( np.linalg.norm( np.diff( xy, axis = 0 ), axis = 1 ) ) )


def compute_metrics( errors : ErrorSeries ) -> dict:
    """
    Compute the summary metrics of an ErrorSeries.

    Parameters
    ----------
    errors : ErrorSeries
        Errors over the evaluation window.

    Returns
    -------
    dict
        Final position error (3D, horizontal, vertical), RMS and max horizontal
        error, distance walked by truth and estimate with the percentage
        difference ((est - gt) / gt * 100; negative = under-reads, the team's
        figure for the controller estimator is about -20 %), velocity RMSE
        (3D and per axis, base frame), roll/pitch RMS and max, final and max
        yaw error. Angles in degrees. Also the mean horizontal speed error
        (mean |v_xy| est / mean |v_xy| truth - 1, %), which, unlike path length,
        is not inflated by the body's lateral sway, and the projected speed
        error (estimate velocity projected on the true velocity direction),
        which estimate noise cannot inflate either.
    """


    # pseudo-code:
    # L_gt, L_est = path lengths ; dist % = ( L_est - L_gt ) / L_gt
    # speed % = mean |v_est| / mean |v_gt| - 1 ; projected % = mean( v_est . v_gt / |v_gt| ) / mean |v_gt| - 1
    # RMS / max / final of the position, velocity and attitude errors


    pe, ve, ee = errors.position_error, errors.velocity_error_body, np.degrees( errors.euler_error )
    gt, est    = errors.truth, errors.estimate
    dist_gt    = compute_path_length( gt.times, gt.positions )
    dist_est   = compute_path_length( est.times, est.positions )
    horiz      = np.linalg.norm( pe[ :, :2 ], axis = 1 )
    speed_gt   = float( np.mean( np.linalg.norm( gt.velocity_body[ :, :2 ], axis = 1 ) ) )
    speed_est  = float( np.mean( np.linalg.norm( est.velocity_body[ :, :2 ], axis = 1 ) ) )


    # projected speed: mean(v_est . v_gt / |v_gt|) / mean(|v_gt|); estimate noise orthogonal
    # to the true motion cannot inflate it, unlike mean |v_est| (see REPORT.md Task B)
    gt_xy   = gt.velocity_body[ :, :2 ]
    gt_norm = np.linalg.norm( gt_xy, axis = 1 )
    moving  = gt_norm > MOVING_SPEED
    proj    = np.sum( est.velocity_body[ moving, :2 ] * gt_xy[ moving ], axis = 1 ) / gt_norm[ moving ]


    return { "duration_s"               : float( errors.times[ -1 ] ),
             "dist_gt_m"                : dist_gt,
             "dist_est_m"               : dist_est,
             "dist_error_pct"           : float( ( dist_est - dist_gt ) / dist_gt * 100.0 ) if dist_gt > MIN_DISTANCE else float( "nan" ),
             "speed_error_pct"          : ( speed_est / speed_gt - 1.0 ) * 100.0 if speed_gt > MIN_SPEED else float( "nan" ),
             "proj_speed_error_pct"     : ( float( np.mean( proj ) ) / float( np.mean( gt_norm[ moving ] ) ) - 1.0 ) * 100.0
                                          if speed_gt > MIN_SPEED and np.any( moving ) else float( "nan" ),
             "net_disp_gt_m"            : float( np.linalg.norm( gt.positions[ -1, :2 ] - gt.positions[ 0, :2 ] ) ),
             "net_disp_est_m"           : float( np.linalg.norm( est.positions[ -1, :2 ] - est.positions[ 0, :2 ] ) ),
             "final_pos_err_m"          : float( np.linalg.norm( pe[ -1 ] ) ),
             "final_xy_err_m"           : float( horiz[ -1 ] ),
             "final_z_err_m"            : float( pe[ -1, 2 ] ),
             "rms_xy_err_m"             : float( np.sqrt( np.mean( horiz**2 ) ) ),
             "max_xy_err_m"             : float( np.max( horiz ) ),
             "final_xy_err_pct_of_dist" : float( horiz[ -1 ] / dist_gt * 100.0 ) if dist_gt > MIN_DISTANCE else float( "nan" ),
             "vel_rmse_mps"             : float( np.sqrt( np.mean( np.sum( ve**2, axis = 1 ) ) ) ),
             "vel_rmse_x_mps"           : float( np.sqrt( np.mean( ve[ :, 0 ] ** 2 ) ) ),
             "vel_rmse_y_mps"           : float( np.sqrt( np.mean( ve[ :, 1 ] ** 2 ) ) ),
             "vel_rmse_z_mps"           : float( np.sqrt( np.mean( ve[ :, 2 ] ** 2 ) ) ),
             "roll_rms_deg"             : float( np.sqrt( np.mean( ee[ :, 0 ] ** 2 ) ) ),
             "pitch_rms_deg"            : float( np.sqrt( np.mean( ee[ :, 1 ] ** 2 ) ) ),
             "roll_max_deg"             : float( np.max( np.abs( ee[ :, 0 ] ) ) ),
             "pitch_max_deg"            : float( np.max( np.abs( ee[ :, 1 ] ) ) ),
             "yaw_final_deg"            : float( ee[ -1, 2 ] ),
             "yaw_max_deg"              : float( np.max( np.abs( ee[ :, 2 ] ) ) ),
             "yaw_rms_deg"              : float( np.sqrt( np.mean( ee[ :, 2 ] ** 2 ) ) ),
             "min_gt_height_m"          : float( np.min( gt.positions[ :, 2 ] ) ) }


def get_evaluation_window( segments : list[ tuple[ str, float, float ] ], settle : float = 1.0 ) -> tuple[ float, float ]:
    """
    Get the evaluation window from the driver's segments.

    Parameters
    ----------
    segments : list[ tuple[ str, float, float ] ]
        (name, start, end) in stamp time, as from bag_reader.get_segment_intervals.
    settle : float
        Time skipped after the window's first segment starts, s.

    Returns
    -------
    tuple[ float, float ]
        (t_start, t_end). Standing runs: the "stand" segment. Walking runs:
        from "trot_in_place" (robot up and trotting) to the start of
        "trot_stop". The stop and stand-down are excluded: they exercise the
        controller's stop behavior, not the estimator, and the robot sometimes
        stumbles there.
    """


    # pseudo-code:
    # stand runs: [ stand.start + settle, stand.end ]
    # walking runs: [ trot_in_place.start + settle, trot_stop.start ]


    by_name = { name : ( start, end ) for name, start, end in segments }
    if "stand" in by_name:
        start, end = by_name[ "stand" ]
        return start + settle, end


    start = by_name[ "trot_in_place" ][ 0 ] + settle
    end   = by_name[ "trot_stop" ][ 0 ] if "trot_stop" in by_name else segments[ -1 ][ 2 ]


    return start, end
