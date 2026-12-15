#!/usr/bin/env python3
"""
Created on Tue Dec 01 05:49:15 2026

Tests for the contact-aided EKF on synthetic trotting data.

Run with ``pytest`` or directly with ``python3 test/test_ekf_core.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.ekf_core import (  # noqa: E402
    EkfNoise,
    compute_quaternion_from_rotation,
    compute_rotation_from_quaternion,
    compute_foot_height_jacobian,
    compute_foot_height_residual,
    compute_so3_exp,
    get_initial_state,
    get_reinitialized_state,
    update_state_estimate,
    update_state_with_foot_heights,
)
from state_estimation.synthetic_data import (  # noqa: E402
    SyntheticLog,
    compute_rotation_from_euler_zyx,
    compute_so3_log,
    run_imu_dead_reckoning,
    run_synthetic_trot,
)


#: Start-up time left out of the error metrics, s.
WARMUP_S                       = 1.0

#: Error (roll, pitch, yaw) added to the true initial orientation, rad.
DEFAULT_INITIAL_ATTITUDE_ERROR = ( 0.05, -0.04, 0.0 )


def run_filter_on_log( log                    : SyntheticLog,
                       noise                  : EkfNoise | None = None,
                       initial_attitude_error : tuple           = DEFAULT_INITIAL_ATTITUDE_ERROR ) -> tuple[ np.ndarray, np.ndarray, np.ndarray, np.ndarray ]:
    """
    Run the EKF over a synthetic log and return per-step estimates.

    Parameters
    ----------
    log : SyntheticLog
        Synthetic run.
    noise : EkfNoise, optional
        Filter noise; defaults to EkfNoise().
    initial_attitude_error : tuple[ float, float, float ]
        (roll, pitch, yaw) error added to the initial orientation, rad.

    Returns
    -------
    tuple of ndarray
        Positions (N, 3), velocities (N, 3), rotations (N, 3, 3), gyro biases (N, 3).
    """


    # pseudo-code:
    # R_0   = R_true,0 @ R_zyx( yaw_err, pitch_err, roll_err )
    # x_0   = initial state at R_0 and the first measured feet
    # shift = p_true,0 - p_0
    # for k = 0 .. N - 2:
    #     x_k+1 = update_state_estimate( x_k, a_k, w_k, feet_k+1, contact_k, t_k+1 - t_k )
    # return p + shift, v, R, b_g per step


    noise = noise or EkfNoise()
    rot0  = log.rotations[ 0 ] @ compute_rotation_from_euler_zyx( initial_attitude_error[ 2 ], initial_attitude_error[ 1 ], initial_attitude_error[ 0 ] )
    state = get_initial_state( rot0, log.foot_positions_body_measured[ 0 ], noise )

    # Align the estimate's arbitrary origin with the truth for comparison
    origin_shift = log.positions[ 0 ] - state.position


    est_pos       = [ state.position + origin_shift ]
    est_vel       = [ state.velocity ]
    est_rot       = [ state.rotation ]
    est_gyro_bias = [ state.gyro_bias ]
    for k in range( len( log.times ) - 1 ):
        dt    = log.times[ k + 1 ] - log.times[ k ]
        state = update_state_estimate( state,
                                       log.accel_measured[ k ],
                                       log.gyro_measured[ k ],
                                       log.foot_positions_body_measured[ k + 1 ],
                                       log.contact_flags[ k ],
                                       dt,
                                       noise )
        est_pos.append( state.position + origin_shift )
        est_vel.append( state.velocity )
        est_rot.append( state.rotation )
        est_gyro_bias.append( state.gyro_bias )


    return np.array( est_pos ), np.array( est_vel ), np.array( est_rot ), np.array( est_gyro_bias )


def compute_attitude_errors( est_rot : np.ndarray, true_rot : np.ndarray ) -> np.ndarray:
    """
    Compute roll/pitch/yaw-ish errors as the rotation vector of R_true^T R_est.

    Parameters
    ----------
    est_rot : array_like, shape (N, 3, 3)
        Estimated rotations, body to world.
    true_rot : array_like, shape (N, 3, 3)
        True rotations, body to world.

    Returns
    -------
    ndarray, shape (N, 3)
        Attitude error rotation vectors, rad.
    """


    # pseudo-code:
    # e_k = Log( R_true,k^T R_est,k )


    return np.array( [ compute_so3_log( rt.T @ re ) for re, rt in zip( est_rot, true_rot ) ] )


def compute_metrics( log : SyntheticLog, est_pos : np.ndarray, est_vel : np.ndarray, est_rot : np.ndarray ) -> dict[ str, float ]:
    """
    Compute the estimation error summary after the warm-up period.

    Parameters
    ----------
    log : SyntheticLog
        Synthetic run with the true trajectory.
    est_pos : array_like, shape (N, 3)
        Estimated positions, m.
    est_vel : array_like, shape (N, 3)
        Estimated velocities, m/s.
    est_rot : array_like, shape (N, 3, 3)
        Estimated rotations, body to world.

    Returns
    -------
    dict[ str, float ]
        velocity_rmse (m/s) and roll_pitch_max_err (rad) over t >= WARMUP_S,
        final_xy_err and final_z_err (m) and final_yaw_err (rad) at the last step.
    """


    # pseudo-code:
    # mask = t >= WARMUP_S
    # e_v  = v_est - v_true
    # e_R  = Log( R_true^T R_est )
    # velocity_rmse      = sqrt( mean_k |e_v,k|^2 ) over mask
    # roll_pitch_max_err = max |e_R,k[ 0 : 2 ]| over mask
    # final errors       = |p_est - p_true| in xy and z, |e_R[ 2 ]| at the last step


    mask    = log.times >= WARMUP_S
    vel_err = est_vel - log.velocities
    att_err = compute_attitude_errors( est_rot, log.rotations )


    return { "velocity_rmse"      : float( np.sqrt( np.mean( np.sum( vel_err[ mask ] ** 2, axis = 1 ) ) ) ),
             "roll_pitch_max_err" : float( np.max( np.abs( att_err[ mask, :2 ] ) ) ),
             "final_xy_err"       : float( np.linalg.norm( est_pos[ -1, :2 ] - log.positions[ -1, :2 ] ) ),
             "final_z_err"        : float( abs( est_pos[ -1, 2 ] - log.positions[ -1, 2 ] ) ),
             "final_yaw_err"      : float( abs( att_err[ -1, 2 ] ) ) }


def test_quaternion_round_trip() -> None:
    """
    Rotation -> quaternion -> rotation returns the original rotation.
    """


    # pseudo-code:
    # R = Exp( ( 0.3, -0.2, 1.1 ) )
    # q = quaternion( R )
    # expect rotation( q ) = R


    rot = compute_so3_exp( np.array( [ 0.3, -0.2, 1.1 ] ) )
    q   = compute_quaternion_from_rotation( rot )


    assert np.allclose( compute_rotation_from_quaternion( q ), rot, atol = 1e-10 )


def test_ekf_tracks_synthetic_trot() -> None:
    """
    The EKF follows a synthetic trot with known contacts to centimetre accuracy.
    """


    # pseudo-code:
    # log     = 10 s synthetic trot
    # metrics = errors of the EKF run on log after the warm-up
    # expect velocity RMSE < 0.05 m/s, roll/pitch error < 0.02 rad,
    #        final z error < 0.05 m, final xy error < 0.2 m


    log                          = run_synthetic_trot( duration = 10.0 )
    est_pos, est_vel, est_rot, _ = run_filter_on_log( log )
    metrics                      = compute_metrics( log, est_pos, est_vel, est_rot )


    assert metrics[ "velocity_rmse" ] < 0.05, metrics
    assert metrics[ "roll_pitch_max_err" ] < 0.02, metrics
    assert metrics[ "final_z_err" ] < 0.05, metrics
    assert metrics[ "final_xy_err" ] < 0.2, metrics


def test_ekf_beats_imu_dead_reckoning() -> None:
    """
    The leg-kinematics correction keeps the error far below IMU-only integration.
    """


    # pseudo-code:
    # log   = 10 s synthetic trot
    # v_ekf = EKF velocities, v_imu = IMU dead-reckoning velocities
    # rmse  = sqrt( mean_k |v_k - v_true,k|^2 ) over t >= WARMUP_S
    # expect rmse_ekf < 0.2 rmse_imu


    log              = run_synthetic_trot( duration = 10.0 )
    _, est_vel, _, _ = run_filter_on_log( log )
    imu_vel          = run_imu_dead_reckoning( log )


    mask     = log.times >= WARMUP_S
    ekf_rmse = np.sqrt( np.mean( np.sum( ( est_vel - log.velocities )[ mask ] ** 2, axis = 1 ) ) )
    imu_rmse = np.sqrt( np.mean( np.sum( ( imu_vel - log.velocities )[ mask ] ** 2, axis = 1 ) ) )


    assert ekf_rmse < 0.2 * imu_rmse, ( ekf_rmse, imu_rmse )


def main() -> None:
    """
    Print the synthetic-trot metrics and run the tests.
    """


    # pseudo-code:
    # run the quaternion test
    # metrics = EKF errors on a 10 s synthetic trot, plus the IMU-only velocity RMSE and the final gyro bias
    # print each metric
    # run the tracking and dead-reckoning tests


    test_quaternion_round_trip()


    log                                   = run_synthetic_trot( duration = 10.0 )
    est_pos, est_vel, est_rot, est_bg     = run_filter_on_log( log )
    metrics                               = compute_metrics( log, est_pos, est_vel, est_rot )
    imu_vel                               = run_imu_dead_reckoning( log )
    mask                                  = log.times >= WARMUP_S
    metrics[ "imu_only_velocity_rmse" ]   = float( np.sqrt( np.mean( np.sum( ( imu_vel - log.velocities )[ mask ] ** 2, axis = 1 ) ) ) )
    metrics[ "final_gyro_bias_estimate" ] = est_bg[ -1 ].round( 4 ).tolist()


    for key, value in metrics.items():

        print( f"{key}: {value}" )


    test_ekf_tracks_synthetic_trot()
    test_ekf_beats_imu_dead_reckoning()

    print( "All tests passed." )


def test_reinitialized_state_keeps_position_xy_and_biases() -> None:
    """
    get_reinitialized_state keeps p_x, p_y and the biases, and resets everything else as get_initial_state.

    The drifted state sits at ( 1.5, -0.7, 3.0 ) m, so the reinitialized
    position and feet are the fresh initial ones shifted by ( 1.5, -0.7, 0 ) m.
    """


    # pseudo-code:
    # initial = get_initial_state( R, feet )
    # drifted = initial with p = ( 1.5, -0.7, 3.0 ), v, b_a, b_g changed and P scaled by 10
    # held    = get_reinitialized_state( drifted, R, feet )
    # expect p and feet = initial + ( 1.5, -0.7, 0 ), v = 0, R kept,
    #        biases = drifted biases, P = initial P


    noise    = EkfNoise()
    feet     = np.array( [ [ 0.19, 0.14, -0.3 ], [ 0.19, -0.14, -0.3 ], [ -0.19, 0.14, -0.3 ], [ -0.19, -0.14, -0.3 ] ] )
    rotation = compute_so3_exp( np.array( [ 0.02, -0.03, 0.4 ] ) )
    initial  = get_initial_state( rotation, feet, noise )
    drifted  = initial.__class__( **{ **initial.__dict__,
                                      "position"   : np.array( [ 1.5, -0.7, 3.0 ] ),
                                      "velocity"   : np.array( [ 2.0, 1.0, -4.0 ] ),
                                      "accel_bias" : np.array( [ 0.1, -0.05, 0.02 ] ),
                                      "gyro_bias"  : np.array( [ 0.001, 0.002, -0.003 ] ),
                                      "covariance" : 10.0 * initial.covariance } )


    held  = get_reinitialized_state( drifted, rotation, feet, noise )
    shift = np.array( [ 1.5, -0.7, 0.0 ] )


    assert np.allclose( held.position, initial.position + shift )
    assert np.allclose( held.velocity, 0.0 )
    assert np.allclose( held.rotation, rotation )
    assert np.allclose( held.foot_positions, initial.foot_positions + shift )
    assert np.allclose( held.accel_bias, drifted.accel_bias )
    assert np.allclose( held.gyro_bias, drifted.gyro_bias )
    assert np.allclose( held.covariance, initial.covariance )


def test_foot_height_measurement_pulls_drifted_height_back() -> None:
    """
    The stance-foot height measurement corrects a state whose base and feet have drifted up together.

    Hand check: the feet start at z = 0 and the base at 0.3 m; both are moved up by 0.05 m (the drift the kinematics
    cannot see, because base and feet move together). Residuals are h_0 - d_i,z = -0.05 m for the two stance feet and
    nothing for the swing feet; H has a 1 in each stance foot's z column; the update lowers both stance feet and, through
    their correlation with the base, the base height.
    """


    # pseudo-code:
    # x = initial state, then p_z and every d_i,z + 0.05, P with base-foot z correlation from one kinematic update
    # r = compute_foot_height_residual( x, c, 0 ), H = compute_foot_height_jacobian( c ),  c = FL and RR stance
    # expect r = [ -0.05, -0.05 ], H rows at the FL and RR z columns
    # x' = update_state_with_foot_heights( x, c, 0 ):  expect stance feet z and base z lower than in x


    noise    = EkfNoise()
    feet     = np.array( [ [ 0.19, 0.14, -0.3 ], [ 0.19, -0.14, -0.3 ], [ -0.19, 0.14, -0.3 ], [ -0.19, -0.14, -0.3 ] ] )
    rotation = np.eye( 3 )
    initial  = get_initial_state( rotation, feet, noise )
    shifted  = initial.__class__( **{ **initial.__dict__,
                                      "position"       : initial.position + np.array( [ 0.0, 0.0, 0.05 ] ),
                                      "foot_positions" : initial.foot_positions + np.array( [ 0.0, 0.0, 0.05 ] ) } )
    contact  = np.array( [ True, False, False, True ] )
    drifted  = update_state_estimate( shifted, np.array( [ 0.0, 0.0, 9.81 ] ), np.zeros( 3 ), feet, contact, 0.002, noise )


    residual = compute_foot_height_residual( drifted, contact, 0.0 )
    jacobian = compute_foot_height_jacobian( contact )
    assert residual.shape == ( 2, )
    assert np.allclose( residual, -drifted.foot_positions[ [ 0, 3 ], 2 ] )
    assert jacobian.shape == ( 2, 27 ) and jacobian[ 0, 9 + 2 ] == 1.0 and jacobian[ 1, 9 + 9 + 2 ] == 1.0 and jacobian.sum() == 2.0


    corrected = update_state_with_foot_heights( drifted, contact, 0.0, EkfNoise( foot_height_noise = 0.01 ) )
    assert np.all( corrected.foot_positions[ [ 0, 3 ], 2 ] < drifted.foot_positions[ [ 0, 3 ], 2 ] )
    assert corrected.position[ 2 ] < drifted.position[ 2 ]
    assert update_state_with_foot_heights( drifted, np.zeros( 4, dtype = bool ), 0.0, noise ) is drifted


if __name__ == "__main__":
    test_reinitialized_state_keeps_position_xy_and_biases()
    test_foot_height_measurement_pulls_drifted_height_back()
    main()


def test_imu_stamp_decimation_and_joint_state_matching():
    """Hand-checked: decimation 2 at 1 kHz admits >= 1.5 ms gaps; the joint state at or before the IMU stamp is chosen."""
    from state_estimation.state_estimation_node import is_imu_sample_due, select_joint_state_at_or_before

    assert not is_imu_sample_due( 10.0014, 10.0, 2, 0.001 )      # 1.4 ms < 1.5 ms
    assert is_imu_sample_due( 10.0015, 10.0, 2, 0.001 )          # 1.5 ms: due even though a message was dropped or jittered
    assert is_imu_sample_due( 10.003, 10.0, 2, 0.001 )           # 3 ms after a drop: due
    history = [ ( 1.000, "q0", "v0" ), ( 1.002, "q1", "v1" ), ( 1.004, "q2", "v2" ) ]
    assert select_joint_state_at_or_before( history, 1.003 ) == ( 1.002, "q1", "v1" )
    assert select_joint_state_at_or_before( history, 1.004 ) == ( 1.004, "q2", "v2" )
    assert select_joint_state_at_or_before( history, 0.999 ) is None
