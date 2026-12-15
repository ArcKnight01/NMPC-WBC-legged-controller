#!/usr/bin/env python3
"""
Created on Tue Dec 01 23:55:00 2026

Tests for the IMU orientation measurement (OrientationSource imu_tilt and imu_full).

Run with ``pytest``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.ekf_core import (  # noqa: E402
    IDX_TH,
    EkfNoise,
    OrientationSource,
    compute_orientation_residual,
    compute_so3_exp,
    compute_so3_log,
    compute_tilt_jacobian,
    compute_tilt_residual,
    get_initial_state,
    update_state_estimate,
    update_state_with_imu_orientation,
)
from state_estimation.synthetic_data import SyntheticLog, compute_rotation_from_euler_zyx, run_synthetic_trot  # noqa: E402


#: Foot positions in the base frame, m, shape (4, 3), order FL, FR, RL, RR.
FEET     = np.array( [ [ 0.19, 0.14, -0.3 ], [ 0.19, -0.14, -0.3 ], [ -0.19, 0.14, -0.3 ], [ -0.19, -0.14, -0.3 ] ] )

#: Start-up time left out of the error metrics, s.
WARMUP_S = 1.0


def run_filter( log : SyntheticLog, source : OrientationSource, initial_error_zyx : tuple[ float, float, float ] ) -> np.ndarray:
    """
    Run the EKF over a synthetic log with the true orientation as the IMU orientation.

    Parameters
    ----------
    log : SyntheticLog
        Synthetic run.
    source : OrientationSource
        How the IMU orientation corrects the attitude.
    initial_error_zyx : tuple[ float, float, float ]
        (yaw, pitch, roll) error applied to the initial orientation, rad.

    Returns
    -------
    ndarray, shape (N, 3)
        Attitude errors Log( R_true^T R_est ) per step, rad.
    """


    # pseudo-code:
    # x_0 = initial state at R_true,0 @ R_zyx( initial_error_zyx )
    # for k = 0 .. N - 2:
    #     x_k+1 = update_state_estimate( x_k, ..., R_meas = R_true,k+1, source )
    # e_k = Log( R_true,k^T R_est,k )


    noise  = EkfNoise()
    state  = get_initial_state( log.rotations[ 0 ] @ compute_rotation_from_euler_zyx( *initial_error_zyx ), log.foot_positions_body_measured[ 0 ], noise )
    errors = [ compute_so3_log( log.rotations[ 0 ].T @ state.rotation ) ]
    for k in range( len( log.times ) - 1 ):
        state = update_state_estimate( state, log.accel_measured[ k ], log.gyro_measured[ k ], log.foot_positions_body_measured[ k + 1 ],
                                       log.contact_flags[ k ], log.times[ k + 1 ] - log.times[ k ], noise, log.rotations[ k + 1 ], source )
        errors.append( compute_so3_log( log.rotations[ k + 1 ].T @ state.rotation ) )


    return np.array( errors )


def test_so3_log_inverts_exp() -> None:
    """
    Log( Exp( phi ) ) = phi for rotation vectors up to about 3 rad, and near zero.
    """


    # pseudo-code:
    # for phi in { 0, ( 1e-10, 0, 0 ), 50 random vectors with components in [ -1.7, 1.7 ] }:
    #     expect Log( Exp( phi ) ) = phi


    rng = np.random.default_rng( 0 )
    for phi in [ np.zeros( 3 ), np.array( [ 1e-10, 0.0, 0.0 ] ), *rng.uniform( -1.7, 1.7, ( 50, 3 ) ) ]:
        assert np.allclose( compute_so3_log( compute_so3_exp( phi ) ), phi, atol = 1e-9 )


def test_tilt_jacobian_matches_finite_differences() -> None:
    """
    The tilt Jacobian [R^T e_z]x matches a numerical derivative of the residual with respect to dtheta.
    """


    # pseudo-code:
    # H = tilt Jacobian columns of dtheta
    # for each axis i: H_num[ :, i ] = -( r( R Exp( h e_i ) ) - r( R ) ) / h, h = 1e-6
    # expect H = H_num


    rotation = compute_so3_exp( np.array( [ 0.2, -0.3, 1.0 ] ) )
    state    = get_initial_state( rotation, FEET, EkfNoise() )
    jac      = compute_tilt_jacobian( state )[ :, IDX_TH ]


    numeric = np.zeros( ( 3, 3 ) )
    step    = 1e-6
    for axis in range( 3 ):
        perturbed          = state.__class__( **{ **state.__dict__, "rotation" : rotation @ compute_so3_exp( step * np.eye( 3 )[ axis ] ) } )

        # residual with the measurement equal to the nominal: r( dtheta ) = R_hat^T e_z - ( R_hat Exp( dtheta ) )^T e_z ;  H = -dr/ddtheta
        numeric[ :, axis ] = -( compute_tilt_residual( perturbed, rotation ) - compute_tilt_residual( state, rotation ) ) / step


    assert np.allclose( jac, numeric, atol = 1e-5 )


def test_tilt_residual_ignores_heading() -> None:
    """
    A measurement that differs from the estimate only in heading gives a zero tilt residual and leaves the state unchanged.
    """


    # pseudo-code:
    # R_meas = Exp( ( 0, 0, 0.4 ) ) R_est (a world yaw rotation)
    # expect tilt residual = 0
    # expect R unchanged by an IMU_TILT update
    # expect the full orientation residual to be nonzero (|r| > 0.3)


    rotation = compute_so3_exp( np.array( [ 0.1, 0.05, 0.3 ] ) )
    state    = get_initial_state( rotation, FEET, EkfNoise() )
    measured = compute_so3_exp( np.array( [ 0.0, 0.0, 0.4 ] ) ) @ rotation   # a world yaw rotation


    assert np.allclose( compute_tilt_residual( state, measured ), 0.0, atol = 1e-12 )


    updated = update_state_with_imu_orientation( state, measured, OrientationSource.IMU_TILT, EkfNoise() )


    assert np.allclose( updated.rotation, state.rotation, atol = 1e-12 )
    assert np.linalg.norm( compute_orientation_residual( state, measured ) ) > 0.3


def test_filter_source_ignores_the_measurement() -> None:
    """
    With FILTER, passing an IMU orientation changes nothing: the result is identical to the call without one.
    """


    # pseudo-code:
    # plain     = update_state_estimate( x, inputs )
    # with_meas = update_state_estimate( x, inputs, R_meas, FILTER )
    # expect every field of plain = the same field of with_meas


    log       = run_synthetic_trot( duration = 0.5 )
    noise     = EkfNoise()
    state     = get_initial_state( log.rotations[ 0 ], log.foot_positions_body_measured[ 0 ], noise )
    arguments = ( log.accel_measured[ 0 ], log.gyro_measured[ 0 ], log.foot_positions_body_measured[ 1 ], log.contact_flags[ 0 ], 0.001, noise )


    plain     = update_state_estimate( state, *arguments )
    with_meas = update_state_estimate( state, *arguments, compute_so3_exp( np.array( [ 0.3, 0.2, 0.1 ] ) ), OrientationSource.FILTER )


    for field in plain.__dict__:
        assert np.array_equal( getattr( plain, field ), getattr( with_meas, field ) ), field


def test_orientation_update_keeps_covariance_consistent() -> None:
    """
    One IMU_FULL / IMU_TILT update keeps P symmetric positive definite and shrinks the attitude variance it observes as a Kalman update should.

    From a level start with a diagonal, uncorrelated attitude covariance, the
    scalar Kalman update gives each observed axis P' = P sigma^2 / ( P + sigma^2 ),
    sigma being the orientation measurement noise; the tilt does not observe heading.
    """


    # pseudo-code:
    # x = level initial state, R_meas = Exp( ( 0.02, -0.01, 0.03 ) )
    # for source in ( IMU_FULL, IMU_TILT ):
    #     P' = covariance after one orientation update
    #     expect P' = P'^T and min eig( P' ) > 0
    #     expected = P_theta sigma^2 / ( P_theta + sigma^2 )
    #     IMU_FULL: expect P'_theta = expected
    #     IMU_TILT: expect roll and pitch = expected, yaw unchanged


    noise    = EkfNoise()
    state    = get_initial_state( np.eye( 3 ), FEET, noise )
    measured = compute_so3_exp( np.array( [ 0.02, -0.01, 0.03 ] ) )
    before   = np.diag( state.covariance )[ IDX_TH ]


    for source in ( OrientationSource.IMU_FULL, OrientationSource.IMU_TILT ):
        updated = update_state_with_imu_orientation( state, measured, source, noise )
        after   = np.diag( updated.covariance )[ IDX_TH ]
        assert np.allclose( updated.covariance, updated.covariance.T )
        assert np.min( np.linalg.eigvalsh( updated.covariance ) ) > 0.0

        # level start, P_theta diagonal and uncorrelated: each observed axis gets P' = P sigma^2 / ( P + sigma^2 )
        expected = before * noise.orientation_noise**2 / ( before + noise.orientation_noise**2 )
        if source == OrientationSource.IMU_FULL:
            assert np.allclose( after, expected ), ( before, after )
        else:
            assert np.allclose( after[ :2 ], expected[ :2 ] ), ( before, after )
            assert np.isclose( after[ 2 ], before[ 2 ] ), ( before, after )   # heading is not observed by the tilt


def test_imu_tilt_and_full_correct_a_wrong_start() -> None:
    """
    Started 0.15 rad off in roll and pitch and 0.1 rad in yaw: IMU_TILT fixes roll and pitch, IMU_FULL also yaw, FILTER neither as fast.
    """


    # pseudo-code:
    # log = 4 s synthetic trot, start error ( yaw, pitch, roll ) = ( 0.1, 0.15, -0.15 ) rad
    # for each source: max roll/pitch and max yaw error over t >= WARMUP_S
    # expect tilt error < 0.01 rad for IMU_TILT and IMU_FULL, FILTER > 2 x IMU_TILT
    # expect yaw error < 0.01 rad for IMU_FULL, > 0.05 rad for IMU_TILT


    log    = run_synthetic_trot( duration = 4.0 )
    mask   = log.times >= WARMUP_S
    start  = ( 0.1, 0.15, -0.15 )   # yaw, pitch, roll


    errors = { source : run_filter( log, source, start ) for source in OrientationSource }
    tilt   = { source : float( np.max( np.abs( e[ mask, :2 ] ) ) ) for source, e in errors.items() }
    yaw    = { source : float( np.max( np.abs( e[ mask, 2 ] ) ) ) for source, e in errors.items() }


    assert tilt[ OrientationSource.IMU_TILT ] < 0.01, tilt
    assert tilt[ OrientationSource.IMU_FULL ] < 0.01, tilt
    assert tilt[ OrientationSource.FILTER ] > 2.0 * tilt[ OrientationSource.IMU_TILT ], tilt
    assert yaw[ OrientationSource.IMU_FULL ] < 0.01, yaw
    assert yaw[ OrientationSource.IMU_TILT ] > 0.05, yaw   # the tilt alone leaves the heading error
