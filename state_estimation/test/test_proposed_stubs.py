#!/usr/bin/env python3
"""
Created on Sat Dec 05 12:00:00 2026

Hand-checked tests of the proposed functions (implemented 2026-12-06, not wired).

Each test states its inputs, units and tolerance, and compares the function
with an expected value worked out by hand (or with an independent library or
a finite difference), not with a copy of the implementation. The functions are
not called by the node, the replay or the tools; see docs/proposed_stubs.md.
Run with ``pytest`` or directly with ``python3 test/test_proposed_stubs.py``.

@author: Andrew Schwebel (proposed stubs added for review)
"""

from __future__ import annotations

import importlib
import os
import sys
from dataclasses import replace

import numpy as np
import pytest

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation import contact, ekf_core, odometry_fusion, odometry_output  # noqa: E402
from state_estimation.ekf_core import ERROR_DIM, EkfNoise, EkfState, get_initial_state  # noqa: E402
from state_estimation.evaluation import compute_euler_zyx  # noqa: E402


#: Absolute tolerance of the exact (closed-form) expectations.
TOLERANCE = 1e-9


def get_rotation_z( angle : float ) -> np.ndarray:
    """
    Get the rotation about z by an angle.

    Parameters
    ----------
    angle : float
        Rotation angle, rad.

    Returns
    -------
    ndarray, shape (3, 3)
        Rz( angle ).
    """


    # pseudo-code:
    # Rz = [ [ c, -s, 0 ], [ s, c, 0 ], [ 0, 0, 1 ] ]


    c, s = np.cos( angle ), np.sin( angle )


    return np.array( [ [ c, -s, 0.0 ], [ s, c, 0.0 ], [ 0.0, 0.0, 1.0 ] ] )


def get_rotation_y( angle : float ) -> np.ndarray:
    """
    Get the rotation about y by an angle.

    Parameters
    ----------
    angle : float
        Rotation angle, rad.

    Returns
    -------
    ndarray, shape (3, 3)
        Ry( angle ).
    """


    # pseudo-code:
    # Ry = [ [ c, 0, s ], [ 0, 1, 0 ], [ -s, 0, c ] ]


    c, s = np.cos( angle ), np.sin( angle )


    return np.array( [ [ c, 0.0, s ], [ 0.0, 1.0, 0.0 ], [ -s, 0.0, c ] ] )


def get_unit_state( position : np.ndarray = None, rotation : np.ndarray = None ) -> EkfState:
    """
    Get a state with P = I_27, zero velocity and biases, and every foot at the base origin.

    Parameters
    ----------
    position : array_like, shape (3,), optional
        p, m; zero by default.
    rotation : array_like, shape (3, 3), optional
        R; identity by default.

    Returns
    -------
    EkfState
        The test state.
    """


    # pseudo-code:
    # x = ( p, 0, R, d_i = p, 0, 0, I_27 )


    position = np.zeros( 3 ) if position is None else np.asarray( position, dtype = float )
    rotation = np.eye( 3 ) if rotation is None else np.asarray( rotation, dtype = float )


    return EkfState( position       = position,
                     velocity       = np.zeros( 3 ),
                     rotation       = rotation,
                     foot_positions = np.tile( position, ( 4, 1 ) ),
                     accel_bias     = np.zeros( 3 ),
                     gyro_bias      = np.zeros( 3 ),
                     covariance     = np.eye( ERROR_DIM ) )


# ---------------------------------------------------------------------------
# ekf_core: process noise
# ---------------------------------------------------------------------------


def test_noise_input_matrix_blocks() -> None:
    """
    G_c for R = Rz(90 deg): -R on (dv, w_a), -I on (dtheta, w_g), I on the bias and anchor blocks, zero rows for dp.
    """


    # pseudo-code:
    # G[ 3:6, 0:3 ] = -Rz(90) = [ [ 0, 1, 0 ], [ -1, 0, 0 ], [ 0, 0, -1 ] ] ; G[ 6:9, 3:6 ] = -I ; ...


    state    = get_unit_state( rotation = get_rotation_z( np.pi / 2.0 ) )
    G        = ekf_core.compute_noise_input_matrix( state )
    expected = np.zeros( ( 27, 24 ) )
    expected[ 3 : 6, 0 : 3 ]   = np.array( [ [ 0.0, 1.0, 0.0 ], [ -1.0, 0.0, 0.0 ], [ 0.0, 0.0, -1.0 ] ] )
    expected[ 6 : 9, 3 : 6 ]   = -np.eye( 3 )
    expected[ 21 : 24, 6 : 9 ] = np.eye( 3 )
    expected[ 24 : 27, 9 : 12 ] = np.eye( 3 )
    expected[ 9 : 21, 12 : 24 ] = np.eye( 12 )


    assert G.shape == ( 27, 24 )
    np.testing.assert_allclose( G, expected, atol = TOLERANCE )


def test_continuous_noise_covariance_diagonal() -> None:
    """
    Q_c with the defaults and contacts ( stance, swing, stance, swing ): the squared densities, three per block.
    """


    # pseudo-code:
    # diag = 3 x ( 0.1^2, 0.01^2, 0.001^2, 0.0001^2, 0.01^2, 100^2, 0.01^2, 100^2 )


    Q_c      = ekf_core.compute_continuous_noise_covariance( np.array( [ True, False, True, False ] ), EkfNoise() )
    expected = np.repeat( [ 1e-2, 1e-4, 1e-6, 1e-8, 1e-4, 1e4, 1e-4, 1e4 ], 3 )


    assert Q_c.shape == ( 24, 24 )
    np.testing.assert_allclose( Q_c, np.diag( expected ), rtol = 1e-12, atol = 0.0 )


def test_discrete_process_noise_symmetric_psd_and_values() -> None:
    """
    Q_d = G_c Q_c G_c^T dt, dt = 0.002 s, R = Rz(0.7), all feet in stance: symmetric PSD (27, 27) with the isotropic diagonal.

    Because R sigma^2 I R^T = sigma^2 I, the expected matrix is diagonal: zero for dp,
    sigma_a^2 dt for dv, sigma_g^2 dt for dtheta, sigma_stance^2 dt for each anchor, and
    the bias walks squared times dt.
    """


    # pseudo-code:
    # expected = diag( 0 x3, 0.1^2 dt x3, 0.01^2 dt x3, 0.01^2 dt x12, 0.001^2 dt x3, 0.0001^2 dt x3 )


    dt    = 0.002
    noise = EkfNoise()
    state = get_unit_state( rotation = get_rotation_z( 0.7 ) )
    G     = ekf_core.compute_noise_input_matrix( state )
    Q_c   = ekf_core.compute_continuous_noise_covariance( np.ones( 4, dtype = bool ), noise )
    Q_d   = ekf_core.compute_discrete_process_noise( G, Q_c, dt )


    expected = np.concatenate( [ np.zeros( 3 ), np.full( 3, 0.1**2 * dt ), np.full( 3, 0.01**2 * dt ),
                                 np.full( 12, 0.01**2 * dt ), np.full( 3, 0.001**2 * dt ), np.full( 3, 0.0001**2 * dt ) ] )


    assert Q_d.shape == ( 27, 27 )
    np.testing.assert_allclose( Q_d, Q_d.T, atol = 1e-18 )
    assert np.min( np.linalg.eigvalsh( Q_d ) ) >= -1e-15
    np.testing.assert_allclose( Q_d, np.diag( expected ), atol = 1e-15 )


# ---------------------------------------------------------------------------
# ekf_core: kinematic measurement noise and the stance-only update
# ---------------------------------------------------------------------------


def test_kinematics_measurement_noise_blocks() -> None:
    """
    R_KF,i = sigma_s^2 I + sigma_q^2 J_i J_i^T, sigma_s = 0.01 m, sigma_q = 0.002 rad, J_i = diag( 0.1, 0.2, 0.3 ) m/rad.

    Hand value: 1e-4 + 4e-6 ( 0.01, 0.04, 0.09 ) = ( 1.0004e-4, 1.0016e-4, 1.0036e-4 ) m^2; off-diagonal blocks zero.
    """


    # pseudo-code:
    # R_KF = blockdiag( diag( 1.0004e-4, 1.0016e-4, 1.0036e-4 ) x 4 )


    jacobians = np.tile( np.diag( [ 0.1, 0.2, 0.3 ] ), ( 4, 1, 1 ) )
    R_KF      = ekf_core.compute_kinematics_measurement_noise( jacobians, 0.01, 0.002 )


    np.testing.assert_allclose( R_KF, np.diag( np.tile( [ 1.0004e-4, 1.0016e-4, 1.0036e-4 ], 4 ) ), rtol = 1e-12, atol = 1e-20 )


def test_stance_measurement_indices() -> None:
    """
    Flags ( FL, FR, RL, RR ) = ( 1, 0, 0, 1 ) select rows 0, 1, 2, 9, 10, 11; no stance foot selects none.
    """


    # pseudo-code:
    # rows = [ 0, 1, 2, 9, 10, 11 ]


    np.testing.assert_array_equal( ekf_core.get_stance_measurement_indices( np.array( [ True, False, False, True ] ) ), [ 0, 1, 2, 9, 10, 11 ] )
    assert ekf_core.get_stance_measurement_indices( np.zeros( 4, dtype = bool ) ).size == 0


def test_stance_kinematics_update_by_hand() -> None:
    """
    One stance foot (FL), P = I_27, R = I, p = d_FL = 0, z_FL = ( 0.03, 0, 0 ) m, R_KF = I m^2.

    With s_hat = 0 the rows of H are -e_k on dp and +e_k on dd_FL, so S = H H^T + I = 3 I,
    K = H^T / 3, dx = K r: dp = ( -0.01, 0, 0 ) m, dd_FL = ( 0.01, 0, 0 ) m. Joseph (= standard
    form for the optimal gain): P = I - H^T H / 3, so P[p_x, p_x] = 2/3, P[p_x, dFL_x] = 1/3.
    dtheta = 0, so the reset leaves P unchanged. Tolerance 1e-12.
    """


    # pseudo-code:
    # p = ( -0.01, 0, 0 ) ; d_FL = ( 0.01, 0, 0 ) ; P[ 0, 0 ] = 2/3 ; P[ 0, 9 ] = 1/3 ; other feet unchanged


    state    = get_unit_state()
    measured = np.zeros( ( 4, 3 ) )
    measured[ 0 ] = [ 0.03, 0.0, 0.0 ]
    flags    = np.array( [ True, False, False, False ] )
    updated  = ekf_core.update_state_with_stance_kinematics( state, measured, flags, np.eye( 12 ) )


    np.testing.assert_allclose( updated.position, [ -0.01, 0.0, 0.0 ], atol = 1e-12 )
    np.testing.assert_allclose( updated.foot_positions[ 0 ], [ 0.01, 0.0, 0.0 ], atol = 1e-12 )
    np.testing.assert_allclose( updated.foot_positions[ 1 : ], 0.0, atol = 1e-12 )
    np.testing.assert_allclose( updated.covariance[ 0, 0 ], 2.0 / 3.0, atol = 1e-12 )
    np.testing.assert_allclose( updated.covariance[ 0, 9 ], 1.0 / 3.0, atol = 1e-12 )
    np.testing.assert_allclose( updated.covariance[ 12, 12 ], 1.0, atol = 1e-12 )


def test_stance_kinematics_update_without_stance_is_identity() -> None:
    """
    No foot in stance: the predicted state is returned unchanged.
    """


    # pseudo-code:
    # x+ is x


    state = get_unit_state()


    assert ekf_core.update_state_with_stance_kinematics( state, np.ones( ( 4, 3 ) ), np.zeros( 4, dtype = bool ), np.eye( 12 ) ) is state


def test_stance_kinematics_update_matches_standard_form() -> None:
    """
    Random SPD P (seed 3), two stance feet, consistent measurement plus 1 cm: the covariance equals the standard form P - P H^T S^-1 H P.

    The Joseph form equals the standard form for the optimal gain; dtheta is small but
    nonzero, so the reset G P G^T is applied to the hand-built standard form as well.
    Tolerance 1e-10.
    """


    # pseudo-code:
    # P_std = P - P H^T inverse( H P H^T + N ) H P ; G = I - [ dtheta / 2 ]x ; expected = G P_std G^T


    rng        = np.random.default_rng( 3 )
    A          = rng.normal( size = ( 27, 27 ) ) * 0.1
    P          = A @ A.T + 0.01 * np.eye( 27 )
    state      = replace( get_initial_state( get_rotation_z( 0.4 ), np.tile( [ 0.2, 0.1, -0.3 ], ( 4, 1 ) ), EkfNoise() ), covariance = P )
    flags      = np.array( [ False, True, True, False ] )
    measured   = ekf_core.compute_predicted_foot_positions_body( state ) + 0.01
    N_full     = 1e-4 * np.eye( 12 )
    updated    = ekf_core.update_state_with_stance_kinematics( state, measured, flags, N_full )


    rows  = np.r_[ 3 : 9 ]
    H     = ekf_core.compute_measurement_jacobian( state )[ rows ]
    r     = ( measured - ekf_core.compute_predicted_foot_positions_body( state ) ).reshape( -1 )[ rows ]
    S     = H @ P @ H.T + N_full[ np.ix_( rows, rows ) ]
    K     = P @ H.T @ np.linalg.inv( S )
    P_std = P - P @ H.T @ np.linalg.inv( S ) @ H @ P
    dth   = ( K @ r )[ 6 : 9 ]
    G     = np.eye( 27 )
    G[ 6 : 9, 6 : 9 ] = np.eye( 3 ) - 0.5 * np.array( [ [ 0.0, -dth[ 2 ], dth[ 1 ] ], [ dth[ 2 ], 0.0, -dth[ 0 ] ], [ -dth[ 1 ], dth[ 0 ], 0.0 ] ] )


    np.testing.assert_allclose( updated.covariance, G @ P_std @ G.T, atol = 1e-10 )
    np.testing.assert_allclose( updated.position, state.position + ( K @ r )[ 0 : 3 ], atol = 1e-12 )


# ---------------------------------------------------------------------------
# ekf_core: error reset
# ---------------------------------------------------------------------------


def test_reset_jacobian_and_covariance() -> None:
    """
    The reset Jacobian and reset covariance for a pure yaw correction match the hand values.

    dtheta = ( 0, 0, 0.2 ) rad: G_theta = I - [ ( 0, 0, 0.1 ) ]x = [ [ 1, 0.1, 0 ], [ -0.1, 1, 0 ], [ 0, 0, 1 ] ]; with P = I,
    G P G^T has rotation block diag( 1.01, 1.01, 1 ) and identity elsewhere.
    """


    # pseudo-code:
    # G_theta = [ [ 1, 0.1, 0 ], [ -0.1, 1, 0 ], [ 0, 0, 1 ] ] ; ( G G^T )_theta = diag( 1.01, 1.01, 1 )


    error        = np.zeros( 27 )
    error[ 8 ]   = 0.2
    error[ 0 ]   = 5.0                     # a position error does not enter G
    G            = ekf_core.compute_reset_jacobian( error )
    expected_G   = np.eye( 27 )
    expected_G[ 6 : 9, 6 : 9 ] = [ [ 1.0, 0.1, 0.0 ], [ -0.1, 1.0, 0.0 ], [ 0.0, 0.0, 1.0 ] ]
    expected_P   = np.eye( 27 )
    expected_P[ 6 : 9, 6 : 9 ] = np.diag( [ 1.01, 1.01, 1.0 ] )


    np.testing.assert_allclose( G, expected_G, atol = TOLERANCE )
    np.testing.assert_allclose( ekf_core.compute_reset_covariance( np.eye( 27 ), G ), expected_P, atol = TOLERANCE )


    state = ekf_core.apply_error_reset( get_unit_state(), error )
    np.testing.assert_allclose( state.covariance, expected_P, atol = TOLERANCE )
    np.testing.assert_allclose( state.position, 0.0, atol = TOLERANCE )


# ---------------------------------------------------------------------------
# ekf_core: touchdown and flight
# ---------------------------------------------------------------------------


def test_touchdown_foot_position() -> None:
    """
    The touchdown anchor is p + R z.

    p = ( 1, 2, 0.3 ) m, R = Rz(90 deg), z = ( 0.2, 0.1, -0.3 ) m: R z = ( -0.1, 0.2, -0.3 ), d = ( 0.9, 2.2, 0 ) m.
    """


    # pseudo-code:
    # d = ( 0.9, 2.2, 0.0 )


    state = get_unit_state( position = [ 1.0, 2.0, 0.3 ], rotation = get_rotation_z( np.pi / 2.0 ) )


    np.testing.assert_allclose( ekf_core.compute_touchdown_foot_position( state, np.array( [ 0.2, 0.1, -0.3 ] ) ), [ 0.9, 2.2, 0.0 ], atol = 1e-12 )


def test_touchdown_covariance_by_hand() -> None:
    """
    P = I_27, R = I, z = ( 0.2, 0.1, -0.3 ) m, foot FR (rows 12:15), R_KF = 0.01 I m^2.

    A = [ I on dp, -[z]x on dtheta ], so P[dd, dp] = I, P[dd, dtheta] = -[z]x, P[dd, dd_FL] = 0,
    P[dd, dd] = I + [z]x [z]x^T + 0.01 I = ( 1.01 + |z|^2 ) I - z z^T with |z|^2 = 0.14 m^2.
    """


    # pseudo-code:
    # P[ 12:15, 12:15 ] = 1.15 I - z z^T ; P[ 12:15, 0:3 ] = I ; P[ 12:15, 6:9 ] = -[z]x


    z        = np.array( [ 0.2, 0.1, -0.3 ] )
    z_skew   = np.array( [ [ 0.0, 0.3, 0.1 ], [ -0.3, 0.0, -0.2 ], [ -0.1, 0.2, 0.0 ] ] )
    rebuilt  = ekf_core.compute_touchdown_covariance( np.eye( 27 ), get_unit_state(), z, 1, 0.01 * np.eye( 3 ) )


    np.testing.assert_allclose( rebuilt[ 12 : 15, 12 : 15 ], 1.15 * np.eye( 3 ) - np.outer( z, z ), atol = 1e-12 )
    np.testing.assert_allclose( rebuilt[ 12 : 15, 0 : 3 ], np.eye( 3 ), atol = 1e-12 )
    np.testing.assert_allclose( rebuilt[ 12 : 15, 6 : 9 ], -z_skew, atol = 1e-12 )
    np.testing.assert_allclose( rebuilt[ 12 : 15, 9 : 12 ], 0.0, atol = 1e-12 )
    np.testing.assert_allclose( rebuilt, rebuilt.T, atol = 1e-15 )
    np.testing.assert_allclose( rebuilt[ 9 : 12, 9 : 12 ], np.eye( 3 ), atol = 1e-12 )   # another foot is untouched


def test_update_state_at_touchdown_only_touches_flagged_feet() -> None:
    """
    Only the flagged foot is re-anchored.

    p = ( 1, 0, 0.3 ) m, R = I, touchdown of RL only with z_RL = ( -0.2, 0.1, -0.3 ) m: d_RL = ( 0.8, 0.1, 0 ) m, others unchanged.
    """


    # pseudo-code:
    # d_RL = p + z_RL = ( 0.8, 0.1, 0.0 ) ; P[ RL, dp ] = I


    state    = get_unit_state( position = [ 1.0, 0.0, 0.3 ] )
    measured = np.tile( [ -0.2, 0.1, -0.3 ], ( 4, 1 ) )
    updated  = ekf_core.update_state_at_touchdown( state, measured, np.array( [ False, False, True, False ] ), np.tile( 0.01 * np.eye( 3 ), ( 4, 1, 1 ) ) )


    np.testing.assert_allclose( updated.foot_positions[ 2 ], [ 0.8, 0.1, 0.0 ], atol = 1e-12 )
    np.testing.assert_allclose( updated.foot_positions[ [ 0, 1, 3 ] ], state.foot_positions[ [ 0, 1, 3 ] ], atol = 0.0 )
    np.testing.assert_allclose( updated.covariance[ 15 : 18, 0 : 3 ], np.eye( 3 ), atol = 1e-12 )
    np.testing.assert_allclose( updated.covariance[ 9 : 15, 9 : 15 ], np.eye( 6 ), atol = 0.0 )


def test_flight_hold() -> None:
    """
    The held state has p and d_i of the previous state, and v, R and P of the prediction.
    """


    # pseudo-code:
    # p+ = p_prev ; d+ = d_prev ; v+ = v_pred ; P+ = P_pred


    previous  = get_unit_state( position = [ 1.0, 2.0, 0.3 ] )
    predicted = replace( get_unit_state( position = [ 1.5, 2.0, 0.1 ], rotation = get_rotation_z( 0.1 ) ),
                         velocity = np.array( [ 0.5, 0.0, -0.2 ] ), covariance = 2.0 * np.eye( 27 ) )
    held      = ekf_core.apply_flight_hold( previous, predicted )


    np.testing.assert_allclose( held.position, [ 1.0, 2.0, 0.3 ], atol = 0.0 )
    np.testing.assert_allclose( held.foot_positions, previous.foot_positions, atol = 0.0 )
    np.testing.assert_allclose( held.velocity, [ 0.5, 0.0, -0.2 ], atol = 0.0 )
    np.testing.assert_allclose( held.rotation, get_rotation_z( 0.1 ), atol = 0.0 )
    np.testing.assert_allclose( held.covariance, 2.0 * np.eye( 27 ), atol = 0.0 )


# ---------------------------------------------------------------------------
# contact
# ---------------------------------------------------------------------------


def test_hysteresis() -> None:
    """
    F = ( 25, 12, 12, 5 ) N, previous ( 0, 1, 0, 1 ), F_on = 20 N, F_off = 10 N: ( 1, 1, 0, 0 ).
    """


    # pseudo-code:
    # 25 > 20 -> 1 ; 12 in band -> keep 1 ; 12 in band -> keep 0 ; 5 < 10 -> 0


    flags = contact.is_foot_in_stance_with_hysteresis( np.array( [ 25.0, 12.0, 12.0, 5.0 ] ), np.array( [ False, True, False, True ] ), 20.0, 10.0 )


    np.testing.assert_array_equal( flags, [ True, True, False, False ] )


def test_predicted_foot_velocity() -> None:
    """
    The predicted foot velocity is v + R ( w x r + r_dot ).

    v = ( 0.1, 0, 0 ) m/s, R = I, w_B = ( 0, 0, 1 ) rad/s, r = ( 0.2, 0.1, -0.3 ) m, r_dot = ( 0, 0, 0.05 ) m/s.

    w x r = ( -0.1, 0.2, 0 ), so p_dot = ( 0, 0.2, 0.05 ) m/s; with R = Rz(90 deg) the body part
    ( -0.1, 0.2, 0.05 ) rotates to ( -0.2, -0.1, 0.05 ) and p_dot = ( -0.1, -0.1, 0.05 ) m/s.
    """


    # pseudo-code:
    # p_dot = v + R ( w x r + r_dot )


    r     = np.tile( [ 0.2, 0.1, -0.3 ], ( 4, 1 ) )
    r_dot = np.tile( [ 0.0, 0.0, 0.05 ], ( 4, 1 ) )
    v     = np.array( [ 0.1, 0.0, 0.0 ] )
    w     = np.array( [ 0.0, 0.0, 1.0 ] )


    np.testing.assert_allclose( contact.compute_predicted_foot_velocities_world( v, np.eye( 3 ), w, r, r_dot ), np.tile( [ 0.0, 0.2, 0.05 ], ( 4, 1 ) ), atol = 1e-12 )
    np.testing.assert_allclose( contact.compute_predicted_foot_velocities_world( v, get_rotation_z( np.pi / 2.0 ), w, r, r_dot ), np.tile( [ -0.1, -0.1, 0.05 ], ( 4, 1 ) ), atol = 1e-12 )


def test_slip_statistics_and_gate() -> None:
    """
    The slip statistic is r^T S^-1 r and the slip gate is strict.

    r = ( 0.1, 0, 0 ) m/s with S = 0.01 I gives D^2 = 1; r = ( 0.3, 0.4, 0 ) with S = 0.01 I gives 25. Gate chi^2_3(95 %) = 7.81: strict.
    """


    # pseudo-code:
    # D^2 = ( 1, 25, 1, 25 ) ; slip = c and D^2 > 7.81


    residuals = np.array( [ [ 0.1, 0.0, 0.0 ], [ 0.3, 0.4, 0.0 ], [ 0.1, 0.0, 0.0 ], [ 0.3, 0.4, 0.0 ] ] )
    D2        = contact.compute_slip_statistics( residuals, np.tile( 0.01 * np.eye( 3 ), ( 4, 1, 1 ) ) )


    np.testing.assert_allclose( D2, [ 1.0, 25.0, 1.0, 25.0 ], rtol = 1e-12 )
    np.testing.assert_array_equal( contact.is_foot_slipping( np.array( [ True, True, False, True ] ), np.array( [ 8.0, 7.0, 100.0, 7.81 ] ), 7.81 ),
                                   [ True, False, False, False ] )


def test_chi_square_gate_values() -> None:
    """
    The documented gates are the 95 % chi-square quantiles: 7.81 for 3 and 12.59 for 6 degrees of freedom (scipy, 0.01 tolerance).
    """


    # pseudo-code:
    # chi2.ppf( 0.95, 3 ) ~ 7.8147 ; chi2.ppf( 0.95, 6 ) ~ 12.5916


    stats = pytest.importorskip( "scipy.stats" )


    assert abs( stats.chi2.ppf( 0.95, 3 ) - 7.81 ) < 0.01
    assert abs( stats.chi2.ppf( 0.95, 6 ) - 12.59 ) < 0.01


def test_contact_confidence_is_chi_square_tail() -> None:
    """
    gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), compared with scipy's chi-square survival function (1e-12); zero in swing, one at D^2 = 0.
    """


    # pseudo-code:
    # gamma = c * chi2.sf( D^2, 3 )


    stats = pytest.importorskip( "scipy.stats" )
    D2    = np.array( [ 0.0, 1.0, 7.8147, 4.0 ] )
    flags = np.array( [ True, True, True, False ] )


    np.testing.assert_allclose( contact.compute_contact_confidence( flags, D2 ), flags * stats.chi2.sf( D2, 3 ), atol = 1e-12 )
    assert contact.compute_contact_confidence( flags, D2 )[ 0 ] == pytest.approx( 1.0, abs = 1e-15 )
    assert contact.compute_contact_confidence( flags, D2 )[ 2 ] == pytest.approx( 0.05, abs = 1e-4 )


def test_terrain_valid_touchdown_and_mode() -> None:
    """
    Terrain confidence, valid contacts, touchdown edges and the contact mode match the hand values.

    Terrain: ( 0.9, 0.5, 0.2, 1 ) x ( 1, 0, 1, 1 ) = ( 0.9, 0, 0.2, 1 ). Valid: c ( 1, 1, 0, 1 ), gamma ( 0.6, 0.4, 0.9, 0.5 ), gamma_min 0.5
    -> ( 1, 0, 0, 1 ). Touchdown: c ( 1, 1, 0, 0 ), c_prev ( 0, 1, 1, 0 ) -> ( 1, 0, 0, 0 ). Mode ( 1, 0, 1, 1 ) = 8 + 2 + 1 = 11.
    """


    # pseudo-code:
    # as in the docstring


    np.testing.assert_allclose( contact.compute_terrain_adjusted_confidence( np.array( [ 0.9, 0.5, 0.2, 1.0 ] ), np.array( [ True, False, True, True ] ) ),
                                [ 0.9, 0.0, 0.2, 1.0 ], atol = 0.0 )
    np.testing.assert_array_equal( contact.is_stance_contact_valid( np.array( [ True, True, False, True ] ), np.array( [ 0.6, 0.4, 0.9, 0.5 ] ), 0.5 ),
                                   [ True, False, False, True ] )
    np.testing.assert_array_equal( contact.is_foot_touching_down( np.array( [ True, True, False, False ] ), np.array( [ False, True, True, False ] ) ),
                                   [ True, False, False, False ] )
    assert contact.compute_contact_mode( np.array( [ True, False, True, True ] ) ) == 11
    assert contact.compute_contact_mode( np.ones( 4, dtype = bool ) ) == 15
    assert contact.compute_contact_mode( np.zeros( 4, dtype = bool ) ) == 0


# ---------------------------------------------------------------------------
# odometry_fusion
# ---------------------------------------------------------------------------


def test_time_alignment_and_interpolation() -> None:
    """
    The time gate and the pose interpolation match the hand values.

    | 0.105 - 0.1 | = 5 ms <= 10 ms: aligned; 20 ms is not. Interpolation at t = 0.5 s between t = 0 and 2 s:
    alpha = 0.25, p = ( 0.5, 1, 0 ) m from ( 0, 0, 0 ) to ( 2, 4, 0 ), R = Rz(22.5 deg) from I to Rz(90 deg).
    """


    # pseudo-code:
    # alpha = 0.25 ; p = ( 0.5, 1, 0 ) ; R = Rz( pi / 8 )


    assert odometry_fusion.is_odometry_time_aligned( 0.105, 0.1, 0.01 )
    assert not odometry_fusion.is_odometry_time_aligned( 0.12, 0.1, 0.01 )
    position, rotation = odometry_fusion.compute_interpolated_odometry_pose( np.array( [ 0.0, 2.0 ] ), np.array( [ [ 0.0, 0.0, 0.0 ], [ 2.0, 4.0, 0.0 ] ] ),
                                                                             np.stack( [ np.eye( 3 ), get_rotation_z( np.pi / 2.0 ) ] ), 0.5 )


    np.testing.assert_allclose( position, [ 0.5, 1.0, 0.0 ], atol = 1e-12 )
    np.testing.assert_allclose( rotation, get_rotation_z( np.pi / 8.0 ), atol = 1e-12 )


def test_odometry_pose_and_covariance_in_world() -> None:
    """
    The odometry pose and covariance are rotated into the world frame.

    T_W<-odom = ( Rz(90 deg), ( 1, 0, 0 ) m ), p_odo = ( 1, 0, 0 ) m, R_odo = Rz(30 deg): p_W = ( 1, 1, 0 ) m, R_W = Rz(120 deg).
    Sigma_odo = diag( 1, 4, 9, 0.01, 0.04, 0.09 ) with R_Wo = R_odo = Rz(90 deg): both x and y variances swap,
    giving diag( 4, 1, 9, 0.04, 0.01, 0.09 ).
    """


    # pseudo-code:
    # p_W = R_Wo p + t ; R_W = R_Wo R_odo ; A Sigma A^T with A = blockdiag( R_Wo, R_odo^T )


    transform            = np.eye( 4 )
    transform[ :3, :3 ]  = get_rotation_z( np.pi / 2.0 )
    transform[ :3, 3 ]   = [ 1.0, 0.0, 0.0 ]
    position, rotation   = odometry_fusion.compute_odometry_pose_in_world( transform, np.array( [ 1.0, 0.0, 0.0 ] ), get_rotation_z( np.pi / 6.0 ) )
    covariance           = odometry_fusion.compute_odometry_covariance_in_world( get_rotation_z( np.pi / 2.0 ), get_rotation_z( np.pi / 2.0 ),
                                                                                 np.diag( [ 1.0, 4.0, 9.0, 0.01, 0.04, 0.09 ] ) )


    np.testing.assert_allclose( position, [ 1.0, 1.0, 0.0 ], atol = 1e-12 )
    np.testing.assert_allclose( rotation, get_rotation_z( 2.0 * np.pi / 3.0 ), atol = 1e-12 )
    np.testing.assert_allclose( covariance, np.diag( [ 4.0, 1.0, 9.0, 0.04, 0.01, 0.09 ] ), atol = 1e-12 )


def test_odometry_residual_and_jacobian() -> None:
    """
    The odometry residual and Jacobian match the hand values.

    p = 0, R = I, p_odo = ( 0.1, -0.2, 0.3 ) m, R_odo = Rz(0.1): r = ( 0.1, -0.2, 0.3, 0, 0, 0.1 ). H: I on dp and on dtheta.
    """


    # pseudo-code:
    # r = ( p_odo - p, Log( R^T R_odo ) ) ; H[ 0:3, 0:3 ] = I ; H[ 3:6, 6:9 ] = I


    residual       = odometry_fusion.compute_odometry_residual( get_unit_state(), np.array( [ 0.1, -0.2, 0.3 ] ), get_rotation_z( 0.1 ) )
    H              = odometry_fusion.compute_odometry_jacobian()
    expected_H     = np.zeros( ( 6, 27 ) )
    expected_H[ 0 : 3, 0 : 3 ] = np.eye( 3 )
    expected_H[ 3 : 6, 6 : 9 ] = np.eye( 3 )


    np.testing.assert_allclose( residual, [ 0.1, -0.2, 0.3, 0.0, 0.0, 0.1 ], atol = 1e-12 )
    np.testing.assert_allclose( H, expected_H, atol = 0.0 )


def test_covariance_intersection_information_and_error() -> None:
    """
    The fused information matrix and error match the hand values.

    P = I_27, R_odo = 0.5 I_6, omega = 0.5: Lambda = 0.5 I + 0.5 x 2 on the 6 observed coordinates, i.e. 1.5 there and 0.5 elsewhere;
    dx = Lambda^-1 0.5 H^T 2 r = r / 1.5 on the observed coordinates, zero elsewhere.
    """


    # pseudo-code:
    # Lambda = diag( 1.5 observed, 0.5 otherwise ) ; dx_observed = r / 1.5


    H         = odometry_fusion.compute_odometry_jacobian()
    Lambda    = odometry_fusion.compute_covariance_intersection_information( np.eye( 27 ), H, 0.5 * np.eye( 6 ), 0.5 )
    observed  = np.r_[ 0 : 3, 6 : 9 ]
    expected  = np.full( 27, 0.5 )
    expected[ observed ] = 1.5
    r         = np.array( [ 0.3, -0.6, 0.9, 0.03, 0.0, -0.15 ] )
    dx        = odometry_fusion.compute_covariance_intersection_error( Lambda, H, 0.5 * np.eye( 6 ), r, 0.5 )
    expected_dx = np.zeros( 27 )
    expected_dx[ observed ] = r / 1.5


    np.testing.assert_allclose( Lambda, np.diag( expected ), atol = 1e-12 )
    np.testing.assert_allclose( dx, expected_dx, atol = 1e-12 )


def test_covariance_intersection_weight_symmetric_case() -> None:
    """
    Both criteria choose omega = 0.5 in a symmetric two-dimensional case.

    Two-dimensional full observation, P = diag( 1, 4 ), H = I, R = diag( 4, 1 ): Lambda = diag( 0.25 + 0.75 w, 1 - 0.75 w ) is
    symmetric about w = 0.5, so both criteria give omega* = 0.5 (tolerance 1e-6); omega* stays in [0, 1].
    """


    # pseudo-code:
    # omega* = 0.5 for DETERMINANT and TRACE


    for criterion in odometry_fusion.IntersectionCriterion:
        omega = odometry_fusion.compute_covariance_intersection_weight( np.diag( [ 1.0, 4.0 ] ), np.eye( 2 ), np.diag( [ 4.0, 1.0 ] ), criterion )
        assert 0.0 <= omega <= 1.0
        assert omega == pytest.approx( 0.5, abs = 1e-6 )


def test_covariance_intersection_weight_full_state() -> None:
    """
    P = I_27, R_odo = 0.01 I_6: Lambda( w ) has 6 eigenvalues 100 - 99 w and 21 eigenvalues w.

    DETERMINANT: d/dw [ -6 log( 100 - 99 w ) - 21 log w ] = 0 gives 594 w = 21 ( 100 - 99 w ), w* = 2100 / 2673.
    TRACE: d/dw [ 6 / ( 100 - 99 w ) + 21 / w ] = 0 gives w* = 100 sqrt(21) / ( sqrt(594) + 99 sqrt(21) ). Tolerance 1e-6.
    With R_odo = I_6 the determinant slope at w = 1 is 6 - 27 < 0, so w* is the bound 1 (the odometry is ignored).
    """


    # pseudo-code:
    # w*_det = 2100 / 2673 ; w*_trace = 100 sqrt(21) / ( sqrt(594) + 99 sqrt(21) ) ; w*_det( R = I ) = 1


    H         = odometry_fusion.compute_odometry_jacobian()
    criterion = odometry_fusion.IntersectionCriterion


    assert odometry_fusion.compute_covariance_intersection_weight( np.eye( 27 ), H, 0.01 * np.eye( 6 ), criterion.DETERMINANT ) == pytest.approx( 2100.0 / 2673.0, abs = 1e-6 )
    assert odometry_fusion.compute_covariance_intersection_weight( np.eye( 27 ), H, 0.01 * np.eye( 6 ), criterion.TRACE ) == pytest.approx(
        100.0 * np.sqrt( 21.0 ) / ( np.sqrt( 594.0 ) + 99.0 * np.sqrt( 21.0 ) ), abs = 1e-6 )
    assert odometry_fusion.compute_covariance_intersection_weight( np.eye( 27 ), H, np.eye( 6 ), criterion.DETERMINANT ) == pytest.approx( 1.0, abs = 1e-6 )


def test_odometry_gate() -> None:
    """
    P = I, R_odo = I: S = 2 I; r = ( 1, 1, 0, 0, 0, 0 ) gives D^2 = 1. The gate accepts D^2 <= 12.59 and rejects above it.
    """


    # pseudo-code:
    # D^2 = r^T ( 2 I )^-1 r = 1 ; accepted = D^2 <= chi2


    H = odometry_fusion.compute_odometry_jacobian()


    assert odometry_fusion.compute_odometry_mahalanobis_distance( np.array( [ 1.0, 1.0, 0.0, 0.0, 0.0, 0.0 ] ), H, np.eye( 27 ), np.eye( 6 ) ) == pytest.approx( 1.0, abs = 1e-12 )
    assert odometry_fusion.is_odometry_accepted( 12.59, 12.59 )
    assert not odometry_fusion.is_odometry_accepted( 12.6, 12.59 )


def test_update_state_with_odometry_by_hand() -> None:
    """
    P = I_27, p = 0, R = I, p_odo = ( 0.1, 0, 0 ) m, R_odo = I, R_odo covariance 0.01 I, DETERMINANT: w* = 2100 / 2673.

    Observed coordinates: Lambda = 100 - 99 w = 59400 / 2673, dx = ( 1 - w ) 100 r / Lambda = ( 57300 / 59400 ) r,
    P+ = 2673 / 59400 = 0.045; unobserved: P+ = 1 / w = 2673 / 2100. dtheta = 0, so no reset. D^2 = 0.01 / 1.01 passes
    the 12.59 gate; a gate of 1e-6 rejects and returns the state unchanged. Tolerance 1e-6.
    """


    # pseudo-code:
    # p+ = ( 0.1 x 57300 / 59400, 0, 0 ) ; P+[ p, p ] = 0.045 ; P+[ v, v ] = 2673 / 2100


    state   = get_unit_state()
    fused   = odometry_fusion.update_state_with_odometry( state, np.array( [ 0.1, 0.0, 0.0 ] ), np.eye( 3 ), 0.01 * np.eye( 6 ), 12.59,
                                                          odometry_fusion.IntersectionCriterion.DETERMINANT )
    held    = odometry_fusion.update_state_with_odometry( state, np.array( [ 0.1, 0.0, 0.0 ] ), np.eye( 3 ), 0.01 * np.eye( 6 ), 1e-6,
                                                          odometry_fusion.IntersectionCriterion.DETERMINANT )


    np.testing.assert_allclose( fused.position, [ 0.1 * 57300.0 / 59400.0, 0.0, 0.0 ], atol = 1e-6 )
    np.testing.assert_allclose( np.diag( fused.covariance )[ 0 : 3 ], 0.045, atol = 1e-6 )
    np.testing.assert_allclose( np.diag( fused.covariance )[ 6 : 9 ], 0.045, atol = 1e-6 )
    np.testing.assert_allclose( np.diag( fused.covariance )[ 3 : 6 ], 2673.0 / 2100.0, atol = 1e-6 )
    assert held is state


# ---------------------------------------------------------------------------
# odometry_output
# ---------------------------------------------------------------------------


def test_rigid_body_state_layout() -> None:
    """
    R = Rz(0.3) Ry(0.1), p = ( 1, 2, 0.3 ) m, v = ( 0.5, 0, 0 ) m/s, w_m = ( 0, 0, 0.2 ) rad/s, b_g = 0, q_j = 0..11, q_dot_j = -( 0..11 ) / 10.

    x_rbd[ 0:3 ] = ( yaw, pitch, roll ) = ( 0.3, 0.1, 0 ); [ 3:6 ] = p; [ 6:18 ] = q_j;
    [ 18:21 ] = R w_m = 0.2 ( cos 0.3 sin 0.1, sin 0.3 sin 0.1, cos 0.1 ); [ 21:24 ] = v; [ 24:36 ] = q_dot_j.
    """


    # pseudo-code:
    # x_rbd = ( 0.3, 0.1, 0, 1, 2, 0.3, q_j, 0.2 ( c0.3 s0.1, s0.3 s0.1, c0.1 ), 0.5, 0, 0, q_dot_j )


    rotation = get_rotation_z( 0.3 ) @ get_rotation_y( 0.1 )
    state    = replace( get_unit_state( position = [ 1.0, 2.0, 0.3 ], rotation = rotation ), velocity = np.array( [ 0.5, 0.0, 0.0 ] ) )
    q        = np.arange( 12, dtype = float )
    q_dot    = -np.arange( 12, dtype = float ) / 10.0
    x_rbd    = odometry_output.build_rigid_body_state( state, np.array( [ 0.0, 0.0, 0.2 ] ), q, q_dot )


    assert x_rbd.shape == ( 36, )
    np.testing.assert_allclose( x_rbd[ 0 : 3 ], [ 0.3, 0.1, 0.0 ], atol = 1e-12 )
    np.testing.assert_allclose( x_rbd[ 3 : 6 ], [ 1.0, 2.0, 0.3 ], atol = 0.0 )
    np.testing.assert_allclose( x_rbd[ 6 : 18 ], q, atol = 0.0 )
    np.testing.assert_allclose( x_rbd[ 18 : 21 ], 0.2 * np.array( [ np.cos( 0.3 ) * np.sin( 0.1 ), np.sin( 0.3 ) * np.sin( 0.1 ), np.cos( 0.1 ) ] ), atol = 1e-12 )
    np.testing.assert_allclose( x_rbd[ 21 : 24 ], [ 0.5, 0.0, 0.0 ], atol = 0.0 )
    np.testing.assert_allclose( x_rbd[ 24 : 36 ], q_dot, atol = 0.0 )


def test_base_state_covariance_at_identity() -> None:
    """
    R = I (zero angles), P_thth = diag( 0.01, 0.02, 0.03 ), P_pp = 0.1 I, P_vv = 0.2 I, P_bgbg = 1e-4 I, sigma_g = 0.01, dt = 0.002 s.

    At zero angles E maps ( dx, dy, dz ) to ( yaw, pitch, roll ) = ( dz, dy, dx ): Sigma_theta = diag( 0.03, 0.02, 0.01 ).
    Sigma_omega = ( 1e-4 / 0.002 + 1e-4 ) I = 0.0501 I. Cross blocks zero.
    """


    # pseudo-code:
    # Sigma_b = blockdiag( diag( 0.03, 0.02, 0.01 ), 0.1 I, 0.0501 I, 0.2 I )


    covariance               = np.eye( 27 )
    covariance[ 0 : 3, 0 : 3 ]   = 0.1 * np.eye( 3 )
    covariance[ 3 : 6, 3 : 6 ]   = 0.2 * np.eye( 3 )
    covariance[ 6 : 9, 6 : 9 ]   = np.diag( [ 0.01, 0.02, 0.03 ] )
    covariance[ 24 : 27, 24 : 27 ] = 1e-4 * np.eye( 3 )
    sigma_b = odometry_output.compute_base_state_covariance( replace( get_unit_state(), covariance = covariance ), 0.01, 0.002 )
    expected = np.diag( np.concatenate( [ [ 0.03, 0.02, 0.01 ], np.full( 3, 0.1 ), np.full( 3, 0.0501 ), np.full( 3, 0.2 ) ] ) )


    np.testing.assert_allclose( sigma_b, expected, atol = 1e-12 )


def test_base_state_covariance_euler_jacobian_by_finite_difference() -> None:
    """
    The Euler-angle Jacobian of the base covariance matches a finite difference.

    R = Rz(0.4) Ry(0.3) Rx(0.2): with P_thth = e_k e_k^T, Sigma_theta = E e_k ( E e_k )^T, where E e_k is checked against the
    central difference of zyx( R Exp( h e_k ) ), h = 1e-6 rad, tolerance 1e-8.
    """


    # pseudo-code:
    # column_k = ( zyx( R Exp( h e_k ) ) - zyx( R Exp( -h e_k ) ) ) / 2h, reordered ( yaw, pitch, roll )


    c, s     = np.cos( 0.2 ), np.sin( 0.2 )
    rotation = get_rotation_z( 0.4 ) @ get_rotation_y( 0.3 ) @ np.array( [ [ 1.0, 0.0, 0.0 ], [ 0.0, c, -s ], [ 0.0, s, c ] ] )
    h        = 1e-6
    for k in range( 3 ):
        step       = np.zeros( 3 )
        step[ k ]  = h
        plus       = compute_euler_zyx( rotation @ ekf_core.compute_so3_exp( step ) )[ ::-1 ]
        minus      = compute_euler_zyx( rotation @ ekf_core.compute_so3_exp( -step ) )[ ::-1 ]
        column     = ( plus - minus ) / ( 2.0 * h )
        covariance = np.eye( 27 )
        covariance[ 6 : 9, 6 : 9 ] = np.outer( np.eye( 3 )[ k ], np.eye( 3 )[ k ] )
        sigma_b    = odometry_output.compute_base_state_covariance( replace( get_unit_state( rotation = rotation ), covariance = covariance ), 0.01, 0.002 )


        np.testing.assert_allclose( sigma_b[ 0 : 3, 0 : 3 ], np.outer( column, column ), atol = 1e-8 )


# ---------------------------------------------------------------------------
# ros_conversions (skipped without ROS)
# ---------------------------------------------------------------------------


def test_ros_conversions() -> None:
    """
    The contact-message and external-odometry conversions match the hand values (skipped without ROS).

    Contact message: stamp kept, contact ( 1, 0, 1, 1 ), mode 11. External odometry: stamp 12 s + 5e8 ns = 12.5 s, position ( 1, 2, 3 ) m,
    q = ( cos 45 deg, 0, 0, sin 45 deg ) -> Rz(90 deg), covariance 0..35 row-major -> reshape( 6, 6 ).
    """


    # pseudo-code:
    # as in the docstring


    pytest.importorskip( "nav_msgs.msg" )
    pytest.importorskip( "control_input_msgs.msg" )
    ros_conversions = importlib.import_module( "state_estimation.ros_conversions" )
    odometry_class  = importlib.import_module( "nav_msgs.msg" ).Odometry


    stamp   = ros_conversions.convert_seconds_to_stamp( 3.25 )
    message = ros_conversions.convert_contact_flags_to_message( np.array( [ True, False, True, True ] ), 11, stamp )
    assert message.header.stamp == stamp
    assert message.contact == [ True, False, True, True ]
    assert message.mode == 11


    odometry                       = odometry_class()
    odometry.header.stamp.sec      = 12
    odometry.header.stamp.nanosec  = 500_000_000
    odometry.pose.pose.position.x, odometry.pose.pose.position.y, odometry.pose.pose.position.z = 1.0, 2.0, 3.0
    odometry.pose.pose.orientation.w = np.cos( np.pi / 4.0 )
    odometry.pose.pose.orientation.z = np.sin( np.pi / 4.0 )
    odometry.pose.covariance       = np.arange( 36, dtype = float ).tolist()
    t, position, rotation, covariance = ros_conversions.convert_odometry_message_to_pose( odometry )


    assert t == pytest.approx( 12.5, abs = 1e-9 )
    np.testing.assert_allclose( position, [ 1.0, 2.0, 3.0 ], atol = 0.0 )
    np.testing.assert_allclose( rotation, get_rotation_z( np.pi / 2.0 ), atol = 1e-12 )
    np.testing.assert_allclose( covariance, np.arange( 36, dtype = float ).reshape( 6, 6 ), atol = 0.0 )


if __name__ == "__main__":
    sys.exit( pytest.main( [ __file__, "-q" ] ) )


def test_convert_anchor_transform_to_message() -> None:
    """
    The anchor T_WO becomes odom_frame -> odometry_frame with T_WO's translation and quaternion (contract:se-odometry-anchor-transform-message; skipped without ROS).

    T_WO = ( Rz(90 deg), ( 1, -2, 0.5 ) ): translation ( 1, -2, 0.5 ) m, q = ( cos 45 deg, 0, 0, sin 45 deg ), frames odom -> camera_init, stamp kept.
    """


    # pseudo-code:
    # as in the docstring


    pytest.importorskip( "geometry_msgs.msg" )
    pytest.importorskip( "control_input_msgs.msg" )
    ros_conversions = importlib.import_module( "state_estimation.ros_conversions" )


    transform_world_odom             = np.eye( 4 )
    transform_world_odom[ 0:3, 0:3 ] = np.array( [ [ 0.0, -1.0, 0.0 ], [ 1.0, 0.0, 0.0 ], [ 0.0, 0.0, 1.0 ] ] )
    transform_world_odom[ 0:3, 3 ]   = [ 1.0, -2.0, 0.5 ]
    stamp                            = ros_conversions.convert_seconds_to_stamp( 7.5 )
    message                          = ros_conversions.convert_anchor_transform_to_message( transform_world_odom, stamp, "odom", "camera_init" )


    assert message.header.stamp == stamp
    assert message.header.frame_id == "odom"
    assert message.child_frame_id == "camera_init"
    translation, rotation = message.transform.translation, message.transform.rotation
    np.testing.assert_allclose( [ translation.x, translation.y, translation.z ], [ 1.0, -2.0, 0.5 ] )
    np.testing.assert_allclose( [ rotation.w, rotation.x, rotation.y, rotation.z ], [ np.cos( np.pi / 4.0 ), 0.0, 0.0, np.sin( np.pi / 4.0 ) ], atol = 1e-12 )
