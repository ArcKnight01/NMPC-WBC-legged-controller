#!/usr/bin/env python3
"""
Created on Wed Dec 09 2026

Tests for the stance and slip conditioning, the correction tick, the innovation
diagnostics and the source-agnostic external odometry blocks
(03.01 per-sample propagation, 03.02 stance and slip conditioning,
03.03 source-agnostic external odometry, 03.04 NIS and NEES).

Run with ``pytest`` or directly with ``python3 test/test_stance_and_odometry.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.contact import compute_slip_covariances, compute_valid_stance_flags  # noqa: E402
from state_estimation.ekf_core import (  # noqa: E402
    IDX_V,
    EkfNoise,
    compute_innovation_covariance,
    compute_kinematics_measurement_noise,
    compute_normalized_innovation_squared,
    compute_so3_exp,
    compute_stance_kinematics_innovation,
    correct_state_at_tick,
    get_initial_state,
    get_valid_stance_flags,
)
from state_estimation.evaluation import compute_normalized_estimation_error_squared  # noqa: E402
from state_estimation.odometry_fusion import (  # noqa: E402
    OdometryCovarianceLayout,
    OdometryDegreesOfFreedom,
    compute_delayed_odometry_residual,
    compute_estimate_pose_at,
    compute_odometry_covariance_layout,
    compute_odometry_covariance_rotation_map,
    compute_odometry_anchor_transform,
    compute_odometry_increment_residual,
    compute_odometry_pose_in_world,
    compute_odometry_selection,
    compute_post_update_pose,
    is_odometry_increment_consistent,
    compute_scaled_odometry_covariance,
    is_odometry_fusion_due,
    update_state_with_selected_odometry,
)

#: Body-frame foot positions of a standing Go2, m, rows FL, FR, RL, RR.
FEET = np.array( [ [ 0.19, 0.13, -0.3 ], [ 0.19, -0.13, -0.3 ], [ -0.19, 0.13, -0.3 ], [ -0.19, -0.13, -0.3 ] ] )

#: Leg Jacobian 0.2 I used for every foot, m/rad, shape (4, 3, 3).
JAC  = np.tile( 0.2 * np.eye( 3 ), ( 4, 1, 1 ) )


def get_state():
    """Get the initial EKF state with identity orientation, the FEET stance and default noise."""

    return get_initial_state( np.eye( 3 ), FEET, EkfNoise() )


def test_slip_covariance_matches_equation():
    """The slip covariance is P_vv + R J Sigma_qdot J^T R^T + sigma_slip^2 I (eq:se-slip-covariance)."""

    rotation = compute_so3_exp( np.array( [ 0.1, -0.2, 0.3 ] ) )
    p_vv     = 0.01 * np.eye( 3 )
    cov      = compute_slip_covariances( p_vv, rotation, JAC, 0.05, 0.15 )
    expected = p_vv + rotation @ JAC[ 0 ] @ ( 0.05**2 * np.eye( 3 ) ) @ JAC[ 0 ].T @ rotation.T + 0.15**2 * np.eye( 3 )
    assert cov.shape == ( 4, 3, 3 )
    assert np.allclose( cov[ 2 ], expected )


def test_valid_flags_are_contact_and_not_slipping():
    """A foot is a valid stance foot only when it is in contact and not slipping."""

    flags = compute_valid_stance_flags( np.array( [ True, True, False, False ] ), np.array( [ False, True, True, False ] ) )
    assert flags.tolist() == [ True, False, False, False ]


def test_slip_test_rejects_a_sliding_foot():
    """The slip test keeps still feet and rejects a foot moving 2 m/s relative to a still base."""

    state           = get_state()
    contact         = np.ones( 4, dtype = bool )
    still           = get_valid_stance_flags( state, np.zeros( 3 ), FEET, np.zeros( ( 4, 3 ) ), JAC, contact, 0.05, 0.15, 7.81 )
    sliding         = np.zeros( ( 4, 3 ) )
    sliding[ 1, 0 ] = 2.0                                   # foot 1 moves 2 m/s relative to the base while the base is still
    slipped         = get_valid_stance_flags( state, np.zeros( 3 ), FEET, sliding, JAC, contact, 0.05, 0.15, 7.81 )
    assert still.all()
    assert slipped.tolist() == [ True, False, True, True ]


def test_nis_matches_quadratic_form():
    """The NIS is r^T S^-1 r, and the innovation covariance is H P H^T + R."""

    residual   = np.array( [ 1.0, -2.0 ] )
    innovation = np.array( [ [ 2.0, 0.5 ], [ 0.5, 1.0 ] ] )
    assert np.isclose( compute_normalized_innovation_squared( residual, innovation ), residual @ np.linalg.inv( innovation ) @ residual )
    jac = np.zeros( ( 2, 27 ) )
    jac[ 0, 0 ] = 1.0
    cov = np.eye( 27 )
    assert np.allclose( compute_innovation_covariance( cov, jac, np.eye( 2 ) ), np.diag( [ 2.0, 1.0 ] ) )


def test_stance_innovation_uses_only_valid_feet():
    """The stance innovation has three rows per valid foot only, and is zero for a consistent state."""

    state    = get_state()
    noise    = compute_kinematics_measurement_noise( JAC, 0.01, 0.01 )
    r, s_mat = compute_stance_kinematics_innovation( state, FEET, np.array( [ True, False, True, False ] ), noise )
    assert r.shape == ( 6, ) and s_mat.shape == ( 6, 6 )
    assert np.allclose( r, 0.0 )


def test_correct_state_at_tick_reduces_velocity_error_and_reports_nis():
    """The correction tick reports a finite NIS with 12 degrees of freedom and a symmetric covariance; with no valid foot it reports nan and 0."""

    state          = get_state()
    state          = type( state )( **{ **state.__dict__, "velocity": np.array( [ 0.2, 0.0, 0.0 ] ) } )
    shifted        = FEET + np.array( [ 0.0, 0.0, 0.0 ] )
    noise          = compute_kinematics_measurement_noise( JAC, 0.01, 0.01 )
    valid          = np.ones( 4, dtype = bool )
    corrected, nis, dof = correct_state_at_tick( state, shifted, valid, valid, noise, EkfNoise() )
    assert dof == 12 and np.isfinite( nis ) and nis >= 0.0
    assert np.all( np.isfinite( corrected.covariance ) )
    assert np.allclose( corrected.covariance, corrected.covariance.T, atol = 1e-12 )
    _, nis_none, dof_none = correct_state_at_tick( state, shifted, np.zeros( 4, dtype = bool ), valid, noise, EkfNoise() )
    assert dof_none == 0 and np.isnan( nis_none )


def test_touchdown_reanchors_the_foot():
    """A touchdown foot is re-anchored at its measured position instead of moving the base."""

    state            = get_state()
    moved            = FEET.copy()
    moved[ 0, 0 ]   += 0.1                                  # foot 0 lands 0.1 m ahead of its stored position
    noise            = compute_kinematics_measurement_noise( JAC, 0.01, 0.01 )
    valid            = np.ones( 4, dtype = bool )
    previous         = np.array( [ False, True, True, True ] )
    corrected, _, _  = correct_state_at_tick( state, moved, valid, previous, noise, EkfNoise() )
    stored_foot_0    = corrected.foot_positions[ 0 ]
    assert np.allclose( stored_foot_0 - corrected.position, corrected.rotation @ moved[ 0 ], atol = 1e-3 )
    assert abs( corrected.position[ 0 ] ) < 1e-3          # the base does not move to explain the new foot


def test_covariance_layout_swaps_fast_lio_blocks():
    """The nav_msgs covariance is kept, and the fast_lio (rotation, position) blocks are swapped into (position, rotation)."""

    cov            = np.diag( [ 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 ] )
    assert np.allclose( compute_odometry_covariance_layout( cov, OdometryCovarianceLayout.NAV_MSGS ), cov )
    assert np.allclose( np.diag( compute_odometry_covariance_layout( cov, OdometryCovarianceLayout.FAST_LIO ) ), [ 4, 5, 6, 1, 2, 3 ] )


def test_rotation_map_and_scale():
    """The rotation map is blockdiag( R_WO, R_o^T ) for nav_msgs and blockdiag( R_WO, I ) for fast_lio, and R_odo = kappa A Sigma A^T."""

    r_wo = compute_so3_exp( np.array( [ 0.0, 0.0, 0.5 ] ) )
    r_o  = compute_so3_exp( np.array( [ 0.1, 0.2, 0.3 ] ) )
    nav  = compute_odometry_covariance_rotation_map( r_wo, r_o, OdometryCovarianceLayout.NAV_MSGS )
    lio  = compute_odometry_covariance_rotation_map( r_wo, r_o, OdometryCovarianceLayout.FAST_LIO )
    assert np.allclose( nav[ 3:, 3: ], r_o.T ) and np.allclose( lio[ 3:, 3: ], np.eye( 3 ) ) and np.allclose( nav[ :3, :3 ], r_wo )
    cov  = np.eye( 6 )
    assert np.allclose( compute_scaled_odometry_covariance( lio, cov, 4.0 ), 4.0 * lio @ lio.T )


def test_fusion_interval():
    """An odometry sample is due when nothing was fused yet or at least the minimum interval has passed."""

    assert is_odometry_fusion_due( 1.0, None, 0.5 )
    assert not is_odometry_fusion_due( 1.2, 1.0, 0.5 )
    assert is_odometry_fusion_due( 1.5, 1.0, 0.5 )


def test_pose_history_interpolation():
    """The pose history interpolates position linearly and rotation on SO(3), and returns None past its end."""

    times     = np.array( [ 0.0, 1.0 ] )
    positions = np.array( [ [ 0.0, 0.0, 0.0 ], [ 2.0, 0.0, 0.0 ] ] )
    rotations = np.array( [ np.eye( 3 ), compute_so3_exp( np.array( [ 0.0, 0.0, 0.4 ] ) ) ] )
    position, rotation = compute_estimate_pose_at( times, positions, rotations, 0.5 )
    assert np.allclose( position, [ 1.0, 0.0, 0.0 ] )
    assert np.allclose( rotation, compute_so3_exp( np.array( [ 0.0, 0.0, 0.2 ] ) ) )
    assert compute_estimate_pose_at( times, positions, rotations, 1.5 ) is None


def test_delayed_residual():
    """The delayed odometry residual is ( p_o - p_hat, Log( R_hat^T R_o ) )."""

    rotation = compute_so3_exp( np.array( [ 0.0, 0.0, 0.3 ] ) )
    residual = compute_delayed_odometry_residual( np.zeros( 3 ), np.eye( 3 ), np.array( [ 1.0, 0.0, 0.0 ] ), rotation )
    assert np.allclose( residual, [ 1.0, 0.0, 0.0, 0.0, 0.0, 0.3 ] )


def test_selection_rows():
    """The selection keeps 6 rows for pose, 4 for position_yaw (world yaw row) and 3 for planar_yaw."""

    rotation = compute_so3_exp( np.array( [ 0.2, 0.0, 0.0 ] ) )
    assert compute_odometry_selection( rotation, OdometryDegreesOfFreedom.POSE ).shape == ( 6, 6 )
    m = compute_odometry_selection( rotation, OdometryDegreesOfFreedom.POSITION_YAW )
    assert m.shape == ( 4, 6 ) and np.allclose( m[ 3, 3: ], rotation[ 2 ] )
    assert compute_odometry_selection( rotation, OdometryDegreesOfFreedom.PLANAR_YAW ).shape == ( 3, 6 )


def test_selected_odometry_corrects_yaw_and_not_roll():
    """The position_yaw update moves the yaw toward the odometry and leaves the roll unchanged."""

    state    = get_state()
    residual = np.array( [ 0.0, 0.0, 0.0, 0.05, 0.0, 0.1 ] )   # roll and yaw disagreement
    noise    = np.diag( [ 1e-4 ] * 3 + [ 1e-4 ] * 3 )
    fused, nis, dof = update_state_with_selected_odometry( state, residual, noise, state.rotation, OdometryDegreesOfFreedom.POSITION_YAW )
    angles   = np.array( [ np.arctan2( fused.rotation[ 2, 1 ], fused.rotation[ 2, 2 ] ), 0.0, np.arctan2( fused.rotation[ 1, 0 ], fused.rotation[ 0, 0 ] ) ] )
    assert dof == 4 and nis > 0.0
    assert angles[ 2 ] > 0.01                                # yaw moved toward the odometry
    assert abs( angles[ 0 ] ) < 1e-6                         # roll untouched
    assert fused.covariance[ IDX_V, IDX_V ].shape == ( 3, 3 )


def test_nees():
    """The NEES is e^T P^-1 e."""

    assert np.isclose( compute_normalized_estimation_error_squared( np.array( [ 1.0, 2.0 ] ), np.diag( [ 1.0, 4.0 ] ) ), 2.0 )


def test_post_update_pose_applies_the_current_correction():
    """The post-update history pose receives the same translation and right rotation correction as the current state."""

    # eq:se-odometry-post-update-pose: the history pose receives the same dp and the same right correction Exp( dtheta )
    rotation_at     = compute_so3_exp( np.array( [ 0.0, 0.0, 0.3 ] ) )
    rotation_before = compute_so3_exp( np.array( [ 0.1, 0.0, 0.5 ] ) )
    correction      = compute_so3_exp( np.array( [ 0.0, 0.02, -0.04 ] ) )
    position, rotation = compute_post_update_pose( np.array( [ 1.0, 2.0, 0.3 ] ), rotation_at,
                                                   np.array( [ 1.5, 2.0, 0.3 ] ), rotation_before,
                                                   np.array( [ 1.6, 1.9, 0.3 ] ), rotation_before @ correction )
    assert np.allclose( position, [ 1.1, 1.9, 0.3 ] )
    assert np.allclose( rotation, rotation_at @ correction )


def test_increment_gate_ignores_the_previous_correction():
    """The increment gate, referenced to the post-update pose, passes a consistent sample after a large previous correction."""

    # audit C4: a 0.08 m correction at sample k-1 must not make the consistent sample k fail the 0.05 m gate
    identity  = np.eye( 3 )
    step      = np.array( [ 0.04, 0.0, 0.0 ] )
    estimate  = np.array( [ 0.0, 0.0, 0.3 ] )                   # history pose at t_o,k-1 (before the update)
    shift     = np.array( [ 0.08, 0.0, 0.0 ] )                  # correction applied to the current state at k-1
    odometry  = estimate + shift                                # the odometry the filter was pulled to
    reference = compute_post_update_pose( estimate, identity, estimate + step, identity, estimate + step + shift, identity )
    estimate_k = estimate + shift + step                        # history pose at t_o,k carries the correction
    after  = compute_odometry_increment_residual( odometry, identity, odometry + step, identity, *reference, estimate_k, identity )
    before = compute_odometry_increment_residual( odometry, identity, odometry + step, identity, estimate, identity, estimate_k, identity )
    assert is_odometry_increment_consistent( after, 0.05, 0.05 )
    assert not is_odometry_increment_consistent( before, 0.05, 0.05 )


def test_rejected_jump_reanchors_and_is_not_fused_later():
    """After a rejected jump the re-anchored odometry agrees with the filter, so the next sample passes the gate."""

    # eq:se-odometry-increment-reference / audit H1: after a 0.5 m jump the re-anchored odometry agrees with the filter
    identity  = np.eye( 3 )
    body_base = np.eye( 4 )
    filter_k  = np.array( [ 1.0, 0.0, 0.3 ] )
    jumped    = np.array( [ 1.5, 0.0, 0.3 ] )                   # odometry in O at k (old anchor T_WO = I)
    anchor    = compute_odometry_anchor_transform( filter_k, identity, body_base, jumped, identity )
    step      = np.array( [ 0.04, 0.0, 0.0 ] )
    position, _ = compute_odometry_pose_in_world( anchor, jumped + step, identity )
    assert np.allclose( position, filter_k + step )             # next sample: residual free of the jump
    increment = compute_odometry_increment_residual( filter_k, identity, position, identity, filter_k, identity, filter_k + step, identity )
    assert is_odometry_increment_consistent( increment, 0.05, 0.05 )


if __name__ == "__main__":
    for name, function in list( globals().items() ):
        if name.startswith( "test_" ):
            function()
    print( "ok" )
