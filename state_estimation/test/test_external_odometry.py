"""Unit tests for the external-odometry blocks (alg:se-compute-odometry-anchor-transform, alg:se-compute-base-pose-from-odometry-body, alg:se-select-external-odometry-covariance, alg:se-update-state-with-odometry-sequential, alg:se-compute-odometry-increment-residual, alg:se-is-odometry-increment-consistent). No ROS."""

import numpy as np

from state_estimation.ekf_core import ERROR_DIM, IDX_P, IDX_TH, IDX_V, EkfState
from state_estimation.odometry_fusion import (
    IntersectionCriterion,
    compute_base_pose_from_odometry_body,
    compute_odometry_anchor_transform,
    compute_odometry_increment_residual,
    compute_odometry_pose_in_world,
    is_odometry_increment_consistent,
    select_external_odometry_covariance,
    update_state_with_odometry,
    update_state_with_odometry_sequential,
)


def rotation_z( angle ):
    """
    Build the rotation about the z axis by an angle.

    Parameters
    ----------
    angle : float
        Rotation angle about z, rad.

    Returns
    -------
    np.ndarray, shape (3, 3)
        Rotation matrix R_z( angle ).
    """
    c, s = np.cos( angle ), np.sin( angle )
    return np.array( [ [ c, -s, 0.0 ], [ s, c, 0.0 ], [ 0.0, 0.0, 1.0 ] ] )


def test_anchor_maps_first_odometry_sample_onto_the_estimate():
    """Check that the anchor transform maps the first odometry pose exactly onto the filter pose."""
    base_position, base_rotation = np.array( [ 1.0, 2.0, 0.3 ] ), rotation_z( 0.4 )
    odom_position, odom_rotation = np.array( [ -0.5, 0.2, 0.0 ] ), rotation_z( -1.1 )
    anchor = compute_odometry_anchor_transform( base_position, base_rotation, np.eye( 4 ), odom_position, odom_rotation )
    position, rotation = compute_odometry_pose_in_world( anchor, odom_position, odom_rotation )
    assert np.allclose( position, base_position ) and np.allclose( rotation, base_rotation )


def test_base_pose_applies_body_to_base_offset():
    """Check that the base pose applies the body-to-base offset in the rotated body frame."""
    transform = np.eye( 4 )
    transform[ :3, 3 ] = [ 0.1, 0.0, 0.0 ]
    position, rotation = compute_base_pose_from_odometry_body( np.zeros( 3 ), rotation_z( np.pi / 2 ), transform )
    assert np.allclose( position, [ 0.0, 0.1, 0.0 ] ) and np.allclose( rotation, rotation_z( np.pi / 2 ) )


def test_covariance_floor_and_fallback():
    """Check that the standard deviations are added to the message covariance and replace a zero covariance."""
    message = np.diag( [ 1.0, 1.0, 1.0, 2.0, 2.0, 2.0 ] )
    assert np.allclose( select_external_odometry_covariance( message, 0.1, 0.2 ), message + np.diag( [ 0.01 ] * 3 + [ 0.04 ] * 3 ) )
    fallback = select_external_odometry_covariance( np.zeros( ( 6, 6 ) ), 0.1, 0.2 )
    assert np.allclose( np.diag( fallback ), [ 0.01 ] * 3 + [ 0.04 ] * 3 )


def get_overconfident_state():
    """
    Build a state whose position and rotation covariance are overconfident.

    Returns
    -------
    EkfState
        Zero state with position and rotation variance 1e-4 and every other error-state variance 0.01.
    """

    # pose std 1 cm and 0.01 rad: the filter's unobservable position and yaw claimed too certain, as on the Go2 trot
    variances                   = np.full( ERROR_DIM, 0.01 )
    variances[ IDX_P ]          = 1e-4
    variances[ IDX_TH ]         = 1e-4
    return EkfState( position = np.zeros( 3 ), velocity = np.zeros( 3 ), rotation = np.eye( 3 ), foot_positions = np.zeros( ( 4, 3 ) ),
                     accel_bias = np.zeros( 3 ), gyro_bias = np.zeros( 3 ), covariance = np.diag( variances ) )


def test_sequential_update_moves_toward_the_odometry_by_the_kalman_weight():
    """Check that the sequential update moves the position by the Kalman weight times the residual."""

    # P_pp = 1e-4, R_pp = 1e-4: K = 1/2 on x, so 0.02 m of residual moves p_x by 0.01 m; P_pp+ = 0.5e-4
    state      = get_overconfident_state()
    covariance = np.diag( [ 1e-4 ] * 3 + [ 1e-4 ] * 3 )
    fused      = update_state_with_odometry_sequential( state, np.array( [ 0.02, 0.0, 0.0 ] ), np.eye( 3 ), covariance )
    assert np.isclose( fused.position[ 0 ], 0.01, atol = 1e-9 )
    assert np.isclose( fused.covariance[ IDX_P, IDX_P ][ 0, 0 ], 0.5e-4, rtol = 1e-6 )


def test_sequential_update_does_not_inflate_unobserved_covariance():
    """Check that the sequential update leaves the velocity covariance unchanged."""
    state      = get_overconfident_state()
    covariance = np.diag( [ 1e-4 ] * 3 + [ 1e-4 ] * 3 )
    fused      = update_state_with_odometry_sequential( state, np.array( [ 0.02, 0.0, 0.0 ] ), rotation_z( 0.01 ), covariance )
    assert np.allclose( fused.covariance[ IDX_V, IDX_V ], state.covariance[ IDX_V, IDX_V ] )


def test_increment_residual_ignores_drift_and_catches_a_jump():
    """Check that the increment residual is zero under a common drift and flags a jump of the odometry."""

    # Filter drifted by 1 m and 0.5 rad of yaw against the odometry, but both moved 0.1 m forward: residual zero
    odometry_previous = ( np.zeros( 3 ), np.eye( 3 ) )
    odometry_current  = ( np.array( [ 0.1, 0.0, 0.0 ] ), np.eye( 3 ) )
    filter_previous   = ( np.array( [ 1.0, 0.0, 0.0 ] ), rotation_z( 0.5 ) )
    filter_current    = ( filter_previous[ 0 ] + rotation_z( 0.5 ) @ np.array( [ 0.1, 0.0, 0.0 ] ), rotation_z( 0.5 ) )
    residual          = compute_odometry_increment_residual( *odometry_previous, *odometry_current, *filter_previous, *filter_current )
    assert np.allclose( residual, 0.0 ) and is_odometry_increment_consistent( residual, 0.05, 0.05 )

    # The odometry jumps 0.3 m sideways and 0.1 rad in yaw in one period: rejected
    jumped   = ( np.array( [ 0.1, 0.3, 0.0 ] ), rotation_z( 0.1 ) )
    residual = compute_odometry_increment_residual( *odometry_previous, *jumped, *filter_previous, *filter_current )
    assert np.allclose( residual, [ 0.0, 0.3, 0.0, 0.0, 0.0, 0.1 ] ) and not is_odometry_increment_consistent( residual, 0.05, 0.05 )


def test_covariance_intersection_gives_an_overconfident_filter_no_weight():
    """Check that covariance intersection gives the odometry no weight against an overconfident filter, unlike the sequential update."""

    # The 2026-12-07 finding: with H P H^T smaller than R_odo, omega* = 1 and the odometry does not move the state;
    # the sequential update moves p_x by K r = 1e-4 / ( 1e-4 + 25e-4 ) * 0.02 m = 0.02 / 26 m
    state      = get_overconfident_state()
    covariance = np.diag( [ 0.05 ** 2 ] * 3 + [ 0.02 ** 2 ] * 3 )
    fused      = update_state_with_odometry( state, np.array( [ 0.02, 0.0, 0.0 ] ), np.eye( 3 ), covariance, 22.46, IntersectionCriterion.DETERMINANT )
    sequential = update_state_with_odometry_sequential( state, np.array( [ 0.02, 0.0, 0.0 ] ), np.eye( 3 ), covariance )
    assert abs( fused.position[ 0 ] ) < 1e-6 and np.isclose( sequential.position[ 0 ], 0.02 / 26.0 )



def test_rejected_yaw_jump_explains_the_anchor_policy_tradeoff():
    """Characterize eq:se-odometry-increment-reference with a persistent source yaw jump."""
    position = np.zeros( 3 )
    rotation = np.eye( 3 )
    jumped_rotation = rotation_z( 0.25 )
    increment = compute_odometry_increment_residual( position, rotation, position, jumped_rotation,
                                                     position, rotation, position, rotation )
    assert not is_odometry_increment_consistent( increment, 0.05, 0.05 )

    # Keeping the anchor but advancing the increment reference admits a constant jump on the next tick.
    next_increment = compute_odometry_increment_residual( position, jumped_rotation, position, jumped_rotation,
                                                          position, rotation, position, rotation )
    assert is_odometry_increment_consistent( next_increment, 0.05, 0.05 )

    # The current policy absorbs the jump into the anchor, leaving the absolute yaw residual zero.
    anchor = compute_odometry_anchor_transform( position, rotation, np.eye( 4 ), position, jumped_rotation )
    _, aligned_rotation = compute_odometry_pose_in_world( anchor, position, jumped_rotation )
    assert np.allclose( anchor[ :3, :3 ], rotation_z( -0.25 ) )
    assert np.allclose( aligned_rotation, rotation )
