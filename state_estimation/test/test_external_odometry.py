"""Unit tests for the external-odometry blocks (alg:se-compute-odometry-anchor-transform, alg:se-compute-base-pose-from-odometry-body, alg:se-select-external-odometry-covariance). No ROS."""

import numpy as np

from state_estimation.odometry_fusion import (
    compute_base_pose_from_odometry_body,
    compute_odometry_anchor_transform,
    compute_odometry_pose_in_world,
    select_external_odometry_covariance,
)


def rotation_z( angle ):
    c, s = np.cos( angle ), np.sin( angle )
    return np.array( [ [ c, -s, 0.0 ], [ s, c, 0.0 ], [ 0.0, 0.0, 1.0 ] ] )


def test_anchor_maps_first_odometry_sample_onto_the_estimate():
    base_position, base_rotation = np.array( [ 1.0, 2.0, 0.3 ] ), rotation_z( 0.4 )
    odom_position, odom_rotation = np.array( [ -0.5, 0.2, 0.0 ] ), rotation_z( -1.1 )
    anchor = compute_odometry_anchor_transform( base_position, base_rotation, np.eye( 4 ), odom_position, odom_rotation )
    position, rotation = compute_odometry_pose_in_world( anchor, odom_position, odom_rotation )
    assert np.allclose( position, base_position ) and np.allclose( rotation, base_rotation )


def test_base_pose_applies_body_to_base_offset():
    transform = np.eye( 4 )
    transform[ :3, 3 ] = [ 0.1, 0.0, 0.0 ]
    position, rotation = compute_base_pose_from_odometry_body( np.zeros( 3 ), rotation_z( np.pi / 2 ), transform )
    assert np.allclose( position, [ 0.0, 0.1, 0.0 ] ) and np.allclose( rotation, rotation_z( np.pi / 2 ) )


def test_covariance_floor_and_fallback():
    message = np.diag( [ 1.0, 1.0, 1.0, 2.0, 2.0, 2.0 ] )
    assert np.allclose( select_external_odometry_covariance( message, 0.1, 0.2 ), message + np.diag( [ 0.01 ] * 3 + [ 0.04 ] * 3 ) )
    fallback = select_external_odometry_covariance( np.zeros( ( 6, 6 ) ), 0.1, 0.2 )
    assert np.allclose( np.diag( fallback ), [ 0.01 ] * 3 + [ 0.04 ] * 3 )
