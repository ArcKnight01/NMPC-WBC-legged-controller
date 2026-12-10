#!/usr/bin/env python3
"""
Created on Tue Dec 01 17:50:12 2026

Tests for the Go2 robot model (names, URDF loading, forward and inverse kinematics, rolling contact).

The URDF tests need Pinocchio and the go2_description package (a sourced
workspace); they are skipped otherwise. The rolling-contact tests need NumPy only.
The inverse-kinematics tests round-trip through the Pinocchio forward kinematics.

Run with ``pytest`` or directly with ``python3 test/test_robot_model.py``.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ElementTree

import numpy as np
import pytest

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation.ekf_core import EkfNoise, apply_rolling_foot_motion, get_initial_state  # noqa: E402
from state_estimation.robot_model.go2_constants import (  # noqa: E402
    BASE_LINK,
    DESCRIPTION_PACKAGE,
    FOOT_FRAME_NAMES,
    FOOT_NAMES,
    FOOT_RADIUS,
    JOINT_LOWER_LIMITS,
    JOINT_NAMES,
    JOINT_UPPER_LIMITS,
    LEG_JOINT_TYPES,
    NUM_FEET,
    THIGH_LENGTH,
    URDF_RELATIVE_PATH,
)
from state_estimation.robot_model.inverse_kinematics import compute_foot_joint_angles, compute_hip_position_body, compute_leg_joint_angles  # noqa: E402
from state_estimation.robot_model.rolling_contact import compute_rolling_foot_center_velocities_body  # noqa: E402

try:   # the URDF tests need Pinocchio and a sourced go2_description
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    from state_estimation.robot_model.forward_kinematics import compute_foot_angular_velocities_body, compute_foot_positions_body
    from state_estimation.robot_model.urdf_model import LegKinematicsModel, load_leg_kinematics_model
    HAS_PINOCCHIO = True
except ImportError:
    HAS_PINOCCHIO = False


def get_urdf_path() -> str:
    """
    Get the installed Go2 URDF, or skip the test if it is not available.

    Returns
    -------
    str
        Absolute path of the Go2 URDF in the go2_description share directory.
    """


    # pseudo-code:
    # skip if Pinocchio or ament_index_python is missing
    # share = share directory of DESCRIPTION_PACKAGE, skip if not installed
    # return share / URDF_RELATIVE_PATH


    if not HAS_PINOCCHIO:
        pytest.skip( "Pinocchio or ament_index_python is not available" )
    try:
        share = get_package_share_directory( DESCRIPTION_PACKAGE )
    except PackageNotFoundError:
        pytest.skip( f"{DESCRIPTION_PACKAGE} is not installed in the sourced workspace" )


    return os.path.join( share, URDF_RELATIVE_PATH )


def test_names_are_consistent() -> None:
    """
    The foot, foot-frame, joint and base-link names have the expected values and order.
    """


    # pseudo-code:
    # expect feet FL, FR, RL, RR and their *_foot frames
    # expect 12 joints, the first three hip, thigh, calf of FL
    # expect base link "base"


    assert FOOT_NAMES == ( "FL", "FR", "RL", "RR" )
    assert NUM_FEET == 4
    assert FOOT_FRAME_NAMES == ( "FL_foot", "FR_foot", "RL_foot", "RR_foot" )
    assert len( JOINT_NAMES ) == 12
    assert JOINT_NAMES[ :3 ] == ( "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint" )
    assert BASE_LINK == "base"


def test_urdf_matches_constants() -> None:
    """
    The URDF joint order, base link and foot-sphere radius match go2_constants.
    """


    # pseudo-code:
    # model = Pinocchio model of the URDF
    # expect model joint names (after the universe joint) = JOINT_NAMES
    # expect the URDF to have link BASE_LINK
    # expect every foot frame's collision sphere radius = FOOT_RADIUS


    urdf  = get_urdf_path()
    model = load_leg_kinematics_model( urdf )


    assert tuple( model.model.names[ j ] for j in range( 1, model.model.njoints ) ) == JOINT_NAMES


    root = ElementTree.parse( urdf ).getroot()


    assert root.find( f"link[@name='{BASE_LINK}']" ) is not None
    for frame in FOOT_FRAME_NAMES:
        sphere = root.find( f"link[@name='{frame}']/collision/geometry/sphere" )
        assert float( sphere.get( "radius" ) ) == FOOT_RADIUS


def test_urdf_joint_limits_match_constants() -> None:
    """
    JOINT_LOWER_LIMITS and JOINT_UPPER_LIMITS match the URDF joint limits on every leg.
    """


    # pseudo-code:
    # for each joint: k = index of its type (hip, thigh, calf)
    #     expect URDF lower = JOINT_LOWER_LIMITS[ k ], URDF upper = JOINT_UPPER_LIMITS[ k ]


    root = ElementTree.parse( get_urdf_path() ).getroot()


    for name in JOINT_NAMES:
        limit = root.find( f"joint[@name='{name}']/limit" )
        k     = LEG_JOINT_TYPES.index( name.split( "_" )[ 1 ] )
        assert float( limit.get( "lower" ) ) == JOINT_LOWER_LIMITS[ k ]
        assert float( limit.get( "upper" ) ) == JOINT_UPPER_LIMITS[ k ]


def test_forward_kinematics_at_zero_angles() -> None:
    """
    At zero joint angles every foot is 0.426 m straight below its thigh joint.

    The expected feet are the hip and thigh offsets, x = +-0.1934 m and
    y = +-0.1420 m, with the leg straight down by thigh 0.213 m + calf 0.213 m
    = 0.426 m.
    """


    # pseudo-code:
    # feet = forward kinematics with every joint at 0
    # expect feet = ( +-0.1934, +-0.1420, -0.426 ) in FL, FR, RL, RR order


    urdf  = get_urdf_path()   # skips before the Pinocchio names are looked up
    model = load_leg_kinematics_model( urdf )
    feet  = compute_foot_positions_body( model, { name : 0.0 for name in JOINT_NAMES } )


    # all joints at zero: hip offset + thigh offset, legs straight down (thigh 0.213 m + calf 0.213 m)
    expected = np.array( [ [ 0.1934, 0.1420, -0.426 ], [ 0.1934, -0.1420, -0.426 ],
                           [ -0.1934, 0.1420, -0.426 ], [ -0.1934, -0.1420, -0.426 ] ] )


    assert np.allclose( feet, expected, atol = 1e-9 )


def test_foot_angular_velocity_of_a_calf_joint() -> None:
    """
    A calf joint rate gives that foot an angular velocity about the base y axis only.

    At zero hip angle the calf joint axis is the base y axis, so a 2 rad/s FL
    calf rate gives the FL foot ( 0, 2, 0 ) rad/s and the other feet zero.
    """


    # pseudo-code:
    # w = foot angular velocities at zero angles with q_dot( FL_calf ) = 2 rad/s
    # expect w_FL = ( 0, 2, 0 ), w_others = 0


    urdf   = get_urdf_path()   # skips before the Pinocchio names are looked up
    model  = load_leg_kinematics_model( urdf )
    angles = { name : 0.0 for name in JOINT_NAMES }
    rates  = { "FL_calf_joint" : 2.0 }
    omega  = compute_foot_angular_velocities_body( model, angles, rates )


    # the calf joint axis is the base y axis at zero hip angle; other feet do not rotate
    assert np.allclose( omega[ 0 ], [ 0.0, 2.0, 0.0 ], atol = 1e-12 )
    assert np.allclose( omega[ 1: ], 0.0, atol = 1e-12 )


def compute_feet_from_angles( model : LegKinematicsModel, angles : np.ndarray ) -> np.ndarray:
    """
    Compute the Pinocchio forward kinematics of a (4, 3) angle array in the base frame.

    Parameters
    ----------
    model : LegKinematicsModel
        Pinocchio leg kinematics model of the URDF.
    angles : array_like, shape (4, 3)
        Joint angles per leg (hip, thigh, calf) in JOINT_NAMES order, rad.

    Returns
    -------
    ndarray, shape (4, 3)
        Foot positions in the base frame, m.
    """


    # pseudo-code:
    # feet = FK( model, { JOINT_NAMES[ j ] : angles.ravel()[ j ] } )


    return compute_foot_positions_body( model, dict( zip( JOINT_NAMES, np.asarray( angles ).ravel() ) ) )


def compute_hip_plane_height( angles : np.ndarray ) -> np.ndarray:
    """
    Compute u_z per leg: the foot height below the thigh joint in the leg plane.

    Parameters
    ----------
    angles : array_like, shape (4, 3)
        Joint angles per leg (hip, thigh, calf), rad.

    Returns
    -------
    ndarray, shape (4,)
        u_z, m (negative = foot below the hip).
    """


    # pseudo-code:
    # u_z = -L cos( q_thigh ) - L cos( q_thigh + q_calf ), L = THIGH_LENGTH


    thigh, calf = angles[ :, 1 ], angles[ :, 2 ]


    return -THIGH_LENGTH * np.cos( thigh ) - THIGH_LENGTH * np.cos( thigh + calf )


def test_inverse_kinematics_round_trip_across_the_joint_ranges() -> None:
    """
    Random joint angles -> forward kinematics -> inverse kinematics returns the angles.
    """


    # pseudo-code:
    # repeat 500 times:
    #     q = uniform within the joint limits for four legs
    #     q_solved, exact = IK( FK( q ) )
    #     expect q_solved within the limits
    #     expect FK( q_solved ) = FK( q ) on the exact legs
    #     below = legs with u_z < -0.02 m and q_calf < -0.9 rad (walking branch)
    #     expect exact and q_solved = q on below
    # expect more than 500 legs on the walking branch in total


    urdf   = get_urdf_path()   # skips before the Pinocchio names are looked up
    model  = load_leg_kinematics_model( urdf )
    rng    = np.random.default_rng( 0 )
    lower  = np.array( JOINT_LOWER_LIMITS )
    upper  = np.array( JOINT_UPPER_LIMITS )
    tested = 0


    for _ in range( 500 ):
        angles        = rng.uniform( lower, upper, size = ( NUM_FEET, 3 ) )
        feet          = compute_feet_from_angles( model, angles )
        solved, exact = compute_foot_joint_angles( feet )

        # every answer is commandable; exact answers reproduce the foot position
        assert np.all( solved >= lower - 1e-12 ) and np.all( solved <= upper + 1e-12 )
        if np.any( exact ):
            assert np.allclose( compute_feet_from_angles( model, solved )[ exact ], feet[ exact ], atol = 1e-9 )

        # on the returned branch (foot below the hip, away from the straight-leg singularity) the angles are unique
        below = ( compute_hip_plane_height( angles ) < -0.02 ) & ( angles[ :, 2 ] < -0.9 )
        assert np.all( exact[ below ] )
        assert np.allclose( solved[ below ], angles[ below ], atol = 1e-7 )
        tested += int( np.sum( below ) )


    assert tested > 500   # most of the sampled legs are on the walking branch


def test_inverse_kinematics_round_trip_over_a_foot_workspace_grid() -> None:
    """
    Foot positions on a grid around the standing foot are reached exactly by every leg.

    The grid is +-0.08 m fore-aft, +-0.06 m sideways and -0.03 to +0.08 m
    vertical around the standing foot (thigh 0.8 rad, calf -1.5 rad).
    """


    # pseudo-code:
    # for each leg:
    #     p_0 = FK( thigh 0.8, calf -1.5 ) of the leg
    #     for every grid offset ( dx, dy, dz ):
    #         q, exact = IK( p_0 + ( dx, dy, dz ), leg )
    #         expect exact and FK( q ) = p_0 + ( dx, dy, dz )


    urdf  = get_urdf_path()   # skips before the Pinocchio names are looked up
    model = load_leg_kinematics_model( urdf )


    for leg in range( NUM_FEET ):
        hip     = compute_hip_position_body( leg )
        nominal = compute_feet_from_angles( model, np.tile( [ 0.0, 0.8, -1.5 ], ( NUM_FEET, 1 ) ) )[ leg ]

        # +-0.08 m fore-aft, +-0.06 m sideways, -0.03..+0.08 m vertical around a standing foot (thigh 0.8, calf -1.5);
        # lower or further out needs a knee straighter than the calf limit (-0.838 rad, reach 0.389 m)
        for dx in np.linspace( -0.08, 0.08, 9 ):
            for dy in np.linspace( -0.06, 0.06, 5 ):
                for dz in np.linspace( -0.03, 0.08, 6 ):
                    target        = nominal + [ dx, dy, dz ]
                    angles, exact = compute_leg_joint_angles( target, leg )
                    assert exact, ( leg, target - hip )
                    full        = np.zeros( ( NUM_FEET, 3 ) )
                    full[ leg ] = angles
                    assert np.allclose( compute_feet_from_angles( model, full )[ leg ], target, atol = 1e-9 )


def test_inverse_kinematics_flags_unreachable_targets() -> None:
    """
    Targets out of reach come back within the limits and flagged as not exact.

    The targets are beyond the straight leg (0.6 m > 0.426 m), at the straight
    leg itself (q_calf = 0 is past the calf limit), and closer to the hip axis
    than the thigh offset.
    """


    # pseudo-code:
    # for each unreachable target:
    #     q, exact = IK( target, FL )
    #     expect not exact and q within the joint limits


    lower, upper = np.array( JOINT_LOWER_LIMITS ), np.array( JOINT_UPPER_LIMITS )


    for target in ( [ 0.1934, 0.142, -0.6 ],        # beyond the straight leg (0.426 m)
                    [ 0.1934, 0.142, -0.426 ],      # the straight leg itself: q_calf = 0 is past the calf limit
                    [ 0.1934, 0.0465, -0.05 ] ):    # closer to the hip axis than the thigh offset
        angles, exact = compute_leg_joint_angles( np.array( target ), 0 )
        assert not exact
        assert np.all( angles >= lower ) and np.all( angles <= upper )


def test_rolling_centre_velocity_for_pure_pitch() -> None:
    """
    A sphere pitching on flat ground moves its centre forward at omega times radius.

    Each foot rolls at 3 rad/s about the base y axis with the 0.02 m foot
    radius, so v_c = 3 y x 0.02 z = 0.06 x m/s.
    """


    # pseudo-code:
    # w_i = ( 0, 3, 0 ) for every foot, base level and not rotating
    # expect v_c,i = w_i x ( r z ) = ( 0.06, 0, 0 )


    rotation = np.eye( 3 )
    omega    = np.zeros( ( 4, 3 ) )
    omega[ :, 1 ] = 3.0   # each foot rolls forward about the base y axis


    v = compute_rolling_foot_center_velocities_body( np.zeros( 3 ), omega, rotation, FOOT_RADIUS )


    # v_c = w x ( r z ) = 3 y x 0.02 z = 0.06 x
    assert np.allclose( v, [ [ 0.06, 0.0, 0.0 ] ] * 4 )


def test_rolling_centre_does_not_move_for_spin_about_the_normal() -> None:
    """
    Spinning about the ground normal does not move the sphere centre.
    """


    # pseudo-code:
    # w_base = ( 0, 0, 1.5 ), feet not rotating relative to the base, base level
    # expect v_c = w x ( r z ) = 0


    v = compute_rolling_foot_center_velocities_body( np.array( [ 0.0, 0.0, 1.5 ] ), np.zeros( ( 4, 3 ) ), np.eye( 3 ), FOOT_RADIUS )


    assert np.allclose( v, 0.0 )


def test_rolling_motion_moves_stance_feet_only() -> None:
    """
    apply_rolling_foot_motion moves the stance feet and leaves the swing feet.

    The stance feet move by 0.1 m/s x 0.01 s = 0.001 m along x; the covariance
    is not changed.
    """


    # pseudo-code:
    # v_i = ( 0.1, 0, 0 ) for every foot, contact = ( True, False, False, True ), dt = 0.01 s
    # delta = feet after - feet before
    # expect delta = ( 0.001, 0, 0 ) on stance feet, 0 on swing feet, P unchanged


    feet_body = np.array( [ [ 0.19, 0.14, -0.3 ], [ 0.19, -0.14, -0.3 ], [ -0.19, 0.14, -0.3 ], [ -0.19, -0.14, -0.3 ] ] )
    state     = get_initial_state( np.eye( 3 ), feet_body, EkfNoise() )
    velocity  = np.tile( [ 0.1, 0.0, 0.0 ], ( 4, 1 ) )
    contact   = np.array( [ True, False, False, True ] )


    moved = apply_rolling_foot_motion( state, velocity, contact, 0.01 )
    delta = moved.foot_positions - state.foot_positions


    assert np.allclose( delta[ [ 0, 3 ] ], [ 0.001, 0.0, 0.0 ] )
    assert np.allclose( delta[ [ 1, 2 ] ], 0.0 )
    assert np.array_equal( moved.covariance, state.covariance )


def test_hip_positions_match_the_urdf() -> None:
    """
    compute_hip_position_body matches the URDF hip joint origins in the base frame, order FOOT_NAMES.
    """


    # pseudo-code:
    # urdf_i = translation of joint <foot_i>_hip_joint in the Pinocchio model
    # hip_i  = compute_hip_position_body( i )
    # expect hip_i = urdf_i for every leg


    urdf  = get_urdf_path()   # skips before the Pinocchio names are looked up
    model = load_leg_kinematics_model( urdf ).model
    urdf  = np.array( [ model.jointPlacements[ model.getJointId( f"{foot}_hip_joint" ) ].translation for foot in FOOT_NAMES ] )
    hips  = np.array( [ compute_hip_position_body( i ) for i in range( NUM_FEET ) ] )


    assert np.allclose( hips, urdf, atol = 1e-9 )


if __name__ == "__main__":
    sys.exit( pytest.main( [ __file__, "-q" ] ) )


def test_leg_jacobians_match_finite_differences() -> None:
    """
    The leg Jacobian J_j,i of eq:se-leg-jacobian matches central differences of the forward kinematics, and r_dot = J q_dot.
    """


    # pseudo-code:
    # q = a bent stance posture ; J = compute_leg_jacobians_body( q )
    # J_fd[ :, c ] = ( r( q + h e_c ) - r( q - h e_c ) ) / 2 h  for each joint c of foot i
    # expect J close to J_fd ; expect compute_foot_velocities_body( q, q_dot ) close to J q_dot


    from state_estimation.robot_model.forward_kinematics import (
        compute_foot_positions_body, compute_foot_velocities_body, compute_leg_jacobians_body,
    )
    from state_estimation.robot_model.go2_constants import JOINT_NAMES
    model      = load_leg_kinematics_model( get_urdf_path() )
    rng        = np.random.default_rng( 3 )
    positions  = dict( zip( JOINT_NAMES, np.tile( [ 0.1, 0.8, -1.5 ], 4 ) + 0.1 * rng.standard_normal( 12 ) ) )
    velocities = dict( zip( JOINT_NAMES, rng.standard_normal( 12 ) ) )
    jacobians  = compute_leg_jacobians_body( model, positions )
    step       = 1e-6
    for foot_index in range( 4 ):
        for column in range( 3 ):
            name                   = JOINT_NAMES[ 3 * foot_index + column ]
            plus, minus            = dict( positions ), dict( positions )
            plus[ name ]          += step
            minus[ name ]         -= step
            difference             = ( compute_foot_positions_body( model, plus )[ foot_index ] - compute_foot_positions_body( model, minus )[ foot_index ] ) / ( 2 * step )
            assert np.allclose( jacobians[ foot_index ][ :, column ], difference, atol = 1e-6 )
    joint_rates = np.array( [ velocities[ name ] for name in JOINT_NAMES ] ).reshape( 4, 3 )
    expected    = np.einsum( "ijk,ik->ij", jacobians, joint_rates )
    assert np.allclose( compute_foot_velocities_body( model, positions, velocities ), expected, atol = 1e-9 )
