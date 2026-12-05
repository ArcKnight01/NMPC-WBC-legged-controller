#!/usr/bin/env python3
"""
Created on Sat Dec 05 12:00:00 2026

Tests that every proposed stub raises NotImplementedError (no ROS needed except for ros_conversions).

The stubs carry their final signatures and equations but no implementation;
see docs/proposed_stubs.md. Run with ``pytest`` or directly with
``python3 test/test_proposed_stubs.py``.

@author: Andrew Schwebel (proposed stubs added for review)
"""

from __future__ import annotations

import importlib
import os
import sys

import numpy as np
import pytest

sys.path.insert( 0, os.path.join( os.path.dirname( __file__ ), ".." ) )

from state_estimation import contact, ekf_core, odometry_fusion, odometry_output  # noqa: E402
from state_estimation.ekf_core import EkfNoise, get_initial_state  # noqa: E402


STUB_MESSAGE = "proposed stub: needs review"


def get_stub_calls() -> list[ tuple[ str, object, tuple ] ]:
    """
    Get one call per ROS-independent stub with arguments of the right shapes.

    Returns
    -------
    list[ tuple[ str, object, tuple ] ]
        ( name, function, arguments ).
    """


    # pseudo-code:
    # calls = [ ( name, f, args ) for each stub ]


    state  = get_initial_state( np.eye( 3 ), np.tile( [ 0.2, 0.1, -0.3 ], ( 4, 1 ) ), EkfNoise() )
    flags  = np.ones( 4, dtype = bool )
    four   = np.zeros( 4 )
    feet   = np.zeros( ( 4, 3 ) )
    blocks = np.tile( np.eye( 3 ), ( 4, 1, 1 ) )
    P      = state.covariance
    H      = np.zeros( ( 6, 27 ) )
    R6     = np.eye( 6 )
    error  = np.zeros( 27 )
    vector = np.zeros( 3 )
    rot    = np.eye( 3 )


    return [ ( "is_foot_in_stance_with_hysteresis",           contact.is_foot_in_stance_with_hysteresis,                   ( four, flags, 20.0, 10.0 ) ),
             ( "compute_predicted_foot_velocities_world",     contact.compute_predicted_foot_velocities_world,             ( vector, rot, vector, feet, feet ) ),
             ( "compute_slip_statistics",                     contact.compute_slip_statistics,                             ( feet, blocks ) ),
             ( "is_foot_slipping",                            contact.is_foot_slipping,                                    ( flags, four, 7.81 ) ),
             ( "compute_contact_confidence",                  contact.compute_contact_confidence,                          ( flags, four ) ),
             ( "compute_terrain_adjusted_confidence",         contact.compute_terrain_adjusted_confidence,                 ( four, flags ) ),
             ( "is_stance_contact_valid",                     contact.is_stance_contact_valid,                             ( flags, four, 0.5 ) ),
             ( "is_foot_touching_down",                       contact.is_foot_touching_down,                               ( flags, flags ) ),
             ( "compute_contact_mode",                        contact.compute_contact_mode,                                ( flags, ) ),
             ( "compute_noise_input_matrix",                  ekf_core.compute_noise_input_matrix,                         ( state, ) ),
             ( "compute_continuous_noise_covariance",         ekf_core.compute_continuous_noise_covariance,                ( flags, EkfNoise() ) ),
             ( "compute_discrete_process_noise",              ekf_core.compute_discrete_process_noise,                     ( np.zeros( ( 27, 24 ) ), np.eye( 24 ), 0.001 ) ),
             ( "compute_kinematics_measurement_noise",        ekf_core.compute_kinematics_measurement_noise,               ( blocks, 0.02, 0.001 ) ),
             ( "get_stance_measurement_indices",              ekf_core.get_stance_measurement_indices,                     ( flags, ) ),
             ( "update_state_with_stance_kinematics",         ekf_core.update_state_with_stance_kinematics,                ( state, feet, flags, np.eye( 12 ) ) ),
             ( "compute_reset_jacobian",                      ekf_core.compute_reset_jacobian,                             ( error, ) ),
             ( "compute_reset_covariance",                    ekf_core.compute_reset_covariance,                           ( P, np.eye( 27 ) ) ),
             ( "apply_error_reset",                           ekf_core.apply_error_reset,                                  ( state, error ) ),
             ( "compute_touchdown_foot_position",             ekf_core.compute_touchdown_foot_position,                    ( state, vector ) ),
             ( "compute_touchdown_covariance",                ekf_core.compute_touchdown_covariance,                       ( P, state, vector, 0, rot ) ),
             ( "update_state_at_touchdown",                   ekf_core.update_state_at_touchdown,                          ( state, feet, flags, blocks ) ),
             ( "apply_flight_hold",                           ekf_core.apply_flight_hold,                                  ( state, state ) ),
             ( "is_odometry_time_aligned",                    odometry_fusion.is_odometry_time_aligned,                    ( 0.0, 0.0, 0.01 ) ),
             ( "compute_interpolated_odometry_pose",          odometry_fusion.compute_interpolated_odometry_pose,          ( np.array( [ 0.0, 1.0 ] ), np.zeros( ( 2, 3 ) ), np.tile( rot, ( 2, 1, 1 ) ), 0.5 ) ),
             ( "compute_odometry_pose_in_world",              odometry_fusion.compute_odometry_pose_in_world,              ( np.eye( 4 ), vector, rot ) ),
             ( "compute_odometry_covariance_in_world",        odometry_fusion.compute_odometry_covariance_in_world,        ( rot, rot, R6 ) ),
             ( "compute_odometry_residual",                   odometry_fusion.compute_odometry_residual,                   ( state, vector, rot ) ),
             ( "compute_odometry_jacobian",                   odometry_fusion.compute_odometry_jacobian,                   () ),
             ( "compute_covariance_intersection_information", odometry_fusion.compute_covariance_intersection_information, ( P, H, R6, 0.5 ) ),
             ( "compute_covariance_intersection_error",       odometry_fusion.compute_covariance_intersection_error,       ( P, H, R6, np.zeros( 6 ), 0.5 ) ),
             ( "compute_covariance_intersection_weight",      odometry_fusion.compute_covariance_intersection_weight,      ( P, H, R6, odometry_fusion.IntersectionCriterion.DETERMINANT ) ),
             ( "compute_odometry_mahalanobis_distance",       odometry_fusion.compute_odometry_mahalanobis_distance,       ( np.zeros( 6 ), H, P, R6 ) ),
             ( "is_odometry_accepted",                        odometry_fusion.is_odometry_accepted,                        ( 0.0, 12.59 ) ),
             ( "update_state_with_odometry",                  odometry_fusion.update_state_with_odometry,                  ( state, vector, rot, R6, 12.59, odometry_fusion.IntersectionCriterion.TRACE ) ),
             ( "build_rigid_body_state",                      odometry_output.build_rigid_body_state,                      ( state, vector, np.zeros( 12 ), np.zeros( 12 ) ) ),
             ( "compute_base_state_covariance",               odometry_output.compute_base_state_covariance,               ( state, 0.01, 0.001 ) ) ]


@pytest.mark.parametrize( "name, function, arguments", get_stub_calls() )
def test_proposed_stub_raises( name : str, function : object, arguments : tuple ) -> None:
    """
    Every ROS-independent proposed stub raises NotImplementedError with the review message.

    Parameters
    ----------
    name : str
        Stub name (test id).
    function : object
        The stub.
    arguments : tuple
        Arguments of the right shapes.
    """


    # pseudo-code:
    # calling the stub raises NotImplementedError( "proposed stub: needs review" )


    with pytest.raises( NotImplementedError, match = STUB_MESSAGE ):
        function( *arguments )


def test_ros_conversion_stubs_raise() -> None:
    """
    The two proposed ROS conversion stubs raise NotImplementedError (skipped without ROS).
    """


    # pseudo-code:
    # each ros_conversions stub raises NotImplementedError( "proposed stub: needs review" )


    pytest.importorskip( "nav_msgs.msg" )
    pytest.importorskip( "control_input_msgs.msg" )
    ros_conversions = importlib.import_module( "state_estimation.ros_conversions" )
    odometry_class  = importlib.import_module( "nav_msgs.msg" ).Odometry


    with pytest.raises( NotImplementedError, match = STUB_MESSAGE ):
        ros_conversions.convert_contact_flags_to_message( np.ones( 4, dtype = bool ), 15, ros_conversions.convert_seconds_to_stamp( 0.0 ) )
    with pytest.raises( NotImplementedError, match = STUB_MESSAGE ):
        ros_conversions.convert_odometry_message_to_pose( odometry_class() )


if __name__ == "__main__":
    sys.exit( pytest.main( [ __file__, "-q" ] ) )
