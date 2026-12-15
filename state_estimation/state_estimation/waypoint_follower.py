"""
Created on Tue Dec 01 13:54:06 2026

Closed-loop waypoint following for testing the estimator (a test tool).

ROS-independent. The robot keeps its starting heading and walks to each
waypoint with body-frame forward/lateral velocity commands, because the
unitree_guide_controller loses control after turning 50-90 degrees (see
REPORT.md, Phase 3). Waypoints are given in the "start frame": origin and x
axis at the robot's pose (position, yaw) when following starts.

Control law (proportional, saturated, with a minimum speed so the
controller keeps stepping until the tolerance is met):

    e_world = R(psi0) w_k + p0 - p            (waypoint error, world/odom frame)
    v_world = k e_world, |v| clipped to [v_min, v_max]
    v_body  = Rz(psi)^T v_world               (command in the current heading)

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from state_estimation.gait_commands import MAX_FORWARD_SPEED, MAX_LATERAL_SPEED, MAX_YAW_RATE


@dataclass( frozen = True )
class FollowerGains:
    """Waypoint-follower settings.

    Attributes
    ----------
    gain : float
        Proportional gain k, 1/s.
    max_speed : float
        Commanded speed limit, m/s.
    min_speed : float
        Commanded speed floor while outside the tolerance, m/s (the controller
        stops stepping below 0.03 m/s).
    tolerance : float
        A waypoint counts as reached when |e_xy| < tolerance, m (per the
        feedback source, which is what the robot "knows").
    yaw_gain : float
        Heading-hold gain, 1/s: w_cmd = k_psi * wrap(psi0 - psi).
    max_yaw_rate : float
        Heading-hold limit, rad/s; kept below the controller's 0.2 rad/s
        stepping threshold so heading hold alone never forces stepping.
    """

    #: Proportional position gain, 1/s.
    gain         : float = 0.8

    #: Speed limit of the velocity command, m/s.
    max_speed    : float = 0.2

    #: Speed floor of the velocity command, so the controller keeps stepping, m/s.
    min_speed    : float = 0.05

    #: Feedback distance |e_xy| below which a waypoint counts as reached, m.
    tolerance    : float = 0.05

    #: Heading-hold gain k_psi in w_cmd = k_psi wrap(psi0 - psi), 1/s.
    yaw_gain     : float = 1.0

    #: Heading-hold yaw-rate limit, below the controller's 0.2 rad/s stepping threshold, rad/s.
    max_yaw_rate : float = 0.15


def get_square_waypoints( side : float = 2.0 ) -> np.ndarray:
    """
    Get the corners of a counter-clockwise square in the start frame, ending at the start.

    Parameters
    ----------
    side : float
        Side length, m.

    Returns
    -------
    ndarray, shape (4, 2)
        ( side, 0 ), ( side, side ), ( 0, side ), ( 0, 0 ).
    """


    # pseudo-code:
    # corners = ( s, 0 ), ( s, s ), ( 0, s ), ( 0, 0 )


    return np.array( [ [ side, 0.0 ], [ side, side ], [ 0.0, side ], [ 0.0, 0.0 ] ] )


def compute_yaw_rotation( yaw : float ) -> np.ndarray:
    """
    Compute Rz(yaw) restricted to the plane.

    Parameters
    ----------
    yaw : float
        Heading, rad.

    Returns
    -------
    ndarray, shape (2, 2)
        [ [ cos, -sin ], [ sin, cos ] ].
    """


    # pseudo-code:
    # R = [ [ cos psi, -sin psi ], [ sin psi, cos psi ] ]


    c, s = np.cos( yaw ), np.sin( yaw )


    return np.array( [ [ c, -s ], [ s, c ] ] )


def compute_waypoint_in_feedback_frame( waypoint : np.ndarray, origin_xy : np.ndarray, origin_yaw : float ) -> np.ndarray:
    """
    Compute a start-frame waypoint's position in the feedback (odom/world) frame.

    Parameters
    ----------
    waypoint : array_like, shape (2,)
        Waypoint, start frame, m.
    origin_xy : array_like, shape (2,)
        Start position p0, feedback frame, m.
    origin_yaw : float
        Start heading psi0, rad.

    Returns
    -------
    ndarray, shape (2,)
        p0 + R(psi0) w.
    """


    # pseudo-code:
    # w_feedback = p0 + R( psi0 ) w


    return origin_xy + compute_yaw_rotation( origin_yaw ) @ waypoint


def compute_body_velocity_command( position_xy : np.ndarray, yaw : float, target_xy : np.ndarray, gains : FollowerGains ) -> tuple[ np.ndarray, float ]:
    """
    Compute the body-frame velocity command toward a target.

    Parameters
    ----------
    position_xy : array_like, shape (2,)
        Current position from the feedback source.
    yaw : float
        Current heading from the feedback source, rad.
    target_xy : array_like, shape (2,)
        Target in the same frame.
    gains : FollowerGains
        Settings.

    Returns
    -------
    tuple[ np.ndarray, float ]
        (v_body (2,), distance |e_xy|). v_body is zero once within tolerance.
    """


    # pseudo-code:
    # e = target - p ; v = k e clipped to [v_min, v_max] ; v_b = R(psi)^T v


    error    = np.asarray( target_xy, float ) - np.asarray( position_xy, float )
    distance = float( np.linalg.norm( error ) )
    if distance < gains.tolerance:
        return np.zeros( 2 ), distance


    speed   = float( np.clip( gains.gain * distance, gains.min_speed, gains.max_speed ) )
    v_world = error / distance * speed


    return compute_yaw_rotation( yaw ).T @ v_world, distance


def compute_yaw_rate_command( yaw : float, target_yaw : float, gains : FollowerGains ) -> float:
    """
    Compute the heading-hold yaw-rate command.

    Parameters
    ----------
    yaw : float
        Current heading, rad.
    target_yaw : float
        Heading to hold, rad.
    gains : FollowerGains
        Settings (yaw_gain, max_yaw_rate).

    Returns
    -------
    float
        Yaw-rate command, rad/s.
    """


    # pseudo-code:
    # w = clip( k_psi * wrap( psi_target - psi ), +-w_max )


    error = ( target_yaw - yaw + np.pi ) % ( 2.0 * np.pi ) - np.pi


    return float( np.clip( gains.yaw_gain * error, -gains.max_yaw_rate, gains.max_yaw_rate ) )


def compute_rx_from_yaw_rate( yaw_rate : float ) -> float:
    """
    Compute the rx stick value for a yaw-rate command.

    Parameters
    ----------
    yaw_rate : float
        Yaw rate, rad/s.

    Returns
    -------
    float
        rx in [-1, 1] (w = -0.5 rx, so rx = -w / 0.5).
    """


    # pseudo-code:
    # rx = clip( -w / w_max, -1, 1 )


    return float( np.clip( -yaw_rate / MAX_YAW_RATE, -1.0, 1.0 ) )


def compute_sticks_from_body_velocity( v_body : np.ndarray ) -> tuple[ float, float ]:
    """
    Compute the controller's (lx, ly) sticks for a body velocity.

    From StateTrotting::getUserCmd: v_x = 0.4 ly and v_y = -0.3 lx, both linear.
    The controller overshoots commanded speed by about 27 % in simulation; the
    closed loop absorbs that.

    Parameters
    ----------
    v_body : array_like, shape (2,)
        Body-frame velocity, m/s.

    Returns
    -------
    tuple[ float, float ]
        ( lx, ly ), each in [-1, 1].
    """


    # pseudo-code:
    # ly = clip( v_x / 0.4, -1, 1 ) ; lx = clip( -v_y / 0.3, -1, 1 )


    ly = float( np.clip( v_body[ 0 ] / MAX_FORWARD_SPEED, -1.0, 1.0 ) )
    lx = float( np.clip( -v_body[ 1 ] / MAX_LATERAL_SPEED, -1.0, 1.0 ) )


    return lx, ly


def compute_waypoint_errors( truth_xy_at_reach : np.ndarray, truth_origin_xy : np.ndarray, truth_origin_yaw : float,
                             waypoints         : np.ndarray ) -> np.ndarray:
    """
    Compute true reached positions in the start frame minus the waypoints.

    Parameters
    ----------
    truth_xy_at_reach : array_like, shape (K, 2)
        Ground-truth position when each waypoint was declared reached (or at
        the end of the dwell), world frame.
    truth_origin_xy : array_like, shape (2,)
        Ground-truth position when following started.
    truth_origin_yaw : float
        Ground-truth heading when following started, rad.
    waypoints : array_like, shape (K, 2)
        Start-frame waypoints.

    Returns
    -------
    ndarray, shape (K, 2)
        e_k = R(psi0)^T (p_k - p0) - w_k, start frame.
    """


    # pseudo-code:
    # e_k = R( psi0 )^T ( p_k - p0 ) - w_k


    rel = ( np.asarray( truth_xy_at_reach ) - truth_origin_xy ) @ compute_yaw_rotation( truth_origin_yaw )


    return rel - np.asarray( waypoints )
