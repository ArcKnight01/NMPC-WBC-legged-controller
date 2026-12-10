#!/usr/bin/env python3
"""
Created on Tue Dec 01 13:54:06 2026

ROS 2 node: closed-loop square test using an odometry topic as feedback.

A test tool for the estimator, not a replacement for the team's follower.
Run it after ``drive_robot`` with ``scenario:=stand_trot`` has put the
controller into Trotting.

Subscribes
    feedback_topic   nav_msgs/Odometry (default /state_estimation/odom; use
                     /ground_truth/odom for the upper-bound run)
Publishes
    /control_input             control_input_msgs/Inputs, 50 Hz
    /waypoint_follower/events  std_msgs/String, one JSON object per event:
                               start, reached, dwell_done, timeout, done
                               (stamp = feedback message stamp, sim time)

@author: Andrew Schwebel
"""

from __future__ import annotations

import json
from enum import StrEnum

import numpy as np
import rclpy
from control_input_msgs.msg import Inputs
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from state_estimation.ros_conversions import convert_odometry_message_to_planar_pose, convert_sticks_to_inputs_message
from state_estimation.waypoint_follower import (
    FollowerGains,
    compute_body_velocity_command,
    compute_rx_from_yaw_rate,
    compute_sticks_from_body_velocity,
    compute_waypoint_in_feedback_frame,
    compute_yaw_rate_command,
    get_square_waypoints,
)


PUBLISH_PERIOD_S        = 0.02   # s: 50 Hz command stream (publish_period_s default)
EVENT_SUBSCRIBER_WAIT_S = 5.0    # s of sim time to wait for a recorder on /waypoint_follower/events (event_subscriber_wait_s default)
FINAL_ZERO_COMMANDS     = 10     # zero commands sent on exit, so the last one is not lost

DEFAULT_FEEDBACK_TOPIC     = "state_estimation/odom"   # the estimator under test
DEFAULT_SIDE_LENGTH        = 2.0                       # m
DEFAULT_GAIN               = 0.8                       # 1/s
DEFAULT_MAX_SPEED          = 0.2                       # m/s
DEFAULT_MIN_SPEED          = 0.05                      # m/s: keeps the controller stepping (stops below 0.03)
DEFAULT_TOLERANCE          = 0.05                      # m
DEFAULT_YAW_GAIN           = 1.0                       # 1/s
DEFAULT_MAX_YAW_RATE       = 0.15                      # rad/s: below the 0.2 rad/s stepping threshold
DEFAULT_DWELL_S            = 2.0                       # s at each corner (0 = no zero-command hold)
DEFAULT_WAYPOINT_TIMEOUT_S = 60.0                      # s per corner

COMMAND_QOS  = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST, depth = 10 )   # commands and events must not be lost
FEEDBACK_QOS = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST, depth = 10 )   # only the latest pose matters


class FollowerPhase( StrEnum ):
    """Phase of the follower at the current corner."""

    MOVE  = "move"    # walking toward the current corner
    DWELL = "dwell"   # at the corner, holding a zero command


class FollowerEvent( StrEnum ):
    """Event published on waypoint_follower/events."""

    START      = "start"        # origin fixed, waypoints published
    REACHED    = "reached"      # corner within tolerance (per feedback)
    DWELL_DONE = "dwell_done"   # end of the hold at a corner
    TIMEOUT    = "timeout"      # corner not reached in time
    DONE       = "done"         # all corners visited


class WaypointFollowerNode( Node ):
    """Walk a square of waypoints with proportional velocity commands."""


    def __init__( self ) -> None:
        """Declare parameters and create the subscription, publishers and timer."""


        # pseudo-code:
        # waypoints = get_square_waypoints( side ) ; gains, dwell, timeout, command period and events wait from the parameters
        # pose and origin = none until feedback arrives ; corner 0, phase MOVE
        # subscribe to the feedback ; create the control input and events publishers and the steady-clock control timer


        super().__init__( "waypoint_follower" )


        self.__feedback_topic     = self.declare_parameter( "feedback_topic", DEFAULT_FEEDBACK_TOPIC, ParameterDescriptor( description = "nav_msgs/Odometry used as feedback." ) ).value
        self.__waypoints          = get_square_waypoints( float( self.declare_parameter( "side_length", DEFAULT_SIDE_LENGTH, ParameterDescriptor( description = "Square side, m." ) ).value ) )
        self.__gains              = FollowerGains( gain         = float( self.declare_parameter( "gain", DEFAULT_GAIN, ParameterDescriptor( description = "Proportional gain, 1/s." ) ).value ),
                                                   max_speed    = float( self.declare_parameter( "max_speed", DEFAULT_MAX_SPEED, ParameterDescriptor( description = "Speed limit, m/s." ) ).value ),
                                                   min_speed    = float( self.declare_parameter( "min_speed", DEFAULT_MIN_SPEED, ParameterDescriptor( description = "Speed floor, m/s." ) ).value ),
                                                   tolerance    = float( self.declare_parameter( "tolerance", DEFAULT_TOLERANCE, ParameterDescriptor( description = "Corner tolerance, m." ) ).value ),
                                                   yaw_gain     = float( self.declare_parameter( "yaw_gain", DEFAULT_YAW_GAIN, ParameterDescriptor( description = "Heading-hold gain, 1/s." ) ).value ),
                                                   max_yaw_rate = float( self.declare_parameter( "max_yaw_rate", DEFAULT_MAX_YAW_RATE, ParameterDescriptor( description = "Heading-hold limit, rad/s." ) ).value ) )
        self.__dwell_s            = float( self.declare_parameter( "dwell_s", DEFAULT_DWELL_S, ParameterDescriptor( description = "Hold at each corner, s." ) ).value )
        self.__waypoint_timeout_s = float( self.declare_parameter( "waypoint_timeout_s", DEFAULT_WAYPOINT_TIMEOUT_S, ParameterDescriptor( description = "Time limit per corner, s." ) ).value )


        publish_period_s               = float( self.declare_parameter( "publish_period_s", PUBLISH_PERIOD_S, ParameterDescriptor( description = "Time between published commands, s (steady clock)." ) ).value )
        self.__event_subscriber_wait_s = float( self.declare_parameter( "event_subscriber_wait_s", EVENT_SUBSCRIBER_WAIT_S, ParameterDescriptor( description = "Sim time to wait for an events subscriber before fixing the origin, s." ) ).value )


        self.__pose        = None
        self.__origin      = None
        self.__index       = 0
        self.__phase       = FollowerPhase.MOVE
        self.__phase_start = None
        self.__is_done     = False


        self.__feedback_subscription   = self.create_subscription( Odometry, self.__feedback_topic, self.feedback_callback, FEEDBACK_QOS )
        self.__control_input_publisher = self.create_publisher( Inputs, "control_input", COMMAND_QOS )
        self.__events_publisher        = self.create_publisher( String, "waypoint_follower/events", COMMAND_QOS )
        self.__control_timer           = self.create_timer( publish_period_s, self.control_timer_callback,
                                                            clock = Clock( clock_type = ClockType.STEADY_TIME ) )


        self.get_logger().info( f"Waypoint follower: square of {len( self.__waypoints )} corners, feedback {self.__feedback_topic}" )


    def is_done( self ) -> bool:
        """
        Determine whether every corner has been visited.

        Returns
        -------
        bool
            True after the last corner's event.
        """


        # pseudo-code:
        # done = is_done


        return self.__is_done


    def feedback_callback( self, message : Odometry ) -> None:
        """
        Store the latest planar pose from the feedback source.

        Parameters
        ----------
        message : Odometry
            Feedback odometry; only its stamp, horizontal position and yaw are used.
        """


        # pseudo-code:
        # pose = ( stamp, ( x, y ), yaw ) of the message


        self.__pose = convert_odometry_message_to_planar_pose( message )


    def publish_event( self, event : FollowerEvent, **fields : object ) -> None:
        """
        Publish one follower event as JSON (and log it).

        Parameters
        ----------
        event : FollowerEvent
            The event.
        **fields : object
            Extra JSON fields (distances in m, times in s, waypoints in m).
        """


        # pseudo-code:
        # payload = { event, corner index, feedback stamp, xy and yaw, feedback topic, fields }
        # publish json( payload ) and log it


        stamp, xy, yaw = self.__pose
        payload        = { "event"          : str( event ),
                           "index"          : self.__index,
                           "stamp"          : stamp,
                           "feedback_xy"    : xy.tolist(),
                           "feedback_yaw"   : yaw,
                           "feedback_topic" : self.__feedback_topic,
                           **fields }


        self.__events_publisher.publish( String( data = json.dumps( payload ) ) )

        self.get_logger().info( json.dumps( payload ) )


    def publish_sticks( self, lx : float = 0.0, ly : float = 0.0, rx : float = 0.0 ) -> None:
        """
        Publish one control input with the given stick values and no FSM command.

        Parameters
        ----------
        lx : float
            Left stick x (lateral), in [-1, 1].
        ly : float
            Left stick y (forward), in [-1, 1].
        rx : float
            Right stick x (yaw; negative turns left), in [-1, 1].
        """


        # pseudo-code:
        # publish ( command 0, lx, ly, rx )


        self.__control_input_publisher.publish( convert_sticks_to_inputs_message( lx, ly, rx ) )


    def control_timer_callback( self ) -> None:
        """Advance the follower state machine and publish the velocity command."""


        # pseudo-code:
        # wait for feedback and a subscribed controller ; fix the origin first
        # target = corner index in the feedback frame
        # DWELL: zero sticks ; after the dwell, next corner
        # MOVE: ( v_b, d ) = compute_body_velocity_command ; d < tolerance: REACHED, DWELL ; too long: TIMEOUT, next corner
        #       otherwise sticks from v_b and rx from the heading-hold yaw rate


        if self.__pose is None or self.__control_input_publisher.get_subscription_count() == 0 or self.__is_done:
            return
        stamp, xy, yaw = self.__pose
        if self.__origin is None:
            self.__set_origin_when_recorded( stamp, xy, yaw )
            return
        target = compute_waypoint_in_feedback_frame( self.__waypoints[ self.__index ], *self.__origin )


        match self.__phase:
            case FollowerPhase.DWELL:
                self.publish_sticks()
                if self.__dwell_s <= 0.0 or stamp - self.__phase_start >= self.__dwell_s:
                    self.publish_event( FollowerEvent.DWELL_DONE, distance = float( np.linalg.norm( target - xy ) ) )
                    self.__update_waypoint( stamp )
            case FollowerPhase.MOVE:
                v_body, distance = compute_body_velocity_command( xy, yaw, target, self.__gains )
                if distance < self.__gains.tolerance:
                    self.publish_sticks()
                    self.publish_event( FollowerEvent.REACHED, distance = distance, elapsed = stamp - self.__phase_start )
                    self.__phase, self.__phase_start = FollowerPhase.DWELL, stamp
                elif stamp - self.__phase_start > self.__waypoint_timeout_s:
                    self.publish_event( FollowerEvent.TIMEOUT, distance = distance )
                    self.__update_waypoint( stamp )
                else:
                    rx = compute_rx_from_yaw_rate( compute_yaw_rate_command( yaw, self.__origin[ 1 ], self.__gains ) )
                    self.publish_sticks( *compute_sticks_from_body_velocity( v_body ), rx )


    def __set_origin_when_recorded( self, stamp : float, xy : np.ndarray, yaw : float ) -> None:
        """
        Fix the start frame once a recorder listens to the events (or after a wait).

        Parameters
        ----------
        stamp : float
            Feedback stamp, s (sim time).
        xy : ndarray, shape (2,)
            Feedback position, m, feedback frame.
        yaw : float
            Feedback yaw, rad.
        """


        # pseudo-code:
        # no events subscriber yet and waited less than the limit: return
        # origin = ( xy, yaw ) ; phase start = stamp ; publish START with the waypoints


        # Let the recorder discover the events publisher first, or the
        # start event (which defines the origin) is lost from the bag
        if self.__events_publisher.get_subscription_count() == 0:
            if self.__phase_start is None:
                self.__phase_start = stamp
            if stamp - self.__phase_start < self.__event_subscriber_wait_s:
                return


        self.__origin      = ( xy.copy(), yaw )
        self.__phase_start = stamp
        self.publish_event( FollowerEvent.START, waypoints = self.__waypoints.tolist() )


    def __update_waypoint( self, stamp : float ) -> None:
        """
        Move on to the next corner, or finish after the last one.

        Parameters
        ----------
        stamp : float
            Feedback stamp, s; the start of the new MOVE phase.
        """


        # pseudo-code:
        # index = index + 1 ; phase = MOVE from stamp
        # past the last corner: zero sticks, publish DONE, finish


        self.__index                    += 1
        self.__phase, self.__phase_start = FollowerPhase.MOVE, stamp
        if self.__index >= len( self.__waypoints ):
            self.publish_sticks()
            self.__index = len( self.__waypoints ) - 1
            self.publish_event( FollowerEvent.DONE )
            self.__is_done = True


def main( args : list[ str ] | None = None ) -> None:
    """
    Create the follower and spin it until the square is done.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = WaypointFollowerNode()
    # spin once at a time until the square is done, then send the final zero commands ; destroy the node


    rclpy.init( args = args )
    node = WaypointFollowerNode()


    try:
        while rclpy.ok() and not node.is_done():
            rclpy.spin_once( node, timeout_sec = 0.1 )
        for _ in range( FINAL_ZERO_COMMANDS ):  # make sure the final zero command goes out
            node.publish_sticks()
            rclpy.spin_once( node, timeout_sec = 0.05 )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
