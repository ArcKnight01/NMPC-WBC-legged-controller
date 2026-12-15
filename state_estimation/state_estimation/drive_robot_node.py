#!/usr/bin/env python3
"""
Created on Tue Dec 01 10:50:10 2026

ROS 2 node: play a scripted command schedule to the unitree_guide_controller.

Replaces the interactive keyboard_input node for repeatable experiments. Runs
on simulation time, so the schedule is unaffected by the real-time factor.

Publishes
    /control_input   control_input_msgs/Inputs at 50 Hz (wall timer, sim-time schedule)
    /drive_robot/segment  std_msgs/String, name of the active segment (for logs)

Usage
-----
ros2 run state_estimation drive_robot --ros-args -p scenario:=square -p use_sim_time:=true
ros2 run state_estimation drive_robot --ros-args --params-file $(ros2 pkg prefix state_estimation)/share/state_estimation/config/core/core_param.yaml --params-file $(ros2 pkg prefix state_estimation)/share/state_estimation/config/design_config.yaml \
    -p scenario:=square -p use_sim_time:=true

@author: Andrew Schwebel
"""

from __future__ import annotations

import rclpy
from control_input_msgs.msg import Inputs
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from state_estimation.gait_commands import (
    COMMAND_HOLD_S,
    Scenario,
    TurnMode,
    build_schedule,
    compute_schedule_duration,
    get_command_at,
    has_joints_moved,
)
from state_estimation.ros_conversions import convert_joint_state_message_to_position_array, convert_sticks_to_inputs_message


# Defaults of the timing parameters of the same name in lower case
#: Default of publish_period_s: time between published commands on the steady clock (50 Hz), s.
PUBLISH_PERIOD_S        = 0.02

#: Default of discovery_margin_s: sim time after the controller subscribes before the schedule starts, s.
DISCOVERY_MARGIN_S      = 2.0

#: Default of joint_motion_rad: joint change that confirms the first transition (Passive -> FixedDown) happened, rad.
JOINT_MOTION_RAD        = 0.05

#: Default of first_command_timeout_s: time after the controller subscribed without leg motion before giving up, s.
FIRST_COMMAND_TIMEOUT_S = 60.0

#: Default scenario: it moves nothing but the stand-up, the safe default.
DEFAULT_SCENARIO       = Scenario.STAND

#: Default commanded forward speed, m/s.
DEFAULT_SPEED          = 0.2

#: Default distance per straight segment, m.
DEFAULT_SIDE_LENGTH    = 2.0

#: Default standing duration of the stand scenario, s.
DEFAULT_STAND_TIME     = 30.0

#: Default ratio of measured actual to commanded speed (1.27 in simulation), 1.
DEFAULT_SPEED_SCALE    = 1.0

#: Default ratio of measured actual to commanded yaw rate, 1.
DEFAULT_TURN_SCALE     = 1.0

#: Default turn mode: turn while walking, as the square and box schedules expect.
DEFAULT_TURN_MODE      = TurnMode.ARC

#: Default stick value during turns; -1 is the full left yaw rate.
DEFAULT_TURN_RX        = -1.0

#: Default turn ramp time; 0 gives abrupt turns, s.
DEFAULT_RAMP_TIME      = 0.0

#: Default turn angle of turn_test, deg.
DEFAULT_TURN_ANGLE_DEG = 45.0

#: QoS of the command and segment publishers: reliable, because commands must not be lost.
COMMAND_QOS = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST,
                          depth = 10 )

#: QoS of the joint-state subscription: best effort, because only the latest joint angles matter.
SENSOR_QOS  = QoSProfile( reliability = ReliabilityPolicy.BEST_EFFORT, history = HistoryPolicy.KEEP_LAST,
                          depth = 10 )


class DriveRobotNode( Node ):
    """Implements the drive_robot node: publishes an open-loop command schedule as control inputs.

    The schedule is built once from the parameters. After the controller subscribes and discovery_margin_s of sim time
    has passed, the first transition command is resent until a joint moves by joint_motion_rad (the controller may miss
    a short pulse); the schedule clock starts then, or the node gives up after first_command_timeout_s. The timer runs on
    the steady clock while segment timing uses sim time. The active segment name is published for the recorder.

    @see design.md
    @see ../pseudocode/drive_robot_node.md
    """


    def __init__( self ) -> None:
        """Declare parameters, build the schedule, and create the publishers and timer."""


        # pseudo-code:
        # segments = build_schedule( scenario and its parameters ) ; timing and detection settings from the parameters
        # start time, subscription time and initial joints = none until the controller is ready
        # subscribe to the joint states ; create the control input and segment publishers and the steady-clock command timer


        super().__init__( "drive_robot" )


        scenario        = Scenario( self.declare_parameter( "scenario", str( DEFAULT_SCENARIO ), ParameterDescriptor( description = "Schedule name (stand, straight, square, box, ...)." ) ).value )

        #: Command schedule built from the scenario parameters.
        self.__segments = build_schedule( scenario,
                                          speed          = float( self.declare_parameter( "speed", DEFAULT_SPEED, ParameterDescriptor( description = "Commanded forward speed, m/s." ) ).value ),
                                          side_length    = float( self.declare_parameter( "side_length", DEFAULT_SIDE_LENGTH, ParameterDescriptor( description = "Distance per straight segment, m." ) ).value ),
                                          stand_time     = float( self.declare_parameter( "stand_time", DEFAULT_STAND_TIME, ParameterDescriptor( description = "Standing duration, s." ) ).value ),
                                          speed_scale    = float( self.declare_parameter( "speed_scale", DEFAULT_SPEED_SCALE, ParameterDescriptor( description = "Actual / commanded speed." ) ).value ),
                                          turn_scale     = float( self.declare_parameter( "turn_scale", DEFAULT_TURN_SCALE, ParameterDescriptor( description = "Actual / commanded yaw rate." ) ).value ),
                                          turn_mode      = TurnMode( self.declare_parameter( "turn_mode", str( DEFAULT_TURN_MODE ), ParameterDescriptor( description = "arc or in_place." ) ).value ),
                                          turn_rx        = float( self.declare_parameter( "turn_rx", DEFAULT_TURN_RX, ParameterDescriptor( description = "Stick value during turns." ) ).value ),
                                          ramp_time      = float( self.declare_parameter( "ramp_time", DEFAULT_RAMP_TIME, ParameterDescriptor( description = "Turn ramp time, s." ) ).value ),
                                          turn_angle_deg = float( self.declare_parameter( "turn_angle_deg", DEFAULT_TURN_ANGLE_DEG, ParameterDescriptor( description = "Turn angle for turn_test, deg." ) ).value ) )


        publish_period_s               = float( self.declare_parameter( "publish_period_s", PUBLISH_PERIOD_S, ParameterDescriptor( description = "Time between published commands, s (steady clock)." ) ).value )

        #: Sim time after the controller subscribes before the schedule starts, s.
        self.__discovery_margin_s      = float( self.declare_parameter( "discovery_margin_s", DISCOVERY_MARGIN_S, ParameterDescriptor( description = "Sim time after the controller subscribes before the schedule starts, s." ) ).value )

        #: Joint change that confirms the first transition, rad.
        self.__joint_motion_rad        = float( self.declare_parameter( "joint_motion_rad", JOINT_MOTION_RAD, ParameterDescriptor( description = "Joint change that confirms the first transition, rad." ) ).value )

        #: Time after the controller subscribed without leg motion before giving up, s.
        self.__first_command_timeout_s = float( self.declare_parameter( "first_command_timeout_s", FIRST_COMMAND_TIMEOUT_S, ParameterDescriptor( description = "Give up if the legs have not moved this long after the controller subscribed, s." ) ).value )

        #: How long each transition command is sent before it resets to 0, s.
        self.__command_hold_s          = float( self.declare_parameter( "command_hold_s", COMMAND_HOLD_S, ParameterDescriptor( description = "How long each transition command is sent before it resets to 0, s." ) ).value )


        #: Sim time at which the schedule started, s; None until the legs have moved.
        self.__start_time        = None

        #: Sim time of the first tick with a controller subscribed, s; None before.
        self.__subscribed_time   = None

        #: Joint positions at the first joint-state message, the reference for detecting leg motion, rad.
        self.__initial_joints    = None

        #: Whether the legs have moved by joint_motion_rad, confirming the first transition.
        self.__has_joints_moved  = False

        #: Name of the last logged segment, so each segment change is logged once.
        self.__last_segment_name = None

        #: Whether the schedule has ended or the start-up timed out.
        self.__is_done           = False


        #: Joint-state subscription used to detect the first transition.
        self.__joint_states_subscription = self.create_subscription( JointState, "joint_states", self.joint_states_callback, SENSOR_QOS )

        #: Publisher of the control inputs read by the controller.
        self.__control_input_publisher   = self.create_publisher( Inputs, "control_input", COMMAND_QOS )

        #: Publisher of the active segment name.
        self.__segment_publisher         = self.create_publisher( String, "drive_robot/segment", COMMAND_QOS )

        #: Steady-clock timer that publishes one command per period.
        self.__command_timer             = self.create_timer( publish_period_s, self.command_timer_callback,
                                                              clock = Clock( clock_type = ClockType.STEADY_TIME ) )


        self.get_logger().info( f"Scenario '{scenario}': {len( self.__segments )} segments, "
                                f"{compute_schedule_duration( self.__segments ):.1f} s sim time" )


    def is_done( self ) -> bool:
        """
        Determine whether the schedule has finished (or the driver gave up).

        Returns
        -------
        bool
            True once the last segment has been sent or the first transition timed out.
        """


        # pseudo-code:
        # done = is_done


        return self.__is_done


    def joint_states_callback( self, message : JointState ) -> None:
        """
        Record the initial joint angles and detect the first leg motion.

        Parameters
        ----------
        message : JointState
            Joint angles, rad, in the message's own order.
        """


        # pseudo-code:
        # q = the message's joint angles
        # first message ( or a different joint count ): q_0 = q ; otherwise moved = has_joints_moved( q, q_0, threshold )


        joint_positions = convert_joint_state_message_to_position_array( message )
        if self.__initial_joints is None or len( self.__initial_joints ) != len( joint_positions ):
            self.__initial_joints = joint_positions
        elif has_joints_moved( joint_positions, self.__initial_joints, self.__joint_motion_rad ):
            self.__has_joints_moved = True


    def command_timer_callback( self ) -> None:
        """Publish the command for the current schedule time."""


        # pseudo-code:
        # t = sim time ; return before /clock arrives
        # not started: wait for the controller and the first transition, then start
        # ( segment, command ) = get_command_at( segments, t - t_start, hold )
        # past the end: publish a zero input and finish ; otherwise publish ( command, lx, ly, rx ) and the segment name


        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return  # /clock not received yet
        if self.__start_time is None:
            self.__initialize_schedule_when_ready( now )
            return


        segment, command = get_command_at( self.__segments, now - self.__start_time, self.__command_hold_s )
        if segment is None:
            self.__control_input_publisher.publish( convert_sticks_to_inputs_message() )

            self.get_logger().info( "Schedule finished." )

            self.__is_done = True
            return


        self.__control_input_publisher.publish( convert_sticks_to_inputs_message( segment.lx, segment.ly, segment.rx, command ) )
        if segment.name != self.__last_segment_name:
            self.get_logger().info( f"t={now - self.__start_time:6.2f} s: {segment.name}" )

            self.__last_segment_name = segment.name
        self.__segment_publisher.publish( String( data = segment.name ) )


    def __initialize_schedule_when_ready( self, now : float ) -> None:
        """
        Wait for the controller, confirm the first transition, then start the schedule clock.

        Parameters
        ----------
        now : float
            Current sim time, s.
        """


        # pseudo-code:
        # no controller subscribed: return
        # first subscribed tick: t_sub = t ; until t - t_sub >= discovery margin: publish a zero input
        # legs not moving: resend the first transition command ( give up after the timeout )
        # legs moving: t_start = t


        # Messages sent before discovery completes are silently lost, and a
        # lost transition command shifts the whole FSM sequence
        if self.__control_input_publisher.get_subscription_count() == 0:
            return
        if self.__subscribed_time is None:
            self.__subscribed_time = now

            self.get_logger().info( "Controller subscribed to /control_input" )
        if now - self.__subscribed_time < self.__discovery_margin_s:
            self.__control_input_publisher.publish( convert_sticks_to_inputs_message() )
            return


        # The controller ignores input until its robot model is ready, so a
        # short pulse can be missed: keep sending the first transition
        # command until the legs start moving, then start the schedule
        if not self.__has_joints_moved:
            if now - self.__subscribed_time > self.__first_command_timeout_s:
                self.get_logger().error( "Robot never left Passive; giving up." )

                self.__is_done = True
                return
            self.__control_input_publisher.publish( convert_sticks_to_inputs_message( command = self.__segments[ 0 ].command ) )
            return


        self.get_logger().info( "Legs moving: first transition confirmed, starting schedule" )

        self.__start_time = now


def main( args : list[ str ] | None = None ) -> None:
    """
    Create the driver and spin it until the schedule finishes.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = DriveRobotNode()
    # spin once at a time until the schedule is done ; destroy the node


    rclpy.init( args = args )
    node = DriveRobotNode()


    try:
        while rclpy.ok() and not node.is_done():
            rclpy.spin_once( node, timeout_sec = 0.1 )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
