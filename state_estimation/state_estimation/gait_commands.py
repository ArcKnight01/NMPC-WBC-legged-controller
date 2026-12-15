"""
Created on Tue Dec 01 10:50:10 2026

Scripted command schedules for driving the unitree_guide_controller.

ROS-independent. The controller reads ``control_input_msgs/Inputs`` on
``/control_input`` (the keyboard_input node publishes the same message):

* ``command`` selects FSM transitions and is *sticky* in the controller (it
  keeps the last value received), so a transition command is sent briefly and
  then reset to 0. From the controller source:
  Passive --2--> FixedDown --2--> FixedStand --4--> Trotting --2--> FixedStand.
  FixedDown and FixedStand each take 1.8 s to finish before they accept the
  next command.
* The Go2 OCS2 forward scale maps ``ly`` in [-1, 1] to [-0.5, 0.5] m/s.
  The lateral and yaw scales used by these scripts follow ``unitree_guide_controller``:
  ``lx`` maps to [0.3, -0.3] m/s and ``rx`` maps to [0.5, -0.5] rad/s.
* The trot FSM only steps while |v_cmd| > 0.03 m/s, |yaw cmd| > 0.2 rad/s or
  its tracking errors exceed 0.05 m/s / 0.08 m (``checkStepOrNot``), with no
  hysteresis. A zero command right after walking makes it toggle between
  stepping and all-stance, and the robot stumbles or falls (seen twice in
  simulation). Schedules therefore never command zero velocity mid-run: turns
  happen in place at full yaw rate (keeps stepping), and runs end with a slow
  walk before the final stop.

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum, StrEnum

import numpy as np


#: How long a transition command is held before it resets to 0 (drive_robot's command_hold_s default), s.
COMMAND_HOLD_S    = 0.3

#: Forward speed at ly = 1 (Go2 OCS2 targetDisplacementVelocity in reference.info), m/s.
MAX_FORWARD_SPEED = 0.5

#: Yaw rate at |rx| = 1, rad/s.
MAX_YAW_RATE      = 0.5

#: Lateral speed at |lx| = 1, m/s.
MAX_LATERAL_SPEED = 0.3

#: Slow walking speed, above the 0.03 m/s stepping threshold, m/s.
SLOW_SPEED        = 0.05

#: Heading change of one corner of the square, rad.
QUARTER_TURN      = 0.5 * 3.141592653589793


class ControllerCommand( IntEnum ):
    """Represents the FSM transition codes the controller reads from control_input_msgs/Inputs.command.

    The integer values are the controller's codes; a code acts once when it is sent, so the driver holds it only for
    command_hold_s and then returns to NONE.

    @see design.md
    @see ../pseudocode/gait_commands.md
    """

    #: No transition.
    NONE          = 0

    #: Any state -> Passive.
    PASSIVE       = 1

    #: Passive -> FixedDown, FixedDown -> FixedStand, FixedStand -> FixedDown, Trotting -> FixedStand.
    DOWN_OR_STAND = 2

    #: FixedStand -> Trotting.
    TROT          = 4


class Scenario( StrEnum ):
    """Represents the open-loop command schedules the driver can run (the scenario parameter).

    @see design.md
    @see ../pseudocode/gait_commands.md
    """

    #: Stand still for stand_time.
    STAND      = "stand"

    #: Stand up and enter Trotting, then end (hand-over to a closed-loop tool).
    STAND_TROT = "stand_trot"

    #: Stand, trot in place, walk briefly.
    TROT_TEST  = "trot_test"

    #: Walk forward side_length.
    STRAIGHT   = "straight"

    #: Forward, one arc turn of turn_angle_deg, forward.
    TURN_TEST  = "turn_test"

    #: Square at constant heading: forward, strafe left, backward, strafe right.
    BOX        = "box"

    #: Four sides with 90 degree left turns.
    SQUARE     = "square"


class TurnMode( StrEnum ):
    """Represents how the schedules turn a corner (the turn_mode parameter).

    @see design.md
    @see ../pseudocode/gait_commands.md
    """

    #: Keep walking forward while turning (radius about v / w).
    ARC      = "arc"

    #: Stop and turn on the spot.
    IN_PLACE = "in_place"


@dataclass( frozen = True )
class CommandSegment:
    """Represents one stretch of a schedule over which the stick values stay constant.

    Immutable; a schedule is the ordered list of segments built by build_schedule. The FSM command, if any, is sent
    only for the first command_hold_s of the segment; the sticks are held for its whole duration.

    @see design.md
    @see ../pseudocode/gait_commands.md
    """

    #: Label used in logs and results (e.g. "forward_1").
    name     : str

    #: Length of the segment in simulation time, s.
    duration : float

    #: FSM command sent for the first command_hold_s of the segment; NONE for none.
    command  : ControllerCommand = ControllerCommand.NONE

    #: Lateral stick value held for the whole segment, in [-1, 1].
    lx       : float             = 0.0

    #: Forward stick value held for the whole segment, in [-1, 1].
    ly       : float             = 0.0

    #: Yaw stick value held for the whole segment, in [-1, 1].
    rx       : float             = 0.0


def build_stand_up_segments() -> list[ CommandSegment ]:
    """
    Build the segments that take the robot from Passive to FixedStand.

    Returns
    -------
    list[ CommandSegment ]
        FixedDown, then FixedStand.
    """


    # pseudo-code:
    # FixedDown for 3 s, then FixedStand for 4 s, both by the down-or-stand command


    return [ CommandSegment( "fixed_down", 3.0, ControllerCommand.DOWN_OR_STAND ),
             CommandSegment( "fixed_stand", 4.0, ControllerCommand.DOWN_OR_STAND ) ]


def compute_ly_for_speed( speed : float ) -> float:
    """
    Compute the ly stick value for a forward speed command.

    Parameters
    ----------
    speed : float
        Desired forward speed in m/s, saturated at ±0.5 m/s by the stick limits.

    Returns
    -------
    float
        ly = speed / MAX_FORWARD_SPEED, clipped to [-1, 1].
    """


    # Reference: 08.I2 Command
    # Companion: ../pseudocode/gait_commands.md#2-compute-the-forward-stick-for-a-speed
    # pseudo-code:
    # ly = clip( speed / v_max, -1, 1 )


    return max( -1.0, min( 1.0, speed / MAX_FORWARD_SPEED ) )


def build_schedule( scenario       : Scenario,
                    speed          : float    = 0.2,
                    side_length    : float    = 2.0,
                    stand_time     : float    = 30.0,
                    speed_scale    : float    = 1.0,
                    turn_scale     : float    = 1.0,
                    turn_mode      : TurnMode = TurnMode.ARC,
                    turn_rx        : float    = -1.0,
                    ramp_time      : float    = 0.0,
                    turn_angle_deg : float    = 45.0 ) -> list[ CommandSegment ]:
    """
    Build a named command schedule.

    Parameters
    ----------
    scenario : Scenario
        Which schedule (see Scenario).
    speed : float
        Commanded forward speed, m/s.
    side_length : float
        Distance per straight segment, m (open loop: duration = length / speed).
    stand_time : float
        Standing duration for STAND, s.
    speed_scale : float
        Correction for the controller's own speed tracking: walking segments
        last side_length / (speed * speed_scale). Measured against ground truth.
    turn_scale : float
        Same correction for turns: a 90 degree turn lasts (pi/2) / (0.5 * turn_scale).
    turn_mode : TurnMode
        ARC keeps walking while turning; IN_PLACE stops first. In simulation,
        the robot fell right after an in-place turn, so ARC is the default.
    turn_rx : float
        Stick value during turns; -1 = 0.5 rad/s left, -0.5 = 0.25 rad/s left.
    ramp_time : float
        If > 0, the turn's yaw rate is ramped in and out over this time in
        three steps (abrupt command changes preceded every fall we saw).
    turn_angle_deg : float
        Turn angle for TURN_TEST, deg.

    Returns
    -------
    list[ CommandSegment ]
        The schedule, starting from Passive.

    Raises
    ------
    ValueError
        If scenario is not a Scenario value (from Scenario).
    """


    # pseudo-code:
    # stand-up segments ; then the scenario's walking segments
    # walk_time = L / ( v * speed_scale ) ; turn_time = (pi/2) / ( w_max |rx| turn_scale )
    # end: slow walk, stop, stand down


    segments = build_stand_up_segments()
    scenario = Scenario( scenario )
    if scenario == Scenario.STAND:
        segments.append( CommandSegment( "stand", stand_time ) )
        return segments


    ly        = compute_ly_for_speed( speed )
    walk_time = side_length / ( speed * speed_scale )
    yaw_rate  = MAX_YAW_RATE * abs( turn_rx ) * turn_scale
    turn_time = QUARTER_TURN / yaw_rate
    segments.append( CommandSegment( "trot_in_place", 4.0, ControllerCommand.TROT ) )


    match scenario:
        case Scenario.STAND_TROT:

            # Hand-over point for a closed-loop tool (waypoint_follower): the robot
            # is up and in Trotting with a zero command when the schedule ends
            return segments
        case Scenario.TROT_TEST:
            segments += [ CommandSegment( "trot_hold", 6.0 ), CommandSegment( "forward", 6.0, ly = ly ) ]
        case Scenario.STRAIGHT:
            segments.append( CommandSegment( "forward", walk_time, ly = ly ) )
        case Scenario.TURN_TEST:
            segments += [ CommandSegment( "forward_1", walk_time, ly = ly ),
                          *build_turn_segments( "turn_1", turn_time * turn_angle_deg / 90.0, ly, turn_rx, ramp_time ),
                          CommandSegment( "forward_2", walk_time, ly = ly ) ]
        case Scenario.BOX:
            lx          = -min( 1.0, speed / MAX_LATERAL_SPEED )  # lx < 0 walks left
            strafe_time = side_length / ( min( speed, MAX_LATERAL_SPEED ) * speed_scale )
            segments   += [ CommandSegment( "forward_1", walk_time, ly = ly ),
                            CommandSegment( "left_2", strafe_time, lx = lx ),
                            CommandSegment( "back_3", walk_time, ly = -ly ),
                            CommandSegment( "right_4", strafe_time, lx = -lx ) ]
        case Scenario.SQUARE:
            for side in range( 4 ):
                segments.append( CommandSegment( f"forward_{side + 1}", walk_time, ly = ly ) )
                turn_ly   = ly if TurnMode( turn_mode ) == TurnMode.ARC else 0.0
                segments += build_turn_segments( f"turn_{side + 1}", turn_time, turn_ly, turn_rx, ramp_time )


    segments += [ CommandSegment( "slow", 2.0, ly = compute_ly_for_speed( SLOW_SPEED ) ),
                  CommandSegment( "trot_stop", 3.0 ),
                  CommandSegment( "stand_end", 4.0, ControllerCommand.DOWN_OR_STAND ) ]


    return segments


def build_turn_segments( name : str, turn_time : float, ly : float, rx : float, ramp_time : float ) -> list[ CommandSegment ]:
    """
    Build one turn, optionally with stepped ramps in and out.

    The ramps use rx/3 and 2rx/3 steps; the hold is shortened so the integral
    of the yaw-rate command (and so the nominal turn angle) is unchanged.

    Parameters
    ----------
    name : str
        Segment name of the hold; ramps get "_in0", "_in1", "_out0", "_out1".
    turn_time : float
        Turn duration at full rate, s.
    ly, rx : float
        Stick values during the turn.
    ramp_time : float
        Ramp time, s; 0 for an abrupt turn.

    Returns
    -------
    list[ CommandSegment ]
        Turn segments.
    """


    # pseudo-code:
    # angle ~ rx * T ; ramp in and out ( rx / 3, 2 rx / 3, each ramp_time / 3 ) contribute 2/3 rx * ramp_time
    # hold = T - 2/3 ramp_time, so the total is still rx * T


    if ramp_time <= 0.0:
        return [ CommandSegment( name, turn_time, ly = ly, rx = rx ) ]


    step         = ramp_time / 3.0
    hold         = max( 0.0, turn_time - ramp_time )
    fractions_in = ( 1.0 / 3.0, 2.0 / 3.0 )
    ramp_in      = [ CommandSegment( f"{name}_in{k}", step, ly = ly, rx = rx * f ) for k, f in enumerate( fractions_in ) ]
    ramp_out     = [ CommandSegment( f"{name}_out{k}", step, ly = ly, rx = rx * f ) for k, f in enumerate( fractions_in[ ::-1 ] ) ]

    # in + out = step * (1/3 + 2/3) * 2 = 2 step = 2/3 ramp_time of full rate; pad the hold with the rest
    hold        += ramp_time - 2.0 * step


    return ramp_in + [ CommandSegment( name, hold, ly = ly, rx = rx ) ] + ramp_out


def compute_schedule_duration( segments : list[ CommandSegment ] ) -> float:
    """
    Compute the total schedule length.

    Parameters
    ----------
    segments : list[ CommandSegment ]
        Schedule.

    Returns
    -------
    float
        Sum of segment durations, s.
    """


    # pseudo-code:
    # T = sum_k duration_k


    return float( sum( segment.duration for segment in segments ) )


def get_command_at( segments : list[ CommandSegment ], elapsed : float, command_hold_s : float = COMMAND_HOLD_S ) -> tuple[ CommandSegment | None, ControllerCommand ]:
    """
    Get the active segment and the command value at a time.

    Parameters
    ----------
    segments : list[ CommandSegment ]
        Schedule.
    elapsed : float
        Time since the schedule started, s.
    command_hold_s : float
        How long a segment's transition command is sent before it resets to NONE, s.

    Returns
    -------
    tuple[ CommandSegment | None, ControllerCommand ]
        (active segment or None once finished, command to publish now).
    """


    # pseudo-code:
    # segment k is active on [T_k, T_k + duration_k); command only while t - T_k < hold


    start = 0.0
    for segment in segments:
        if elapsed < start + segment.duration:
            command = segment.command if elapsed - start < command_hold_s else ControllerCommand.NONE
            return segment, command
        start += segment.duration


    return None, ControllerCommand.NONE


def has_joints_moved( joint_positions : np.ndarray, initial_joint_positions : np.ndarray, threshold : float ) -> bool:
    """
    Determine whether any joint has moved more than a threshold from its initial angle.

    Parameters
    ----------
    joint_positions : array_like, shape (J,)
        Current joint angles, rad.
    initial_joint_positions : array_like, shape (J,)
        Joint angles when the driver started, rad.
    threshold : float
        Motion that counts as moved, rad.

    Returns
    -------
    bool
        max_j | q_j - q0_j | > threshold.
    """


    # pseudo-code:
    # moved = max_j | q_j - q0_j | > threshold


    return bool( np.max( np.abs( np.asarray( joint_positions, dtype = float ) - initial_joint_positions ) ) > threshold )
