# gait_commands

[`gait_commands.py`](../state_estimation/gait_commands.py)

## 1. Build the stand-up segments

$$
\mathcal S_{\mathrm{up}} = \big((\text{fixed\_down},\ 3\ \text{s},\ c = 2),\ (\text{fixed\_stand},\ 4\ \text{s},\ c = 2)\big)
$$

- Inputs: None.
- Outputs: $\mathcal S_{\mathrm{up}}$, two `CommandSegment`s, each sending the down-or-stand command $c = 2$ for its first 0.3 s.

<!-- CODE state_estimation/gait_commands.py build_stand_up_segments -->

```python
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
```

The controller goes Passive to FixedDown to FixedStand on two `command = 2` pulses, and each fixed state needs 1.8 s to finish, so 3 s and 4 s leave a margin.

## 2. Compute the forward stick for a speed

**Controller map (Trotting).**

$$
v_x = v_{x,\max}\,l_y
$$

**Inverse (as computed).**

$$
l_y = \operatorname{clip}\big(v / v_{x,\max},\ -1,\ 1\big)
$$

- Inputs: $v$ (m/s), the desired forward speed, and $v_{x,\max} = 0.5$ m/s, the Go2 OCS2 speed at $l_y = 1$ from §08.I2.
- Outputs: $l_y \in [-1, 1]$, the left-stick forward value.

<!-- CODE state_estimation/gait_commands.py compute_ly_for_speed -->

```python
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
```

The script's lateral and yaw conversions still use the `unitree_guide_controller` calibration, $v_y = -0.3\,l_x$ and $\omega_z = -0.5\,r_x$. See [waypoint_follower](waypoint_follower.md) blocks 6 and 7.

## 3. Build a named command schedule

$$
T_{\mathrm{walk}} = \frac{L}{v\,s_v}
$$

$$
\omega = \omega_{\max}\,\lvert r_x\rvert\,s_\omega
$$

$$
T_{\mathrm{turn}} = \frac{\pi/2}{\omega}
$$

**Box strafes**, with $l_x < 0$ walking left.

$$
l_x = -\min\big(1,\ v / v_{y,\max}\big)
$$

$$
T_{\mathrm{strafe}} = \frac{L}{\min(v,\ v_{y,\max})\,s_v}
$$

**Schedule**, with $\mathcal S_{\mathrm{end}}$ a 2 s slow walk at 0.05 m/s, a 3 s zero command and a 4 s stand.

$$
\mathcal S = \mathcal S_{\mathrm{up}} \,\Vert\, \mathcal S_{\mathrm{scenario}} \,\Vert\, \mathcal S_{\mathrm{end}}
$$

- Inputs: The `Scenario`; $v$ (m/s), the commanded speed; $L$ (m), the side length; the stand time (s); $s_v$, $s_\omega$, the measured actual-to-commanded speed and yaw-rate ratios; the `TurnMode`; $r_x \in [-1, 1]$, the turn stick; $T_r$ (s), the turn ramp time; $\theta$ (deg), the `turn_test` angle (its turn lasts $T_{\mathrm{turn}}\,\theta / 90°$); $\omega_{\max} = 0.5$ rad/s, $v_{y,\max} = 0.3$ m/s.
- Outputs: $\mathcal S$, the list of `CommandSegment`s from Passive; `stand` ends after standing and `stand_trot` after entering Trotting, without $\mathcal S_{\mathrm{end}}$; `ValueError` for an unknown scenario.

<!-- CODE state_estimation/gait_commands.py build_schedule -->

```python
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
```

The durations are open loop, and the schedules never command zero velocity mid-run because the trot FSM's stepping switch has no hysteresis and the robot stumbled when it toggled (REPORT.md, Phase 3).

## 4. Build one turn with optional ramps

$$
\delta = T_r / 3
$$

$$
T_h = \max(0,\ T - T_r) + T_r - 2\delta
$$

$$
\int r_x(t)\,dt = r_x\Big(2\delta\big(\tfrac13 + \tfrac23\big) + T_h\Big) = r_x\,T
$$

- Inputs: The hold segment's name; $T$ (s), the turn duration at full rate; $l_y$, $r_x \in [-1, 1]$, the sticks during the turn; $T_r$ (s), the ramp time, 0 for an abrupt turn.
- Outputs: The turn's `CommandSegment`s: ramp-in steps at $r_x/3$ and $2r_x/3$ for $\delta$ each, the hold at $r_x$ for $T_h$, and the mirrored ramp-out.

<!-- CODE state_estimation/gait_commands.py build_turn_segments -->

```python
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
```

The integral, and so the nominal turn angle, is preserved only for $T \ge T_r$; a shorter turn overshoots, since the hold cannot be negative.

## 5. Compute the schedule duration

$$
T = \sum_k \Delta T_k
$$

- Inputs: $\Delta T_k$ (s), the segment durations.
- Outputs: $T$ (s), the schedule length in simulation time.

<!-- CODE state_estimation/gait_commands.py compute_schedule_duration -->

```python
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
```

It is logged at start-up so a run's length is known before it begins.

## 6. Get the active segment and command at a time

$$
T_k = \sum_{j < k} \Delta T_j
$$

$$
k(t) = k \ :\ T_k \le t < T_k + \Delta T_k
$$

$$
c(t) = \begin{cases} c_k, & t - T_k < T_{\mathrm{hold}} \\ 0, & \text{otherwise} \end{cases}
$$

- Inputs: The schedule; $t$ (s), the time since it started; $T_{\mathrm{hold}}$ (s), `command_hold_s`, default `COMMAND_HOLD_S` = 0.3 (the `drive_robot` parameter of the same name).
- Outputs: Segment $k(t)$, or none once $t \ge T$; $c(t)$, the FSM command to publish now.

<!-- CODE state_estimation/gait_commands.py get_command_at -->

```python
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
```

The controller keeps the last command it received, so a transition is pulsed for $T_{\mathrm{hold}}$, 0.3 s by default (15 messages at 50 Hz), and then reset to 0.

## 7. Check whether any joint has moved

$$
\text{moved} = \max_j \lvert q_j - q_{0,j}\rvert > \epsilon
$$

- Inputs: $\mathbf q \in \mathbb R^J$ (rad), the current joint angles; $\mathbf q_0 \in \mathbb R^J$ (rad), the initial ones; $\epsilon$ (rad), the threshold.
- Outputs: $\text{moved} \in \{\text{true}, \text{false}\}$.

<!-- CODE state_estimation/gait_commands.py has_joints_moved -->

```python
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
```

[drive_robot_node](drive_robot_node.md) uses it with $\epsilon$ = `joint_motion_rad` (0.05 rad) to confirm the first FSM transition.

## Sources

- legubiao, quadruped_ros2_control (`unitree_guide_controller`, `control_input_msgs`, `go2_description`, Gazebo playground), https://github.com/legubiao/quadruped_ros2_control
- [REPORT.md](../REPORT.md), the development report

## Notes

- When `turn_time` is shorter than `ramp_time`, `build_turn_segments` clamps the hold at zero before padding it, so the turn overshoots its nominal angle.
