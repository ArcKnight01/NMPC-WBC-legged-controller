# waypoint_follower

[`waypoint_follower.py`](../state_estimation/waypoint_follower.py)

## 1. Get the corners of the square

$$
(\mathbf w_1,\ \mathbf w_2,\ \mathbf w_3,\ \mathbf w_4) = \big((s, 0),\ (s, s),\ (0, s),\ (0, 0)\big)
$$

- Inputs: $s$ (m), the side length.
- Outputs: $\mathbf w_{1:4} \in \mathbb R^{4 \times 2}$ (m), the corners in the start frame, counter-clockwise, ending at the start.

<!-- CODE state_estimation/waypoint_follower.py get_square_waypoints -->

```python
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
```

The start frame has its origin and $x$ axis at the robot's position and heading when following starts, so the first leg is straight ahead and the second strafes left.

## 2. Compute the planar yaw rotation

$$
\mathbf R(\psi) = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix}
$$

- Inputs: $\psi$ (rad), a heading, counter-clockwise about $z$.
- Outputs: $\mathbf R(\psi) \in SO(2)$, the upper-left 2×2 block of $\mathbf R_z(\psi)$.

<!-- CODE state_estimation/waypoint_follower.py compute_yaw_rotation -->

```python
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
```

Roll and pitch are ignored throughout the follower, which is planar.

## 3. Express a waypoint in the feedback frame

$$
{}^{F}\mathbf w = \mathbf p_0 + \mathbf R(\psi_0)\,\mathbf w
$$

- Inputs: $\mathbf w \in \mathbb R^2$ (m), the waypoint in the start frame; $\mathbf p_0 \in \mathbb R^2$ (m) and $\psi_0$ (rad), the start pose in the feedback frame $F$ (odom or world).
- Outputs: ${}^{F}\mathbf w \in \mathbb R^2$ (m), the waypoint in the feedback frame.

<!-- CODE state_estimation/waypoint_follower.py compute_waypoint_in_feedback_frame -->

```python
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
```

With the estimator as feedback the corners are where the estimator believes they are, which is what the waypoint test measures.

## 4. Compute the body-frame velocity command

$$
\mathbf e = {}^{F}\mathbf w - \mathbf p
$$

$$
d = \lVert\mathbf e\rVert
$$

$$
v = \operatorname{clip}\big(k\,d,\ v_{\min},\ v_{\max}\big)
$$

$$
{}^{F}\mathbf v = v\,\frac{\mathbf e}{d}
$$

$$
{}^{B}\mathbf v = \mathbf R(\psi)^\top\,{}^{F}\mathbf v
$$

The command is $\mathbf 0$ once $d < d_{\mathrm{tol}}$.

- Inputs: $\mathbf p \in \mathbb R^2$ (m) and $\psi$ (rad), the current pose from the feedback; ${}^{F}\mathbf w \in \mathbb R^2$ (m), the target; $k$ (1/s), the gain; $v_{\min}$, $v_{\max}$ (m/s), the speed floor and limit; $d_{\mathrm{tol}}$ (m), the tolerance (`FollowerGains`).
- Outputs: ${}^{B}\mathbf v \in \mathbb R^2$ (m/s), the forward and lateral velocity command in the current heading; $d$ (m), the distance to the target.

<!-- CODE state_estimation/waypoint_follower.py compute_body_velocity_command -->

```python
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
```

The floor of 0.05 m/s keeps the trot FSM stepping (it stops below 0.03 m/s) until the tolerance is met, instead of the speed decaying to zero near the corner.

## 5. Compute the heading-hold yaw rate

$$
e_\psi = \big((\psi_0 - \psi + \pi) \bmod 2\pi\big) - \pi
$$

$$
\omega = \operatorname{clip}\big(k_\psi\,e_\psi,\ -\omega_{\max},\ \omega_{\max}\big)
$$

- Inputs: $\psi$ (rad), the current heading; $\psi_0$ (rad), the heading to hold; $k_\psi$ (1/s), the gain; $\omega_{\max}$ (rad/s), the limit.
- Outputs: $\omega$ (rad/s), the yaw-rate command; $e_\psi \in [-\pi, \pi)$ (rad), the wrapped heading error.

<!-- CODE state_estimation/waypoint_follower.py compute_yaw_rate_command -->

```python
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
```

The 0.15 rad/s limit stays below the controller's 0.2 rad/s stepping threshold, so heading hold alone never forces stepping.

## 6. Compute the yaw stick for a yaw rate

**Controller map (Trotting).**

$$
\omega_z = -\omega_{z,\max}\,r_x
$$

**Inverse (as computed).**

$$
r_x = \operatorname{clip}\big(-\omega / \omega_{z,\max},\ -1,\ 1\big)
$$

- Inputs: $\omega$ (rad/s), the yaw-rate command; $\omega_{z,\max} = 0.5$ rad/s, the controller's rate at $\lvert r_x\rvert = 1$.
- Outputs: $r_x \in [-1, 1]$, the right-stick value; negative turns left.

<!-- CODE state_estimation/waypoint_follower.py compute_rx_from_yaw_rate -->

```python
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
```

The sign flip is the controller's convention ([gait_commands](gait_commands.md)).

## 7. Compute the left sticks for a body velocity

**Controller map (Trotting).**

$$
v_x = v_{x,\max}\,l_y
$$

$$
v_y = -v_{y,\max}\,l_x
$$

**Inverse (as computed).**

$$
l_y = \operatorname{clip}\big(v_x / v_{x,\max},\ -1,\ 1\big)
$$

$$
l_x = \operatorname{clip}\big(-v_y / v_{y,\max},\ -1,\ 1\big)
$$

- Inputs: ${}^{B}\mathbf v = (v_x, v_y)$ (m/s), the body velocity command; $v_{x,\max} = 0.4$ m/s and $v_{y,\max} = 0.3$ m/s, the controller's limits.
- Outputs: $(l_x, l_y) \in [-1, 1]^2$, the left-stick values.

<!-- CODE state_estimation/waypoint_follower.py compute_sticks_from_body_velocity -->

```python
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
```

The controller overshoots the commanded speed by about 27 % in simulation; the closed loop absorbs it, so no scale is applied here.

## 8. Compute the waypoint errors in the start frame

$$
\mathbf e_k = \mathbf R(\psi_0)^\top(\mathbf p_k - \mathbf p_0) - \mathbf w_k
$$

- Inputs: $\mathbf p_k \in \mathbb R^{K \times 2}$ (m), the ground-truth positions when each corner was declared reached, world frame; $\mathbf p_0 \in \mathbb R^2$ (m) and $\psi_0$ (rad), the ground-truth start pose; $\mathbf w_k \in \mathbb R^{K \times 2}$ (m), the start-frame corners.
- Outputs: $\mathbf e_k \in \mathbb R^{K \times 2}$ (m), the true reached positions minus the corners, start frame.

<!-- CODE state_estimation/waypoint_follower.py compute_waypoint_errors -->

```python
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
```

Using ground truth here, while the follower used the estimator, makes $\mathbf e_k$ the estimator's drift plus the tolerance; the along- and cross-track split is in [evaluate_waypoints.py](../tools/evaluate_waypoints.py).

## Sources

- T. Foote and M. Purvis, *REP 103: Standard Units of Measure and Coordinate Conventions*, ROS Enhancement Proposal, 2010, https://www.ros.org/reps/rep-0103.html
- legubiao, quadruped_ros2_control (`unitree_guide_controller`, `control_input_msgs`, `go2_description`, Gazebo playground), https://github.com/legubiao/quadruped_ros2_control
- Go2 equation reference, 07_navigation/03_trajectory_follower.md (Trajectory follower)
- [REPORT.md](../REPORT.md), the development report

## Notes

- This test tool differs from the team's trajectory follower in the equation reference (07_navigation/03): it holds the start heading and strafes with a saturated proportional velocity instead of turning toward each waypoint with a unicycle command, because the `unitree_guide_controller` falls after turning 50 to 90° (REPORT.md, Phase 3).
