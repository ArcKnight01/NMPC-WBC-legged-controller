# inverse_kinematics

[`inverse_kinematics.py`](../state_estimation/robot_model/inverse_kinematics.py)

## 1. Get the hip joint position of one leg

<a id="compute-hip-position-body-pseudocode"></a>

[contract:se-analytic-hip-offset](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#contract:se-analytic-hip-offset) · [`fk` · proposed analytic inverse kinematics beside the forward chain](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-hip-position-body) · [`state_estimation.robot_model.inverse_kinematics.compute_hip_position_body()`](../state_estimation/robot_model/inverse_kinematics.py#L45) · Exact · first-party analytic model helper.


$$
\mathbf h_i = \big(f_i\,h_x,\ s_i\,h_y,\ 0\big)
$$

- Inputs: $i$, leg index, 0 FL, 1 FR, 2 RL, 3 RR; $f_i \in \{+1, -1\}$, front (+1) or rear sign; $s_i \in \{+1, -1\}$, left (+1) or right side sign; $h_x = 0.1934$ m, $h_y = 0.0465$ m, hip offsets from the URDF.
- Outputs: $\mathbf h_i \in \mathbb R^3$ (m), hip joint position of leg $i$ in the base frame $B$.

<!-- CODE state_estimation/robot_model/inverse_kinematics.py compute_hip_position_body -->

```python
def compute_hip_position_body( leg_index : int ) -> np.ndarray:
    """
    Compute the hip joint position of one leg in the base frame.

    Parameters
    ----------
    leg_index : int
        Leg, order FOOT_NAMES (0 FL, 1 FR, 2 RL, 3 RR).

    Returns
    -------
    ndarray, shape (3,)
        h_i = ( +-HIP_OFFSET_X, +-HIP_OFFSET_Y, 0 ), m.
    """


    # pseudo-code:
    # h_i = ( s_front,i * HIP_OFFSET_X, s_side,i * HIP_OFFSET_Y, 0 )


    return np.array( [ LEG_FRONT_SIGNS[ leg_index ] * HIP_OFFSET_X, LEG_SIDE_SIGNS[ leg_index ] * HIP_OFFSET_Y, 0.0 ] )
```

The offsets live in `go2_constants.py` and a test checks them against the URDF joint origins.

## 2. Solve one leg's joint angles for a foot position

<a id="compute-leg-joint-angles-pseudocode"></a>

[contract:se-analytic-leg-inverse](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#contract:se-analytic-leg-inverse) · [`fk` · proposed analytic inverse kinematics beside the forward chain](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-leg-joint-angles) · [`state_estimation.robot_model.inverse_kinematics.compute_leg_joint_angles()`](../state_estimation/robot_model/inverse_kinematics.py#L70) · Exact · first-party analytic model helper.


$$
(x, y, z) = {}^{B}\mathbf r_i^{\mathrm{ref}} - \mathbf h_i
$$

$$
u_z = -\sqrt{\max\big(y^2 + z^2 - l_y^2,\ 0\big)}
$$

$$
q_1 = \operatorname{atan2}(z, y) - \operatorname{atan2}(u_z, s_i l_y)
$$

$$
c_3 = \frac{x^2 + u_z^2 - L_1^2 - L_2^2}{2 L_1 L_2}
$$

$$
q_3 = -\arccos\big(\operatorname{clip}(c_3, -1, 1)\big)
$$

$$
q_2 = \operatorname{atan2}(-x, -u_z) - \operatorname{atan2}\big(L_2\sin q_3,\ L_1 + L_2\cos q_3\big)
$$

$$
\mathbf q_i = \operatorname{clip}\big(\operatorname{wrap}(q_1, q_2, q_3),\ \mathbf q_{\min},\ \mathbf q_{\max}\big)
$$

$$
\text{exact} = \big[y^2 + z^2 \ge l_y^2\big] \wedge \big[\,|c_3| \le 1\,\big] \wedge \big[\text{no angle clipped}\big]
$$

Here $\operatorname{wrap}$ adds $2\pi$ to an angle below its lower limit and then subtracts $2\pi$ from one above its upper limit, once each.

- Inputs: ${}^{B}\mathbf r_i^{\mathrm{ref}} \in \mathbb R^3$ (m), target foot-sphere centre in $B$; $i$, leg index; $\mathbf h_i$ (m), hip position from block 1; $s_i$, side sign; $l_y = 0.0955$ m, hip-to-thigh offset; $L_1 = L_2 = 0.213$ m, thigh and calf lengths; $\mathbf q_{\min}, \mathbf q_{\max} \in \mathbb R^3$ (rad), joint limits, the same for every leg.
- Outputs: $\mathbf q_i = (q_1, q_2, q_3) \in \mathbb R^3$ (rad), hip, thigh and calf angles, always within the limits; exact (bool), false when the target is out of reach or an angle was clipped, in which case $\mathbf q_i$ is the nearest configuration found.

<!-- CODE state_estimation/robot_model/inverse_kinematics.py compute_leg_joint_angles -->

```python
def compute_leg_joint_angles( foot_position_body : np.ndarray, leg_index : int ) -> tuple[ np.ndarray, bool ]:
    """
    Compute the hip, thigh and calf angles that put one foot at a base-frame position.

    Parameters
    ----------
    foot_position_body : array_like, shape (3,)
        Foot-sphere centre in the base frame, m.
    leg_index : int
        Leg, order FOOT_NAMES (0 FL, 1 FR, 2 RL, 3 RR).

    Returns
    -------
    tuple[ ndarray, bool ]
        ( q, is_exact ): q = ( q_hip, q_thigh, q_calf ), rad, always within
        JOINT_LOWER_LIMITS..JOINT_UPPER_LIMITS; is_exact is False if the target
        was out of reach or a joint had to be clipped to its limit, in which
        case q is the nearest configuration found, not an exact solution.
    """


    # pseudo-code:
    # x, y, z = p - h_i                              (relative to the hip joint)
    # u_z = -sqrt( y^2 + z^2 - l_y^2 )               (leg length in the hip's y-z plane, foot below the hip)
    # q_hip = atan2( z, y ) - atan2( u_z, s_i l_y )
    # cos q_calf = ( x^2 + u_z^2 - L_1^2 - L_2^2 ) / ( 2 L_1 L_2 ),  q_calf = -acos( . )   (knee bent backwards)
    # q_thigh = atan2( -x, -u_z ) - atan2( L_2 sin q_calf, L_1 + L_2 cos q_calf )
    # clip squared and cosine terms that leave their range, wrap and clip to the joint limits;  is_exact = nothing clipped


    x, y, z             = np.asarray( foot_position_body, dtype = float ) - compute_hip_position_body( leg_index )
    signed_hip_to_thigh = LEG_SIDE_SIGNS[ leg_index ] * HIP_TO_THIGH_Y
    plane_length_square = y * y + z * z - HIP_TO_THIGH_Y * HIP_TO_THIGH_Y
    is_exact            = bool( plane_length_square >= 0.0 )
    u_z                 = -np.sqrt( max( plane_length_square, 0.0 ) )
    hip                 = np.arctan2( z, y ) - np.arctan2( u_z, signed_hip_to_thigh )


    knee_cosine         = ( x * x + u_z * u_z - THIGH_LENGTH * THIGH_LENGTH - CALF_LENGTH * CALF_LENGTH ) / ( 2.0 * THIGH_LENGTH * CALF_LENGTH )
    is_exact            = is_exact and bool( -1.0 <= knee_cosine <= 1.0 )
    calf                = -np.arccos( np.clip( knee_cosine, -1.0, 1.0 ) )
    thigh               = np.arctan2( -x, -u_z ) - np.arctan2( CALF_LENGTH * np.sin( calf ), THIGH_LENGTH + CALF_LENGTH * np.cos( calf ) )


    lower               = np.array( JOINT_LOWER_LIMITS )
    upper               = np.array( JOINT_UPPER_LIMITS )
    angles              = np.array( [ hip, thigh, calf ] )
    angles              = np.where( angles < lower, angles + 2.0 * np.pi, angles )   # the thigh range spans more than pi
    angles              = np.where( angles > upper, angles - 2.0 * np.pi, angles )
    clipped             = np.clip( angles, lower, upper )
    is_exact            = is_exact and bool( np.allclose( clipped, angles, rtol = 0.0, atol = 1e-12 ) )


    return clipped, is_exact
```

This is the foot-below-hip ($u_z < 0$), knee-backwards ($q_3 < 0$) branch, the only one the calf limits allow; the derivation is in the equation reference's 02_robot_model/02_leg_kinematics_and_inverse_kinematics.md.

## 3. Solve the joint angles of all four legs

<a id="compute-foot-joint-angles-pseudocode"></a>

[contract:se-analytic-four-leg-inverse](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#contract:se-analytic-four-leg-inverse) · [`fk` · proposed analytic inverse kinematics beside the forward chain](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-foot-joint-angles) · [`state_estimation.robot_model.inverse_kinematics.compute_foot_joint_angles()`](../state_estimation/robot_model/inverse_kinematics.py#L128) · Exact · first-party analytic model helper.


$$
(\mathbf q_i,\ \text{exact}_i) = IK_i\big({}^{B}\mathbf r_i^{\mathrm{ref}}\big)
$$

- Inputs: ${}^{B}\mathbf r_i^{\mathrm{ref}}$ (m), target foot-sphere centres in $B$, (4, 3), FL, FR, RL, RR.
- Outputs: $\mathbf Q$ (rad), (4, 3), rows the legs and columns hip, thigh, calf; $\text{exact}_i$, (4,) bool, as in block 2.

<!-- CODE state_estimation/robot_model/inverse_kinematics.py compute_foot_joint_angles -->

```python
def compute_foot_joint_angles( foot_positions_body : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the joint angles of all four legs from the four foot positions.

    Parameters
    ----------
    foot_positions_body : array_like, shape (4, 3)
        Foot-sphere centres in the base frame, m, order FL, FR, RL, RR.

    Returns
    -------
    tuple[ ndarray, ndarray ]
        ( q, is_exact ): q shape (4, 3), rad, rows per leg and columns hip,
        thigh, calf (q.ravel() is in JOINT_NAMES order); is_exact shape (4,),
        bool, as in compute_leg_joint_angles.
    """


    # pseudo-code:
    # for each leg i:  q_i, exact_i = compute_leg_joint_angles( p_i, i )


    solutions = [ compute_leg_joint_angles( foot_positions_body[ i ], i ) for i in range( NUM_FEET ) ]


    return np.array( [ q for q, _ in solutions ] ), np.array( [ exact for _, exact in solutions ] )
```

The leg loop $i = 1..4$ calls block 2, and $\mathbf Q$ flattened row by row is in `JOINT_NAMES` order.

## Sources

- Go2 equation reference, 02_robot_model/02_leg_kinematics_and_inverse_kinematics.md (leg chain, closed-form inverse, reach).
- Unitree Go2 description, package `go2_description` (`urdf/robot.urdf`, `xacro/const.xacro`) in quadruped_ros2_control, https://github.com/legubiao/quadruped_ros2_control
- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse and N. Mansard, The Pinocchio C++ Library: A Fast and Flexible Implementation of Rigid Body Dynamics Algorithms and Their Analytical Derivatives, Proc. IEEE/SICE Int. Symp. System Integration (SII), pp. 614–619, 2019. https://github.com/stack-of-tasks/pinocchio (forward kinematics used by the round-trip tests).
- [robot_model/design.md](../state_estimation/robot_model/design.md), the robot-model design document with the formulations and tests.
- [REPORT.md](../REPORT.md), section "Phase 6: inverse kinematics".

## Notes

- Unreachable targets do not raise: the clipped configuration comes back with exact = False, so callers must check the flag.
- The equation reference also describes the numerical (Newton and damped least squares) inverse used by the swing code; this file implements only the closed form.
