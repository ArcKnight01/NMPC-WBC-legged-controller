# odometry_output

[`odometry_output.py`](../state_estimation/odometry_output.py)

![State Estimation: Odometry Fusion and Output](../../docs/diagrams/components/State_Estimation/subcomponents/Odometry_Fusion_and_Output/state_estimation_odometry_fusion_and_output.svg)

## 1. Express the twist in the requested frame

<a id="compute-twist-pseudocode"></a>

[alg:se-compute-twist](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-twist) · [`se_fuse` / `conv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-twist) · [`state_estimation.odometry_output.compute_twist()`](../state_estimation/odometry_output.py#L31) · Exact · custom estimator runtime.


$$
{}^{B}\boldsymbol\omega = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g
$$

For `BASE`:

$$
(\mathbf v_{\mathrm{out}},\ \boldsymbol\omega_{\mathrm{out}}) = \big(\hat{\mathbf R}^\top\hat{\mathbf v},\ {}^{B}\boldsymbol\omega\big)
$$

For `WORLD`:

$$
(\mathbf v_{\mathrm{out}},\ \boldsymbol\omega_{\mathrm{out}}) = \big(\hat{\mathbf v},\ \hat{\mathbf R}\,{}^{B}\boldsymbol\omega\big)
$$

- Inputs: $\hat{\mathbf v}$, (3,), m/s, $W$; $\hat{\mathbf R} = \mathbf R_{WB}$, (3, 3); $\hat{\mathbf b}_g$, (3,), rad/s; $\tilde{\boldsymbol\omega}$, latest gyroscope sample, (3,), rad/s, $B$; the twist frame (`BASE` or `WORLD`).
- Outputs: $\mathbf v_{\mathrm{out}}$, (3,), m/s, and $\boldsymbol\omega_{\mathrm{out}}$, (3,), rad/s, both in the chosen frame.

<!-- CODE state_estimation/odometry_output.py compute_twist -->

```python
def compute_twist( state : EkfState, gyro_measured : np.ndarray, twist_frame : TwistFrame ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the (linear, angular) velocity in the requested frame.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    gyro_measured : array_like, shape (3,)
        Latest gyroscope sample, body frame.
    twist_frame : TwistFrame
        BASE: v_b = R^T v, w_b = w_m - b_g (REP 105, default).
        WORLD: v = v_world, w = R (w_m - b_g).

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        Linear (3,) and angular (3,) velocity.

    Raises
    ------
    ValueError
        If twist_frame is not a TwistFrame value (from TwistFrame).
    """


    # pseudo-code:
    # w_b = w_m - b_g
    # base:  ( R^T v, w_b ) ; world: ( v, R w_b )


    w_body = get_body_angular_velocity( state, gyro_measured )


    match TwistFrame( twist_frame ):
        case TwistFrame.BASE:
            return get_body_linear_velocity( state ), w_body
        case TwistFrame.WORLD:
            return state.velocity.copy(), state.rotation @ w_body
```

`BASE` follows REP 105; `WORLD` is what the OCS2 controller's `FromOdomTopic` expects (`twist_frame:=world`).

## 2. Express the linear-velocity covariance in the twist frame

<a id="compute-linear-velocity-covariance-pseudocode"></a>

[alg:se-compute-linear-velocity-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-linear-velocity-covariance) · [`se_fuse` / `cexp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-linear-velocity-covariance) · [`state_estimation.odometry_output.compute_linear_velocity_covariance()`](../state_estimation/odometry_output.py#L74) · Exact · custom estimator runtime.


For `WORLD`:

$$
\boldsymbol\Sigma_v = \mathbf P_{vv}
$$

For `BASE`:

$$
\boldsymbol\Sigma_v = \hat{\mathbf R}^\top\mathbf P_{vv}\,\hat{\mathbf R}
$$

- Inputs: $\mathbf P_{vv}$, velocity block of the error-state covariance, (3, 3), m²/s², $W$; $\hat{\mathbf R}$, (3, 3); the twist frame.
- Outputs: $\boldsymbol\Sigma_v$, (3, 3), m²/s², in the twist frame.

<!-- CODE state_estimation/odometry_output.py compute_linear_velocity_covariance -->

```python
def compute_linear_velocity_covariance( state : EkfState, twist_frame : TwistFrame ) -> np.ndarray:
    """
    Compute the 3x3 linear-velocity covariance in the requested frame.

    The filter's velocity covariance P_vv is in the world frame; in the base
    frame it is R^T P_vv R.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    twist_frame : TwistFrame
        Frame of the published twist.

    Returns
    -------
    ndarray, shape (3, 3)
        Linear-velocity covariance.
    """


    # pseudo-code:
    # world: P_vv ; base: R^T P_vv R


    p_vv = state.covariance[ IDX_V, IDX_V ]
    if TwistFrame( twist_frame ) == TwistFrame.WORLD:
        return p_vv.copy()


    return state.rotation.T @ p_vv @ state.rotation
```

$\hat{\mathbf R}$ is treated as exact, so the attitude uncertainty's contribution to $\hat{\mathbf R}^\top\hat{\mathbf v}$ is left out (see Notes).

## 3. Assemble the pose covariance

<a id="compute-pose-covariance-pseudocode"></a>

[alg:se-compute-pose-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-pose-covariance) · [`se_fuse` / `cexp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-pose-covariance) · [`state_estimation.odometry_output.compute_pose_covariance()`](../state_estimation/odometry_output.py#L109) · Exact · custom estimator runtime.


$$
\boldsymbol\Sigma_{\mathrm{pose}} = \begin{bmatrix} \mathbf P_{pp} & \mathbf 0 \\ \mathbf 0 & \mathbf P_{\theta\theta} \end{bmatrix}
$$

- Inputs: $\mathbf P_{pp}$, position block, (3, 3), m², $W$; $\mathbf P_{\theta\theta}$, rotation-error block, (3, 3), rad², $B$ axes.
- Outputs: $\boldsymbol\Sigma_{\mathrm{pose}}$, (6, 6), the `pose.covariance` of `nav_msgs/Odometry`.

<!-- CODE state_estimation/odometry_output.py compute_pose_covariance -->

```python
def compute_pose_covariance( state : EkfState ) -> np.ndarray:
    """
    Compute the 6x6 pose covariance of nav_msgs/Odometry from the filter covariance.

    Parameters
    ----------
    state : EkfState
        Current estimate.

    Returns
    -------
    ndarray, shape (6, 6)
        Block diagonal: position (m^2, world frame), then orientation error (rad^2); the cross terms are zero.
    """


    # pseudo-code:
    # Sigma_pose = blockdiag( P_pp, P_thth )


    pose_covariance              = np.zeros( ( 6, 6 ) )
    pose_covariance[ :3, :3 ]    = state.covariance[ IDX_P, IDX_P ]
    pose_covariance[ 3:, 3: ]    = state.covariance[ IDX_TH, IDX_TH ]


    return pose_covariance
```

$\mathbf P_{\theta\theta}$ is the covariance of the right (base-axis) error $\delta\boldsymbol\theta$, and the cross terms $\mathbf P_{p\theta}$ are dropped (see Notes).

## 4. Assemble the twist covariance

<a id="compute-twist-covariance-pseudocode"></a>

[alg:se-compute-twist-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-twist-covariance) · [`se_fuse` / `cexp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-twist-covariance) · [`state_estimation.odometry_output.compute_twist_covariance()`](../state_estimation/odometry_output.py#L139) · Exact · custom estimator runtime.


$$
\boldsymbol\Sigma_{\mathrm{twist}} = \begin{bmatrix} \boldsymbol\Sigma_v & \mathbf 0 \\ \mathbf 0 & \sigma_g^2\mathbf I_3 \end{bmatrix}
$$

- Inputs: $\boldsymbol\Sigma_v$ from [block 2](#2-express-the-linear-velocity-covariance-in-the-twist-frame), (3, 3), m²/s²; $\sigma_g$, gyroscope white-noise standard deviation (`noise.gyro_noise`).
- Outputs: $\boldsymbol\Sigma_{\mathrm{twist}}$, (6, 6), the `twist.covariance` of `nav_msgs/Odometry`.

<!-- CODE state_estimation/odometry_output.py compute_twist_covariance -->

```python
def compute_twist_covariance( state : EkfState, twist_frame : TwistFrame, gyro_noise : float ) -> np.ndarray:
    """
    Compute the 6x6 twist covariance of nav_msgs/Odometry.

    Parameters
    ----------
    state : EkfState
        Current estimate.
    twist_frame : TwistFrame
        Frame of the published twist.
    gyro_noise : float
        Gyroscope white-noise standard deviation, rad/s.

    Returns
    -------
    ndarray, shape (6, 6)
        Block diagonal: linear velocity in the twist frame (m^2/s^2), then angular velocity sigma_g^2 I (rad^2/s^2).
    """


    # pseudo-code:
    # Sigma_twist = blockdiag( P_vv in the twist frame, sigma_g^2 I )


    twist_covariance             = np.zeros( ( 6, 6 ) )
    twist_covariance[ :3, :3 ]   = compute_linear_velocity_covariance( state, twist_frame )
    twist_covariance[ 3:, 3: ]   = np.eye( 3 ) * gyro_noise**2


    return twist_covariance
```

$\sigma_g^2\mathbf I_3$ is isotropic and so the same in both twist frames; the gyroscope-bias uncertainty $\mathbf P_{b_g b_g}$ is not added.

## 5. Assemble the rigid-body state

<a id="build-rigid-body-state-pseudocode"></a>

[alg:se-build-rigid-body-state](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-build-rigid-body-state) · [`se_fuse` / `asm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-build-rigid-body-state) · [`state_estimation.odometry_output.build_rigid_body_state()`](../state_estimation/odometry_output.py#L180) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf x_{\mathrm{rbd}} = (\boldsymbol\theta_b,\ \mathbf p_b,\ \mathbf q_j,\ \boldsymbol\omega_b,\ \mathbf v_b,\ \dot{\mathbf q}_j) \in \mathbb R^{36}
$$

$$
\boldsymbol\theta_b = \mathrm{zyx}(\hat{\mathbf R}_{WB}),\qquad \boldsymbol\omega_b = \hat{\mathbf R}_{WB}(\tilde{\boldsymbol\omega} - \hat{\mathbf b}_g),\qquad \mathbf v_b = \hat{\mathbf v}
$$

- Inputs: $\hat X^+$; $\tilde{\boldsymbol\omega}$, (3,), rad/s; $\mathbf q_j$, $\dot{\mathbf q}_j$, (12,) each, FL FR RL RR × (hip, thigh, calf).
- Outputs: $\mathbf x_{\mathrm{rbd}}$, (36,): ZYX (yaw, pitch, roll) rad, position m, joints rad, world angular rad/s, world linear m/s, joint rates rad/s.

<!-- CODE state_estimation/odometry_output.py build_rigid_body_state -->

```python
def build_rigid_body_state( state : EkfState, gyro_measured : np.ndarray, joint_positions : np.ndarray, joint_velocities : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Build OCS2's 36-entry rigid-body state from the estimate and the joint states.

    Parameters
    ----------
    state : EkfState
        Posterior estimate X+.
    gyro_measured : array_like, shape (3,)
        Latest gyroscope sample, body frame, rad/s.
    joint_positions : array_like, shape (12,)
        q_j, FL, FR, RL, RR x ( hip, thigh, calf ), rad.
    joint_velocities : array_like, shape (12,)
        q_dot_j, same order, rad/s.

    Returns
    -------
    ndarray, shape (36,)
        x_rbd = ( theta_b, p_b, q_j, omega_b, v_b, q_dot_j ).

    Notes
    -----
    theta_b = zyx( R ) = ( yaw, pitch, roll ) ; p_b = p ;
    omega_b = R ( w_m - b_g ) (world) ; v_b = v (world).
    Layout as RigidBodyState.msg (traversability_aware_legged_interfaces).
    Review: state_output_review.md recommends not exporting x_rbd (the MPC
    builds it from Odometry and JointState); keep or drop.
    """


    # pseudo-code:
    # ( roll, pitch, yaw ) = compute_euler_zyx( R )   (evaluation module) ; theta_b = ( yaw, pitch, roll )
    # ( v_W, omega_W )     = compute_twist( x, w_m, WORLD )
    # x_rbd = [ theta_b, p, q_j, omega_W, v_W, q_dot_j ]


    roll, pitch, yaw                  = compute_euler_zyx( state.rotation )
    linear_velocity, angular_velocity = compute_twist( state, gyro_measured, TwistFrame.WORLD )


    return np.concatenate( [ [ yaw, pitch, roll ], state.position, joint_positions, angular_velocity, linear_velocity, joint_velocities ] )
```

Layout of `RigidBodyState.msg`; `state_output_review.md` recommends not exporting it. Source: `03_odometry_fusion_and_output.md`, \"Output assembly\". Implemented as written: $\boldsymbol\theta_b$ = (yaw, pitch, roll) from `evaluation.compute_euler_zyx`, velocities from `compute_twist( ..., WORLD )`; this adds an import of `evaluation` to `odometry_output`.

## 6. Export the base-state covariance

<a id="compute-base-state-covariance-pseudocode"></a>

[alg:se-compute-base-state-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-base-state-covariance) · [`se_fuse` / `cexp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-base-state-covariance) · [`state_estimation.odometry_output.compute_base_state_covariance()`](../state_estimation/odometry_output.py#L226) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\boldsymbol\Sigma_b = \operatorname{blockdiag}\big(\mathbf E\,\mathbf P_{\theta\theta}\mathbf E^\top,\ \mathbf P_{pp},\ \hat{\mathbf R}(\sigma_g^2/\Delta t\,\mathbf I + \mathbf P_{b_gb_g})\hat{\mathbf R}^\top,\ \mathbf P_{vv}\big)
$$

$$
\mathbf E = \begin{bmatrix} 0 & \sin\phi/\cos\vartheta & \cos\phi/\cos\vartheta \\ 0 & \cos\phi & -\sin\phi \\ 1 & \sin\phi\tan\vartheta & \cos\phi\tan\vartheta \end{bmatrix}\quad\text{(rows yaw, pitch, roll; } \phi \text{ roll, } \vartheta \text{ pitch; from } \boldsymbol\omega_B = \mathbf W(\boldsymbol\theta)\dot{\boldsymbol\theta} \text{ inverted)}
$$

- Inputs: $\mathbf P$, (27, 27); $\hat{\mathbf R}$; $\sigma_g$, rad/s/√Hz; $\Delta t$, s; $\mathbf E = \partial\,\mathrm{zyx}/\partial\delta\boldsymbol\theta$.
- Outputs: $\boldsymbol\Sigma_b$, (12, 12), order $(\boldsymbol\theta_b, \mathbf p, \boldsymbol\omega_W, \mathbf v_W)$.

<!-- CODE state_estimation/odometry_output.py compute_base_state_covariance -->

```python
def compute_base_state_covariance( state : EkfState, gyro_noise : float, dt : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the covariance of the base state x_b = ( theta_b, p_b, omega_b, v_b ).

    Parameters
    ----------
    state : EkfState
        Posterior estimate.
    gyro_noise : float
        sigma_g, gyroscope white-noise density, rad/s/sqrt(Hz).
    dt : float
        IMU sample period, s (turns the density into a per-sample variance).

    Returns
    -------
    ndarray, shape (12, 12)
        Sigma_b, block diagonal in the order ( theta_b ZYX, p, omega_W, v_W ).

    Notes
    -----
    Sigma_theta = E P_thth E^T with E = d zyx / d dtheta at R (right error);
    Sigma_p = P_pp ; Sigma_omega = R ( sigma_g^2 / dt I + P_bgbg ) R^T ;
    Sigma_v = P_vv. Cross terms omitted.
    Review: the reference gives no equation; keep the cross terms (P_p theta,
    P_v theta) or not; who consumes Sigma_b.
    """


    # pseudo-code:
    # E           = Jacobian of the ZYX angles with respect to the right rotation error at R
    # Sigma_theta = E P_thth E^T ; Sigma_p = P_pp ; Sigma_v = P_vv
    # Sigma_omega = R ( sigma_g^2 / dt I3 + P_bgbg ) R^T
    # Sigma_b     = blockdiag( Sigma_theta, Sigma_p, Sigma_omega, Sigma_v )
    #
    # E rows ( yaw, pitch, roll ), from w_B = W( theta ) theta_dot inverted for R = Rz( yaw ) Ry( pitch ) Rx( roll ):
    #     yaw   = [ 0, sin( roll ) / cos( pitch ), cos( roll ) / cos( pitch ) ]
    #     pitch = [ 0, cos( roll ),                -sin( roll ) ]
    #     roll  = [ 1, sin( roll ) tan( pitch ),   cos( roll ) tan( pitch ) ]
    # (singular at pitch = +-90 deg, the ZYX gimbal lock)


    roll, pitch, _ = compute_euler_zyx( state.rotation )
    euler_jacobian = np.array( [ [ 0.0, np.sin( roll ) / np.cos( pitch ), np.cos( roll ) / np.cos( pitch ) ],
                                 [ 0.0, np.cos( roll ),                   -np.sin( roll ) ],
                                 [ 1.0, np.sin( roll ) * np.tan( pitch ), np.cos( roll ) * np.tan( pitch ) ] ] )


    rot                               = state.rotation
    base_covariance                   = np.zeros( ( 12, 12 ) )
    base_covariance[ 0 : 3, 0 : 3 ]   = euler_jacobian @ state.covariance[ IDX_TH, IDX_TH ] @ euler_jacobian.T
    base_covariance[ 3 : 6, 3 : 6 ]   = state.covariance[ IDX_P, IDX_P ]
    base_covariance[ 6 : 9, 6 : 9 ]   = rot @ ( gyro_noise**2 / dt * np.eye( 3 ) + state.covariance[ IDX_BG, IDX_BG ] ) @ rot.T
    base_covariance[ 9 : 12, 9 : 12 ] = state.covariance[ IDX_V, IDX_V ]


    return base_covariance
```

Proposed form: the reference gives no equation (see `code_vs_design_review.md` C4). Source: diagram block \"Export Covariance\". Implemented choice (review): $\mathbf E$ written out analytically (singular at pitch $\pm 90^\circ$), $\sigma_g^2/\Delta t$ as the per-sample gyro variance, cross terms omitted.

## Sources

- W. Meeussen, "REP 105: Coordinate Frames for Mobile Platforms", ROS Enhancement Proposal, 2010, https://www.ros.org/reps/rep-0105.html.
- Open Robotics, `nav_msgs/msg/Odometry` message definition, ROS 2 common_interfaces.
- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, "State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU", Robotics: Science and Systems VIII, Sydney, 2012, pp. 17-24, doi:10.15607/RSS.2012.VIII.003.
- J. Solà, "Quaternion kinematics for the error-state Kalman filter", arXiv:1711.02508, 2017.
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md (target design: output and proposed odometry fusion).
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (output twist as coded).
- [overview.md](../docs/overview.md), [README.md](../README.md) and [ekf_core.md](ekf_core.md), the velocity-frame convention and the filter state.
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly", and the Odometry Fusion & Output diagram block "Export Covariance" (proposed stubs).

## Notes

- `nav_msgs/Odometry` documents the orientation covariance about fixed axes, which would be $\hat{\mathbf R}\,\mathbf P_{\theta\theta}\,\hat{\mathbf R}^\top$, not the base-axis $\mathbf P_{\theta\theta}$ of [block 3](#3-assemble-the-pose-covariance); the base-frame $\boldsymbol\Sigma_v$ of [block 2](#2-express-the-linear-velocity-covariance-in-the-twist-frame) also omits $[{}^{B}\mathbf v]_\times\mathbf P_{\theta\theta}[{}^{B}\mathbf v]_\times^\top$ and the cross terms.
- `EkfNoise.gyro_noise` is a white-noise density in rad/s/√Hz, so $\sigma_g^2$ in [block 4](#4-assemble-the-twist-covariance) has units rad²/s rather than the rad²/s² of a per-sample variance; the angular covariance is off by the sample-rate factor.
- The target design fuses external odometry by covariance intersection; this file only formats the filter output, with no fusion.
- Blocks 5-6 are proposed functions, implemented 2026-12-06 as direct transcriptions but not wired (nothing calls them); see [proposed_stubs.md](../docs/proposed_stubs.md).
