# odometry_fusion

[`odometry_fusion.py`](../state_estimation/odometry_fusion.py)

Proposed module: every function is implemented (2026-12-06) as a direct transcription of its equation, but none is called by the node or the replay (not wired).

![State Estimation: Odometry Fusion and Output](../../docs/diagrams/components/State_Estimation/subcomponents/Odometry_Fusion_and_Output/state_estimation_odometry_fusion_and_output.svg)

## 1. Check the odometry time offset

<a id="is-odometry-time-aligned-pseudocode"></a>

[alg:se-is-odometry-time-aligned](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-is-odometry-time-aligned) · [`se_fuse` / `ts`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-odometry-time-aligned) · [`state_estimation.odometry_fusion.is_odometry_time_aligned()`](../state_estimation/odometry_fusion.py#L72) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\big|t_{\mathrm{odo}} - t\big| \le \Delta t_{\max}
$$

- Inputs: $t_{\mathrm{odo}}$, s; $t$, estimate stamp, s; $\Delta t_{\max}$, s.
- Outputs: Whether to fuse, bool.

<!-- CODE state_estimation/odometry_fusion.py is_odometry_time_aligned -->

```python
def is_odometry_time_aligned( odometry_time : float, estimate_time : float, max_time_offset : float ) -> bool:
    """
    Proposed, not wired. Determine whether an odometry sample is close enough in time to the estimate to be fused.

    Parameters
    ----------
    odometry_time : float
        t_odo, stamp of the (possibly interpolated) odometry pose, s.
    estimate_time : float
        t, stamp of the filter estimate (the IMU sample's), s.
    max_time_offset : float
        Delta t_max, largest accepted offset, s.

    Returns
    -------
    bool
        | t_odo - t | <= Delta t_max.

    Notes
    -----
    aligned = | t_odo - t | <= Delta t_max.
    Review: Delta t_max, and whether late odometry should instead be fused
    against a buffered past estimate.
    """


    # Reference: alg:se-is-odometry-time-aligned
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-time-aligned-pseudocode
    # pseudo-code:
    # aligned = | t_odo - t | <= dt_max


    return bool( abs( odometry_time - estimate_time ) <= max_time_offset )
```

Proposed form; the diagram block \"Align Timestamps\" has no equation. Implemented choice (review): inclusive bound $|t_{\mathrm{odo}} - t| \le \Delta t_{\max}$.

## 2. Interpolate the odometry pose to the estimate time

<a id="compute-interpolated-odometry-pose-pseudocode"></a>

[alg:se-compute-interpolated-odometry-pose](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-interpolated-odometry-pose) · [`se_fuse` / `ts`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-interpolated-odometry-pose) · [`state_estimation.odometry_fusion.compute_interpolated_odometry_pose()`](../state_estimation/odometry_fusion.py#L108) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\alpha = \frac{t - t_a}{t_b - t_a},\qquad \mathbf p(t) = \mathbf p_a + \alpha(\mathbf p_b - \mathbf p_a),\qquad \mathbf R(t) = \mathbf R_a\,\mathrm{Exp}\big(\alpha\,\mathrm{Log}(\mathbf R_a^\top\mathbf R_b)\big)
$$

- Inputs: $t_a \le t \le t_b$, s; $\mathbf p_a, \mathbf p_b$, (2, 3), m; $\mathbf R_a, \mathbf R_b$, (2, 3, 3); $t$, s.
- Outputs: $\mathbf p(t)$, (3,), m; $\mathbf R(t)$, (3, 3); odometry frame.

<!-- CODE state_estimation/odometry_fusion.py compute_interpolated_odometry_pose -->

```python
def compute_interpolated_odometry_pose( times : np.ndarray, positions : np.ndarray, rotations : np.ndarray, query_time : float ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed, not wired. Compute the odometry pose at the estimate's time from the two bracketing samples.

    Parameters
    ----------
    times : array_like, shape (2,)
        t_a <= t <= t_b, stamps of the two odometry samples, s.
    positions : array_like, shape (2, 3)
        p_a, p_b in the odometry frame, m.
    rotations : array_like, shape (2, 3, 3)
        R_a, R_b, odometry frame <- base.
    query_time : float
        t, the estimate's stamp, s.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        p( t ), shape (3,), and R( t ), shape (3, 3), in the odometry frame.

    Notes
    -----
    alpha = ( t - t_a ) / ( t_b - t_a ) ;
    p( t ) = p_a + alpha ( p_b - p_a ) ;
    R( t ) = R_a Exp( alpha Log( R_a^T R_b ) ).
    """


    # Reference: alg:se-compute-interpolated-odometry-pose
    # Companion: ../pseudocode/odometry_fusion.md#compute-interpolated-odometry-pose-pseudocode
    # pseudo-code:
    # alpha = ( t - t_a ) / ( t_b - t_a )
    # p = p_a + alpha ( p_b - p_a )
    # R = R_a Exp( alpha Log( R_a^T R_b ) )


    alpha    = ( query_time - times[ 0 ] ) / ( times[ 1 ] - times[ 0 ] )
    position = positions[ 0 ] + alpha * ( positions[ 1 ] - positions[ 0 ] )
    rotation = rotations[ 0 ] @ compute_so3_exp( alpha * compute_so3_log( rotations[ 0 ].T @ rotations[ 1 ] ) )


    return position, rotation
```

Proposed form for \"Align Timestamps\". Implemented as written; $\alpha$ is not clipped, so a query outside $[t_a, t_b]$ extrapolates.

## 2a. Anchor the odometry frame in the filter world frame

<a id="compute-odometry-anchor-transform-pseudocode"></a>

[alg:se-compute-odometry-anchor-transform](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-anchor-transform) · [`state_estimation.odometry_fusion.compute_odometry_anchor_transform()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-06 (external_odometry_topic).

$$
\mathbf T_{WO} = \hat{\mathbf T}_{WB}(t_0)\,\mathbf T_{\mathrm{body},B}^{-1}\,\mathbf T_{O,\mathrm{body}}(t_0)^{-1}
$$

- Inputs: $\hat{\mathbf p}, \hat{\mathbf R}$, the filter's base pose at $t_0$ (W); $\mathbf T_{\mathrm{body},B}$, (4, 4); $\mathbf p_{\mathrm{odo}}, \mathbf R_{\mathrm{odo}}$ at $t_0$ (O <- body).
- Outputs: $\mathbf T_{WO}$, (4, 4), the `transform_world_odom` of block 3.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_anchor_transform -->

```python
def compute_odometry_anchor_transform( base_position       : np.ndarray,
                                       base_rotation       : np.ndarray,
                                       transform_body_base : np.ndarray,
                                       odometry_position   : np.ndarray,
                                       odometry_rotation   : np.ndarray ) -> np.ndarray:
    """
    Fix the external odometry frame O in the filter's world frame W from one time-aligned sample.

    Parameters
    ----------
    base_position : array_like, shape (3,)
        p_hat, the filter's base position at t_0, W, m.
    base_rotation : array_like, shape (3, 3)
        R_hat, the filter's base rotation at t_0, W <- base.
    transform_body_base : array_like, shape (4, 4)
        T_body,B, the fixed transform from the odometry's body frame to our base.
    odometry_position : array_like, shape (3,)
        p_odo at t_0, the odometry body position in O, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo at t_0, O <- body.

    Returns
    -------
    np.ndarray, shape (4, 4)
        T_WO = T_WB_hat( t_0 ) inverse( T_body,B ) inverse( T_O,body( t_0 ) ).
    """


    # Reference: alg:se-compute-odometry-anchor-transform
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-anchor-transform-pseudocode
    # pseudo-code:
    # T_WO = T_WB_hat( t_0 ) inverse( T_body_B ) inverse( T_O_body( t_0 ) )        T = [ R, p ; 0, 1 ]


    transform_world_base         = np.eye( 4 )
    transform_world_base[ :3, :3 ] = base_rotation
    transform_world_base[ :3, 3 ]  = base_position
    transform_odom_body          = np.eye( 4 )
    transform_odom_body[ :3, :3 ]  = odometry_rotation
    transform_odom_body[ :3, 3 ]   = odometry_position


    return transform_world_base @ np.linalg.inv( transform_body_base ) @ np.linalg.inv( transform_odom_body )
```

## 3. Transform the odometry into the filter world frame

<a id="compute-odometry-pose-in-world-pseudocode"></a>

[alg:se-compute-odometry-pose-in-world](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-pose-in-world) · [`se_fuse` / `ft`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-odometry-pose-in-world) · [`state_estimation.odometry_fusion.compute_odometry_pose_in_world()`](../state_estimation/odometry_fusion.py#L269) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf p_{\mathrm{odo}}^W = \mathbf R_{Wo}\,\mathbf p_{\mathrm{odo}} + \mathbf t_{Wo},\qquad \mathbf R_{\mathrm{odo}}^W = \mathbf R_{Wo}\,\mathbf R_{\mathrm{odo}}
$$

- Inputs: $\mathbf T_{W\leftarrow\mathrm{odom}} = (\mathbf R_{Wo}, \mathbf t_{Wo})$, (4, 4); $\mathbf p_{\mathrm{odo}}$, (3,), m; $\mathbf R_{\mathrm{odo}}$, (3, 3).
- Outputs: $\mathbf p_{\mathrm{odo}}^W$, (3,), m; $\mathbf R_{\mathrm{odo}}^W$, (3, 3).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_pose_in_world -->

```python
def compute_odometry_pose_in_world( transform_world_odom : np.ndarray, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed, not wired. Compute the odometry pose in the filter's world frame W.

    Parameters
    ----------
    transform_world_odom : array_like, shape (4, 4)
        T_W<-odom = [ R_Wo, t_Wo ; 0, 1 ], fixed transform from the odometry frame to W.
    odometry_position : array_like, shape (3,)
        p_odo in the odometry frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, odometry frame <- base.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        p_odo^W, shape (3,), and R_odo^W, shape (3, 3).

    Notes
    -----
    p_odo^W = R_Wo p_odo + t_Wo ; R_odo^W = R_Wo R_odo.
    Review: how T_W<-odom is obtained (first matched pair at start-up, or a
    static TF), and whether the odometry base frame equals ours.
    """


    # Reference: alg:se-compute-odometry-pose-in-world
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-pose-in-world-pseudocode
    # pseudo-code:
    # p_W = R_Wo p_odo + t_Wo
    # R_W = R_Wo R_odo


    rotation_world_odom    = transform_world_odom[ :3, :3 ]
    translation_world_odom = transform_world_odom[ :3, 3 ]


    return rotation_world_odom @ odometry_position + translation_world_odom, rotation_world_odom @ odometry_rotation
```

$\mathbf T_{W\leftarrow\mathrm{odom}}$ comes from block 2a (the first time-aligned sample). Source: diagram block \"Transform Odometry Frame\". Implemented as written.

## 3a. Convert the odometry body pose to the base pose

<a id="compute-base-pose-from-odometry-body-pseudocode"></a>

[alg:se-compute-base-pose-from-odometry-body](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-base-pose-from-odometry-body) · [`state_estimation.odometry_fusion.compute_base_pose_from_odometry_body()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-06 (external_odometry_topic).

$$
\mathbf p_B^W = \mathbf p_{\mathrm{body}}^W + \mathbf R_{\mathrm{body}}^W\,\mathbf t_{\mathrm{b}B},\qquad \mathbf R_B^W = \mathbf R_{\mathrm{body}}^W\,\mathbf R_{\mathrm{b}B}
$$

- Inputs: $\mathbf p_{\mathrm{body}}^W$, (3,), m; $\mathbf R_{\mathrm{body}}^W$, (3, 3); $\mathbf T_{\mathrm{body},B} = (\mathbf R_{\mathrm{b}B}, \mathbf t_{\mathrm{b}B})$, (4, 4).
- Outputs: $\mathbf p_B^W$, (3,), m; $\mathbf R_B^W$, (3, 3). The covariance is carried over unchanged (small lever arm).

<!-- CODE state_estimation/odometry_fusion.py compute_base_pose_from_odometry_body -->

```python
def compute_base_pose_from_odometry_body( body_position : np.ndarray, body_rotation : np.ndarray, transform_body_base : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the base pose from the external odometry's body pose, both in W.

    Parameters
    ----------
    body_position : array_like, shape (3,)
        p_body^W, m.
    body_rotation : array_like, shape (3, 3)
        R_body^W, W <- body.
    transform_body_base : array_like, shape (4, 4)
        T_body,B = [ R_bB, t_bB ; 0, 1 ].

    Returns
    -------
    tuple[ np.ndarray, np.ndarray ]
        p_B^W, shape (3,), and R_B^W, shape (3, 3).
    """


    # Reference: alg:se-compute-base-pose-from-odometry-body
    # Companion: ../pseudocode/odometry_fusion.md#compute-base-pose-from-odometry-body-pseudocode
    # pseudo-code:
    # p_B = p_body + R_body t_bB
    # R_B = R_body R_bB


    rotation_body_base    = transform_body_base[ :3, :3 ]
    translation_body_base = transform_body_base[ :3, 3 ]


    return body_position + body_rotation @ translation_body_base, body_rotation @ rotation_body_base
```

## 3b. Select the odometry covariance

<a id="select-external-odometry-covariance-pseudocode"></a>

[alg:se-select-external-odometry-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-select-external-odometry-covariance) · [`state_estimation.odometry_fusion.select_external_odometry_covariance()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-06 (external_odometry_topic).

$$
\boldsymbol\Sigma_{\mathrm{odo}} = \begin{cases} \boldsymbol\Sigma_{\mathrm{msg}} + \operatorname{diag}\big(\sigma_p^2\mathbf I_3,\ \sigma_\theta^2\mathbf I_3\big), & \boldsymbol\Sigma_{\mathrm{msg}} \succ 0 \\ \operatorname{diag}\big(\sigma_p^2\mathbf I_3,\ \sigma_\theta^2\mathbf I_3\big), & \text{otherwise} \end{cases}
$$

- Inputs: $\boldsymbol\Sigma_{\mathrm{msg}}$, (6, 6); $\sigma_p$, m; $\sigma_\theta$, rad.
- Outputs: $\boldsymbol\Sigma_{\mathrm{odo}}$, (6, 6), the input of block 4.

<!-- CODE state_estimation/odometry_fusion.py select_external_odometry_covariance -->

```python
def select_external_odometry_covariance( message_covariance : np.ndarray, position_std : float, rotation_std : float ) -> np.ndarray:
    """
    Select the external odometry's pose covariance: the message's plus the configured floor when positive definite, else the floor alone.

    Parameters
    ----------
    message_covariance : array_like, shape (6, 6)
        Sigma_msg, position then rotation, from the odometry message.
    position_std : float
        sigma_p, floor/default position standard deviation, m.
    rotation_std : float
        sigma_theta, floor/default rotation standard deviation, rad.

    Returns
    -------
    np.ndarray, shape (6, 6)
        Sigma_odo.
    """


    # Reference: alg:se-select-external-odometry-covariance
    # Companion: ../pseudocode/odometry_fusion.md#select-external-odometry-covariance-pseudocode
    # pseudo-code:
    # Sigma_odo = Sigma_msg + diag( sigma_p^2 I3, sigma_theta^2 I3 )   if Sigma_msg is positive definite
    # Sigma_odo = diag( sigma_p^2 I3, sigma_theta^2 I3 )     otherwise


    if np.all( np.isfinite( message_covariance ) ) and np.all( np.linalg.eigvalsh( 0.5 * ( message_covariance + message_covariance.T ) ) > 0.0 ):
        return message_covariance + np.diag( [ position_std ** 2 ] * 3 + [ rotation_std ** 2 ] * 3 )


    return np.diag( [ position_std ** 2 ] * 3 + [ rotation_std ** 2 ] * 3 )
```

## 4. Rotate the odometry covariance into the residual coordinates

<a id="compute-odometry-covariance-in-world-pseudocode"></a>

[alg:se-compute-odometry-covariance-in-world](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-covariance-in-world) · [`se_fuse` / `ft`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-odometry-covariance-in-world) · [`state_estimation.odometry_fusion.compute_odometry_covariance_in_world()`](../state_estimation/odometry_fusion.py#L310) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf R_{\mathrm{odo}} = \mathbf A\,\boldsymbol\Sigma_{\mathrm{odo}}\,\mathbf A^\top,\qquad \mathbf A = \operatorname{blockdiag}\big(\mathbf R_{Wo},\ \mathbf R_{\mathrm{odo}}^\top\big)
$$

- Inputs: $\mathbf R_{Wo}$, (3, 3); $\mathbf R_{\mathrm{odo}}$, odometry frame $\leftarrow$ base, (3, 3); $\boldsymbol\Sigma_{\mathrm{odo}}$, `nav_msgs` pose covariance, (6, 6).
- Outputs: $\mathbf R_{\mathrm{odo}}$, (6, 6), world position and right rotation error.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_covariance_in_world -->

```python
def compute_odometry_covariance_in_world( rotation_world_odom : np.ndarray, odometry_rotation : np.ndarray, odometry_pose_covariance : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute the odometry pose covariance R_odo in the residual's coordinates.

    nav_msgs/Odometry gives the position covariance in the odometry frame and
    the orientation covariance about that frame's fixed axes; the residual
    uses the world position and the right (base-axis) rotation error.

    Parameters
    ----------
    rotation_world_odom : array_like, shape (3, 3)
        R_Wo, rotation part of T_W<-odom.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, odometry frame <- base.
    odometry_pose_covariance : array_like, shape (6, 6)
        Sigma_odo, ( position, orientation ) covariance as in nav_msgs/Odometry.

    Returns
    -------
    ndarray, shape (6, 6)
        R_odo = A Sigma_odo A^T.

    Notes
    -----
    A = blockdiag( R_Wo, R_odo^T ): a fixed-axis error phi in the odometry
    frame equals the right error R_odo^T phi, and positions rotate by R_Wo.
    Review: derived here; the diagram only says "covariance rotation".
    """


    # Reference: alg:se-compute-odometry-covariance-in-world
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-covariance-in-world-pseudocode
    # pseudo-code:
    # A     = blockdiag( R_Wo, R_odo^T )
    # R_odo = A Sigma_odo A^T


    rotation_block           = np.zeros( ( 6, 6 ) )
    rotation_block[ :3, :3 ] = rotation_world_odom
    rotation_block[ 3:, 3: ] = odometry_rotation.T


    return rotation_block @ odometry_pose_covariance @ rotation_block.T
```

Derived here (a fixed-axis error $\boldsymbol\phi$ equals the right error $\mathbf R_{\mathrm{odo}}^\top\boldsymbol\phi$); the diagram only says \"covariance rotation\". Implemented as the derived form; position-orientation cross terms rotate with $\mathbf A$ as well.

## 5. Compute the odometry pose residual

<a id="compute-odometry-residual-pseudocode"></a>

[alg:se-compute-odometry-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-residual) · [`se_fuse` / `res`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-odometry-residual) · [`state_estimation.odometry_fusion.compute_odometry_residual()`](../state_estimation/odometry_fusion.py#L356) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf r_{\mathrm{odo}} = \begin{bmatrix} \mathbf p_{\mathrm{odo}} - \hat{\mathbf p} \\ \mathrm{Log}\big(\hat{\mathbf R}^\top\mathbf R_{\mathrm{odo}}\big) \end{bmatrix} \in \mathbb R^6
$$

- Inputs: $\hat{\mathbf p}$, $\hat{\mathbf R}$ from $X'$; $\mathbf p_{\mathrm{odo}}$, (3,), m, $W$; $\mathbf R_{\mathrm{odo}}$, (3, 3).
- Outputs: $\mathbf r_{\mathrm{odo}}$, (6,), m and rad.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_residual -->

```python
def compute_odometry_residual( state : EkfState, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute the pose residual between the odometry and the filter.

    Parameters
    ----------
    state : EkfState
        Corrected state X' (supplies p and R).
    odometry_position : array_like, shape (3,)
        p_odo, world frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, world <- base.

    Returns
    -------
    ndarray, shape (6,)
        r_odo = [ r_p ; r_R ], m and rad.

    Notes
    -----
    r_odo = [ p_odo - p ; Log( R^T R_odo ) ].
    """


    # Reference: alg:se-compute-odometry-residual
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-residual-pseudocode
    # pseudo-code:
    # r_p = p_odo - p
    # r_R = Log( R^T R_odo )
    # r   = [ r_p ; r_R ]


    position_residual = odometry_position - state.position
    rotation_residual = compute_so3_log( state.rotation.T @ odometry_rotation )


    return np.concatenate( [ position_residual, rotation_residual ] )
```

Source: `03_odometry_fusion_and_output.md`, \"Odometry fusion (proposed)\". Implemented as written.

## 6. Get the odometry Jacobian

<a id="compute-odometry-jacobian-pseudocode"></a>

[alg:se-compute-odometry-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-jacobian) · [`se_fuse` / `res`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-odometry-jacobian) · [`state_estimation.odometry_fusion.compute_odometry_jacobian()`](../state_estimation/odometry_fusion.py#L396) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf H = \begin{bmatrix} \mathbf I_3 & \mathbf 0 & \mathbf 0 & \mathbf 0 \\ \mathbf 0 & \mathbf 0 & \mathbf I_3 & \mathbf 0 \end{bmatrix} \quad\text{(columns } \delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \text{rest)}
$$

- Inputs: None.
- Outputs: $\mathbf H$, (6, 27).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_jacobian -->

```python
def compute_odometry_jacobian() -> np.ndarray:
    """
    Proposed, not wired. Get the Jacobian of the pose residual with respect to the error state.

    Returns
    -------
    ndarray, shape (6, 27)
        H: identity on dp (rows 0:3) and on dtheta (rows 3:6), zero elsewhere.

    Notes
    -----
    To first order p = p_hat + dp and Log( R^T R_odo ) = Log( R_hat^T R_odo ) - dtheta,
    so H = [ I 0 0 ... ; 0 0 I ... ] in the order [ dp, dv, dtheta, dd, db_a, db_g ].
    Review: the reference writes H without its blocks.
    """


    # Reference: alg:se-compute-odometry-jacobian
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-jacobian-pseudocode
    # pseudo-code:
    # H = zeros( 6, 27 ) ; H[ 0:3, dp ] = I3 ; H[ 3:6, dtheta ] = I3


    jac                  = np.zeros( ( 6, ERROR_DIM ) )
    jac[ 0 : 3, IDX_P ]  = np.eye( 3 )
    jac[ 3 : 6, IDX_TH ] = np.eye( 3 )


    return jac
```

To first order, as for the full orientation measurement; the reference writes $\mathbf H$ without its blocks. Implemented as written ($+\mathbf I$ on $\delta\boldsymbol\theta$, the sign that makes $\mathbf r \approx \mathbf H\delta\mathbf x$).

## 7. Compute the fused information matrix

<a id="compute-covariance-intersection-information-pseudocode"></a>

[alg:se-compute-covariance-intersection-information](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-covariance-intersection-information) · [`se_fuse` / `ci`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-covariance-intersection-information) · [`state_estimation.odometry_fusion.compute_covariance_intersection_information()`](../state_estimation/odometry_fusion.py#L428) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\boldsymbol\Lambda = \omega\,\mathbf P^{-1} + (1 - \omega)\,\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\mathbf H
$$

- Inputs: $\mathbf P$, (27, 27); $\mathbf H$, (6, 27); $\mathbf R_{\mathrm{odo}}$, (6, 6); $\omega \in [0, 1]$.
- Outputs: $\boldsymbol\Lambda$, (27, 27).

<!-- CODE state_estimation/odometry_fusion.py compute_covariance_intersection_information -->

```python
def compute_covariance_intersection_information( covariance : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the fused information matrix of covariance intersection.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P, filter error covariance.
    jacobian : array_like, shape (6, 27)
        H from compute_odometry_jacobian.
    odometry_covariance : array_like, shape (6, 6)
        R_odo from compute_odometry_covariance_in_world.
    weight : float
        omega in [0, 1].

    Returns
    -------
    ndarray, shape (27, 27)
        Lambda.

    Notes
    -----
    Lambda = omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H.
    """


    # Reference: alg:se-compute-covariance-intersection-information
    # Companion: ../pseudocode/odometry_fusion.md#compute-covariance-intersection-information-pseudocode
    # pseudo-code:
    # Lambda = omega inverse( P ) + ( 1 - omega ) H^T inverse( R_odo ) H


    return weight * np.linalg.inv( covariance ) + ( 1.0 - weight ) * jacobian.T @ np.linalg.inv( odometry_covariance ) @ jacobian
```

Source: `03_odometry_fusion_and_output.md`, \"Odometry fusion (proposed)\". Implemented as written with explicit inverses.

## 8. Compute the fused error estimate

<a id="compute-covariance-intersection-error-pseudocode"></a>

[alg:se-compute-covariance-intersection-error](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-covariance-intersection-error) · [`se_fuse` / `ci`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-covariance-intersection-error) · [`state_estimation.odometry_fusion.compute_covariance_intersection_error()`](../state_estimation/odometry_fusion.py#L464) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\delta\mathbf x = \boldsymbol\Lambda^{-1}(1 - \omega)\,\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\,\mathbf r_{\mathrm{odo}},\qquad \mathbf P^+ = \boldsymbol\Lambda^{-1}
$$

- Inputs: $\boldsymbol\Lambda$, (27, 27); $\mathbf H$; $\mathbf R_{\mathrm{odo}}$; $\mathbf r_{\mathrm{odo}}$, (6,); $\omega$.
- Outputs: $\delta\mathbf x$, (27,).

<!-- CODE state_estimation/odometry_fusion.py compute_covariance_intersection_error -->

```python
def compute_covariance_intersection_error( information : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, residual : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the fused error estimate of covariance intersection.

    Parameters
    ----------
    information : array_like, shape (27, 27)
        Lambda from compute_covariance_intersection_information.
    jacobian : array_like, shape (6, 27)
        H.
    odometry_covariance : array_like, shape (6, 6)
        R_odo.
    residual : array_like, shape (6,)
        r_odo from compute_odometry_residual.
    weight : float
        omega in [0, 1].

    Returns
    -------
    ndarray, shape (27,)
        dx, to be injected; the fused covariance is P+ = Lambda^-1.

    Notes
    -----
    dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r_odo.
    Equivalent Kalman form: K_omega = P_omega H^T ( H P_omega H^T + R_omega )^-1
    with P_omega = P / omega and R_omega = R_odo / ( 1 - omega ).
    """


    # Reference: alg:se-compute-covariance-intersection-error
    # Companion: ../pseudocode/odometry_fusion.md#compute-covariance-intersection-error-pseudocode
    # pseudo-code:
    # dx = inverse( Lambda ) ( 1 - omega ) H^T inverse( R_odo ) r
    #
    # alternative: Kalman form with P / omega and R_odo / ( 1 - omega ), reusing compute_kalman_gain


    return np.linalg.inv( information ) @ ( ( 1.0 - weight ) * jacobian.T @ np.linalg.inv( odometry_covariance ) @ residual )
```

Equivalent Kalman form with $\mathbf P/\omega$ and $\mathbf R_{\mathrm{odo}}/(1-\omega)$, which would reuse `compute_kalman_gain`. Source: `03_odometry_fusion_and_output.md`. Implemented as written (information form, not the Kalman form).

## 9. Choose the weight omega

<a id="compute-covariance-intersection-weight-pseudocode"></a>

[alg:se-compute-covariance-intersection-weight](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-covariance-intersection-weight) · [`se_fuse` / `ci`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-covariance-intersection-weight) · [`state_estimation.odometry_fusion.compute_covariance_intersection_weight()`](../state_estimation/odometry_fusion.py#L506) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\omega^* = \arg\min_{\omega \in [0, 1]}\ -\log\det\boldsymbol\Lambda(\omega) \quad\text{or}\quad \omega^* = \arg\min_{\omega \in [0, 1]}\ \operatorname{tr}\big(\boldsymbol\Lambda(\omega)^{-1}\big)
$$

**Discrete (as computed, golden-section search, 40 iterations).**

$$
\omega_l = b - g(b - a),\quad \omega_r = a + g(b - a),\quad g = \tfrac{\sqrt5 - 1}{2};\qquad J(\omega_l) < J(\omega_r) \Rightarrow b \leftarrow \omega_r,\ \text{else } a \leftarrow \omega_l;\qquad \omega^* = \tfrac{a + b}{2}
$$

- Inputs: $\mathbf P$, $\mathbf H$, $\mathbf R_{\mathrm{odo}}$; the criterion (`IntersectionCriterion`).
- Outputs: $\omega^* \in [0, 1]$.

<!-- CODE state_estimation/odometry_fusion.py compute_covariance_intersection_weight -->

```python
def compute_covariance_intersection_weight( covariance          : np.ndarray,
                                            jacobian            : np.ndarray,
                                            odometry_covariance : np.ndarray,
                                            criterion           : IntersectionCriterion ) -> float:
    """
    Proposed, not wired. Compute the covariance-intersection weight omega that minimizes the chosen criterion.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P.
    jacobian : array_like, shape (6, 27)
        H.
    odometry_covariance : array_like, shape (6, 6)
        R_odo.
    criterion : IntersectionCriterion
        DETERMINANT or TRACE.

    Returns
    -------
    float
        omega* in [0, 1].

    Notes
    -----
    DETERMINANT: omega* = argmin_{omega in [0, 1]} -log det Lambda( omega ),
    stationary where tr( Lambda^-1 ( P^-1 - H^T R_odo^-1 H ) ) = 0.
    TRACE: omega* = argmin_{omega in [0, 1]} tr( Lambda( omega )^-1 ).
    Both are convex in omega; golden-section search or a few Newton steps.
    Review: which criterion; for TRACE, over the 6 observed coordinates or with unit scaling.
    """


    # Reference: alg:se-compute-covariance-intersection-weight
    # Companion: ../pseudocode/odometry_fusion.md#compute-covariance-intersection-weight-pseudocode
    # pseudo-code:
    # DETERMINANT: omega = argmin over [0, 1] of -log det( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H )
    # TRACE:       omega = argmin over [0, 1] of tr( inverse( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H ) )
    # 1-D search: golden section on [0, 1]:
    #     omega_l = b - g ( b - a ) ; omega_r = a + g ( b - a ),  g = ( sqrt(5) - 1 ) / 2
    #     J( omega ) = -log det Lambda( omega )  or  tr( inverse( Lambda( omega ) ) ),  Lambda = compute_covariance_intersection_information( P, H, R_odo, omega )
    #     if J( omega_l ) < J( omega_r ): b = omega_r  else: a = omega_l
    # omega = ( a + b ) / 2 after 40 iterations ( b - a = 0.618^40 ~ 4e-9 )
    #
    # log det is evaluated as slogdet: det of a 27 x 27 information matrix overflows a float


    golden_ratio_inverse = ( np.sqrt( 5.0 ) - 1.0 ) / 2.0
    lower, upper         = 0.0, 1.0
    for _ in range( 40 ):
        omega_left  = upper - golden_ratio_inverse * ( upper - lower )
        omega_right = lower + golden_ratio_inverse * ( upper - lower )
        costs       = []
        for omega in ( omega_left, omega_right ):
            information = compute_covariance_intersection_information( covariance, jacobian, odometry_covariance, omega )
            match criterion:
                case IntersectionCriterion.DETERMINANT:
                    costs.append( -np.linalg.slogdet( information )[ 1 ] )
                case IntersectionCriterion.TRACE:
                    costs.append( np.trace( np.linalg.inv( information ) ) )
        if costs[ 0 ] < costs[ 1 ]:
            upper = omega_right
        else:
            lower = omega_left


    return 0.5 * ( lower + upper )
```

Both criteria are convex in $\omega$ (golden-section search or a few Newton steps). Source: `03_odometry_fusion_and_output.md`, \"Choosing $\omega$\". Implemented choice (review): golden-section search on $[0, 1]$ for 40 iterations (bracket $\approx 4\times10^{-9}$), $\log\det$ through `slogdet`, and both criteria over the full 27-dimensional $\boldsymbol\Lambda$; the result is never exactly 0 or 1. Over the full state the determinant optimum is interior only when $\operatorname{tr}(\mathbf H\mathbf P\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}) > 27$; otherwise $\omega^* \to 1$ and the odometry is effectively ignored.

## 10. Compute the odometry gate statistic

<a id="compute-odometry-mahalanobis-distance-pseudocode"></a>

[alg:se-compute-odometry-mahalanobis-distance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-mahalanobis-distance) · [`se_fuse` / `gate`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-odometry-mahalanobis-distance) · [`state_estimation.odometry_fusion.compute_odometry_mahalanobis_distance()`](../state_estimation/odometry_fusion.py#L576) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf S = \mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{odo}},\qquad D^2 = \mathbf r_{\mathrm{odo}}^\top\,\mathbf S^{-1}\,\mathbf r_{\mathrm{odo}}
$$

- Inputs: $\mathbf r_{\mathrm{odo}}$, (6,); $\mathbf H$; $\mathbf P$; $\mathbf R_{\mathrm{odo}}$.
- Outputs: $D^2$, scalar.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_mahalanobis_distance -->

```python
def compute_odometry_mahalanobis_distance( residual : np.ndarray, jacobian : np.ndarray, covariance : np.ndarray, odometry_covariance : np.ndarray ) -> float:
    """
    Proposed, not wired. Compute the squared Mahalanobis distance of the odometry residual.

    Parameters
    ----------
    residual : array_like, shape (6,)
        r_odo.
    jacobian : array_like, shape (6, 27)
        H.
    covariance : array_like, shape (27, 27)
        P.
    odometry_covariance : array_like, shape (6, 6)
        R_odo.

    Returns
    -------
    float
        D^2, dimensionless.

    Notes
    -----
    S = H P H^T + R_odo ; D^2 = r_odo^T S^-1 r_odo.
    Review: S assumes independent errors, which covariance intersection does not;
    an alternative gate uses P / omega and R_odo / ( 1 - omega ).
    """


    # Reference: alg:se-compute-odometry-mahalanobis-distance
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-mahalanobis-distance-pseudocode
    # pseudo-code:
    # S   = H P H^T + R_odo
    # D^2 = r^T inverse( S ) r


    innovation_cov = jacobian @ covariance @ jacobian.T + odometry_covariance


    return float( residual @ np.linalg.inv( innovation_cov ) @ residual )
```

$\mathbf S$ assumes independent errors, which covariance intersection does not (open). Source: `03_odometry_fusion_and_output.md` (\"fails a Mahalanobis gate\"). Implemented as written (independent-error $\mathbf S$).

## 11. Gate the odometry

<a id="is-odometry-accepted-pseudocode"></a>

[alg:se-is-odometry-accepted](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-is-odometry-accepted) · [`se_fuse` / `gate`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-odometry-accepted) · [`state_estimation.odometry_fusion.is_odometry_accepted()`](../state_estimation/odometry_fusion.py#L618) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathrm{accepted} = D^2 \le \chi^2_{6,\,1-\alpha}
$$

- Inputs: $D^2$; $\chi^2_{6,1-\alpha}$ (12.59 at 95 %).
- Outputs: bool; when false the filter keeps $X'$.

<!-- CODE state_estimation/odometry_fusion.py is_odometry_accepted -->

```python
def is_odometry_accepted( mahalanobis_distance : float, gate_threshold : float ) -> bool:
    """
    Proposed, not wired. Determine whether the odometry passes the chi-square gate.

    Parameters
    ----------
    mahalanobis_distance : float
        D^2 from compute_odometry_mahalanobis_distance.
    gate_threshold : float
        chi^2_6 bound, e.g. 12.59 for 95 % with six degrees of freedom.

    Returns
    -------
    bool
        D^2 <= chi^2_6.

    Notes
    -----
    accepted = D^2 <= chi^2_{6, 1 - alpha}; otherwise the filter keeps its kinematic state.
    Review: the gate level, and how many rejections in a row reset T_W<-odom.
    """


    # Reference: alg:se-is-odometry-accepted
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-accepted-pseudocode
    # pseudo-code:
    # accepted = D^2 <= chi2_threshold


    return bool( mahalanobis_distance <= gate_threshold )
```

Source: diagram block \"Gate & Fall Back\". Implemented choice (review): inclusive $D^2 \le \chi^2_6$.

## 12. Fuse one odometry pose by covariance intersection

<a id="update-state-with-odometry-pseudocode"></a>

[alg:se-update-state-with-odometry](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-update-state-with-odometry) · [`se_fuse` / `ci`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-odometry) · [`state_estimation.odometry_fusion.update_state_with_odometry()`](../state_estimation/odometry_fusion.py#L651) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
X^+ = \begin{cases} X' \boxplus \delta\mathbf x,\ \ \mathbf P^+ = \boldsymbol\Lambda^{-1}, & D^2 \le \chi^2_6 \\ X', & \text{otherwise} \end{cases}
$$

- Inputs: $X'$, $\mathbf P'$; $\mathbf p_{\mathrm{odo}}$, $\mathbf R_{\mathrm{odo}}$ in $W$; $\mathbf R_{\mathrm{odo}}$ covariance, (6, 6); $\chi^2_6$; criterion.
- Outputs: $X^+$, $\mathbf P^+$.

<!-- CODE state_estimation/odometry_fusion.py update_state_with_odometry -->

```python
def update_state_with_odometry( state               : EkfState,
                                odometry_position   : np.ndarray,
                                odometry_rotation   : np.ndarray,
                                odometry_covariance : np.ndarray,
                                gate_threshold      : float,
                                criterion           : IntersectionCriterion ) -> EkfState:
    """
    Proposed, not wired. Fuse one time-aligned, world-frame odometry pose into the state by covariance intersection.

    Parameters
    ----------
    state : EkfState
        Corrected state X'.
    odometry_position : array_like, shape (3,)
        p_odo, world frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, world <- base.
    odometry_covariance : array_like, shape (6, 6)
        R_odo, in the residual's coordinates.
    gate_threshold : float
        chi^2_6 bound.
    criterion : IntersectionCriterion
        Criterion that chooses omega.

    Returns
    -------
    EkfState
        X+: the fused state, or X' unchanged when the odometry fails the gate.

    Notes
    -----
    r = r_odo ; H ; gate on D^2 ; omega* ; Lambda ; dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r ;
    P+ = Lambda^-1 ; inject dx ; reset.
    Review: the reference marks this form as a local linearized adaptation
    that must be validated before it is implemented.
    """


    # Reference: alg:se-update-state-with-odometry
    # Companion: ../pseudocode/odometry_fusion.md#update-state-with-odometry-pseudocode
    # pseudo-code:
    # r = compute_odometry_residual( x, p_odo, R_odo ) ; H = compute_odometry_jacobian()
    # if not is_odometry_accepted( compute_odometry_mahalanobis_distance( r, H, P, R_odo ), chi2 ): return x
    # omega  = compute_covariance_intersection_weight( P, H, R_odo, criterion )
    # Lambda = compute_covariance_intersection_information( P, H, R_odo, omega )
    # dx     = compute_covariance_intersection_error( Lambda, H, R_odo, r, omega )
    # x      = update_state_with_error( x, dx, inverse( Lambda ) ) ; apply_error_reset( x, dx )


    residual = compute_odometry_residual( state, odometry_position, odometry_rotation )
    jac      = compute_odometry_jacobian()
    distance = compute_odometry_mahalanobis_distance( residual, jac, state.covariance, odometry_covariance )
    if not is_odometry_accepted( distance, gate_threshold ):
        return state


    weight      = compute_covariance_intersection_weight( state.covariance, jac, odometry_covariance, criterion )
    information = compute_covariance_intersection_information( state.covariance, jac, odometry_covariance, weight )
    error       = compute_covariance_intersection_error( information, jac, odometry_covariance, residual, weight )
    fused       = update_state_with_error( state, error, np.linalg.inv( information ) )


    return apply_error_reset( fused, error )
```

The reference marks this form as a local linearized adaptation that must be validated before it is implemented. Implemented as written: gate, $\omega^*$, $\boldsymbol\Lambda$, $\delta\mathbf x$, inject with $\mathbf P^+ = \boldsymbol\Lambda^{-1}$, then the error reset $\mathbf G\mathbf P^+\mathbf G^\top$.

## 12a. Fuse one odometry pose by a sequential EKF update

<a id="update-state-with-odometry-sequential-pseudocode"></a>

[alg:se-update-state-with-odometry-sequential](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-update-state-with-odometry-sequential) · [`state_estimation.odometry_fusion.update_state_with_odometry_sequential()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-07 (`external_odometry_update: sequential`, the default), applied when block 12c accepts the sample.

$$
X^+ = X' \boxplus \mathbf K\mathbf r_{\mathrm{odo}},\quad \mathbf P^+ = (\mathbf I - \mathbf K\mathbf H)\mathbf P(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf R_{\mathrm{odo}}\mathbf K^\top,\qquad \mathbf K = \mathbf P\mathbf H^\top\big(\mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{odo}}\big)^{-1}
$$

- Inputs: $X'$, $\mathbf P'$; $\mathbf p_{\mathrm{odo}}$, $\mathbf R_{\mathrm{odo}}$ in $W$; $\mathbf R_{\mathrm{odo}}$ covariance, (6, 6), from block 4.
- Outputs: $X^+$, $\mathbf P^+$.

<!-- CODE state_estimation/odometry_fusion.py update_state_with_odometry_sequential -->

```python
def update_state_with_odometry_sequential( state               : EkfState,
                                           odometry_position   : np.ndarray,
                                           odometry_rotation   : np.ndarray,
                                           odometry_covariance : np.ndarray ) -> EkfState:
    """
    Fuse one time-aligned, world-frame odometry pose into the state by a sequential EKF update.

    The filter's pose covariance is overconfident (position and yaw are unobservable from the IMU and the
    legs), so covariance intersection chose omega = 1 and gave the odometry no weight, and a chi-square gate
    on the same covariance rejected the odometry once the filter had drifted. The ordinary Kalman update
    weighs the odometry by R_odo, whose configured floor stands in for the shared-IMU correlation; the
    caller gates the sample with is_odometry_increment_consistent.

    Parameters
    ----------
    state : EkfState
        Corrected state X'.
    odometry_position : array_like, shape (3,)
        p_odo, world frame, m.
    odometry_rotation : array_like, shape (3, 3)
        R_odo, world <- base.
    odometry_covariance : array_like, shape (6, 6)
        R_odo, in the residual's coordinates.

    Returns
    -------
    EkfState
        X+.

    Notes
    -----
    r = r_odo ; H ; K = P H^T ( H P H^T + R_odo )^-1 ; dx = K r ;
    P+ = ( I - K H ) P ( I - K H )^T + K R_odo K^T ; inject dx.
    """


    # Reference: alg:se-update-state-with-odometry-sequential
    # Companion: ../pseudocode/odometry_fusion.md#update-state-with-odometry-sequential-pseudocode
    # pseudo-code:
    # r = compute_odometry_residual( x, p_odo, R_odo ) ; H = compute_odometry_jacobian()
    # x = update_state_with_measurement( x, r, H, R_odo )      K = P H^T ( H P H^T + R_odo )^-1 ; dx = K r ; Joseph P ; inject dx


    residual = compute_odometry_residual( state, odometry_position, odometry_rotation )
    jac      = compute_odometry_jacobian()


    return update_state_with_measurement( state, residual, jac, odometry_covariance )
```

Why it replaces block 12 as the default: in the offline replay of a FAST-LIO trot loop (equation reference, "Validation on FAST-LIO (2026-12-07)") block 12 chose $\omega^* = 1$ on every accepted sample, because the filter's pose covariance is smaller than the odometry's floor, and its $\chi^2$ gate then rejected 552 of 643 samples as the filter drifted; with the message covariance alone the 6 accepted samples snapped the pose and inflated the 21 unobserved coordinates by $1/\omega$. Check against the equation: residual and Jacobian as in blocks 5 and 6; $\mathbf K$, $\delta\mathbf x$ and the Joseph covariance are the body of `update_state_with_measurement` (ekf_core: `compute_kalman_gain`, `compute_joseph_covariance`, `update_state_with_error`).

## 12b. Compute the odometry increment residual

<a id="compute-odometry-increment-residual-pseudocode"></a>

[alg:se-compute-odometry-increment-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-compute-odometry-increment-residual) · [`state_estimation.odometry_fusion.compute_odometry_increment_residual()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-07.

$$
\mathbf r_\Delta = \begin{bmatrix} \mathbf R_{\mathrm{odo},k-1}^\top(\mathbf p_{\mathrm{odo},k} - \mathbf p_{\mathrm{odo},k-1}) - \hat{\mathbf R}_{k-1}^\top(\hat{\mathbf p}_k - \hat{\mathbf p}_{k-1}) \\ \mathrm{Log}\big((\hat{\mathbf R}_{k-1}^\top\hat{\mathbf R}_k)^\top\,\mathbf R_{\mathrm{odo},k-1}^\top\mathbf R_{\mathrm{odo},k}\big) \end{bmatrix}
$$

- Inputs: odometry base pose (in $W$) at samples $k-1$ and $k$; filter pose after the fusion at $k-1$ and before the fusion at $k$.
- Outputs: $\mathbf r_\Delta$, (6,), m and rad.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_increment_residual -->

```python
def compute_odometry_increment_residual( previous_odometry_position : np.ndarray,
                                         previous_odometry_rotation : np.ndarray,
                                         odometry_position          : np.ndarray,
                                         odometry_rotation          : np.ndarray,
                                         previous_position          : np.ndarray,
                                         previous_rotation          : np.ndarray,
                                         position                   : np.ndarray,
                                         rotation                   : np.ndarray ) -> np.ndarray:
    """
    Compute the difference between the odometry's and the filter's pose increments over one odometry period.

    Each increment is the motion between two samples seen from the earlier pose, so it does not depend on the
    anchor or on the filter's accumulated drift in position and yaw; a jump or divergence of the odometry shows
    as a large difference, the filter's slow drift does not.

    Parameters
    ----------
    previous_odometry_position, odometry_position : array_like, shape (3,)
        Odometry base position at the previous and the current sample, W, m.
    previous_odometry_rotation, odometry_rotation : array_like, shape (3, 3)
        Odometry base rotation at the previous and the current sample, W <- base.
    previous_position, position : array_like, shape (3,)
        Filter base position after the previous sample's fusion and now (before this one's), W, m.
    previous_rotation, rotation : array_like, shape (3, 3)
        Filter base rotation at the same two instants, W <- base.

    Returns
    -------
    np.ndarray, shape (6,)
        r_Delta = [ dp_odo - dp_hat ; Log( dR_hat^T dR_odo ) ], m and rad.
    """


    # Reference: alg:se-compute-odometry-increment-residual
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-increment-residual-pseudocode
    # pseudo-code:
    # dp_odo = R_odo,k-1^T ( p_odo,k - p_odo,k-1 ) ; dR_odo = R_odo,k-1^T R_odo,k
    # dp_hat = R_hat,k-1^T ( p_hat,k - p_hat,k-1 ) ; dR_hat = R_hat,k-1^T R_hat,k
    # r_Delta = [ dp_odo - dp_hat ; Log( dR_hat^T dR_odo ) ]


    odometry_increment_position = previous_odometry_rotation.T @ ( odometry_position - previous_odometry_position )
    odometry_increment_rotation = previous_odometry_rotation.T @ odometry_rotation
    filter_increment_position   = previous_rotation.T @ ( position - previous_position )
    filter_increment_rotation   = previous_rotation.T @ rotation


    return np.concatenate( [ odometry_increment_position - filter_increment_position,
                             compute_so3_log( filter_increment_rotation.T @ odometry_increment_rotation ) ] )
```

Check against the equation: one line per increment ($\Delta\mathbf p_{\mathrm{odo}}$, $\Delta\mathbf R_{\mathrm{odo}}$, $\Delta\hat{\mathbf p}$, $\Delta\hat{\mathbf R}$), then the stacked difference; exact.

## 12c. Gate the odometry on its increment

<a id="is-odometry-increment-consistent-pseudocode"></a>

[alg:se-is-odometry-increment-consistent](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#alg:se-is-odometry-increment-consistent) · [`state_estimation.odometry_fusion.is_odometry_increment_consistent()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-07 (`external_odometry_increment_position_max` 0.05 m, `external_odometry_increment_rotation_max` 0.05 rad).

$$
\text{consistent} = \|\mathbf r_{\Delta,p}\| \le \delta_p \ \wedge\ \|\mathbf r_{\Delta,\theta}\| \le \delta_\theta
$$

<!-- CODE state_estimation/odometry_fusion.py is_odometry_increment_consistent -->

```python
def is_odometry_increment_consistent( increment_residual : np.ndarray, position_max : float, rotation_max : float ) -> bool:
    """
    Determine whether the odometry moved as the filter did over one odometry period.

    Parameters
    ----------
    increment_residual : array_like, shape (6,)
        r_Delta from compute_odometry_increment_residual.
    position_max : float
        delta_p, largest accepted position difference, m.
    rotation_max : float
        delta_theta, largest accepted rotation difference, rad.

    Returns
    -------
    bool
        || r_Delta,p || <= delta_p and || r_Delta,theta || <= delta_theta.
    """


    # Reference: alg:se-is-odometry-increment-consistent
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-increment-consistent-pseudocode
    # pseudo-code:
    # consistent = || r_Delta[ 0:3 ] || <= delta_p  and  || r_Delta[ 3:6 ] || <= delta_theta


    return bool( np.linalg.norm( increment_residual[ 0 : 3 ] ) <= position_max and np.linalg.norm( increment_residual[ 3 : 6 ] ) <= rotation_max )
```

Replaces the $\chi^2$ gate (blocks 10 and 11) for the sequential update: that gate uses the filter's overconfident pose covariance and, in the replay of the closed-loop bag of 2026-12-07, rejected 880 of 977 samples once the filter had drifted. The increment is anchor- and drift-free, so only a jump or divergence of the odometry fails it; then the unfused estimate is kept. Check: exact.

## Reorder the odometry covariance

<a id="compute-odometry-covariance-layout-pseudocode"></a>

[eq:se-odometry-covariance-layout](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-covariance-layout) · [`state_estimation.odometry_fusion.compute_odometry_covariance_layout()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\boldsymbol\Sigma_o = \boldsymbol\Sigma_{\mathrm{msg}}\ (\texttt{nav\_msgs}),\qquad \boldsymbol\Sigma_o = \boldsymbol\Pi\boldsymbol\Sigma_{\mathrm{msg}}\boldsymbol\Pi^\top,\ \boldsymbol\Pi = \begin{bmatrix}\mathbf 0 & \mathbf I_3\\ \mathbf I_3 & \mathbf 0\end{bmatrix}\ (\texttt{fast\_lio})
$$

- Inputs: $\boldsymbol\Sigma_{\mathrm{msg}}$ (6, 6), layout.
- Outputs: $\boldsymbol\Sigma_o$ (6, 6), (position, rotation).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_covariance_layout -->
```python
def compute_odometry_covariance_layout( message_covariance : np.ndarray, layout : OdometryCovarianceLayout ) -> np.ndarray:
    """
    Reorder the message's pose covariance into ( position, rotation ).

    Parameters
    ----------
    message_covariance : array_like, shape (6, 6)
        Sigma_msg as published.
    layout : OdometryCovarianceLayout
        NAV_MSGS ( position, rotation ) or FAST_LIO ( rotation, position ).

    Returns
    -------
    ndarray, shape (6, 6)
        Sigma_o = Sigma_msg ( nav_msgs ) or Pi Sigma_msg Pi^T ( fast_lio ), Pi = [ 0 I ; I 0 ].
    """


    # Reference: eq:se-odometry-covariance-layout
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-covariance-layout-pseudocode
    # pseudo-code:
    # Sigma_o = Sigma_msg                    if nav_msgs
    #         = Pi Sigma_msg Pi^T            if fast_lio, Pi = [ 0 I3 ; I3 0 ]


    if layout == OdometryCovarianceLayout.NAV_MSGS:
        return np.asarray( message_covariance, dtype = float )
    permutation = np.block( [ [ np.zeros( ( 3, 3 ) ), np.eye( 3 ) ], [ np.eye( 3 ), np.zeros( ( 3, 3 ) ) ] ] )
    return permutation @ message_covariance @ permutation.T
```

Check (pass 3, pseudocode against eq:se-odometry-covariance-layout; pass 5, code against the pseudocode): exact.

## Get the covariance rotation map

<a id="compute-odometry-covariance-rotation-map-pseudocode"></a>

[eq:se-odometry-covariance-layout](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-covariance-layout) · [`state_estimation.odometry_fusion.compute_odometry_covariance_rotation_map()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\mathbf A = \mathrm{blockdiag}(\mathbf R_{WO}, \mathbf R_o^\top)\ (\texttt{nav\_msgs}),\qquad \mathbf A = \mathrm{blockdiag}(\mathbf R_{WO}, \mathbf I_3)\ (\texttt{fast\_lio})
$$

- Inputs: $\mathbf R_{WO}$, $\mathbf R_o$, layout.
- Outputs: $\mathbf A$ (6, 6).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_covariance_rotation_map -->
```python
def compute_odometry_covariance_rotation_map( rotation_world_odom : np.ndarray, odometry_rotation : np.ndarray, layout : OdometryCovarianceLayout ) -> np.ndarray:
    """
    Get the map A from the source's ( position, rotation ) error to the residual's ( world position, base-axis rotation ) error.

    Parameters
    ----------
    rotation_world_odom : array_like, shape (3, 3)
        R_WO.
    odometry_rotation : array_like, shape (3, 3)
        R_o, odometry frame <- body.
    layout : OdometryCovarianceLayout
        NAV_MSGS: fixed-axis rotation error; FAST_LIO: body-axis rotation error.

    Returns
    -------
    ndarray, shape (6, 6)
        A = blockdiag( R_WO, R_o^T ) ( nav_msgs ) or blockdiag( R_WO, I3 ) ( fast_lio ).
    """


    # Reference: eq:se-odometry-covariance-layout
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-covariance-rotation-map-pseudocode
    # pseudo-code:
    # A = blockdiag( R_WO, R_o^T )   if nav_msgs   ( a fixed-axis error phi equals the right error R_o^T phi )
    #   = blockdiag( R_WO, I3 )      if fast_lio   ( already a right error )


    rotation_map           = np.zeros( ( 6, 6 ) )
    rotation_map[ :3, :3 ] = rotation_world_odom
    rotation_map[ 3:, 3: ] = odometry_rotation.T if layout == OdometryCovarianceLayout.NAV_MSGS else np.eye( 3 )
    return rotation_map
```

Check (pass 3, pseudocode against eq:se-odometry-covariance-layout; pass 5, code against the pseudocode): exact.

## Scale the odometry covariance

<a id="compute-scaled-odometry-covariance-pseudocode"></a>

[eq:se-odometry-covariance-scale](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-covariance-scale) · [`state_estimation.odometry_fusion.compute_scaled_odometry_covariance()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\mathbf R_{\mathrm{odo}} = \kappa\,\mathbf A\boldsymbol\Sigma_o\mathbf A^\top,\qquad \kappa\ge 1
$$

- Inputs: $\mathbf A$, $\boldsymbol\Sigma_o$, $\kappa$.
- Outputs: $\mathbf R_{\mathrm{odo}}$ (6, 6).

<!-- CODE state_estimation/odometry_fusion.py compute_scaled_odometry_covariance -->
```python
def compute_scaled_odometry_covariance( rotation_map : np.ndarray, odometry_covariance : np.ndarray, covariance_scale : float ) -> np.ndarray:
    """
    Compute R_odo = kappa A Sigma_o A^T.

    Parameters
    ----------
    rotation_map : array_like, shape (6, 6)
        A from compute_odometry_covariance_rotation_map.
    odometry_covariance : array_like, shape (6, 6)
        Sigma_o with the floor ( select_external_odometry_covariance ).
    covariance_scale : float
        kappa >= 1, the owner-set allowance for the shared IMU and the time-correlated drift.

    Returns
    -------
    ndarray, shape (6, 6)
        R_odo.
    """


    # Reference: eq:se-odometry-covariance-scale
    # Companion: ../pseudocode/odometry_fusion.md#compute-scaled-odometry-covariance-pseudocode
    # pseudo-code:
    # R_odo = kappa A Sigma_o A^T


    return covariance_scale * rotation_map @ odometry_covariance @ rotation_map.T
```

Check (pass 3, pseudocode against eq:se-odometry-covariance-scale; pass 5, code against the pseudocode): exact.

## Decide whether an odometry sample is due

<a id="is-odometry-fusion-due-pseudocode"></a>

[eq:se-odometry-covariance-scale](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-covariance-scale) · [`state_estimation.odometry_fusion.is_odometry_fusion_due()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
t_o - t_{\mathrm{last}} \ge \Delta t_{\mathrm{fuse}}
$$

- Inputs: $t_o$, $t_{\mathrm{last}}$ (None before the first), $\Delta t_{\mathrm{fuse}}$.
- Outputs: bool.

<!-- CODE state_estimation/odometry_fusion.py is_odometry_fusion_due -->
```python
def is_odometry_fusion_due( odometry_time : float, last_fused_time : float | None, min_interval : float ) -> bool:
    """
    Decide whether an odometry sample is far enough after the last fused one.

    Parameters
    ----------
    odometry_time : float
        t_o, s.
    last_fused_time : float | None
        Stamp of the last fused sample, s; None before the first.
    min_interval : float
        Delta t_fuse, s; 0 fuses every sample.

    Returns
    -------
    bool
        last_fused_time is None or t_o - last_fused_time >= min_interval.
    """


    # Reference: eq:se-odometry-covariance-scale (fusion interval)
    # Companion: ../pseudocode/odometry_fusion.md#is-odometry-fusion-due-pseudocode
    # pseudo-code:
    # due = no sample fused yet, or t_o - t_last_fused >= Delta t_fuse


    return last_fused_time is None or odometry_time - last_fused_time >= min_interval
```

Check (pass 3, pseudocode against eq:se-odometry-covariance-scale; pass 5, code against the pseudocode): exact.

## Compute the filter pose at the odometry stamp

<a id="compute-estimate-pose-at-pseudocode"></a>

[eq:se-odometry-delayed-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-delayed-residual) · [`state_estimation.odometry_fusion.compute_estimate_pose_at()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\hat{\mathbf p}(t_o) = (1-s)\hat{\mathbf p}_a + s\hat{\mathbf p}_b,\quad \hat{\mathbf R}(t_o) = \hat{\mathbf R}_a\,\mathrm{Exp}\big(s\,\mathrm{Log}(\hat{\mathbf R}_a^\top\hat{\mathbf R}_b)\big),\quad s = \tfrac{t_o - t_a}{t_b - t_a}
$$

- Inputs: pose history $(t_m, \hat{\mathbf p}_m, \hat{\mathbf R}_m)$, $t_o$.
- Outputs: $\hat{\mathbf p}(t_o)$, $\hat{\mathbf R}(t_o)$, or None outside the history.

<!-- CODE state_estimation/odometry_fusion.py compute_estimate_pose_at -->
```python
def compute_estimate_pose_at( history_times : np.ndarray, history_positions : np.ndarray, history_rotations : np.ndarray,
                              query_time : float ) -> tuple[ np.ndarray, np.ndarray ] | None:
    """
    Compute the filter's pose at a past time from its pose history.

    Parameters
    ----------
    history_times : array_like, shape (n,)
        t_m, increasing, s.
    history_positions : array_like, shape (n, 3)
        p_hat_m, W, m.
    history_rotations : array_like, shape (n, 3, 3)
        R_hat_m, W <- base.
    query_time : float
        t_o, s.

    Returns
    -------
    ( ndarray, ndarray ) | None
        p_hat( t_o ), R_hat( t_o ); None when t_o is outside [ t_0, t_n-1 ].
    """


    # Reference: eq:se-odometry-delayed-residual (pose at t_o)
    # Companion: ../pseudocode/odometry_fusion.md#compute-estimate-pose-at-pseudocode
    # pseudo-code:
    # if t_o < t_0 or t_o > t_n-1: return None
    # b = first index with t_b >= t_o ; a = max( b - 1, 0 )
    # if t_a == t_b: return the pose at b
    # return compute_interpolated_odometry_pose( ( t_a, t_b ), ( p_a, p_b ), ( R_a, R_b ), t_o )


    times = np.asarray( history_times, dtype = float )
    if times.size == 0 or query_time < times[ 0 ] or query_time > times[ -1 ]:
        return None
    after  = int( np.searchsorted( times, query_time, side = "left" ) )
    before = max( after - 1, 0 )
    if times[ after ] == times[ before ] or times[ after ] == query_time:
        return np.asarray( history_positions[ after ], dtype = float ), np.asarray( history_rotations[ after ], dtype = float )
    return compute_interpolated_odometry_pose( times[ [ before, after ] ], history_positions[ [ before, after ] ],
                                               history_rotations[ [ before, after ] ], query_time )
```

Check (pass 3, pseudocode against eq:se-odometry-delayed-residual; pass 5, code against the pseudocode): exact.

## Compute the delayed odometry residual

<a id="compute-delayed-odometry-residual-pseudocode"></a>

[eq:se-odometry-delayed-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-delayed-residual) · [`state_estimation.odometry_fusion.compute_delayed_odometry_residual()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\mathbf r_{\mathrm{odo}} = \begin{bmatrix}\mathbf p_B - \hat{\mathbf p}(t_o)\\ \mathrm{Log}\big(\hat{\mathbf R}(t_o)^\top\mathbf R_B\big)\end{bmatrix}
$$

- Inputs: $\hat{\mathbf p}(t_o)$, $\hat{\mathbf R}(t_o)$, $\mathbf p_B$, $\mathbf R_B$.
- Outputs: $\mathbf r_{\mathrm{odo}}$ (6,).

<!-- CODE state_estimation/odometry_fusion.py compute_delayed_odometry_residual -->
```python
def compute_delayed_odometry_residual( estimate_position : np.ndarray, estimate_rotation : np.ndarray,
                                       odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> np.ndarray:
    """
    Compute the pose residual between the odometry at t_o and the filter's pose at t_o.

    Parameters
    ----------
    estimate_position : array_like, shape (3,)
        p_hat( t_o ), W, m.
    estimate_rotation : array_like, shape (3, 3)
        R_hat( t_o ).
    odometry_position : array_like, shape (3,)
        p_B, the odometry's base position in W at t_o, m.
    odometry_rotation : array_like, shape (3, 3)
        R_B in W at t_o.

    Returns
    -------
    ndarray, shape (6,)
        r_odo = [ p_B - p_hat( t_o ) ; Log( R_hat( t_o )^T R_B ) ].
    """


    # Reference: eq:se-odometry-delayed-residual
    # Companion: ../pseudocode/odometry_fusion.md#compute-delayed-odometry-residual-pseudocode
    # pseudo-code:
    # r = [ p_B - p_hat( t_o ) ; Log( R_hat( t_o )^T R_B ) ]


    return np.concatenate( [ odometry_position - estimate_position, compute_so3_log( estimate_rotation.T @ odometry_rotation ) ] )
```

Check (pass 3, pseudocode against eq:se-odometry-delayed-residual; pass 5, code against the pseudocode): exact.

## Compute the filter pose at the odometry stamp after the update

<a id="compute-post-update-pose-pseudocode"></a>

[eq:se-odometry-post-update-pose](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-post-update-pose) · [`state_estimation.odometry_fusion.compute_post_update_pose()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\hat{\mathbf p}^+(t_o) = \hat{\mathbf p}(t_o) + \big(\hat{\mathbf p}^+ - \hat{\mathbf p}^-\big),\qquad \hat{\mathbf R}^+(t_o) = \hat{\mathbf R}(t_o)\,\hat{\mathbf R}^{-\top}\hat{\mathbf R}^+
$$

- Inputs: $\hat{\mathbf p}(t_o)$, $\hat{\mathbf R}(t_o)$ (pose history, before the update); $\hat{\mathbf p}^-$, $\hat{\mathbf R}^-$ and $\hat{\mathbf p}^+$, $\hat{\mathbf R}^+$ (current state before and after the update).
- Outputs: $\hat{\mathbf p}^+(t_o)$, $\hat{\mathbf R}^+(t_o)$, the increment gate's filter reference for the next sample ([eq:se-odometry-increment-reference](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-increment-reference)).

<!-- CODE state_estimation/odometry_fusion.py compute_post_update_pose -->
```python
def compute_post_update_pose( estimate_position : np.ndarray, estimate_rotation : np.ndarray,
                              position_before   : np.ndarray, rotation_before   : np.ndarray,
                              position_after    : np.ndarray, rotation_after    : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Apply the correction of the current state to the filter's pose at the odometry stamp.

    Parameters
    ----------
    estimate_position : array_like, shape (3,)
        p_hat( t_o ), from the pose history (before the update), W, m.
    estimate_rotation : array_like, shape (3, 3)
        R_hat( t_o ), W <- base.
    position_before, position_after : array_like, shape (3,)
        p_hat^-, p_hat^+, the current position before and after the update, W, m.
    rotation_before, rotation_after : array_like, shape (3, 3)
        R_hat^-, R_hat^+, the current rotation before and after the update, W <- base.

    Returns
    -------
    ( np.ndarray, np.ndarray )
        p_hat^+( t_o ) = p_hat( t_o ) + ( p_hat^+ - p_hat^- ), shape (3,); R_hat^+( t_o ) = R_hat( t_o ) R_hat^-^T R_hat^+, shape (3, 3).
    """


    # Reference: eq:se-odometry-post-update-pose
    # Companion: ../pseudocode/odometry_fusion.md#compute-post-update-pose-pseudocode
    # pseudo-code:
    # p_hat^+( t_o ) = p_hat( t_o ) + ( p_hat^+ - p_hat^- )
    # R_hat^+( t_o ) = R_hat( t_o ) R_hat^-^T R_hat^+          ( R^+ = R^- Exp( dtheta ): the same right correction )


    return estimate_position + ( position_after - position_before ), estimate_rotation @ rotation_before.T @ rotation_after
```

Check (pass 3, pseudocode against eq:se-odometry-post-update-pose; pass 5, code against the pseudocode): exact. The rotation term is the right correction $\mathrm{Exp}(\delta\boldsymbol\theta) = \hat{\mathbf R}^{-\top}\hat{\mathbf R}^+$ of `update_state_with_error` ($\mathbf R = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)$) applied to $\hat{\mathbf R}(t_o)$; the position term is its additive $\delta\mathbf p$.

## Get the odometry selection

<a id="compute-odometry-selection-pseudocode"></a>

[eq:se-odometry-selection](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-selection) · [`state_estimation.odometry_fusion.compute_odometry_selection()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\mathbf M = \mathbf I_6,\quad \mathrm{blockdiag}(\mathbf I_3, \mathbf e_z^\top\mathbf R),\quad \mathrm{blockdiag}([\mathbf I_2\ \mathbf 0], \mathbf e_z^\top\mathbf R)
$$

- Inputs: $\mathbf R$, DOF.
- Outputs: $\mathbf M$ (6, 6), (4, 6) or (3, 6).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_selection -->
```python
def compute_odometry_selection( rotation : np.ndarray, degrees_of_freedom : OdometryDegreesOfFreedom ) -> np.ndarray:
    """
    Get the selection M( R ) of the fused pose components.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R_hat, W <- base, at which the base-axis rotation error is mapped to the world yaw error.
    degrees_of_freedom : OdometryDegreesOfFreedom
        POSE, POSITION_YAW or PLANAR_YAW.

    Returns
    -------
    ndarray, shape (6, 6), (4, 6) or (3, 6)
        I6 ; blockdiag( I3, e_z^T R ) ; blockdiag( [ I2 0 ], e_z^T R ).
    """


    # Reference: eq:se-odometry-selection
    # Companion: ../pseudocode/odometry_fusion.md#compute-odometry-selection-pseudocode
    # pseudo-code:
    # M = I6                                    if pose
    #   = blockdiag( I3, e_z^T R )              if position_yaw
    #   = blockdiag( [ I2 0 ], e_z^T R )        if planar_yaw


    if degrees_of_freedom == OdometryDegreesOfFreedom.POSE:
        return np.eye( 6 )
    position_rows = 3 if degrees_of_freedom == OdometryDegreesOfFreedom.POSITION_YAW else 2
    selection     = np.zeros( ( position_rows + 1, 6 ) )
    selection[ :position_rows, :position_rows ] = np.eye( position_rows )
    selection[ position_rows, 3: ]              = np.asarray( rotation )[ 2, : ]   # e_z^T R
    return selection
```

Check (pass 3, pseudocode against eq:se-odometry-selection; pass 5, code against the pseudocode): exact.

## Fuse the selected odometry components

<a id="update-state-with-selected-odometry-pseudocode"></a>

[eq:se-odometry-selected-measurement](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-odometry-selected-measurement) · [`state_estimation.odometry_fusion.update_state_with_selected_odometry()`](../state_estimation/odometry_fusion.py) · Exact · wired 2026-12-09.

$$
\mathbf r_s = \mathbf M(\hat{\mathbf R}(t_o))\mathbf r_{\mathrm{odo}},\ \mathbf H_s = \mathbf M(\hat{\mathbf R})\mathbf H_{\mathrm{odo}},\ \mathbf R_s = \mathbf M\mathbf R_{\mathrm{odo}}\mathbf M^\top;\quad X^+ = \mathrm{reset}\big(X\boxplus\mathbf K\mathbf r_s\big)
$$

- Inputs: $X$, $\mathbf r_{\mathrm{odo}}$, $\mathbf R_{\mathrm{odo}}$, $\hat{\mathbf R}(t_o)$, DOF.
- Outputs: $X^+$, $\eta$, dimension.

<!-- CODE state_estimation/odometry_fusion.py update_state_with_selected_odometry -->
```python
def update_state_with_selected_odometry( state               : EkfState,
                                         residual            : np.ndarray,
                                         odometry_covariance : np.ndarray,
                                         estimate_rotation   : np.ndarray,
                                         degrees_of_freedom  : OdometryDegreesOfFreedom ) -> tuple[ EkfState, float, int ]:
    """
    Fuse the selected components of a (possibly delayed) odometry residual by a sequential EKF update with the error reset.

    Parameters
    ----------
    state : EkfState
        Current state X' at the filter time t.
    residual : array_like, shape (6,)
        r_odo from compute_delayed_odometry_residual.
    odometry_covariance : array_like, shape (6, 6)
        R_odo from compute_scaled_odometry_covariance.
    estimate_rotation : array_like, shape (3, 3)
        R_hat( t_o ), at which the residual was formed.
    degrees_of_freedom : OdometryDegreesOfFreedom
        Fused components.

    Returns
    -------
    ( EkfState, float, int )
        X+, the NIS eta of the selected residual, and its dimension.
    """


    # Reference: eq:se-odometry-selected-measurement, eq:se-normalized-innovation
    # Companion: ../pseudocode/odometry_fusion.md#update-state-with-selected-odometry-pseudocode
    # pseudo-code:
    # M_o = compute_odometry_selection( R_hat( t_o ), dof ) ; M_t = compute_odometry_selection( R_hat( t ), dof )
    # r_s = M_o r ; H_s = M_t compute_odometry_jacobian() ; R_s = M_o R_odo M_o^T
    # eta = r_s^T ( H_s P H_s^T + R_s )^-1 r_s
    # K = compute_kalman_gain( P, H_s, R_s ) ; dx = K r_s ; P = Joseph ; x = inject dx ; x = apply_error_reset( x, dx )


    selection_odometry = compute_odometry_selection( estimate_rotation, degrees_of_freedom )
    selection_current  = compute_odometry_selection( state.rotation, degrees_of_freedom )
    selected_residual  = selection_odometry @ residual
    jac                = selection_current @ compute_odometry_jacobian()
    selected_noise     = selection_odometry @ odometry_covariance @ selection_odometry.T
    nis                = compute_normalized_innovation_squared( selected_residual, compute_innovation_covariance( state.covariance, jac, selected_noise ) )


    gain       = compute_kalman_gain( state.covariance, jac, selected_noise )
    error      = gain @ selected_residual
    covariance = compute_joseph_covariance( state.covariance, gain, jac, selected_noise )
    corrected  = update_state_with_error( state, error, covariance )


    return apply_error_reset( corrected, error ), nis, int( selected_residual.size )
```

Check (pass 3, pseudocode against eq:se-odometry-selected-measurement; pass 5, code against the pseudocode): exact.

## Sources

- S. J. Julier and J. K. Uhlmann, "A non-divergent estimation algorithm in the presence of unknown correlations", Proc. American Control Conference, 1997, pp. 2369-2373.
- J. Solà, J. Deray and D. Atchuthan, "A micro Lie theory for state estimation in robotics", arXiv:1812.01537, 2018.
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)", "Covariance intersection from first principles" and "Choosing $\omega$" (target design).
- Go2 equation reference, Odometry Fusion & Output diagram blocks "Align Timestamps", "Transform Odometry Frame", "Compute Pose Residual", "Fuse by Covariance Intersection", "Gate & Fall Back" (all drawn as proposed).
- [state_output_review.md](../docs/state_output_review.md) and [code_vs_design_review.md](../docs/code_vs_design_review.md) §4.1.

## Notes

- All blocks are proposed (implemented, not wired), needs review; the open questions (time offset, $\mathbf T_{W\leftarrow\mathrm{odom}}$, gate level, $\omega$ criterion, the gate covariance under covariance intersection) are listed in [proposed_stubs.md](../docs/proposed_stubs.md).
- `IntersectionCriterion` (`DETERMINANT`, `TRACE`) selects the criterion of [block 9](#9-choose-the-weight-omega).
- `OdometryUpdate` (`SEQUENTIAL`, the default, or `COVARIANCE_INTERSECTION`; node parameter `external_odometry_update`) selects [block 12a](#12a-fuse-one-odometry-pose-by-a-sequential-ekf-update) (gated by blocks 12b and 12c) or [block 12](#12-fuse-one-odometry-pose-by-covariance-intersection).
- Blocks 2, 3, 4 and 6 (interpolation, frame transform, covariance rotation, and the blocks of $\mathbf H$) are proposed forms derived here; the reference gives only the residual, the fusion and the criteria.
