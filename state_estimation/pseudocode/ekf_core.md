# ekf_core

[`ekf_core.py`](../state_estimation/ekf_core.py)

![State Estimation](../../docs/diagrams/components/State_Estimation/state_estimation.svg)

## 1. Return the parameter string

$$
\mathrm{str}(s) = \mathrm{value}(s) \in \{\texttt{filter},\ \texttt{imu\_tilt},\ \texttt{imu\_full}\}
$$

- Inputs: $s$, an `OrientationSource` member.
- Outputs: the string, spelled as the `orientation_source` ROS parameter.

<!-- CODE state_estimation/ekf_core.py OrientationSource.__str__ -->

```python
def __str__( self ) -> str:
    """
    Return the parameter string.

    Returns
    -------
    str
        The enum value, as the ROS parameter spells it.
    """


    # pseudo-code:
    # string = value


    return self.value
```

The three cases select the orientation update of [block 29](#29-correct-the-state-with-the-imu-orientation).

## 2. Build the skew-symmetric matrix

$$
[\boldsymbol\omega]_\times = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix}
$$

$$
[\boldsymbol\omega]_\times\mathbf u = \boldsymbol\omega \times \mathbf u
$$

- Inputs: $\boldsymbol\omega = (\omega_x, \omega_y, \omega_z)$, any 3-vector, (3,), in its own units.
- Outputs: $[\boldsymbol\omega]_\times$, (3, 3), skew-symmetric, same units.

<!-- CODE state_estimation/ekf_core.py compute_skew -->

```python
def compute_skew( vector : np.ndarray ) -> np.ndarray:
    """
    Compute the skew-symmetric matrix [w]x such that [w]x u = w x u.

    Parameters
    ----------
    vector : array_like, shape (3,)
        w.

    Returns
    -------
    ndarray, shape (3, 3)
        [w]x.
    """


    # pseudo-code:
    # [w]x = [ [ 0, -z, y ], [ z, 0, -x ], [ -y, x, 0 ] ]


    x, y, z = vector


    return np.array( [ [ 0.0, -z, y ], [ z, 0.0, -x ], [ -y, x, 0.0 ] ] )
```

$[\boldsymbol\omega]_\times^\top = -[\boldsymbol\omega]_\times$; every Jacobian in this file is built from it.

## 3. Map a rotation vector to a rotation matrix

$$
\theta = \lVert\boldsymbol\phi\rVert
$$

$$
\mathrm{Exp}(\boldsymbol\phi) = \mathbf I + \frac{\sin\theta}{\theta}[\boldsymbol\phi]_\times + \frac{1 - \cos\theta}{\theta^2}[\boldsymbol\phi]_\times^2
$$

For $\theta < 10^{-8}$ the first-order form is returned:

$$
\mathrm{Exp}(\boldsymbol\phi) \approx \mathbf I + [\boldsymbol\phi]_\times
$$

- Inputs: $\boldsymbol\phi$, rotation vector, (3,), rad.
- Outputs: $\mathrm{Exp}(\boldsymbol\phi) \in SO(3)$, (3, 3).

<!-- CODE state_estimation/ekf_core.py compute_so3_exp -->

```python
def compute_so3_exp( rotation_vector : np.ndarray ) -> np.ndarray:
    """
    Map a rotation vector to a rotation matrix (Rodrigues' formula).

    Parameters
    ----------
    rotation_vector : array_like, shape (3,)
        phi.

    Returns
    -------
    ndarray, shape (3, 3)
        Exp(phi).
    """


    # pseudo-code:
    # theta = |phi|; Exp(phi) = I + sin(theta)/theta [phi]x
    #                          + (1 - cos(theta))/theta^2 [phi]x^2


    theta   = float( np.linalg.norm( rotation_vector ) )
    phi_hat = compute_skew( rotation_vector )
    if theta < 1e-8:
        return np.eye( 3 ) + phi_hat


    return ( np.eye( 3 )
             + ( np.sin( theta ) / theta ) * phi_hat
             + ( ( 1.0 - np.cos( theta ) ) / theta**2 ) * ( phi_hat @ phi_hat ) )
```

It rotates by $\theta$ about the axis $\boldsymbol\phi/\theta$; [block 4](#4-map-a-rotation-matrix-to-its-rotation-vector) is its inverse.

## 4. Map a rotation matrix to its rotation vector

$$
\theta = \arccos\!\Big(\mathrm{clip}\big(\tfrac12(\operatorname{tr}\mathbf R - 1),\ -1,\ 1\big)\Big)
$$

$$
\mathrm{Log}(\mathbf R) = \frac{\theta}{2\sin\theta}\begin{bmatrix} R_{32} - R_{23} \\ R_{13} - R_{31} \\ R_{21} - R_{12} \end{bmatrix}
$$

For $\theta < 10^{-8}$ the first-order form is returned:

$$
\mathrm{Log}(\mathbf R) \approx \tfrac12\begin{bmatrix} R_{32} - R_{23} \\ R_{13} - R_{31} \\ R_{21} - R_{12} \end{bmatrix}
$$

- Inputs: $\mathbf R \in SO(3)$, (3, 3).
- Outputs: $\boldsymbol\phi = \mathrm{Log}(\mathbf R)$, (3,), rad, $\lVert\boldsymbol\phi\rVert \le \pi$.

<!-- CODE state_estimation/ekf_core.py compute_so3_log -->

```python
def compute_so3_log( rotation : np.ndarray ) -> np.ndarray:
    """
    Map a rotation matrix to its rotation vector (inverse of compute_so3_exp).

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (3,)
        phi = Log(R), |phi| <= pi.
    """


    # pseudo-code:
    # theta = arccos( ( trace(R) - 1 ) / 2 )
    # phi = theta / ( 2 sin(theta) ) * [ R32 - R23, R13 - R31, R21 - R12 ]   (small theta: 1/2 [ ... ])
    #
    # robust alternative near theta = pi: take the axis from the eigenvector of R for eigenvalue 1


    theta = float( np.arccos( np.clip( 0.5 * ( np.trace( rotation ) - 1.0 ), -1.0, 1.0 ) ) )
    axis  = np.array( [ rotation[ 2, 1 ] - rotation[ 1, 2 ], rotation[ 0, 2 ] - rotation[ 2, 0 ], rotation[ 1, 0 ] - rotation[ 0, 1 ] ] )
    if theta < 1e-8:
        return 0.5 * axis


    return theta / ( 2.0 * np.sin( theta ) ) * axis
```

The vector is the vee of $\mathbf R - \mathbf R^\top$ (0-based `R[2,1] - R[1,2]` in code is $R_{32} - R_{23}$ here); it is ill-conditioned near $\theta = \pi$, see Notes.

## 5. Project a matrix back onto SO(3)

$$
\mathbf R = \mathbf U\boldsymbol\Sigma\mathbf V^\top
$$

$$
\mathbf D = \mathrm{diag}\big(1,\ 1,\ \mathrm{sign}\det(\mathbf U\mathbf V^\top)\big)
$$

$$
\mathrm{orth}(\mathbf R) = \mathbf U\mathbf D\mathbf V^\top = \arg\min_{\mathbf Q \in SO(3)}\lVert\mathbf Q - \mathbf R\rVert_F
$$

- Inputs: $\mathbf R$, (3, 3), nearly orthonormal (floating-point drift).
- Outputs: $\mathrm{orth}(\mathbf R) \in SO(3)$, (3, 3), the closest rotation in the Frobenius norm.

<!-- CODE state_estimation/ekf_core.py compute_orthonormalized_rotation -->

```python
def compute_orthonormalized_rotation( rotation : np.ndarray ) -> np.ndarray:
    """
    Project a nearly orthonormal matrix back onto SO(3).

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R, possibly with small numerical drift.

    Returns
    -------
    ndarray, shape (3, 3)
        Closest rotation matrix to R.
    """


    # pseudo-code:
    # R = U S V^T  ->  U V^T, with the sign fixed so det = +1


    u, _, vt   = np.linalg.svd( rotation )
    correction = np.diag( [ 1.0, 1.0, np.sign( np.linalg.det( u @ vt ) ) ] )


    return u @ correction @ vt
```

Applied after every rotation injection ([block 22](#22-inject-the-error-state-correction)) and to the IMU orientation at start-up ([block 9](#9-build-the-initial-state)).

## 6. Convert a quaternion to a rotation matrix

$$
(w, x, y, z) = \mathbf q / \lVert\mathbf q\rVert
$$

$$
\mathbf R(\mathbf q) = \begin{bmatrix} 1 - 2(y^2 + z^2) & 2(xy - wz) & 2(xz + wy) \\ 2(xy + wz) & 1 - 2(x^2 + z^2) & 2(yz - wx) \\ 2(xz - wy) & 2(yz + wx) & 1 - 2(x^2 + y^2) \end{bmatrix}
$$

- Inputs: $\mathbf q = (w, x, y, z)$, (4,), Hamilton quaternion, scalar first, any norm.
- Outputs: $\mathbf R$, (3, 3), the rotation it represents.

<!-- CODE state_estimation/ekf_core.py compute_rotation_from_quaternion -->

```python
def compute_rotation_from_quaternion( quaternion_wxyz : np.ndarray ) -> np.ndarray:
    """
    Convert a unit quaternion (w, x, y, z) to a rotation matrix.

    Parameters
    ----------
    quaternion_wxyz : array_like, shape (4,)
        Normalized internally.

    Returns
    -------
    ndarray, shape (3, 3)
        R.
    """


    # pseudo-code:
    # q = q / |q|
    # R = standard quaternion-to-matrix formula


    w, x, y, z = np.asarray( quaternion_wxyz, dtype = float ) / np.linalg.norm( quaternion_wxyz )


    return np.array( [ [ 1 - 2 * ( y * y + z * z ), 2 * ( x * y - w * z ),     2 * ( x * z + w * y ) ],
                       [ 2 * ( x * y + w * z ),     1 - 2 * ( x * x + z * z ), 2 * ( y * z - w * x ) ],
                       [ 2 * ( x * z - w * y ),     2 * ( y * z + w * x ),     1 - 2 * ( x * x + y * y ) ] ] )
```

The core stores quaternions scalar first (Solà 2017); ROS messages are $(x, y, z, w)$ and are reordered in the conversions.

## 7. Convert a rotation matrix to a quaternion

When $\operatorname{tr}\mathbf R > 0$:

$$
s = 2\sqrt{1 + \operatorname{tr}\mathbf R}
$$

$$
\mathbf q = \Big(\tfrac{s}{4},\ \tfrac{R_{32} - R_{23}}{s},\ \tfrac{R_{13} - R_{31}}{s},\ \tfrac{R_{21} - R_{12}}{s}\Big)
$$

Otherwise the branch of the largest diagonal entry is used, for example for $R_{11}$:

$$
s = 2\sqrt{1 + R_{11} - R_{22} - R_{33}}
$$

$$
\mathbf q = \Big(\tfrac{R_{32} - R_{23}}{s},\ \tfrac{s}{4},\ \tfrac{R_{12} + R_{21}}{s},\ \tfrac{R_{13} + R_{31}}{s}\Big)
$$

Then the result is normalized with $w \ge 0$:

$$
\mathbf q \leftarrow \mathrm{sign}(w)\,\mathbf q / \lVert\mathbf q\rVert
$$

- Inputs: $\mathbf R$, (3, 3), rotation matrix.
- Outputs: $\mathbf q = (w, x, y, z)$, (4,), unit quaternion with $w \ge 0$ (and $\mathrm{sign}(0) = +1$).

<!-- CODE state_estimation/ekf_core.py compute_quaternion_from_rotation -->

```python
def compute_quaternion_from_rotation( rotation : np.ndarray ) -> np.ndarray:
    """
    Convert a rotation matrix to a unit quaternion (w, x, y, z), w >= 0.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (4,)
        q.
    """


    # pseudo-code:
    # branch on the largest of trace(R), R00, R11, R22 (Shepperd's method)
    # q = q / |q| ; q = -q if w < 0


    m     = rotation
    trace = m[ 0, 0 ] + m[ 1, 1 ] + m[ 2, 2 ]
    if trace > 0.0:
        s = 2.0 * np.sqrt( trace + 1.0 )
        q = [ 0.25 * s, ( m[ 2, 1 ] - m[ 1, 2 ] ) / s, ( m[ 0, 2 ] - m[ 2, 0 ] ) / s, ( m[ 1, 0 ] - m[ 0, 1 ] ) / s ]
    elif m[ 0, 0 ] > m[ 1, 1 ] and m[ 0, 0 ] > m[ 2, 2 ]:
        s = 2.0 * np.sqrt( 1.0 + m[ 0, 0 ] - m[ 1, 1 ] - m[ 2, 2 ] )
        q = [ ( m[ 2, 1 ] - m[ 1, 2 ] ) / s, 0.25 * s, ( m[ 0, 1 ] + m[ 1, 0 ] ) / s, ( m[ 0, 2 ] + m[ 2, 0 ] ) / s ]
    elif m[ 1, 1 ] > m[ 2, 2 ]:
        s = 2.0 * np.sqrt( 1.0 + m[ 1, 1 ] - m[ 0, 0 ] - m[ 2, 2 ] )
        q = [ ( m[ 0, 2 ] - m[ 2, 0 ] ) / s, ( m[ 0, 1 ] + m[ 1, 0 ] ) / s, 0.25 * s, ( m[ 1, 2 ] + m[ 2, 1 ] ) / s ]
    else:
        s = 2.0 * np.sqrt( 1.0 + m[ 2, 2 ] - m[ 0, 0 ] - m[ 1, 1 ] )
        q = [ ( m[ 1, 0 ] - m[ 0, 1 ] ) / s, ( m[ 0, 2 ] + m[ 2, 0 ] ) / s, ( m[ 1, 2 ] + m[ 2, 1 ] ) / s, 0.25 * s ]


    q  = np.array( q )
    q /= np.linalg.norm( q )


    return q if q[ 0 ] >= 0.0 else -q
```

Shepperd's branching keeps the divisor $s$ away from zero, and $w \ge 0$ picks one of the two quaternions $\pm\mathbf q$ of the same rotation.

## 8. Index one foot's error-state slice

$$
\delta\mathbf x = [\delta\mathbf p,\ \delta\mathbf v,\ \delta\boldsymbol\theta,\ \delta\mathbf d_{FL},\ \delta\mathbf d_{FR},\ \delta\mathbf d_{RL},\ \delta\mathbf d_{RR},\ \delta\mathbf b_a,\ \delta\mathbf b_g] \in \mathbb R^{27}
$$

$$
\mathcal I_i = \{9 + 3i,\ 10 + 3i,\ 11 + 3i\}
$$

- Inputs: $i$, foot index $0..3$ for FL, FR, RL, RR.
- Outputs: $\mathcal I_i$, the 0-based indices of $\delta\mathbf d_i$ in $\delta\mathbf x$, as a Python slice.

<!-- CODE state_estimation/ekf_core.py get_foot_slice -->

```python
def get_foot_slice( foot_index : int ) -> slice:
    """
    Get the error-state slice for one foot's position.

    Parameters
    ----------
    foot_index : int
        0..3 for FL, FR, RL, RR.

    Returns
    -------
    slice
        Slice into the 27-dim error state.
    """


    # pseudo-code:
    # start = 9 + 3 i ; slice = [ start, start + 3 )


    start = IDX_D.start + 3 * foot_index


    return slice( start, start + 3 )
```

The layout is fixed by the `IDX_*` constants; the target design orders the error state $[\delta\boldsymbol\theta, \delta\mathbf p, \delta\mathbf v, \dots]$, see Notes.

## 9. Build the initial state

$$
\mathbf o_i = \mathbf R_0\,\mathbf s_i
$$

$$
\hat{\mathbf p}_0 = \Big(0,\ 0,\ -\tfrac14\textstyle\sum_{i=1}^{4} o_{i,z}\Big)
$$

$$
\hat{\mathbf d}_{i,0} = \hat{\mathbf p}_0 + \mathbf o_i
$$

$$
\hat{\mathbf R}_0 = \mathrm{orth}(\mathbf R_0)
$$

$$
\hat{\mathbf v}_0 = \hat{\mathbf b}_{a,0} = \hat{\mathbf b}_{g,0} = \mathbf 0
$$

$$
\mathbf P_0 = \mathrm{diag}\big(\sigma_{p_0}^2\mathbf I_3,\ \sigma_{v_0}^2\mathbf I_3,\ \sigma_{rp_0}^2,\ \sigma_{rp_0}^2,\ \sigma_{\psi_0}^2,\ \sigma_{d_0}^2\mathbf I_{12},\ \sigma_{b_a0}^2\mathbf I_3,\ \sigma_{b_g0}^2\mathbf I_3\big)
$$

- Inputs: $\mathbf R_0 = \mathbf R_{WB}$ from the IMU, (3, 3); $\mathbf s_i$, FK foot positions in $B$, (4, 3), m; $\sigma_{p_0}$ (m), $\sigma_{v_0}$ (m/s), $\sigma_{rp_0}$ and $\sigma_{\psi_0}$ (rad), $\sigma_{d_0}$ (m), $\sigma_{b_a0}$ (m/s²), $\sigma_{b_g0}$ (rad/s), the `init_*` standard deviations.
- Outputs: the initial `EkfState`: $\hat{\mathbf p}_0$ (m, $W$); $\hat{\mathbf v}_0$ (m/s, $W$); $\hat{\mathbf R}_0$; $\hat{\mathbf d}_{i,0}$ (4, 3), m, $W$; zero biases; $\mathbf P_0$ (27, 27).

<!-- CODE state_estimation/ekf_core.py get_initial_state -->

```python
def get_initial_state( rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
    """
    Build the initial state from the IMU orientation and leg kinematics.

    The world origin is placed directly under the base, with the feet at
    height zero.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        Initial R_world_base from the IMU.
    foot_positions_body : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.
    noise : EkfNoise
        Supplies the initial standard deviations.

    Returns
    -------
    EkfState
        Initial state.
    """


    # pseudo-code:
    # offset_i = R s_i ; height = -mean(offset_i,z) ; p = [0, 0, height]


    offsets_world  = foot_positions_body @ rotation.T
    position       = np.array( [ 0.0, 0.0, -float( np.mean( offsets_world[ :, 2 ] ) ) ] )
    foot_positions = position + offsets_world


    std           = np.zeros( ERROR_DIM )
    std[ IDX_P ]  = noise.init_position
    std[ IDX_V ]  = noise.init_velocity
    std[ IDX_TH ] = [ noise.init_roll_pitch, noise.init_roll_pitch, noise.init_yaw ]
    std[ IDX_D ]  = noise.init_foot
    std[ IDX_BA ] = noise.init_accel_bias
    std[ IDX_BG ] = noise.init_gyro_bias


    return EkfState( position       = position,
                     velocity       = np.zeros( 3 ),
                     rotation       = compute_orthonormalized_rotation( rotation ),
                     foot_positions = foot_positions,
                     accel_bias     = np.zeros( 3 ),
                     gyro_bias      = np.zeros( 3 ),
                     covariance     = np.diag( std**2 ) )
```

The world origin is directly under the base with the mean foot height at zero, and its heading is the IMU's at start-up.

## 10. Reinitialize the state while no foot is in contact

With $\hat{\mathbf p}_0$, $\hat{\mathbf d}_{i,0}$, $\hat{\mathbf R}_0$, $\hat{\mathbf v}_0 = \mathbf 0$ and $\mathbf P_0$ from [block 9](#9-build-the-initial-state) evaluated at $(\mathbf R_m, \mathbf s_i)$:

$$
\boldsymbol\Delta = (\hat p_x,\ \hat p_y,\ 0)
$$

$$
\hat{\mathbf p}^+ = \hat{\mathbf p}_0 + \boldsymbol\Delta
$$

$$
\hat{\mathbf d}_i^+ = \hat{\mathbf d}_{i,0} + \boldsymbol\Delta
$$

$$
\hat{\mathbf b}_a^+ = \hat{\mathbf b}_a
$$

$$
\hat{\mathbf b}_g^+ = \hat{\mathbf b}_g
$$

- Inputs: $\hat{\mathbf p}, \hat{\mathbf b}_a, \hat{\mathbf b}_g$ of the current state (m, m/s², rad/s); $\mathbf R_m = \mathbf R_{WB}$ from the IMU, (3, 3); $\mathbf s_i$, FK foot positions in $B$, (4, 3), m; the `init_*` standard deviations.
- Outputs: the reinitialized state: $\hat{\mathbf p}^+$ (m, $W$), $\hat{\mathbf d}_i^+$ (4, 3), m, $W$, biases kept, $\hat{\mathbf v}^+ = \mathbf 0$, $\hat{\mathbf R}^+ = \mathrm{orth}(\mathbf R_m)$, $\mathbf P^+ = \mathbf P_0$.

<!-- CODE state_estimation/ekf_core.py get_reinitialized_state -->

```python
def get_reinitialized_state( state : EkfState, rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
    """
    Rebuild the state from the IMU orientation and leg kinematics while no foot is in contact.

    With no stance foot nothing observes velocity, and pure IMU integration
    drifts quadratically with the accelerometer bias (about 0.1 m/s^2 in
    simulation: metres within seconds). That happens when the robot lies on
    the ground with limp legs before standing up, or is lifted. The caller
    applies this on every sample once no foot has been in stance for longer
    than a hold time: the state is initialized as by get_initial_state (zero
    velocity, base height from the kinematics with the feet at height zero,
    orientation from the IMU), but at the current horizontal position and with
    the bias estimates kept. The covariance is reset to the initial one, so
    the bias uncertainty grows back to its initial value as well.

    Parameters
    ----------
    state : EkfState
        Current state.
    rotation : array_like, shape (3, 3)
        R_world_base from the IMU.
    foot_positions_body : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.
    noise : EkfNoise
        Supplies the initial standard deviations.

    Returns
    -------
    EkfState
        Reinitialized state: position p0 + ( p_x, p_y, 0 ), velocity zero,
        rotation from the IMU, feet shifted like the position, biases of
        state, covariance of get_initial_state.
    """


    # pseudo-code:
    # x0 = get_initial_state( R, s, noise ) ; shift = [ p_x, p_y, 0 ]
    # p = p0 + shift ; d_i = d0_i + shift ; keep b_a, b_g


    initial = get_initial_state( rotation, foot_positions_body, noise )
    shift   = np.array( [ state.position[ 0 ], state.position[ 1 ], 0.0 ] )


    return replace( initial,
                    position       = initial.position + shift,
                    foot_positions = initial.foot_positions + shift,
                    accel_bias     = state.accel_bias,
                    gyro_bias      = state.gyro_bias )
```

The node applies it on every sample once no foot has been in stance for longer than `no_contact_hold_time` (0.5 s), which stops pure IMU integration from drifting with the square of time.

## 11. Linearize the IMU propagation

**Analytical (continuous).** With $\hat{\mathbf a} = \tilde{\mathbf a} - \hat{\mathbf b}_a$ and $\hat{\boldsymbol\omega} = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g$, and noise left to [block 12](#12-build-the-process-noise-covariance):

$$
\delta\dot{\mathbf p} = \delta\mathbf v
$$

$$
\delta\dot{\mathbf v} = -\hat{\mathbf R}[\hat{\mathbf a}]_\times\delta\boldsymbol\theta - \hat{\mathbf R}\,\delta\mathbf b_a
$$

$$
\delta\dot{\boldsymbol\theta} = -[\hat{\boldsymbol\omega}]_\times\delta\boldsymbol\theta - \delta\mathbf b_g
$$

$$
\delta\dot{\mathbf d}_i = \delta\dot{\mathbf b}_a = \delta\dot{\mathbf b}_g = \mathbf 0
$$

**Discrete (as computed, hand-derived from the one-step nominal update of [block 14](#14-propagate-the-state-with-one-imu-sample)).** $\mathbf F = \mathbf I_{27}$ except these blocks:

$$
\mathbf F_{pv} = \mathbf I\,\Delta t
$$

$$
\mathbf F_{p\theta} = -\tfrac12\hat{\mathbf R}[\hat{\mathbf a}]_\times\Delta t^2
$$

$$
\mathbf F_{pb_a} = -\tfrac12\hat{\mathbf R}\,\Delta t^2
$$

$$
\mathbf F_{v\theta} = -\hat{\mathbf R}[\hat{\mathbf a}]_\times\Delta t
$$

$$
\mathbf F_{vb_a} = -\hat{\mathbf R}\,\Delta t
$$

$$
\mathbf F_{\theta\theta} = \mathrm{Exp}(\hat{\boldsymbol\omega}\Delta t)^\top
$$

$$
\mathbf F_{\theta b_g} = -\mathbf I\,\Delta t
$$

- Inputs: $\hat{\mathbf R}$, (3, 3), before propagation; $\hat{\mathbf a}$, bias-corrected specific force, (3,), m/s², $B$; $\hat{\boldsymbol\omega}$, bias-corrected rate, (3,), rad/s, $B$; $\Delta t$, s.
- Outputs: $\mathbf F$, (27, 27), error-state transition in the order of [block 8](#8-index-one-foots-error-state-slice).

<!-- CODE state_estimation/ekf_core.py compute_process_jacobian -->

```python
def compute_process_jacobian( state : EkfState, accel_corrected : np.ndarray, gyro_corrected : np.ndarray, dt : float ) -> np.ndarray:
    """
    Linearize the discrete IMU propagation with respect to the error state.

    Parameters
    ----------
    state : EkfState
        State before propagation.
    accel_corrected : array_like, shape (3,)
        a_hat = a_meas - b_a, body frame.
    gyro_corrected : array_like, shape (3,)
        w_hat = w_meas - b_g, body frame.
    dt : float
        Time step, s.

    Returns
    -------
    ndarray, shape (27, 27)
        F.
    """


    # pseudo-code:
    # dp' = dp + dv dt - 1/2 R [a_hat]x dtheta dt^2 - 1/2 R db_a dt^2
    # dv' = dv - R [a_hat]x dtheta dt - R db_a dt
    # dtheta' = Exp(w_hat dt)^T dtheta - db_g dt
    # dd', db' unchanged


    rot        = state.rotation
    rot_a_skew = rot @ compute_skew( accel_corrected )


    jac                   = np.eye( ERROR_DIM )
    jac[ IDX_P, IDX_V ]   = np.eye( 3 ) * dt
    jac[ IDX_P, IDX_TH ]  = -0.5 * rot_a_skew * dt**2
    jac[ IDX_P, IDX_BA ]  = -0.5 * rot * dt**2
    jac[ IDX_V, IDX_TH ]  = -rot_a_skew * dt
    jac[ IDX_V, IDX_BA ]  = -rot * dt
    jac[ IDX_TH, IDX_TH ] = compute_so3_exp( gyro_corrected * dt ).T
    jac[ IDX_TH, IDX_BG ] = -np.eye( 3 ) * dt


    return jac
```

The rotation error is on the right, $\mathbf R = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)$; $\mathbf F$ is neither $\mathbf I + \mathbf A\Delta t$ nor $\exp(\mathbf A\Delta t)$, and $\mathbf F_{\theta b_g}$ omits the right Jacobian of $\mathrm{Exp}$.

## 12. Build the process-noise covariance

**Analytical (continuous).** White-noise spectral density per error block, with the foot block chosen by contact:

$$
\sigma_{d_i} = \begin{cases} \sigma_{st} & c_i = 1 \\ \sigma_{sw} & c_i = 0 \end{cases}
$$

$$
\mathbf Q_c = \mathrm{diag}\big(\sigma_{pw}^2\mathbf I_3,\ \sigma_a^2\mathbf I_3,\ \sigma_g^2\mathbf I_3,\ \sigma_{d_1}^2\mathbf I_3, \dots, \sigma_{d_4}^2\mathbf I_3,\ \sigma_{ba,w}^2\mathbf I_3,\ \sigma_{bg,w}^2\mathbf I_3\big)
$$

**Discrete (as computed, white noise integrated over one step, no noise-input matrix).**

$$
\mathbf Q = \mathbf Q_c\,\Delta t
$$

- Inputs: $c_i$, stance flags, (4,), bool, FL FR RL RR; $\Delta t$, s; $\sigma_{pw}$ (m/√s); $\sigma_a$ (m/s²/√Hz); $\sigma_g$ (rad/s/√Hz); $\sigma_{st}, \sigma_{sw}$ (m/√s); $\sigma_{ba,w}$ (m/s³/√Hz); $\sigma_{bg,w}$ (rad/s²/√Hz).
- Outputs: $\mathbf Q$, (27, 27), diagonal.

<!-- CODE state_estimation/ekf_core.py compute_process_noise -->

```python
def compute_process_noise( contact_flags : np.ndarray, dt : float, noise : EkfNoise ) -> np.ndarray:
    """
    Compute the discrete process-noise covariance Q.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        True for stance feet, order FL, FR, RL, RR.
    dt : float
        Time step, s.
    noise : EkfNoise
        Noise parameters.

    Returns
    -------
    ndarray, shape (27, 27)
        Q.
    """


    # pseudo-code:
    # Q = diag(sigma^2 dt); stance feet get a small sigma (zero foot velocity),
    # swing feet a huge one (free to move)


    variances           = np.zeros( ERROR_DIM )
    variances[ IDX_P ]  = noise.position_walk**2 * dt
    variances[ IDX_V ]  = noise.accel_noise**2 * dt
    variances[ IDX_TH ] = noise.gyro_noise**2 * dt
    for foot_index in range( NUM_FEET ):
        sigma = noise.foot_stance_walk if contact_flags[ foot_index ] else noise.foot_swing_walk
        variances[ get_foot_slice( foot_index ) ] = sigma**2 * dt
    variances[ IDX_BA ] = noise.accel_bias_walk**2 * dt
    variances[ IDX_BG ] = noise.gyro_bias_walk**2 * dt


    return np.diag( variances )
```

Dropping the noise-input matrix $\mathbf G$ is exact for the isotropic $\sigma_a$ and $\sigma_g$ because $\hat{\mathbf R}\,\mathbf I\,\hat{\mathbf R}^\top = \mathbf I$, and the large $\sigma_{sw}$ frees a swing foot from its old anchor, as in Bloesch et al.

## 13. Predict the error-state covariance

**Analytical (continuous).**

$$
\dot{\mathbf P} = \mathbf A\mathbf P + \mathbf P\mathbf A^\top + \mathbf Q_c
$$

**Discrete (as computed, one-step transition with $\mathbf F$ of [block 11](#11-linearize-the-imu-propagation) and $\mathbf Q$ of [block 12](#12-build-the-process-noise-covariance)).**

$$
\mathbf P^- = \mathbf F\mathbf P\mathbf F^\top + \mathbf Q
$$

$$
\mathbf P^- \leftarrow \tfrac12\big(\mathbf P^- + \mathbf P^{-\top}\big)
$$

- Inputs: $\mathbf P$, error-state covariance at step $k$, (27, 27); $\mathbf F$, (27, 27); $\mathbf Q$, (27, 27).
- Outputs: $\mathbf P^-$, predicted covariance, (27, 27), symmetric.

<!-- CODE state_estimation/ekf_core.py compute_predicted_covariance -->

```python
def compute_predicted_covariance( covariance : np.ndarray, jacobian : np.ndarray, process_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the predicted error-state covariance.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P at time k.
    jacobian : array_like, shape (27, 27)
        F.
    process_noise : array_like, shape (27, 27)
        Q.

    Returns
    -------
    ndarray, shape (27, 27)
        P' = F P F^T + Q, symmetrized.
    """


    # pseudo-code:
    # P' = F P F^T + Q ; P' = ( P' + P'^T ) / 2


    predicted = jacobian @ covariance @ jacobian.T + process_noise


    return 0.5 * ( predicted + predicted.T )
```

The symmetrization removes the floating-point asymmetry that would otherwise build up over thousands of IMU steps.

## 14. Propagate the state with one IMU sample

**Analytical (continuous).**

$$
\dot{\mathbf p} = \mathbf v
$$

$$
\dot{\mathbf v} = \mathbf R(\tilde{\mathbf a} - \mathbf b_a) + \mathbf g
$$

$$
\dot{\mathbf R} = \mathbf R\,[\tilde{\boldsymbol\omega} - \mathbf b_g]_\times
$$

$$
\dot{\mathbf d}_i = \dot{\mathbf b}_a = \dot{\mathbf b}_g = \mathbf 0
$$

**Discrete (as computed, zero-order hold of the bias-corrected sample over $\Delta t$, exponential map for the rotation).**

$$
\hat{\mathbf a} = \tilde{\mathbf a} - \hat{\mathbf b}_a
$$

$$
\hat{\boldsymbol\omega} = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g
$$

$$
\mathbf g = (0,\ 0,\ -g)
$$

$$
\mathbf a_W = \hat{\mathbf R}\,\hat{\mathbf a} + \mathbf g
$$

$$
\hat{\mathbf p}^- = \hat{\mathbf p} + \hat{\mathbf v}\Delta t + \tfrac12\mathbf a_W\Delta t^2
$$

$$
\hat{\mathbf v}^- = \hat{\mathbf v} + \mathbf a_W\Delta t
$$

$$
\hat{\mathbf R}^- = \hat{\mathbf R}\,\mathrm{Exp}(\hat{\boldsymbol\omega}\Delta t)
$$

$$
\mathbf P^- = \mathbf F\mathbf P\mathbf F^\top + \mathbf Q
$$

- Inputs: the state at step $k$ ($\hat{\mathbf p}$ m, $\hat{\mathbf v}$ m/s, both $W$; $\hat{\mathbf R}$; biases; $\mathbf P$); $\tilde{\mathbf a}$, specific force, (3,), m/s², $B$; $\tilde{\boldsymbol\omega}$, angular rate, (3,), rad/s, $B$; $c_i$, (4,), bool; $\Delta t$, s; $g$, gravity magnitude, m/s², argument `gravity` (default `GRAVITY` = 9.81; the node passes its `gravity` parameter).
- Outputs: the predicted state: $\hat{\mathbf p}^-$, $\hat{\mathbf v}^-$, $\hat{\mathbf R}^-$, $\mathbf P^-$; feet and biases unchanged.

<!-- CODE state_estimation/ekf_core.py apply_imu_prediction -->

```python
def apply_imu_prediction( state          : EkfState,
                          accel_measured : np.ndarray,
                          gyro_measured  : np.ndarray,
                          contact_flags  : np.ndarray,
                          dt             : float,
                          noise          : EkfNoise,
                          gravity        : float = GRAVITY ) -> EkfState:
    """
    Apply the IMU motion model: propagate the state with one IMU sample.

    Parameters
    ----------
    state : EkfState
        State at time k.
    accel_measured : array_like, shape (3,)
        Accelerometer specific force, body frame.
    gyro_measured : array_like, shape (3,)
        Gyroscope angular rate, body frame.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet.
    dt : float
        Time step, s.
    noise : EkfNoise
        Noise parameters.
    gravity : float
        Gravity magnitude |g|, m/s^2; g = ( 0, 0, -|g| ) in the world frame (z up).

    Returns
    -------
    EkfState
        Predicted state at time k+1.
    """


    # pseudo-code:
    # g = ( 0, 0, -|g| ) ; a_hat = a_m - b_a ; w_hat = w_m - b_g ; a_world = R a_hat + g
    # p' = p + v dt + 1/2 a_world dt^2 ; v' = v + a_world dt ; R' = R Exp(w_hat dt)
    # P' = F P F^T + Q


    accel_corrected = accel_measured - state.accel_bias
    gyro_corrected  = gyro_measured - state.gyro_bias
    accel_world     = state.rotation @ accel_corrected + np.array( [ 0.0, 0.0, -gravity ] )


    jac           = compute_process_jacobian( state, accel_corrected, gyro_corrected, dt )
    process_noise = compute_process_noise( contact_flags, dt, noise )
    covariance    = compute_predicted_covariance( state.covariance, jac, process_noise )


    return replace( state,
                    position   = state.position + state.velocity * dt + 0.5 * accel_world * dt**2,
                    velocity   = state.velocity + accel_world * dt,
                    rotation   = state.rotation @ compute_so3_exp( gyro_corrected * dt ),
                    covariance = covariance )
```

$\mathbf F$ and $\mathbf Q$ come from [block 11](#11-linearize-the-imu-propagation) and [block 12](#12-build-the-process-noise-covariance) at the pre-propagation state, and $\hat{\mathbf R}^-$ is not re-orthonormalized until the next injection ([block 22](#22-inject-the-error-state-correction)).

## 15. Roll the stance-foot positions for one step

$$
\hat{\mathbf d}_i^+ = \hat{\mathbf d}_i + c_i\,\hat{\mathbf R}\,\mathbf v_{c,i}\,\Delta t
$$

- Inputs: $\hat{\mathbf d}_i$, foot positions, (4, 3), m, $W$; $\hat{\mathbf R}$, (3, 3); $\mathbf v_{c,i}$, pure-rolling foot-sphere centre velocities, (4, 3), m/s, $B$ axes; $c_i \in \{0, 1\}$, (4,); $\Delta t$, s.
- Outputs: $\hat{\mathbf d}_i^+$, (4, 3), m, $W$; swing feet unchanged.

<!-- CODE state_estimation/ekf_core.py compute_rolled_foot_positions -->

```python
def compute_rolled_foot_positions( foot_positions              : np.ndarray,
                                   rotation                    : np.ndarray,
                                   foot_center_velocities_body : np.ndarray,
                                   contact_flags               : np.ndarray,
                                   dt                          : float ) -> np.ndarray:
    """
    Compute the stance-foot positions after the foot spheres roll for one step.

    Parameters
    ----------
    foot_positions : array_like, shape (4, 3)
        d, foot positions in the world frame, m.
    rotation : array_like, shape (3, 3)
        R = R_world_base.
    foot_center_velocities_body : array_like, shape (4, 3)
        v_c, rolling foot-sphere centre velocities, base axes, m/s.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet; swing feet are left unchanged.
    dt : float
        Time step, s.

    Returns
    -------
    ndarray, shape (4, 3)
        d_i + R v_c,i dt for stance feet, d_i for swing feet.
    """


    # pseudo-code:
    # d_i' = d_i + R v_c,i dt   if foot i is in stance
    # d_i' = d_i                otherwise


    return foot_positions + np.where( contact_flags[ :, None ], ( foot_center_velocities_body @ rotation.T ) * dt, 0.0 )
```

$\mathbf v_{c,i} = \boldsymbol\omega_{f,i} \times (r\,\hat{\mathbf R}^\top\mathbf e_z)$ comes from [rolling_contact.md](rolling_contact.md).

## 16. Apply the rolling-foot motion to the state

$$
\hat{\mathbf d}_i \leftarrow \hat{\mathbf d}_i + c_i\,\hat{\mathbf R}\,\mathbf v_{c,i}\,\Delta t
$$

$$
\mathbf P \leftarrow \mathbf P
$$

- Inputs: the current state; $\mathbf v_{c,i}$, (4, 3), m/s, $B$ axes; $c_i$, (4,), bool; $\Delta t$, s.
- Outputs: the state with the stance feet moved as in [block 15](#15-roll-the-stance-foot-positions-for-one-step); everything else, $\mathbf P$ included, unchanged.

<!-- CODE state_estimation/ekf_core.py apply_rolling_foot_motion -->

```python
def apply_rolling_foot_motion( state                       : EkfState,
                               foot_center_velocities_body : np.ndarray,
                               contact_flags               : np.ndarray,
                               dt                          : float ) -> EkfState:
    """
    Apply the rolling-foot motion to the nominal stance-foot positions.

    The filter models a stance foot as fixed in the world, but the point the
    kinematics measure is the centre of the foot sphere, which moves when the
    sphere rolls. Moving the nominal foot positions by the pure-rolling
    velocity before each step removes the resulting distance under-read. Only
    the nominal state changes; the covariance and Jacobians do not.

    Parameters
    ----------
    state : EkfState
        Current state.
    foot_center_velocities_body : array_like, shape (4, 3)
        v_c, rolling foot-sphere centre velocities, base axes, m/s.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet.
    dt : float
        Time step, s.

    Returns
    -------
    EkfState
        State with the stance feet moved by R v_c dt.
    """


    # pseudo-code:
    # d' = compute_rolled_foot_positions( d, R, v_c, contact, dt )


    foot_positions = compute_rolled_foot_positions( state.foot_positions, state.rotation, foot_center_velocities_body, contact_flags, dt )


    return replace( state, foot_positions = foot_positions )
```

The covariance prediction does not model this motion; [overview.md](../docs/overview.md) lists adding it to $\mathbf F$ as a possible fix for the occasional yaw degradation.

## 17. Predict the foot positions in the base frame

$$
\hat{\mathbf s}_i = \hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p})
$$

- Inputs: $\hat{\mathbf p}$, (3,), m, $W$; $\hat{\mathbf R}$, (3, 3); $\hat{\mathbf d}_i$, (4, 3), m, $W$.
- Outputs: $\hat{\mathbf s}_i$, predicted FK measurement, (4, 3), m, $B$, rows FL FR RL RR.

<!-- CODE state_estimation/ekf_core.py compute_predicted_foot_positions_body -->

```python
def compute_predicted_foot_positions_body( state : EkfState ) -> np.ndarray:
    """
    Predict the forward-kinematics measurement from the state.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (4, 3)
        s_hat_i = R^T (d_i - p) for each foot.
    """


    # pseudo-code:
    # s_hat_i = R^T ( d_i - p )


    return ( state.foot_positions - state.position ) @ state.rotation
```

This is the measurement model of Bloesch et al.: each foot seen from the base.

## 18. Linearize the foot-position measurement

Inserting $\mathbf R = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)$, $\mathbf p = \hat{\mathbf p} + \delta\mathbf p$, $\mathbf d_i = \hat{\mathbf d}_i + \delta\mathbf d_i$ and keeping first-order terms:

$$
\mathbf R^\top(\mathbf d_i - \mathbf p) \approx \hat{\mathbf s}_i - \hat{\mathbf R}^\top\delta\mathbf p + [\hat{\mathbf s}_i]_\times\delta\boldsymbol\theta + \hat{\mathbf R}^\top\delta\mathbf d_i
$$

$$
\mathbf H_i = \begin{bmatrix} -\hat{\mathbf R}^\top & \mathbf 0 & [\hat{\mathbf s}_i]_\times & \cdots & \hat{\mathbf R}^\top\ (\text{columns } \mathcal I_i) & \cdots & \mathbf 0 & \mathbf 0 \end{bmatrix}
$$

$$
\mathbf H = \begin{bmatrix} \mathbf H_1^\top & \mathbf H_2^\top & \mathbf H_3^\top & \mathbf H_4^\top \end{bmatrix}^\top
$$

- Inputs: $\hat{\mathbf p}$, $\hat{\mathbf R}$, $\hat{\mathbf d}_i$ of the current state; $\hat{\mathbf s}_i$ from [block 17](#17-predict-the-foot-positions-in-the-base-frame).
- Outputs: $\mathbf H$, (12, 27), zero in the velocity, other-feet and bias columns.

<!-- CODE state_estimation/ekf_core.py compute_measurement_jacobian -->

```python
def compute_measurement_jacobian( state : EkfState ) -> np.ndarray:
    """
    Linearize the foot-position measurement with respect to the error state.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (12, 27)
        H.
    """


    # pseudo-code:
    # s_i = R^T (d_i - p), R = R_hat Exp(dtheta)
    # ds_i = -R^T dp + [s_hat_i]x dtheta + R^T dd_i


    rot_t     = state.rotation.T
    predicted = compute_predicted_foot_positions_body( state )


    jac = np.zeros( ( 3 * NUM_FEET, ERROR_DIM ) )
    for foot_index in range( NUM_FEET ):
        rows                                      = slice( 3 * foot_index, 3 * foot_index + 3 )
        jac[ rows, IDX_P ]                        = -rot_t
        jac[ rows, IDX_TH ]                       = compute_skew( predicted[ foot_index ] )
        jac[ rows, get_foot_slice( foot_index ) ] = rot_t


    return jac
```

The $[\hat{\mathbf s}_i]_\times$ term follows from $\mathrm{Exp}(-\delta\boldsymbol\theta) \approx \mathbf I - [\delta\boldsymbol\theta]_\times$ and $-[\delta\boldsymbol\theta]_\times\hat{\mathbf s}_i = [\hat{\mathbf s}_i]_\times\delta\boldsymbol\theta$.

## 19. Compute the foot-position residual

$$
\mathbf r = \begin{bmatrix} \mathbf s_1 - \hat{\mathbf s}_1 \\ \mathbf s_2 - \hat{\mathbf s}_2 \\ \mathbf s_3 - \hat{\mathbf s}_3 \\ \mathbf s_4 - \hat{\mathbf s}_4 \end{bmatrix}
$$

- Inputs: $\mathbf s_i$, FK foot positions, (4, 3), m, $B$; $\hat{\mathbf s}_i$ from [block 17](#17-predict-the-foot-positions-in-the-base-frame).
- Outputs: $\mathbf r$, (12,), m, stacked FL FR RL RR.

<!-- CODE state_estimation/ekf_core.py compute_kinematics_residual -->

```python
def compute_kinematics_residual( state : EkfState, foot_positions_body_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the stacked foot-position residual.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.

    Returns
    -------
    ndarray, shape (12,)
        r = s_meas - s_hat, stacked FL, FR, RL, RR.
    """


    # pseudo-code:
    # r = vec( s_meas - s_hat )


    return ( foot_positions_body_measured - compute_predicted_foot_positions_body( state ) ).reshape( -1 )
```

All four feet are used every step; a swing foot's large process noise makes its residual move $\hat{\mathbf d}_i$ rather than the base.

## 20. Compute the Kalman gain

$$
\mathbf S = \mathbf H\mathbf P\mathbf H^\top + \mathbf N
$$

$$
\mathbf K = \mathbf P\mathbf H^\top\mathbf S^{-1}
$$

- Inputs: $\mathbf P$, predicted covariance, (27, 27); $\mathbf H$, (m, 27); $\mathbf N$, measurement noise covariance, (m, m).
- Outputs: $\mathbf K$, (27, m).

<!-- CODE state_estimation/ekf_core.py compute_kalman_gain -->

```python
def compute_kalman_gain( covariance : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the Kalman gain.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        Predicted covariance P.
    jacobian : array_like, shape (12, 27)
        Measurement Jacobian H.
    measurement_noise : array_like, shape (12, 12)
        N.

    Returns
    -------
    ndarray, shape (27, 12)
        K.
    """


    # pseudo-code:
    # S = H P H^T + N
    # K = P H^T inverse(S)
    #
    # robust alternative: K = solve( S, H P ).T  (S and P symmetric)


    innovation_cov = jacobian @ covariance @ jacobian.T + measurement_noise


    return covariance @ jacobian.T @ np.linalg.inv( innovation_cov )
```

The code forms $\mathbf S^{-1}$ explicitly; the pseudo-code names $\mathbf K = \mathrm{solve}(\mathbf S, \mathbf H\mathbf P)^\top$ as the better-conditioned alternative.

## 21. Update the covariance in Joseph form

$$
\mathbf P^+ = (\mathbf I - \mathbf K\mathbf H)\,\mathbf P\,(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf N\mathbf K^\top
$$

- Inputs: $\mathbf P$, (27, 27); $\mathbf K$, (27, m); $\mathbf H$, (m, 27); $\mathbf N$, (m, m).
- Outputs: $\mathbf P^+$, updated covariance, (27, 27).

<!-- CODE state_estimation/ekf_core.py compute_joseph_covariance -->

```python
def compute_joseph_covariance( covariance : np.ndarray, gain : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the updated covariance in Joseph form.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        Predicted covariance P.
    gain : array_like, shape (27, 12)
        K.
    jacobian : array_like, shape (12, 27)
        H.
    measurement_noise : array_like, shape (12, 12)
        N.

    Returns
    -------
    ndarray, shape (27, 27)
        Updated covariance.
    """


    # pseudo-code:
    # P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)


    i_kh = np.eye( ERROR_DIM ) - gain @ jacobian


    return i_kh @ covariance @ i_kh.T + gain @ measurement_noise @ gain.T
```

Unlike $(\mathbf I - \mathbf K\mathbf H)\mathbf P$, the Joseph form stays symmetric positive semidefinite for any gain.

## 22. Inject the error-state correction

$$
\hat{\mathbf p}^+ = \hat{\mathbf p} + \delta\mathbf p
$$

$$
\hat{\mathbf v}^+ = \hat{\mathbf v} + \delta\mathbf v
$$

$$
\hat{\mathbf R}^+ = \mathrm{orth}\big(\hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)\big)
$$

$$
\hat{\mathbf d}_i^+ = \hat{\mathbf d}_i + \delta\mathbf d_i
$$

$$
\hat{\mathbf b}_a^+ = \hat{\mathbf b}_a + \delta\mathbf b_a
$$

$$
\hat{\mathbf b}_g^+ = \hat{\mathbf b}_g + \delta\mathbf b_g
$$

$$
\mathbf P^+ = \tfrac12\big(\mathbf P + \mathbf P^\top\big)
$$

- Inputs: the state before injection; $\delta\mathbf x$, (27,), in the order of [block 8](#8-index-one-foots-error-state-slice) (m, m/s, rad, m, m/s², rad/s); $\mathbf P$, updated covariance, (27, 27).
- Outputs: the corrected state, with $\mathbf P^+$ stored symmetric.

<!-- CODE state_estimation/ekf_core.py update_state_with_error -->

```python
def update_state_with_error( state : EkfState, error : np.ndarray, covariance : np.ndarray ) -> EkfState:
    """
    Inject an estimated error-state correction into the nominal state.

    Parameters
    ----------
    state : EkfState
        State before injection.
    error : array_like, shape (27,)
        dx.
    covariance : array_like, shape (27, 27)
        Updated covariance.

    Returns
    -------
    EkfState
        Corrected state.
    """


    # pseudo-code:
    # p += dp ; v += dv ; R = R Exp(dtheta) ; d += dd ; b += db


    return replace( state,
                    position       = state.position + error[ IDX_P ],
                    velocity       = state.velocity + error[ IDX_V ],
                    rotation       = compute_orthonormalized_rotation( state.rotation @ compute_so3_exp( error[ IDX_TH ] ) ),
                    foot_positions = state.foot_positions + error[ IDX_D ].reshape( NUM_FEET, 3 ),
                    accel_bias     = state.accel_bias + error[ IDX_BA ],
                    gyro_bias      = state.gyro_bias + error[ IDX_BG ],
                    covariance     = 0.5 * ( covariance + covariance.T ) )
```

No reset Jacobian is applied ($\mathbf G = \mathbf I$ instead of $\mathbf P^+ = \mathbf G\mathbf P\mathbf G^\top$ with $\mathbf G_{\theta\theta} = \mathbf I - \tfrac12[\delta\boldsymbol\theta]_\times$), the usual first-order approximation (Solà 2017).

## 23. Correct the state with the leg kinematics

With $\mathbf r$ from [block 19](#19-compute-the-foot-position-residual), $\mathbf H$ from [block 18](#18-linearize-the-foot-position-measurement), and $\boxplus$ the injection of [block 22](#22-inject-the-error-state-correction):

$$
\mathbf N = \sigma_{kin}^2\mathbf I_{12}
$$

$$
\mathbf K = \mathbf P^-\mathbf H^\top\big(\mathbf H\mathbf P^-\mathbf H^\top + \mathbf N\big)^{-1}
$$

$$
\delta\hat{\mathbf x} = \mathbf K\,\mathbf r
$$

$$
\mathbf P^+ = (\mathbf I - \mathbf K\mathbf H)\,\mathbf P^-(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf N\mathbf K^\top
$$

$$
\hat{\mathbf x}^+ = \hat{\mathbf x}^- \boxplus \delta\hat{\mathbf x}
$$

- Inputs: $\hat{\mathbf x}^-$, predicted state with $\mathbf P^-$; $\mathbf s_i$, FK foot positions, (4, 3), m, $B$; $\sigma_{kin}$, FK noise, m.
- Outputs: $\hat{\mathbf x}^+$, corrected state with $\mathbf P^+$.

<!-- CODE state_estimation/ekf_core.py update_state_with_kinematics -->

```python
def update_state_with_kinematics( state : EkfState, foot_positions_body_measured : np.ndarray, noise : EkfNoise ) -> EkfState:
    """
    Correct the state with forward-kinematics foot positions (measurement update).

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.
    noise : EkfNoise
        Noise parameters.

    Returns
    -------
    EkfState
        Corrected state.
    """


    # pseudo-code:
    # r = s_meas - s_hat ; S = H P H^T + N ; K = P H^T S^-1 ; dx = K r
    # P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)


    residual   = compute_kinematics_residual( state, foot_positions_body_measured )
    jac        = compute_measurement_jacobian( state )
    meas_noise = np.eye( 3 * NUM_FEET ) * noise.kinematics_noise**2


    gain       = compute_kalman_gain( state.covariance, jac, meas_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jac, meas_noise )


    return update_state_with_error( state, error, covariance )
```

The algebra is that of [block 28](#28-correct-the-state-with-one-measurement), written out with the kinematics residual and Jacobian.

## 24. Compute the tilt residual

$$
\mathbf r_{\mathrm{tilt}} = \mathbf R_m^\top\mathbf e_z - \hat{\mathbf R}^\top\mathbf e_z
$$

- Inputs: $\hat{\mathbf R}$, (3, 3); $\mathbf R_m = \mathbf R_{WB}$ from the IMU orientation output, (3, 3); $\mathbf e_z = (0, 0, 1)$.
- Outputs: $\mathbf r_{\mathrm{tilt}}$, (3,), dimensionless (difference of unit vectors in $B$).

<!-- CODE state_estimation/ekf_core.py compute_tilt_residual -->

```python
def compute_tilt_residual( state : EkfState, rotation_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the tilt residual: the measured minus the predicted world up direction in the base frame.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    rotation_measured : array_like, shape (3, 3)
        R_m = R_world_base from the IMU's orientation output.

    Returns
    -------
    ndarray, shape (3,)
        r = R_m^T e_z - R_hat^T e_z. It does not depend on either heading.
    """


    # pseudo-code:
    # r = R_m^T e_z - R_hat^T e_z


    return rotation_measured.T @ WORLD_UP - state.rotation.T @ WORLD_UP
```

A rotation of either matrix about the world $z$ axis leaves $\mathbf R^\top\mathbf e_z$ unchanged, so the residual carries roll and pitch only.

## 25. Linearize the tilt measurement

$$
\hat{\mathbf u} = \hat{\mathbf R}^\top\mathbf e_z
$$

$$
\mathbf R^\top\mathbf e_z = \mathrm{Exp}(-\delta\boldsymbol\theta)\,\hat{\mathbf u} \approx \hat{\mathbf u} + [\hat{\mathbf u}]_\times\delta\boldsymbol\theta
$$

$$
\mathbf H = \begin{bmatrix} \mathbf 0_{3\times6} & [\hat{\mathbf u}]_\times & \mathbf 0_{3\times18} \end{bmatrix}
$$

- Inputs: $\hat{\mathbf R}$, (3, 3).
- Outputs: $\mathbf H$, (3, 27), rank 2.

<!-- CODE state_estimation/ekf_core.py compute_tilt_jacobian -->

```python
def compute_tilt_jacobian( state : EkfState ) -> np.ndarray:
    """
    Linearize the tilt measurement with respect to the error state.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (3, 27)
        H, nonzero only in the rotation-error columns: [u]x with u = R_hat^T e_z.
    """


    # pseudo-code:
    # u = R^T e_z, R = R_hat Exp(dtheta):  u ~ Exp(-dtheta) u_hat ~ u_hat + [u_hat]x dtheta
    # H_theta = [u_hat]x  (rank 2: a rotation about u, the heading, is not observed)


    jac              = np.zeros( ( 3, ERROR_DIM ) )
    jac[ :, IDX_TH ] = compute_skew( state.rotation.T @ WORLD_UP )


    return jac
```

The null space of $[\hat{\mathbf u}]_\times$ is $\hat{\mathbf u}$ itself, a rotation about the world vertical, so heading stays unobserved by this update.

## 26. Compute the full orientation residual

$$
\mathbf r_{\mathrm{ori}} = \mathrm{Log}\big(\hat{\mathbf R}^\top\mathbf R_m\big)
$$

- Inputs: $\hat{\mathbf R}$, (3, 3); $\mathbf R_m = \mathbf R_{WB}$ from the IMU orientation output, (3, 3).
- Outputs: $\mathbf r_{\mathrm{ori}}$, (3,), rad, in $B$ axes.

<!-- CODE state_estimation/ekf_core.py compute_orientation_residual -->

```python
def compute_orientation_residual( state : EkfState, rotation_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the full orientation residual in the right (base-frame) error convention.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    rotation_measured : array_like, shape (3, 3)
        R_m = R_world_base from the IMU's orientation output.

    Returns
    -------
    ndarray, shape (3,)
        r = Log( R_hat^T R_m ).
    """


    # pseudo-code:
    # R_m = R_hat Exp(dtheta)  =>  r = Log( R_hat^T R_m )


    return compute_so3_log( state.rotation.T @ rotation_measured )
```

With $\mathbf R_m = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)$ the residual is $\delta\boldsymbol\theta$ itself, which gives the Jacobian of [block 27](#27-build-the-full-orientation-jacobian).

## 27. Build the full orientation Jacobian

$$
\mathbf H = \begin{bmatrix} \mathbf 0_{3\times6} & \mathbf I_3 & \mathbf 0_{3\times18} \end{bmatrix}
$$

- Inputs: none.
- Outputs: $\mathbf H$, (3, 27).

<!-- CODE state_estimation/ekf_core.py compute_orientation_jacobian -->

```python
def compute_orientation_jacobian() -> np.ndarray:
    """
    Get the Jacobian of the full orientation measurement with respect to the error state.

    Returns
    -------
    ndarray, shape (3, 27)
        H = [ 0  0  I  0 ... ] (identity in the rotation-error columns).
    """


    # pseudo-code:
    # r = dtheta  =>  H_theta = I


    jac              = np.zeros( ( 3, ERROR_DIM ) )
    jac[ :, IDX_TH ] = np.eye( 3 )


    return jac
```

It uses $\mathbf H_\theta = \mathbf I_3$ without the right-Jacobian correction $\mathbf J_r^{-1}(\mathbf r_{\mathrm{ori}})$, which is accurate while the residual of [block 26](#26-compute-the-full-orientation-residual) is small.

## 28. Correct the state with one measurement

$$
\mathbf K = \mathbf P\mathbf H^\top\big(\mathbf H\mathbf P\mathbf H^\top + \mathbf N\big)^{-1}
$$

$$
\delta\hat{\mathbf x} = \mathbf K\,\mathbf r
$$

$$
\mathbf P^+ = (\mathbf I - \mathbf K\mathbf H)\,\mathbf P\,(\mathbf I - \mathbf K\mathbf H)^\top + \mathbf K\mathbf N\mathbf K^\top
$$

$$
\hat{\mathbf x}^+ = \hat{\mathbf x} \boxplus \delta\hat{\mathbf x}
$$

- Inputs: $\hat{\mathbf x}$, predicted state with $\mathbf P$, (27, 27); $\mathbf r = \mathbf z - h(\hat{\mathbf x})$, (m,); $\mathbf H$, (m, 27); $\mathbf N$, (m, m).
- Outputs: $\hat{\mathbf x}^+$, corrected state with $\mathbf P^+$.

<!-- CODE state_estimation/ekf_core.py update_state_with_measurement -->

```python
def update_state_with_measurement( state : EkfState, residual : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> EkfState:
    """
    Correct the state with one linearized measurement (generic EKF update, Joseph form).

    Parameters
    ----------
    state : EkfState
        Predicted state.
    residual : array_like, shape (m,)
        r = z - h( x_hat ).
    jacobian : array_like, shape (m, 27)
        H.
    measurement_noise : array_like, shape (m, m)
        N.

    Returns
    -------
    EkfState
        Corrected state.
    """


    # pseudo-code:
    # K = P H^T ( H P H^T + N )^-1 ; dx = K r ; P = (I - K H) P (I - K H)^T + K N K^T ; inject dx


    gain       = compute_kalman_gain( state.covariance, jacobian, measurement_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jacobian, measurement_noise )


    return update_state_with_error( state, error, covariance )
```

It composes [block 20](#20-compute-the-kalman-gain), [block 21](#21-update-the-covariance-in-joseph-form) and [block 22](#22-inject-the-error-state-correction), and serves the orientation updates of [block 29](#29-correct-the-state-with-the-imu-orientation).

## 29. Correct the state with the IMU orientation

$$
\mathbf N = \sigma_{ori}^2\mathbf I_3
$$

For `FILTER`:

$$
\hat{\mathbf x}^+ = \hat{\mathbf x}
$$

For `IMU_TILT`, with $\mathbf r_{\mathrm{tilt}}$ of [block 24](#24-compute-the-tilt-residual) and $\mathbf H$ of [block 25](#25-linearize-the-tilt-measurement), and for `IMU_FULL`, with $\mathbf r_{\mathrm{ori}}$ of [block 26](#26-compute-the-full-orientation-residual) and $\mathbf H$ of [block 27](#27-build-the-full-orientation-jacobian):

$$
\hat{\mathbf x}^+ = \mathrm{update}(\hat{\mathbf x},\ \mathbf r,\ \mathbf H,\ \mathbf N)
$$

- Inputs: $\hat{\mathbf x}$, current state; $\mathbf R_m = \mathbf R_{WB}$ from the IMU, (3, 3); the source (`FILTER`, `IMU_TILT`, `IMU_FULL`); $\sigma_{ori}$, rad per axis.
- Outputs: $\hat{\mathbf x}^+$, corrected state (unchanged for `FILTER`).

<!-- CODE state_estimation/ekf_core.py update_state_with_imu_orientation -->

```python
def update_state_with_imu_orientation( state             : EkfState,
                                       rotation_measured : np.ndarray,
                                       source            : OrientationSource,
                                       noise             : EkfNoise ) -> EkfState:
    """
    Correct the state with the IMU's orientation output, as chosen by `source`.

    The IMU orientation is folded in as a measurement with standard deviation
    ``noise.orientation_noise`` per axis, not copied into the state, so the
    covariance (and through it the velocity, position and gyro-bias
    estimates, which are correlated with the attitude) stays consistent.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    rotation_measured : array_like, shape (3, 3)
        R_m = R_world_base from the IMU (world frame = the filter's world at start-up).
    source : OrientationSource
        FILTER: no update. IMU_TILT: roll and pitch only. IMU_FULL: the full orientation.
    noise : EkfNoise
        Supplies orientation_noise.

    Returns
    -------
    EkfState
        Corrected state (unchanged for FILTER).
    """


    # pseudo-code:
    # FILTER:   x
    # IMU_TILT: r = R_m^T e_z - R_hat^T e_z,  H_theta = [R_hat^T e_z]x
    # IMU_FULL: r = Log( R_hat^T R_m ),       H_theta = I
    # x = update_state_with_measurement( x, r, H, sigma^2 I )


    meas_noise = np.eye( 3 ) * noise.orientation_noise**2
    match source:
        case OrientationSource.FILTER:
            return state
        case OrientationSource.IMU_TILT:
            return update_state_with_measurement( state, compute_tilt_residual( state, rotation_measured ), compute_tilt_jacobian( state ), meas_noise )
        case OrientationSource.IMU_FULL:
            return update_state_with_measurement( state, compute_orientation_residual( state, rotation_measured ), compute_orientation_jacobian(), meas_noise )
```

`IMU_FULL` assumes the IMU's heading reference is the filter's world, which holds because [block 9](#9-build-the-initial-state) initializes from the IMU.

## 30. Run one predict-correct cycle

$$
\hat{\mathbf x}^- = \mathrm{predict}(\hat{\mathbf x}_k,\ \tilde{\mathbf a},\ \tilde{\boldsymbol\omega},\ \mathbf c,\ \Delta t,\ g)
$$

$$
\hat{\mathbf x}' = \mathrm{correct}_{\mathrm{kin}}(\hat{\mathbf x}^-,\ \mathbf s)
$$

$$
\hat{\mathbf x}_{k+1} = \mathrm{correct}_{\mathrm{ori}}(\hat{\mathbf x}',\ \mathbf R_m)
$$

The last step runs only when the source is not `FILTER` and $\mathbf R_m$ is given; otherwise $\hat{\mathbf x}_{k+1} = \hat{\mathbf x}'$.

- Inputs: $\hat{\mathbf x}_k$; $\tilde{\mathbf a}$ (m/s²) and $\tilde{\boldsymbol\omega}$ (rad/s), (3,), $B$; $\mathbf s_i$, (4, 3), m, $B$; $\mathbf c$, (4,), bool; $\Delta t$, s; the noise parameters; $\mathbf R_m$, (3, 3), optional; the orientation source; $g$ (m/s²), gravity magnitude, default `GRAVITY`.
- Outputs: $\hat{\mathbf x}_{k+1}$, the state at step $k+1$.

<!-- CODE state_estimation/ekf_core.py update_state_estimate -->

```python
def update_state_estimate( state                        : EkfState,
                           accel_measured               : np.ndarray,
                           gyro_measured                : np.ndarray,
                           foot_positions_body_measured : np.ndarray,
                           contact_flags                : np.ndarray,
                           dt                           : float,
                           noise                        : EkfNoise,
                           rotation_measured            : np.ndarray | None = None,
                           orientation_source           : OrientationSource = OrientationSource.FILTER,
                           gravity                      : float             = GRAVITY ) -> EkfState:
    """
    Fold one IMU sample and one kinematics measurement into the state (one predict-correct cycle).

    Parameters
    ----------
    state : EkfState
        State at time k.
    accel_measured, gyro_measured : array_like, shape (3,)
        IMU sample, body frame.
    foot_positions_body_measured : array_like, shape (4, 3)
        Forward-kinematics foot positions, base frame.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet.
    dt : float
        Time step, s.
    noise : EkfNoise
        Noise parameters.
    rotation_measured : array_like, shape (3, 3), optional
        R_m from the IMU's orientation output; used unless orientation_source is FILTER.
    orientation_source : OrientationSource
        FILTER (default: the IMU orientation is not used here), IMU_TILT or IMU_FULL.
    gravity : float
        Gravity magnitude |g|, m/s^2, passed to the prediction.

    Returns
    -------
    EkfState
        State at time k+1.
    """


    # pseudo-code:
    # x' = apply_imu_prediction( x, imu, |g| )
    # x  = update_state_with_kinematics( x', s_meas )
    # if orientation_source is not FILTER:  x = update_state_with_imu_orientation( x, R_m )


    predicted = apply_imu_prediction( state, accel_measured, gyro_measured, contact_flags, dt, noise, gravity )
    corrected = update_state_with_kinematics( predicted, foot_positions_body_measured, noise )
    if orientation_source == OrientationSource.FILTER or rotation_measured is None:
        return corrected


    return update_state_with_imu_orientation( corrected, rotation_measured, orientation_source, noise )
```

The steps are [block 14](#14-propagate-the-state-with-one-imu-sample), [block 23](#23-correct-the-state-with-the-leg-kinematics) and [block 29](#29-correct-the-state-with-the-imu-orientation); the rolling-foot shift of [block 16](#16-apply-the-rolling-foot-motion-to-the-state) is applied by the caller before this function.

## 31. Get the base-frame linear velocity

$$
{}^{B}\mathbf v = \hat{\mathbf R}^\top\hat{\mathbf v}
$$

- Inputs: $\hat{\mathbf R}$, (3, 3); $\hat{\mathbf v}$, (3,), m/s, $W$.
- Outputs: ${}^{B}\mathbf v$, (3,), m/s, $B$.

<!-- CODE state_estimation/ekf_core.py get_body_linear_velocity -->

```python
def get_body_linear_velocity( state : EkfState ) -> np.ndarray:
    """
    Get the base linear velocity in the base frame.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (3,)
        R^T v.
    """


    # pseudo-code:
    # v_b = R^T v


    return state.rotation.T @ state.velocity
```

It is the REP 105 linear twist of [odometry_output.md](odometry_output.md).

## 32. Get the bias-corrected angular velocity

$$
{}^{B}\boldsymbol\omega = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g
$$

- Inputs: $\tilde{\boldsymbol\omega}$, latest gyroscope sample, (3,), rad/s, $B$; $\hat{\mathbf b}_g$, (3,), rad/s.
- Outputs: ${}^{B}\boldsymbol\omega$, (3,), rad/s, $B$.

<!-- CODE state_estimation/ekf_core.py get_body_angular_velocity -->

```python
def get_body_angular_velocity( state : EkfState, gyro_measured : np.ndarray ) -> np.ndarray:
    """
    Get the bias-corrected angular velocity in the base frame.

    Parameters
    ----------
    state : EkfState
        Current state.
    gyro_measured : array_like, shape (3,)
        Gyroscope sample, body frame.

    Returns
    -------
    ndarray, shape (3,)
        w_m - b_g.
    """


    # pseudo-code:
    # w_b = w_m - b_g


    return gyro_measured - state.gyro_bias
```

It uses the raw latest sample, so the published angular velocity carries the gyroscope white noise (see [odometry_output.md](odometry_output.md), block 4).

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, "State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU", Robotics: Science and Systems VIII, Sydney, 2012, pp. 17-24, doi:10.15607/RSS.2012.VIII.003.
- J. Solà, "Quaternion kinematics for the error-state Kalman filter", arXiv:1711.02508, 2017.
- J. Solà, J. Deray and D. Atchuthan, "A micro Lie theory for state estimation in robotics", arXiv:1812.01537, 2018.
- S. W. Shepperd, "Quaternion from rotation matrix", Journal of Guidance and Control, 1(3), 1978, pp. 223-224.
- Go2 equation reference, 00_foundations/01_notation_and_frames.md and 00_foundations/04_estimation_basics.md (notation, Lie group maps, error-state EKF).
- Go2 equation reference, 03_state_estimation/01_inertial_prediction.md and 03_state_estimation/02_contact_and_kinematic_correction.md (target design).
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (this filter as coded, and its differences from the target design).
- [overview.md](../docs/overview.md), [REPORT.md](../REPORT.md) and [design.md](../state_estimation/design.md), the package overview, development report and design document.

## Notes

- [block 4](#4-map-a-rotation-matrix-to-its-rotation-vector) divides by $\sin\theta$ and loses the axis as $\theta \to \pi$; residuals stay small in normal use, but an `IMU_FULL` update after a heading disagreement near 180° would be inaccurate (the pseudo-code names the eigenvector alternative).
- Differences from the target design in the equation reference: error-state order $[\delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \delta\mathbf d, \delta\mathbf b_a, \delta\mathbf b_g]$; hand-derived $\mathbf F$ and diagonal $\mathbf Q$ without $\mathbf G$ plus a position walk; no reset Jacobian; all four feet measured every step; no slip gating; the rolling-foot shift is nominal only.
