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

<a id="compute-so3-exp-pseudocode"></a>

[contract:se-rotation-exp](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#contract:se-rotation-exp) · [`se_pred` / `rot`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-so3-exp) · [`state_estimation.ekf_core.compute_so3_exp()`](../state_estimation/ekf_core.py#L205) · Exact · estimator function.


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


    # Reference: contract:se-rotation-exp
    # Companion: ../pseudocode/ekf_core.md#compute-so3-exp-pseudocode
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

<a id="compute-so3-log-pseudocode"></a>

[contract:se-rotation-log](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#contract:se-rotation-log) · [`se_corr` / `oru`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-so3-log) · [`state_estimation.ekf_core.compute_so3_log()`](../state_estimation/ekf_core.py#L239) · Exact · estimator function.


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


    # Reference: contract:se-rotation-log
    # Companion: ../pseudocode/ekf_core.md#compute-so3-log-pseudocode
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

<a id="compute-rotation-from-quaternion-pseudocode"></a>

[contract:se-quaternion-to-rotation](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#contract:se-quaternion-to-rotation) · [`se_pred` / `init`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-rotation-from-quaternion) · [`state_estimation.ekf_core.compute_rotation_from_quaternion()`](../state_estimation/ekf_core.py#L300) · Exact · estimator function.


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


    # Reference: contract:se-quaternion-to-rotation
    # Companion: ../pseudocode/ekf_core.md#compute-rotation-from-quaternion-pseudocode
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

<a id="compute-quaternion-from-rotation-pseudocode"></a>

[contract:se-rotation-to-quaternion](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-rotation-to-quaternion) · [`se_fuse` / `conv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-quaternion-from-rotation) · [`state_estimation.ekf_core.compute_quaternion_from_rotation()`](../state_estimation/ekf_core.py#L331) · Exact · estimator function.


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


    # Reference: contract:se-rotation-to-quaternion
    # Companion: ../pseudocode/ekf_core.md#compute-quaternion-from-rotation-pseudocode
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

<a id="get-initial-state-pseudocode"></a>

[alg:se-get-initial-state](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-get-initial-state) · [`se_pred` / `init`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-initial-state) · [`state_estimation.ekf_core.get_initial_state()`](../state_estimation/ekf_core.py#L408) · Exact · custom estimator runtime.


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


    # Reference: alg:se-get-initial-state
    # Companion: ../pseudocode/ekf_core.md#get-initial-state-pseudocode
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

<a id="get-reinitialized-state-pseudocode"></a>

[alg:se-get-reinitialized-state](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-get-reinitialized-state) · [`se_corr` / `rein`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-reinitialized-state) · [`state_estimation.ekf_core.get_reinitialized_state()`](../state_estimation/ekf_core.py#L460) · Exact · custom estimator runtime.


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


    # Reference: alg:se-get-reinitialized-state
    # Companion: ../pseudocode/ekf_core.md#get-reinitialized-state-pseudocode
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

<a id="compute-process-jacobian-pseudocode"></a>

[alg:se-compute-process-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-process-jacobian) · [`se_pred` / `lin`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-process-jacobian) · [`state_estimation.ekf_core.compute_process_jacobian()`](../state_estimation/ekf_core.py#L518) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-process-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-process-jacobian-pseudocode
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

<a id="compute-process-noise-pseudocode"></a>

[alg:se-compute-process-noise](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-process-noise) · [`se_pred` / `cov`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-process-noise) · [`state_estimation.ekf_core.compute_process_noise()`](../state_estimation/ekf_core.py#L566) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-process-noise
    # Companion: ../pseudocode/ekf_core.md#compute-process-noise-pseudocode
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

<a id="compute-predicted-covariance-pseudocode"></a>

[alg:se-compute-predicted-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-predicted-covariance) · [`se_pred` / `cov`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-predicted-covariance) · [`state_estimation.ekf_core.compute_predicted_covariance()`](../state_estimation/ekf_core.py#L607) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-predicted-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-predicted-covariance-pseudocode
    # pseudo-code:
    # P' = F P F^T + Q ; P' = ( P' + P'^T ) / 2


    predicted = jacobian @ covariance @ jacobian.T + process_noise


    return 0.5 * ( predicted + predicted.T )
```

The symmetrization removes the floating-point asymmetry that would otherwise build up over thousands of IMU steps.

## 14. Propagate the state with one IMU sample

<a id="apply-imu-prediction-pseudocode"></a>

[alg:se-apply-imu-prediction](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-apply-imu-prediction) · [`se_pred` / `nasm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-apply-imu-prediction) · [`state_estimation.ekf_core.apply_imu_prediction()`](../state_estimation/ekf_core.py#L766) · Exact · custom estimator runtime.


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


    # Reference: alg:se-apply-imu-prediction
    # Companion: ../pseudocode/ekf_core.md#apply-imu-prediction-pseudocode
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

<a id="compute-rolled-foot-positions-pseudocode"></a>

[alg:se-compute-rolled-foot-positions](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-rolled-foot-positions) · [`se_pred` / `anc`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-rolled-foot-positions) · [`state_estimation.ekf_core.compute_rolled_foot_positions()`](../state_estimation/ekf_core.py#L830) · Exact · optional rolling-foot path.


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


    # Reference: alg:se-compute-rolled-foot-positions
    # Companion: ../pseudocode/ekf_core.md#compute-rolled-foot-positions-pseudocode
    # pseudo-code:
    # d_i' = d_i + R v_c,i dt   if foot i is in stance
    # d_i' = d_i                otherwise


    return foot_positions + np.where( contact_flags[ :, None ], ( foot_center_velocities_body @ rotation.T ) * dt, 0.0 )
```

$\mathbf v_{c,i} = \boldsymbol\omega_{f,i} \times (r\,\hat{\mathbf R}^\top\mathbf e_z)$ comes from [rolling_contact.md](rolling_contact.md).

## 16. Apply the rolling-foot motion to the state

<a id="apply-rolling-foot-motion-pseudocode"></a>

[alg:se-apply-rolling-foot-motion](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-apply-rolling-foot-motion) · [`se_pred` · proposed rolling-foot branch beside `anc`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-apply-rolling-foot-motion) · [`state_estimation.ekf_core.apply_rolling_foot_motion()`](../state_estimation/ekf_core.py#L868) · Exact · optional rolling-foot path.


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


    # Reference: alg:se-apply-rolling-foot-motion
    # Companion: ../pseudocode/ekf_core.md#apply-rolling-foot-motion-pseudocode
    # pseudo-code:
    # d' = compute_rolled_foot_positions( d, R, v_c, contact, dt )


    foot_positions = compute_rolled_foot_positions( state.foot_positions, state.rotation, foot_center_velocities_body, contact_flags, dt )


    return replace( state, foot_positions = foot_positions )
```

The covariance prediction does not model this motion; [overview.md](../docs/overview.md) lists adding it to $\mathbf F$ as a possible fix for the occasional yaw degradation.

## 17. Predict the foot positions in the base frame

<a id="compute-predicted-foot-positions-body-pseudocode"></a>

[eq:se-predicted-foot-anchor-measurement](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-predicted-foot-anchor-measurement) · [`se_corr` / `mp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-predicted-foot-positions-body) · [`state_estimation.ekf_core.compute_predicted_foot_positions_body()`](../state_estimation/ekf_core.py#L916) · Exact · custom estimator runtime.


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


    # Reference: eq:se-predicted-foot-anchor-measurement
    # Companion: ../pseudocode/ekf_core.md#compute-predicted-foot-positions-body-pseudocode
    # pseudo-code:
    # s_hat_i = R^T ( d_i - p )


    return ( state.foot_positions - state.position ) @ state.rotation
```

This is the measurement model of Bloesch et al.: each foot seen from the base.

## 18. Linearize the foot-position measurement

<a id="compute-measurement-jacobian-pseudocode"></a>

[alg:se-compute-measurement-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-measurement-jacobian) · [`se_corr` / `mj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-measurement-jacobian) · [`state_estimation.ekf_core.compute_measurement_jacobian()`](../state_estimation/ekf_core.py#L941) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-measurement-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-measurement-jacobian-pseudocode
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

<a id="compute-kinematics-residual-pseudocode"></a>

[alg:se-compute-kinematics-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-kinematics-residual) · [`se_corr` / `inn`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-kinematics-residual) · [`state_estimation.ekf_core.compute_kinematics_residual()`](../state_estimation/ekf_core.py#L979) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-kinematics-residual
    # Companion: ../pseudocode/ekf_core.md#compute-kinematics-residual-pseudocode
    # pseudo-code:
    # r = vec( s_meas - s_hat )


    return ( foot_positions_body_measured - compute_predicted_foot_positions_body( state ) ).reshape( -1 )
```

All four feet are used every step; a swing foot's large process noise makes its residual move $\hat{\mathbf d}_i$ rather than the base.

## 20. Compute the Kalman gain

<a id="compute-kalman-gain-pseudocode"></a>

[eq:se-kalman-gain](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-kalman-gain) · [`se_corr` / `gain`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-kalman-gain) · [`state_estimation.ekf_core.compute_kalman_gain()`](../state_estimation/ekf_core.py#L1006) · Exact · custom estimator runtime.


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


    # Reference: eq:se-kalman-gain
    # Companion: ../pseudocode/ekf_core.md#compute-kalman-gain-pseudocode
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

<a id="compute-joseph-covariance-pseudocode"></a>

[eq:se-joseph-covariance-update](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-joseph-covariance-update) · [`se_corr` / `jos`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-joseph-covariance) · [`state_estimation.ekf_core.compute_joseph_covariance()`](../state_estimation/ekf_core.py#L1041) · Exact · custom estimator runtime.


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


    # Reference: eq:se-joseph-covariance-update
    # Companion: ../pseudocode/ekf_core.md#compute-joseph-covariance-pseudocode
    # pseudo-code:
    # P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)


    i_kh = np.eye( ERROR_DIM ) - gain @ jacobian


    return i_kh @ covariance @ i_kh.T + gain @ measurement_noise @ gain.T
```

Unlike $(\mathbf I - \mathbf K\mathbf H)\mathbf P$, the Joseph form stays symmetric positive semidefinite for any gain.

## 22. Inject the error-state correction

<a id="update-state-with-error-pseudocode"></a>

[alg:se-update-state-with-error](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-with-error) · [`se_corr` / `inj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-error) · [`state_estimation.ekf_core.update_state_with_error()`](../state_estimation/ekf_core.py#L1075) · Exact · custom estimator runtime.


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


    # Reference: alg:se-update-state-with-error
    # Companion: ../pseudocode/ekf_core.md#update-state-with-error-pseudocode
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

<a id="update-state-with-kinematics-pseudocode"></a>

[alg:se-update-state-with-kinematics](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-with-kinematics) · [`se_corr` / `inj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-kinematics) · [`state_estimation.ekf_core.update_state_with_kinematics()`](../state_estimation/ekf_core.py#L1111) · Exact · custom estimator runtime.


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


    # Reference: alg:se-update-state-with-kinematics
    # Companion: ../pseudocode/ekf_core.md#update-state-with-kinematics-pseudocode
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

<a id="compute-tilt-residual-pseudocode"></a>

[alg:se-compute-tilt-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-tilt-residual) · [`se_corr` / `oru`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-tilt-residual) · [`state_estimation.ekf_core.compute_tilt_residual()`](../state_estimation/ekf_core.py#L1406) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-tilt-residual
    # Companion: ../pseudocode/ekf_core.md#compute-tilt-residual-pseudocode
    # pseudo-code:
    # r = R_m^T e_z - R_hat^T e_z


    return rotation_measured.T @ WORLD_UP - state.rotation.T @ WORLD_UP
```

A rotation of either matrix about the world $z$ axis leaves $\mathbf R^\top\mathbf e_z$ unchanged, so the residual carries roll and pitch only.

## 25. Linearize the tilt measurement

<a id="compute-tilt-jacobian-pseudocode"></a>

[alg:se-compute-tilt-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-tilt-jacobian) · [`se_corr` / `oru`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-tilt-jacobian) · [`state_estimation.ekf_core.compute_tilt_jacobian()`](../state_estimation/ekf_core.py#L1433) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-tilt-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-tilt-jacobian-pseudocode
    # pseudo-code:
    # u = R^T e_z, R = R_hat Exp(dtheta):  u ~ Exp(-dtheta) u_hat ~ u_hat + [u_hat]x dtheta
    # H_theta = [u_hat]x  (rank 2: a rotation about u, the heading, is not observed)


    jac              = np.zeros( ( 3, ERROR_DIM ) )
    jac[ :, IDX_TH ] = compute_skew( state.rotation.T @ WORLD_UP )


    return jac
```

The null space of $[\hat{\mathbf u}]_\times$ is $\hat{\mathbf u}$ itself, a rotation about the world vertical, so heading stays unobserved by this update.

## 26. Compute the full orientation residual

<a id="compute-orientation-residual-pseudocode"></a>

[eq:se-attitude-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-attitude-residual) · [`se_corr` / `oru`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-orientation-residual) · [`state_estimation.ekf_core.compute_orientation_residual()`](../state_estimation/ekf_core.py#L1463) · Exact · custom estimator runtime.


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


    # Reference: eq:se-attitude-residual
    # Companion: ../pseudocode/ekf_core.md#compute-orientation-residual-pseudocode
    # pseudo-code:
    # R_m = R_hat Exp(dtheta)  =>  r = Log( R_hat^T R_m )


    return compute_so3_log( state.rotation.T @ rotation_measured )
```

With $\mathbf R_m = \hat{\mathbf R}\,\mathrm{Exp}(\delta\boldsymbol\theta)$ the residual is $\delta\boldsymbol\theta$ itself, which gives the Jacobian of [block 27](#27-build-the-full-orientation-jacobian).

## 27. Build the full orientation Jacobian

<a id="compute-orientation-jacobian-pseudocode"></a>

[alg:se-compute-orientation-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-orientation-jacobian) · [`se_corr` / `oru`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-orientation-jacobian) · [`state_estimation.ekf_core.compute_orientation_jacobian()`](../state_estimation/ekf_core.py#L1490) · Exact · custom estimator runtime.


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


    # Reference: alg:se-compute-orientation-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-orientation-jacobian-pseudocode
    # pseudo-code:
    # r = dtheta  =>  H_theta = I


    jac              = np.zeros( ( 3, ERROR_DIM ) )
    jac[ :, IDX_TH ] = np.eye( 3 )


    return jac
```

It uses $\mathbf H_\theta = \mathbf I_3$ without the right-Jacobian correction $\mathbf J_r^{-1}(\mathbf r_{\mathrm{ori}})$, which is accurate while the residual of [block 26](#26-compute-the-full-orientation-residual) is small.

## 28. Correct the state with one measurement

<a id="update-state-with-measurement-pseudocode"></a>

[alg:se-update-state-with-measurement](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-with-measurement) · [`se_corr` / `inj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-measurement) · [`state_estimation.ekf_core.update_state_with_measurement()`](../state_estimation/ekf_core.py#L1514) · Exact · custom estimator runtime.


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


    # Reference: alg:se-update-state-with-measurement
    # Companion: ../pseudocode/ekf_core.md#update-state-with-measurement-pseudocode
    # pseudo-code:
    # K = P H^T ( H P H^T + N )^-1 ; dx = K r ; P = (I - K H) P (I - K H)^T + K N K^T ; inject dx


    gain       = compute_kalman_gain( state.covariance, jacobian, measurement_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jacobian, measurement_noise )


    return update_state_with_error( state, error, covariance )
```

It composes [block 20](#20-compute-the-kalman-gain), [block 21](#21-update-the-covariance-in-joseph-form) and [block 22](#22-inject-the-error-state-correction), and serves the orientation updates of [block 29](#29-correct-the-state-with-the-imu-orientation).

## 29. Correct the state with the IMU orientation

<a id="update-state-with-imu-orientation-pseudocode"></a>

[alg:se-update-state-with-imu-orientation](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-with-imu-orientation) · [`se_corr` / `oru`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-imu-orientation) · [`state_estimation.ekf_core.update_state_with_imu_orientation()`](../state_estimation/ekf_core.py#L1649) · Exact · custom estimator runtime.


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


    # Reference: alg:se-update-state-with-imu-orientation
    # Companion: ../pseudocode/ekf_core.md#update-state-with-imu-orientation-pseudocode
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

<a id="update-state-estimate-pseudocode"></a>

[alg:se-update-state-estimate](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-estimate) · [`se_corr` · proposed predict-correct driver spanning `se_pred` and `se_corr`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-estimate) · [`state_estimation.ekf_core.update_state_estimate()`](../state_estimation/ekf_core.py#L1896) · Exact · custom estimator runtime.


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
                           gravity                      : float             = GRAVITY,
                           ground_height                : float | None      = None ) -> EkfState:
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
    ground_height : float, optional
        h_0, the flat start plane's height, m; when given, the stance feet's heights are measured against it
        (foot_height_measurement). None (default): no foot-height measurement.

    Returns
    -------
    EkfState
        State at time k+1.
    """


    # Reference: alg:se-update-state-estimate
    # Companion: ../pseudocode/ekf_core.md#update-state-estimate-pseudocode
    # pseudo-code:
    # x' = apply_imu_prediction( x, imu, |g| )
    # x  = update_state_with_kinematics( x', s_meas )
    # if h_0 is given:  x = update_state_with_foot_heights( x, c, h_0 )
    # if orientation_source is not FILTER:  x = update_state_with_imu_orientation( x, R_m )


    predicted = apply_imu_prediction( state, accel_measured, gyro_measured, contact_flags, dt, noise, gravity )
    corrected = update_state_with_kinematics( predicted, foot_positions_body_measured, noise )
    if ground_height is not None:
        corrected = update_state_with_foot_heights( corrected, contact_flags, ground_height, noise )
    if orientation_source == OrientationSource.FILTER or rotation_measured is None:
        return corrected


    return update_state_with_imu_orientation( corrected, rotation_measured, orientation_source, noise )
```

The steps are [block 14](#14-propagate-the-state-with-one-imu-sample), [block 23](#23-correct-the-state-with-the-leg-kinematics) and [block 29](#29-correct-the-state-with-the-imu-orientation); the rolling-foot shift of [block 16](#16-apply-the-rolling-foot-motion-to-the-state) is applied by the caller before this function.

## 31. Get the base-frame linear velocity

<a id="get-body-linear-velocity-pseudocode"></a>

[contract:se-base-linear-velocity](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-base-linear-velocity) · [`se_fuse` / `conv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-body-linear-velocity) · [`state_estimation.ekf_core.get_body_linear_velocity()`](../state_estimation/ekf_core.py#L2180) · Exact · estimator function.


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


    # Reference: contract:se-base-linear-velocity
    # Companion: ../pseudocode/ekf_core.md#get-body-linear-velocity-pseudocode
    # pseudo-code:
    # v_b = R^T v


    return state.rotation.T @ state.velocity
```

It is the REP 105 linear twist of [odometry_output.md](odometry_output.md).

## 32. Get the bias-corrected angular velocity

<a id="get-body-angular-velocity-pseudocode"></a>

[contract:se-base-angular-velocity](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#contract:se-base-angular-velocity) · [`se_fuse` / `conv`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-body-angular-velocity) · [`state_estimation.ekf_core.get_body_angular_velocity()`](../state_estimation/ekf_core.py#L2205) · Exact · estimator function.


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


    # Reference: contract:se-base-angular-velocity
    # Companion: ../pseudocode/ekf_core.md#get-body-angular-velocity-pseudocode
    # pseudo-code:
    # w_b = w_m - b_g


    return gyro_measured - state.gyro_bias
```

It uses the raw latest sample, so the published angular velocity carries the gyroscope white noise (see [odometry_output.md](odometry_output.md), block 4).

## 33. Build the noise input matrix

<a id="compute-noise-input-matrix-pseudocode"></a>

[alg:se-compute-noise-input-matrix](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-noise-input-matrix) · [`se_pred` / `lin`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-noise-input-matrix) · [`state_estimation.ekf_core.compute_noise_input_matrix()`](../state_estimation/ekf_core.py#L640) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\delta\dot{\mathbf x} = \mathbf F_c\,\delta\mathbf x + \mathbf G_c\,\mathbf w,\qquad \mathbf w = (\mathbf w_a, \mathbf w_g, \mathbf w_{ba}, \mathbf w_{bg}, \mathbf w_{d_1}, \dots, \mathbf w_{d_4}) \in \mathbb R^{24}
$$

$$
\mathbf G_c[\delta\mathbf v, \mathbf w_a] = -\hat{\mathbf R},\quad \mathbf G_c[\delta\boldsymbol\theta, \mathbf w_g] = -\mathbf I,\quad \mathbf G_c[\delta\mathbf b_a, \mathbf w_{ba}] = \mathbf G_c[\delta\mathbf b_g, \mathbf w_{bg}] = \mathbf G_c[\delta\mathbf d_i, \mathbf w_{d_i}] = \mathbf I
$$

- Inputs: $\hat{\mathbf R}$, (3, 3), from the state.
- Outputs: $\mathbf G_c$, (27, 24), rows in this module's error order.

<!-- CODE state_estimation/ekf_core.py compute_noise_input_matrix -->

```python
def compute_noise_input_matrix( state : EkfState ) -> np.ndarray:
    """
    Proposed, not wired. Compute the noise input matrix G_c of the continuous error dynamics.

    The noise vector is w = [w_a, w_g, w_ba, w_bg, w_d_FL, w_d_FR, w_d_RL, w_d_RR]
    (24); G_c maps it into the error state in this module's order
    [dp, dv, dtheta, dd_FL..dd_RR, db_a, db_g].

    Parameters
    ----------
    state : EkfState
        Linearization point (supplies R).

    Returns
    -------
    ndarray, shape (27, 24)
        G_c.

    Notes
    -----
    d(dv)/dt = ... - R w_a ; d(dtheta)/dt = ... - w_g ; d(db_a)/dt = w_ba ;
    d(db_g)/dt = w_bg ; d(dd_i)/dt = w_d_i ; so
    G_c[dv, w_a] = -R, G_c[dtheta, w_g] = -I, G_c[db_a, w_ba] = I,
    G_c[db_g, w_bg] = I, G_c[dd_i, w_d_i] = I, zero elsewhere (no row for dp).
    Review: with isotropic noise G_c Q_c G_c^T equals the current diagonal Q
    (R sigma^2 I R^T = sigma^2 I), so this changes Q only with an exact or
    second-order discretization; the extra position_walk has no place in G_c.
    """


    # Reference: alg:se-compute-noise-input-matrix
    # Companion: ../pseudocode/ekf_core.md#compute-noise-input-matrix-pseudocode
    # pseudo-code:
    # G = zeros( 27, 24 )
    # G[ dv, w_a ] = -R ; G[ dtheta, w_g ] = -I ; G[ db_a, w_ba ] = I ; G[ db_g, w_bg ] = I
    # G[ dd_i, w_d_i ] = I   for each foot i


    noise_input_matrix                   = np.zeros( ( ERROR_DIM, 12 + 3 * NUM_FEET ) )
    noise_input_matrix[ IDX_V, 0 : 3 ]   = -state.rotation
    noise_input_matrix[ IDX_TH, 3 : 6 ]  = -np.eye( 3 )
    noise_input_matrix[ IDX_BA, 6 : 9 ]  = np.eye( 3 )
    noise_input_matrix[ IDX_BG, 9 : 12 ] = np.eye( 3 )
    for foot_index in range( NUM_FEET ):
        noise_input_matrix[ get_foot_slice( foot_index ), 12 + 3 * foot_index : 15 + 3 * foot_index ] = np.eye( 3 )


    return noise_input_matrix
```

With isotropic noise $\mathbf G_c\mathbf Q_c\mathbf G_c^\top$ equals the current diagonal $\mathbf Q$, so this matters only with an exact or second-order discretization. Source: inertial-prediction diagram \"Linearize Error Dynamics\"; `00_foundations/07_time_discretization.md`, Step 3. Implemented as written; the noise-vector order ( w_a, w_g, w_ba, w_bg, w_d_FL..w_d_RR ) is the docstring's.

## 34. Assemble the continuous noise covariance

<a id="compute-continuous-noise-covariance-pseudocode"></a>

[alg:se-compute-continuous-noise-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-continuous-noise-covariance) · [`se_pred` / `cov`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-continuous-noise-covariance) · [`state_estimation.ekf_core.compute_continuous_noise_covariance()`](../state_estimation/ekf_core.py#L691) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf Q_c = \operatorname{blockdiag}\big(\sigma_a^2\mathbf I_3,\ \sigma_g^2\mathbf I_3,\ \sigma_{ba}^2\mathbf I_3,\ \sigma_{bg}^2\mathbf I_3,\ \sigma_{d_1}^2\mathbf I_3, \dots, \sigma_{d_4}^2\mathbf I_3\big),\qquad \sigma_{d_i} = \begin{cases}\sigma_{st}, & c_i = 1\\ \sigma_{sw}, & c_i = 0\end{cases}
$$

- Inputs: $c_i$, (4,), bool; the densities in `EkfNoise`.
- Outputs: $\mathbf Q_c$, (24, 24).

<!-- CODE state_estimation/ekf_core.py compute_continuous_noise_covariance -->

```python
def compute_continuous_noise_covariance( contact_flags : np.ndarray, noise : EkfNoise ) -> np.ndarray:
    """
    Proposed, not wired. Compute the continuous noise covariance Q_c of the noise vector w.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        True for stance feet, order FL, FR, RL, RR.
    noise : EkfNoise
        Noise densities (accel_noise, gyro_noise, accel_bias_walk, gyro_bias_walk, foot_stance_walk, foot_swing_walk).

    Returns
    -------
    ndarray, shape (24, 24)
        Q_c, block diagonal in the order of compute_noise_input_matrix.

    Notes
    -----
    Q_c = blockdiag( sigma_a^2 I, sigma_g^2 I, sigma_ba^2 I, sigma_bg^2 I, sigma_d1^2 I, ..., sigma_d4^2 I ),
    sigma_di = foot_stance_walk if c_i else foot_swing_walk.
    """


    # Reference: alg:se-compute-continuous-noise-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-continuous-noise-covariance-pseudocode
    # pseudo-code:
    # sigma_d_i = sigma_stance if c_i else sigma_swing
    # Q_c = blockdiag( sigma_a^2 I3, sigma_g^2 I3, sigma_ba^2 I3, sigma_bg^2 I3, sigma_d_1^2 I3, ..., sigma_d_4^2 I3 )


    foot_sigmas = [ noise.foot_stance_walk if contact_flags[ foot_index ] else noise.foot_swing_walk for foot_index in range( NUM_FEET ) ]
    sigmas      = [ noise.accel_noise, noise.gyro_noise, noise.accel_bias_walk, noise.gyro_bias_walk ] + foot_sigmas


    return np.diag( np.repeat( np.square( sigmas ), 3 ) )
```

Source: `01_inertial_prediction.md`, \"Covariance propagation\" ($\mathbf Q_{d_i}$ depends on contact). Implemented as written; `position_walk` has no column in $\mathbf G_c$, so it is not in $\mathbf Q_c$.

## 35. Discretize the process noise

<a id="compute-discrete-process-noise-pseudocode"></a>

[alg:se-compute-discrete-process-noise](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#alg:se-compute-discrete-process-noise) · [`se_pred` / `cov`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-discrete-process-noise) · [`state_estimation.ekf_core.compute_discrete_process_noise()`](../state_estimation/ekf_core.py#L729) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf Q_d \approx \mathbf G_c\,\mathbf Q_c\,\mathbf G_c^\top\,\Delta t
$$

$$
\mathbf Q_d = \int_0^{\Delta t} e^{\mathbf F_c s}\,\mathbf G_c\mathbf Q_c\mathbf G_c^\top\,e^{\mathbf F_c^\top s}\,ds \quad\text{(exact)}
$$

- Inputs: $\mathbf G_c$, (27, 24); $\mathbf Q_c$, (24, 24); $\Delta t$, s.
- Outputs: $\mathbf Q_d$, (27, 27).

<!-- CODE state_estimation/ekf_core.py compute_discrete_process_noise -->

```python
def compute_discrete_process_noise( noise_input_matrix : np.ndarray, continuous_noise_covariance : np.ndarray, dt : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the discrete process noise Q_d from G_c and Q_c.

    Parameters
    ----------
    noise_input_matrix : array_like, shape (27, 24)
        G_c from compute_noise_input_matrix.
    continuous_noise_covariance : array_like, shape (24, 24)
        Q_c from compute_continuous_noise_covariance.
    dt : float
        Time step, s.

    Returns
    -------
    ndarray, shape (27, 27)
        Q_d.

    Notes
    -----
    Q_d ~= G_c Q_c G_c^T dt (first order); the exact form is
    Q_d = int_0^dt exp( F_c s ) G_c Q_c G_c^T exp( F_c^T s ) ds (Van Loan).
    Review: whether to replace compute_process_noise, and first order or Van Loan.
    """


    # Reference: alg:se-compute-discrete-process-noise
    # Companion: ../pseudocode/ekf_core.md#compute-discrete-process-noise-pseudocode
    # pseudo-code:
    # Q_d = G Q_c G^T dt
    #
    # exact alternative: Van Loan, from one matrix exponential of [ -F_c, G Q_c G^T ; 0, F_c^T ] dt


    return noise_input_matrix @ continuous_noise_covariance @ noise_input_matrix.T * dt
```

First order shown; Van Loan's method gives the exact form. Source: `00_foundations/07_time_discretization.md`, Step 3. Implemented choice (review): the first-order form $\mathbf G_c\mathbf Q_c\mathbf G_c^\top\Delta t$, not Van Loan; with isotropic noise it equals the live diagonal $\mathbf Q$ except that it has no `position_walk` term.

## 36. Compute the kinematic measurement noise

<a id="compute-kinematics-measurement-noise-pseudocode"></a>

[alg:se-compute-kinematics-measurement-noise](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-kinematics-measurement-noise) · [`se_corr` · proposed encoder covariance before the stance correction](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-kinematics-measurement-noise) · [`state_estimation.ekf_core.compute_kinematics_measurement_noise()`](../state_estimation/ekf_core.py#L1152) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf R_{\mathrm{KF},i} = \mathbf R_s + \mathbf J_{j,i}\,\boldsymbol\Sigma_q\,\mathbf J_{j,i}^\top,\qquad \mathbf R_s = \sigma_s^2\mathbf I_3,\ \boldsymbol\Sigma_q = \sigma_q^2\mathbf I_3
$$

- Inputs: $\mathbf J_{j,i}$, leg Jacobians, (4, 3, 3), m/rad; $\sigma_s$, kinematic model error, m; $\sigma_q$, encoder noise, rad.
- Outputs: $\mathbf R_{\mathrm{KF}} = \operatorname{blockdiag}(\mathbf R_{\mathrm{KF},1}, \dots, \mathbf R_{\mathrm{KF},4})$, (12, 12), m².

<!-- CODE state_estimation/ekf_core.py compute_kinematics_measurement_noise -->

```python
def compute_kinematics_measurement_noise( leg_jacobians : np.ndarray, kinematics_noise : float, joint_position_noise : float ) -> np.ndarray:
    """
    Compute the foot-position measurement noise from the kinematic model error and the encoder noise.

    Parameters
    ----------
    leg_jacobians : array_like, shape (4, 3, 3)
        J_j,i, Jacobian of each foot position (base frame) with respect to its three joint angles, m/rad.
    kinematics_noise : float
        sigma_s, kinematic model error per axis, m (R_s = sigma_s^2 I).
    joint_position_noise : float
        sigma_q, encoder angle noise per joint, rad (Sigma_q = sigma_q^2 I).

    Returns
    -------
    ndarray, shape (12, 12)
        R_KF = blockdiag( R_KF,FL, ..., R_KF,RR ).

    Notes
    -----
    R_KF,i = R_s + J_j,i Sigma_q J_j,i^T.
    The current update uses sigma_s^2 I_12 only; in simulation the encoders
    are noise-free, so the two agree there.
    The leg Jacobians come from robot_model.forward_kinematics.compute_leg_jacobians_body.
    Review: the hardware value of sigma_q.
    """


    # Reference: alg:se-compute-kinematics-measurement-noise
    # Companion: ../pseudocode/ekf_core.md#compute-kinematics-measurement-noise-pseudocode
    # pseudo-code:
    # R_KF_i = sigma_s^2 I3 + sigma_q^2 J_i J_i^T   for each foot i
    # R_KF   = blockdiag( R_KF_1, ..., R_KF_4 )


    measurement_noise = np.zeros( ( 3 * NUM_FEET, 3 * NUM_FEET ) )
    for foot_index in range( NUM_FEET ):
        rows                            = slice( 3 * foot_index, 3 * foot_index + 3 )
        measurement_noise[ rows, rows ] = kinematics_noise**2 * np.eye( 3 ) + joint_position_noise**2 * leg_jacobians[ foot_index ] @ leg_jacobians[ foot_index ].T


    return measurement_noise
```

Replaces the constant $\sigma_{kin}^2\mathbf I_{12}$ of [block 23](#23-correct-the-state-with-the-leg-kinematics); in simulation the encoders are noise-free, so the two agree there. Source: `02_contact_and_kinematic_correction.md`, \"Kinematic measurement\". Implemented as written; the leg Jacobians $\mathbf J_{j,i}$ still have no producer in `robot_model`, and $\sigma_q$ needs a hardware value.

## 37. Get the stance-foot measurement rows

<a id="get-stance-measurement-indices-pseudocode"></a>

[alg:se-get-stance-measurement-indices](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-get-stance-measurement-indices) · [`se_corr` · proposed stance-row selection before `inn`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-get-stance-measurement-indices) · [`state_estimation.ekf_core.get_stance_measurement_indices()`](../state_estimation/ekf_core.py#L1197) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathcal I = \{3i,\ 3i+1,\ 3i+2 \;:\; c_i = 1\}
$$

- Inputs: $c_i$, (4,), bool.
- Outputs: $\mathcal I$, (3n,), int; $n$ stance feet.

<!-- CODE state_estimation/ekf_core.py get_stance_measurement_indices -->

```python
def get_stance_measurement_indices( contact_flags : np.ndarray ) -> np.ndarray:
    """
    Get the rows of the stacked foot measurement that belong to stance feet.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        Stance flags (measured or valid), order FL, FR, RL, RR.

    Returns
    -------
    ndarray of int, shape (3 n,)
        Row indices 3 i, 3 i + 1, 3 i + 2 for every stance foot i; n = number of stance feet.

    Notes
    -----
    rows = { 3 i, 3 i + 1, 3 i + 2 : c_i = 1 }.
    """


    # Reference: alg:se-get-stance-measurement-indices
    # Companion: ../pseudocode/ekf_core.md#get-stance-measurement-indices-pseudocode
    # pseudo-code:
    # rows = [ 3 i, 3 i + 1, 3 i + 2 for each foot i with c_i ]


    return np.array( [ 3 * foot_index + axis for foot_index in range( NUM_FEET ) if contact_flags[ foot_index ] for axis in range( 3 ) ], dtype = int )
```

Source: `02_contact_and_kinematic_correction.md`, \"Kinematic measurement\" (residual stacked over stance feet only). Implemented as written; returns an empty integer array when no foot is in stance.

## 38. Correct with the stance feet only

<a id="update-state-with-stance-kinematics-pseudocode"></a>

[alg:se-update-state-with-stance-kinematics](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-with-stance-kinematics) · [`se_corr` / `inj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-stance-kinematics) · [`state_estimation.ekf_core.update_state_with_stance_kinematics()`](../state_estimation/ekf_core.py#L1227) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf r = \big[\mathbf z_i - \hat{\mathbf R}^\top(\hat{\mathbf d}_i - \hat{\mathbf p})\big]_{i:\,c_i = 1},\qquad \mathbf H = [\mathbf H_i]_{i:\,c_i = 1},\qquad \mathbf R_{\mathrm{KF}} \leftarrow \mathbf R_{\mathrm{KF}}[\mathcal I, \mathcal I]
$$

- Inputs: $\hat X^-$, $\mathbf P^-$; $\mathbf z_i$, (4, 3), m; $c_i$, (4,), bool; $\mathbf R_{\mathrm{KF}}$, (12, 12).
- Outputs: $\hat X^+$, $\mathbf P^+$; unchanged when no foot is in stance.

<!-- CODE state_estimation/ekf_core.py update_state_with_stance_kinematics -->

```python
def update_state_with_stance_kinematics( state                        : EkfState,
                                         foot_positions_body_measured : np.ndarray,
                                         contact_flags                : np.ndarray,
                                         measurement_noise            : np.ndarray ) -> EkfState:
    """
    Correct the state with the forward-kinematics positions of the stance feet only.

    The current update_state_with_kinematics measures all four feet and
    relies on the large swing-foot process noise to decouple swing feet.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, foot positions in the base frame from forward kinematics, m.
    contact_flags : array_like of bool, shape (4,)
        Stance flags (measured, or valid stance contacts), order FL, FR, RL, RR.
    measurement_noise : array_like, shape (12, 12)
        R_KF for all four feet (for example from compute_kinematics_measurement_noise).

    Returns
    -------
    EkfState
        Corrected state; the predicted state unchanged when no foot is in stance.

    Notes
    -----
    r = [ z_i - R^T ( d_i - p ) ]_{i in stance}, H = [ H_i ]_{i in stance},
    R_KF = R_KF[ stance rows, stance rows ]; then the Joseph update and the reset.
    Review: whether swing anchors then need to leave the state or be re-anchored
    at touchdown (update_state_at_touchdown).
    """


    # Reference: alg:se-update-state-with-stance-kinematics
    # Companion: ../pseudocode/ekf_core.md#update-state-with-stance-kinematics-pseudocode
    # pseudo-code:
    # rows = get_stance_measurement_indices( c )
    # if rows is empty: return x
    # r = compute_kinematics_residual( x, z )[ rows ] ; H = compute_measurement_jacobian( x )[ rows ]
    # N = R_KF[ rows, rows ]
    # K = compute_kalman_gain( P, H, N ) ; dx = K r ; P = compute_joseph_covariance( P, K, H, N )
    # x = update_state_with_error( x, dx, P ) ; x = apply_error_reset( x, dx )
    #
    # (update_state_with_measurement does the same three steps but does not return dx, which the reset needs)


    rows = get_stance_measurement_indices( contact_flags )
    if rows.size == 0:
        return state


    residual   = compute_kinematics_residual( state, foot_positions_body_measured )[ rows ]
    jac        = compute_measurement_jacobian( state )[ rows ]
    meas_noise = measurement_noise[ np.ix_( rows, rows ) ]


    gain       = compute_kalman_gain( state.covariance, jac, meas_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jac, meas_noise )
    corrected  = update_state_with_error( state, error, covariance )


    return apply_error_reset( corrected, error )
```

The current update measures all four feet and relies on $\sigma_{sw}$ to decouple swing feet. Source: `02_contact_and_kinematic_correction.md`, \"Kinematic measurement\" and \"Kalman correction\". Implemented choice (review): composes `compute_kalman_gain`, `compute_joseph_covariance` and `update_state_with_error` directly instead of calling `update_state_with_measurement`, because the reset needs $\delta\hat{\mathbf x}$, which that function does not return; the reset is then applied (the live update applies none).

## 39. Compute the reset Jacobian

<a id="compute-reset-jacobian-pseudocode"></a>

[alg:se-compute-reset-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-reset-jacobian) · [`se_corr` / `jos`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-reset-jacobian) · [`state_estimation.ekf_core.compute_reset_jacobian()`](../state_estimation/ekf_core.py#L1295) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf G = \operatorname{blockdiag}\big(\mathbf I, \mathbf I, \mathbf I - [\tfrac12\delta\hat{\boldsymbol\theta}]_\times, \mathbf I, \dots\big)
$$

- Inputs: $\delta\hat{\mathbf x}$, (27,); only $\delta\hat{\boldsymbol\theta}$ enters.
- Outputs: $\mathbf G$, (27, 27).

<!-- CODE state_estimation/ekf_core.py compute_reset_jacobian -->

```python
def compute_reset_jacobian( error : np.ndarray ) -> np.ndarray:
    """
    Compute the error-reset Jacobian G after an injection.

    Parameters
    ----------
    error : array_like, shape (27,)
        dx, the injected correction (only dtheta enters).

    Returns
    -------
    ndarray, shape (27, 27)
        G.

    Notes
    -----
    G = I_27 with the rotation block G_theta = I_3 - [ dtheta / 2 ]x (first order).
    """


    # Reference: alg:se-compute-reset-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-reset-jacobian-pseudocode
    # pseudo-code:
    # G = I ; G[ dtheta, dtheta ] = I3 - skew( dtheta / 2 )


    reset_jacobian                   = np.eye( ERROR_DIM )
    reset_jacobian[ IDX_TH, IDX_TH ] = np.eye( 3 ) - compute_skew( 0.5 * np.asarray( error, dtype = float )[ IDX_TH ] )


    return reset_jacobian
```

Source: `00_foundations/04_estimation_basics.md`, \"Reset Jacobian\". Implemented as written (first order); only $\delta\hat{\boldsymbol\theta}$ enters.

## 40. Reset the covariance after injection

<a id="compute-reset-covariance-pseudocode"></a>

[alg:se-compute-reset-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-reset-covariance) · [`se_corr` / `jos`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-reset-covariance) · [`state_estimation.ekf_core.compute_reset_covariance()`](../state_estimation/ekf_core.py#L1329) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf P^+ = \mathbf G\,\mathbf P\,\mathbf G^\top
$$

- Inputs: $\mathbf P$, (27, 27), after the Joseph update; $\mathbf G$, (27, 27).
- Outputs: $\mathbf P^+$, (27, 27).

<!-- CODE state_estimation/ekf_core.py compute_reset_covariance -->

```python
def compute_reset_covariance( covariance : np.ndarray, reset_jacobian : np.ndarray ) -> np.ndarray:
    """
    Compute the covariance after the error reset.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P after the Joseph update.
    reset_jacobian : array_like, shape (27, 27)
        G from compute_reset_jacobian.

    Returns
    -------
    ndarray, shape (27, 27)
        P+ = G P G^T.

    Notes
    -----
    P+ = G P G^T.
    """


    # Reference: alg:se-compute-reset-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-reset-covariance-pseudocode
    # pseudo-code:
    # P+ = G P G^T


    return reset_jacobian @ covariance @ reset_jacobian.T
```

Source: `02_contact_and_kinematic_correction.md`, \"Kalman correction\" (error reset). Implemented as written; not re-symmetrized (the input is symmetric and $\mathbf G\mathbf P\mathbf G^\top$ keeps it so).

## 41. Apply the error reset

<a id="apply-error-reset-pseudocode"></a>

[alg:se-apply-error-reset](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-apply-error-reset) · [`se_corr` / `jos`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-apply-error-reset) · [`state_estimation.ekf_core.apply_error_reset()`](../state_estimation/ekf_core.py#L1361) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathbf G = \mathbf G(\delta\hat{\boldsymbol\theta}),\qquad \mathbf P^+ = \mathbf G\,\mathbf P\,\mathbf G^\top
$$

- Inputs: $\hat X$, $\mathbf P$ after `update_state_with_error`; $\delta\hat{\mathbf x}$, (27,).
- Outputs: Same nominal state with $\mathbf P^+$.

<!-- CODE state_estimation/ekf_core.py apply_error_reset -->

```python
def apply_error_reset( state : EkfState, error : np.ndarray ) -> EkfState:
    """
    Apply the error reset to the covariance of an injected state.

    update_state_with_error injects dx but keeps P as is (G = I); this step
    would follow it in every measurement update.

    Parameters
    ----------
    state : EkfState
        State after update_state_with_error.
    error : array_like, shape (27,)
        dx that was injected.

    Returns
    -------
    EkfState
        Same nominal state, covariance G P G^T.

    Notes
    -----
    G = compute_reset_jacobian( dx ) ; P+ = G P G^T.
    Review: the change is of order |dtheta| per update; confirm it is worth the extra product.
    """


    # Reference: alg:se-apply-error-reset
    # Companion: ../pseudocode/ekf_core.md#apply-error-reset-pseudocode
    # pseudo-code:
    # G  = compute_reset_jacobian( dx )
    # P+ = compute_reset_covariance( P, G )


    reset_jacobian = compute_reset_jacobian( error )
    covariance     = compute_reset_covariance( state.covariance, reset_jacobian )


    return replace( state, covariance = covariance )
```

Today `update_state_with_error` keeps $\mathbf P$ ($\mathbf G = \mathbf I$). Source: `02_contact_and_kinematic_correction.md`, \"Algorithmic Pseudocode\". Implemented as written; the nominal state is unchanged.

## 42. Re-anchor a foot at touchdown

<a id="compute-touchdown-foot-position-pseudocode"></a>

[alg:se-compute-touchdown-foot-position](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-touchdown-foot-position) · [`se_corr` · proposed touchdown branch before correction](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-touchdown-foot-position) · [`state_estimation.ekf_core.compute_touchdown_foot_position()`](../state_estimation/ekf_core.py#L1705) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\hat{\mathbf d}_i = \hat{\mathbf p} + \hat{\mathbf R}_{WB}\,\mathbf z_i
$$

- Inputs: $\hat{\mathbf p}$, (3,), m; $\hat{\mathbf R}$, (3, 3); $\mathbf z_i$, (3,), m, $B$.
- Outputs: $\hat{\mathbf d}_i$, (3,), m, $W$.

<!-- CODE state_estimation/ekf_core.py compute_touchdown_foot_position -->

```python
def compute_touchdown_foot_position( state : EkfState, foot_position_body_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the world anchor of a foot that has just touched down.

    Parameters
    ----------
    state : EkfState
        Current state (supplies p and R).
    foot_position_body_measured : array_like, shape (3,)
        z_i, the foot position in the base frame from forward kinematics, m.

    Returns
    -------
    ndarray, shape (3,)
        d_i, world frame, m.

    Notes
    -----
    d_i = p + R z_i.
    """


    # Reference: alg:se-compute-touchdown-foot-position
    # Companion: ../pseudocode/ekf_core.md#compute-touchdown-foot-position-pseudocode
    # pseudo-code:
    # d_i = p + R z_i


    return state.position + state.rotation @ foot_position_body_measured
```

Source: `02_contact_and_kinematic_correction.md`, \"Touchdown and flight handling\". Implemented as written, with the current (predicted) $\hat{\mathbf p}$ and $\hat{\mathbf R}$.

## 43. Rebuild the anchor covariance at touchdown

<a id="compute-touchdown-covariance-pseudocode"></a>

[alg:se-compute-touchdown-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-touchdown-covariance) · [`se_corr` · proposed touchdown branch before correction](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-touchdown-covariance) · [`state_estimation.ekf_core.compute_touchdown_covariance()`](../state_estimation/ekf_core.py#L1737) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\delta\mathbf d_i = \delta\mathbf p - \hat{\mathbf R}[\mathbf z_i]_\times\delta\boldsymbol\theta + \hat{\mathbf R}\,\delta\mathbf z_i = \mathbf A_i\,\delta\mathbf x + \hat{\mathbf R}\,\delta\mathbf z_i
$$

$$
\mathbf P_{d_i,\cdot} = \mathbf A_i\mathbf P,\qquad \mathbf P_{d_i d_i} = \mathbf A_i\mathbf P\mathbf A_i^\top + \hat{\mathbf R}\,\mathbf R_{\mathrm{KF},i}\,\hat{\mathbf R}^\top
$$

- Inputs: $\mathbf P$, (27, 27); $\hat{\mathbf R}$; $\mathbf z_i$, (3,), m; $i$; $\mathbf R_{\mathrm{KF},i}$, (3, 3), m².
- Outputs: $\mathbf P$ with the $\delta\mathbf d_i$ rows and columns replaced, (27, 27).

<!-- CODE state_estimation/ekf_core.py compute_touchdown_covariance -->

```python
def compute_touchdown_covariance( covariance                  : np.ndarray,
                                  state                       : EkfState,
                                  foot_position_body_measured : np.ndarray,
                                  foot_index                  : int,
                                  foot_position_covariance    : np.ndarray ) -> np.ndarray:
    """
    Compute the covariance with one foot's rows and columns rebuilt at touchdown.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P before the re-initialization.
    state : EkfState
        Current state (supplies R).
    foot_position_body_measured : array_like, shape (3,)
        z_i, m.
    foot_index : int
        i, 0..3 in the order FL, FR, RL, RR.
    foot_position_covariance : array_like, shape (3, 3)
        R_KF,i, covariance of z_i, m^2.

    Returns
    -------
    ndarray, shape (27, 27)
        P with the dd_i rows and columns replaced.

    Notes
    -----
    Linearizing d_i = p + R z_i with R = R_hat Exp(dtheta):
    dd_i = dp - R [z_i]x dtheta + R dz_i, i.e. dd_i = A_i dx + R dz_i with
    A_i[ dp ] = I, A_i[ dtheta ] = -R [z_i]x, zero elsewhere (including dd_i). Then
    P[ dd_i, : ] = A_i P ; P[ :, dd_i ] = ( A_i P )^T ;
    P[ dd_i, dd_i ] = A_i P A_i^T + R R_KF,i R^T.
    Review: derived here from the reference's sentence, which gives no formula.
    """


    # Reference: alg:se-compute-touchdown-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-touchdown-covariance-pseudocode
    # pseudo-code:
    # A = zeros( 3, 27 ) ; A[ dp ] = I3 ; A[ dtheta ] = -R skew( z_i )
    # P[ dd_i, : ] = A P ; P[ :, dd_i ] = ( A P )^T
    # P[ dd_i, dd_i ] = A P A^T + R R_KF_i R^T


    rot                          = state.rotation
    anchor_jacobian              = np.zeros( ( 3, ERROR_DIM ) )
    anchor_jacobian[ :, IDX_P ]  = np.eye( 3 )
    anchor_jacobian[ :, IDX_TH ] = -rot @ compute_skew( foot_position_body_measured )


    foot                  = get_foot_slice( foot_index )
    cross                 = anchor_jacobian @ covariance
    rebuilt               = np.array( covariance, dtype = float, copy = True )
    rebuilt[ foot, : ]    = cross
    rebuilt[ :, foot ]    = cross.T
    rebuilt[ foot, foot ] = anchor_jacobian @ covariance @ anchor_jacobian.T + rot @ foot_position_covariance @ rot.T


    return rebuilt
```

Derived here from the reference's sentence (\"rebuilt from the state covariance\"), which gives no formula; $\mathbf A_i$ has $\mathbf I$ on $\delta\mathbf p$, $-\hat{\mathbf R}[\mathbf z_i]_\times$ on $\delta\boldsymbol\theta$ and zero elsewhere. Implemented choice (review): the derived form above, with the rows set to $\mathbf A_i\mathbf P$ from the old $\mathbf P$ and the diagonal block overwritten last; $\mathbf R_{\mathrm{KF},i}$ is the caller's.

## 44. Re-anchor every touchdown foot

<a id="update-state-at-touchdown-pseudocode"></a>

[alg:se-update-state-at-touchdown](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-update-state-at-touchdown) · [`se_corr` · proposed touchdown branch before correction](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-at-touchdown) · [`state_estimation.ekf_core.update_state_at_touchdown()`](../state_estimation/ekf_core.py#L1800) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\forall i:\ \mathrm{td}_i = 1 \;\Rightarrow\; \hat{\mathbf d}_i = \hat{\mathbf p} + \hat{\mathbf R}\mathbf z_i,\ \ \mathbf P_{d_i,\cdot},\ \mathbf P_{d_i d_i}\ \text{rebuilt}
$$

- Inputs: $\hat X$, $\mathbf P$; $\mathbf z_i$, (4, 3), m; $\mathrm{td}_i$, (4,), bool; $\mathbf R_{\mathrm{KF},i}$, (4, 3, 3), m².
- Outputs: $\hat X$, $\mathbf P$ with the touchdown anchors re-initialized.

<!-- CODE state_estimation/ekf_core.py update_state_at_touchdown -->

```python
def update_state_at_touchdown( state                        : EkfState,
                               foot_positions_body_measured : np.ndarray,
                               touchdown_flags              : np.ndarray,
                               foot_position_covariances    : np.ndarray ) -> EkfState:
    """
    Re-anchor every foot that has just touched down.

    Today the re-anchoring is implicit: the swing-foot process noise lets the
    four-foot kinematic update pull the anchor onto p + R z_i.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, m.
    touchdown_flags : array_like of bool, shape (4,)
        From contact.is_foot_touching_down.
    foot_position_covariances : array_like, shape (4, 3, 3)
        R_KF,i, m^2.

    Returns
    -------
    EkfState
        State with d_i and its covariance rows rebuilt for each touchdown foot.

    Notes
    -----
    For each i with touchdown_i: d_i = p + R z_i ; P rebuilt by compute_touchdown_covariance.
    Review: only useful together with update_state_with_stance_kinematics.
    """


    # Reference: alg:se-update-state-at-touchdown
    # Companion: ../pseudocode/ekf_core.md#update-state-at-touchdown-pseudocode
    # pseudo-code:
    # for each foot i with touchdown_i:
    #     d_i = compute_touchdown_foot_position( x, z_i )
    #     P   = compute_touchdown_covariance( P, x, z_i, i, R_KF_i )


    foot_positions = np.array( state.foot_positions, dtype = float, copy = True )
    covariance     = state.covariance
    for foot_index in range( NUM_FEET ):
        if touchdown_flags[ foot_index ]:
            foot_positions[ foot_index ] = compute_touchdown_foot_position( state, foot_positions_body_measured[ foot_index ] )
            covariance                   = compute_touchdown_covariance( covariance, state, foot_positions_body_measured[ foot_index ], foot_index,
                                                                         foot_position_covariances[ foot_index ] )


    return replace( state, foot_positions = foot_positions, covariance = covariance )
```

Today re-anchoring is implicit (the swing noise lets the four-foot update pull the anchor onto $\hat{\mathbf p} + \hat{\mathbf R}\mathbf z_i$). Source: `02_contact_and_kinematic_correction.md`, \"Algorithmic Pseudocode\". Implemented choice (review): feet are re-anchored in the order FL, FR, RL, RR, each from the covariance already rebuilt for the earlier ones, so two simultaneous touchdowns get the cross-covariance they share through $\delta\mathbf p$ and $\delta\boldsymbol\theta$.

## 45. Hold position and anchors in flight

<a id="apply-flight-hold-pseudocode"></a>

[alg:se-apply-flight-hold](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-apply-flight-hold) · [`se_corr` · proposed flight branch beside `rein`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-apply-flight-hold) · [`state_estimation.ekf_core.apply_flight_hold()`](../state_estimation/ekf_core.py#L1854) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\hat{\mathbf p}^+ = \hat{\mathbf p}_{k-1},\qquad \hat{\mathbf d}_i^+ = \hat{\mathbf d}_{i,k-1},\qquad (\hat{\mathbf R}, \hat{\mathbf v}, \hat{\mathbf b}_a, \hat{\mathbf b}_g, \mathbf P)^+ = (\cdot)^-
$$

- Inputs: $\hat X_{k-1}$, state before the prediction; $\hat X^-$, $\mathbf P^-$, predicted.
- Outputs: $\hat X^+$, $\mathbf P^+$.

<!-- CODE state_estimation/ekf_core.py apply_flight_hold -->

```python
def apply_flight_hold( previous_state : EkfState, predicted_state : EkfState ) -> EkfState:
    """
    Proposed, not wired. Apply the design's flight hold: keep position and anchors while no foot is in contact.

    The node instead rebuilds the state every sample with
    get_reinitialized_state (zero velocity, attitude from the IMU, height
    with the feet at z = 0, covariance reset).

    Parameters
    ----------
    previous_state : EkfState
        State before this sample's prediction.
    predicted_state : EkfState
        State after apply_imu_prediction.

    Returns
    -------
    EkfState
        predicted_state with p and d_1..d_4 of previous_state.

    Notes
    -----
    p+ = p_prev ; d_i+ = d_i,prev ; R, v, b_a, b_g and P from the prediction.
    Review: the reference does not say what happens to v (it drifts with b_a),
    nor to the dp and dd covariance; and whether this should replace the rebuild.
    """


    # Reference: alg:se-apply-flight-hold
    # Companion: ../pseudocode/ekf_core.md#apply-flight-hold-pseudocode
    # pseudo-code:
    # x+ = x_pred with p = p_prev and d_i = d_i_prev


    return replace( predicted_state, position = previous_state.position, foot_positions = previous_state.foot_positions )
```

Distinct from the implemented rebuild (`get_reinitialized_state`: zero velocity, feet at $z = 0$, $\mathbf P = \mathbf P_0$); the reference leaves the velocity open. Source: `02_contact_and_kinematic_correction.md`, \"Touchdown and flight handling\". Implemented choice (review): the most direct reading; $\hat{\mathbf v}$, $\hat{\mathbf R}$, the biases and the whole $\mathbf P$ (including the growing $\mathbf P_{pp}$ and anchor blocks) are taken from the prediction.

## 46. Compute the stance-foot height residual

<a id="compute-foot-height-residual-pseudocode"></a>

[eq:se-stance-height-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-stance-height-residual) · [`se_corr` · proposed stance-height residual beside `inn`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-foot-height-residual) · [`state_estimation.ekf_core.compute_foot_height_residual()`](../state_estimation/ekf_core.py#L1550) · Exact · conditional live estimator path.


**Status:** implemented (fall audit 2026-12-06, F2), needs review; off by default (`foot_height_measurement`).

$$
r_i = h_0 - d_{i,z}, \qquad i \in \{ i : c_i = 1 \}
$$

- Inputs: $d_{i,z}$ (m), foot $i$'s height in the filter's world frame; $c_i$, (4,), bool stance flags; $h_0$ (m), the start plane's height (0: the feet's mean height at initialization).
- Outputs: $\mathbf r$, (n,), m; $n$ stance feet.

<!-- CODE state_estimation/ekf_core.py compute_foot_height_residual -->

```python
def compute_foot_height_residual( state : EkfState, contact_flags : np.ndarray, ground_height : float ) -> np.ndarray:
    """
    Compute the stance feet's height residual against the flat start plane.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    contact_flags : array_like of bool, shape (4,)
        Stance flags, order FL, FR, RL, RR.
    ground_height : float
        h_0, the plane's height in the world frame, m.

    Returns
    -------
    ndarray, shape (n,)
        r_i = h_0 - d_i,z for every stance foot i.
    """


    # Reference: eq:se-stance-height-residual
    # Companion: ../pseudocode/ekf_core.md#compute-foot-height-residual-pseudocode
    # pseudo-code:
    # r = [ h_0 - d_i,z for each foot i with c_i ]


    return ground_height - state.foot_positions[ np.asarray( contact_flags, dtype = bool ), 2 ]
```

legubiao's linear Kalman filter measures the same quantity (`feet_heights_` = 0, `footHeightSensorNoise`). It pins the base height to the ground and assumes flat ground: on a slope or a step the estimate is off by the height climbed.

## 47. Linearize the stance-foot height measurement

<a id="compute-foot-height-jacobian-pseudocode"></a>

[eq:se-stance-height-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-stance-height-jacobian) · [`se_corr` · proposed stance-height Jacobian beside `mj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-foot-height-jacobian) · [`state_estimation.ekf_core.compute_foot_height_jacobian()`](../state_estimation/ekf_core.py#L1579) · Exact · conditional live estimator path.


**Status:** implemented (fall audit 2026-12-06, F2), needs review; off by default (`foot_height_measurement`).

$$
\mathbf H_{k,\, \delta d_{i,z}} = 1 \quad \text{(row } k \text{ for the } k\text{-th stance foot } i\text{)}, \qquad 0 \text{ elsewhere}
$$

- Inputs: $c_i$, (4,), bool.
- Outputs: $\mathbf H$, (n, 27).

<!-- CODE state_estimation/ekf_core.py compute_foot_height_jacobian -->

```python
def compute_foot_height_jacobian( contact_flags : np.ndarray ) -> np.ndarray:
    """
    Linearize the stance-foot height measurement with respect to the error state.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        Stance flags, order FL, FR, RL, RR.

    Returns
    -------
    ndarray, shape (n, 27)
        H, one row per stance foot with a 1 in that foot's z error column.
    """


    # Reference: eq:se-stance-height-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-foot-height-jacobian-pseudocode
    # pseudo-code:
    # z = d_i,z, d = d_hat + delta_d  =>  dz / d delta_d_i,z = 1
    # H[ k, 9 + 3 i + 2 ] = 1 for the k-th stance foot i


    stance = np.flatnonzero( np.asarray( contact_flags, dtype = bool ) )
    jac    = np.zeros( ( stance.size, ERROR_DIM ) )
    jac[ np.arange( stance.size ), [ get_foot_slice( i ).start + 2 for i in stance ] ] = 1.0


    return jac
```

The foot-position error is additive in the world frame (`update_state_with_error`), so the row is constant.

## 48. Correct with the stance-foot heights

<a id="update-state-with-foot-heights-pseudocode"></a>

[contract:se-stance-height-update](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#contract:se-stance-height-update) · [`se_corr` · proposed optional stance-height correction after stance kinematics](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-update-state-with-foot-heights) · [`state_estimation.ekf_core.update_state_with_foot_heights()`](../state_estimation/ekf_core.py#L1610) · Exact · conditional live estimator path.


**Status:** implemented (fall audit 2026-12-06, F2), needs review; off by default (`foot_height_measurement`).

$$
\mathbf x \leftarrow \mathrm{update}\left( \mathbf x,\ \mathbf r,\ \mathbf H,\ \sigma_h^2 \mathbf I_n \right)
$$

- Inputs: the predicted state; $c_i$, (4,), bool; $h_0$ (m); $\sigma_h$ (m), `noise.foot_height_noise`.
- Outputs: the corrected state.

<!-- CODE state_estimation/ekf_core.py update_state_with_foot_heights -->

```python
def update_state_with_foot_heights( state : EkfState, contact_flags : np.ndarray, ground_height : float, noise : EkfNoise ) -> EkfState:
    """
    Correct the state with the stance feet's heights against the flat start plane.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    contact_flags : array_like of bool, shape (4,)
        Stance flags, order FL, FR, RL, RR.
    ground_height : float
        h_0, the plane's height in the world frame, m.
    noise : EkfNoise
        Supplies foot_height_noise.

    Returns
    -------
    EkfState
        Corrected state (unchanged without a stance foot).
    """


    # Reference: contract:se-stance-height-update
    # Companion: ../pseudocode/ekf_core.md#update-state-with-foot-heights-pseudocode
    # pseudo-code:
    # if no stance foot: return x
    # x = update_state_with_measurement( x, compute_foot_height_residual( x, c, h_0 ),
    #                                    compute_foot_height_jacobian( c ), sigma_h^2 I )


    count = int( np.count_nonzero( contact_flags ) )
    if count == 0:
        return state


    return update_state_with_measurement( state, compute_foot_height_residual( state, contact_flags, ground_height ),
                                          compute_foot_height_jacobian( contact_flags ), np.eye( count ) * noise.foot_height_noise**2 )
```

`update_state_estimate` calls it after the kinematic correction when `foot_height_measurement` is on. The node uses the same contact flags as the kinematic correction.

## Compute the innovation covariance

<a id="compute-innovation-covariance-pseudocode"></a>

[eq:se-normalized-innovation](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/04_reference_diagnostics.md#eq:se-normalized-innovation) · [`state_estimation.ekf_core.compute_innovation_covariance()`](../state_estimation/ekf_core.py) · Exact · wired 2026-12-09.

$$
\mathbf S = \mathbf H\mathbf P\mathbf H^\top + \mathbf N
$$

- Inputs: $\mathbf P$ (27, 27), $\mathbf H$ (m, 27), $\mathbf N$ (m, m).
- Outputs: $\mathbf S$, (m, m).

<!-- CODE state_estimation/ekf_core.py compute_innovation_covariance -->
```python
def compute_innovation_covariance( covariance : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the innovation covariance S = H P H^T + N.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P.
    jacobian : array_like, shape (m, 27)
        H.
    measurement_noise : array_like, shape (m, m)
        N.

    Returns
    -------
    ndarray, shape (m, m)
        S.
    """


    # Reference: eq:se-kalman-gain (S)
    # Companion: ../pseudocode/ekf_core.md#compute-innovation-covariance-pseudocode
    # pseudo-code:
    # S = H P H^T + N


    return jacobian @ covariance @ jacobian.T + measurement_noise
```

Check (pass 3, pseudocode against eq:se-normalized-innovation; pass 5, code against the pseudocode): exact.

## Compute the normalized innovation squared (NIS)

<a id="compute-normalized-innovation-squared-pseudocode"></a>

[eq:se-normalized-innovation](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/04_reference_diagnostics.md#eq:se-normalized-innovation) · [`state_estimation.ekf_core.compute_normalized_innovation_squared()`](../state_estimation/ekf_core.py) · Exact · wired 2026-12-09.

$$
\eta = \mathbf r^\top\mathbf S^{-1}\mathbf r \sim \chi^2_m
$$

- Inputs: $\mathbf r$ (m,), $\mathbf S$ (m, m).
- Outputs: $\eta$.

<!-- CODE state_estimation/ekf_core.py compute_normalized_innovation_squared -->
```python
def compute_normalized_innovation_squared( residual : np.ndarray, innovation_covariance : np.ndarray ) -> float:
    """
    Compute the normalized innovation squared eta = r^T S^-1 r.

    Parameters
    ----------
    residual : array_like, shape (m,)
        r, the innovation.
    innovation_covariance : array_like, shape (m, m)
        S.

    Returns
    -------
    float
        eta, dimensionless; chi^2_m distributed for a consistent filter.
    """


    # Reference: eq:se-normalized-innovation
    # Companion: ../pseudocode/ekf_core.md#compute-normalized-innovation-squared-pseudocode
    # pseudo-code:
    # eta = r^T inverse( S ) r
    #
    # robust alternative: eta = r^T solve( S, r ) (Cholesky; report a failed factorization)


    return float( residual @ np.linalg.inv( innovation_covariance ) @ residual )
```

Check (pass 3, pseudocode against eq:se-normalized-innovation; pass 5, code against the pseudocode): exact.

## Compute the stance kinematic innovation

<a id="compute-stance-kinematics-innovation-pseudocode"></a>

[eq:se-kinematic-measurement-noise](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-kinematic-measurement-noise) · [`state_estimation.ekf_core.compute_stance_kinematics_innovation()`](../state_estimation/ekf_core.py) · Exact · wired 2026-12-09.

$$
\mathbf r = [\,\mathbf z_i - \hat{\mathbf R}^\top(\mathbf d_i - \mathbf p)\,]_{i:\,c_i},\quad \mathbf S = \mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{KF}}[c, c]
$$

- Inputs: $X^{\prime}$, $\mathbf z$ (4, 3), $c$ (4,), $\mathbf R_{\mathrm{KF}}$ (12, 12).
- Outputs: $\mathbf r$ (3n,), $\mathbf S$ (3n, 3n).

<!-- CODE state_estimation/ekf_core.py compute_stance_kinematics_innovation -->
```python
def compute_stance_kinematics_innovation( state                        : EkfState,
                                          foot_positions_body_measured : np.ndarray,
                                          contact_flags                : np.ndarray,
                                          measurement_noise            : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the stance-foot kinematic innovation and its covariance (for the NIS).

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, m.
    contact_flags : array_like of bool, shape (4,)
        Valid stance flags.
    measurement_noise : array_like, shape (12, 12)
        R_KF.

    Returns
    -------
    ( ndarray, ndarray )
        r, shape (3 n,), and S, shape (3 n, 3 n), over the n stance feet.
    """


    # Reference: eq:se-predicted-foot-anchor-measurement, eq:se-kalman-gain (S)
    # Companion: ../pseudocode/ekf_core.md#compute-stance-kinematics-innovation-pseudocode
    # pseudo-code:
    # rows = get_stance_measurement_indices( c )
    # r = compute_kinematics_residual( x, z )[ rows ] ; H = compute_measurement_jacobian( x )[ rows ]
    # S = compute_innovation_covariance( P, H, R_KF[ rows, rows ] )


    rows     = get_stance_measurement_indices( contact_flags )
    residual = compute_kinematics_residual( state, foot_positions_body_measured )[ rows ]
    jac      = compute_measurement_jacobian( state )[ rows ]


    return residual, compute_innovation_covariance( state.covariance, jac, measurement_noise[ np.ix_( rows, rows ) ] )
```

Check (pass 3, pseudocode against eq:se-kinematic-measurement-noise; pass 5, code against the pseudocode): exact.

## Get the valid stance flags (slip test)

<a id="get-valid-stance-flags-pseudocode"></a>

[eq:se-slip-residual](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-slip-residual) · [`state_estimation.ekf_core.get_valid_stance_flags()`](../state_estimation/ekf_core.py) · Exact · wired 2026-12-09.

$$
\dot{\mathbf p}_i = \hat{\mathbf v} + \hat{\mathbf R}\big(\boldsymbol\omega_B\times\mathbf r_i + \dot{\mathbf r}_i\big),\quad D_i^2 = \dot{\mathbf p}_i^\top\mathbf S_i^{-1}\dot{\mathbf p}_i,\quad c_{\mathrm{valid},i} = c_{\mathrm{meas},i}\wedge D_i^2\le\chi^2_3
$$

- Inputs: $X^{\prime}$; $\boldsymbol\omega_m$; $\mathbf r_i$, $\dot{\mathbf r}_i$ (4, 3); $\mathbf J_{j,i}$; $c_{\mathrm{meas}}$; $\sigma_{\dot q}$, $\sigma_{\mathrm{slip}}$, gate.
- Outputs: $c_{\mathrm{valid}}$, (4,).

<!-- CODE state_estimation/ekf_core.py get_valid_stance_flags -->
```python
def get_valid_stance_flags( state                        : EkfState,
                            gyro_measured                : np.ndarray,
                            foot_positions_body_measured : np.ndarray,
                            foot_velocities_body         : np.ndarray,
                            leg_jacobians                : np.ndarray,
                            contact_flags                : np.ndarray,
                            joint_velocity_noise         : float,
                            slip_velocity_noise          : float,
                            slip_gate                    : float ) -> np.ndarray:
    """
    Get the valid stance flags: the measured contacts whose foot passes the slip test.

    Parameters
    ----------
    state : EkfState
        Predicted state (supplies v, R, b_g and P_vv).
    gyro_measured : array_like, shape (3,)
        w_m, base frame, rad/s.
    foot_positions_body_measured : array_like, shape (4, 3)
        r_i, m.
    foot_velocities_body : array_like, shape (4, 3)
        r_dot_i = J_j,i q_dot_i, m/s.
    leg_jacobians : array_like, shape (4, 3, 3)
        J_j,i, m/rad.
    contact_flags : array_like of bool, shape (4,)
        c_meas,i.
    joint_velocity_noise, slip_velocity_noise : float
        sigma_qdot (rad/s) and sigma_slip (m/s) of eq:se-slip-covariance.
    slip_gate : float
        chi^2_3 bound, e.g. 7.81.

    Returns
    -------
    ndarray of bool, shape (4,)
        c_valid,i.
    """


    # Reference: eq:se-slip-residual, eq:se-slip-covariance, eq:se-valid-stance-force-and-slip-test
    # Companion: ../pseudocode/ekf_core.md#get-valid-stance-flags-pseudocode
    # pseudo-code:
    # r_slip = compute_predicted_foot_velocities_world( v, R, w_m - b_g, r, r_dot )
    # S      = compute_slip_covariances( P_vv, R, J, sigma_qdot, sigma_slip )
    # D2     = compute_slip_statistics( r_slip, S )
    # c_valid = compute_valid_stance_flags( c_meas, is_foot_slipping( c_meas, D2, gate ) )


    slip_residuals   = compute_predicted_foot_velocities_world( state.velocity, state.rotation, gyro_measured - state.gyro_bias,
                                                                foot_positions_body_measured, foot_velocities_body )
    slip_covariances = compute_slip_covariances( state.covariance[ IDX_V, IDX_V ], state.rotation, leg_jacobians, joint_velocity_noise, slip_velocity_noise )
    slip_statistics  = compute_slip_statistics( slip_residuals, slip_covariances )


    return compute_valid_stance_flags( contact_flags, is_foot_slipping( contact_flags, slip_statistics, slip_gate ) )
```

Check (pass 3, pseudocode against eq:se-slip-residual; pass 5, code against the pseudocode): exact.

## Correct the state at a correction tick

<a id="correct-state-at-tick-pseudocode"></a>

[eq:se-correction-tick](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/01_inertial_prediction.md#eq:se-correction-tick) · [`state_estimation.ekf_core.correct_state_at_tick()`](../state_estimation/ekf_core.py) · Exact · wired 2026-12-09.

$$
\tau_i = c_{\mathrm{valid},i}\wedge\lnot c^{-}_{\mathrm{valid},i}\Rightarrow \mathbf d_i = \hat{\mathbf p} + \hat{\mathbf R}\mathbf z_i;\quad X^+ = \mathrm{reset}\big(X^{\prime}\boxplus\mathbf K\mathbf r\big)
$$

- Inputs: $X^{\prime}$ propagated by every IMU sample since the last tick; $\mathbf z$; $c_{\mathrm{valid}}$, $c^-_{\mathrm{valid}}$; $\mathbf R_{\mathrm{KF}}$; optional $\mathbf R_m$, $h_0$.
- Outputs: $X^+$, $\eta$, $3n$.

<!-- CODE state_estimation/ekf_core.py correct_state_at_tick -->
```python
def correct_state_at_tick( state                        : EkfState,
                           foot_positions_body_measured : np.ndarray,
                           valid_flags                  : np.ndarray,
                           previous_valid_flags         : np.ndarray,
                           measurement_noise            : np.ndarray,
                           noise                        : EkfNoise,
                           rotation_measured            : np.ndarray | None = None,
                           orientation_source           : OrientationSource = OrientationSource.FILTER,
                           ground_height                : float | None      = None ) -> tuple[ EkfState, float, int ]:
    """
    Correct a propagated state at a correction tick with the stance-conditioned kinematic update.

    Parameters
    ----------
    state : EkfState
        State propagated to the tick by every IMU sample since the last tick.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, m.
    valid_flags, previous_valid_flags : array_like of bool, shape (4,)
        c_valid at this tick and at the previous tick.
    measurement_noise : array_like, shape (12, 12)
        R_KF from compute_kinematics_measurement_noise.
    noise : EkfNoise
        Noise parameters (foot height and orientation updates).
    rotation_measured : array_like, shape (3, 3), optional
        R_m from the IMU's orientation output; used unless orientation_source is FILTER.
    orientation_source : OrientationSource
        FILTER (default), IMU_TILT or IMU_FULL.
    ground_height : float, optional
        h_0 for the stance-foot height measurement; None: no height measurement.

    Returns
    -------
    ( EkfState, float, int )
        Corrected state, the kinematic NIS eta and its dimension 3 n (nan and 0 without a stance foot).
    """


    # Reference: eq:se-valid-touchdown, eq:se-predicted-foot-anchor-measurement, eq:se-kinematic-measurement-noise, eq:se-normalized-innovation
    # Companion: ../pseudocode/ekf_core.md#correct-state-at-tick-pseudocode
    # pseudo-code:
    # tau = is_foot_touching_down( c_valid, c_valid_prev )
    # x   = update_state_at_touchdown( x, z, tau, diagonal 3 x 3 blocks of R_KF )
    # r, S = compute_stance_kinematics_innovation( x, z, c_valid, R_KF ) ; eta = r^T S^-1 r ( nan without a stance foot )
    # x   = update_state_with_stance_kinematics( x, z, c_valid, R_KF )         (Joseph update, then the error reset)
    # if h_0 is given: x = update_state_with_foot_heights( x, c_valid, h_0 )
    # if orientation_source is not FILTER: x = update_state_with_imu_orientation( x, R_m )


    touchdown_flags        = is_foot_touching_down( valid_flags, previous_valid_flags )
    foot_covariances       = np.array( [ measurement_noise[ 3 * i : 3 * i + 3, 3 * i : 3 * i + 3 ] for i in range( NUM_FEET ) ] )
    corrected              = update_state_at_touchdown( state, foot_positions_body_measured, touchdown_flags, foot_covariances )
    residual, innovation   = compute_stance_kinematics_innovation( corrected, foot_positions_body_measured, valid_flags, measurement_noise )
    nis                    = compute_normalized_innovation_squared( residual, innovation ) if residual.size else float( "nan" )
    corrected              = update_state_with_stance_kinematics( corrected, foot_positions_body_measured, valid_flags, measurement_noise )
    if ground_height is not None:
        corrected = update_state_with_foot_heights( corrected, valid_flags, ground_height, noise )
    if orientation_source != OrientationSource.FILTER and rotation_measured is not None:
        corrected = update_state_with_imu_orientation( corrected, rotation_measured, orientation_source, noise )


    return corrected, nis, int( residual.size )
```

Check (pass 3, pseudocode against eq:se-correction-tick; pass 5, code against the pseudocode): exact.

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, "State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU", Robotics: Science and Systems VIII, Sydney, 2012, pp. 17-24, doi:10.15607/RSS.2012.VIII.003.
- J. Solà, "Quaternion kinematics for the error-state Kalman filter", arXiv:1711.02508, 2017.
- J. Solà, J. Deray and D. Atchuthan, "A micro Lie theory for state estimation in robotics", arXiv:1812.01537, 2018.
- S. W. Shepperd, "Quaternion from rotation matrix", Journal of Guidance and Control, 1(3), 1978, pp. 223-224.
- Go2 equation reference, 00_foundations/01_notation_and_frames.md and 00_foundations/04_estimation_basics.md (notation, Lie group maps, error-state EKF).
- Go2 equation reference, 03_state_estimation/01_inertial_prediction.md and 03_state_estimation/02_contact_and_kinematic_correction.md (target design).
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (this filter as coded, and its differences from the target design).
- [overview.md](../docs/overview.md), [REPORT.md](../REPORT.md) and [design.md](../state_estimation/design.md), the package overview, development report and design document.
- Go2 equation reference, 00_foundations/07_time_discretization.md, "Step 3: discretizing the error dynamics" (noise input matrix and discrete noise; proposed stubs).
- Go2 equation reference, 03_state_estimation/02_contact_and_kinematic_correction.md, "Kinematic measurement", "Kalman correction" and "Touchdown and flight handling" (measurement noise, stance-only stacking, reset, touchdown, flight hold; proposed stubs).

## Notes

- [block 4](#4-map-a-rotation-matrix-to-its-rotation-vector) divides by $\sin\theta$ and loses the axis as $\theta \to \pi$; residuals stay small in normal use, but an `IMU_FULL` update after a heading disagreement near 180° would be inaccurate (the pseudo-code names the eigenvector alternative).
- Differences from the target design in the equation reference: error-state order $[\delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \delta\mathbf d, \delta\mathbf b_a, \delta\mathbf b_g]$; hand-derived $\mathbf F$ and diagonal $\mathbf Q$ without $\mathbf G$ plus a position walk; no reset Jacobian; all four feet measured every step; no slip gating; the rolling-foot shift is nominal only.
- Blocks 46-48 (stance-foot height measurement, fall audit 2026-12-06) follow the same rule: they are listed after the stubs so the existing block numbers stay valid.
- Blocks 33-45 are proposed functions, implemented 2026-12-06 as direct transcriptions but not wired (nothing in the node, the replay or the tools calls them; the live filter is unchanged). They are listed here after the implemented blocks, not in declaration order, so that the existing block numbers and links stay valid; see [proposed_stubs.md](../docs/proposed_stubs.md).
