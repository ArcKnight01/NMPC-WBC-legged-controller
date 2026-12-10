# synthetic_data

[`synthetic_data.py`](../state_estimation/synthetic_data.py)

## 1. Build a rotation from ZYX Euler angles

$$
\mathbf R = \mathbf R_z(\psi)\,\mathbf R_y(\theta)\,\mathbf R_x(\phi)
$$

$$
\mathbf R_z(\psi) = \begin{bmatrix} \cos\psi & -\sin\psi & 0 \\ \sin\psi & \cos\psi & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

$$
\mathbf R_y(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta \end{bmatrix}
$$

$$
\mathbf R_x(\phi) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi & \cos\phi \end{bmatrix}
$$

- Inputs: $\psi, \theta, \phi$ (rad), yaw, pitch and roll.
- Outputs: $\mathbf R \in SO(3)$, (3, 3).

<!-- CODE state_estimation/synthetic_data.py compute_rotation_from_euler_zyx -->

```python
def compute_rotation_from_euler_zyx( yaw : float, pitch : float, roll : float ) -> np.ndarray:
    """
    Compute R = Rz(yaw) Ry(pitch) Rx(roll).

    Parameters
    ----------
    yaw, pitch, roll : float
        ZYX Euler angles, rad.

    Returns
    -------
    ndarray, shape (3, 3)
        R.
    """


    # pseudo-code:
    # R = Rz( yaw ) Ry( pitch ) Rx( roll )


    cz, sz = np.cos( yaw ), np.sin( yaw )
    cy, sy = np.cos( pitch ), np.sin( pitch )
    cx, sx = np.cos( roll ), np.sin( roll )
    rz     = np.array( [ [ cz, -sz, 0.0 ], [ sz, cz, 0.0 ], [ 0.0, 0.0, 1.0 ] ] )
    ry     = np.array( [ [ cy, 0.0, sy ], [ 0.0, 1.0, 0.0 ], [ -sy, 0.0, cy ] ] )
    rx     = np.array( [ [ 1.0, 0.0, 0.0 ], [ 0.0, cx, -sx ], [ 0.0, sx, cx ] ] )


    return rz @ ry @ rx
```

[evaluation](evaluation.md) block 2 inverts this composition.

## 2. Map a rotation matrix to its rotation vector

$$
\vartheta = \arccos\Big(\operatorname{clip}\big(\tfrac12(\operatorname{tr}\mathbf R - 1),\ -1,\ 1\big)\Big)
$$

$$
\mathrm{Log}(\mathbf R) = \frac{\vartheta}{2\sin\vartheta}\,\big(\mathbf R - \mathbf R^\top\big)^\vee
$$

$$
\mathrm{Log}(\mathbf R) = \tfrac12\,\big(\mathbf R - \mathbf R^\top\big)^\vee
$$

The second form is used for $\vartheta < 10^{-8}$.

- Inputs: $\mathbf R \in SO(3)$, (3, 3).
- Outputs: $\mathrm{Log}(\mathbf R) \in \mathbb R^3$ (rad), rotation vector.

<!-- CODE state_estimation/synthetic_data.py compute_so3_log -->

```python
def compute_so3_log( rotation : np.ndarray ) -> np.ndarray:
    """
    Map a rotation matrix to its rotation vector.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (3,)
        Log(R).
    """


    # pseudo-code:
    # theta = acos( ( trace(R) - 1 ) / 2 ) ; vee = ( R - R^T )^vee
    # Log(R) = theta / ( 2 sin theta ) vee   ( vee / 2 for small theta )


    cos_theta = np.clip( ( np.trace( rotation ) - 1.0 ) / 2.0, -1.0, 1.0 )
    theta     = np.arccos( cos_theta )
    vee       = np.array( [ rotation[ 2, 1 ] - rotation[ 1, 2 ], rotation[ 0, 2 ] - rotation[ 2, 0 ], rotation[ 1, 0 ] - rotation[ 0, 1 ] ] )
    if theta < 1e-8:
        return 0.5 * vee


    return theta / ( 2.0 * np.sin( theta ) ) * vee
```

[ground_truth](ground_truth.md) imports this function for its angular rates, and here it is applied only to the small step $\mathbf R_k^\top\mathbf R_{k+1}$.

## 3. Compute the true base position, velocity and yaw

$$
\mathbf p(t) = \big(0.3\,t,\ 0.02\sin\omega_s t,\ 0.30 + 0.01\sin\omega_b t\big)
$$

$$
\mathbf v(t) = \dot{\mathbf p}(t) = \big(0.3,\ 0.02\,\omega_s\cos\omega_s t,\ 0.01\,\omega_b\cos\omega_b t\big)
$$

$$
\psi(t) = 0.1\,t + 0.05\sin(2\pi \cdot 0.3\,t)
$$

Here $\omega_s = 2\pi \cdot 0.5$ rad/s (sway) and $\omega_b = 2\pi \cdot 4$ rad/s (bounce).

- Inputs: $t$ (s), time.
- Outputs: $\mathbf p(t)$ (m), world position; $\mathbf v(t)$ (m/s), world velocity; $\psi(t)$ (rad), yaw.

<!-- CODE state_estimation/synthetic_data.py compute_true_base_pose -->

```python
def compute_true_base_pose( t : float ) -> tuple[ np.ndarray, np.ndarray, float ]:
    """
    Compute the true base position, velocity, and yaw at time t.

    Forward walk at 0.3 m/s with a slow turn, lateral sway, and vertical bounce.

    Parameters
    ----------
    t : float
        Time, s.

    Returns
    -------
    tuple[ np.ndarray, np.ndarray, float ]
        Position (3,), world velocity (3,), yaw (rad).
    """


    # pseudo-code:
    # p = [ 0.3 t, 0.02 sin( w_s t ), 0.30 + 0.01 sin( w_b t ) ] ; v = dp/dt
    # yaw = 0.1 t + 0.05 sin( 2 pi 0.3 t )


    w_sway, w_bounce = 2 * np.pi * 0.5, 2 * np.pi * 4.0
    position         = np.array( [ 0.3 * t, 0.02 * np.sin( w_sway * t ), 0.30 + 0.01 * np.sin( w_bounce * t ) ] )
    velocity         = np.array( [ 0.3, 0.02 * w_sway * np.cos( w_sway * t ), 0.01 * w_bounce * np.cos( w_bounce * t ) ] )
    yaw              = 0.1 * t + 0.05 * np.sin( 2 * np.pi * 0.3 * t )


    return position, velocity, yaw
```

The velocity is the analytic derivative of the position, so truth is exact at every sample.

## 4. Compute the true base orientation

$$
\theta(t) = 0.02\sin(2\pi \cdot 1.5\,t)
$$

$$
\phi(t) = 0.03\sin(2\pi t)
$$

$$
\mathbf R_{WB}(t) = \mathbf R_z\big(\psi(t)\big)\,\mathbf R_y\big(\theta(t)\big)\,\mathbf R_x\big(\phi(t)\big)
$$

- Inputs: $t$ (s), time; $\psi(t)$ (rad), yaw from block 3.
- Outputs: $\mathbf R_{WB}(t) \in SO(3)$, true base orientation.

<!-- CODE state_estimation/synthetic_data.py compute_true_rotation -->

```python
def compute_true_rotation( t : float ) -> np.ndarray:
    """
    Compute the true R_world_base at time t (small roll/pitch oscillation).

    Parameters
    ----------
    t : float
        Time, s.

    Returns
    -------
    ndarray, shape (3, 3)
        R.
    """


    # pseudo-code:
    # pitch = 0.02 sin( 2 pi 1.5 t ) ; roll = 0.03 sin( 2 pi t ) ; R = R_zyx( yaw, pitch, roll )


    _, _, yaw = compute_true_base_pose( t )
    pitch     = 0.02 * np.sin( 2 * np.pi * 1.5 * t )
    roll      = 0.03 * np.sin( 2 * np.pi * 1.0 * t )


    return compute_rotation_from_euler_zyx( yaw, pitch, roll )
```

Roll and pitch oscillate by a few hundredths of a radian so that tilt is excited but stays small.

## 5. Compute the nominal touchdown point of a foot

$$
\mathbf d_i(t) = \big(\mathbf p_{xy}(t) + \mathbf R_2(\psi(t))\,\mathbf o_i,\ 0\big)
$$

- Inputs: $t$ (s), time; $i$, foot index 0..3, FL, FR, RL, RR; $\mathbf p_{xy}(t)$ (m) and $\psi(t)$ (rad) from block 3; $\mathbf R_2(\psi) \in SO(2)$, planar rotation; $\mathbf o_i = (\pm0.19, \pm0.14)$ m, nominal horizontal foot offset.
- Outputs: $\mathbf d_i(t) \in \mathbb R^3$ (m), touchdown point on the ground $z = 0$, world frame.

<!-- CODE state_estimation/synthetic_data.py compute_nominal_foot_position -->

```python
def compute_nominal_foot_position( t : float, foot_index : int ) -> np.ndarray:
    """
    Compute where a foot should touch down if the base were at its pose at t.

    Parameters
    ----------
    t : float
        Time, s.
    foot_index : int
        0..3 for FL, FR, RL, RR.

    Returns
    -------
    ndarray, shape (3,)
        Touchdown point on the ground (z = 0), world frame.
    """


    # pseudo-code:
    # d = [ p_xy + Rz( yaw ) offset_xy, 0 ]


    position, _, yaw = compute_true_base_pose( t )
    c, s             = np.cos( yaw ), np.sin( yaw )
    offset           = np.array( [ [ c, -s ], [ s, c ] ] ) @ NOMINAL_FOOT_OFFSETS_XY[ foot_index ]


    return np.array( [ position[ 0 ] + offset[ 0 ], position[ 1 ] + offset[ 1 ], 0.0 ] )
```

Only yaw rotates the offset, so the touchdown points stay on the ground plane whatever the roll and pitch.

## 6. Decide whether a foot is in stance in the synthetic trot

$$
c_i(t) = \big[(t \bmod T) < T/2\big]
$$

$$
c_i(t) = \big[(t \bmod T) \ge T/2\big]
$$

The first applies to the pair FL, RR and the second to FR, RL, with gait period $T = 0.5$ s.

- Inputs: $t$ (s), time; $i$, foot index 0..3; $T$ (s), gait period.
- Outputs: $c_i(t)$, true when foot $i$ is in stance.

<!-- CODE state_estimation/synthetic_data.py is_synthetic_foot_in_stance -->

```python
def is_synthetic_foot_in_stance( t : float, foot_index : int ) -> bool:
    """
    Determine whether a foot is in stance in the synthetic trot.

    Trot: FL+RR stand in the first half of each cycle, FR+RL in the second.

    Parameters
    ----------
    t : float
        Time, s.
    foot_index : int
        0..3 for FL, FR, RL, RR.

    Returns
    -------
    bool
        True in stance.
    """


    # pseudo-code:
    # first_half = ( t mod T ) < T / 2 ; stance = first_half for pair A, else not first_half


    first_half = ( t % GAIT_PERIOD ) < 0.5 * GAIT_PERIOD


    return first_half if foot_index in TROT_PAIR_A else not first_half
```

There is no all-stance or flight phase, so exactly two feet are always in stance.

## 7. Generate a synthetic trotting run

$$
t_k = k\,\Delta t
$$

$$
\sigma = \operatorname{clip}\Big(\frac{t - t_{\mathrm{lo}}}{T/2},\ 0,\ 1\Big)
$$

$$
\mathbf d_i(t) = \mathbf d_i^{\mathrm{start}} + \sigma\big(\mathbf d_i^{\mathrm{target}} - \mathbf d_i^{\mathrm{start}}\big) + h_{\mathrm{sw}}\sin(\pi\sigma)\,\mathbf e_z
$$

**Analytical (continuous).**

$$
\tilde{\mathbf a} = \mathbf R^\top\big(\dot{\mathbf v} - \mathbf g\big) + \mathbf b_a + \mathbf n_a
$$

$$
[\tilde{\boldsymbol\omega} - \mathbf b_g - \mathbf n_g]_\times = \mathbf R^\top\dot{\mathbf R}
$$

**Discrete (as computed, forward differences).**

$$
\tilde{\mathbf a}_k = \mathbf R_k^\top\Big(\frac{\mathbf v_{k+1} - \mathbf v_k}{\Delta t} - \mathbf g\Big) + \mathbf b_a + \mathbf n_{a,k}
$$

$$
\tilde{\boldsymbol\omega}_k = \frac{\mathrm{Log}\big(\mathbf R_k^\top\mathbf R_{k+1}\big)}{\Delta t} + \mathbf b_g + \mathbf n_{g,k}
$$

$$
\tilde{\mathbf s}_{i,k} = \mathbf R_k^\top\big(\mathbf d_{i,k} - \mathbf p_k\big) + \mathbf n_{s,i,k}
$$

A swing foot follows the third line from lift-off at $t_{\mathrm{lo}}$, with $\mathbf d_i^{\mathrm{target}} = \mathbf d_i(t_{\mathrm{lo}} + T/2)$ from block 5 and $h_{\mathrm{sw}} = 0.06$ m; a stance foot stays at its last touchdown point; the last IMU sample repeats the one before.

- Inputs: Duration (s), default 10; $\Delta t$ (s), sample period, default 0.002; $\mathbf b_a$ (m/s²) and $\mathbf b_g$ (rad/s), constant IMU biases, defaults $(0.05, -0.03, 0.02)$ and $(0.002, -0.001, 0.003)$; $\sigma_a$ (m/s²), $\sigma_g$ (rad/s), $\sigma_s$ (m), per-sample Gaussian noise standard deviations of $\mathbf n_a$, $\mathbf n_g$, $\mathbf n_s$; random seed; $\mathbf g = (0, 0, -9.81)$ m/s².
- Outputs: Synthetic log: $t_k$ (s), (N,); true $\mathbf p_k$ (m), $\mathbf v_k$ (m/s), world, (N, 3); true $\mathbf R_k$, (N, 3, 3); true $\mathbf d_{i,k}$ (m), world, (N, 4, 3); true $c_{i,k}$, (N, 4); $\tilde{\mathbf a}_k$ (m/s²), $\tilde{\boldsymbol\omega}_k$ (rad/s), base axes, (N, 3); $\tilde{\mathbf s}_{i,k}$ (m), base frame, (N, 4, 3).

<!-- CODE state_estimation/synthetic_data.py run_synthetic_trot -->

```python
def run_synthetic_trot( duration             : float = 10.0,
                        dt                   : float = 0.002,
                        accel_bias           : np.ndarray | None = None,
                        gyro_bias            : np.ndarray | None = None,
                        accel_noise_std      : float = 0.05,
                        gyro_noise_std       : float = 0.005,
                        kinematics_noise_std : float = 0.005,
                        seed                 : int = 0 ) -> SyntheticLog:
    """
    Generate a synthetic trotting run with ground truth and measurements.

    Parameters
    ----------
    duration, dt : float
        Length and sample period, s.
    accel_bias, gyro_bias : array_like, shape (3,), optional
        Constant IMU biases; None uses DEFAULT_ACCEL_BIAS / DEFAULT_GYRO_BIAS.
    accel_noise_std, gyro_noise_std, kinematics_noise_std : float
        Per-sample noise standard deviations.
    seed : int
        Random seed.

    Returns
    -------
    SyntheticLog
        Ground truth and measurements.
    """


    # pseudo-code:
    # truth: p(t), v(t), R(t) ; feet: stance feet fixed, swing feet arc to the next touchdown
    # IMU: a_k = R_k^T ( (v_{k+1} - v_k)/dt - g ) + b_a + n ; w_k = Log( R_k^T R_{k+1} )/dt + b_g + n
    # FK: s_i = R^T ( d_i - p ) + n


    accel_bias = np.array( DEFAULT_ACCEL_BIAS ) if accel_bias is None else np.asarray( accel_bias )
    gyro_bias  = np.array( DEFAULT_GYRO_BIAS ) if gyro_bias is None else np.asarray( gyro_bias )
    rng        = np.random.default_rng( seed )
    num_steps  = int( round( duration / dt ) )
    times      = np.arange( num_steps + 1 ) * dt


    positions  = np.zeros( ( num_steps + 1, 3 ) )
    velocities = np.zeros( ( num_steps + 1, 3 ) )
    rotations  = np.zeros( ( num_steps + 1, 3, 3 ) )
    for k, t in enumerate( times ):
        positions[ k ], velocities[ k ], _ = compute_true_base_pose( t )
        rotations[ k ]                     = compute_true_rotation( t )


    # Feet: stance feet stay put; swing feet arc from lift-off to the next touchdown
    feet    = np.zeros( ( num_steps + 1, NUM_FEET, 3 ) )
    contact = np.zeros( ( num_steps + 1, NUM_FEET ), dtype = bool )
    for foot_index in range( NUM_FEET ):
        anchor                                 = compute_nominal_foot_position( 0.0, foot_index )
        swing_start, swing_target, liftoff_time = anchor, anchor, 0.0
        was_stance                             = True
        for k, t in enumerate( times ):
            stance = is_synthetic_foot_in_stance( t, foot_index )
            if not stance and was_stance:
                liftoff_time = t
                swing_start  = anchor
                swing_target = compute_nominal_foot_position( t + 0.5 * GAIT_PERIOD, foot_index )
            if stance and not was_stance:
                anchor = swing_target
            if stance:
                feet[ k, foot_index ] = anchor
            else:
                s                         = np.clip( ( t - liftoff_time ) / ( 0.5 * GAIT_PERIOD ), 0.0, 1.0 )
                feet[ k, foot_index ]     = swing_start + s * ( swing_target - swing_start )
                feet[ k, foot_index, 2 ] += SWING_HEIGHT * np.sin( np.pi * s )
            contact[ k, foot_index ] = stance
            was_stance               = stance


    # IMU consistent with the discrete propagation used by the filter
    accel = np.zeros( ( num_steps + 1, 3 ) )
    gyro  = np.zeros( ( num_steps + 1, 3 ) )
    for k in range( num_steps ):
        accel_world = ( velocities[ k + 1 ] - velocities[ k ] ) / dt
        accel[ k ]  = rotations[ k ].T @ ( accel_world - GRAVITY_WORLD )
        gyro[ k ]   = compute_so3_log( rotations[ k ].T @ rotations[ k + 1 ] ) / dt
    accel[ -1 ], gyro[ -1 ] = accel[ -2 ], gyro[ -2 ]
    accel                  += accel_bias + rng.normal( 0.0, accel_noise_std, accel.shape )
    gyro                   += gyro_bias + rng.normal( 0.0, gyro_noise_std, gyro.shape )


    # Forward kinematics measurement: s_i = R^T (d_i - p) + noise
    feet_body  = np.einsum( "kji,kfj->kfi", rotations, feet - positions[ :, None, : ] )
    feet_body += rng.normal( 0.0, kinematics_noise_std, feet_body.shape )


    return SyntheticLog( times                        = times,
                         positions                    = positions,
                         velocities                   = velocities,
                         rotations                    = rotations,
                         foot_positions_world         = feet,
                         contact_flags                = contact,
                         accel_measured               = accel,
                         gyro_measured                = gyro,
                         foot_positions_body_measured = feet_body )
```

The forward differences make the noise-free IMU reproduce the filter's own Euler step (block 8) exactly, so the remaining error comes from the noise, the biases and the filter, in the spirit of the simulated tests in Bloesch et al.

## 8. Integrate the IMU alone from the true initial state

**Analytical (continuous).**

$$
\dot{\mathbf v} = \mathbf R\,\tilde{\mathbf a} + \mathbf g
$$

$$
\dot{\mathbf R} = \mathbf R\,[\tilde{\boldsymbol\omega}]_\times
$$

**Discrete (as computed, forward Euler with the exponential map).**

$$
\mathbf v_{k+1} = \mathbf v_k + \big(\mathbf R_k\,\tilde{\mathbf a}_k + \mathbf g\big)\,\Delta t_k
$$

$$
\mathbf R_{k+1} = \mathbf R_k\,\mathrm{Exp}\big(\tilde{\boldsymbol\omega}_k\,\Delta t_k\big)
$$

- Inputs: Synthetic log of block 7: $t_k$ (s), $\Delta t_k = t_{k+1} - t_k$; $\tilde{\mathbf a}_k$ (m/s²), $\tilde{\boldsymbol\omega}_k$ (rad/s), measured IMU; $\mathbf v_0$ (m/s), $\mathbf R_0$, true initial state; $\mathbf g$ (m/s²).
- Outputs: $\mathbf v_k$ (m/s), world velocity from IMU integration only, (N, 3).

<!-- CODE state_estimation/synthetic_data.py run_imu_dead_reckoning -->

```python
def run_imu_dead_reckoning( log : SyntheticLog ) -> np.ndarray:
    """
    Integrate the IMU alone from the true initial state (baseline).

    Parameters
    ----------
    log : SyntheticLog
        Synthetic run.

    Returns
    -------
    ndarray, shape (N, 3)
        World-frame velocity from IMU integration only.
    """


    # pseudo-code:
    # v_{k+1} = v_k + ( R_k a_k + g ) dt ; R_{k+1} = R_k Exp( w_k dt )


    rot, vel  = log.rotations[ 0 ].copy(), log.velocities[ 0 ].copy()
    out       = np.zeros_like( log.velocities )
    out[ 0 ]  = vel
    for k in range( len( log.times ) - 1 ):
        dt           = log.times[ k + 1 ] - log.times[ k ]
        vel          = vel + ( rot @ log.accel_measured[ k ] + GRAVITY_WORLD ) * dt
        rot          = rot @ compute_so3_exp( log.gyro_measured[ k ] * dt )
        out[ k + 1 ] = vel


    return out
```

There is no bias correction, so this is the IMU-alone baseline the EKF is compared against (0.61 m/s velocity RMSE against 0.015 m/s, [docs/overview.md](../docs/overview.md)).

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU, Proc. Robotics: Science and Systems (RSS), Sydney, pp. 17–24, 2012, doi:10.15607/RSS.2012.VIII.003.
- Go2 equation reference, 00_foundations/01_notation_and_frames.md (frames, $\mathbf R_{WB}$, Exp and Log on $SO(3)$, rotation error).
- Go2 equation reference, 01_sensors/01_imu_model.md (specific-force and rate measurement model with bias and noise).
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (the filter as implemented, including the rolling-foot term and the no-contact hold).
- [docs/overview.md](../docs/overview.md), section "Results on synthetic data".

## Notes

- The path runs along world $x$ while the yaw grows to about 1 rad at 10 s, so the synthetic robot increasingly crabs sideways; this is a valid filter test but not a realistic gait.
- Block 2's $\vartheta / (2\sin\vartheta)$ form loses accuracy near $\vartheta = \pi$; it is only used on small rotation increments.
