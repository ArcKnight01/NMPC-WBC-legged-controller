# evaluation

[`evaluation.py`](../state_estimation/evaluation.py)

## 1. Build a trajectory from odometry arrays

$$
\mathbf R_k = \mathbf R(\mathbf Q_k)
$$

$$
\mathcal T = \big\{\,(t_k,\ \mathbf p_k,\ \mathbf R_k,\ {}^{B}\mathbf v_k)\,\big\}_{k=1}^{N}
$$

- Inputs: $t_k$ (s), stamps, (N,); $\mathbf p_k$ (m), positions, (N, 3); $\mathbf Q_k$, unit quaternions $(w, x, y, z)$, (N, 4); ${}^{B}\mathbf v_k$ (m/s), base-frame linear velocity, (N, 3).
- Outputs: $\mathcal T$, trajectory with rotation matrices $\mathbf R_k = \mathbf R_{WB}$, (N, 3, 3).

<!-- CODE state_estimation/evaluation.py build_trajectory -->

```python
def build_trajectory( times : np.ndarray, positions : np.ndarray, quaternions_wxyz : np.ndarray, velocity_body : np.ndarray ) -> Trajectory:
    """
    Build a Trajectory from odometry-style arrays.

    Parameters
    ----------
    times : array_like, shape (N,)
        Stamps, s.
    positions : array_like, shape (N, 3)
        Positions.
    quaternions_wxyz : array_like, shape (N, 4)
        Orientations (w, x, y, z).
    velocity_body : array_like, shape (N, 3)
        Linear velocity, base frame.

    Returns
    -------
    Trajectory
        With rotation matrices.
    """


    # pseudo-code:
    # R_k = R( q_k ) for each quaternion ; trajectory = ( t, p, R, v_b )


    rotations = np.array( [ compute_rotation_from_quaternion( q ) for q in quaternions_wxyz ] )


    return Trajectory( np.asarray( times, float ), np.asarray( positions, float ), rotations, np.asarray( velocity_body, float ) )
```

The quaternion conversion is `ekf_core.compute_rotation_from_quaternion`, so estimate and truth share one convention.

## 2. Extract ZYX Euler angles from a rotation

$$
\mathbf R = \mathbf R_z(\psi)\,\mathbf R_y(\theta)\,\mathbf R_x(\phi)
$$

$$
\phi = \operatorname{atan2}(R_{21}, R_{22})
$$

$$
\theta = -\arcsin\big(\operatorname{clip}(R_{20}, -1, 1)\big)
$$

$$
\psi = \operatorname{atan2}(R_{10}, R_{00})
$$

- Inputs: $\mathbf R \in SO(3)$, rotation, indices $R_{rc}$ zero-based as in the code.
- Outputs: $(\phi, \theta, \psi)$ (rad), roll, pitch and yaw.

<!-- CODE state_estimation/evaluation.py compute_euler_zyx -->

```python
def compute_euler_zyx( rotation : np.ndarray ) -> np.ndarray:
    """
    Compute (roll, pitch, yaw) of R = Rz(yaw) Ry(pitch) Rx(roll).

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (3,)
        (roll, pitch, yaw), rad.
    """


    # pseudo-code:
    # roll = atan2(R21, R22) ; pitch = -asin(R20) ; yaw = atan2(R10, R00)


    return np.array( [ np.arctan2( rotation[ 2, 1 ], rotation[ 2, 2 ] ),
                       -np.arcsin( np.clip( rotation[ 2, 0 ], -1.0, 1.0 ) ),
                       np.arctan2( rotation[ 1, 0 ], rotation[ 0, 0 ] ) ] )
```

The extraction is singular at $\theta = \pm\pi/2$, far outside a walking robot's attitude.

## 3. Wrap angles into one turn about zero

$$
\operatorname{wrap}(a) = \big((a + \pi) \bmod 2\pi\big) - \pi
$$

- Inputs: $a$ (rad), angles, any shape.
- Outputs: $\operatorname{wrap}(a)$ (rad), same shape, in $[-\pi, \pi)$.

<!-- CODE state_estimation/evaluation.py compute_wrapped_angle -->

```python
def compute_wrapped_angle( angle : np.ndarray ) -> np.ndarray:
    """
    Wrap angles to (-pi, pi].

    Parameters
    ----------
    angle : array_like
        Angles, rad.

    Returns
    -------
    ndarray
        Wrapped angles, rad.
    """


    # pseudo-code:
    # a = ( a + pi ) mod 2 pi - pi


    return ( np.asarray( angle ) + np.pi ) % ( 2.0 * np.pi ) - np.pi
```

NumPy's `%` takes the sign of the divisor, so negative angles wrap correctly.

## 4. Resample a trajectory at query times

$$
\mathbf p(\tau_m) = \mathbf p_j + \frac{\tau_m - t_j}{t_{j+1} - t_j}\,\big(\mathbf p_{j+1} - \mathbf p_j\big)
$$

$$
{}^{B}\mathbf v(\tau_m) = {}^{B}\mathbf v_j + \frac{\tau_m - t_j}{t_{j+1} - t_j}\,\big({}^{B}\mathbf v_{j+1} - {}^{B}\mathbf v_j\big)
$$

$$
\mathbf R(\tau_m) = \mathbf R_{n}
$$

$$
n = \arg\min_{n' \in \{j,\ j+1\}} |\tau_m - t_{n'}|
$$

Here $t_j \le \tau_m < t_{j+1}$; outside the stamp range the end values are held.

- Inputs: $\mathcal T = (t_j, \mathbf p_j, \mathbf R_j, {}^{B}\mathbf v_j)$, source trajectory, sorted stamps; $\tau_m$ (s), query times, (M,).
- Outputs: Trajectory at $\tau_m$: $\mathbf p(\tau_m)$ (m), (M, 3); $\mathbf R(\tau_m)$, (M, 3, 3); ${}^{B}\mathbf v(\tau_m)$ (m/s), (M, 3).

<!-- CODE state_estimation/evaluation.py compute_trajectory_at -->

```python
def compute_trajectory_at( traj : Trajectory, times : np.ndarray ) -> Trajectory:
    """
    Compute a trajectory sampled at given times.

    Positions and velocities are linearly interpolated; rotations use the
    nearest sample (the estimate is dense, about 1 ms, so this costs < 1 ms
    of timing error).

    Parameters
    ----------
    traj : Trajectory
        Source trajectory.
    times : array_like, shape (M,)
        Query times, s.

    Returns
    -------
    Trajectory
        Sampled trajectory.
    """


    # pseudo-code:
    # p(t), v(t) = linear interpolation ; R(t) = R at the nearest stamp


    pos  = np.stack( [ np.interp( times, traj.times, traj.positions[ :, k ] ) for k in range( 3 ) ], 1 )
    vel  = np.stack( [ np.interp( times, traj.times, traj.velocity_body[ :, k ] ) for k in range( 3 ) ], 1 )
    idx  = np.clip( np.searchsorted( traj.times, times ), 1, len( traj.times ) - 1 )
    idx -= ( times - traj.times[ idx - 1 ] ) < ( traj.times[ idx ] - times )


    return Trajectory( np.asarray( times, float ), pos, traj.rotations[ idx ], vel )
```

Rotations take the nearest sample instead of slerp because the estimate is dense (about 1 ms), so the timing error stays below 1 ms.

## 5. Align the estimate to the truth at one instant

$$
\Delta\psi = \psi\big(\mathbf R^{gt}(t_a)\big) - \psi\big(\hat{\mathbf R}(t_a)\big)
$$

$$
\hat{\mathbf p}'_k = \mathbf R_z(\Delta\psi)\big(\hat{\mathbf p}_k - \hat{\mathbf p}(t_a)\big) + \mathbf p^{gt}(t_a)
$$

$$
\hat{\mathbf R}'_k = \mathbf R_z(\Delta\psi)\,\hat{\mathbf R}_k
$$

- Inputs: $\hat{\mathcal T} = (t_k, \hat{\mathbf p}_k, \hat{\mathbf R}_k, {}^{B}\hat{\mathbf v}_k)$, estimate in odom; $\mathcal T^{gt}$, truth in the Gazebo world; $t_a$ (s), alignment time; $\psi(\cdot)$, yaw from block 2; values at $t_a$ from block 4.
- Outputs: $\hat{\mathcal T}' = (t_k, \hat{\mathbf p}'_k, \hat{\mathbf R}'_k, {}^{B}\hat{\mathbf v}_k)$, the estimate in the ground-truth world frame, base-frame velocity unchanged.

<!-- CODE state_estimation/evaluation.py compute_aligned_trajectory -->

```python
def compute_aligned_trajectory( estimate : Trajectory, truth : Trajectory, align_time : float ) -> Trajectory:
    """
    Align the estimate to the truth at one instant (translation + yaw only).

    Parameters
    ----------
    estimate, truth : Trajectory
        Raw trajectories.
    align_time : float
        t_a, s.

    Returns
    -------
    Trajectory
        Estimate expressed in the ground-truth world frame.
    """


    # pseudo-code:
    # dpsi = yaw_gt(t_a) - yaw_est(t_a)
    # p' = Rz(dpsi) ( p - p(t_a) ) + p_gt(t_a) ; R' = Rz(dpsi) R


    est_a     = compute_trajectory_at( estimate, np.array( [ align_time ] ) )
    gt_a      = compute_trajectory_at( truth, np.array( [ align_time ] ) )
    dpsi      = compute_euler_zyx( gt_a.rotations[ 0 ] )[ 2 ] - compute_euler_zyx( est_a.rotations[ 0 ] )[ 2 ]
    rz        = compute_rotation_from_euler_zyx( dpsi, 0.0, 0.0 )
    positions = ( estimate.positions - est_a.positions[ 0 ] ) @ rz.T + gt_a.positions[ 0 ]
    rotations = np.einsum( "ij,njk->nik", rz, estimate.rotations )


    return Trajectory( estimate.times, positions, rotations, estimate.velocity_body )
```

Only translation and yaw are aligned because they are the unobservable directions of IMU plus leg odometry, as in the 4-DoF alignment of Zhang and Scaramuzza, but at a single instant rather than by least squares over the trajectory, so the errors start at zero at $t_a$.

## 6. Compute the error series over the evaluation window

$$
t_s' = \max\big(t_s,\ \hat t_1,\ t^{gt}_1\big)
$$

$$
t_e' = \min\big(t_e,\ \hat t_N,\ t^{gt}_M\big)
$$

$$
\mathbf e_{p,k} = \hat{\mathbf p}'(t_k) - \mathbf p^{gt}_k
$$

$$
\mathbf e_{v,k} = {}^{B}\hat{\mathbf v}(t_k) - {}^{B}\mathbf v^{gt}_k
$$

$$
\mathbf e_{\Theta,k} = \operatorname{wrap}\big(\Theta(\hat{\mathbf R}'(t_k)) - \Theta(\mathbf R^{gt}_k)\big)
$$

These are evaluated at the truth stamps $t_k \in [t_s', t_e']$, with the estimate aligned at $t_s'$ (block 5) and resampled at $t_k$ (block 4), and reported against $t_k - t_s'$.

- Inputs: $\hat{\mathcal T}$, raw estimate in odom; $\mathcal T^{gt}$, raw truth in the world; $t_s, t_e$ (s), requested window; $\Theta(\mathbf R) = (\phi, \theta, \psi)$ from block 2.
- Outputs: Error series at the truth stamps: $\mathbf e_{p,k}$ (m), world frame, (K, 3); $\mathbf e_{v,k}$ (m/s), base frame, (K, 3); $\mathbf e_{\Theta,k}$ (rad), roll, pitch, yaw, (K, 3); the windowed truth and the resampled aligned estimate.

<!-- CODE state_estimation/evaluation.py compute_error_series -->

```python
def compute_error_series( estimate : Trajectory, truth : Trajectory, t_start : float, t_end : float ) -> ErrorSeries:
    """
    Align at t_start and compute errors on the truth samples in [t_start, t_end].

    Parameters
    ----------
    estimate, truth : Trajectory
        Raw trajectories (estimate in odom, truth in world).
    t_start, t_end : float
        Evaluation window, s. Clipped to the overlap of both trajectories.

    Returns
    -------
    ErrorSeries
        Errors at each ground-truth sample.
    """


    # pseudo-code:
    # window = [ t_start, t_end ] clipped to both ; align at t_start
    # e_p = p_est - p_gt ; e_v = v_est - v_gt ; e_euler = wrap( euler_est - euler_gt )


    t_start   = max( t_start, estimate.times[ 0 ], truth.times[ 0 ] )
    t_end     = min( t_end, estimate.times[ -1 ], truth.times[ -1 ] )
    aligned   = compute_aligned_trajectory( estimate, truth, t_start )
    mask      = ( truth.times >= t_start ) & ( truth.times <= t_end )
    gt        = Trajectory( truth.times[ mask ], truth.positions[ mask ], truth.rotations[ mask ], truth.velocity_body[ mask ] )
    est       = compute_trajectory_at( aligned, gt.times )
    euler_est = np.array( [ compute_euler_zyx( r ) for r in est.rotations ] )
    euler_gt  = np.array( [ compute_euler_zyx( r ) for r in gt.rotations ] )


    return ErrorSeries( times               = gt.times - t_start,
                        position_error      = est.positions - gt.positions,
                        velocity_error_body = est.velocity_body - gt.velocity_body,
                        euler_error         = compute_wrapped_angle( euler_est - euler_gt ),
                        truth               = gt,
                        estimate            = est )
```

Velocity errors are compared in each trajectory's own base frame, so a heading error does not leak into them.

## 7. Sum the horizontal path length

**Analytical (continuous).**

$$
L = \int_{t_0}^{t_N} \lVert\dot{\mathbf p}_{xy}(t)\rVert\,dt
$$

**Discrete (as computed, chord sum on a grid of period $h$).**

$$
\tau_m = t_0 + m\,h
$$

$$
L = \sum_m \big\lVert \mathbf p_{xy}(\tau_{m+1}) - \mathbf p_{xy}(\tau_m) \big\rVert
$$

The grid ends with $t_N$ when the last full step stops short of it, and $\mathbf p_{xy}(\tau_m)$ is linearly interpolated.

- Inputs: $t_k$ (s), stamps, (N,); $\mathbf p_k$ (m), positions, (N, 3); $h$ (s), grid period, default 0.5.
- Outputs: $L$ (m), horizontal path length; 0 for fewer than two samples.

<!-- CODE state_estimation/evaluation.py compute_path_length -->

```python
def compute_path_length( times : np.ndarray, positions : np.ndarray, period : float = PATH_SAMPLE_PERIOD ) -> float:
    """
    Compute the horizontal path length, summed over samples spaced by `period`.

    Parameters
    ----------
    times : array_like, shape (N,)
        Stamps, s.
    positions : array_like, shape (N, 3)
        Positions, m.
    period : float
        Sampling period of the path, s.

    Returns
    -------
    float
        sum_k |p_xy(t_k+1) - p_xy(t_k)|, t_k = t_0 + k * period, m.
    """


    # pseudo-code:
    # grid = t_0, t_0 + h, ... (+ t_N) ; L = sum_k | p_xy(grid_k+1) - p_xy(grid_k) |


    if len( times ) < 2:
        return 0.0


    grid = np.arange( times[ 0 ], times[ -1 ] + ENDPOINT_TOLERANCE, period )
    if times[ -1 ] - grid[ -1 ] > ENDPOINT_TOLERANCE:
        grid = np.append( grid, times[ -1 ] )  # keep the final partial interval
    xy = np.stack( [ np.interp( grid, times, positions[ :, k ] ) for k in range( 2 ) ], 1 )


    return float( np.sum( np.linalg.norm( np.diff( xy, axis = 0 ), axis = 1 ) ) )
```

With $h = 0.5$ s, about one gait cycle, lateral body sway does not count as distance; at 10 Hz it gave 2.76 m of path for 2.06 m of displacement (REPORT.md, Phase 3).

## 8. Compute the summary metrics

$$
\epsilon_L = 100\,\frac{\hat L - L^{gt}}{L^{gt}}
$$

$$
\epsilon_s = 100\left(\frac{\operatorname{mean}_k \lVert{}^{B}\hat{\mathbf v}_{xy,k}\rVert}{\operatorname{mean}_k \lVert{}^{B}\mathbf v^{gt}_{xy,k}\rVert} - 1\right)
$$

$$
\epsilon_{\parallel} = 100\left(\frac{\operatorname{mean}_{k \in \mathcal K} \big({}^{B}\hat{\mathbf v}_{xy,k} \cdot \mathbf u_k\big)}{\operatorname{mean}_{k \in \mathcal K} \lVert{}^{B}\mathbf v^{gt}_{xy,k}\rVert} - 1\right)
$$

$$
\mathrm{RMS}_{xy} = \sqrt{\frac1K \sum_k \lVert\mathbf e_{p,xy,k}\rVert^2}
$$

$$
\mathrm{RMSE}_v = \sqrt{\frac1K \sum_k \lVert\mathbf e_{v,k}\rVert^2}
$$

$$
\mathrm{RMS}_\phi = \sqrt{\frac1K \sum_k e_{\phi,k}^2}
$$

Here $\mathbf u_k = {}^{B}\mathbf v^{gt}_{xy,k} / \lVert{}^{B}\mathbf v^{gt}_{xy,k}\rVert$ over the moving samples $\mathcal K = \{k : \lVert{}^{B}\mathbf v^{gt}_{xy,k}\rVert > 0.02\ \text{m/s}\}$; the same RMS form gives the per-axis velocity, pitch and yaw figures, and the final and maximum values are taken over $k$.

- Inputs: Error series of block 6: $\mathbf e_{p,k}$ (m), $\mathbf e_{v,k}$ (m/s), $\mathbf e_{\Theta,k}$ (converted to degrees), the windowed truth and aligned estimate; $\hat L, L^{gt}$ (m), path lengths from block 7.
- Outputs: Metric dictionary: duration (s); path lengths and net displacements (m); $\epsilon_L$, $\epsilon_s$, $\epsilon_\parallel$ (%); final 3-D, horizontal and vertical position error, RMS and max horizontal error (m); final horizontal error as % of distance; velocity RMSE, 3-D and per axis (m/s); roll and pitch RMS and max, yaw final, max and RMS (deg); minimum truth height (m).

<!-- CODE state_estimation/evaluation.py compute_metrics -->

```python
def compute_metrics( errors : ErrorSeries ) -> dict:
    """
    Compute the summary metrics of an ErrorSeries.

    Parameters
    ----------
    errors : ErrorSeries
        Errors over the evaluation window.

    Returns
    -------
    dict
        Final position error (3D, horizontal, vertical), RMS and max horizontal
        error, distance walked by truth and estimate with the percentage
        difference ((est - gt) / gt * 100; negative = under-reads, the team's
        figure for the controller estimator is about -20 %), velocity RMSE
        (3D and per axis, base frame), roll/pitch RMS and max, final and max
        yaw error. Angles in degrees. Also the mean horizontal speed error
        (mean |v_xy| est / mean |v_xy| truth - 1, %), which, unlike path length,
        is not inflated by the body's lateral sway, and the projected speed
        error (estimate velocity projected on the true velocity direction),
        which estimate noise cannot inflate either.
    """


    # pseudo-code:
    # L_gt, L_est = path lengths ; dist % = ( L_est - L_gt ) / L_gt
    # speed % = mean |v_est| / mean |v_gt| - 1 ; projected % = mean( v_est . v_gt / |v_gt| ) / mean |v_gt| - 1
    # RMS / max / final of the position, velocity and attitude errors


    pe, ve, ee = errors.position_error, errors.velocity_error_body, np.degrees( errors.euler_error )
    gt, est    = errors.truth, errors.estimate
    dist_gt    = compute_path_length( gt.times, gt.positions )
    dist_est   = compute_path_length( est.times, est.positions )
    horiz      = np.linalg.norm( pe[ :, :2 ], axis = 1 )
    speed_gt   = float( np.mean( np.linalg.norm( gt.velocity_body[ :, :2 ], axis = 1 ) ) )
    speed_est  = float( np.mean( np.linalg.norm( est.velocity_body[ :, :2 ], axis = 1 ) ) )


    # projected speed: mean(v_est . v_gt / |v_gt|) / mean(|v_gt|); estimate noise orthogonal
    # to the true motion cannot inflate it, unlike mean |v_est| (see REPORT.md Task B)
    gt_xy   = gt.velocity_body[ :, :2 ]
    gt_norm = np.linalg.norm( gt_xy, axis = 1 )
    moving  = gt_norm > MOVING_SPEED
    proj    = np.sum( est.velocity_body[ moving, :2 ] * gt_xy[ moving ], axis = 1 ) / gt_norm[ moving ]


    return { "duration_s"               : float( errors.times[ -1 ] ),
             "dist_gt_m"                : dist_gt,
             "dist_est_m"               : dist_est,
             "dist_error_pct"           : float( ( dist_est - dist_gt ) / dist_gt * 100.0 ) if dist_gt > MIN_DISTANCE else float( "nan" ),
             "speed_error_pct"          : ( speed_est / speed_gt - 1.0 ) * 100.0 if speed_gt > MIN_SPEED else float( "nan" ),
             "proj_speed_error_pct"     : ( float( np.mean( proj ) ) / float( np.mean( gt_norm[ moving ] ) ) - 1.0 ) * 100.0
                                          if speed_gt > MIN_SPEED and np.any( moving ) else float( "nan" ),
             "net_disp_gt_m"            : float( np.linalg.norm( gt.positions[ -1, :2 ] - gt.positions[ 0, :2 ] ) ),
             "net_disp_est_m"           : float( np.linalg.norm( est.positions[ -1, :2 ] - est.positions[ 0, :2 ] ) ),
             "final_pos_err_m"          : float( np.linalg.norm( pe[ -1 ] ) ),
             "final_xy_err_m"           : float( horiz[ -1 ] ),
             "final_z_err_m"            : float( pe[ -1, 2 ] ),
             "rms_xy_err_m"             : float( np.sqrt( np.mean( horiz**2 ) ) ),
             "max_xy_err_m"             : float( np.max( horiz ) ),
             "final_xy_err_pct_of_dist" : float( horiz[ -1 ] / dist_gt * 100.0 ) if dist_gt > MIN_DISTANCE else float( "nan" ),
             "vel_rmse_mps"             : float( np.sqrt( np.mean( np.sum( ve**2, axis = 1 ) ) ) ),
             "vel_rmse_x_mps"           : float( np.sqrt( np.mean( ve[ :, 0 ] ** 2 ) ) ),
             "vel_rmse_y_mps"           : float( np.sqrt( np.mean( ve[ :, 1 ] ** 2 ) ) ),
             "vel_rmse_z_mps"           : float( np.sqrt( np.mean( ve[ :, 2 ] ** 2 ) ) ),
             "roll_rms_deg"             : float( np.sqrt( np.mean( ee[ :, 0 ] ** 2 ) ) ),
             "pitch_rms_deg"            : float( np.sqrt( np.mean( ee[ :, 1 ] ** 2 ) ) ),
             "roll_max_deg"             : float( np.max( np.abs( ee[ :, 0 ] ) ) ),
             "pitch_max_deg"            : float( np.max( np.abs( ee[ :, 1 ] ) ) ),
             "yaw_final_deg"            : float( ee[ -1, 2 ] ),
             "yaw_max_deg"              : float( np.max( np.abs( ee[ :, 2 ] ) ) ),
             "yaw_rms_deg"              : float( np.sqrt( np.mean( ee[ :, 2 ] ** 2 ) ) ),
             "min_gt_height_m"          : float( np.min( gt.positions[ :, 2 ] ) ) }
```

Negative percentages mean the estimate under-reads; they are NaN when $L^{gt} < 0.2$ m or the mean truth speed is below 0.05 m/s, and for distance REPORT.md Task B recommends $\epsilon_L$ over $\epsilon_s$, which estimate noise inflates.

## 9. Choose the evaluation window from the drive segments

$$
[t_s, t_e] = \big[t_0^{\mathrm{stand}} + \tau_s,\ t_1^{\mathrm{stand}}\big]
$$

$$
[t_s, t_e] = \big[t_0^{\mathrm{trot\_in\_place}} + \tau_s,\ t_0^{\mathrm{trot\_stop}}\big]
$$

The first applies to standing runs (a `stand` segment exists), the second to walking runs, with $t_e$ the end of the last segment if there is no `trot_stop`.

- Inputs: Segments, list of (name, $t_0$, $t_1$) in stamp time (s) from `bag_reader.get_segment_intervals`; $\tau_s$ (s), settle time skipped at the start, default 1.
- Outputs: $(t_s, t_e)$ (s), the evaluation window in stamp time.

<!-- CODE state_estimation/evaluation.py get_evaluation_window -->

```python
def get_evaluation_window( segments : list[ tuple[ str, float, float ] ], settle : float = 1.0 ) -> tuple[ float, float ]:
    """
    Get the evaluation window from the driver's segments.

    Parameters
    ----------
    segments : list[ tuple[ str, float, float ] ]
        (name, start, end) in stamp time, as from bag_reader.get_segment_intervals.
    settle : float
        Time skipped after the window's first segment starts, s.

    Returns
    -------
    tuple[ float, float ]
        (t_start, t_end). Standing runs: the "stand" segment. Walking runs:
        from "trot_in_place" (robot up and trotting) to the start of
        "trot_stop". The stop and stand-down are excluded: they exercise the
        controller's stop behavior, not the estimator, and the robot sometimes
        stumbles there.
    """


    # pseudo-code:
    # stand runs: [ stand.start + settle, stand.end ]
    # walking runs: [ trot_in_place.start + settle, trot_stop.start ]


    by_name = { name : ( start, end ) for name, start, end in segments }
    if "stand" in by_name:
        start, end = by_name[ "stand" ]
        return start + settle, end


    start = by_name[ "trot_in_place" ][ 0 ] + settle
    end   = by_name[ "trot_stop" ][ 0 ] if "trot_stop" in by_name else segments[ -1 ][ 2 ]


    return start, end
```

The stop and stand-down are excluded because they exercise the controller's stop behaviour, not the estimator, and the robot sometimes stumbles there.

## Compute the normalized estimation error squared (NEES)

<a id="compute-normalized-estimation-error-squared-pseudocode"></a>

[eq:se-normalized-estimation-error](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/04_reference_diagnostics.md#eq:se-normalized-estimation-error) · [`state_estimation.evaluation.compute_normalized_estimation_error_squared()`](../state_estimation/evaluation.py) · Exact · wired 2026-12-09.

$$
\epsilon = \mathbf e^\top\mathbf P^{-1}\mathbf e,\qquad \mathbf e = (\mathbf p - \hat{\mathbf p},\ \mathrm{Log}(\hat{\mathbf R}^\top\mathbf R))
$$

- Inputs: $\mathbf e$ (n,), $\mathbf P$ (n, n).
- Outputs: $\epsilon$ (evaluation only: needs ground truth).

<!-- CODE state_estimation/evaluation.py compute_normalized_estimation_error_squared -->
```python
def compute_normalized_estimation_error_squared( error : np.ndarray, covariance : np.ndarray ) -> float:
    """
    Compute the NEES of an estimation error against the filter's covariance (evaluation only: the error needs ground truth).

    Parameters
    ----------
    error : array_like, shape (n,)
        e = x_true boxminus x_hat, e.g. ( p_true - p_hat, Log( R_hat^T R_true ) ).
    covariance : array_like, shape (n, n)
        P of the same components.

    Returns
    -------
    float
        epsilon = e^T P^-1 e; chi^2_n distributed for a consistent filter (mean n).
    """


    # Reference: eq:se-normalized-estimation-error
    # Companion: ../pseudocode/evaluation.md#compute-normalized-estimation-error-squared-pseudocode
    # pseudo-code:
    # epsilon = e^T P^-1 e


    return float( error @ np.linalg.solve( covariance, error ) )
```

Check (pass 3, pseudocode against eq:se-normalized-estimation-error; pass 5, code against the pseudocode): exact.

## Sources

- Z. Zhang and D. Scaramuzza, A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry, Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems (IROS), pp. 7244–7251, 2018.
- Go2 equation reference, 00_foundations/01_notation_and_frames.md (frames, $\mathbf R_{WB}$, Exp and Log on $SO(3)$, rotation error).
- [REPORT.md](../REPORT.md), sections "Phase 3: evaluation runs" (metrics and window) and "Task B: the systematic distance under-read" (hypothesis 7 and the projected speed error).
- [docs/overview.md](../docs/overview.md), section "Evaluation workflow".

## Notes

- The docstring of block 3 says $(-\pi, \pi]$, but the expression returns $[-\pi, \pi)$ ($\pi$ maps to $-\pi$); harmless for RMS and max, but the docstring and the code disagree.
- Attitude errors are differences of Euler angles, not $\mathrm{Log}(\mathbf R^{gt\top}\hat{\mathbf R})$; the two agree only for small roll and pitch.
- The fall and stumble cut-off described in REPORT.md Phase 3 (truth height below 0.25 m) is not in block 9; it is applied in `tools/evaluate_run.py`.
