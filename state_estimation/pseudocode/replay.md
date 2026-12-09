# replay

[`replay.py`](../state_estimation/replay.py)

## 1. Find the latest sample at or before each query time

$$
j_k = \max\{\, j : t_j \le \tau_k \,\}
$$

- Inputs: $t_j$ (s), sorted sample stamps, (M,); $\tau_k$ (s), query stamps, (N,).
- Outputs: $j_k$, zero-based sample index for each query, (N,) int, $-1$ when no sample is at or before $\tau_k$.

<!-- CODE state_estimation/replay.py get_latest_indices -->

```python
def get_latest_indices( sample_times : np.ndarray, query_times : np.ndarray ) -> np.ndarray:
    """
    Get the index of the latest sample at or before each query time.

    Parameters
    ----------
    sample_times : array_like, shape (M,)
        Sorted sample stamps, s.
    query_times : array_like, shape (N,)
        Query stamps, s.

    Returns
    -------
    ndarray of int, shape (N,)
        idx_k = max{ j : t_j <= q_k }, or -1 if none.
    """


    # pseudo-code:
    # idx_k = max{ j : t_j <= q_k }


    return np.searchsorted( sample_times, query_times, side = "right" ) - 1
```

Using `side = \"right\"` makes a sample with exactly the query stamp available, a zero-order hold with no interpolation, as the live node sees its latest message.

## 2. Align the joint, kinematics and force inputs to the IMU samples

$$
\mathbf s_{i,k} = FK_i^{B}\big(\mathbf q_{j,\,j_k}\big)
$$

$$
\boldsymbol\omega^{\mathrm{rel}}_{i,k} = \mathbf J_{\omega,i}\big(\mathbf q_{j,\,j_k}\big)\,\dot{\mathbf q}_{j,\,j_k}
$$

$$
f_{i,k} = \big\lVert \mathbf f_{i,\,m_{i,k}} \big\rVert
$$

$$
a_{i,k} = t_k - t^{f}_{i,\,m_{i,k}}
$$

Here $j_k$ and $m_{i,k}$ are the latest joint-state and foot-$i$ force indices at IMU stamp $t_k$ (block 1); where none exists $\mathbf s_{i,k} = \mathbf 0$, $f_{i,k} = 0$ and $a_{i,k} = \infty$.

- Inputs: Run log: IMU stamps $t_k$ (s), specific force $\tilde{\mathbf a}_k$ (m/s²), rate $\tilde{\boldsymbol\omega}_k$ (rad/s), orientation quaternions; joint angles $\mathbf q_j$ (rad) and rates $\dot{\mathbf q}_j$ (rad/s, optional) at their stamps; foot force vectors $\mathbf f_i$ (N) at stamps $t^f_i$ (s); the Pinocchio leg model; $t_{\mathrm{end}}$ (s), optional cut-off.
- Outputs: Inputs per IMU sample: $t_k$, (N,); $\tilde{\mathbf a}_k$, $\tilde{\boldsymbol\omega}_k$, (N, 3); quaternions, (N, 4); $\mathbf s_{i,k}$ (m), base frame, (N, 4, 3); $f_{i,k}$ (N), (N, 4); $a_{i,k}$ (s), force age, (N, 4); joints-available flags, (N,); $\boldsymbol\omega^{\mathrm{rel}}_{i,k}$ (rad/s), (N, 4, 3), or none without recorded joint rates.

<!-- CODE state_estimation/replay.py build_replay_inputs -->

```python
def build_replay_inputs( run : Any, kinematics : Any, t_end : float | None = None ) -> ReplayInputs:
    """
    Build per-IMU-sample inputs from a bag_reader.RunLog.

    Parameters
    ----------
    run : bag_reader.RunLog
        Recorded sensors (typed Any: this core module does not import the ROS bag reader).
    kinematics : robot_model.urdf_model.LegKinematicsModel
        Loaded Pinocchio model.
    t_end : float, optional
        Ignore IMU samples after this stamp.

    Returns
    -------
    ReplayInputs
        Inputs aligned to the IMU samples.
    """


    # pseudo-code:
    # for each IMU stamp t: latest joint state -> FK feet, leg Jacobians (and foot angular and linear velocities, if recorded) ;
    #                       latest force per foot -> |f|, age = t - t_f


    keep  = np.ones( len( run.imu_times ), dtype = bool ) if t_end is None else run.imu_times <= t_end
    times = run.imu_times[ keep ]


    joint_idx = get_latest_indices( run.joint_times, times )
    fk_cache  = {}
    feet      = np.zeros( ( len( times ), NUM_FEET, 3 ) )
    for k, j in enumerate( joint_idx ):
        if j < 0:
            continue
        if j not in fk_cache:
            fk_cache[ j ] = compute_foot_positions_body( kinematics, dict( zip( run.joint_names, run.joint_positions[ j ] ) ) )
        feet[ k ] = fk_cache[ j ]


    jacobian_cache = {}
    jacobians      = np.zeros( ( len( times ), NUM_FEET, 3, 3 ) )
    for k, j in enumerate( joint_idx ):
        if j < 0:
            continue
        if j not in jacobian_cache:
            jacobian_cache[ j ] = compute_leg_jacobians_body( kinematics, dict( zip( run.joint_names, run.joint_positions[ j ] ) ) )
        jacobians[ k ] = jacobian_cache[ j ]


    has_joint_velocities = run.joint_velocities is not None
    velocity_cache       = {}
    foot_velocities      = np.zeros( ( len( times ), NUM_FEET, 3 ) ) if has_joint_velocities else None
    for k, j in enumerate( joint_idx if has_joint_velocities else [] ):
        if j < 0:
            continue
        if j not in velocity_cache:
            velocity_cache[ j ] = compute_foot_velocities_body( kinematics,
                                                                dict( zip( run.joint_names, run.joint_positions[ j ] ) ),
                                                                dict( zip( run.joint_names, run.joint_velocities[ j ] ) ) )
        foot_velocities[ k ] = velocity_cache[ j ]


    omega_cache          = {}
    omega                = np.zeros( ( len( times ), NUM_FEET, 3 ) ) if has_joint_velocities else None
    for k, j in enumerate( joint_idx if has_joint_velocities else [] ):
        if j < 0:
            continue
        if j not in omega_cache:
            omega_cache[ j ] = compute_foot_angular_velocities_body( kinematics,
                                                                     dict( zip( run.joint_names, run.joint_positions[ j ] ) ),
                                                                     dict( zip( run.joint_names, run.joint_velocities[ j ] ) ) )
        omega[ k ] = omega_cache[ j ]


    mags = np.zeros( ( len( times ), NUM_FEET ) )
    age  = np.full( ( len( times ), NUM_FEET ), np.inf )
    for i in range( NUM_FEET ):
        if len( run.force_times[ i ] ) == 0:
            continue
        idx            = get_latest_indices( run.force_times[ i ], times )
        ok             = idx >= 0
        mags[ ok, i ]  = np.linalg.norm( run.force_vectors[ i ][ idx[ ok ] ], axis = 1 )
        age[ ok, i ]   = times[ ok ] - run.force_times[ i ][ idx[ ok ] ]


    return ReplayInputs( times                        = times,
                         accel                        = run.imu_accel[ keep ],
                         gyro                         = run.imu_gyro[ keep ],
                         quaternions_wxyz             = run.imu_quaternions_wxyz[ keep ],
                         foot_positions_body          = feet,
                         force_magnitudes             = mags,
                         force_age                    = age,
                         joints_available             = joint_idx >= 0,
                         foot_angular_velocities_body = omega,
                         leg_jacobians_body           = jacobians,
                         foot_velocities_body         = foot_velocities )
```

Forward kinematics is cached per joint-state index because the 1 kHz IMU reuses each joint sample several times; see [forward_kinematics](forward_kinematics.md) for $FK$ and $\mathbf J_\omega$.

## 3. Run the filter over the precomputed inputs

$$
c_{i,k} = \big[f_{i,k} > f_{\mathrm{th}}\big]
$$

$$
\Delta t_k = t_k - t_{k'}
$$

$$
\mathbf v_{c,i} = \big(\tilde{\boldsymbol\omega}_k - \hat{\mathbf b}_g + \boldsymbol\omega^{\mathrm{rel}}_{i,k}\big) \times \big(r\,\hat{\mathbf R}^\top\mathbf e_z\big)
$$

$$
\hat{\mathbf d}_i \leftarrow \hat{\mathbf d}_i + c_{i,k}\,\hat{\mathbf R}\,\mathbf v_{c,i}\,\Delta t_k
$$

$$
\hat{\mathbf x}_k = \operatorname{update}\big(\hat{\mathbf x}_{k'},\ \tilde{\mathbf a}_k,\ \tilde{\boldsymbol\omega}_k,\ \mathbf s_{\cdot,k},\ \mathbf c_k,\ \Delta t_k\big)
$$

$$
\mathcal T \ni \big(t_k,\ \hat{\mathbf p},\ \hat{\mathbf R},\ \hat{\mathbf R}^\top\hat{\mathbf v}\big)
$$

Here $k'$ is the previously processed sample; a sample is skipped when its joints are missing, when a force is older than the timeout (or all feet are set to stance instead, if requested), off the decimation stride, or when $\Delta t_k \le 0$ or $\Delta t_k > 0.1$ s; the first sample initializes $\hat{\mathbf x}$, the rolling shift runs only for $r > 0$, and once no foot has been in stance for longer than the hold time the state is rebuilt from the IMU orientation and the kinematics instead of updated.

- Inputs: Inputs of block 2; EKF noise parameters; $f_{\mathrm{th}}$ (N), contact threshold, default 15; force timeout (s), default 0.05; assume-stance flag; IMU decimation (int); $r$ (m), rolling foot radius, 0 = off; no-contact hold time (s), 0 = off; orientation source (filter, IMU tilt or full IMU orientation).
- Outputs: $\mathcal T$, estimate after every processed IMU sample: $t_k$ (s); $\hat{\mathbf p}$ (m), odom; $\hat{\mathbf R} = \hat{\mathbf R}_{WB}$; ${}^{B}\hat{\mathbf v} = \hat{\mathbf R}^\top\hat{\mathbf v}$ (m/s), base frame.

<!-- CODE state_estimation/replay.py run_replay -->

```python
def run_replay( inputs                      : ReplayInputs,
                noise                       : EkfNoise,
                foot_force_threshold        : float = 15.0,
                foot_force_timeout          : float = 0.05,
                assume_stance_without_force : bool  = False,
                imu_decimation              : int   = 1,
                rolling_foot_radius         : float = 0.0,
                no_contact_hold_time        : float = 0.0,
                orientation_source          : OrientationSource = OrientationSource.FILTER,
                imu_propagation             : str   = "at_tick",
                kinematic_update            : str   = "all",
                imu_decimation_mode         : str   = "count",
                imu_period                  : float = 0.001,
                joint_position_noise        : float = 0.01,
                joint_velocity_noise        : float = 0.05,
                slip_velocity_noise         : float = 0.15,
                slip_gate                   : float = 7.81,
                diagnostics                 : list | None = None ) -> Trajectory:
    """
    Run the filter over precomputed inputs.

    Parameters
    ----------
    inputs : ReplayInputs
        From build_replay_inputs.
    noise : EkfNoise
        Noise parameters to evaluate.
    foot_force_threshold, foot_force_timeout, assume_stance_without_force, imu_decimation, rolling_foot_radius, no_contact_hold_time
        Same meaning as the node parameters (0 turns the last two off). The
        rolling-foot term needs inputs.foot_angular_velocities_body.
    orientation_source : OrientationSource
        Same as the node parameter: FILTER (default), IMU_TILT or IMU_FULL.
    imu_propagation, kinematic_update, imu_decimation_mode, imu_period
        Same as the node parameters. The defaults ( at_tick, all, count ) are
        the node's behaviour before 2026-12-09; pass every_sample, stance and
        stamp to mirror the node now.
    joint_position_noise, joint_velocity_noise, slip_velocity_noise, slip_gate
        Same as the node parameters (kinematic_update stance).
    diagnostics : list, optional
        When given, one ( t, NIS_kin, dof_kin, valid_flags, P_pose ) tuple is
        appended per tick with kinematic_update stance; P_pose is the 6 x 6
        ( position, rotation ) covariance, for the NEES against ground truth.

    Returns
    -------
    Trajectory
        Estimate after every correction tick (pose in odom, velocity in
        the base frame), the same quantities the node publishes.
    """


    # pseudo-code:
    # for each IMU sample k with joints available:
    #     contact = |f| > threshold, unless any foot's force is missing/stale
    #     every_sample: dt = t_k - t_last ; skip if dt <= 0 ; dt > MAX_DT restarts the tick time ; x = apply_imu_prediction( x, imu_k, contact, dt )
    #     tick = first sample, or is_imu_sample_due( t_k, t_tick, N, T ) ( stamp ), or every Nth sample ( count ); not a tick: next
    #     first: init ; else dt_tick = t_k - t_tick ; skip if dt_tick <= 0 or dt_tick > MAX_DT
    #     if no stance foot for longer than the hold time: x = reinitialized( x, R_imu, s_k ) ; output ; next
    #     if r > 0: v_c = rolling centre velocity( w_m - b_g, w_rel_k, R, r ) ; d_i += R v_c,i dt for stance feet
    #     stance: ( at_tick: x = apply_imu_prediction( x, imu_k, contact, dt_tick ) )
    #             c_valid = get_valid_stance_flags( x, w_m, s_k, r_dot_k, J_k, contact ) ; R_KF = compute_kinematics_measurement_noise( J_k )
    #             x, eta, m = correct_state_at_tick( x, s_k, c_valid, c_valid_prev, R_KF [, R_imu_k, orientation_source] )
    #     all:    at_tick: x = update_state_estimate( x, imu_k, s_k, contact, dt_tick [, R_imu_k, orientation_source] )
    #             every_sample: x = update_state_with_kinematics( x, s_k ) [, update_state_with_imu_orientation( x, R_imu_k ) ]


    if imu_propagation not in ( "every_sample", "at_tick" ) or kinematic_update not in ( "stance", "all" ) or imu_decimation_mode not in ( "count", "stamp" ):
        raise ValueError( "imu_propagation every_sample | at_tick, kinematic_update stance | all, imu_decimation_mode count | stamp" )
    is_every_sample   = imu_propagation == "every_sample"
    state             = None
    last_time         = None
    last_tick_time    = None
    last_contact_time = None
    previous_valid    = np.zeros( NUM_FEET, dtype = bool )
    count             = 0
    out_t, out_p, out_r, out_v = [], [], [], []
    for k in range( len( inputs.times ) ):
        if not inputs.joints_available[ k ]:
            continue

        # contact = |f| > threshold, unless any foot's force is missing/stale
        if np.any( inputs.force_age[ k ] > foot_force_timeout ):
            if not assume_stance_without_force:
                continue
            contact = np.ones( NUM_FEET, dtype = bool )
        else:
            contact = is_foot_in_stance( inputs.force_magnitudes[ k ], foot_force_threshold )
        count += 1
        stamp  = inputs.times[ k ]
        if state is not None and is_every_sample:
            dt = stamp - last_time
            if dt <= 0.0:
                continue
            last_time = stamp
            if dt > MAX_DT:
                last_tick_time = stamp
                continue
            state = apply_imu_prediction( state, inputs.accel[ k ], inputs.gyro[ k ], contact, dt, noise )
        is_tick = ( state is None or ( stamp - last_tick_time >= ( imu_decimation - 0.5 ) * imu_period if imu_decimation_mode == "stamp"
                                       else count % imu_decimation == 0 ) )   # stamp: is_imu_sample_due of the node
        if not is_tick:
            continue


        if state is None:
            quat              = inputs.quaternions_wxyz[ k ]
            rotation          = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else np.eye( 3 )
            state             = get_initial_state( rotation, inputs.foot_positions_body[ k ], noise )
            last_time         = stamp
            last_tick_time    = stamp
            last_contact_time = stamp
            continue
        dt             = stamp - last_tick_time
        last_tick_time = stamp
        if not is_every_sample:
            last_time = stamp
        if dt <= 0.0 or dt > MAX_DT:
            continue


        if np.any( contact ):
            last_contact_time = stamp
        if no_contact_hold_time > 0.0 and stamp - last_contact_time > no_contact_hold_time:
            quat     = inputs.quaternions_wxyz[ k ]
            rotation = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else state.rotation
            state    = get_reinitialized_state( state, rotation, inputs.foot_positions_body[ k ], noise )
            out_t.append( stamp )
            out_p.append( state.position )
            out_r.append( state.rotation )
            out_v.append( state.rotation.T @ state.velocity )
            continue


        if rolling_foot_radius > 0.0:
            foot_center_velocities = compute_rolling_foot_center_velocities_body( inputs.gyro[ k ] - state.gyro_bias,
                                                                                  inputs.foot_angular_velocities_body[ k ],
                                                                                  state.rotation,
                                                                                  rolling_foot_radius )
            state                  = apply_rolling_foot_motion( state, foot_center_velocities, contact, dt )


        rotation_measured = compute_rotation_from_quaternion( inputs.quaternions_wxyz[ k ] ) if orientation_source != OrientationSource.FILTER else None
        if kinematic_update == "stance":
            if not is_every_sample:
                state = apply_imu_prediction( state, inputs.accel[ k ], inputs.gyro[ k ], contact, dt, noise )
            foot_velocities = ( inputs.foot_velocities_body[ k ] if inputs.foot_velocities_body is not None
                                else np.zeros( ( NUM_FEET, 3 ) ) )
            valid_flags     = get_valid_stance_flags( state, inputs.gyro[ k ], inputs.foot_positions_body[ k ], foot_velocities,
                                                      inputs.leg_jacobians_body[ k ], contact, joint_velocity_noise, slip_velocity_noise, slip_gate )
            kinematic_noise = compute_kinematics_measurement_noise( inputs.leg_jacobians_body[ k ], noise.kinematics_noise, joint_position_noise )
            state, nis, dof = correct_state_at_tick( state, inputs.foot_positions_body[ k ], valid_flags, previous_valid, kinematic_noise, noise,
                                                     rotation_measured, orientation_source )
            previous_valid  = valid_flags
            if diagnostics is not None:
                pose_rows = np.r_[ np.arange( ERROR_DIM )[ IDX_P ], np.arange( ERROR_DIM )[ IDX_TH ] ]
                diagnostics.append( ( stamp, nis, dof, valid_flags, state.covariance[ np.ix_( pose_rows, pose_rows ) ] ) )
        elif not is_every_sample:
            state = update_state_estimate( state, inputs.accel[ k ], inputs.gyro[ k ], inputs.foot_positions_body[ k ], contact, dt, noise,
                                           rotation_measured, orientation_source )
        else:
            state = update_state_with_kinematics( state, inputs.foot_positions_body[ k ], noise )   # already propagated: corrections only
            if orientation_source != OrientationSource.FILTER and rotation_measured is not None:
                state = update_state_with_imu_orientation( state, rotation_measured, orientation_source, noise )
        out_t.append( stamp )
        out_p.append( state.position )
        out_r.append( state.rotation )
        out_v.append( state.rotation.T @ state.velocity )


    return Trajectory( np.array( out_t ), np.array( out_p ), np.array( out_r ), np.array( out_v ) )
```

It mirrors `state_estimation_node` except that it never drops IMU samples, and on the same bag it matches the live node closely (velocity RMSE 0.0276 against 0.0281 m/s, REPORT.md Phase 4); the filter step itself is in [ekf_core](ekf_core.md).

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU, Proc. Robotics: Science and Systems (RSS), Sydney, pp. 17–24, 2012, doi:10.15607/RSS.2012.VIII.003.
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (the filter as implemented, including the rolling-foot term and the no-contact hold).
- [REPORT.md](../REPORT.md), section "Phase 4: tuning", subsection "Replay tool".
- [state_estimation_node](state_estimation_node.md), the live node this replay mirrors.

## Notes

- A sample skipped for a stale force does not advance $t_{k'}$, so the next $\Delta t_k$ spans the gap and is discarded if it exceeds 0.1 s.
- The decimation counter counts only samples that passed the joint and force checks.
