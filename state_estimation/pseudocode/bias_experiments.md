# bias_experiments

[`bias_experiments.py`](../state_estimation/bias_experiments.py)

## 1. Compute hysteresis contact flags

$$
c_{i,k} = \begin{cases} \big[f_{i,k} > f_{\mathrm{off}}\big] & c_{i,k-1} \\ \big[f_{i,k} > f_{\mathrm{on}}\big] & \neg\, c_{i,k-1} \end{cases}
$$

The recursion starts from $c_{i,-1} = [f_{i,0} > f_{\mathrm{on}}]$.

- Inputs: $f_{i,k}$ (N), foot force magnitudes, (N, 4); $f_{\mathrm{on}}$ (N), swing-to-stance threshold; $f_{\mathrm{off}}$ (N), stance-to-swing threshold.
- Outputs: $c_{i,k}$, stance flags, (N, 4) bool.

<!-- CODE state_estimation/bias_experiments.py compute_hysteresis_contact_flags -->

```python
def compute_hysteresis_contact_flags( magnitudes : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
    """
    Compute Schmitt-trigger contact flags: enter stance above on, leave below off.

    Parameters
    ----------
    magnitudes : array_like, shape (N, 4)
        Foot force magnitudes, N.
    on_threshold : float
        Swing -> stance threshold, N.
    off_threshold : float
        Stance -> swing threshold, N.

    Returns
    -------
    ndarray of bool, shape (N, 4)
        Stance flags.
    """


    # pseudo-code:
    # c_k = |f_k| > off   if c_{k-1}   else   |f_k| > on


    flags = np.zeros( magnitudes.shape, dtype = bool )
    state = magnitudes[ 0 ] > on_threshold
    for k, row in enumerate( magnitudes ):
        state      = np.where( state, row > off_threshold, row > on_threshold )
        flags[ k ] = state


    return flags
```

REPORT.md Task B hypothesis 1 tried 30→10 N and 20→5 N; contact timing changed the distance error by at most 0.8 percentage points.

## 2. Trim the start and end of each stance

$$
c'_i(t) = c_i(t) \wedge \big[\,t_0 + \tau_s \le t \le t_1 - \tau_e\,\big]
$$

Here $[t_0, t_1]$ are the stamps of the first and last samples of the stance interval of foot $i$ that contains $t$.

- Inputs: $c_i(t_k)$, stance flags, (N, 4) bool; $t_k$ (s), sample stamps, (N,); $\tau_s, \tau_e$ (s), time removed at the start and end of each stance.
- Outputs: $c'_i(t_k)$, trimmed stance flags, (N, 4) bool.

<!-- CODE state_estimation/bias_experiments.py compute_trimmed_contact_flags -->

```python
def compute_trimmed_contact_flags( flags : np.ndarray, times : np.ndarray, trim_start : float, trim_end : float ) -> np.ndarray:
    """
    Compute contact flags with the first and last part of each stance treated as swing.

    Parameters
    ----------
    flags : array_like of bool, shape (N, 4)
        Stance flags.
    times : array_like, shape (N,)
        Sample stamps, s.
    trim_start, trim_end : float
        Time removed from the start and the end of each stance, s.

    Returns
    -------
    ndarray of bool, shape (N, 4)
        Trimmed stance flags.
    """


    # pseudo-code:
    # for each stance interval [t0, t1] of each foot: c(t) = c(t) and t0 + trim_start <= t <= t1 - trim_end


    out = flags.copy()
    for i in range( flags.shape[ 1 ] ):
        f     = flags[ :, i ].astype( int )
        edges = np.flatnonzero( np.diff( np.concatenate( [ [ 0 ], f, [ 0 ] ] ) ) )
        for start, end in zip( edges[ ::2 ], edges[ 1::2 ] ):   # stance on [start, end)
            t0, t1         = times[ start ], times[ end - 1 ]
            seg            = slice( start, end )
            out[ seg, i ] &= ( times[ seg ] >= t0 + trim_start ) & ( times[ seg ] <= t1 - trim_end )


    return out
```

A stance shorter than $\tau_s + \tau_e$ disappears entirely.

## 3. Rebuild a 1 kHz time base from quantized stamps

$$
\tilde t_k = \hat t_{k-1} + h
$$

$$
\bar t_k = \begin{cases} t_k & t_k - \tilde t_k > h \\ \tilde t_k & \text{otherwise} \end{cases}
$$

$$
\hat t_k = \min\big(\bar t_k,\ t_k + \delta_{\max}\big)
$$

The recursion starts from $\hat t_0 = t_0$.

- Inputs: $t_k$ (s), recorded IMU stamps, (N,); $h$ (s), physics step, default 0.001; $\delta_{\max}$ (s), largest allowed lead over the stamp, default 0.003.
- Outputs: $\hat t_k$ (s), rebuilt stamps, (N,).

<!-- CODE state_estimation/bias_experiments.py compute_reconstructed_times -->

```python
def compute_reconstructed_times( times : np.ndarray, step : float = PHYSICS_STEP, max_lead : float = 0.003 ) -> np.ndarray:
    """
    Compute a rebuilt 1 kHz time base from quantized stamps.

    ros2_control stamps each IMU message with the last /clock value received,
    so stamps repeat (dt = 0) or jump, although one message is produced per
    physics step. Assume +1 step per message; resynchronize when the stamps
    run ahead by more than one step (dropped messages) and never let the
    rebuilt time lead the stamp by more than max_lead.

    Parameters
    ----------
    times : array_like, shape (N,)
        Recorded stamps, s.
    step : float
        Physics step, s.
    max_lead : float
        Largest allowed lead of the rebuilt time over the stamp, s.

    Returns
    -------
    ndarray, shape (N,)
        Rebuilt stamps, s.
    """


    # pseudo-code:
    # t_hat_k = t_hat_{k-1} + h ; if t_k - t_hat_k > h: t_hat_k = t_k ; t_hat_k <= t_k + max_lead


    out      = np.empty_like( times )
    out[ 0 ] = times[ 0 ]
    for k in range( 1, len( times ) ):
        t = out[ k - 1 ] + step
        if times[ k ] - t > step:
            t = times[ k ]
        out[ k ] = min( t, times[ k ] + max_lead )


    return out
```

About 21 % of IMU stamps repeat and 20 % jump by 2–11 ms because ros2_control stamps with the last `/clock` value, but the rebuilt base barely changed distance, −6.21 % (REPORT.md Task B, hypothesis 4).

## 4. Run the replay with replaceable contacts, time base and rolling term

$$
\Delta t_k = \hat t_k - \hat t_{k'}
$$

$$
\boldsymbol\omega_b = \mathbf P\,\big(\tilde{\boldsymbol\omega}_k - \hat{\mathbf b}_g\big)
$$

$$
\mathbf v_{c,i} = \big(\boldsymbol\omega_b + \boldsymbol\omega^{\mathrm{rel}}_{i,k}\big) \times \big(r\,\hat{\mathbf R}^\top\mathbf e_z\big)
$$

$$
\hat{\mathbf d}_i \leftarrow \hat{\mathbf d}_i + c_{i,k}\,\hat{\mathbf R}\,\mathbf v_{c,i}\,\Delta t_k
$$

$$
\hat{\mathbf x}_k = \operatorname{update}\big(\hat{\mathbf x}_{k'},\ \tilde{\mathbf a}_k,\ \tilde{\boldsymbol\omega}_k,\ \mathbf s_{\cdot,k},\ \mathbf c_k,\ \Delta t_k\big)
$$

Here $\hat t_k$ is the given time base (default the message stamps), $\mathbf c_k$ the given flags (default $[f_{i,k} > f_{\mathrm{th}}]$), $\mathbf P = \operatorname{diag}(0, 1, 0)$ for pitch-only rolling and $\mathbf I$ otherwise, and the rolling shift runs only when foot rates are given; samples with missing joints or a stale force are skipped, and those with $\Delta t_k \le 0$ or $\Delta t_k > 0.1$ s are not processed.

- Inputs: Replay inputs ([replay](replay.md) block 2); EKF noise parameters; $\mathbf c_k$, optional stance flags, (N, 4); $\hat t_k$ (s), optional time base, (N,); $\boldsymbol\omega^{\mathrm{rel}}_{i,k}$ (rad/s), optional foot rates relative to the base, (N, 4, 3); $r$ (m), foot radius, default 0.02; $f_{\mathrm{th}}$ (N), default 15; force timeout (s), default 0.05; pitch-only flag.
- Outputs: $\mathcal T$, estimate after every processed IMU sample: message stamp $t_k$ (s), $\hat{\mathbf p}$ (m), $\hat{\mathbf R}$, ${}^{B}\hat{\mathbf v} = \hat{\mathbf R}^\top\hat{\mathbf v}$ (m/s).

<!-- CODE state_estimation/bias_experiments.py run_replay_variant -->

```python
def run_replay_variant( inputs               : ReplayInputs,
                        noise                : EkfNoise,
                        contact_flags        : np.ndarray | None = None,
                        times                : np.ndarray | None = None,
                        foot_omega_rel_body  : np.ndarray | None = None,
                        foot_radius          : float             = FOOT_RADIUS,
                        foot_force_threshold : float             = 15.0,
                        foot_force_timeout   : float             = 0.05,
                        pitch_only           : bool              = False ) -> Trajectory:
    """
    Run the replay like replay.run_replay, with optional overrides.

    Parameters
    ----------
    inputs : ReplayInputs
        From replay.build_replay_inputs.
    noise : EkfNoise
        Noise parameters.
    contact_flags : np.ndarray, optional
        Stance flags per sample, (N, 4); default = |f| > threshold.
    times : np.ndarray, optional
        Time base for dt, (N,); default = message stamps.
    foot_omega_rel_body : np.ndarray, optional
        Foot angular velocity relative to the base, (N, 4, 3). If given,
        stance foot positions advance by the pure-rolling centre velocity
        before each step: d_i += R v_c,i dt (nominal state only).
    foot_radius : float
        Foot sphere radius for the rolling term, m.
    foot_force_threshold, foot_force_timeout : float
        Same meaning as the node parameters.
    pitch_only : bool
        Use only the base-y component of the base angular velocity as well
        (the foot-relative rate is masked by the caller), i.e. forward rolling only.

    Returns
    -------
    Trajectory
        Estimate after every processed IMU sample.
    """


    # pseudo-code:
    # same loop as replay.run_replay, with contacts, time base and rolling term replaceable


    t_base = inputs.times if times is None else times
    state, last_time = None, None
    out_t, out_p, out_r, out_v = [], [], [], []
    for k in range( len( inputs.times ) ):
        if not inputs.joints_available[ k ] or np.any( inputs.force_age[ k ] > foot_force_timeout ):
            continue
        contact = ( is_foot_in_stance( inputs.force_magnitudes[ k ], foot_force_threshold )
                    if contact_flags is None else contact_flags[ k ] )
        if state is None:
            quat      = inputs.quaternions_wxyz[ k ]
            state     = get_initial_state( compute_rotation_from_quaternion( quat ), inputs.foot_positions_body[ k ], noise )
            last_time = t_base[ k ]
            continue
        dt        = t_base[ k ] - last_time
        last_time = t_base[ k ]
        if dt <= 0.0 or dt > MAX_DT:
            continue


        if foot_omega_rel_body is not None:
            omega_base = inputs.gyro[ k ] - state.gyro_bias
            if pitch_only:
                omega_base = omega_base * PITCH_AXIS
            v_body = compute_rolling_foot_center_velocities_body( omega_base, foot_omega_rel_body[ k ], state.rotation, foot_radius )
            state  = apply_rolling_foot_motion( state, v_body, contact, dt )


        state = update_state_estimate( state, inputs.accel[ k ], inputs.gyro[ k ], inputs.foot_positions_body[ k ], contact, dt, noise )
        out_t.append( inputs.times[ k ] )
        out_p.append( state.position )
        out_r.append( state.rotation )
        out_v.append( state.rotation.T @ state.velocity )


    return Trajectory( np.array( out_t ), np.array( out_p ), np.array( out_r ), np.array( out_v ) )
```

Unlike [replay](replay.md) block 3 it has no decimation, no assume-stance option, no no-contact hold and only the filter's own orientation, so each run isolates one Task B hypothesis.

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU, Proc. Robotics: Science and Systems (RSS), Sydney, pp. 17–24, 2012, doi:10.15607/RSS.2012.VIII.003.
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (the filter as implemented, including the rolling-foot term and the no-contact hold).
- [REPORT.md](../REPORT.md), section "Task B: the systematic distance under-read" (hypotheses 1, 2 and 4 and the fix).

## Notes

- The first processed sample builds $\mathbf R_0$ from the quaternion without the norm check that [replay](replay.md) block 3 applies, so an unset (zero) IMU orientation there is not caught.
- The reported stamps are always the message stamps $t_k$, even when a rebuilt time base drives $\Delta t_k$.
