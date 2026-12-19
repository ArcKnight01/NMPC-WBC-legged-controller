# contact

[`contact.py`](../state_estimation/contact.py)

![State Estimation: Contact and Kinematic Correction](../../docs/diagrams/components/State_Estimation/subcomponents/Contact_and_Kinematic_Correction/state_estimation_contact_and_kinematic_correction.svg)

## 1. Compute the force magnitude

<a id="compute-force-magnitude-pseudocode"></a>

[alg:se-compute-force-magnitude](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-force-magnitude) · [`se_corr` / `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-force-magnitude) · [`state_estimation.contact.compute_force_magnitude()`](../state_estimation/contact.py#L21) · Exact · custom estimator runtime.


$$
\lVert\tilde{\mathbf f}\rVert = \sqrt{\tilde f_x^2 + \tilde f_y^2 + \tilde f_z^2}
$$

- Inputs: $\tilde{\mathbf f} = (\tilde f_x, \tilde f_y, \tilde f_z)$, measured foot force, (3,), N, any frame.
- Outputs: $\lVert\tilde{\mathbf f}\rVert$, scalar, N.

<!-- CODE state_estimation/contact.py compute_force_magnitude -->

```python
def compute_force_magnitude( force : np.ndarray ) -> float:
    """
    Compute the magnitude of a force vector.

    Parameters
    ----------
    force : array_like, shape (3,)
        f = (f_x, f_y, f_z) in any frame, N.

    Returns
    -------
    float
        |f|, N. Frame-independent, so the sensor frame does not matter.
    """


    # Reference: alg:se-compute-force-magnitude
    # Companion: ../pseudocode/contact.md#compute-force-magnitude-pseudocode
    # pseudo-code:
    # |f| = sqrt( f_x^2 + f_y^2 + f_z^2 )


    return float( np.linalg.norm( force ) )
```

The norm does not depend on the frame, so the orientation of each foot's force/torque sensor does not matter.

## 2. Classify each foot as stance or swing

<a id="is-foot-in-stance-pseudocode"></a>

[alg:se-is-foot-in-stance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-is-foot-in-stance) · [`se_corr` / `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-foot-in-stance) · [`state_estimation.contact.is_foot_in_stance()`](../state_estimation/contact.py#L46) · Exact · custom estimator runtime.


$$
c_i = \mathbb 1\big[\lVert\tilde{\mathbf f}_i\rVert > f_{th}\big]
$$

- Inputs: $\lVert\tilde{\mathbf f}_i\rVert$, force magnitudes, (4,), N, FL FR RL RR; $f_{th}$, stance threshold, N (`foot_force_threshold`, 15 N).
- Outputs: $c_i$, stance flags, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_in_stance -->

```python
def is_foot_in_stance( force_magnitudes : np.ndarray, threshold : float ) -> np.ndarray:
    """
    Determine whether each foot is in stance by thresholding its force magnitude.

    Parameters
    ----------
    force_magnitudes : array_like, shape (4,)
        |f_i| for FL, FR, RL, RR, N.
    threshold : float
        Stance threshold, N.

    Returns
    -------
    ndarray of bool, shape (4,)
        contact_i = |f_i| > threshold.
    """


    # Reference: alg:se-is-foot-in-stance
    # Companion: ../pseudocode/contact.md#is-foot-in-stance-pseudocode
    # pseudo-code:
    # contact_i = |f_i| > threshold


    return np.asarray( force_magnitudes, dtype = float ).reshape( NUM_FEET ) > threshold
```

The 15 N default sits between the measured swing (0.5-8 N) and stance (33-100 N) forces in simulation; the flags select $\sigma_{st}$ or $\sigma_{sw}$ in [ekf_core.md](ekf_core.md), block 12.

## 3. Flag missing or stale force readings

<a id="is-foot-force-stale-pseudocode"></a>

[alg:se-is-foot-force-stale](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-is-foot-force-stale) · [`se_corr` · proposed force age check before `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-foot-force-stale) · [`state_estimation.contact.is_foot_force_stale()`](../state_estimation/contact.py#L73) · Exact · custom estimator runtime.


$$
\mathrm{stale}_i = \mathbb 1\big[t_i = \mathrm{NaN}\big] \lor \mathbb 1\big[t - t_i > \tau\big]
$$

- Inputs: $t_i$, stamp of the latest force message of foot $i$, (4,), s, NaN if none yet; $t$, current stamp (the IMU message), s; $\tau$, maximum accepted age, s (`foot_force_timeout`, 0.05 s).
- Outputs: $\mathrm{stale}_i$, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_force_stale -->

```python
def is_foot_force_stale( last_force_times : np.ndarray, now : float, timeout : float ) -> np.ndarray:
    """
    Determine whether each foot's force reading is missing or older than a timeout.

    Parameters
    ----------
    last_force_times : array_like, shape (4,)
        Stamp of the latest force message per foot, s. NaN if none yet.
    now : float
        Current stamp (e.g. the IMU message stamp), s.
    timeout : float
        Maximum accepted age, s.

    Returns
    -------
    ndarray of bool, shape (4,)
        stale_i = (t_i is NaN) or (now - t_i > timeout).
    """


    # Reference: alg:se-is-foot-force-stale
    # Companion: ../pseudocode/contact.md#is-foot-force-stale-pseudocode
    # pseudo-code:
    # stale_i = isnan( t_i ) or ( now - t_i > timeout )


    times = np.asarray( last_force_times, dtype = float )
    with np.errstate( invalid = "ignore" ):


        return np.isnan( times ) | ( now - times > timeout )
```

When any foot is stale the node either assumes all feet in stance or skips the sample, as set by `assume_stance_without_force` (see [state_estimation_node.md](state_estimation_node.md)).

## 4. Classify stance with two thresholds (hysteresis)

<a id="is-foot-in-stance-with-hysteresis-pseudocode"></a>

[alg:se-is-foot-in-stance-with-hysteresis](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-is-foot-in-stance-with-hysteresis) · [`se_corr` / `ccl`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-foot-in-stance-with-hysteresis) · [`state_estimation.contact.is_foot_in_stance_with_hysteresis()`](../state_estimation/contact.py#L112) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
c_{i,k} = \begin{cases} 1, & \tilde F_{i,k} > F_{\mathrm{on}} \\ 0, & \tilde F_{i,k} < F_{\mathrm{off}} \\ c_{i,k-1}, & \text{otherwise} \end{cases}
$$

- Inputs: $\tilde F_{i,k}$, force magnitudes at sample $k$, (4,), N, FL FR RL RR; $c_{i,k-1}$, previous flags, (4,), bool; $F_{\mathrm{on}}$, $F_{\mathrm{off}}$, thresholds, N, $F_{\mathrm{off}} < F_{\mathrm{on}}$.
- Outputs: $c_{i,k}$, stance flags, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_in_stance_with_hysteresis -->

```python
def is_foot_in_stance_with_hysteresis( force_magnitudes : np.ndarray, previous_contact_flags : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
    """
    Determine whether each foot is in stance with two thresholds (hysteresis).

    A swing foot enters stance only above the on threshold and a stance foot
    leaves stance only below the off threshold, so the flag does not chatter
    when the force hovers near one value at touchdown and lift-off. This is the
    per-sample form, for the node; bias_experiments.compute_hysteresis_contact_flags
    already applies the same rule offline to a whole recorded series.

    Parameters
    ----------
    force_magnitudes : array_like, shape (4,)
        |f_i| at sample k for FL, FR, RL, RR, N.
    previous_contact_flags : array_like of bool, shape (4,)
        c_{i,k-1}, the stance flags of the previous sample.
    on_threshold : float
        F_on, swing -> stance threshold, N.
    off_threshold : float
        F_off, stance -> swing threshold, N (F_off < F_on).

    Returns
    -------
    ndarray of bool, shape (4,)
        c_{i,k}.

    Notes
    -----
    c_{i,k} = 1 if F_{i,k} > F_on ; 0 if F_{i,k} < F_off ; c_{i,k-1} otherwise.
    Review: the values of F_on and F_off (the fixed threshold in use is 15 N).
    """


    # Reference: alg:se-is-foot-in-stance-with-hysteresis
    # Companion: ../pseudocode/contact.md#is-foot-in-stance-with-hysteresis-pseudocode
    # pseudo-code:
    # c_i = 1          if |f_i| > F_on
    # c_i = 0          if |f_i| < F_off
    # c_i = c_prev_i   otherwise


    force_magnitudes       = np.asarray( force_magnitudes, dtype = float )
    previous_contact_flags = np.asarray( previous_contact_flags, dtype = bool )


    return np.where( force_magnitudes > on_threshold, True, np.where( force_magnitudes < off_threshold, False, previous_contact_flags ) )
```

Per-sample form for the node; [`bias_experiments.compute_hysteresis_contact_flags`](bias_experiments.md) already applies the same rule offline to a recorded series. Source: `01_sensors/02_joint_encoders_and_foot_force.md`, Step 6 B. Implemented choice (review): strict inequalities, so a force exactly at $F_{\mathrm{on}}$ or $F_{\mathrm{off}}$ keeps the previous flag.

## 5. Predict the world-frame foot velocities

<a id="compute-predicted-foot-velocities-world-pseudocode"></a>

[alg:se-compute-predicted-foot-velocities-world](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-predicted-foot-velocities-world) · [`se_corr` / `fvp`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-predicted-foot-velocities-world) · [`state_estimation.contact.compute_predicted_foot_velocities_world()`](../state_estimation/contact.py#L161) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\dot{\mathbf p}_i^W = \hat{\mathbf v} + \hat{\mathbf R}\big({}^{B}\boldsymbol\omega \times \mathbf r_i^B + \dot{\mathbf r}_i^B\big)
$$

- Inputs: $\hat{\mathbf v}$, (3,), m/s, $W$; $\hat{\mathbf R} = \mathbf R_{WB}$, (3, 3); ${}^{B}\boldsymbol\omega = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g$, (3,), rad/s; $\mathbf r_i^B$, FK foot positions, (4, 3), m, $B$; $\dot{\mathbf r}_i^B = \mathbf J_{j,i}\dot{\mathbf q}_{j,i}$, foot velocities relative to the base, (4, 3), m/s, $B$.
- Outputs: $\dot{\mathbf p}_i^W$, (4, 3), m/s, $W$; for a stance foot this is the slip residual $\mathbf r_{\mathrm{slip},i}$.

<!-- CODE state_estimation/contact.py compute_predicted_foot_velocities_world -->

```python
def compute_predicted_foot_velocities_world( velocity              : np.ndarray,
                                             rotation              : np.ndarray,
                                             angular_velocity_body : np.ndarray,
                                             foot_positions_body   : np.ndarray,
                                             foot_velocities_body  : np.ndarray ) -> np.ndarray:
    """
    Compute the predicted world-frame velocity of each foot.

    A stance foot should not move in the world frame, so this velocity is the
    slip residual r_slip,i of the slip test.

    Parameters
    ----------
    velocity : array_like, shape (3,)
        v, base velocity in the world frame, m/s.
    rotation : array_like, shape (3, 3)
        R = R_world_base.
    angular_velocity_body : array_like, shape (3,)
        w_B = w_m - b_g, bias-corrected angular velocity in the base frame, rad/s.
    foot_positions_body : array_like, shape (4, 3)
        r_i^B, foot positions in the base frame from forward kinematics, m.
    foot_velocities_body : array_like, shape (4, 3)
        r_dot_i^B = J_i q_dot_i, foot velocities relative to the base, base frame, m/s.

    Returns
    -------
    ndarray, shape (4, 3)
        p_dot_i^W for FL, FR, RL, RR, m/s.

    Notes
    -----
    p_dot_i^W = v + R ( w_B x r_i^B + r_dot_i^B ).
    r_dot_i^B comes from robot_model.forward_kinematics.compute_foot_velocities_body.
    """


    # Reference: eq:se-slip-residual (alg:se-compute-predicted-foot-velocities-world)
    # Companion: ../pseudocode/contact.md#compute-predicted-foot-velocities-world-pseudocode
    # pseudo-code:
    # p_dot_i = v + R ( w_B x r_i + r_dot_i )   for each foot i


    return velocity + ( np.cross( angular_velocity_body, foot_positions_body ) + foot_velocities_body ) @ rotation.T
```

`robot_model` has no leg Jacobian or foot linear velocity yet, so $\dot{\mathbf r}_i^B$ has no producer. Source: correction diagram block \"Predict Foot Velocity\"; `02_contact_and_kinematic_correction.md`, \"Contact detection\". Implemented as written; $\dot{\mathbf r}_i^B$ still has no producer.

## 6. Compute the slip statistic of each foot

<a id="compute-slip-statistics-pseudocode"></a>

[alg:se-compute-slip-statistics](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-slip-statistics) · [`se_corr` / `slip`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-slip-statistics) · [`state_estimation.contact.compute_slip_statistics()`](../state_estimation/contact.py#L277) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
D_i^2 = \mathbf r_{\mathrm{slip},i}^\top\,\mathbf S_i^{-1}\,\mathbf r_{\mathrm{slip},i}
$$

- Inputs: $\mathbf r_{\mathrm{slip},i}$, (4, 3), m/s; $\mathbf S_i$, residual covariances, (4, 3, 3), m²/s².
- Outputs: $D_i^2$, (4,), dimensionless.

<!-- CODE state_estimation/contact.py compute_slip_statistics -->

```python
def compute_slip_statistics( slip_residuals : np.ndarray, slip_covariances : np.ndarray ) -> np.ndarray:
    """
    Compute the squared Mahalanobis distance of each foot's slip residual.

    Parameters
    ----------
    slip_residuals : array_like, shape (4, 3)
        r_slip,i = p_dot_i^W, m/s.
    slip_covariances : array_like, shape (4, 3, 3)
        S_i, covariance of each residual, m^2/s^2.

    Returns
    -------
    ndarray, shape (4,)
        D_i^2, dimensionless.

    Notes
    -----
    D_i^2 = r_slip,i^T S_i^-1 r_slip,i.
    S_i from compute_slip_covariances (eq:se-slip-covariance).
    """


    # Reference: alg:se-compute-slip-statistics
    # Companion: ../pseudocode/contact.md#compute-slip-statistics-pseudocode
    # pseudo-code:
    # D_i^2 = r_i^T inverse( S_i ) r_i   for each foot i
    #
    # robust alternative: D_i^2 = r_i^T solve( S_i, r_i )


    return np.array( [ slip_residuals[ foot_index ] @ np.linalg.inv( slip_covariances[ foot_index ] ) @ slip_residuals[ foot_index ] for foot_index in range( NUM_FEET ) ] )
```

The reference does not define $\mathbf S_i$ (open review question). Source: `02_contact_and_kinematic_correction.md`, \"Contact detection\" (slip test). Implemented as written with the explicit inverse; $\mathbf S_i$ is the caller's, since the reference does not define it.

## 7. Gate each stance foot with the chi-square bound

<a id="is-foot-slipping-pseudocode"></a>

[alg:se-is-foot-slipping](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-is-foot-slipping) · [`se_corr` / `slip`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-foot-slipping) · [`state_estimation.contact.is_foot_slipping()`](../state_estimation/contact.py#L312) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathrm{slip}_i = c_i \land \big(D_i^2 > \chi^2_{3,\,1-\alpha}\big)
$$

- Inputs: $c_i$, (4,), bool; $D_i^2$, (4,); $\chi^2_{3,1-\alpha}$, gate bound (7.81 at 95 %).
- Outputs: $\mathrm{slip}_i$, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_slipping -->

```python
def is_foot_slipping( contact_flags : np.ndarray, slip_statistics : np.ndarray, gate_threshold : float ) -> np.ndarray:
    """
    Determine whether each stance foot fails the chi-square slip gate.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_i, measured stance flags.
    slip_statistics : array_like, shape (4,)
        D_i^2 from compute_slip_statistics.
    gate_threshold : float
        chi^2_3 bound, e.g. 7.81 for 95 % with three degrees of freedom.

    Returns
    -------
    ndarray of bool, shape (4,)
        slip_i = c_i and D_i^2 > chi^2_3.

    Notes
    -----
    slip_i = c_i AND ( D_i^2 > chi^2_{3, 1 - alpha} ).
    Review: the gate level alpha, and whether to drop the foot or inflate its noise.
    """


    # Reference: alg:se-is-foot-slipping
    # Companion: ../pseudocode/contact.md#is-foot-slipping-pseudocode
    # pseudo-code:
    # slip_i = c_i and D_i^2 > chi2_threshold


    return np.asarray( contact_flags, dtype = bool ) & ( np.asarray( slip_statistics, dtype = float ) > gate_threshold )
```

Whether a slipping foot is dropped from the update or has its noise inflated is open. Source: `02_contact_and_kinematic_correction.md`, \"Contact detection\". Implemented choice (review): strict $D_i^2 > \chi^2$.

## 8. Compute the contact confidence

<a id="compute-contact-confidence-pseudocode"></a>

[alg:se-compute-contact-confidence](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-contact-confidence) · [`se_corr` / `conf`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-contact-confidence) · [`state_estimation.contact.compute_contact_confidence()`](../state_estimation/contact.py#L347) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\gamma_i = c_i\,\big(1 - F_{\chi^2_3}(D_i^2)\big)
$$

$$
F_{\chi^2_3}(x) = \operatorname{erf}\!\big(\sqrt{x/2}\big) - \sqrt{2x/\pi}\;e^{-x/2}
$$

- Inputs: $c_i$, (4,), bool; $D_i^2$, (4,).
- Outputs: $\gamma_i \in [0, 1]$, (4,); zero for swing feet.

<!-- CODE state_estimation/contact.py compute_contact_confidence -->

```python
def compute_contact_confidence( contact_flags : np.ndarray, slip_statistics : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute a contact confidence in [0, 1] for each foot.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_i, measured stance flags.
    slip_statistics : array_like, shape (4,)
        D_i^2 from compute_slip_statistics.

    Returns
    -------
    ndarray, shape (4,)
        gamma_i in [0, 1]; zero for swing feet.

    Notes
    -----
    Proposed: gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), the chi-square tail
    probability of the slip statistic, with the closed form
    F_chi2_3( x ) = erf( sqrt( x / 2 ) ) - sqrt( 2 x / pi ) exp( -x / 2 ).
    Review: the reference and diagram give no formula; this form is a proposal.
    """


    # Reference: alg:se-compute-contact-confidence
    # Companion: ../pseudocode/contact.md#compute-contact-confidence-pseudocode
    # pseudo-code:
    # F_i     = erf( sqrt( D_i^2 / 2 ) ) - sqrt( 2 D_i^2 / pi ) exp( -D_i^2 / 2 )
    # gamma_i = c_i ( 1 - F_i )


    slip_statistics = np.asarray( slip_statistics, dtype = float )
    chi_square_cdf  = np.array( [ math.erf( math.sqrt( x / 2.0 ) ) for x in slip_statistics ] ) - np.sqrt( 2.0 * slip_statistics / np.pi ) * np.exp( -slip_statistics / 2.0 )


    return np.asarray( contact_flags, dtype = float ) * ( 1.0 - chi_square_cdf )
```

Proposed form: the reference and the diagram give no formula for \"Compute Contact Confidence\", so this chi-square tail probability is a proposal. Implemented as the proposed form; NumPy has no erf, so `math.erf` is applied per foot (scipy is not a declared dependency).

## 9. Adjust the confidence for the terrain

<a id="compute-terrain-adjusted-confidence-pseudocode"></a>

[alg:se-compute-terrain-adjusted-confidence](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-compute-terrain-adjusted-confidence) · [`se_corr` / `tconf`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-terrain-adjusted-confidence) · [`state_estimation.contact.compute_terrain_adjusted_confidence()`](../state_estimation/contact.py#L387) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\gamma'_i = v_i\,\gamma_i
$$

- Inputs: $\gamma_i$, (4,); $v_i$, terrain validity under foot $i$ (the diagram's $\mathcal F_i = \{\mathbf 0\}$ when $v_i = 0$), (4,), bool.
- Outputs: $\gamma'_i$, (4,).

<!-- CODE state_estimation/contact.py compute_terrain_adjusted_confidence -->

```python
def compute_terrain_adjusted_confidence( contact_confidence : np.ndarray, terrain_validity : np.ndarray ) -> np.ndarray:
    """
    Proposed, not wired. Compute the contact confidence after the terrain check.

    A foot on terrain that cannot support a contact (v_i = 0, the feasible
    force set F_i = {0}) gets zero confidence.

    Parameters
    ----------
    contact_confidence : array_like, shape (4,)
        gamma_i from compute_contact_confidence.
    terrain_validity : array_like of bool, shape (4,)
        v_i, whether the terrain under foot i can carry a contact.

    Returns
    -------
    ndarray, shape (4,)
        gamma'_i = v_i gamma_i.

    Notes
    -----
    gamma'_i = v_i gamma_i.
    Review: the diagram also carries a covariance scale s_Sigma,i; whether it
    scales gamma_i or the measurement noise R_KF,i is not specified.
    """


    # Reference: alg:se-compute-terrain-adjusted-confidence
    # Companion: ../pseudocode/contact.md#compute-terrain-adjusted-confidence-pseudocode
    # pseudo-code:
    # gamma'_i = v_i gamma_i


    return np.asarray( terrain_validity, dtype = float ) * np.asarray( contact_confidence, dtype = float )
```

Proposed form; the diagram's covariance scale $s_{\Sigma,i}$ is left out until its use (confidence or $\mathbf R_{\mathrm{KF},i}$) is decided. Source: correction diagram block \"Adjust Confidence for Terrain\". Implemented as written; $s_{\Sigma,i}$ is not used.

## 10. Select the valid stance contacts

<a id="is-stance-contact-valid-pseudocode"></a>

[alg:se-is-stance-contact-valid](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-is-stance-contact-valid) · [`se_corr` / `conf`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-stance-contact-valid) · [`state_estimation.contact.is_stance_contact_valid()`](../state_estimation/contact.py#L424) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
c_{\mathrm{valid},i} = c_i \land \big(\gamma_i \ge \gamma_{\min}\big)
$$

- Inputs: $c_i$, (4,), bool; $\gamma_i$, (4,); $\gamma_{\min}$, minimum confidence.
- Outputs: $\mathbf c_{\mathrm{valid}} \in \{0, 1\}^4$.

<!-- CODE state_estimation/contact.py is_stance_contact_valid -->

```python
def is_stance_contact_valid( contact_flags : np.ndarray, contact_confidence : np.ndarray, confidence_threshold : float ) -> np.ndarray:
    """
    Proposed, not wired. Determine whether each measured stance contact is trusted.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_i, measured stance flags.
    contact_confidence : array_like, shape (4,)
        gamma_i (or the terrain-adjusted gamma'_i).
    confidence_threshold : float
        gamma_min, minimum confidence for a valid stance contact.

    Returns
    -------
    ndarray of bool, shape (4,)
        c_valid,i.

    Notes
    -----
    c_valid,i = c_i AND ( gamma_i >= gamma_min ).
    Review: gamma_min, and whether c_valid or c_meas selects the anchor process noise.
    """


    # Reference: alg:se-is-stance-contact-valid
    # Companion: ../pseudocode/contact.md#is-stance-contact-valid-pseudocode
    # pseudo-code:
    # c_valid_i = c_i and gamma_i >= gamma_min


    return np.asarray( contact_flags, dtype = bool ) & ( np.asarray( contact_confidence, dtype = float ) >= confidence_threshold )
```

The diagram routes $\mathbf c_{\mathrm{valid}}$ into \"Predict Measurements\" and into the anchor process noise; today the measured flags go there. Source: correction diagram data object \"Valid Stance Contacts\". Implemented choice (review): $\gamma_i \ge \gamma_{\min}$ (inclusive).

## 11. Detect touchdown

<a id="is-foot-touching-down-pseudocode"></a>

[alg:se-is-foot-touching-down](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#alg:se-is-foot-touching-down) · [`se_corr` · proposed touchdown branch after contact classification](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-is-foot-touching-down) · [`state_estimation.contact.is_foot_touching_down()`](../state_estimation/contact.py#L459) · Exact · proposed inactive (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathrm{td}_i = c_{i,k} \land \lnot c_{i,k-1}
$$

- Inputs: $c_{i,k}$, $c_{i,k-1}$, stance flags of this and the previous sample, (4,), bool.
- Outputs: $\mathrm{td}_i$, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_touching_down -->

```python
def is_foot_touching_down( contact_flags : np.ndarray, previous_contact_flags : np.ndarray ) -> np.ndarray:
    """
    Determine whether each foot has just gone from swing to stance (valid stance flags in the node).

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_{i,k}, stance flags of this sample.
    previous_contact_flags : array_like of bool, shape (4,)
        c_{i,k-1}, stance flags of the previous sample.

    Returns
    -------
    ndarray of bool, shape (4,)
        touchdown_i.

    Notes
    -----
    touchdown_i = c_{i,k} AND NOT c_{i,k-1}.
    """


    # Reference: eq:se-valid-touchdown (alg:se-is-foot-touching-down)
    # Companion: ../pseudocode/contact.md#is-foot-touching-down-pseudocode
    # pseudo-code:
    # touchdown_i = c_i and not c_prev_i


    return np.asarray( contact_flags, dtype = bool ) & ~np.asarray( previous_contact_flags, dtype = bool )
```

Feeds [`ekf_core.update_state_at_touchdown`](ekf_core.md). Source: `02_contact_and_kinematic_correction.md`, \"Algorithmic Pseudocode\". Implemented as written.

## 12. Pack the flags into the contact mode

<a id="compute-contact-mode-pseudocode"></a>

[eq:se-measured-contact-mode](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/03_odometry_fusion_and_output.md#eq:se-measured-contact-mode) · [`se_fuse` · proposed measured contact encode before rigid-state output](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-contact-mode) · [`state_estimation.contact.compute_contact_mode()`](../state_estimation/contact.py#L491) · Exact · proposed inactive aggregate contact (implemented 2026-12-06, not wired).


**Status:** proposed; implemented 2026-12-06, not wired (no node, launch or existing call path calls it); needs review.

$$
\mathrm{mode}_{\mathrm{meas}} = 8c_1 + 4c_2 + 2c_3 + c_4
$$

- Inputs: $c_1 \dots c_4$, flags in the order FL, FR, RL, RR.
- Outputs: $\mathrm{mode}_{\mathrm{meas}} \in \{0, \dots, 15\}$.

<!-- CODE state_estimation/contact.py compute_contact_mode -->

```python
def compute_contact_mode( contact_flags : np.ndarray ) -> int:
    """
    Proposed, not wired. Compute the contact mode number of the four measured flags.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_1..c_4 in the order FL, FR, RL, RR.

    Returns
    -------
    int
        mode_meas in 0..15 (15 = all four feet in stance).

    Notes
    -----
    mode_meas = 8 c_1 + 4 c_2 + 2 c_3 + c_4 (bit order FL, FR, RL, RR).
    Review: confirm the bit order against the gait scheduler's stanceLegs.
    """


    # Reference: eq:se-measured-contact-mode
    # Companion: ../pseudocode/contact.md#compute-contact-mode-pseudocode
    # pseudo-code:
    # mode = 8 c_FL + 4 c_FR + 2 c_RL + c_RR


    return int( np.dot( [ 8, 4, 2, 1 ], np.asarray( contact_flags, dtype = int ) ) )
```

Bit order as in `08_locomotion_reference/01_gait_scheduler.md`. Source: `03_odometry_fusion_and_output.md`, \"Output assembly\". Implemented as written, bit order FL = 8, FR = 4, RL = 2, RR = 1.

## Compute the slip covariances

<a id="compute-slip-covariances-pseudocode"></a>

[eq:se-slip-covariance](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-slip-covariance) · [`state_estimation.contact.compute_slip_covariances()`](../state_estimation/contact.py) · Exact · wired 2026-12-09.

$$
\mathbf S_i = \mathbf P_{vv} + \hat{\mathbf R}\,\mathbf J_{j,i}\,\sigma_{\dot q}^2\mathbf I_3\,\mathbf J_{j,i}^\top\hat{\mathbf R}^\top + \sigma_{\mathrm{slip}}^2\mathbf I_3
$$

- Inputs: $\mathbf P_{vv}$ (3, 3); $\hat{\mathbf R}$; $\mathbf J_{j,i}$ (4, 3, 3); $\sigma_{\dot q}$, $\sigma_{\mathrm{slip}}$.
- Outputs: $\mathbf S_i$, (4, 3, 3).

<!-- CODE state_estimation/contact.py compute_slip_covariances -->
```python
def compute_slip_covariances( velocity_covariance  : np.ndarray,
                              rotation             : np.ndarray,
                              leg_jacobians        : np.ndarray,
                              joint_velocity_noise : float,
                              slip_velocity_noise  : float ) -> np.ndarray:
    """
    Compute the covariance S_i of each foot's slip residual.

    Parameters
    ----------
    velocity_covariance : array_like, shape (3, 3)
        P_vv, the filter's base-velocity covariance in the world frame, m^2/s^2.
    rotation : array_like, shape (3, 3)
        R = R_world_base.
    leg_jacobians : array_like, shape (4, 3, 3)
        J_j,i, m/rad.
    joint_velocity_noise : float
        sigma_qdot, joint-rate noise per joint, rad/s.
    slip_velocity_noise : float
        sigma_slip, allowed stance-foot speed per axis (rolling, compliance), m/s.

    Returns
    -------
    ndarray, shape (4, 3, 3)
        S_i, m^2/s^2.

    Notes
    -----
    S_i = P_vv + R J_j,i sigma_qdot^2 J_j,i^T R^T + sigma_slip^2 I3. The attitude and
    gyro-bias uncertainty are left out (both would enlarge S_i).
    """


    # Reference: eq:se-slip-covariance
    # Companion: ../pseudocode/contact.md#compute-slip-covariances-pseudocode
    # pseudo-code:
    # S_i = P_vv + R J_i sigma_qdot^2 J_i^T R^T + sigma_slip^2 I3   for each foot i


    return np.array( [ velocity_covariance + joint_velocity_noise**2 * rotation @ leg_jacobians[ foot_index ] @ leg_jacobians[ foot_index ].T @ rotation.T
                       + slip_velocity_noise**2 * np.eye( 3 ) for foot_index in range( NUM_FEET ) ] )
```

Check (pass 3, pseudocode against eq:se-slip-covariance; pass 5, code against the pseudocode): exact.

## Compute the valid stance flags

<a id="compute-valid-stance-flags-pseudocode"></a>

[eq:se-valid-stance-force-and-slip-test](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-valid-stance-force-and-slip-test) · [`state_estimation.contact.compute_valid_stance_flags()`](../state_estimation/contact.py) · Exact · wired 2026-12-09.

$$
c_{\mathrm{valid},i} = c_{\mathrm{meas},i} \wedge \lnot\,\mathrm{slip}_i,\qquad \mathrm{slip}_i \Leftrightarrow D_i^2 > \chi^2_3
$$

- Inputs: $c_{\mathrm{meas}}$ and the slip flags, (4,).
- Outputs: $c_{\mathrm{valid}}$, (4,).

<!-- CODE state_estimation/contact.py compute_valid_stance_flags -->
```python
def compute_valid_stance_flags( contact_flags : np.ndarray, slipping_flags : np.ndarray ) -> np.ndarray:
    """
    Compute the valid stance flags: measured contact that passes the slip test.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_meas,i.
    slipping_flags : array_like of bool, shape (4,)
        slip_i from is_foot_slipping ( c_meas,i and D_i^2 > chi^2 ).

    Returns
    -------
    ndarray of bool, shape (4,)
        c_valid,i = c_meas,i and not slip_i.
    """


    # Reference: eq:se-valid-stance-force-and-slip-test
    # Companion: ../pseudocode/contact.md#compute-valid-stance-flags-pseudocode
    # pseudo-code:
    # c_valid_i = c_meas_i and not slip_i


    return np.asarray( contact_flags, dtype = bool ) & ~np.asarray( slipping_flags, dtype = bool )
```

Check (pass 3, pseudocode against eq:se-valid-stance-force-and-slip-test; pass 5, code against the pseudocode): exact.

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, "State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU", Robotics: Science and Systems VIII, Sydney, 2012, pp. 17-24, doi:10.15607/RSS.2012.VIII.003.
- Go2 equation reference, 03_state_estimation/02_contact_and_kinematic_correction.md (target design: contact detection and the stance-foot model).
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (contact as coded).
- [overview.md](../docs/overview.md) and [README.md](../README.md), the package overview and the `foot_force_threshold` and `foot_force_timeout` parameters.
- Go2 equation reference, 01_sensors/02_joint_encoders_and_foot_force.md, "Step 6: from force to contact, four ways" (hysteresis; proposed stub).
- Go2 equation reference, 03_state_estimation/02_contact_and_kinematic_correction.md, "Contact detection" (slip residual and slip test) and the Contact & Kinematic Correction diagram blocks "Predict Foot Velocity", "Test for Slip", "Compute Contact Confidence", "Adjust Confidence for Terrain" (proposed stubs).
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md, "Output assembly" (contact mode; proposed stub).

## Notes

- Contact is a hard per-sample threshold with no hysteresis or slip test; the equation reference describes the stale case only as skipping the sample, while the node can also assume all feet in stance.
- Blocks 4-12 are proposed functions, implemented 2026-12-06 as direct transcriptions but not wired (nothing in the node or the replay calls them); see [proposed_stubs.md](../docs/proposed_stubs.md) for the open review questions.
