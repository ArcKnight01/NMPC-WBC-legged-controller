# contact

[`contact.py`](../state_estimation/contact.py)

![State Estimation: Contact and Kinematic Correction](../../docs/diagrams/components/State_Estimation/subcomponents/Contact_and_Kinematic_Correction/state_estimation_contact_and_kinematic_correction.svg)

## 1. Compute the force magnitude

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


    # pseudo-code:
    # |f| = sqrt( f_x^2 + f_y^2 + f_z^2 )


    return float( np.linalg.norm( force ) )
```

The norm does not depend on the frame, so the orientation of each foot's force/torque sensor does not matter.

## 2. Classify each foot as stance or swing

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


    # pseudo-code:
    # contact_i = |f_i| > threshold


    return np.asarray( force_magnitudes, dtype = float ).reshape( NUM_FEET ) > threshold
```

The 15 N default sits between the measured swing (0.5-8 N) and stance (33-100 N) forces in simulation; the flags select $\sigma_{st}$ or $\sigma_{sw}$ in [ekf_core.md](ekf_core.md), block 12.

## 3. Flag missing or stale force readings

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


    # pseudo-code:
    # stale_i = isnan( t_i ) or ( now - t_i > timeout )


    times = np.asarray( last_force_times, dtype = float )
    with np.errstate( invalid = "ignore" ):


        return np.isnan( times ) | ( now - times > timeout )
```

When any foot is stale the node either assumes all feet in stance or skips the sample, as set by `assume_stance_without_force` (see [state_estimation_node.md](state_estimation_node.md)).

## 4. Classify stance with two thresholds (hysteresis)

**Status:** proposed stub, needs review.

$$
c_{i,k} = \begin{cases} 1, & \tilde F_{i,k} > F_{\mathrm{on}} \\ 0, & \tilde F_{i,k} < F_{\mathrm{off}} \\ c_{i,k-1}, & \text{otherwise} \end{cases}
$$

- Inputs: $\tilde F_{i,k}$, force magnitudes at sample $k$, (4,), N, FL FR RL RR; $c_{i,k-1}$, previous flags, (4,), bool; $F_{\mathrm{on}}$, $F_{\mathrm{off}}$, thresholds, N, $F_{\mathrm{off}} < F_{\mathrm{on}}$.
- Outputs: $c_{i,k}$, stance flags, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_in_stance_with_hysteresis -->

```python
def is_foot_in_stance_with_hysteresis( force_magnitudes : np.ndarray, previous_contact_flags : np.ndarray, on_threshold : float, off_threshold : float ) -> np.ndarray:
    """
    Proposed stub. Determine whether each foot is in stance with two thresholds (hysteresis).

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    c_{i,k} = 1 if F_{i,k} > F_on ; 0 if F_{i,k} < F_off ; c_{i,k-1} otherwise.
    Review: the values of F_on and F_off (the fixed threshold in use is 15 N).
    """


    # pseudo-code:
    # c_i = 1          if |f_i| > F_on
    # c_i = 0          if |f_i| < F_off
    # c_i = c_prev_i   otherwise


    raise NotImplementedError( "proposed stub: needs review" )
```

Per-sample form for the node; [`bias_experiments.compute_hysteresis_contact_flags`](bias_experiments.md) already applies the same rule offline to a recorded series. Source: `01_sensors/02_joint_encoders_and_foot_force.md`, Step 6 B.

## 5. Predict the world-frame foot velocities

**Status:** proposed stub, needs review.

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
    Proposed stub. Compute the predicted world-frame velocity of each foot.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    p_dot_i^W = v + R ( w_B x r_i^B + r_dot_i^B ).
    Review: robot_model has no leg Jacobian or foot linear velocity yet, so
    r_dot_i^B has no producer.
    """


    # pseudo-code:
    # p_dot_i = v + R ( w_B x r_i + r_dot_i )   for each foot i


    raise NotImplementedError( "proposed stub: needs review" )
```

`robot_model` has no leg Jacobian or foot linear velocity yet, so $\dot{\mathbf r}_i^B$ has no producer. Source: correction diagram block \"Predict Foot Velocity\"; `02_contact_and_kinematic_correction.md`, \"Contact detection\".

## 6. Compute the slip statistic of each foot

**Status:** proposed stub, needs review.

$$
D_i^2 = \mathbf r_{\mathrm{slip},i}^\top\,\mathbf S_i^{-1}\,\mathbf r_{\mathrm{slip},i}
$$

- Inputs: $\mathbf r_{\mathrm{slip},i}$, (4, 3), m/s; $\mathbf S_i$, residual covariances, (4, 3, 3), m²/s².
- Outputs: $D_i^2$, (4,), dimensionless.

<!-- CODE state_estimation/contact.py compute_slip_statistics -->

```python
def compute_slip_statistics( slip_residuals : np.ndarray, slip_covariances : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the squared Mahalanobis distance of each foot's slip residual.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    D_i^2 = r_slip,i^T S_i^-1 r_slip,i.
    Review: the reference does not define S_i; one candidate is the velocity
    Jacobian of p_dot_i^W applied to P plus R J_i Sigma_qdot J_i^T R^T.
    """


    # pseudo-code:
    # D_i^2 = r_i^T inverse( S_i ) r_i   for each foot i
    #
    # robust alternative: D_i^2 = r_i^T solve( S_i, r_i )


    raise NotImplementedError( "proposed stub: needs review" )
```

The reference does not define $\mathbf S_i$ (open review question). Source: `02_contact_and_kinematic_correction.md`, \"Contact detection\" (slip test).

## 7. Gate each stance foot with the chi-square bound

**Status:** proposed stub, needs review.

$$
\mathrm{slip}_i = c_i \land \big(D_i^2 > \chi^2_{3,\,1-\alpha}\big)
$$

- Inputs: $c_i$, (4,), bool; $D_i^2$, (4,); $\chi^2_{3,1-\alpha}$, gate bound (7.81 at 95 %).
- Outputs: $\mathrm{slip}_i$, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_slipping -->

```python
def is_foot_slipping( contact_flags : np.ndarray, slip_statistics : np.ndarray, gate_threshold : float ) -> np.ndarray:
    """
    Proposed stub. Determine whether each stance foot fails the chi-square slip gate.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    slip_i = c_i AND ( D_i^2 > chi^2_{3, 1 - alpha} ).
    Review: the gate level alpha, and whether to drop the foot or inflate its noise.
    """


    # pseudo-code:
    # slip_i = c_i and D_i^2 > chi2_threshold


    raise NotImplementedError( "proposed stub: needs review" )
```

Whether a slipping foot is dropped from the update or has its noise inflated is open. Source: `02_contact_and_kinematic_correction.md`, \"Contact detection\".

## 8. Compute the contact confidence

**Status:** proposed stub, needs review.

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
    Proposed stub. Compute a contact confidence in [0, 1] for each foot.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    Proposed: gamma_i = c_i ( 1 - F_chi2_3( D_i^2 ) ), the chi-square tail
    probability of the slip statistic, with the closed form
    F_chi2_3( x ) = erf( sqrt( x / 2 ) ) - sqrt( 2 x / pi ) exp( -x / 2 ).
    Review: the reference and diagram give no formula; this form is a proposal.
    """


    # pseudo-code:
    # F_i     = erf( sqrt( D_i^2 / 2 ) ) - sqrt( 2 D_i^2 / pi ) exp( -D_i^2 / 2 )
    # gamma_i = c_i ( 1 - F_i )


    raise NotImplementedError( "proposed stub: needs review" )
```

Proposed form: the reference and the diagram give no formula for \"Compute Contact Confidence\", so this chi-square tail probability is a proposal.

## 9. Adjust the confidence for the terrain

**Status:** proposed stub, needs review.

$$
\gamma'_i = v_i\,\gamma_i
$$

- Inputs: $\gamma_i$, (4,); $v_i$, terrain validity under foot $i$ (the diagram's $\mathcal F_i = \{\mathbf 0\}$ when $v_i = 0$), (4,), bool.
- Outputs: $\gamma'_i$, (4,).

<!-- CODE state_estimation/contact.py compute_terrain_adjusted_confidence -->

```python
def compute_terrain_adjusted_confidence( contact_confidence : np.ndarray, terrain_validity : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the contact confidence after the terrain check.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    gamma'_i = v_i gamma_i.
    Review: the diagram also carries a covariance scale s_Sigma,i; whether it
    scales gamma_i or the measurement noise R_KF,i is not specified.
    """


    # pseudo-code:
    # gamma'_i = v_i gamma_i


    raise NotImplementedError( "proposed stub: needs review" )
```

Proposed form; the diagram's covariance scale $s_{\Sigma,i}$ is left out until its use (confidence or $\mathbf R_{\mathrm{KF},i}$) is decided. Source: correction diagram block \"Adjust Confidence for Terrain\".

## 10. Select the valid stance contacts

**Status:** proposed stub, needs review.

$$
c_{\mathrm{valid},i} = c_i \land \big(\gamma_i \ge \gamma_{\min}\big)
$$

- Inputs: $c_i$, (4,), bool; $\gamma_i$, (4,); $\gamma_{\min}$, minimum confidence.
- Outputs: $\mathbf c_{\mathrm{valid}} \in \{0, 1\}^4$.

<!-- CODE state_estimation/contact.py is_stance_contact_valid -->

```python
def is_stance_contact_valid( contact_flags : np.ndarray, contact_confidence : np.ndarray, confidence_threshold : float ) -> np.ndarray:
    """
    Proposed stub. Determine whether each measured stance contact is trusted.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    c_valid,i = c_i AND ( gamma_i >= gamma_min ).
    Review: gamma_min, and whether c_valid or c_meas selects the anchor process noise.
    """


    # pseudo-code:
    # c_valid_i = c_i and gamma_i >= gamma_min


    raise NotImplementedError( "proposed stub: needs review" )
```

The diagram routes $\mathbf c_{\mathrm{valid}}$ into \"Predict Measurements\" and into the anchor process noise; today the measured flags go there. Source: correction diagram data object \"Valid Stance Contacts\".

## 11. Detect touchdown

**Status:** proposed stub, needs review.

$$
\mathrm{td}_i = c_{i,k} \land \lnot c_{i,k-1}
$$

- Inputs: $c_{i,k}$, $c_{i,k-1}$, stance flags of this and the previous sample, (4,), bool.
- Outputs: $\mathrm{td}_i$, (4,), bool.

<!-- CODE state_estimation/contact.py is_foot_touching_down -->

```python
def is_foot_touching_down( contact_flags : np.ndarray, previous_contact_flags : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Determine whether each foot has just gone from swing to stance.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    touchdown_i = c_{i,k} AND NOT c_{i,k-1}.
    """


    # pseudo-code:
    # touchdown_i = c_i and not c_prev_i


    raise NotImplementedError( "proposed stub: needs review" )
```

Feeds [`ekf_core.update_state_at_touchdown`](ekf_core.md). Source: `02_contact_and_kinematic_correction.md`, \"Algorithmic Pseudocode\".

## 12. Pack the flags into the contact mode

**Status:** proposed stub, needs review.

$$
\mathrm{mode}_{\mathrm{meas}} = 8c_1 + 4c_2 + 2c_3 + c_4
$$

- Inputs: $c_1 \dots c_4$, flags in the order FL, FR, RL, RR.
- Outputs: $\mathrm{mode}_{\mathrm{meas}} \in \{0, \dots, 15\}$.

<!-- CODE state_estimation/contact.py compute_contact_mode -->

```python
def compute_contact_mode( contact_flags : np.ndarray ) -> int:
    """
    Proposed stub. Compute the contact mode number of the four measured flags.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        c_1..c_4 in the order FL, FR, RL, RR.

    Returns
    -------
    int
        mode_meas in 0..15 (15 = all four feet in stance).

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    mode_meas = 8 c_1 + 4 c_2 + 2 c_3 + c_4 (bit order FL, FR, RL, RR).
    Review: confirm the bit order against the gait scheduler's stanceLegs.
    """


    # pseudo-code:
    # mode = 8 c_FL + 4 c_FR + 2 c_RL + c_RR


    raise NotImplementedError( "proposed stub: needs review" )
```

Bit order as in `08_locomotion_reference/01_gait_scheduler.md`. Source: `03_odometry_fusion_and_output.md`, \"Output assembly\".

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
- Blocks 4-12 are proposed stubs (they raise `NotImplementedError` and are not called); see [proposed_stubs.md](../docs/proposed_stubs.md) for the open review questions.
