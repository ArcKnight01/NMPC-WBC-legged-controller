# odometry_fusion

[`odometry_fusion.py`](../state_estimation/odometry_fusion.py)

Proposed stub module: every function raises `NotImplementedError` and none is called by the node or the replay.

![State Estimation: Odometry Fusion and Output](../../docs/diagrams/components/State_Estimation/subcomponents/Odometry_Fusion_and_Output/state_estimation_odometry_fusion_and_output.svg)

## 1. Check the odometry time offset

**Status:** proposed stub, needs review.

$$
\big|t_{\mathrm{odo}} - t\big| \le \Delta t_{\max}
$$

- Inputs: $t_{\mathrm{odo}}$, s; $t$, estimate stamp, s; $\Delta t_{\max}$, s.
- Outputs: Whether to fuse, bool.

<!-- CODE state_estimation/odometry_fusion.py is_odometry_time_aligned -->

```python
def is_odometry_time_aligned( odometry_time : float, estimate_time : float, max_time_offset : float ) -> bool:
    """
    Proposed stub. Determine whether an odometry sample is close enough in time to the estimate to be fused.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    aligned = | t_odo - t | <= Delta t_max.
    Review: Delta t_max, and whether late odometry should instead be fused
    against a buffered past estimate.
    """


    # pseudo-code:
    # aligned = | t_odo - t | <= dt_max


    raise NotImplementedError( "proposed stub: needs review" )
```

Proposed form; the diagram block \"Align Timestamps\" has no equation.

## 2. Interpolate the odometry pose to the estimate time

**Status:** proposed stub, needs review.

$$
\alpha = \frac{t - t_a}{t_b - t_a},\qquad \mathbf p(t) = \mathbf p_a + \alpha(\mathbf p_b - \mathbf p_a),\qquad \mathbf R(t) = \mathbf R_a\,\mathrm{Exp}\big(\alpha\,\mathrm{Log}(\mathbf R_a^\top\mathbf R_b)\big)
$$

- Inputs: $t_a \le t \le t_b$, s; $\mathbf p_a, \mathbf p_b$, (2, 3), m; $\mathbf R_a, \mathbf R_b$, (2, 3, 3); $t$, s.
- Outputs: $\mathbf p(t)$, (3,), m; $\mathbf R(t)$, (3, 3); odometry frame.

<!-- CODE state_estimation/odometry_fusion.py compute_interpolated_odometry_pose -->

```python
def compute_interpolated_odometry_pose( times : np.ndarray, positions : np.ndarray, rotations : np.ndarray, query_time : float ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed stub. Compute the odometry pose at the estimate's time from the two bracketing samples.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    alpha = ( t - t_a ) / ( t_b - t_a ) ;
    p( t ) = p_a + alpha ( p_b - p_a ) ;
    R( t ) = R_a Exp( alpha Log( R_a^T R_b ) ).
    """


    # pseudo-code:
    # alpha = ( t - t_a ) / ( t_b - t_a )
    # p = p_a + alpha ( p_b - p_a )
    # R = R_a Exp( alpha Log( R_a^T R_b ) )


    raise NotImplementedError( "proposed stub: needs review" )
```

Proposed form for \"Align Timestamps\".

## 3. Transform the odometry into the filter world frame

**Status:** proposed stub, needs review.

$$
\mathbf p_{\mathrm{odo}}^W = \mathbf R_{Wo}\,\mathbf p_{\mathrm{odo}} + \mathbf t_{Wo},\qquad \mathbf R_{\mathrm{odo}}^W = \mathbf R_{Wo}\,\mathbf R_{\mathrm{odo}}
$$

- Inputs: $\mathbf T_{W\leftarrow\mathrm{odom}} = (\mathbf R_{Wo}, \mathbf t_{Wo})$, (4, 4); $\mathbf p_{\mathrm{odo}}$, (3,), m; $\mathbf R_{\mathrm{odo}}$, (3, 3).
- Outputs: $\mathbf p_{\mathrm{odo}}^W$, (3,), m; $\mathbf R_{\mathrm{odo}}^W$, (3, 3).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_pose_in_world -->

```python
def compute_odometry_pose_in_world( transform_world_odom : np.ndarray, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Proposed stub. Compute the odometry pose in the filter's world frame W.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    p_odo^W = R_Wo p_odo + t_Wo ; R_odo^W = R_Wo R_odo.
    Review: how T_W<-odom is obtained (first matched pair at start-up, or a
    static TF), and whether the odometry base frame equals ours.
    """


    # pseudo-code:
    # p_W = R_Wo p_odo + t_Wo
    # R_W = R_Wo R_odo


    raise NotImplementedError( "proposed stub: needs review" )
```

How $\mathbf T_{W\leftarrow\mathrm{odom}}$ is obtained is open. Source: diagram block \"Transform Odometry Frame\".

## 4. Rotate the odometry covariance into the residual coordinates

**Status:** proposed stub, needs review.

$$
\mathbf R_{\mathrm{odo}} = \mathbf A\,\boldsymbol\Sigma_{\mathrm{odo}}\,\mathbf A^\top,\qquad \mathbf A = \operatorname{blockdiag}\big(\mathbf R_{Wo},\ \mathbf R_{\mathrm{odo}}^\top\big)
$$

- Inputs: $\mathbf R_{Wo}$, (3, 3); $\mathbf R_{\mathrm{odo}}$, odometry frame $\leftarrow$ base, (3, 3); $\boldsymbol\Sigma_{\mathrm{odo}}$, `nav_msgs` pose covariance, (6, 6).
- Outputs: $\mathbf R_{\mathrm{odo}}$, (6, 6), world position and right rotation error.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_covariance_in_world -->

```python
def compute_odometry_covariance_in_world( rotation_world_odom : np.ndarray, odometry_rotation : np.ndarray, odometry_pose_covariance : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the odometry pose covariance R_odo in the residual's coordinates.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    A = blockdiag( R_Wo, R_odo^T ): a fixed-axis error phi in the odometry
    frame equals the right error R_odo^T phi, and positions rotate by R_Wo.
    Review: derived here; the diagram only says "covariance rotation".
    """


    # pseudo-code:
    # A     = blockdiag( R_Wo, R_odo^T )
    # R_odo = A Sigma_odo A^T


    raise NotImplementedError( "proposed stub: needs review" )
```

Derived here (a fixed-axis error $\boldsymbol\phi$ equals the right error $\mathbf R_{\mathrm{odo}}^\top\boldsymbol\phi$); the diagram only says \"covariance rotation\".

## 5. Compute the odometry pose residual

**Status:** proposed stub, needs review.

$$
\mathbf r_{\mathrm{odo}} = \begin{bmatrix} \mathbf p_{\mathrm{odo}} - \hat{\mathbf p} \\ \mathrm{Log}\big(\hat{\mathbf R}^\top\mathbf R_{\mathrm{odo}}\big) \end{bmatrix} \in \mathbb R^6
$$

- Inputs: $\hat{\mathbf p}$, $\hat{\mathbf R}$ from $X'$; $\mathbf p_{\mathrm{odo}}$, (3,), m, $W$; $\mathbf R_{\mathrm{odo}}$, (3, 3).
- Outputs: $\mathbf r_{\mathrm{odo}}$, (6,), m and rad.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_residual -->

```python
def compute_odometry_residual( state : EkfState, odometry_position : np.ndarray, odometry_rotation : np.ndarray ) -> np.ndarray:
    """
    Proposed stub. Compute the pose residual between the odometry and the filter.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    r_odo = [ p_odo - p ; Log( R^T R_odo ) ].
    """


    # pseudo-code:
    # r_p = p_odo - p
    # r_R = Log( R^T R_odo )
    # r   = [ r_p ; r_R ]


    raise NotImplementedError( "proposed stub: needs review" )
```

Source: `03_odometry_fusion_and_output.md`, \"Odometry fusion (proposed)\".

## 6. Get the odometry Jacobian

**Status:** proposed stub, needs review.

$$
\mathbf H = \begin{bmatrix} \mathbf I_3 & \mathbf 0 & \mathbf 0 & \mathbf 0 \\ \mathbf 0 & \mathbf 0 & \mathbf I_3 & \mathbf 0 \end{bmatrix} \quad\text{(columns } \delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \text{rest)}
$$

- Inputs: None.
- Outputs: $\mathbf H$, (6, 27).

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_jacobian -->

```python
def compute_odometry_jacobian() -> np.ndarray:
    """
    Proposed stub. Get the Jacobian of the pose residual with respect to the error state.

    Returns
    -------
    ndarray, shape (6, 27)
        H: identity on dp (rows 0:3) and on dtheta (rows 3:6), zero elsewhere.

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    To first order p = p_hat + dp and Log( R^T R_odo ) = Log( R_hat^T R_odo ) - dtheta,
    so H = [ I 0 0 ... ; 0 0 I ... ] in the order [ dp, dv, dtheta, dd, db_a, db_g ].
    Review: the reference writes H without its blocks.
    """


    # pseudo-code:
    # H = zeros( 6, 27 ) ; H[ 0:3, dp ] = I3 ; H[ 3:6, dtheta ] = I3


    raise NotImplementedError( "proposed stub: needs review" )
```

To first order, as for the full orientation measurement; the reference writes $\mathbf H$ without its blocks.

## 7. Compute the fused information matrix

**Status:** proposed stub, needs review.

$$
\boldsymbol\Lambda = \omega\,\mathbf P^{-1} + (1 - \omega)\,\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\mathbf H
$$

- Inputs: $\mathbf P$, (27, 27); $\mathbf H$, (6, 27); $\mathbf R_{\mathrm{odo}}$, (6, 6); $\omega \in [0, 1]$.
- Outputs: $\boldsymbol\Lambda$, (27, 27).

<!-- CODE state_estimation/odometry_fusion.py compute_covariance_intersection_information -->

```python
def compute_covariance_intersection_information( covariance : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed stub. Compute the fused information matrix of covariance intersection.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    Lambda = omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H.
    """


    # pseudo-code:
    # Lambda = omega inverse( P ) + ( 1 - omega ) H^T inverse( R_odo ) H


    raise NotImplementedError( "proposed stub: needs review" )
```

Source: `03_odometry_fusion_and_output.md`, \"Odometry fusion (proposed)\".

## 8. Compute the fused error estimate

**Status:** proposed stub, needs review.

$$
\delta\mathbf x = \boldsymbol\Lambda^{-1}(1 - \omega)\,\mathbf H^\top\mathbf R_{\mathrm{odo}}^{-1}\,\mathbf r_{\mathrm{odo}},\qquad \mathbf P^+ = \boldsymbol\Lambda^{-1}
$$

- Inputs: $\boldsymbol\Lambda$, (27, 27); $\mathbf H$; $\mathbf R_{\mathrm{odo}}$; $\mathbf r_{\mathrm{odo}}$, (6,); $\omega$.
- Outputs: $\delta\mathbf x$, (27,).

<!-- CODE state_estimation/odometry_fusion.py compute_covariance_intersection_error -->

```python
def compute_covariance_intersection_error( information : np.ndarray, jacobian : np.ndarray, odometry_covariance : np.ndarray, residual : np.ndarray, weight : float ) -> np.ndarray:
    """
    Proposed stub. Compute the fused error estimate of covariance intersection.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r_odo.
    Equivalent Kalman form: K_omega = P_omega H^T ( H P_omega H^T + R_omega )^-1
    with P_omega = P / omega and R_omega = R_odo / ( 1 - omega ).
    """


    # pseudo-code:
    # dx = inverse( Lambda ) ( 1 - omega ) H^T inverse( R_odo ) r
    #
    # alternative: Kalman form with P / omega and R_odo / ( 1 - omega ), reusing compute_kalman_gain


    raise NotImplementedError( "proposed stub: needs review" )
```

Equivalent Kalman form with $\mathbf P/\omega$ and $\mathbf R_{\mathrm{odo}}/(1-\omega)$, which would reuse `compute_kalman_gain`. Source: `03_odometry_fusion_and_output.md`.

## 9. Choose the weight omega

**Status:** proposed stub, needs review.

$$
\omega^* = \arg\min_{\omega \in [0, 1]}\ -\log\det\boldsymbol\Lambda(\omega) \quad\text{or}\quad \omega^* = \arg\min_{\omega \in [0, 1]}\ \operatorname{tr}\big(\boldsymbol\Lambda(\omega)^{-1}\big)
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
    Proposed stub. Compute the covariance-intersection weight omega that minimizes the chosen criterion.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    DETERMINANT: omega* = argmin_{omega in [0, 1]} -log det Lambda( omega ),
    stationary where tr( Lambda^-1 ( P^-1 - H^T R_odo^-1 H ) ) = 0.
    TRACE: omega* = argmin_{omega in [0, 1]} tr( Lambda( omega )^-1 ).
    Both are convex in omega; golden-section search or a few Newton steps.
    Review: which criterion; for TRACE, over the 6 observed coordinates or with unit scaling.
    """


    # pseudo-code:
    # DETERMINANT: omega = argmin over [0, 1] of -log det( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H )
    # TRACE:       omega = argmin over [0, 1] of tr( inverse( omega P^-1 + ( 1 - omega ) H^T R_odo^-1 H ) )
    # 1-D search: golden section on [0, 1]


    raise NotImplementedError( "proposed stub: needs review" )
```

Both criteria are convex in $\omega$ (golden-section search or a few Newton steps). Source: `03_odometry_fusion_and_output.md`, \"Choosing $\omega$\".

## 10. Compute the odometry gate statistic

**Status:** proposed stub, needs review.

$$
\mathbf S = \mathbf H\mathbf P\mathbf H^\top + \mathbf R_{\mathrm{odo}},\qquad D^2 = \mathbf r_{\mathrm{odo}}^\top\,\mathbf S^{-1}\,\mathbf r_{\mathrm{odo}}
$$

- Inputs: $\mathbf r_{\mathrm{odo}}$, (6,); $\mathbf H$; $\mathbf P$; $\mathbf R_{\mathrm{odo}}$.
- Outputs: $D^2$, scalar.

<!-- CODE state_estimation/odometry_fusion.py compute_odometry_mahalanobis_distance -->

```python
def compute_odometry_mahalanobis_distance( residual : np.ndarray, jacobian : np.ndarray, covariance : np.ndarray, odometry_covariance : np.ndarray ) -> float:
    """
    Proposed stub. Compute the squared Mahalanobis distance of the odometry residual.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    S = H P H^T + R_odo ; D^2 = r_odo^T S^-1 r_odo.
    Review: S assumes independent errors, which covariance intersection does not;
    an alternative gate uses P / omega and R_odo / ( 1 - omega ).
    """


    # pseudo-code:
    # S   = H P H^T + R_odo
    # D^2 = r^T inverse( S ) r


    raise NotImplementedError( "proposed stub: needs review" )
```

$\mathbf S$ assumes independent errors, which covariance intersection does not (open). Source: `03_odometry_fusion_and_output.md` (\"fails a Mahalanobis gate\").

## 11. Gate the odometry

**Status:** proposed stub, needs review.

$$
\mathrm{accepted} = D^2 \le \chi^2_{6,\,1-\alpha}
$$

- Inputs: $D^2$; $\chi^2_{6,1-\alpha}$ (12.59 at 95 %).
- Outputs: bool; when false the filter keeps $X'$.

<!-- CODE state_estimation/odometry_fusion.py is_odometry_accepted -->

```python
def is_odometry_accepted( mahalanobis_distance : float, gate_threshold : float ) -> bool:
    """
    Proposed stub. Determine whether the odometry passes the chi-square gate.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    accepted = D^2 <= chi^2_{6, 1 - alpha}; otherwise the filter keeps its kinematic state.
    Review: the gate level, and how many rejections in a row reset T_W<-odom.
    """


    # pseudo-code:
    # accepted = D^2 <= chi2_threshold


    raise NotImplementedError( "proposed stub: needs review" )
```

Source: diagram block \"Gate & Fall Back\".

## 12. Fuse one odometry pose by covariance intersection

**Status:** proposed stub, needs review.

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
    Proposed stub. Fuse one time-aligned, world-frame odometry pose into the state by covariance intersection.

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

    Raises
    ------
    NotImplementedError
        Always: proposed stub, needs review.

    Notes
    -----
    r = r_odo ; H ; gate on D^2 ; omega* ; Lambda ; dx = Lambda^-1 ( 1 - omega ) H^T R_odo^-1 r ;
    P+ = Lambda^-1 ; inject dx ; reset.
    Review: the reference marks this form as a local linearized adaptation
    that must be validated before it is implemented.
    """


    # pseudo-code:
    # r = compute_odometry_residual( x, p_odo, R_odo ) ; H = compute_odometry_jacobian()
    # if not is_odometry_accepted( compute_odometry_mahalanobis_distance( r, H, P, R_odo ), chi2 ): return x
    # omega  = compute_covariance_intersection_weight( P, H, R_odo, criterion )
    # Lambda = compute_covariance_intersection_information( P, H, R_odo, omega )
    # dx     = compute_covariance_intersection_error( Lambda, H, R_odo, r, omega )
    # x      = update_state_with_error( x, dx, inverse( Lambda ) ) ; apply_error_reset( x, dx )


    raise NotImplementedError( "proposed stub: needs review" )
```

The reference marks this form as a local linearized adaptation that must be validated before it is implemented.

## Sources

- S. J. Julier and J. K. Uhlmann, "A non-divergent estimation algorithm in the presence of unknown correlations", Proc. American Control Conference, 1997, pp. 2369-2373.
- J. Solà, J. Deray and D. Atchuthan, "A micro Lie theory for state estimation in robotics", arXiv:1812.01537, 2018.
- Go2 equation reference, 03_state_estimation/03_odometry_fusion_and_output.md, "Odometry fusion (proposed)", "Covariance intersection from first principles" and "Choosing $\omega$" (target design).
- Go2 equation reference, Odometry Fusion & Output diagram blocks "Align Timestamps", "Transform Odometry Frame", "Compute Pose Residual", "Fuse by Covariance Intersection", "Gate & Fall Back" (all drawn as proposed).
- [state_output_review.md](../docs/state_output_review.md) and [code_vs_design_review.md](../docs/code_vs_design_review.md) §4.1.

## Notes

- All blocks are proposed stubs, needs review; the open questions (time offset, $\mathbf T_{W\leftarrow\mathrm{odom}}$, gate level, $\omega$ criterion, the gate covariance under covariance intersection) are listed in [proposed_stubs.md](../docs/proposed_stubs.md).
- `IntersectionCriterion` (`DETERMINANT`, `TRACE`) selects the criterion of [block 9](#9-choose-the-weight-omega).
- Blocks 2, 3, 4 and 6 (interpolation, frame transform, covariance rotation, and the blocks of $\mathbf H$) are proposed forms derived here; the reference gives only the residual, the fusion and the criteria.
