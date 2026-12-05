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

## Sources

- M. Bloesch, M. Hutter, M. A. Hoepflinger, S. Leutenegger, C. Gehring, C. D. Remy and R. Siegwart, "State Estimation for Legged Robots: Consistent Fusion of Leg Kinematics and IMU", Robotics: Science and Systems VIII, Sydney, 2012, pp. 17-24, doi:10.15607/RSS.2012.VIII.003.
- Go2 equation reference, 03_state_estimation/02_contact_and_kinematic_correction.md (target design: contact detection and the stance-foot model).
- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (contact as coded).
- [overview.md](../docs/overview.md) and [README.md](../README.md), the package overview and the `foot_force_threshold` and `foot_force_timeout` parameters.

## Notes

- Contact is a hard per-sample threshold with no hysteresis or slip test; the equation reference describes the stale case only as skipping the sample, while the node can also assume all feet in stance.
