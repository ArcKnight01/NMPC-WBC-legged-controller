# rolling_contact

[`rolling_contact.py`](../state_estimation/robot_model/rolling_contact.py)

![State Estimation: Contact and Kinematic Correction](../../docs/diagrams/components/State_Estimation/subcomponents/Contact_and_Kinematic_Correction/state_estimation_contact_and_kinematic_correction.svg)

## 1. Compute the rolling foot-sphere centre velocities

<a id="compute-rolling-foot-center-velocities-body-pseudocode"></a>

[contract:se-rolling-contact-centre](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#contract:se-rolling-contact-centre) · [`se_pred` / `anc`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-rolling-foot-center-velocities-body) · [`state_estimation.robot_model.rolling_contact.compute_rolling_foot_center_velocities_body()`](../state_estimation/robot_model/rolling_contact.py#L21) · Exact · optional live rolling-foot path.


$$
\boldsymbol\omega_{f,i} = \boldsymbol\omega_b + {}^{B}\boldsymbol\omega^{\mathrm{rel}}_i
$$

$$
\mathbf v_{c,i} = \boldsymbol\omega_{f,i} \times \big(r\,\mathbf R^\top\mathbf e_z\big)
$$

- Inputs: $\boldsymbol\omega_b = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g \in \mathbb R^3$ (rad/s), bias-corrected base angular velocity, base axes; ${}^{B}\boldsymbol\omega^{\mathrm{rel}}_i$ (rad/s), foot angular velocity relative to the base, base axes, (4, 3); $\mathbf R = \mathbf R_{WB} \in SO(3)$, base orientation; $r$ (m), foot sphere radius (0.02 m for the Go2).
- Outputs: $\mathbf v_{c,i} \in \mathbb R^3$ (m/s), velocity of foot-sphere centre $i$ under pure rolling, base axes, stacked as (4, 3), FL, FR, RL, RR.

<!-- CODE state_estimation/robot_model/rolling_contact.py compute_rolling_foot_center_velocities_body -->

```python
def compute_rolling_foot_center_velocities_body( omega_base_body          : np.ndarray,
                                                 omega_foot_relative_body : np.ndarray,
                                                 rotation                 : np.ndarray,
                                                 radius                   : float ) -> np.ndarray:
    """
    Compute the velocity of each foot-sphere centre for pure rolling on flat ground.

    Parameters
    ----------
    omega_base_body : array_like, shape (3,)
        Base angular velocity, base axes, rad/s (bias-corrected gyro).
    omega_foot_relative_body : array_like, shape (4, 3)
        Foot angular velocity relative to the base, base axes, rad/s.
    rotation : array_like, shape (3, 3)
        R = base orientation in the world frame.
    radius : float
        Foot sphere radius, m.

    Returns
    -------
    ndarray, shape (4, 3)
        v_c,i = foot-sphere centre velocity, base axes, m/s, order FL, FR, RL, RR.
    """


    # pseudo-code:
    # z_body = R^T e_z ; w_foot,i = w_base + w_rel,i ; v_c,i = w_foot,i x ( r z_body )


    up_body = rotation.T @ np.array( [ 0.0, 0.0, 1.0 ] )
    omega   = omega_base_body[ None, : ] + omega_foot_relative_body


    return np.cross( omega, radius * up_body[ None, : ] )
```

The contact point of a sphere rolling without slip is at rest, so the centre, $r$ above it along the world vertical $\mathbf e_z$, moves at $\boldsymbol\omega_{f,i} \times r\,\mathbf e_z$; `apply_rolling_foot_motion` in [ekf_core](ekf_core.md) then shifts each stance foot by $\mathbf R\,\mathbf v_{c,i}\,\Delta t$.

## Sources

- Go2 equation reference, 03_state_estimation/implementation/01_our_ekf.md (rolling-foot velocity and nominal shift).
- Go2 equation reference, 03_state_estimation/02_contact_and_kinematic_correction.md (stance foot as a fixed ground point, the model the rolling term corrects).
- Unitree Go2 description, package `go2_description` (`urdf/robot.urdf`, `xacro/const.xacro`) in quadruped_ros2_control, https://github.com/legubiao/quadruped_ros2_control (foot collision sphere radius `foot_radius` = 0.02 m).
- [REPORT.md](../REPORT.md), section "Task B: the systematic distance under-read" (hypothesis 2 and the fix).
- [robot_model/design.md](../state_estimation/robot_model/design.md), the robot-model design document with the formulations and tests.

## Notes

- Assumes flat ground ($\mathbf e_z$ is the contact normal) and no slip; the measured residual slip is about 1 % of travel on default ground and 7–8 % at friction 0.2–0.4 (REPORT.md, Tasks B and C).
