# forward_kinematics

[`forward_kinematics.py`](../state_estimation/robot_model/forward_kinematics.py)

![State Estimation: Contact and Kinematic Correction](../../docs/diagrams/components/State_Estimation/subcomponents/Contact_and_Kinematic_Correction/state_estimation_contact_and_kinematic_correction.svg)

## 1. Compute the base-frame foot positions

<a id="compute-foot-positions-body-pseudocode"></a>

[alg:se-compute-foot-positions-body](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md#alg:se-compute-foot-positions-body) · [`fk` / `fkb`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-foot-positions-body) · [`state_estimation.robot_model.forward_kinematics.compute_foot_positions_body()`](../state_estimation/robot_model/forward_kinematics.py#L22) · Exact · first-party Pinocchio adapter.


$$
\mathbf s_i = {}^{B}\mathbf r_i(\mathbf q_j) = FK_i^{B}(\mathbf q_j)
$$

- Inputs: $\mathbf q_j \in \mathbb R^{12}$ (rad), joint angles keyed by joint name, every joint of the model required; the loaded fixed-base Pinocchio model (`LegKinematicsModel`).
- Outputs: $\mathbf s_i \in \mathbb R^3$ (m), foot-sphere centre of foot $i$ in the base frame $B$, stacked as (4, 3), FL, FR, RL, RR.

<!-- CODE state_estimation/robot_model/forward_kinematics.py compute_foot_positions_body -->

```python
def compute_foot_positions_body( kinematics : LegKinematicsModel, joint_positions : dict ) -> np.ndarray:
    """
    Compute foot positions in the base frame from joint angles.

    Parameters
    ----------
    kinematics : LegKinematicsModel
        Loaded model.
    joint_positions : dict[str, float]
        Joint name -> angle (rad). Must cover every joint in the model.

    Returns
    -------
    ndarray, shape (4, 3)
        s_i = base-frame position of each foot, order FL, FR, RL, RR.

    Raises
    ------
    KeyError
        If a model joint is missing from joint_positions.
    """


    # Reference: alg:se-compute-foot-positions-body
    # Companion: ../../pseudocode/forward_kinematics.md#compute-foot-positions-body-pseudocode
    # pseudo-code:
    # q[idx(name)] = angle(name) ; FK ; s_i = translation of foot frame i


    q = pin.neutral( kinematics.model )
    for name, index in kinematics.joint_q_index.items():
        if name not in joint_positions:
            raise KeyError( f"Joint '{name}' missing from joint states" )
        q[ index ] = joint_positions[ name ]


    pin.forwardKinematics( kinematics.model, kinematics.data, q )
    pin.updateFramePlacements( kinematics.model, kinematics.data )


    return np.array( [ kinematics.data.oMf[ fid ].translation.copy() for fid in kinematics.foot_frame_ids ] )
```

The model has no root joint, so Pinocchio's world frame is the base and the `oMf` translations are already ${}^{B}\mathbf r_i$ (see [urdf_model](urdf_model.md)).

## 2. Compute the foot angular velocities relative to the base

<a id="compute-foot-angular-velocities-body-pseudocode"></a>

[alg:se-compute-foot-angular-velocities-body](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md#alg:se-compute-foot-angular-velocities-body) · [`fk` · proposed relative angular velocity branch beside `fkb`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-foot-angular-velocities-body) · [`state_estimation.robot_model.forward_kinematics.compute_foot_angular_velocities_body()`](../state_estimation/robot_model/forward_kinematics.py#L65) · Exact · first-party Pinocchio adapter.


$$
{}^{B}\boldsymbol\omega^{\mathrm{rel}}_i = \mathbf J_{\omega,i}(\mathbf q_j)\,\dot{\mathbf q}_j
$$

- Inputs: $\mathbf q_j \in \mathbb R^{12}$ (rad), joint angles by name, all required; $\dot{\mathbf q}_j \in \mathbb R^{12}$ (rad/s), joint rates by name, a missing joint counting as 0; $\mathbf J_{\omega,i}$, angular rows of foot $i$'s frame Jacobian in Pinocchio's `LOCAL_WORLD_ALIGNED` convention.
- Outputs: ${}^{B}\boldsymbol\omega^{\mathrm{rel}}_i \in \mathbb R^3$ (rad/s), angular velocity of foot frame $i$ relative to the base, base axes, stacked as (4, 3), FL, FR, RL, RR.

<!-- CODE state_estimation/robot_model/forward_kinematics.py compute_foot_angular_velocities_body -->

```python
def compute_foot_angular_velocities_body( kinematics : LegKinematicsModel, joint_positions : dict, joint_velocities : dict ) -> np.ndarray:
    """
    Compute each foot frame's angular velocity relative to the base, in base axes.

    Parameters
    ----------
    kinematics : LegKinematicsModel
        Loaded model.
    joint_positions : dict[str, float]
        Joint name -> angle (rad). Must cover every joint in the model.
    joint_velocities : dict[str, float]
        Joint name -> angular rate (rad/s); a missing joint counts as 0 rad/s.

    Returns
    -------
    ndarray, shape (4, 3)
        w_rel_i = angular velocity of foot frame i relative to the base, base
        axes, rad/s, order FL, FR, RL, RR.

    Raises
    ------
    KeyError
        If joint_positions is missing a joint of the model.
    """


    # Reference: alg:se-compute-foot-angular-velocities-body
    # Companion: ../../pseudocode/forward_kinematics.md#compute-foot-angular-velocities-body-pseudocode
    # pseudo-code:
    # q[idx(name)] = angle(name) ; v[idx_v(name)] = rate(name) ; FK with velocities
    # w_rel_i = angular part of the foot frame velocity, LOCAL_WORLD_ALIGNED (the fixed-base "world" is the base)


    q = pin.neutral( kinematics.model )
    v = np.zeros( kinematics.model.nv )
    for name, index in kinematics.joint_q_index.items():
        q[ index ] = joint_positions[ name ]
        v[ kinematics.model.joints[ kinematics.model.getJointId( name ) ].idx_v ] = joint_velocities.get( name, 0.0 )


    pin.forwardKinematics( kinematics.model, kinematics.data, q, v )
    pin.updateFramePlacements( kinematics.model, kinematics.data )


    return np.array( [ pin.getFrameVelocity( kinematics.model, kinematics.data, fid, pin.LOCAL_WORLD_ALIGNED ).angular
                       for fid in kinematics.foot_frame_ids ] )
```

For the fixed-base model `LOCAL_WORLD_ALIGNED` means base-aligned axes; the result feeds the rolling-foot velocity in [rolling_contact](rolling_contact.md).

## 3. Compute the leg Jacobians in the base frame

<a id="compute-leg-jacobians-body-pseudocode"></a>

[eq:se-leg-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-leg-jacobian) · [`fk` / `jj`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-leg-jacobians-body) · [`state_estimation.robot_model.forward_kinematics.compute_leg_jacobians_body()`](../state_estimation/robot_model/forward_kinematics.py#L113) · Exact · first-party Pinocchio adapter; called only when `kinematic_update: stance` (default `all`) and in offline replay.


$$
\mathbf J_{j,i} = \frac{\partial FK_i^B(\mathbf q)}{\partial \mathbf q_i} \in \mathbb R^{3\times 3}
$$

- Inputs: $\mathbf q \in \mathbb R^{12}$ (rad), joint angles keyed by joint name, every joint of the model required; the loaded fixed-base Pinocchio model (`LegKinematicsModel`).
- Outputs: $\mathbf J_{j,i} \in \mathbb R^{3\times 3}$ (m/rad), foot $i$'s position derivative with respect to its hip, thigh and calf angles, base axes, stacked as (4, 3, 3), FL, FR, RL, RR.

```python
def compute_leg_jacobians_body( kinematics : LegKinematicsModel, joint_positions : dict ) -> np.ndarray:


    # pseudo-code:
    # q[idx(name)] = angle(name) ; J_full_i = linear rows of the foot frame Jacobian, LOCAL_WORLD_ALIGNED (base axes)
    # J_j,i = columns of J_full_i for leg i's hip, thigh and calf joints
```

For the fixed-base model the foot of leg $i$ depends only on that leg's three joints, so the selected columns are the whole derivative; the result feeds the slip test and the encoder covariance $\sigma_q^2 \mathbf J_{j,i} \mathbf J_{j,i}^\top$ ([ekf_core](ekf_core.md#compute-kinematics-measurement-noise-pseudocode)).

## 4. Compute the foot velocities relative to the base

<a id="compute-foot-velocities-body-pseudocode"></a>

[eq:se-foot-velocity-body](../../../EECE555x_Project_Diagrams/equations_reference/03_state_estimation/02_contact_and_kinematic_correction.md#eq:se-foot-velocity-body) · [`fk` / `vel`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-compute-foot-velocities-body) · [`state_estimation.robot_model.forward_kinematics.compute_foot_velocities_body()`](../state_estimation/robot_model/forward_kinematics.py#L162) · Exact · first-party Pinocchio adapter; called only when `kinematic_update: stance` (default `all`) and in offline replay.


$$
\dot{\mathbf r}_i = \mathbf J_{j,i}\,\dot{\mathbf q}_i
$$

- Inputs: $\mathbf q \in \mathbb R^{12}$ (rad), joint angles by name, all required; $\dot{\mathbf q} \in \mathbb R^{12}$ (rad/s), joint rates by name, a missing joint counting as 0 rad/s.
- Outputs: $\dot{\mathbf r}_i \in \mathbb R^3$ (m/s), linear velocity of foot $i$ relative to the base, base axes, stacked as (4, 3), FL, FR, RL, RR.

```python
def compute_foot_velocities_body( kinematics : LegKinematicsModel, joint_positions : dict, joint_velocities : dict ) -> np.ndarray:


    # pseudo-code:
    # q[idx(name)] = angle(name) ; v[idx_v(name)] = rate(name) ; FK with velocities
    # r_dot_i = linear part of the foot frame velocity, LOCAL_WORLD_ALIGNED (= J_j,i q_dot_i in base axes)
```

The `LOCAL_WORLD_ALIGNED` linear frame velocity of the fixed-base model equals $\mathbf J_{j,i}\dot{\mathbf q}_i$ in base axes; the result feeds the predicted world foot velocity in [contact](contact.md#compute-predicted-foot-velocities-world-pseudocode).

## Sources

- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse and N. Mansard, The Pinocchio C++ Library: A Fast and Flexible Implementation of Rigid Body Dynamics Algorithms and Their Analytical Derivatives, Proc. IEEE/SICE Int. Symp. System Integration (SII), pp. 614–619, 2019. https://github.com/stack-of-tasks/pinocchio
- Unitree Go2 description, package `go2_description` (`urdf/robot.urdf`, `xacro/const.xacro`) in quadruped_ros2_control, https://github.com/legubiao/quadruped_ros2_control
- Go2 equation reference, 02_robot_model/01_forward_kinematics.md (foot position relative to the base, ${}^{B}\mathbf r_i = FK_i^{B}(\mathbf q_j)$).
- [robot_model/design.md](../state_estimation/robot_model/design.md), the robot-model design document with the formulations and tests.

## Notes

- The equation reference names the base-frame foot position ${}^{B}\mathbf r_i$; the code and the EKF call the same quantity $\mathbf s_i$ (the kinematic measurement).
