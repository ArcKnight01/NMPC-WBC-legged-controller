# urdf_model

[`urdf_model.py`](../state_estimation/robot_model/urdf_model.py)

![State Estimation: Contact and Kinematic Correction](../../docs/diagrams/components/State_Estimation/subcomponents/Contact_and_Kinematic_Correction/state_estimation_contact_and_kinematic_correction.svg)

## 1. Load the URDF into a fixed-base Pinocchio model

<a id="load-leg-kinematics-model-pseudocode"></a>

[contract:se-fixed-base-model](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/01_forward_kinematics.md#contract:se-fixed-base-model) · [`model` / `build`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-load-leg-kinematics-model) · [`state_estimation.robot_model.urdf_model.load_leg_kinematics_model()`](../state_estimation/robot_model/urdf_model.py#L50) · Exact · live fixed-base estimator model.


$$
\text{URDF} \mapsto \big(\mathcal M,\ \mathcal D,\ \{\,j \mapsto \mathrm{idx}_q(j)\,\},\ (f_{FL}, f_{FR}, f_{RL}, f_{RR})\big)
$$

- Inputs: URDF path (string), e.g. `go2_description/urdf/robot.urdf`; foot frame names (4 strings), FL, FR, RL, RR, default `<leg>_foot`.
- Outputs: $\mathcal M$, `pinocchio.Model` with the 12 revolute leg joints and no root joint; $\mathcal D$, its `pinocchio.Data`; $\mathrm{idx}_q(j)$, configuration index of each joint name; $f_i$, Pinocchio frame id of each foot frame (4 ints).

<!-- CODE state_estimation/robot_model/urdf_model.py load_leg_kinematics_model -->

```python
def load_leg_kinematics_model( urdf_path : str, foot_frame_names : tuple[ str, ... ] = DEFAULT_FOOT_FRAMES ) -> LegKinematicsModel:
    """
    Load the robot URDF into a fixed-base Pinocchio model.

    Parameters
    ----------
    urdf_path : str
        Path to the robot URDF (e.g. go2_description/urdf/robot.urdf).
    foot_frame_names : tuple[str, ...]
        Foot frame names in the order FL, FR, RL, RR.

    Returns
    -------
    LegKinematicsModel
        Model and lookups.

    Raises
    ------
    ValueError
        If a foot frame is missing from the URDF.
    """


    # pseudo-code:
    # model = buildModelFromUrdf( urdf )   (no root joint: base = reference frame)
    # q_index[ joint ] = model.joints[ joint ].idx_q ; foot ids = frame ids of the foot names


    # No root joint: the root link is fixed at the origin, so all frame
    # placements come out in the base frame.
    model = pin.buildModelFromUrdf( urdf_path )
    data  = model.createData()


    joint_q_index = { model.names[ j ] : model.joints[ j ].idx_q for j in range( 1, model.njoints ) }
    missing       = [ name for name in foot_frame_names if not model.existFrame( name ) ]
    if missing:
        raise ValueError( f"Foot frames not found in URDF: {missing}" )
    foot_frame_ids = tuple( model.getFrameId( name ) for name in foot_frame_names )


    return LegKinematicsModel( model          = model,
                               data           = data,
                               joint_q_index  = joint_q_index,
                               foot_frame_ids = foot_frame_ids )
```

Without a free-flyer root joint the base link is Pinocchio's universe frame, so every frame placement comes out in $B$, and a missing foot frame raises `ValueError`.

## Sources

- J. Carpentier, G. Saurel, G. Buondonno, J. Mirabel, F. Lamiraux, O. Stasse and N. Mansard, The Pinocchio C++ Library: A Fast and Flexible Implementation of Rigid Body Dynamics Algorithms and Their Analytical Derivatives, Proc. IEEE/SICE Int. Symp. System Integration (SII), pp. 614–619, 2019. https://github.com/stack-of-tasks/pinocchio
- Unitree Go2 description, package `go2_description` (`urdf/robot.urdf`, `xacro/const.xacro`) in quadruped_ros2_control, https://github.com/legubiao/quadruped_ros2_control
- Go2 equation reference, 02_robot_model/01_forward_kinematics.md (the robot model the foot kinematics are evaluated from).
- Go2 equation reference, 00_foundations/01_notation_and_frames.md (fixed-base versus Pinocchio free-flyer coordinates).
- [robot_model/design.md](../state_estimation/robot_model/design.md), the robot-model design document with the formulations and tests.

## Notes

- The model is fixed-base, unlike the floating-base (free-flyer or OCS2 Euler) models in the equation reference; the base pose enters only in the EKF, through $\mathbf R$ and $\mathbf p$.
