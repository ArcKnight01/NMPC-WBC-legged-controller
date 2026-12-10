# SwingLegController

[`SwingLegController.hpp`](../include/locomotion_reference/swing_leg_controller/SwingLegController.hpp)

![Locomotion Reference: Swing Trajectory Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.svg)

## 1. Store the PD gains

$$
(k_p, k_d) \leftarrow \text{gains}
$$

- Inputs: $k_p$ (1/s²), position gain; $k_d$ (1/s), velocity gain.
- Outputs: the stored gains.

<!-- CODE src/swing_leg_controller/SwingLegController.cpp PdSwingLegController::PdSwingLegController -->

```cpp
PdSwingLegController::PdSwingLegController( const SwingLegGains & gains )
{


    // pseudo-code:
    // gains = ( kp, kd )


    this->gains = gains;
}
```

The interface `SwingLegController` has no definition of its own; this is its first implementation.

## 2. Compute the PD joint accelerations

$$
\ddot{\mathbf q}_{cmd} = \ddot{\mathbf q}_r + k_p(\mathbf q_r - \mathbf q) + k_d(\dot{\mathbf q}_r - \dot{\mathbf q})
$$

- Inputs: $\mathbf q_r$, $\dot{\mathbf q}_r$, $\ddot{\mathbf q}_r$, the joint reference; $\mathbf q$, $\dot{\mathbf q}$, the measured joints.
- Outputs: $\ddot{\mathbf q}_{cmd}$ (rad/s²).

<!-- CODE src/swing_leg_controller/SwingLegController.cpp PdSwingLegController::computeJointAcceleration -->

```cpp
Eigen::Vector3d PdSwingLegController::computeJointAcceleration( const JointReference & desired,
                                                                const JointState &     measured ) const
{


    // pseudo-code:
    // qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )
    //
    // The reference acceleration carries the swing's motion; a spring (kp) and a damper (kd) correct the errors.
    // Near the reference this is the Cartesian PD law with the same gains, since delta p = J delta q.


    return desired.accelerations + gains.kp * ( desired.positions - measured.positions )
                                 + gains.kd * ( desired.velocities - measured.velocities );
}
```

Near the reference this is the Cartesian PD law with the same gains, since $\delta\mathbf p = J\,\delta\mathbf q$.

## 3. Store the custom law's gains

$$
(k_p, k_d) \leftarrow \text{gains}
$$

- Inputs: $k_p$ (1/s²); $k_d$ (1/s).
- Outputs: the stored gains.

<!-- CODE src/swing_leg_controller/SwingLegController.cpp CustomSwingLegController::CustomSwingLegController -->

```cpp
CustomSwingLegController::CustomSwingLegController( const SwingLegGains & gains )
{


    // pseudo-code:
    // gains = ( kp, kd )


    this->gains = gains;
}
```

The same gains as the PD law, so selecting `"custom"` changes nothing until its law is replaced.

## 4. Compute the custom law's joint accelerations

$$
\ddot{\mathbf q}_{cmd} = \ddot{\mathbf q}_r + k_p(\mathbf q_r - \mathbf q) + k_d(\dot{\mathbf q}_r - \dot{\mathbf q})
$$

- Inputs: the joint reference and the measured joints, as in block 2.
- Outputs: $\ddot{\mathbf q}_{cmd}$ (rad/s²).

<!-- CODE src/swing_leg_controller/SwingLegController.cpp CustomSwingLegController::computeJointAcceleration -->

```cpp
Eigen::Vector3d CustomSwingLegController::computeJointAcceleration( const JointReference & desired,
                                                                    const JointState &     measured ) const
{


    // pseudo-code:
    // qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )
    //
    // Placeholder: the PD law, until the project's own law replaces it.


    return desired.accelerations + gains.kp * ( desired.positions - measured.positions )
                                 + gains.kd * ( desired.velocities - measured.velocities );
}
```

A placeholder: the PD law, until the project's own law replaces it.

## 5. Build the configured controller

<a id="buildswinglegcontroller-pseudocode"></a>

[contract:locomotion-controller-selection](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#contract:locomotion-controller-selection) · [`lrg_system` · proposed controller selection before `swing`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildswinglegcontroller) · [`locomotion_reference::buildSwingLegController()`](../src/swing_leg_controller/SwingLegController.cpp#L71) · Exact · first-party locomotion function.


$$
\mathcal C = \begin{cases} \text{CustomSwingLegController}(k_p, k_d) & \text{name} = \texttt{custom} \\ \text{PdSwingLegController}(k_p, k_d) & \text{otherwise} \end{cases}
$$

- Inputs: the controller name; $k_p$, $k_d$.
- Outputs: the controller, owned by the caller.

<!-- CODE src/swing_leg_controller/SwingLegController.cpp buildSwingLegController -->

```cpp
std::unique_ptr<SwingLegController> buildSwingLegController( const std::string &   name,
                                                             const SwingLegGains & gains )
{


    // pseudo-code:
    // controller = CustomSwingLegController( gains )   if name is "custom"
    //              PdSwingLegController( gains )       otherwise


    if ( name == "custom" )
    {
        return std::make_unique<CustomSwingLegController>( gains );
    }


    return std::make_unique<PdSwingLegController>( gains );
}
```

An unknown name falls back to the PD law.

## Sources

- K. M. Lynch, F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, chapters 5 and 6.
- [swing_leg_controller.md](../docs/swing_leg_controller.md), the component document with the derivations and hand-checked examples.

## Notes

- Not called by the swing leg controller node, which publishes joint positions only.
