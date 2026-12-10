# LegKinematics

[`LegKinematics.hpp`](../include/locomotion_reference/swing_leg_controller/LegKinematics.hpp)

![Locomotion Reference: Swing Trajectory Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.svg)

## 1. Store the leg geometry

$$
(\mathbf p_{hip}, \mathbf p_{thigh}, L_{thigh}, L_{calf}) \leftarrow \text{geometry}
$$

- Inputs: $\mathbf p_{hip}$ (m), hip joint in the body frame; $\mathbf p_{thigh}$ (m), thigh joint from the hip; $L_{thigh}$, $L_{calf}$ (m), link lengths.
- Outputs: the stored geometry.

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::LegKinematics -->

```cpp
LegKinematics::LegKinematics( const LegGeometry & geometry )
{


    // pseudo-code:
    // geometry = hip position, thigh offset, thigh length, calf length


    this->geometry = geometry;
}
```

The hip turns about $x$, the thigh and calf about $y$.

## 2. Compute the foot position

<a id="computefootposition-pseudocode"></a>

[eq:leg-foot-position](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#eq:leg-foot-position) · [`swing_ik` · proposed inside per-leg inverse kinematics `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefootposition) · [`locomotion_reference::LegKinematics::computeFootPosition()`](../src/swing_leg_controller/LegKinematics.cpp#L32) · Exact · analytic leg-model substep.


$$
\mathbf p = \mathbf p_{hip} + R_x(q_h)\Big(\mathbf p_{thigh} + R_y(q_t)\big((0, 0, -L_{thigh}) + R_y(q_c)\,(0, 0, -L_{calf})\big)\Big)
$$

- Inputs: $(q_h, q_t, q_c)$ (rad), hip, thigh and calf angles.
- Outputs: $\mathbf p$ (m), body frame.

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::computeFootPosition -->

```cpp
Eigen::Vector3d LegKinematics::computeFootPosition( const Eigen::Vector3d & jointPositions ) const
{


    // pseudo-code:
    // p = p_hip + Rx( q_hip ) ( p_thigh + Ry( q_thigh ) ( ( 0, 0, -L_thigh ) + Ry( q_calf ) ( 0, 0, -L_calf ) ) )


    const Eigen::Matrix3d hipRotation   = Eigen::AngleAxisd( jointPositions( 0 ), Eigen::Vector3d::UnitX() ).toRotationMatrix();
    const Eigen::Matrix3d thighRotation = Eigen::AngleAxisd( jointPositions( 1 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();
    const Eigen::Matrix3d calfRotation  = Eigen::AngleAxisd( jointPositions( 2 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();


    const Eigen::Vector3d thigh( 0.0, 0.0, -geometry.thighLength );
    const Eigen::Vector3d calf( 0.0, 0.0, -geometry.calfLength );


    return geometry.hipPosition + hipRotation * ( geometry.thighOffset + thighRotation * ( thigh + calfRotation * calf ) );
}
```

On the Go2 at zero angles the FL foot is at $(0.1934, 0.142, -0.426)$ m.

## 3. Compute the foot Jacobian

<a id="computefootjacobian-pseudocode"></a>

[eq:leg-foot-jacobian](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#eq:leg-foot-jacobian) · [`swing_ik` · proposed inside per-leg inverse kinematics `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefootjacobian) · [`locomotion_reference::LegKinematics::computeFootJacobian()`](../src/swing_leg_controller/LegKinematics.cpp#L55) · Exact · analytic leg-model substep.


$$
J_{:,k} = \mathbf a_k \times (\mathbf p - \mathbf p_k)
$$

- Inputs: $(q_h, q_t, q_c)$ (rad); $\mathbf a_k$, joint $k$'s axis: $\hat{\mathbf x}$ for the hip, $R_x(q_h)\,\hat{\mathbf y}$ for the thigh and calf; $\mathbf p_k$ (m), joint $k$'s position.
- Outputs: $J$ (m/rad), 3×3, body frame.

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::computeFootJacobian -->

```cpp
Eigen::Matrix3d LegKinematics::computeFootJacobian( const Eigen::Vector3d & jointPositions ) const
{


    // pseudo-code:
    // column i = a_i x ( p_foot - p_i )        a revolute joint moves the foot along its axis crossed with the lever arm
    //   hip:   a = x,                      p_i = p_hip
    //   thigh: a = Rx( q_hip ) y,          p_i = p_hip + Rx( q_hip ) p_thigh
    //   calf:  a = Rx( q_hip ) y,          p_i = thigh joint + Rx( q_hip ) Ry( q_thigh ) ( 0, 0, -L_thigh )
    //          (a rotation about y keeps the y axis, so the calf axis is the thigh axis)


    const Eigen::Matrix3d hipRotation   = Eigen::AngleAxisd( jointPositions( 0 ), Eigen::Vector3d::UnitX() ).toRotationMatrix();
    const Eigen::Matrix3d thighRotation = Eigen::AngleAxisd( jointPositions( 1 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();


    const Eigen::Vector3d footPosition       = computeFootPosition( jointPositions );
    const Eigen::Vector3d thighJointPosition = geometry.hipPosition + hipRotation * geometry.thighOffset;
    const Eigen::Vector3d calfJointPosition  = thighJointPosition
                                             + hipRotation * thighRotation * Eigen::Vector3d( 0.0, 0.0, -geometry.thighLength );


    const Eigen::Vector3d hipAxis   = Eigen::Vector3d::UnitX();
    const Eigen::Vector3d thighAxis = hipRotation * Eigen::Vector3d::UnitY();


    Eigen::Matrix3d jacobian;
    jacobian.col( 0 ) = hipAxis.cross( footPosition - geometry.hipPosition );
    jacobian.col( 1 ) = thighAxis.cross( footPosition - thighJointPosition );
    jacobian.col( 2 ) = thighAxis.cross( footPosition - calfJointPosition );


    return jacobian;
}
```

A revolute joint moves the foot along its axis crossed with the lever arm; the test checks it against a finite difference.

## 4. Compute the bias acceleration

<a id="computefootbiasacceleration-pseudocode"></a>

[alg:locomotion-compute-foot-bias-acceleration](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#alg:locomotion-compute-foot-bias-acceleration) · [`swing_ik` · proposed analytic bias beside `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefootbiasacceleration) · [`locomotion_reference::LegKinematics::computeFootBiasAcceleration()`](../src/swing_leg_controller/LegKinematics.cpp#L93) · Exact · analytic kinematics substep.


**Analytical (continuous).**

$$
\dot J\dot{\mathbf q} = \frac{d^2}{dt^2}\,\mathbf p(\mathbf q + \dot{\mathbf q}\,t)\Big|_{t=0}
$$

**Discrete (as computed, central second difference).**

$$
\dot J\dot{\mathbf q} \approx \frac{\mathbf p(\mathbf q + \dot{\mathbf q}\,\delta) - 2\,\mathbf p(\mathbf q) + \mathbf p(\mathbf q - \dot{\mathbf q}\,\delta)}{\delta^2}
$$

- Inputs: $\mathbf q$ (rad); $\dot{\mathbf q}$ (rad/s); $\delta = 10^{-4}$ s (`BIAS_DIFFERENCE_STEP`).
- Outputs: $\dot J\dot{\mathbf q}$ (m/s²), body frame.

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::computeFootBiasAcceleration -->

```cpp
Eigen::Vector3d LegKinematics::computeFootBiasAcceleration( const Eigen::Vector3d & jointPositions,
                                                            const Eigen::Vector3d & jointVelocities ) const
{


    // pseudo-code:
    // Along q( t ) = q + qdot t (no joint acceleration), d^2 p / dt^2 = Jdot qdot, so with a small step dt
    // Jdot qdot = ( p( q + qdot dt ) - 2 p( q ) + p( q - qdot dt ) ) / dt^2


    const double dt = BIAS_DIFFERENCE_STEP;


    return ( computeFootPosition( jointPositions + jointVelocities * dt )
             - 2.0 * computeFootPosition( jointPositions )
             + computeFootPosition( jointPositions - jointVelocities * dt ) ) / ( dt * dt );
}
```

Along $\mathbf q + \dot{\mathbf q}\,t$ there is no joint acceleration, so the second derivative of the foot position is exactly $\dot J\dot{\mathbf q}$.

## 5. Solve the leg's inverse kinematics

$$
\Delta\mathbf q = J^\top\big(J J^\top + \lambda^2 I\big)^{-1}\big(\mathbf p^* - \mathbf p(\mathbf q)\big)
$$

- Inputs: $\mathbf p^*$ (m), target, body frame; the seed $\mathbf q$ (rad); $\lambda = 10^{-3}$ m.
- Outputs: $\mathbf q$ (rad), after at most 20 steps or once the error is below $10^{-6}$ m.

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::solveInverseKinematics -->

```cpp
Eigen::Vector3d LegKinematics::solveInverseKinematics( const Eigen::Vector3d & footPosition,
                                                       const Eigen::Vector3d & jointSeed ) const
{


    // pseudo-code:
    // q = seed
    // repeat: e = p_target - p( q ); stop when |e| < tolerance
    //         q = q + J^T ( J J^T + lambda^2 I )^-1 e          damped least squares Newton step
    //
    // robust alternative: ( J J^T + lambda^2 I ).ldlt().solve( e )


    Eigen::Vector3d jointPositions = jointSeed;
    for ( int iteration = 0; iteration < INVERSE_KINEMATICS_ITERATIONS; ++iteration )
    {
        const Eigen::Vector3d error = footPosition - computeFootPosition( jointPositions );
        if ( error.norm() < INVERSE_KINEMATICS_TOLERANCE )
        {
            break;
        }


        const Eigen::Matrix3d jacobian = computeFootJacobian( jointPositions );
        const Eigen::Matrix3d damping  = INVERSE_KINEMATICS_DAMPING * INVERSE_KINEMATICS_DAMPING * Eigen::Matrix3d::Identity();
        jointPositions += jacobian.transpose() * ( jacobian * jacobian.transpose() + damping ).inverse() * error;
    }


    return jointPositions;
}
```

Unlike block 3 of `RobotKinematics.md`, no joint limits are applied.

## 6. Build a swing leg's joint reference

<a id="buildjointreference-pseudocode"></a>

[alg:locomotion-build-joint-reference](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#alg:locomotion-build-joint-reference) · [`swing_ik` · proposed analytic reference beside `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildjointreference) · [`locomotion_reference::buildJointReference()`](../src/swing_leg_controller/LegKinematics.cpp#L147) · Exact · analytic kinematics substep.


$$
\mathbf r = R^\top(\mathbf p_r - \mathbf p_b)
$$

$$
\dot{\mathbf r} = R^\top(\mathbf v_r - \mathbf v_b) - \boldsymbol\omega \times \mathbf r
$$

$$
\dot{\mathbf q} = J^{-1}\dot{\mathbf r}
$$

$$
\ddot{\mathbf q} = J^{-1}\big(R^\top\mathbf a_r - \dot J\dot{\mathbf q}\big)
$$

- Inputs: the leg's kinematics; $\mathbf p_r$, $\mathbf v_r$, $\mathbf a_r$, the world foot reference; $\mathbf p_b$, $R$, $\mathbf v_b$ and $\boldsymbol\omega = R^\top\boldsymbol\omega_w$, the base state; the seed (rad).
- Outputs: $\mathbf q$ (rad, by block 5 from $\mathbf r$), $\dot{\mathbf q}$ (rad/s), $\ddot{\mathbf q}$ (rad/s²).

<!-- CODE src/swing_leg_controller/LegKinematics.cpp buildJointReference -->

```cpp
JointReference buildJointReference( const LegKinematics &   legKinematics,
                                    const FootReference &   footReference,
                                    const BaseState &       baseState,
                                    const Eigen::Vector3d & jointSeed )
{


    // pseudo-code:
    // R = base orientation,  w = R^T w_world                        base angular velocity in the body frame
    // r      = R^T ( p_ref - p_base )                               foot relative to the body, body frame
    // rdot   = R^T ( v_ref - v_base ) - w x r                       its rate of change as seen from the body
    // rddot  = R^T a_ref                                            (the base's acceleration and rotation are left out;
    //                                                                the tracking law's feedback corrects them)
    // q      = inverse kinematics( r, seed )
    // qdot   = J( q )^-1 rdot
    // qddot  = J( q )^-1 ( rddot - Jdot qdot )
    //
    // robust alternative: J.partialPivLu().solve( ... )


    const Eigen::Matrix3d R               = baseState.q.toRotationMatrix();
    const Eigen::Vector3d angularVelocity = R.transpose() * baseState.w;


    const Eigen::Vector3d footPosition     = R.transpose() * ( footReference.position - baseState.p );
    const Eigen::Vector3d footVelocity     = R.transpose() * ( footReference.velocity - baseState.v ) - angularVelocity.cross( footPosition );
    const Eigen::Vector3d footAcceleration = R.transpose() * footReference.acceleration;


    JointReference jointReference;
    jointReference.positions = legKinematics.solveInverseKinematics( footPosition, jointSeed );


    const Eigen::Matrix3d jacobianInverse = legKinematics.computeFootJacobian( jointReference.positions ).inverse();
    jointReference.velocities    = jacobianInverse * footVelocity;
    jointReference.accelerations = jacobianInverse * ( footAcceleration
                                   - legKinematics.computeFootBiasAcceleration( jointReference.positions, jointReference.velocities ) );


    return jointReference;
}
```

The base's own acceleration and rotation are left out of $\ddot{\mathbf r}$; the tracking law's feedback corrects them.

## Sources

- K. M. Lynch, F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, chapters 5 and 6.
- S. R. Buss, "Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares Methods," University of California, San Diego, 2004.
- [swing_leg_controller.md](../docs/swing_leg_controller.md), the component document with the derivations and hand-checked examples.

## Notes

- Implemented and tested for the whole-body controller's swing task; the swing leg controller node uses `RobotKinematics` instead.
