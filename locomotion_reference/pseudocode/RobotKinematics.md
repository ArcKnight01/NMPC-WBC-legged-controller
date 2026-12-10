# RobotKinematics

[`RobotKinematics.hpp`](../include/locomotion_reference/swing_leg_controller/RobotKinematics.hpp)

![Locomotion Reference: Swing Trajectory Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.svg)

## 1. Load the robot model

$$
\mathcal R = \operatorname{buildModel}(\text{URDF})
$$

- Inputs: the URDF path; the 12 joint names, FL FR RL RR, each hip thigh calf; the 4 foot frame names; the inverse kinematics settings.
- Outputs: the fixed-base Pinocchio model and data, the configuration and velocity index of each joint, and the frame of each foot; `std::invalid_argument` when a joint or frame is not in the URDF.

<!-- CODE src/swing_leg_controller/RobotKinematics.cpp RobotKinematics::RobotKinematics -->

```cpp
RobotKinematics::RobotKinematics( const std::string &                         urdfPath,
                                  const std::array<std::string, NUM_JOINTS> & jointNames,
                                  const std::array<std::string, NUM_LEGS> &   footFrames,
                                  const InverseKinematicsSettings &           settings )
{


    // pseudo-code:
    // model = fixed-base model of the URDF
    // for each joint name i: q index_i, v index_i = its slots in Pinocchio's configuration and velocity vectors
    // for each foot: frame id = its frame in the model


    this->settings = settings;


    // fixed base: the URDF root link ( base ) is the model's world, so every position is in the base frame
    pinocchio::urdf::buildModel( urdfPath, model );
    data = pinocchio::Data( model );


    // Pinocchio orders the joints by the URDF tree, not by joint_names: map each name to its slot once
    for ( int i = 0; i < NUM_JOINTS; ++i )
    {
        if ( !model.existJointName( jointNames[ i ] ) )
        {
            throw std::invalid_argument( "Joint '" + jointNames[ i ] + "' is not in the URDF " + urdfPath );
        }
        const pinocchio::JointIndex jointId = model.getJointId( jointNames[ i ] );
        qIndices[ i ] = model.joints[ jointId ].idx_q();
        vIndices[ i ] = model.joints[ jointId ].idx_v();
    }


    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        if ( !model.existFrame( footFrames[ leg ] ) )
        {
            throw std::invalid_argument( "Foot frame '" + footFrames[ leg ] + "' is not in the URDF " + urdfPath );
        }
        footFrameIds[ leg ] = model.getFrameId( footFrames[ leg ] );
    }
}
```

A fixed-base model puts every position in the base frame, the URDF root link.

## 2. Compute a foot position

<a id="computefootposition-robotkinematics-pseudocode"></a>

[contract:locomotion-pinocchio-foot-position](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#contract:locomotion-pinocchio-foot-position) · [`swing_ik` · proposed Pinocchio forward model supporting `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefootposition-robotkinematics) · [`locomotion_reference::RobotKinematics::computeFootPosition()`](../src/swing_leg_controller/RobotKinematics.cpp#L87) · Exact · first-party locomotion function.


$$
\mathbf p_i = \operatorname{FK}_i(\mathbf q)
$$

- Inputs: $i$, leg index; $\mathbf q$ (rad), the 12 joint angles in the `joint_names` order.
- Outputs: $\mathbf p_i$ (m), base frame.

<!-- CODE src/swing_leg_controller/RobotKinematics.cpp RobotKinematics::computeFootPosition -->

```cpp
Eigen::Vector3d RobotKinematics::computeFootPosition( int leg, const JointVector & jointPositions ) const
{


    // pseudo-code:
    // p_foot = translation of the foot frame placement FK( q ), base frame


    const Eigen::VectorXd q = convertJointVectorToPinocchioConfiguration( jointPositions );


    pinocchio::forwardKinematics( model, data, q );


    return pinocchio::updateFramePlacement( model, data, footFrameIds[ leg ] ).translation();
}
```

Pinocchio's `forwardKinematics` and `updateFramePlacement`, read at the foot frame.

## 3. Solve a leg's inverse kinematics

<a id="solveinversekinematics-pseudocode"></a>

[alg:locomotion-solve-inverse-kinematics](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#alg:locomotion-solve-inverse-kinematics) · [`swing_ik` / `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-solveinversekinematics) · [`locomotion_reference::RobotKinematics::solveInverseKinematics()`](../src/swing_leg_controller/RobotKinematics.cpp#L107) · Exact · Pinocchio model variant.


$$
\mathbf e = \mathbf p^* - \operatorname{FK}_i(\mathbf q)
$$

$$
\Delta\mathbf q_{i} = J^\top\big(J J^\top + \lambda^2 I\big)^{-1}\mathbf e
$$

- Inputs: $i$, leg index; $\mathbf p^*$ (m), target foot position, base frame; the seed $\mathbf q$ (rad, all 12); optionally the residual output; $J$ (m/rad), the leg's three columns of the foot frame Jacobian; $\lambda$ (m), damping.
- Outputs: $\mathbf q_i$ (rad), the leg's hip, thigh and calf angles, clamped to the URDF limits; the residual $\|\mathbf e\|$ (m) when asked.

<!-- CODE src/swing_leg_controller/RobotKinematics.cpp RobotKinematics::solveInverseKinematics -->

```cpp
Eigen::Vector3d RobotKinematics::solveInverseKinematics( int                     leg,
                                                         const Eigen::Vector3d & footPosition,
                                                         const JointVector &     seed,
                                                         double *                residual ) const
{


    // pseudo-code:
    // q = seed
    // repeat up to maximumIterations:
    //     e  = p_target - FK( q )                           foot position error, base frame
    //     stop if |e| < tolerance
    //     J  = d FK / d q_leg                               3 x 3, the leg's columns of the foot frame Jacobian
    //     q_leg += J^T ( J J^T + lambda^2 I )^-1 e         damped least squares step
    //     clamp q_leg to the URDF joint limits
    // residual = | p_target - FK( q ) |
    //
    // robust alternative: ( J J^T + lambda^2 I ).ldlt().solve( e )


    Eigen::VectorXd             q             = convertJointVectorToPinocchioConfiguration( seed );
    Eigen::MatrixXd             frameJacobian = Eigen::MatrixXd::Zero( 6, model.nv );
    const pinocchio::FrameIndex frameId       = footFrameIds[ leg ];


    for ( int iteration = 0; iteration < settings.maximumIterations; ++iteration )
    {
        pinocchio::forwardKinematics( model, data, q );
        const Eigen::Vector3d error = footPosition - pinocchio::updateFramePlacement( model, data, frameId ).translation();
        if ( error.norm() < settings.tolerance )
        {
            break;
        }

        // linear rows of the Jacobian in the base axes ( LOCAL_WORLD_ALIGNED ), only this leg's three columns
        frameJacobian.setZero();
        pinocchio::computeFrameJacobian( model, data, q, frameId, pinocchio::LOCAL_WORLD_ALIGNED, frameJacobian );
        Eigen::Matrix3d legJacobian;
        for ( int joint = 0; joint < 3; ++joint )
        {
            legJacobian.col( joint ) = frameJacobian.block<3, 1>( 0, vIndices[ 3 * leg + joint ] );
        }

        const Eigen::Matrix3d damped = legJacobian * legJacobian.transpose() + settings.damping * settings.damping * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d step   = legJacobian.transpose() * damped.inverse() * error;    // was damped.ldlt().solve( error )

        for ( int joint = 0; joint < 3; ++joint )
        {
            const int index = qIndices[ 3 * leg + joint ];
            q[ index ] = std::clamp( q[ index ] + step[ joint ], model.lowerPositionLimit[ index ], model.upperPositionLimit[ index ] );
        }
    }


    if ( residual != nullptr )
    {
        pinocchio::forwardKinematics( model, data, q );
        *residual = ( footPosition - pinocchio::updateFramePlacement( model, data, frameId ).translation() ).norm();
    }


    return Eigen::Vector3d( q[ qIndices[ 3 * leg ] ], q[ qIndices[ 3 * leg + 1 ] ], q[ qIndices[ 3 * leg + 2 ] ] );
}
```

Seeding with the measured angles keeps the solution on the measured knee branch; the robust alternative to the inverse is in the pseudocode.

## 4. Convert joint angles to Pinocchio's configuration

<a id="convertjointvectortopinocchioconfiguration-pseudocode"></a>

[contract:locomotion-pinocchio-joint-order](../../../EECE555x_Project_Diagrams/equations_reference/02_robot_model/02_leg_kinematics_and_inverse_kinematics.md#contract:locomotion-pinocchio-joint-order) · [`swing_ik` · proposed model configuration before `ik`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-convertjointvectortopinocchioconfiguration) · [`locomotion_reference::RobotKinematics::convertJointVectorToPinocchioConfiguration()`](../src/swing_leg_controller/RobotKinematics.cpp#L65) · Exact · first-party locomotion function.


$$
\mathbf q^{\mathrm{pin}}_{\iota(k)} = q_k
$$

for $k = 1..12$.

- Inputs: $\mathbf q$ (rad), the 12 angles in the `joint_names` order; $\iota(k)$, joint $k$'s configuration index.
- Outputs: $\mathbf q^{\mathrm{pin}}$, size `model.nq`, neutral in every slot the 12 joints do not fill.

<!-- CODE src/swing_leg_controller/RobotKinematics.cpp RobotKinematics::convertJointVectorToPinocchioConfiguration -->

```cpp
Eigen::VectorXd RobotKinematics::convertJointVectorToPinocchioConfiguration( const JointVector & jointPositions ) const
{


    // pseudo-code:
    // q = neutral configuration
    // q[ q index_i ] = jointPositions[ i ] for each of the 12 joints


    Eigen::VectorXd q = pinocchio::neutral( model );
    for ( int i = 0; i < NUM_JOINTS; ++i )
    {
        q[ qIndices[ i ] ] = jointPositions[ i ];
    }


    return q;
}
```

The URDF's own joint order is not the `joint_names` order, so every conversion goes through the looked-up indices.

## Sources

- J. Carpentier et al., "The Pinocchio C++ Library," IEEE/SICE International Symposium on System Integration, 2019. doi:10.1109/SII.2019.8700380
- S. R. Buss, "Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares Methods," University of California, San Diego, 2004.
- K. M. Lynch, F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, chapters 5 and 6.
- [swing_leg_controller.md](../docs/swing_leg_controller.md), the component document with the derivations and hand-checked examples.

## Notes

- The installed Pinocchio is 4.1.0.
