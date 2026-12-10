# Design

Computes the swing foot trajectory and its timing, the whole-robot leg kinematics from the URDF (Pinocchio), the analytic kinematics of one leg, and the swing leg control laws.

See [swing_leg_controller.md](../../../docs/swing_leg_controller.md) for the diagram, the contracts and the hand-worked verification.

## File Structure

```text
swing_leg_controller/
├── design.md
├── SwingTrajectory.hpp      (src/swing_leg_controller/SwingTrajectory.cpp)
├── RobotKinematics.hpp      (src/swing_leg_controller/RobotKinematics.cpp)
├── LegKinematics.hpp        (src/swing_leg_controller/LegKinematics.cpp)
└── SwingLegController.hpp   (src/swing_leg_controller/SwingLegController.cpp)
```

## Topics

### Classes

- [`SwingTrajectory`](#swingtrajectory): Computes the desired foot position, velocity and acceleration during a swing.
- [`RobotKinematics`](#robotkinematics): Computes the foot positions and the leg inverse kinematics of the whole robot from its URDF.
- [`LegKinematics`](#legkinematics): Computes the analytic kinematics of one leg.
- [`SwingLegController`](#swinglegcontroller): Interface of a swing leg control law.
- [`PdSwingLegController`](#pdswinglegcontroller): The PD law with the reference acceleration fed forward.
- [`CustomSwingLegController`](#customswinglegcontroller): The project's own law; the PD law until it is replaced.

### Structures

- [`FootReference`](#footreference): Stores the desired foot motion at one instant.
- [`InverseKinematicsSettings`](#inversekinematicssettings): Stores the settings of the damped least squares inverse kinematics.
- [`LegGeometry`](#leggeometry): Stores the geometry of one leg.
- [`JointReference`](#jointreference): Stores the desired joint motion of one leg.
- [`JointState`](#jointstate): Stores the measured joint motion of one leg.
- [`SwingLegGains`](#swingleggains): Stores the feedback gains of a swing leg control law.

### Functions

- [`computeSwingDuration()`](#locomotion_referencecomputeswingduration): Computes how long the swing trajectory takes.
- [`computeSwingTime()`](#locomotion_referencecomputeswingtime): Computes the time since lift-off, held at the swing duration.
- [`buildJointReference()`](#locomotion_referencebuildjointreference): Builds a swing leg's joint reference from its foot reference.
- [`buildSwingLegController()`](#locomotion_referencebuildswinglegcontroller): Builds the swing leg controller named in the configuration.

### Constants and Aliases

- `NUM_JOINTS` (`constexpr int`): 12, three per leg (hip, thigh, calf).
- `JointVector` (`Eigen::Matrix<double, NUM_JOINTS, 1>`): Joint angles in the `joint_names` order (FL FR RL RR; hip thigh calf).

## Structures

### FootReference

Stores the desired foot motion at one instant of the swing, in the frame of the start and end positions.

**Declaration:** `struct FootReference`

**File:** [SwingTrajectory.hpp](SwingTrajectory.hpp)

#### Properties

- `position` (`Eigen::Vector3d`): Desired foot position, m.
- `velocity` (`Eigen::Vector3d`): Desired foot velocity, m/s.
- `acceleration` (`Eigen::Vector3d`): Desired foot acceleration, m/s²; zero by default.

### InverseKinematicsSettings

Stores the settings of the damped least squares inverse kinematics.

**Declaration:** `struct InverseKinematicsSettings`

**File:** [RobotKinematics.hpp](RobotKinematics.hpp)

#### Properties

- `maximumIterations` (`int`): Newton iterations per solve. Default 20.
- `tolerance` (`double`): Stop when the foot is this close to the target, m. Default $10^{-5}$.
- `damping` (`double`): $\lambda$, m. Default $10^{-3}$; keeps steps bounded near singularities.

### LegGeometry

Stores the geometry of one leg: a hip (abduction) joint about x, then a thigh joint and a calf joint about y. Body frame, m.

**Declaration:** `struct LegGeometry`

**File:** [LegKinematics.hpp](LegKinematics.hpp)

#### Properties

- `hipPosition` (`Eigen::Vector3d`): $\mathbf p_{hip}$, the hip joint in the body frame, m.
- `thighOffset` (`Eigen::Vector3d`): $\mathbf p_{thigh}$, the thigh joint from the hip joint in the hip frame, m.
- `thighLength` (`double`): $L_{thigh}$, thigh joint to calf joint, m.
- `calfLength` (`double`): $L_{calf}$, calf joint to foot, m.

### JointReference

Stores the desired joint motion of one leg, joints in the order hip, thigh, calf.

**Declaration:** `struct JointReference`

**File:** [LegKinematics.hpp](LegKinematics.hpp)

#### Properties

- `positions` (`Eigen::Vector3d`): Desired joint angles, rad.
- `velocities` (`Eigen::Vector3d`): Desired joint velocities, rad/s.
- `accelerations` (`Eigen::Vector3d`): Desired joint accelerations, rad/s², the feedforward of the tracking law.

### JointState

Stores the measured joint motion of one leg, joints in the order hip, thigh, calf.

**Declaration:** `struct JointState`

**File:** [LegKinematics.hpp](LegKinematics.hpp)

#### Properties

- `positions` (`Eigen::Vector3d`): Measured joint angles, rad.
- `velocities` (`Eigen::Vector3d`): Measured joint velocities, rad/s.

### SwingLegGains

Stores the feedback gains of a swing leg control law.

**Declaration:** `struct SwingLegGains`

**File:** [SwingLegController.hpp](SwingLegController.hpp)

#### Properties

- `kp` (`double`): Position gain, 1/s².
- `kd` (`double`): Velocity gain, 1/s.

## Classes

### SwingTrajectory

Computes the desired foot motion of a swing: a smooth blend along the straight line from lift-off to touchdown plus a vertical bump.

**Declaration:** `class SwingTrajectory`

**Files:** [SwingTrajectory.hpp](SwingTrajectory.hpp), [SwingTrajectory.cpp](../../../src/swing_leg_controller/SwingTrajectory.cpp)

#### Constructors

- `SwingTrajectory(double swingHeight)`: Stores the apex height $h$ above the straight line, m.

#### Public Methods

- [`computeFootReference(const Eigen::Vector3d & startPosition, const Eigen::Vector3d & endPosition, double swingTime, double swingDuration) const`](#swingtrajectorycomputefootreference-stored-height) → `FootReference`: Computes the desired foot motion with the stored apex height.
- [`computeFootReference(const Eigen::Vector3d & startPosition, const Eigen::Vector3d & endPosition, double swingTime, double swingDuration, double swingHeight) const`](#swingtrajectorycomputefootreference-given-height) → `FootReference`: Computes the desired foot motion with a given apex height.

#### Private Properties

- `swingHeight` (`double`): $h$, m.

### RobotKinematics

Computes the leg kinematics of the whole robot from its URDF with Pinocchio. Fixed-base model: every position is in the base frame (the URDF root link).

**Declaration:** `class RobotKinematics`

**Files:** [RobotKinematics.hpp](RobotKinematics.hpp), [RobotKinematics.cpp](../../../src/swing_leg_controller/RobotKinematics.cpp)

#### Constructors

- [`RobotKinematics(const std::string & urdfPath, const std::array<std::string, NUM_JOINTS> & jointNames, const std::array<std::string, NUM_LEGS> & footFrames, const InverseKinematicsSettings & settings)`](#robotkinematicsrobotkinematics): Loads the URDF and looks up the joints and foot frames.

#### Public Methods

- [`computeFootPosition(int leg, const JointVector & jointPositions) const`](#robotkinematicscomputefootposition) → `Eigen::Vector3d`: Computes the base-frame position of one foot.
- [`solveInverseKinematics(int leg, const Eigen::Vector3d & footPosition, const JointVector & seed, double * residual = nullptr) const`](#robotkinematicssolveinversekinematics) → `Eigen::Vector3d`: Solves for one leg's joint angles that put its foot at a position.

#### Private Properties

- `model` (`pinocchio::Model`): Fixed-base model of the URDF.
- `data` (`mutable pinocchio::Data`): Scratch for the algorithms.
- `settings` (`InverseKinematicsSettings`): Inverse kinematics settings.
- `qIndices` (`std::array<int, NUM_JOINTS>`): Index of each joint in Pinocchio's configuration vector.
- `vIndices` (`std::array<int, NUM_JOINTS>`): Index of each joint in Pinocchio's velocity vector (Jacobian column).
- `footFrameIds` (`std::array<pinocchio::FrameIndex, NUM_LEGS>`): Frame of each foot.

#### Private Methods

- [`convertJointVectorToPinocchioConfiguration(const JointVector & jointPositions) const`](#robotkinematicsconvertjointvectortopinocchioconfiguration) → `Eigen::VectorXd`: Converts 12 joint angles into Pinocchio's configuration vector.

### LegKinematics

Computes the kinematics of one leg relative to the body in closed form: forward kinematics, its Jacobian, the bias acceleration and numerical inverse kinematics.

**Declaration:** `class LegKinematics`

**Files:** [LegKinematics.hpp](LegKinematics.hpp), [LegKinematics.cpp](../../../src/swing_leg_controller/LegKinematics.cpp)

#### Constructors

- `LegKinematics(const LegGeometry & geometry)`: Stores the leg's geometry.

#### Public Methods

- [`computeFootPosition(const Eigen::Vector3d & jointPositions) const`](#legkinematicscomputefootposition) → `Eigen::Vector3d`: Computes the foot position from the joint angles.
- [`computeFootJacobian(const Eigen::Vector3d & jointPositions) const`](#legkinematicscomputefootjacobian) → `Eigen::Matrix3d`: Computes the foot Jacobian.
- [`computeFootBiasAcceleration(const Eigen::Vector3d & jointPositions, const Eigen::Vector3d & jointVelocities) const`](#legkinematicscomputefootbiasacceleration) → `Eigen::Vector3d`: Computes $\dot J \dot{\mathbf q}$.
- [`solveInverseKinematics(const Eigen::Vector3d & footPosition, const Eigen::Vector3d & jointSeed) const`](#legkinematicssolveinversekinematics) → `Eigen::Vector3d`: Solves for the joint angles that put the foot at a position.

#### Private Properties

- `geometry` (`LegGeometry`): Hip position, thigh offset and link lengths.

### SwingLegController

Interface of a swing leg control law: the joint accelerations that drive a swing leg's joints onto their reference. The whole-body controller turns them into torques through its swing leg task.

**Declaration:** `class SwingLegController`

**Files:** [SwingLegController.hpp](SwingLegController.hpp)

#### Destructor

- `virtual ~SwingLegController() = default`: Lets a derived controller be destroyed through the base pointer.

#### Public Methods

- `virtual computeJointAcceleration(const JointReference & desired, const JointState & measured) const = 0` → `Eigen::Vector3d`: Computes the commanded hip, thigh and calf accelerations, rad/s².

### PdSwingLegController

The PD law on the joint errors, with the reference acceleration fed forward.

**Declaration:** `class PdSwingLegController : public SwingLegController`

**Files:** [SwingLegController.hpp](SwingLegController.hpp), [SwingLegController.cpp](../../../src/swing_leg_controller/SwingLegController.cpp)

**Inherits from:** [`SwingLegController`](#swinglegcontroller)

#### Constructors

- `PdSwingLegController(const SwingLegGains & gains)`: Stores the gains.

#### Public Methods

- [`computeJointAcceleration(const JointReference & desired, const JointState & measured) const override`](#pdswinglegcontrollercomputejointacceleration) → `Eigen::Vector3d`: Computes the PD joint accelerations.

#### Private Properties

- `gains` (`SwingLegGains`): $k_p$ and $k_d$.

### CustomSwingLegController

The project's own swing leg law. It computes the PD law, so that selecting it changes nothing until `computeJointAcceleration` is replaced.

**Declaration:** `class CustomSwingLegController : public SwingLegController`

**Files:** [SwingLegController.hpp](SwingLegController.hpp), [SwingLegController.cpp](../../../src/swing_leg_controller/SwingLegController.cpp)

**Inherits from:** [`SwingLegController`](#swinglegcontroller)

#### Constructors

- `CustomSwingLegController(const SwingLegGains & gains)`: Stores the gains.

#### Public Methods

- [`computeJointAcceleration(const JointReference & desired, const JointState & measured) const override`](#customswinglegcontrollercomputejointacceleration) → `Eigen::Vector3d`: Computes the placeholder law.

#### Private Properties

- `gains` (`SwingLegGains`): $k_p$ and $k_d$.

## Functions

### SwingTrajectory::computeFootReference (stored height)

Computes the desired foot position, velocity and acceleration at one instant of the swing, with the apex height stored at construction.

**Files:** [SwingTrajectory.hpp](SwingTrajectory.hpp), [SwingTrajectory.cpp](../../../src/swing_leg_controller/SwingTrajectory.cpp)

**Declaration:**

```cpp
FootReference computeFootReference( const Eigen::Vector3d & startPosition,
                                    const Eigen::Vector3d & endPosition,
                                    double                  swingTime,
                                    double                  swingDuration ) const;
```

#### Parameters

- `startPosition` (`const Eigen::Vector3d &`): $\mathbf p_0$, foot position at lift-off, m; any frame, the same as `endPosition`.
- `endPosition` (`const Eigen::Vector3d &`): $\mathbf p_1$, foot position at touchdown, m.
- `swingTime` (`double`): $t$, time since lift-off, s.
- `swingDuration` (`double`): $T_{sw}$, time the whole swing takes, s.

#### Returns

- `FootReference`: The [given-height overload](#swingtrajectorycomputefootreference-given-height) evaluated with $h$ = `swingHeight`.

#### Mathematical Pseudocode

```text
return computeFootReference( p0, p1, swingTime, swingDuration, swingHeight )
```

### SwingTrajectory::computeFootReference (given height)

Computes the desired foot position, velocity and acceleration at one instant of the swing, with a given apex height instead of the stored one.

**Files:** [SwingTrajectory.hpp](SwingTrajectory.hpp), [SwingTrajectory.cpp](../../../src/swing_leg_controller/SwingTrajectory.cpp)

**Declaration:**

```cpp
FootReference computeFootReference( const Eigen::Vector3d & startPosition,
                                    const Eigen::Vector3d & endPosition,
                                    double                  swingTime,
                                    double                  swingDuration,
                                    double                  swingHeight ) const;
```

#### Parameters

- `startPosition` (`const Eigen::Vector3d &`): $\mathbf p_0$, foot position at lift-off, m; any frame, the same as `endPosition`.
- `endPosition` (`const Eigen::Vector3d &`): $\mathbf p_1$, foot position at touchdown, m.
- `swingTime` (`double`): $t$, time since lift-off, s.
- `swingDuration` (`double`): $T_{sw}$, time the whole swing takes, s.
- `swingHeight` (`double`): $h$, apex height above the straight line, m.

#### Returns

- `FootReference`: Desired position (m), velocity (m/s) and acceleration (m/s²), in the frame of the inputs.

#### Mathematical Formulation

**Progress**

$$
s = \frac{t}{T_{sw}}
$$

**Blend**

$$
b(s) = 3s^2 - 2s^3
$$

**Bump**

$$
\beta(s) = 16\,s^2(1 - s)^2
$$

**Position**

$$
\mathbf p(s) = \mathbf p_0 + (\mathbf p_1 - \mathbf p_0)\,b(s) + h\,\beta(s)\,\hat{\mathbf z}
$$

**Velocity**

$$
\dot{\mathbf p} = \frac{(\mathbf p_1 - \mathbf p_0)\,b'(s) + h\,\beta'(s)\,\hat{\mathbf z}}{T_{sw}}
$$

**Acceleration**

$$
\ddot{\mathbf p} = \frac{(\mathbf p_1 - \mathbf p_0)\,b''(s) + h\,\beta''(s)\,\hat{\mathbf z}}{T_{sw}^2}
$$

with $b' = 6s(1 - s)$, $b'' = 6 - 12s$, $\beta' = 32s(1 - s)(1 - 2s)$ and $\beta'' = 32\big((1 - 2s)^2 - 2s(1 - s)\big)$.

#### Mathematical Pseudocode

```text
s = swingTime / swingDuration
position     = p0 + ( p1 - p0 ) b( s ) + h bump( s ) z
velocity     = ( ( p1 - p0 ) b'( s ) + h bump'( s ) z ) / swingDuration
acceleration = ( ( p1 - p0 ) b''( s ) + h bump''( s ) z ) / swingDuration^2
return ( position, velocity, acceleration )
```

### RobotKinematics::RobotKinematics

Loads the URDF as a fixed-base model and looks up the configuration and velocity index of each joint and the frame of each foot.

**Files:** [RobotKinematics.hpp](RobotKinematics.hpp), [RobotKinematics.cpp](../../../src/swing_leg_controller/RobotKinematics.cpp)

**Declaration:**

```cpp
RobotKinematics( const std::string &                         urdfPath,
                 const std::array<std::string, NUM_JOINTS> & jointNames,
                 const std::array<std::string, NUM_LEGS> &   footFrames,
                 const InverseKinematicsSettings &           settings );
```

#### Parameters

- `urdfPath` (`const std::string &`): Path of the robot's URDF.
- `jointNames` (`const std::array<std::string, NUM_JOINTS> &`): The 12 joint names in the joint vector order.
- `footFrames` (`const std::array<std::string, NUM_LEGS> &`): The 4 foot frame names, FL FR RL RR.
- `settings` (`const InverseKinematicsSettings &`): Inverse kinematics settings.

#### Exceptions

- `std::invalid_argument`: A joint or frame is not in the URDF.

#### Algorithmic Pseudocode

```text
settings = settings
model    = fixed-base model of the URDF at urdfPath      // the root link ( base ) is the model's world
data     = Pinocchio data of model

for i = 0 .. 11
    if jointNames[ i ] is not a joint of model
        throw std::invalid_argument
    qIndices[ i ], vIndices[ i ] = slots of the joint in Pinocchio's configuration and velocity vectors

foreach leg
    if footFrames[ leg ] is not a frame of model
        throw std::invalid_argument
    footFrameIds[ leg ] = the frame's index
```

### RobotKinematics::computeFootPosition

Computes the position of one foot by forward kinematics.

**Files:** [RobotKinematics.hpp](RobotKinematics.hpp), [RobotKinematics.cpp](../../../src/swing_leg_controller/RobotKinematics.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeFootPosition( int leg, const JointVector & jointPositions ) const;
```

#### Parameters

- `leg` (`int`): Leg index, 0 FL, 1 FR, 2 RL, 3 RR.
- `jointPositions` (`const JointVector &`): All 12 joint angles, rad.

#### Returns

- `Eigen::Vector3d`: Foot position in the base frame, m.

#### Mathematical Pseudocode

```text
p_foot = translation of the foot frame placement FK( q ), base frame
```

### RobotKinematics::solveInverseKinematics

Solves for the hip, thigh and calf angles that put a foot at a position, by damped least squares Newton steps from the seed, clamped to the URDF joint limits.

**Files:** [RobotKinematics.hpp](RobotKinematics.hpp), [RobotKinematics.cpp](../../../src/swing_leg_controller/RobotKinematics.cpp)

**Declaration:**

```cpp
Eigen::Vector3d solveInverseKinematics( int                     leg,
                                        const Eigen::Vector3d & footPosition,
                                        const JointVector &     seed,
                                        double *                residual = nullptr ) const;
```

#### Parameters

- `leg` (`int`): Leg index, 0 FL, 1 FR, 2 RL, 3 RR.
- `footPosition` (`const Eigen::Vector3d &`): $\mathbf p^*$, desired foot position in the base frame, m.
- `seed` (`const JointVector &`): All 12 joint angles to start from, rad (the measured angles, so the solution stays on the same knee branch); only the leg's three change.
- `residual` (`double *`): If given, set to $\|\mathbf p^* - \operatorname{FK}(\mathbf q)\|$ of the solution, m.

#### Returns

- `Eigen::Vector3d`: The leg's hip, thigh and calf angles, rad.

#### Mathematical Formulation

**Foot error**

$$
\mathbf e = \mathbf p^* - \operatorname{FK}(\mathbf q)
$$

**Damped least squares step**

$$
\Delta\mathbf q_{leg} = J^\top\big(J J^\top + \lambda^2 I\big)^{-1}\mathbf e
$$

#### Algorithmic Pseudocode

```text
q = seed
repeat up to maximumIterations
    e = p_target - FK( q )
    if | e | < tolerance
        break
    J = leg's three columns of the foot frame Jacobian
    q_leg = clamp( q_leg + J^T ( J J^T + lambda^2 I )^-1 e, joint limits )
residual = | p_target - FK( q ) |
return q_leg
```

#### Notes

- The step uses `.inverse()`; the robust alternative, `( J J^T + lambda^2 I ).ldlt().solve( e )`, is in the definition's pseudocode.

### RobotKinematics::convertJointVectorToPinocchioConfiguration

Converts 12 joint angles in the `joint_names` order into Pinocchio's configuration vector, with the neutral configuration in every other slot.

**Files:** [RobotKinematics.hpp](RobotKinematics.hpp), [RobotKinematics.cpp](../../../src/swing_leg_controller/RobotKinematics.cpp)

**Declaration:**

```cpp
Eigen::VectorXd convertJointVectorToPinocchioConfiguration( const JointVector & jointPositions ) const;
```

#### Parameters

- `jointPositions` (`const JointVector &`): All 12 joint angles, rad, `joint_names` order.

#### Returns

- `Eigen::VectorXd`: Configuration vector, shape (`model.nq`).

#### Mathematical Pseudocode

```text
q = neutral configuration
q[ q index_i ] = jointPositions[ i ] for each of the 12 joints
```

### LegKinematics::computeFootPosition

Computes the foot position from the joint angles.

**Files:** [LegKinematics.hpp](LegKinematics.hpp), [LegKinematics.cpp](../../../src/swing_leg_controller/LegKinematics.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeFootPosition( const Eigen::Vector3d & jointPositions ) const;
```

#### Parameters

- `jointPositions` (`const Eigen::Vector3d &`): $(q_h, q_t, q_c)$, rad.

#### Returns

- `Eigen::Vector3d`: Foot position in the body frame, m.

#### Mathematical Formulation

**Forward kinematics**

$$
\mathbf p = \mathbf p_{hip} + R_x(q_h)\Big(\mathbf p_{thigh} + R_y(q_t)\big((0, 0, -L_{thigh}) + R_y(q_c)\,(0, 0, -L_{calf})\big)\Big)
$$

#### Mathematical Pseudocode

```text
p = p_hip + Rx( q_hip ) ( p_thigh + Ry( q_thigh ) ( ( 0, 0, -L_thigh ) + Ry( q_calf ) ( 0, 0, -L_calf ) ) )
```

### LegKinematics::computeFootJacobian

Computes the Jacobian of the foot position with respect to the joint angles.

**Files:** [LegKinematics.hpp](LegKinematics.hpp), [LegKinematics.cpp](../../../src/swing_leg_controller/LegKinematics.cpp)

**Declaration:**

```cpp
Eigen::Matrix3d computeFootJacobian( const Eigen::Vector3d & jointPositions ) const;
```

#### Parameters

- `jointPositions` (`const Eigen::Vector3d &`): $(q_h, q_t, q_c)$, rad.

#### Returns

- `Eigen::Matrix3d`: $J$, body frame, m/rad.

#### Mathematical Formulation

**Revolute column**

$$
J_{:,i} = \mathbf a_i \times (\mathbf p - \mathbf p_i)
$$

with $\mathbf a_{hip} = \hat{\mathbf x}$ and $\mathbf a_{thigh} = \mathbf a_{calf} = R_x(q_h)\,\hat{\mathbf y}$, and $\mathbf p_i$ the position of joint $i$.

#### Mathematical Pseudocode

```text
column i = a_i x ( p_foot - p_i )        a revolute joint moves the foot along its axis crossed with the lever arm
  hip:   a = x,                      p_i = p_hip
  thigh: a = Rx( q_hip ) y,          p_i = p_hip + Rx( q_hip ) p_thigh
  calf:  a = Rx( q_hip ) y,          p_i = thigh joint + Rx( q_hip ) Ry( q_thigh ) ( 0, 0, -L_thigh )
         (a rotation about y keeps the y axis, so the calf axis is the thigh axis)
```

### LegKinematics::computeFootBiasAcceleration

Computes the foot acceleration that the joint velocities cause on their own, by a central difference along $\mathbf q + \dot{\mathbf q}\,t$.

**Files:** [LegKinematics.hpp](LegKinematics.hpp), [LegKinematics.cpp](../../../src/swing_leg_controller/LegKinematics.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeFootBiasAcceleration( const Eigen::Vector3d & jointPositions,
                                             const Eigen::Vector3d & jointVelocities ) const;
```

#### Parameters

- `jointPositions` (`const Eigen::Vector3d &`): $(q_h, q_t, q_c)$, rad.
- `jointVelocities` (`const Eigen::Vector3d &`): $\dot{\mathbf q}$, rad/s.

#### Returns

- `Eigen::Vector3d`: $\dot J\dot{\mathbf q}$, body frame, m/s².

#### Mathematical Formulation

**Bias acceleration**

$$
\dot J\dot{\mathbf q} \approx \frac{\mathbf p(\mathbf q + \dot{\mathbf q}\,\delta) - 2\,\mathbf p(\mathbf q) + \mathbf p(\mathbf q - \dot{\mathbf q}\,\delta)}{\delta^2}
$$

#### Mathematical Pseudocode

```text
Along q( t ) = q + qdot t (no joint acceleration), d^2 p / dt^2 = Jdot qdot, so with a small step dt
Jdot qdot = ( p( q + qdot dt ) - 2 p( q ) + p( q - qdot dt ) ) / dt^2
```

### LegKinematics::solveInverseKinematics

Solves for the joint angles that put the foot at a position, by the same damped least squares step as [`RobotKinematics::solveInverseKinematics`](#robotkinematicssolveinversekinematics), with no joint limits.

**Files:** [LegKinematics.hpp](LegKinematics.hpp), [LegKinematics.cpp](../../../src/swing_leg_controller/LegKinematics.cpp)

**Declaration:**

```cpp
Eigen::Vector3d solveInverseKinematics( const Eigen::Vector3d & footPosition,
                                        const Eigen::Vector3d & jointSeed ) const;
```

#### Parameters

- `footPosition` (`const Eigen::Vector3d &`): $\mathbf p^*$, desired foot position in the body frame, m.
- `jointSeed` (`const Eigen::Vector3d &`): Starting angles, rad: the measured angles, so the solution stays on the same knee branch.

#### Returns

- `Eigen::Vector3d`: Hip, thigh and calf angles, rad.

#### Mathematical Formulation

**Damped least squares step**

$$
\Delta\mathbf q = J^\top\big(J J^\top + \lambda^2 I\big)^{-1}\big(\mathbf p^* - \mathbf p(\mathbf q)\big)
$$

#### Algorithmic Pseudocode

```text
q = jointSeed
repeat up to the iteration limit
    e = footPosition - computeFootPosition( q )
    if | e | < tolerance
        break
    J = computeFootJacobian( q )
    q = q + J^T ( J J^T + lambda^2 I )^-1 e
return q
```

### PdSwingLegController::computeJointAcceleration

Computes the commanded joint accelerations of one swing leg.

**Files:** [SwingLegController.hpp](SwingLegController.hpp), [SwingLegController.cpp](../../../src/swing_leg_controller/SwingLegController.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeJointAcceleration( const JointReference & desired,
                                          const JointState &     measured ) const override;
```

#### Parameters

- `desired` (`const JointReference &`): $\mathbf q_r$, $\dot{\mathbf q}_r$, $\ddot{\mathbf q}_r$.
- `measured` (`const JointState &`): $\mathbf q$, $\dot{\mathbf q}$.

#### Returns

- `Eigen::Vector3d`: $\ddot{\mathbf q}_{cmd}$, rad/s².

#### Mathematical Formulation

**PD law with feedforward**

$$
\ddot{\mathbf q}_{cmd} = \ddot{\mathbf q}_r + k_p(\mathbf q_r - \mathbf q) + k_d(\dot{\mathbf q}_r - \dot{\mathbf q})
$$

#### Mathematical Pseudocode

```text
qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )

// The reference acceleration carries the swing's motion; a spring (kp) and a damper (kd) correct the errors.
// Near the reference this is the Cartesian PD law with the same gains, since delta p = J delta q.
```

### CustomSwingLegController::computeJointAcceleration

Computes the commanded joint accelerations of one swing leg with the project's own law, which is the PD law until it is replaced.

**Files:** [SwingLegController.hpp](SwingLegController.hpp), [SwingLegController.cpp](../../../src/swing_leg_controller/SwingLegController.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeJointAcceleration( const JointReference & desired,
                                          const JointState &     measured ) const override;
```

#### Parameters

- `desired` (`const JointReference &`): $\mathbf q_r$, $\dot{\mathbf q}_r$, $\ddot{\mathbf q}_r$.
- `measured` (`const JointState &`): $\mathbf q$, $\dot{\mathbf q}$.

#### Returns

- `Eigen::Vector3d`: $\ddot{\mathbf q}_{cmd}$, rad/s².

#### Mathematical Formulation

**Placeholder law**

$$
\ddot{\mathbf q}_{cmd} = \ddot{\mathbf q}_r + k_p(\mathbf q_r - \mathbf q) + k_d(\dot{\mathbf q}_r - \dot{\mathbf q})
$$

#### Mathematical Pseudocode

```text
qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )

// Placeholder: the PD law, until the project's own law replaces it.
```

#### Assumptions and Limitations

- A separate implementation from `PdSwingLegController::computeJointAcceleration` that computes the same law today; it is the place for the project's own law.

### locomotion_reference::computeSwingDuration

Computes how long the swing trajectory takes: a fraction of the time from lift-off to the next touchdown, so the foot reaches the foothold early, and at least one control period.

**Files:** [SwingTrajectory.hpp](SwingTrajectory.hpp), [SwingTrajectory.cpp](../../../src/swing_leg_controller/SwingTrajectory.cpp)

**Declaration:**

```cpp
double computeSwingDuration( double liftOffTime,
                             double touchdownTime,
                             double swingTimeFraction,
                             double minimumDuration );
```

#### Parameters

- `liftOffTime` (`double`): $t_{lo}$, s of ROS time.
- `touchdownTime` (`double`): $t_{td}$, s of ROS time.
- `swingTimeFraction` (`double`): $\phi$, in $(0, 1]$.
- `minimumDuration` (`double`): $T_{min}$, s (the control period).

#### Returns

- `double`: $T_{sw}$, s.

#### Mathematical Formulation

**Swing duration**

$$
T_{sw} = \max\big((t_{td} - t_{lo})\,\phi,\ T_{min}\big)
$$

#### Mathematical Pseudocode

```text
T_swing = max( ( t_touchdown - t_liftoff ) * swingTimeFraction, minimumDuration )
```

### locomotion_reference::computeSwingTime

Computes the time since lift-off, held at the swing duration once the trajectory has ended.

**Files:** [SwingTrajectory.hpp](SwingTrajectory.hpp), [SwingTrajectory.cpp](../../../src/swing_leg_controller/SwingTrajectory.cpp)

**Declaration:**

```cpp
double computeSwingTime( double t,
                         double liftOffTime,
                         double swingDuration );
```

#### Parameters

- `t` (`double`): Current time $t$, s of ROS time.
- `liftOffTime` (`double`): $t_{lo}$, s of ROS time.
- `swingDuration` (`double`): $T_{sw}$, s.

#### Returns

- `double`: Swing time, s.

#### Mathematical Formulation

**Swing time**

$$
t_{sw} = \min(t - t_{lo},\ T_{sw})
$$

#### Mathematical Pseudocode

```text
t_swing = min( t - t_liftoff, T_swing )
```

### locomotion_reference::buildJointReference

Builds the joint reference of a swing leg from its world-frame foot reference: the foot relative to the body, then the joint angles by inverse kinematics, the joint velocities and the joint accelerations.

**Files:** [LegKinematics.hpp](LegKinematics.hpp), [LegKinematics.cpp](../../../src/swing_leg_controller/LegKinematics.cpp)

**Declaration:**

```cpp
JointReference buildJointReference( const LegKinematics &   legKinematics,
                                    const FootReference &   footReference,
                                    const BaseState &       baseState,
                                    const Eigen::Vector3d & jointSeed );
```

#### Parameters

- `legKinematics` (`const LegKinematics &`): The leg's kinematics.
- `footReference` (`const FootReference &`): $\mathbf p_r$, $\mathbf v_r$, $\mathbf a_r$, world frame.
- `baseState` (`const BaseState &`): $\mathbf p_b$, $R$, $\mathbf v_b$, $\boldsymbol\omega_w$, world frame.
- `jointSeed` (`const Eigen::Vector3d &`): Measured hip, thigh and calf angles, rad.

#### Returns

- `JointReference`: Desired joint angles (rad), velocities (rad/s) and accelerations (rad/s²).

#### Mathematical Formulation

**Relative position**

$$
\mathbf r = R^\top(\mathbf p_r - \mathbf p_b)
$$

**Relative velocity**

$$
\dot{\mathbf r} = R^\top(\mathbf v_r - \mathbf v_b) - \boldsymbol\omega \times \mathbf r
$$

**Relative acceleration**

$$
\ddot{\mathbf r} = R^\top\mathbf a_r
$$

**Joint velocity**

$$
\dot{\mathbf q} = J(\mathbf q)^{-1}\,\dot{\mathbf r}
$$

**Joint acceleration**

$$
\ddot{\mathbf q} = J(\mathbf q)^{-1}\big(\ddot{\mathbf r} - \dot J\dot{\mathbf q}\big)
$$

with $\boldsymbol\omega = R^\top\boldsymbol\omega_w$ and $\mathbf q$ from `solveInverseKinematics( r, jointSeed )`.

#### Mathematical Pseudocode

```text
R = base orientation,  w = R^T w_world                        base angular velocity in the body frame
r      = R^T ( p_ref - p_base )                               foot relative to the body, body frame
rdot   = R^T ( v_ref - v_base ) - w x r                       its rate of change as seen from the body
rddot  = R^T a_ref                                            (the base's acceleration and rotation are left out;
                                                               the tracking law's feedback corrects them)
q      = inverse kinematics( r, seed )
qdot   = J( q )^-1 rdot
qddot  = J( q )^-1 ( rddot - Jdot qdot )

robust alternative: J.partialPivLu().solve( ... )
```

#### Assumptions and Limitations

- The base's own acceleration and rotation are left out of $\ddot{\mathbf r}$; the tracking law's feedback corrects them.

### locomotion_reference::buildSwingLegController

Builds the swing leg controller named in the configuration.

**Files:** [SwingLegController.hpp](SwingLegController.hpp), [SwingLegController.cpp](../../../src/swing_leg_controller/SwingLegController.cpp)

**Declaration:**

```cpp
std::unique_ptr<SwingLegController> buildSwingLegController( const std::string &   name,
                                                             const SwingLegGains & gains );
```

#### Parameters

- `name` (`const std::string &`): `"custom"` for `CustomSwingLegController`; any other name gives `PdSwingLegController` (`"pd"`).
- `gains` (`const SwingLegGains &`): Position gain $k_p$ (1/s²) and velocity gain $k_d$ (1/s), passed to the controller.

#### Returns

- `std::unique_ptr<SwingLegController>`: `CustomSwingLegController` for `"custom"`, `PdSwingLegController` for any other name.

#### Algorithmic Pseudocode

```text
if name == "custom"
    return CustomSwingLegController( gains )

return PdSwingLegController( gains )
```

## Notes

- Compiled into the `swing_leg_controller_core` static library; used by [`SwingLegControllerNode`](../nodes/design.md#swinglegcontrollernode).
- The node uses `SwingTrajectory`, `RobotKinematics`, `computeSwingDuration` and `computeSwingTime`. `LegKinematics`, `buildJointReference` and the swing leg controllers are implemented and tested for the whole-body controller but not called by the node.
