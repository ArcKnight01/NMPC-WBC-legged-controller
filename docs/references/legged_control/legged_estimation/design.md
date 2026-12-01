# Design

Estimates the floating-base rigid-body state of a quadruped from IMU, joint encoders and contact flags (linear Kalman filter), or reads it from a ground-truth topic, and publishes it as odometry.

## File Structure

```text
legged_estimation/
├── design.md
├── CMakeLists.txt
├── package.xml
├── include/legged_estimation/
│   ├── StateEstimateBase.h
│   ├── LinearKalmanFilter.h
│   └── FromTopiceEstimate.h
└── src/
    ├── StateEstimateBase.cpp
    ├── LinearKalmanFilter.cpp
    └── FromTopicEstimate.cpp
```

Dependencies ([CMakeLists.txt](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/CMakeLists.txt)): `roscpp`, `ocs2_legged_robot` (centroidal model, `PinocchioEndEffectorKinematics`, rotation transforms), `legged_common`, `realtime_tools`, `tf2_ros`, pinocchio.

## Topics

### Classes

- [`StateEstimateBase`](#stateestimatebase): Holds the rigid-body state, sensor inputs and odometry publishers shared by all estimators.
- [`KalmanFilterEstimate`](#kalmanfilterestimate): Estimates base position and velocity with a linear Kalman filter over base and foot positions.
- [`FromTopicStateEstimate`](#fromtopicstateestimate): Reads the base state from `/ground_truth/state` (the "cheater" estimator; simulation only).

### Functions

- [`square()`](#square): Returns the square of a value.
- [`quatToZyx()`](#quattozyx): Converts a quaternion to ZYX Euler angles.

### Namespaces

- `legged`: All symbols of this package.

## RBD State Layout

`rbdState_` $\in \mathbb{R}^{2 n_q} = \mathbb{R}^{36}$ ($n_q$ = `info_.generalizedCoordinatesNum` = 18), returned by every `update()` and consumed by `legged::LeggedController` and the WBC:

| Indices | Content | Frame |
|---|---|---|
| 0–2 | ZYX Euler angles (yaw, pitch, roll) | world |
| 3–5 | Base position | world (`odom`) |
| 6–17 | Joint positions | joint |
| 18–20 | Base angular velocity | world |
| 21–23 | Base linear velocity | world |
| 24–35 | Joint velocities | joint |

## Classes

### StateEstimateBase

Holds the rigid-body state, sensor inputs and odometry publishers shared by all estimators.

**Declaration:** `class StateEstimateBase`

**Files:** [StateEstimateBase.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/include/legged_estimation/StateEstimateBase.h), [StateEstimateBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/StateEstimateBase.cpp)

#### Constructors

- `StateEstimateBase(PinocchioInterface pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics)`: Stores the model, clones the foot kinematics, zeroes `rbdState_` and advertises `odom` (`nav_msgs/Odometry`) and `pose` (`geometry_msgs/PoseWithCovarianceStamped`), queue 10.

#### Public Methods

- `updateJointStates(const vector_t& jointPos, const vector_t& jointVel)` → `void` (`virtual`): Writes joint positions to `rbdState_[6:18]` and velocities to `rbdState_[24:36]`.
- `updateContact(contact_flag_t contactFlag)` → `void` (`virtual`): Stores the measured contact flags.
- [`updateImu(const Eigen::Quaternion<scalar_t>& quat, const vector3_t& angularVelLocal, const vector3_t& linearAccelLocal, const matrix3_t& orientationCovariance, const matrix3_t& angularVelCovariance, const matrix3_t& linearAccelCovariance)`](#stateestimatebaseupdateimu) → `void` (`virtual`): Stores the IMU sample and writes orientation and global angular velocity.
- `update(const ros::Time& time, const ros::Duration& period)` → `vector_t` (`virtual`, pure): Runs the estimator and returns `rbdState_`.
- `getMode()` → `size_t`: Returns `stanceLeg2ModeNumber(contactFlag_)`, the OCS2 mode of the measured contacts.

#### Protected Methods

- `updateAngular(const vector3_t& zyx, const vector_t& angularVel)` → `void`: Writes `rbdState_[0:3]` and `rbdState_[18:21]`.
- `updateLinear(const vector_t& pos, const vector_t& linearVel)` → `void`: Writes `rbdState_[3:6]` and `rbdState_[21:24]`.
- [`publishMsgs(const nav_msgs::Odometry& odom)`](#stateestimatebasepublishmsgs) → `void`: Publishes odometry and pose at most at 200 Hz.

#### Protected Properties

- `pinocchioInterface_` (`PinocchioInterface`): Robot model used for foot kinematics.
- `info_` (`CentroidalModelInfo`): Model dimensions and contact count.
- `eeKinematics_` (`std::unique_ptr<PinocchioEndEffectorKinematics>`): Foot position and velocity evaluator.
- `zyxOffset_` (`vector3_t`): Yaw-pitch-roll offset subtracted from the IMU orientation; initialised to zero and never set.
- `rbdState_` (`vector_t`): Estimated rigid-body state ([layout](#rbd-state-layout)).
- `contactFlag_` (`contact_flag_t`): Measured contact flags (from `ContactSensorHandle::isContact()`).
- `quat_` (`Eigen::Quaternion<scalar_t>`): IMU orientation.
- `angularVelLocal_`, `linearAccelLocal_` (`vector3_t`): IMU angular rate and specific force, IMU/base frame.
- `orientationCovariance_`, `angularVelCovariance_`, `linearAccelCovariance_` (`matrix3_t`): IMU covariances.
- `odomPub_` (`std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::Odometry>>`): `odom` publisher.
- `posePub_` (`std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::PoseWithCovarianceStamped>>`): `pose` publisher.
- `lastPub_` (`ros::Time`): Stamp of the last publication.

### KalmanFilterEstimate

Estimates base position and velocity with a linear Kalman filter whose state holds the base and the four foot positions; orientation is taken directly from the IMU.

**Declaration:** `class KalmanFilterEstimate : public StateEstimateBase`

**Files:** [LinearKalmanFilter.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/include/legged_estimation/LinearKalmanFilter.h), [LinearKalmanFilter.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/LinearKalmanFilter.cpp)

#### Constructors

- [`KalmanFilterEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics)`](#kalmanfilterestimatekalmanfilterestimate): Builds the constant filter matrices and subscribes to `/tracking_camera/odom/sample`.

#### Public Methods

- [`update(const ros::Time& time, const ros::Duration& period)`](#kalmanfilterestimateupdate) → `vector_t` (`override`): Runs one predict/update step and returns `rbdState_`.
- [`loadSettings(const std::string& taskFile, bool verbose)`](#kalmanfilterestimateloadsettings) → `void`: Loads the noise parameters.

#### Protected Methods

- [`updateFromTopic()`](#kalmanfilterestimateupdatefromtopic) → `void`: Resets base and foot positions from an external pose.
- `callback(const nav_msgs::Odometry::ConstPtr& msg)` → `void`: Buffers the external odometry and sets `topicUpdated_`.
- [`getOdomMsg()`](#kalmanfilterestimategetodommsg) → `nav_msgs::Odometry`: Packs the estimate into an odometry message.

#### Protected Properties

- `feetHeights_` (`vector_t`): Observed foot heights, $\mathbb{R}^4$; zero until set by `updateFromTopic()`.
- `footRadius_` (`scalar_t`, default 0.02): Foot sphere radius, m.
- `imuProcessNoisePosition_` (`scalar_t`, 0.02), `imuProcessNoiseVelocity_` (`scalar_t`, 0.02), `footProcessNoisePosition_` (`scalar_t`, 0.002): Process-noise scales.
- `footSensorNoisePosition_` (`scalar_t`, 0.005), `footSensorNoiseVelocity_` (`scalar_t`, 0.1), `footHeightSensorNoise_` (`scalar_t`, 0.01): Measurement-noise scales.

#### Private Properties

- `numContacts_`, `dimContacts_`, `numState_`, `numObserve_` (`size_t`): 4, 12, 18 and 28.
- `a_`, `b_`, `c_`, `q_`, `p_`, `r_` (`matrix_t`): Transition, input, observation, base process noise, covariance and base measurement noise.
- `xHat_` (`vector_t`): Filter state $\hat{\mathbf{x}} \in \mathbb{R}^{18}$.
- `ps_`, `vs_` (`vector_t`): Kinematic base-minus-foot position and base velocity observations, $\mathbb{R}^{12}$ each.
- `sub_` (`ros::Subscriber`), `buffer_` (`realtime_tools::RealtimeBuffer<nav_msgs::Odometry>`): External odometry input.
- `tfBuffer_` (`tf2_ros::Buffer`), `tfListener_` (`tf2_ros::TransformListener`): TF lookup for the external sensor frame.
- `world2odom_` (`tf2::Transform`): Alignment of the external world frame to `odom`.
- `frameOdom_`, `frameGuess_` (`std::string`): Declared, unused.
- `topicUpdated_` (`bool`): Whether a new external message is waiting.

### FromTopicStateEstimate

Reads the base state from a ground-truth odometry topic; the IMU input is ignored.

**Declaration:** `class FromTopicStateEstimate : public StateEstimateBase`

**Files:** [FromTopiceEstimate.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/include/legged_estimation/FromTopiceEstimate.h), [FromTopicEstimate.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/FromTopicEstimate.cpp)

#### Constructors

- `FromTopicStateEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics)`: Subscribes to `/ground_truth/state` (`nav_msgs/Odometry`, queue 10).

#### Public Methods

- `updateImu(...)` → `void` (`override`): Does nothing (same parameters as [`StateEstimateBase::updateImu`](#stateestimatebaseupdateimu)).
- [`update(const ros::Time& time, const ros::Duration& period)`](#fromtopicstateestimateupdate) → `vector_t` (`override`): Copies the latest ground-truth odometry into `rbdState_`.

#### Private Methods

- `callback(const nav_msgs::Odometry::ConstPtr& msg)` → `void`: Writes the message to `buffer_` from the non-real-time thread.

#### Private Properties

- `sub_` (`ros::Subscriber`): Ground-truth subscriber.
- `buffer_` (`realtime_tools::RealtimeBuffer<nav_msgs::Odometry>`): Latest ground-truth message.

## Functions

### square

Returns the square of a value.

**File:** [StateEstimateBase.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/include/legged_estimation/StateEstimateBase.h)

**Declaration:**

```cpp
template <typename T>
T square(T a);
```

### quatToZyx

Converts a unit quaternion to ZYX Euler angles (yaw, pitch, roll).

**File:** [StateEstimateBase.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/include/legged_estimation/StateEstimateBase.h)

**Declaration:**

```cpp
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 1> quatToZyx(const Eigen::Quaternion<SCALAR_T>& q);
```

#### Parameters

- `q` (`const Eigen::Quaternion<SCALAR_T>&`): Orientation $(w, x, y, z)$, assumed unit.

#### Returns

- `Eigen::Matrix<SCALAR_T, 3, 1>`: $[\psi, \theta, \phi]$ in rad.

#### Mathematical Formulation

**Yaw**

$$
\psi = \operatorname{atan2}\!\left(2(xy + wz),\ w^2 + x^2 - y^2 - z^2\right)
$$

**Pitch**, clamped from above

$$
\theta = \arcsin\!\left(\min\!\left(-2(xz - wy),\ 0.99999\right)\right)
$$

**Roll**

$$
\phi = \operatorname{atan2}\!\left(2(yz + wx),\ w^2 - x^2 - y^2 + z^2\right)
$$

#### Assumptions and Limitations

- Only the upper bound of the `asin` argument is clamped; an argument below $-1$ from rounding yields NaN.

### StateEstimateBase::updateImu

Stores the IMU sample and writes orientation and global angular velocity into `rbdState_`.

**File:** [StateEstimateBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/StateEstimateBase.cpp)

**Declaration:**

```cpp
virtual void updateImu(const Eigen::Quaternion<scalar_t>& quat, const vector3_t& angularVelLocal, const vector3_t& linearAccelLocal,
                       const matrix3_t& orientationCovariance, const matrix3_t& angularVelCovariance,
                       const matrix3_t& linearAccelCovariance);
```

#### Parameters

- `quat` (`const Eigen::Quaternion<scalar_t>&`): IMU orientation, world from IMU.
- `angularVelLocal` (`const vector3_t&`): Angular rate in the IMU frame, rad/s.
- `linearAccelLocal` (`const vector3_t&`): Specific force in the IMU frame, m/s².
- `orientationCovariance`, `angularVelCovariance`, `linearAccelCovariance` (`const matrix3_t&`): IMU covariances.

#### Mathematical Formulation

**Orientation**

$$
\boldsymbol{\theta}_{zyx} = \mathrm{quatToZyx}(\mathbf{q}) - \boldsymbol{\theta}_{\mathrm{off}}
$$

**Global angular velocity** via ZYX Euler-angle rates

$$
\boldsymbol{\omega}_W = \mathbf{E}_W(\boldsymbol{\theta}_{zyx})\,\mathbf{E}_B(\mathrm{quatToZyx}(\mathbf{q}))^{-1}\,\boldsymbol{\omega}_B
$$

- $\mathbf{E}_B^{-1}\boldsymbol{\omega}_B$: `getEulerAnglesZyxDerivativesFromLocalAngularVelocity`.
- $\mathbf{E}_W$: `getGlobalAngularVelocityFromEulerAnglesZyxDerivatives`.
- $\boldsymbol{\theta}_{\mathrm{off}}$: `zyxOffset_`.

#### Assumptions and Limitations

- The IMU frame is treated as the base frame (no IMU-to-base rotation).
- The two conversions use the offset-corrected and the uncorrected angles respectively; they agree only because `zyxOffset_` is always zero.

### StateEstimateBase::publishMsgs

Publishes the odometry and pose messages at most at 200 Hz.

**File:** [StateEstimateBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/StateEstimateBase.cpp)

**Declaration:**

```cpp
void publishMsgs(const nav_msgs::Odometry& odom);
```

#### Parameters

- `odom` (`const nav_msgs::Odometry&`): Message to publish; its `header.stamp` drives the throttle.

#### Algorithmic Pseudocode

```text
if lastPub_ + 1/200 s < odom.header.stamp
    lastPub_ = odom.header.stamp
    if odomPub_ trylock succeeds
        publish odom on "odom"
    if posePub_ trylock succeeds
        publish header + pose on "pose"
```

### KalmanFilterEstimate::KalmanFilterEstimate

Builds the constant filter matrices.

**File:** [LinearKalmanFilter.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/LinearKalmanFilter.cpp)

**Declaration:**

```cpp
KalmanFilterEstimate(PinocchioInterface pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics);
```

#### Parameters

- `pinocchioInterface` (`PinocchioInterface`): Robot model.
- `info` (`CentroidalModelInfo`): Model information; `numThreeDofContacts + numSixDofContacts` sets the foot count.
- `eeKinematics` (`const PinocchioEndEffectorKinematics&`): Foot kinematics, rebound to this object's Pinocchio interface.

#### Mathematical Formulation

**Filter state**, all in the `odom` frame

$$
\mathbf{x} = \begin{bmatrix} \mathbf{p}_b \\ \mathbf{v}_b \\ \mathbf{p}_1 \\ \vdots \\ \mathbf{p}_4 \end{bmatrix} \in \mathbb{R}^{18}
$$

**Observation**

$$
\mathbf{y} = \begin{bmatrix} \mathbf{p}_b - \mathbf{p}_i \ (i = 1..4) \\ \mathbf{v}_b \ (\times 4) \\ p_{i,z} \ (i = 1..4) \end{bmatrix} \in \mathbb{R}^{28}
$$

**Observation matrix**, block rows for foot $i$

$$
\mathbf{C} = \begin{bmatrix} [\mathbf{I}_3\ \mathbf{0}] & -\mathbf{I}_{12} \\ [\mathbf{0}\ \mathbf{I}_3] \ (\times 4) & \mathbf{0} \\ \mathbf{0} & \mathbf{e}_{z,i}^{\top} \end{bmatrix}
$$

- Initial covariance: $\mathbf{P}_0 = 100\,\mathbf{I}_{18}$; `q_`, `r_` start as identity.

### KalmanFilterEstimate::update

Runs one predict/update step of the linear Kalman filter and writes base position and velocity into `rbdState_`.

**File:** [LinearKalmanFilter.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/LinearKalmanFilter.cpp)

**Declaration:**

```cpp
vector_t update(const ros::Time& time, const ros::Duration& period) override;
```

#### Parameters

- `time` (`const ros::Time&`): Stamp of the published odometry.
- `period` (`const ros::Duration&`): Filter step $\Delta t$, s.

#### Returns

- `vector_t`: `rbdState_` ([layout](#rbd-state-layout)).

#### Mathematical Formulation

**Transition and input matrices** (constant-velocity base, stationary feet)

$$
\mathbf{A} = \begin{bmatrix} \mathbf{I}_3 & \Delta t\,\mathbf{I}_3 & \mathbf{0} \\ \mathbf{0} & \mathbf{I}_3 & \mathbf{0} \\ \mathbf{0} & \mathbf{0} & \mathbf{I}_{12} \end{bmatrix}
$$

$$
\mathbf{B} = \begin{bmatrix} \tfrac{1}{2}\Delta t^2\,\mathbf{I}_3 \\ \Delta t\,\mathbf{I}_3 \\ \mathbf{0} \end{bmatrix}
$$

**World acceleration input**

$$
\mathbf{a} = \mathbf{R}(\boldsymbol{\theta}_{zyx})\,\mathbf{a}_B + \mathbf{g}, \quad \mathbf{g} = [0, 0, -9.81]^{\top}
$$

**Process noise**, with swing inflation $s_i = 1$ if foot $i$ is in measured contact, else $100$

$$
\mathbf{Q} = \mathrm{diag}\!\left(\tfrac{\Delta t}{20}\sigma_{p}\mathbf{I}_3,\ \tfrac{9.81\Delta t}{20}\sigma_{v}\mathbf{I}_3,\ s_i\,\Delta t\,\sigma_{f}\mathbf{I}_3\right)
$$

**Measurement noise**

$$
\mathbf{R} = \mathrm{diag}\!\left(s_i\rho_{p}\mathbf{I}_3,\ s_i\rho_{v}\mathbf{I}_3,\ s_i\rho_{h}\right)
$$

- $\sigma_p, \sigma_v, \sigma_f$: `imuProcessNoisePosition_`, `imuProcessNoiseVelocity_`, `footProcessNoisePosition_`.
- $\rho_p, \rho_v, \rho_h$: `footSensorNoisePosition_`, `footSensorNoiseVelocity_`, `footHeightSensorNoise_`.
- $s_i$: `high_suspect_number` (100) for feet without contact.

**Kinematic observations**, from forward kinematics with the base at the origin, the measured orientation, zero base linear velocity and the measured angular velocity

$$
\mathbf{y}_{p,i} = -{}^{W}\mathbf{p}_{i/b} + r\,\mathbf{e}_z
$$

$$
\mathbf{y}_{v,i} = -{}^{W}\dot{\mathbf{p}}_{i/b}
$$

- ${}^{W}\mathbf{p}_{i/b}$, ${}^{W}\dot{\mathbf{p}}_{i/b}$: `eePos[i]`, `eeVel[i]`; $r$: `footRadius_`.
- $\mathbf{y}_{h,i}$: `feetHeights_[i]`.

**Prediction**

$$
\hat{\mathbf{x}}^{-} = \mathbf{A}\hat{\mathbf{x}} + \mathbf{B}\mathbf{a}
$$

$$
\mathbf{P}^{-} = \mathbf{A}\mathbf{P}\mathbf{A}^{\top} + \mathbf{Q}
$$

**Innovation covariance**

$$
\mathbf{S} = \mathbf{C}\mathbf{P}^{-}\mathbf{C}^{\top} + \mathbf{R}
$$

**Update**

$$
\hat{\mathbf{x}}^{+} = \hat{\mathbf{x}}^{-} + \mathbf{P}^{-}\mathbf{C}^{\top}\mathbf{S}^{-1}(\mathbf{y} - \mathbf{C}\hat{\mathbf{x}}^{-})
$$

$$
\mathbf{P}^{+} = \left(\mathbf{I} - \mathbf{P}^{-}\mathbf{C}^{\top}\mathbf{S}^{-1}\mathbf{C}\right)\mathbf{P}^{-}
$$

**Symmetrisation**

$$
\mathbf{P} \leftarrow \tfrac{1}{2}(\mathbf{P}^{+} + \mathbf{P}^{+\top})
$$

#### Mathematical Pseudocode

```text
dt = period
a_[0:3, 3:6] = dt * I3
b_[0:3, :] = 0.5 * dt^2 * I3;  b_[3:6, :] = dt * I3
q_[0:3, 0:3] = dt/20 * I3;  q_[3:6, 3:6] = dt*9.81/20 * I3;  q_[6:18, 6:18] = dt * I12

qPino = [0, 0, 0, rbdState_[0:3], rbdState_[6:18]]
vPino = [0, 0, 0, eulerZyxRates(qPino[3:6], rbdState_[18:21]), rbdState_[24:36]]
forwardKinematics(qPino, vPino); updateFramePlacements
eePos = eeKinematics_.getPosition();  eeVel = eeKinematics_.getVelocity()

q = blockdiag(q_[0:3]*imuProcessNoisePosition_, q_[3:6]*imuProcessNoiseVelocity_, q_[6:18]*footProcessNoisePosition_)
r = blockdiag(footSensorNoisePosition_*I12, footSensorNoiseVelocity_*I12, footHeightSensorNoise_*I4)
foreach foot i
    s = 1 if contactFlag_[i] else 100
    scale q foot block i, r position block i, r velocity block i, r height entry i by s
    ps_[3i:3i+3] = -eePos[i];  ps_[3i+2] += footRadius_
    vs_[3i:3i+3] = -eeVel[i]

accel = R(quatToZyx(quat_)) * linearAccelLocal_ + [0, 0, -9.81]
y = [ps_, vs_, feetHeights_]

xHat_ = a_ * xHat_ + b_ * accel
pm = a_ * p_ * a_^T + q
s = c_ * pm * c_^T + r
xHat_ = xHat_ + pm * c_^T * lu(s).solve(y - c_ * xHat_)
p_ = (I - pm * c_^T * lu(s).solve(c_)) * pm
p_ = (p_ + p_^T) / 2
```

#### Algorithmic Pseudocode

```text
build Q, R, kinematic observations and predicted state as above
run the Kalman update

if topicUpdated_                        // external pose arrived
    updateFromTopic()
    topicUpdated_ = false

updateLinear(xHat_[0:3], xHat_[3:6])
odom = getOdomMsg(); stamp = time; frame_id = "odom"; child_frame_id = "base"
publishMsgs(odom)
return rbdState_
```

#### Side Effects

- Updates `xHat_`, `p_`, `rbdState_`, and publishes `odom` and `pose`.

#### Assumptions and Limitations

- Orientation and angular velocity are not estimated; they come straight from the IMU via [`updateImu`](#stateestimatebaseupdateimu).
- Contact gating uses the measured `contactFlag_` (foot-force threshold on hardware, Gazebo contacts in simulation), not the MPC schedule; a foot without contact is down-weighted by 100, not removed.
- The velocity observation assumes stance feet do not slip and ignores that the foot sphere rolls.
- Flat ground: without an external pose, `feetHeights_` stays zero, so every stance foot is pulled to $z = 0$ (after the foot-radius offset).
- No IMU bias states; the accelerometer is assumed calibrated and aligned with the base.
- $\mathbf{S}$ is factorised twice with `lu()` per step.

#### Diagram

```mermaid
flowchart LR
    IMU[IMU quat, accel] --> P[Predict x, P]
    J[Joint q, qdot] --> FK[Foot kinematics at base origin]
    C[Measured contact flags] --> N[Scale Q, R by 1 or 100]
    FK --> Y[Observations y]
    P --> U[Kalman update]
    Y --> U
    N --> U
    U --> T{External pose?}
    T -->|Yes| R[updateFromTopic reset]
    T -->|No| O[rbdState_, odom]
    R --> O
```

### KalmanFilterEstimate::updateFromTopic

Resets base and foot positions in the filter from an external pose estimate.

**File:** [LinearKalmanFilter.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/LinearKalmanFilter.cpp)

**Declaration:**

```cpp
void updateFromTopic();
```

#### Mathematical Formulation

**Alignment** on the first message, ${}^{W}\mathbf{T}_{S}$ from the message and ${}^{O}\mathbf{T}_{S}$ from TF

$$
{}^{W}\mathbf{T}_{O} = {}^{W}\mathbf{T}_{S}\,({}^{O}\mathbf{T}_{S})^{-1}
$$

**Base pose in `odom`**, with ${}^{B}\mathbf{T}_{S}$ from TF

$$
{}^{O}\mathbf{T}_{B} = ({}^{W}\mathbf{T}_{O})^{-1}\,{}^{W}\mathbf{T}_{S}\,({}^{B}\mathbf{T}_{S})^{-1}
$$

- $W$: external world frame; $S$: `msg->child_frame_id`; $O$: `odom`; $B$: `base`.

#### Algorithmic Pseudocode

```text
msg = buffer_.readFromRT()
world2sensor = pose of msg

if world2odom_ rotation is identity        // treated as "first message"
    odom2sensor = lookupTransform("odom", msg.child_frame_id, msg.stamp)
    if lookup fails
        warn and return
    world2odom_ = world2sensor * inverse(odom2sensor)

base2sensor = lookupTransform("base", msg.child_frame_id, msg.stamp)
if lookup fails
    warn and return
odom2base = inverse(world2odom_) * world2sensor * inverse(base2sensor)
newPos = translation of odom2base

forwardKinematics with base at newPos, orientation rbdState_[0:3], joints rbdState_[6:18]
xHat_[0:3] = newPos
foreach foot i
    xHat_[6+3i : 9+3i] = foot position;  xHat_[6+3i+2] -= footRadius_
    if contactFlag_[i]
        feetHeights_[i] = xHat_[6+3i+2]

odom = getOdomMsg(); header = msg.header; child_frame_id = "base"
publishMsgs(odom)
```

#### Assumptions and Limitations

- Only the position of the external pose is used; its orientation and covariance are ignored, and `p_` is not changed by the reset.
- The "first message" test is an identity-rotation check, so an alignment that is exactly identity is recomputed on every message.
- `topicUpdated_` is a plain `bool` written by the subscriber callback and read in the real-time loop.

### KalmanFilterEstimate::getOdomMsg

Packs the estimate into an odometry message.

**File:** [LinearKalmanFilter.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/LinearKalmanFilter.cpp)

**Declaration:**

```cpp
nav_msgs::Odometry getOdomMsg();
```

#### Returns

- `nav_msgs::Odometry`: Position $\hat{\mathbf{p}}_b$ and IMU orientation; twist linear part in the base frame, angular part `angularVelLocal_`; pose covariance from `p_[0:3,0:3]` and `orientationCovariance_`; twist covariance from `p_[3:6,3:6]` and `angularVelCovariance_`. Header fields are left to the caller.

#### Mathematical Formulation

**Base-frame linear velocity**

$$
{}^{B}\mathbf{v}_b = \mathbf{R}(\boldsymbol{\theta}_{zyx})^{\top}\hat{\mathbf{v}}_b
$$

#### Assumptions and Limitations

- The linear-velocity covariance is copied in the world frame although the twist is in the base frame.
- `orientation.x` is assigned twice (harmless duplicate).

### KalmanFilterEstimate::loadSettings

Loads the filter noise parameters from the task file.

**File:** [LinearKalmanFilter.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/LinearKalmanFilter.cpp)

**Declaration:**

```cpp
void loadSettings(const std::string& taskFile, bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Path of the `.info` task file; keys under `kalmanFilter.`: `footRadius`, `imuProcessNoisePosition`, `imuProcessNoiseVelocity`, `footProcessNoisePosition`, `footSensorNoisePosition`, `footSensorNoiseVelocity`, `footHeightSensorNoise`.
- `verbose` (`bool`): Prints the values when `true`.

### FromTopicStateEstimate::update

Copies the latest ground-truth odometry into `rbdState_`.

**File:** [FromTopicEstimate.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_estimation/src/FromTopicEstimate.cpp)

**Declaration:**

```cpp
vector_t update(const ros::Time& time, const ros::Duration& period) override;
```

#### Parameters

- `time`, `period` (`const ros::Time&`, `const ros::Duration&`): Unused.

#### Returns

- `vector_t`: `rbdState_` ([layout](#rbd-state-layout)).

#### Algorithmic Pseudocode

```text
odom = buffer_.readFromRT()
updateAngular(quatToZyx(odom orientation), odom.twist.angular)
updateLinear(odom.position, odom.twist.linear)
publishMsgs(odom)
return rbdState_
```

#### Assumptions and Limitations

- The twist is used as world-frame velocity without a frame check; this matches a Gazebo `p3d` plugin publishing in the world frame (unverified here).
- Before the first message the buffer holds a default `Odometry` (zero quaternion).

## Notes

- `legged::LeggedController` uses `KalmanFilterEstimate`; `legged::LeggedCheaterController` uses `FromTopicStateEstimate` and must not run on hardware.
- The header is named `FromTopiceEstimate.h` (typo) while the source is `FromTopicEstimate.cpp`.
- Despite the README's reference to Flayols et al. (2017), this is a linear filter on position and velocity only; orientation is not fused.
