<!-- markdownlint-disable MD024 -->
# Design

C++ sources of `terrain_aware_legged_mpc`: the MPC reference generator (a ROS-free core) and its ROS node. The rationale, interfaces and assumptions are in [`../docs/mpc_references.md`](../docs/mpc_references.md).

## File Structure

```text
terrain_aware_legged_mpc/
├── include/terrain_aware_legged_mpc/
│   ├── ReferenceTypes.hpp
│   ├── MotionReference.hpp
│   ├── ReferenceGenerator.hpp
│   └── MpcReferenceNode.hpp
└── src/
    ├── design.md
    ├── MotionReference.cpp
    ├── ReferenceGenerator.cpp
    └── MpcReferenceNode.cpp
```

`MotionReference`, `ReferenceGenerator` and `ReferenceTypes` form the static library `mpc_reference` (Eigen only, no ROS). `MpcReferenceNode` is the composable node `terrain_aware_legged_mpc::MpcReferenceNode`, also built as the executable `mpc_reference_node`.

## Topics

### Classes

- [`ReferenceGenerator`](#referencegenerator): Builds the MPC references over the horizon from the base estimate, the command, the terrain and the contact schedule.
- [`MpcReferenceNode`](#mpcreferencenode): ROS wrapper: odometry and `cmd_vel` in, OCS2 target trajectories, mode schedule and path out.

### Structures

- [`BaseEstimate`](#baseestimate): Estimated base pose that anchors the reference.
- [`CommandedTwist`](#commandedtwist): Commanded planar velocity and yaw rate.
- [`TerrainReference`](#terrainreference): Support height and nominal attitude under the base.
- [`ReferenceParameters`](#referenceparameters): Fixed settings of the generator.
- [`ModeSchedule`](#modeschedule): Switching times and contact modes in OCS2's convention.
- [`ReferenceTrajectory`](#referencetrajectory): Knot times, $\mathbf{x}_{\mathrm{ref}}$, $\mathbf{u}_{\mathrm{ref}}$, knot modes and mode schedule.

### Enumerations

- [`ContactScheduleSource`](#contactschedulesource): Where the node takes the contact schedule from.

### Functions

- [`computeKnotTimes`](#terrain_aware_legged_mpccomputeknottimes), [`computeEulerZyxFromQuaternion`](#terrain_aware_legged_mpccomputeeulerzyxfromquaternion), [`computeQuaternionFromEulerZyx`](#terrain_aware_legged_mpccomputequaternionfromeulerzyx), [`computeUnwrappedYaw`](#terrain_aware_legged_mpccomputeunwrappedyaw), [`computeExtrapolatedYaw`](#terrain_aware_legged_mpccomputeextrapolatedyaw), [`computeWorldPlanarVelocity`](#terrain_aware_legged_mpccomputeworldplanarvelocity), [`computePlanarDisplacement`](#terrain_aware_legged_mpccomputeplanardisplacement), [`computePostureReference`](#terrain_aware_legged_mpccomputeposturereference), [`computeGravityCompensatingForces`](#terrain_aware_legged_mpccomputegravitycompensatingforces), [`computeContactMode`](#terrain_aware_legged_mpccomputecontactmode), [`solveModeSwitchTime`](#terrain_aware_legged_mpcsolvemodeswitchtime), [`buildModeSchedule`](#terrain_aware_legged_mpcbuildmodeschedule): building blocks in `MotionReference`.

### Type Aliases and Constants

- `StateVector`, `InputVector`: `Eigen::Matrix<double, 24, 1>`, the OCS2 centroidal state and input.
- `JointVector`: `Eigen::Matrix<double, 12, 1>`, joint angles in the order FL, FR, RL, RR × (hip, thigh, calf).
- `ContactFlags`: `std::array<bool, 4>`, stance flag per leg, FL, FR, RL, RR.
- `ContactScheduleFunction`: `std::function<ContactFlags( double )>`, contact flags as a function of time; empty means all stance.
- `NUM_LEGS` = 4, `NUM_JOINTS` = 12, `STATE_DIMENSION` = 24, `INPUT_DIMENSION` = 24.

## Structures

Declared in [ReferenceTypes.hpp](../include/terrain_aware_legged_mpc/ReferenceTypes.hpp).

### BaseEstimate

- `double time`: stamp of the estimate, s.
- `Eigen::Vector3d position`: base position, world (odom) frame, m.
- `Eigen::Vector3d eulerZyx`: (yaw, pitch, roll), rad; yaw unwrapped.

### CommandedTwist

- `Eigen::Vector2d planarVelocity`: $(v_x, v_y)$ in the heading frame (base frame rotated by yaw only), m/s.
- `double yawRate`: $\omega_z$, rad/s.

### TerrainReference

- `double supportHeight`: height of the support surface under the base, world frame, m; default 0.
- `double pitch`, `double roll`: nominal base attitude that follows the terrain, rad; default 0.

### ReferenceParameters

- `double horizon` (1.0 s), `double timeStep` (0.015 s), `double nominalBaseHeight` (0.35 m), `double postureConvergenceTime` (0.2 s), `double robotMass` (15.098 kg), `double gravity` (9.81 m/s²), `JointVector standingJointPositions` (rad).

### ModeSchedule

- `std::vector<double> eventTimes`: switching times, s.
- `std::vector<int> modeSequence`: modes, one more than `eventTimes`; $8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}$.

### ReferenceTrajectory

- `std::vector<double> times`: $N + 1$ knot times, s, from the estimate time to the estimate time plus the horizon.
- `std::vector<StateVector> states`, `std::vector<InputVector> inputs`, `std::vector<int> modes`: values at each knot.
- `ModeSchedule modeSchedule`: switches over the horizon.

## Enumerations

### ContactScheduleSource

Declared in [MpcReferenceNode.hpp](../include/terrain_aware_legged_mpc/MpcReferenceNode.hpp).

- `Stance`: every foot in stance over the horizon (parameter value `stance`).
- `GaitScheduler`: `swing_leg_controller::GaitScheduler` sampled over the horizon (parameter value `gait_scheduler`).

## Classes

### ReferenceGenerator

Builds the MPC references over the horizon. Holds only its parameters, so one instance can be shared and called from any thread.

**Files:** [ReferenceGenerator.hpp](../include/terrain_aware_legged_mpc/ReferenceGenerator.hpp), [ReferenceGenerator.cpp](ReferenceGenerator.cpp)

#### Constructors

- `explicit ReferenceGenerator(const ReferenceParameters & parameters)`: Stores the parameters.

#### Public Methods

- [`buildReferenceTrajectory(...) const`](#referencegeneratorbuildreferencetrajectory) → `ReferenceTrajectory`: The reference over the horizon for one MPC cycle.
- [`buildStateReference(...) const`](#referencegeneratorbuildstatereference) → `StateVector`: $\mathbf{x}_{\mathrm{ref}}$ at one time.
- `buildInputReference(const ContactFlags & contactFlags) const` → `InputVector`: Gravity-compensating forces on the stance feet and zero joint velocities.
- `getContactFlags(const ContactScheduleFunction & contactSchedule, double time) const` → `ContactFlags`: The schedule's flags at a time, or all stance when the schedule is empty.
- `getParameters() const` → `ReferenceParameters`: The stored parameters.

#### Private Properties

- `ReferenceParameters parameters`: Fixed settings.

### MpcReferenceNode

Composable `rclcpp::Node` named `mpc_reference`. The subscription callbacks only convert and store; the timer builds and publishes.

**Files:** [MpcReferenceNode.hpp](../include/terrain_aware_legged_mpc/MpcReferenceNode.hpp), [MpcReferenceNode.cpp](MpcReferenceNode.cpp)

#### Constructors

- `explicit MpcReferenceNode(const rclcpp::NodeOptions & options)`: Declares the parameters, builds the `ReferenceGenerator` and the `GaitScheduler`, and creates the subscriptions (`odometry` best effort depth 5, `cmd_vel` reliable depth 10), the publishers (`mpc_target_trajectories`, `mpc_mode_schedule`, `mpc_reference_path`, reliable depth 1) and the timer on the node clock at `publish_rate`.

#### Private Methods

- `odometryCallback(const nav_msgs::msg::Odometry::SharedPtr message)` → `void`: Converts the message, keeps the yaw continuous with `computeUnwrappedYaw`, stores it, and starts the gait clock at the first stamp.
- `cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr message)` → `void`: Converts and stores the command with its arrival time.
- `referenceTimerCallback()` → `void`: Does nothing until an estimate has arrived; otherwise uses the command (zero when stale), builds the reference and publishes the three messages.
- `hasFreshCommand() const` → `bool`: True if a command arrived within `command_timeout`.
- `buildContactSchedule() const` → `ContactScheduleFunction`: Empty for `Stance`; for `GaitScheduler`, a function of odometry time that calls `GaitScheduler::buildLegPhases( time - gaitStartTime )`.
- `static convertOdometryMessageToBaseEstimate(const nav_msgs::msg::Odometry & message)` → `BaseEstimate`: Stamp, position and ZYX angles of the pose.
- `static convertTwistMessageToCommandedTwist(const geometry_msgs::msg::Twist & message)` → `CommandedTwist`: `linear.x`, `linear.y`, `angular.z`.
- `static convertLegPhasesToContactFlags(const std::array<swing_leg_controller::LegPhase, swing_leg_controller::NUM_LEGS> & legPhases)` → `ContactFlags`: `isInStance` of each leg.
- `static convertReferenceTrajectoryToTargetTrajectoriesMessage(const ReferenceTrajectory & reference)` → `ocs2_msgs::msg::MpcTargetTrajectories`: One time, state and input per knot (float32 values).
- `static convertModeScheduleToModeScheduleMessage(const ModeSchedule & modeSchedule)` → `ocs2_msgs::msg::ModeSchedule`: Event times and modes.
- `static convertReferenceTrajectoryToPathMessage(const ReferenceTrajectory & reference, const std::string & frameId)` → `nav_msgs::msg::Path`: One stamped pose per knot.

#### Private Properties

- `referenceGenerator`, `gaitScheduler`, `contactScheduleSource`: the core objects and the configured schedule source.
- `baseEstimate`, `odometryFrameId`, `hasBaseEstimate`, `gaitStartTime`: the latest estimate, its frame, whether one arrived, and the gait clock origin, s.
- `commandedTwist`, `commandReceiveTime`, `hasCommand`, `commandTimeout`: the latest command, its arrival time, whether one arrived, and the timeout, s.
- `terrainReference`: flat ground until terrain processing provides it.
- `odometrySubscription`, `cmdVelSubscription`, `mpcTargetTrajectoriesPublisher`, `mpcModeSchedulePublisher`, `mpcReferencePathPublisher`, `referenceTimer`: the ROS objects.

## Functions

### ReferenceGenerator::buildReferenceTrajectory

Builds the reference over the horizon for one MPC cycle, anchored at the estimate.

**Files:** [ReferenceGenerator.hpp](../include/terrain_aware_legged_mpc/ReferenceGenerator.hpp), [ReferenceGenerator.cpp](ReferenceGenerator.cpp)

**Declaration:**

```cpp
ReferenceTrajectory buildReferenceTrajectory( const BaseEstimate &            estimate,
                                              const CommandedTwist &          command,
                                              const TerrainReference &        terrain,
                                              const ContactScheduleFunction & contactSchedule ) const;
```

#### Parameters

- `estimate` (`const BaseEstimate &`): Current base estimate; its time is the first knot.
- `command` (`const CommandedTwist &`): Commanded planar velocity, heading frame, m/s, and yaw rate, rad/s.
- `terrain` (`const TerrainReference &`): Support height, m, and nominal pitch and roll, rad.
- `contactSchedule` (`const ContactScheduleFunction &`): Contact flags as a function of time; empty for all stance.

#### Returns

- `ReferenceTrajectory`: $N + 1$ knots with $N = \lceil T / \Delta t \rceil$, their states, inputs and modes, and the mode schedule.

#### Algorithmic Pseudocode

```text
times = computeKnotTimes( t_est, T, dt )
for each t_k in times
    c_k     = getContactFlags( schedule, t_k )
    x_ref,k = buildStateReference( estimate, command, terrain, t_k - t_est )
    u_ref,k = buildInputReference( c_k )
    mode_k  = computeContactMode( c_k )
modeSchedule = buildModeSchedule( times, modes, schedule )
return reference
```

#### Complexity

- Time: $O(N)$ plus about 14 schedule evaluations per mode switch for the bisection (a 0.015 s interval halved to 1e-6 s).

### ReferenceGenerator::buildStateReference

Builds $\mathbf{x}_{\mathrm{ref}}$ at one time in the horizon.

**Files:** [ReferenceGenerator.hpp](../include/terrain_aware_legged_mpc/ReferenceGenerator.hpp), [ReferenceGenerator.cpp](ReferenceGenerator.cpp)

**Declaration:**

```cpp
StateVector buildStateReference( const BaseEstimate &     estimate,
                                 const CommandedTwist &   command,
                                 const TerrainReference & terrain,
                                 double                   elapsedTime ) const;
```

#### Parameters

- `estimate` (`const BaseEstimate &`): Current base estimate.
- `command` (`const CommandedTwist &`): Commanded planar velocity and yaw rate.
- `terrain` (`const TerrainReference &`): Support height and nominal attitude.
- `elapsedTime` (`double`): $s = t - t_{\mathrm{est}}$, s.

#### Returns

- `StateVector`: $(\mathbf{l}_G/m, \mathbf{k}_G/m, \mathbf{p}_b, (\psi, \theta, \phi), \mathbf{q}_j)$, shape (24,).

#### Mathematical Formulation

$$
\psi(s) = \psi_0 + \omega s
$$

$$
\mathbf{p}_{xy}(s) = \mathbf{p}_{0,xy} + s\,\mathrm{sinc}\!\left(\tfrac{\omega s}{2}\right)\mathbf{R}\!\left(\psi_0 + \tfrac{\omega s}{2}\right)\mathbf{v}_H
$$

$$
(z, \theta, \phi)(s) = (1 - \alpha)(z_0, \theta_0, \phi_0) + \alpha\,(h_{\mathrm{support}} + z_{\mathrm{nom}}, \theta_{\mathrm{terrain}}, \phi_{\mathrm{terrain}}), \qquad \alpha = \min(1, s/\tau)
$$

$$
\mathbf{l}_G/m = (\mathbf{R}(\psi(s))\,\mathbf{v}_H,\ 0), \qquad \mathbf{k}_G/m = \mathbf{0}, \qquad \mathbf{q}_j = \mathbf{q}_{\mathrm{stand}}
$$

- $\mathbf{v}_H$: commanded planar velocity in the heading frame; $\omega$: commanded yaw rate; $\tau$: `postureConvergenceTime`.

#### Assumptions and Limitations

- The command is constant over the horizon; pitch and roll do not tilt it.
- $\mathbf{k}_G/m$ is zero even when turning, as in OCS2's `TargetManager`.

### terrain_aware_legged_mpc::computeKnotTimes

Uniform knot times, spacing at most the time step, ending exactly at the horizon.

**Files:** [MotionReference.hpp](../include/terrain_aware_legged_mpc/MotionReference.hpp), [MotionReference.cpp](MotionReference.cpp)

**Declaration:**

```cpp
std::vector<double> computeKnotTimes( double startTime, double horizon, double timeStep );
```

#### Parameters

- `startTime` (`double`): First knot, s.
- `horizon` (`double`): Length, s, positive.
- `timeStep` (`double`): Largest spacing, s, positive.

#### Returns

- `std::vector<double>`: $t_k = t_0 + kT/N$, $k = 0 \dots N$, $N = \max(1, \lceil T/\Delta t - 10^{-9} \rceil)$; the $10^{-9}$ keeps an exact ratio from gaining an interval through rounding.

### terrain_aware_legged_mpc::computeEulerZyxFromQuaternion

ZYX Euler angles of a unit quaternion.

**Files:** [MotionReference.hpp](../include/terrain_aware_legged_mpc/MotionReference.hpp), [MotionReference.cpp](MotionReference.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeEulerZyxFromQuaternion( const Eigen::Quaterniond & orientation );
```

#### Returns

- `Eigen::Vector3d`: $\psi = \operatorname{atan2}(2(wz + xy), 1 - 2(y^2 + z^2))$, $\theta = \arcsin(2(wy - zx))$ (argument clamped to $[-1, 1]$), $\phi = \operatorname{atan2}(2(wx + yz), 1 - 2(x^2 + y^2))$.

### terrain_aware_legged_mpc::computeQuaternionFromEulerZyx

- `Eigen::Quaterniond computeQuaternionFromEulerZyx( const Eigen::Vector3d & eulerZyx )`: $\mathbf{R} = \mathbf{R}_z(\psi)\mathbf{R}_y(\theta)\mathbf{R}_x(\phi)$ as a quaternion; used for the path message.

### terrain_aware_legged_mpc::computeUnwrappedYaw

- `double computeUnwrappedYaw( double previousYaw, double yaw )`: $\psi_{\mathrm{prev}} + \operatorname{remainder}(\psi - \psi_{\mathrm{prev}}, 2\pi)$, the branch of the new yaw within $\pi$ of the previous one.

### terrain_aware_legged_mpc::computeExtrapolatedYaw

- `double computeExtrapolatedYaw( double initialYaw, double yawRate, double elapsedTime )`: $\psi_0 + \omega s$.

### terrain_aware_legged_mpc::computeWorldPlanarVelocity

- `Eigen::Vector2d computeWorldPlanarVelocity( double yaw, const Eigen::Vector2d & planarVelocity )`: $\mathbf{R}(\psi)\mathbf{v}_H$.

### terrain_aware_legged_mpc::computePlanarDisplacement

Exact world-frame displacement under a constant heading-frame velocity and yaw rate.

**Files:** [MotionReference.hpp](../include/terrain_aware_legged_mpc/MotionReference.hpp), [MotionReference.cpp](MotionReference.cpp)

**Declaration:**

```cpp
Eigen::Vector2d computePlanarDisplacement( double initialYaw, const Eigen::Vector2d & planarVelocity,
                                           double yawRate, double elapsedTime );
```

#### Parameters

- `initialYaw` (`double`): $\psi_0$, rad.
- `planarVelocity` (`const Eigen::Vector2d &`): $\mathbf{v}_H$, heading frame, m/s.
- `yawRate` (`double`): $\omega$, rad/s.
- `elapsedTime` (`double`): $s$, s.

#### Returns

- `Eigen::Vector2d`: $\Delta\mathbf{p}$, world frame, m.

#### Mathematical Formulation

$$
\Delta\mathbf{p} = \int_0^s \mathbf{R}(\psi_0 + \omega\sigma)\,\mathbf{v}_H\,d\sigma = s\,\mathrm{sinc}\!\left(\tfrac{\omega s}{2}\right)\mathbf{R}\!\left(\psi_0 + \tfrac{\omega s}{2}\right)\mathbf{v}_H, \qquad \mathrm{sinc}(a) = \frac{\sin a}{a},\ \mathrm{sinc}(0) = 1
$$

The chord of the arc points along the mid-arc heading, and its length is the arc length times the sinc factor. The formula is continuous at $\omega = 0$, where it is a straight line.

### terrain_aware_legged_mpc::computePostureReference

- `Eigen::Vector3d computePostureReference( const Eigen::Vector3d & estimatedPosture, const Eigen::Vector3d & nominalPosture, double elapsedTime, double convergenceTime )`: $(1 - \alpha)\,\text{estimated} + \alpha\,\text{nominal}$ with $\alpha = \min(1, s/\tau)$, and $\alpha = 1$ for $\tau \le 0$; postures are $(z, \theta, \phi)$.

### terrain_aware_legged_mpc::computeGravityCompensatingForces

- `Eigen::Matrix<double, 3 * NUM_LEGS, 1> computeGravityCompensatingForces( const ContactFlags & contactFlags, double robotMass, double gravity )`: $\mathbf{f}_i = (0, 0, mg/N_{\mathrm{st}})$ on stance feet, zero on swing feet, all zero when $N_{\mathrm{st}} = 0$; the same rule as OCS2's `weightCompensatingInput`.

### terrain_aware_legged_mpc::computeContactMode

- `int computeContactMode( const ContactFlags & contactFlags )`: $8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}$ (OCS2 `MotionPhaseDefinition`; 15 = stance, 9 and 6 = trot pairs).

### terrain_aware_legged_mpc::solveModeSwitchTime

Bisection for the time at which the contact mode changes between two times.

**Files:** [MotionReference.hpp](../include/terrain_aware_legged_mpc/MotionReference.hpp), [MotionReference.cpp](MotionReference.cpp)

**Declaration:**

```cpp
double solveModeSwitchTime( const ContactScheduleFunction & contactSchedule, double timeBefore, double timeAfter );
```

#### Parameters

- `contactSchedule` (`const ContactScheduleFunction &`): Contact flags as a function of time; not empty.
- `timeBefore` (`double`): A time with the earlier mode, s.
- `timeAfter` (`double`): A later time with a different mode, s.

#### Returns

- `double`: The first time with the new mode, within $10^{-6}$ s.

#### Algorithmic Pseudocode

```text
mode_before = mode( t_a )
while t_b - t_a > 1e-6
    t_m = ( t_a + t_b ) / 2
    if mode( t_m ) = mode_before:  t_a = t_m
    else:                          t_b = t_m
return t_b
```

### terrain_aware_legged_mpc::buildModeSchedule

- `ModeSchedule buildModeSchedule( const std::vector<double> & knotTimes, const std::vector<int> & knotModes, const ContactScheduleFunction & contactSchedule )`: Starts with the first knot's mode; for each pair of neighbouring knots with different modes, appends `solveModeSwitchTime` and the new mode. A contact phase shorter than one knot interval can be missed.
