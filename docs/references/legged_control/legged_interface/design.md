# Design

Builds the OCS2 switched-system optimal control problem (centroidal dynamics, tracking cost, contact and swing constraints, gait reference, rollout and initializer) that the NMPC in `legged_controllers` solves.

Most files in this package are near-copies of `ocs2_legged_robot` (copyright Farbod Farshidian, 2020/2021, BSD-3); the per-file notes below say which. The Liao-authored files are [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h) / [.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp) and [LeggedSelfCollisionConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/LeggedSelfCollisionConstraint.h).

## File Structure

```text
legged_interface/
├── design.md
├── CMakeLists.txt
├── package.xml
├── include/legged_interface/
│   ├── LeggedInterface.h
│   ├── LeggedRobotPreComputation.h
│   ├── SwitchedModelReferenceManager.h
│   ├── constraint/
│   │   ├── EndEffectorLinearConstraint.h
│   │   ├── FrictionConeConstraint.h
│   │   ├── LeggedSelfCollisionConstraint.h
│   │   ├── NormalVelocityConstraintCppAd.h
│   │   ├── SwingTrajectoryPlanner.h
│   │   ├── ZeroForceConstraint.h
│   │   └── ZeroVelocityConstraintCppAd.h
│   ├── cost/
│   │   └── LeggedRobotQuadraticTrackingCost.h
│   └── initialization/
│       └── LeggedRobotInitializer.h
└── src/
    ├── LeggedInterface.cpp
    ├── LeggedRobotPreComputation.cpp
    ├── SwitchedModelReferenceManager.cpp
    ├── constraint/
    │   ├── EndEffectorLinearConstraint.cpp
    │   ├── FrictionConeConstraint.cpp
    │   ├── NormalVelocityConstraintCppAd.cpp
    │   ├── SwingTrajectoryPlanner.cpp
    │   ├── ZeroForceConstraint.cpp
    │   └── ZeroVelocityConstraintCppAd.cpp
    └── initialization/
        └── LeggedRobotInitializer.cpp
```

All `.cpp` files are compiled into the single library `legged_interface` ([CMakeLists.txt](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/CMakeLists.txt)); catkin dependencies are `roscpp`, `ocs2_legged_robot`, `ocs2_self_collision` and `pinocchio`.

## Topics

### Classes

- [`LeggedInterface`](#leggedinterface): Assembles the optimal control problem, settings, rollout and initializer for the legged robot.
- [`LeggedRobotPreComputation`](#leggedrobotprecomputation): Caches Pinocchio kinematics and swing-height constraint coefficients before cost and constraint evaluation.
- [`SwitchedModelReferenceManager`](#switchedmodelreferencemanager): Manages the mode schedule, target trajectories and swing-height trajectories of the switched model.
- [`SwingTrajectoryPlanner`](#swingtrajectoryplanner): Generates per-foot vertical (z) reference trajectories from the mode schedule.
- [`EndEffectorLinearConstraint`](#endeffectorlinearconstraint): Implements a linear constraint on one end-effector's position and linear velocity.
- [`FrictionConeConstraint`](#frictionconeconstraint): Implements the smooth friction-cone inequality on one stance foot's contact force.
- [`ZeroForceConstraint`](#zeroforceconstraint): Forces the contact force of a swing foot to zero.
- [`ZeroVelocityConstraintCppAd`](#zerovelocityconstraintcppad): Forces the linear velocity of a stance foot to zero.
- [`NormalVelocityConstraintCppAd`](#normalvelocityconstraintcppad): Makes a swing foot's vertical velocity follow the swing trajectory.
- [`LeggedSelfCollisionConstraint`](#leggedselfcollisionconstraint): Implements the self-collision distance constraint using the precomputed Pinocchio data.
- [`LeggedRobotStateInputQuadraticCost`](#leggedrobotstateinputquadraticcost): Implements the intermediate state-input tracking cost.
- [`LeggedRobotStateQuadraticCost`](#leggedrobotstatequadraticcost): Implements a final-time state tracking cost (declared, not used).
- [`LeggedRobotInitializer`](#leggedrobotinitializer): Provides the weight-compensating initial input guess for the solver.

### Structures

- `EndEffectorLinearConstraint::Config`: Coefficients `b`, `Ax`, `Av` of the linear end-effector constraint.
- `FrictionConeConstraint::Config`: Friction coefficient, regularization, gripper force and Hessian shift.
- `SwingTrajectoryPlanner::Config`: Lift-off and touch-down velocities, swing height and swing time scale.

### Functions

- [`loadSwingTrajectorySettings()`](#loadswingtrajectorysettings): Loads a `SwingTrajectoryPlanner::Config` from an `.info` file.

### Namespaces

- `legged`: `LeggedInterface`, `LeggedSelfCollisionConstraint`.
- `ocs2::legged_robot`: Every other class in this package (the namespace of upstream `ocs2_legged_robot`).

## Classes

### LeggedInterface

Assembles the optimal control problem, settings, rollout and initializer for the legged robot.

**Declaration:** `class LeggedInterface : public RobotInterface` (namespace `legged`)

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Inherits from:** `ocs2::RobotInterface`

#### Constructors

- [`LeggedInterface(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool useHardFrictionConeConstraint = false)`](#leggedinterfaceleggedinterface): Checks the input files and loads the solver settings.

#### Destructor

- `~LeggedInterface() override = default`: Releases the problem, model and rollout.

#### Public Methods

- [`virtual setupOptimalControlProblem(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool verbose)`](#leggedinterfacesetupoptimalcontrolproblem) → `void`: Builds the model, reference manager, optimal control problem, rollout and initializer.
- `getOptimalControlProblem() const override` → `const OptimalControlProblem&`: Returns the assembled problem.
- `modelSettings() const` → `const ModelSettings&`: Returns the `model_settings` block.
- `ddpSettings() const` → `const ddp::Settings&`: Returns the `ddp` block.
- `mpcSettings() const` → `const mpc::Settings&`: Returns the `mpc` block.
- `rolloutSettings() const` → `const rollout::Settings&`: Returns the `rollout` block.
- `sqpSettings()` → `const sqp::Settings&`: Returns the `sqp` block (not `const`-qualified).
- `ipmSettings()` → `const ipm::Settings&`: Returns the `ipm` block (not `const`-qualified).
- `getInitialState() const` → `const vector_t&`: Returns the `initialState` loaded from the task file.
- `getRollout() const` → `const RolloutBase&`: Returns the time-triggered rollout.
- `getPinocchioInterface()` → `PinocchioInterface&`: Returns the Pinocchio model and data.
- `getCentroidalModelInfo() const` → `const CentroidalModelInfo&`: Returns state/input dimensions, mass and contact indices.
- `getGeometryInterface()` → `PinocchioGeometryInterface&`: Returns the self-collision geometry (valid after `setupOptimalControlProblem`).
- `getSwitchedModelReferenceManagerPtr() const` → `std::shared_ptr<SwitchedModelReferenceManager>`: Returns the reference manager.
- `getInitializer() const override` → `const Initializer&`: Returns the `LeggedRobotInitializer`.
- `getReferenceManagerPtr() const override` → `std::shared_ptr<ReferenceManagerInterface>`: Returns the reference manager as its base interface.

#### Protected Methods

- [`virtual setupModel(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool verbose)`](#leggedinterfacesetupmodel) → `void`: Creates the Pinocchio interface and the centroidal model information.
- [`virtual setupReferenceManager(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool verbose)`](#leggedinterfacesetupreferencemanager) → `void`: Creates the swing planner and the switched-model reference manager.
- `virtual setupPreComputation(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool verbose)` → `void`: Installs a `LeggedRobotPreComputation` in the problem.
- [`loadGaitSchedule(const std::string& file, bool verbose) const`](#leggedinterfaceloadgaitschedule) → `std::shared_ptr<GaitSchedule>`: Loads the initial mode schedule and default gait template.
- [`getBaseTrackingCost(const std::string& taskFile, const CentroidalModelInfo& info, bool verbose)`](#leggedinterfacegetbasetrackingcost) → `std::unique_ptr<StateInputCost>`: Builds the quadratic tracking cost.
- [`initializeInputCostWeight(const std::string& taskFile, const CentroidalModelInfo& info)`](#leggedinterfaceinitializeinputcostweight) → `matrix_t`: Maps the task-space input weight to joint-velocity space.
- [`static loadFrictionConeSettings(const std::string& taskFile, bool verbose)`](#leggedinterfaceloadfrictionconesettings) → `std::pair<scalar_t, RelaxedBarrierPenalty::Config>`: Loads the friction coefficient and barrier penalty.
- `getFrictionConeConstraint(size_t contactPointIndex, scalar_t frictionCoefficient)` → `std::unique_ptr<StateInputConstraint>`: Creates a `FrictionConeConstraint` with default regularization.
- `getFrictionConeSoftConstraint(size_t contactPointIndex, scalar_t frictionCoefficient, const RelaxedBarrierPenalty::Config& barrierPenaltyConfig)` → `std::unique_ptr<StateInputCost>`: Wraps the friction cone in a `StateInputSoftConstraint` with a relaxed barrier.
- [`getEeKinematicsPtr(const std::vector<std::string>& footNames, const std::string& modelName)`](#leggedinterfacegeteekinematicsptr) → `std::unique_ptr<EndEffectorKinematics<scalar_t>>`: Creates CppAD-generated foot kinematics.
- [`getZeroVelocityConstraint(const EndEffectorKinematics<scalar_t>& eeKinematics, size_t contactPointIndex)`](#leggedinterfacegetzerovelocityconstraint) → `std::unique_ptr<StateInputConstraint>`: Creates the stance-foot zero-velocity constraint.
- [`getSelfCollisionConstraint(const PinocchioInterface& pinocchioInterface, const std::string& taskFile, const std::string& prefix, bool verbose)`](#leggedinterfacegetselfcollisionconstraint) → `std::unique_ptr<StateCost>`: Creates the geometry interface and the soft self-collision constraint.

#### Protected Properties

- `modelSettings_` (`ModelSettings`): Joint and contact names, `positionErrorGain`, `phaseTransitionStanceTime`, CppAD options.
- `mpcSettings_` (`mpc::Settings`), `ddpSettings_` (`ddp::Settings`), `sqpSettings_` (`sqp::Settings`), `ipmSettings_` (`ipm::Settings`), `rolloutSettings_` (`rollout::Settings`): Solver settings blocks of the task file.
- `useHardFrictionConeConstraint_` (`const bool`): Selects a hard inequality instead of a soft barrier for the friction cone.
- `pinocchioInterfacePtr_` (`std::unique_ptr<PinocchioInterface>`): Model with a free-flyer base and the listed joints.
- `centroidalModelInfo_` (`CentroidalModelInfo`): Dimensions, mass, default joint state and contact frame indices.
- `geometryInterfacePtr_` (`std::unique_ptr<PinocchioGeometryInterface>`): Collision pairs for self-collision.
- `problemPtr_` (`std::unique_ptr<OptimalControlProblem>`): The assembled problem.
- `referenceManagerPtr_` (`std::shared_ptr<SwitchedModelReferenceManager>`): Gait and target reference manager.
- `rolloutPtr_` (`std::unique_ptr<RolloutBase>`): `TimeTriggeredRollout` of the dynamics.
- `initializerPtr_` (`std::unique_ptr<Initializer>`): `LeggedRobotInitializer`.
- `initialState_` (`vector_t`): Initial state from the task file, size `stateDim`.

### LeggedRobotPreComputation

Caches Pinocchio kinematics and swing-height constraint coefficients before cost and constraint evaluation. Near-copy of `ocs2_legged_robot` (Farshidian, 2020).

**Declaration:** `class LeggedRobotPreComputation : public PreComputation` (namespace `ocs2::legged_robot`)

**Files:** [LeggedRobotPreComputation.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedRobotPreComputation.h), [LeggedRobotPreComputation.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedRobotPreComputation.cpp)

#### Constructors

- `LeggedRobotPreComputation(PinocchioInterface pinocchioInterface, CentroidalModelInfo info, const SwingTrajectoryPlanner& swingTrajectoryPlanner, ModelSettings settings)`: Stores a copy of the model, a non-owning pointer to the swing planner, and a mapping bound to its own Pinocchio copy.
- `LeggedRobotPreComputation(const LeggedRobotPreComputation& other)` (protected): Copies the model and clones the mapping, rebinding it to the copied Pinocchio interface.

#### Public Methods

- `~LeggedRobotPreComputation() override = default`
- `clone() const override` → `LeggedRobotPreComputation*`: Returns a copy (one per solver thread).
- [`request(RequestSet request, scalar_t t, const vector_t& x, const vector_t& u) override`](#leggedrobotprecomputationrequest) → `void`: Updates the cached normal-velocity configs and Pinocchio data.
- `getEeNormalVelocityConstraintConfigs() const` → `const std::vector<EndEffectorLinearConstraint::Config>&`: Returns one swing-height config per foot.
- `getPinocchioInterface()` → `PinocchioInterface&`; `getPinocchioInterface() const` → `const PinocchioInterface&`: Return the cached model and data.

#### Private Properties

- `pinocchioInterface_` (`PinocchioInterface`), `info_` (`CentroidalModelInfo`), `swingTrajectoryPlannerPtr_` (`const SwingTrajectoryPlanner*`), `mappingPtr_` (`std::unique_ptr<CentroidalModelPinocchioMapping>`), `settings_` (`const ModelSettings`), `eeNormalVelConConfigs_` (`std::vector<EndEffectorLinearConstraint::Config>`).

### SwitchedModelReferenceManager

Manages the ModeSchedule and the TargetTrajectories for switched model. Near-copy of `ocs2_legged_robot` (Farshidian, 2021).

**Declaration:** `class SwitchedModelReferenceManager : public ReferenceManager` (namespace `ocs2::legged_robot`)

**Files:** [SwitchedModelReferenceManager.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/SwitchedModelReferenceManager.h), [SwitchedModelReferenceManager.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/SwitchedModelReferenceManager.cpp)

#### Constructors

- `SwitchedModelReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr, std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr)`: Starts with empty target trajectories and mode schedule.

#### Public Methods

- `~SwitchedModelReferenceManager() override = default`
- `setModeSchedule(const ModeSchedule& modeSchedule) override` → `void`: Sets the schedule on the base class and on the gait schedule.
- [`getContactFlags(scalar_t time) const`](#switchedmodelreferencemanagergetcontactflags) → `contact_flag_t`: Returns the planned stance flags at `time`.
- `getGaitSchedule()` → `const std::shared_ptr<GaitSchedule>&`: Returns the gait schedule (receives `GaitReceiver` updates).
- `getSwingTrajectoryPlanner()` → `const std::shared_ptr<SwingTrajectoryPlanner>&`: Returns the swing planner.

#### Protected Methods

- [`modifyReferences(scalar_t initTime, scalar_t finalTime, const vector_t& initState, TargetTrajectories& targetTrajectories, ModeSchedule& modeSchedule) override`](#switchedmodelreferencemanagermodifyreferences) → `void`: Regenerates the mode schedule and swing trajectories for the new horizon.

#### Protected Properties

- `gaitSchedulePtr_` (`std::shared_ptr<GaitSchedule>`), `swingTrajectoryPtr_` (`std::shared_ptr<SwingTrajectoryPlanner>`).

### SwingTrajectoryPlanner

Generates per-foot vertical (z) reference trajectories from the mode schedule. Near-copy of `ocs2_legged_robot` (Farshidian).

**Declaration:** `class SwingTrajectoryPlanner` (namespace `ocs2::legged_robot`)

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

#### Nested Types

- `Config` (struct): `liftOffVelocity` (`scalar_t`, default 0.0), `touchDownVelocity` (`scalar_t`, 0.0), `swingHeight` (`scalar_t`, 0.1), `swingTimeScale` (`scalar_t`, 0.15; swing phases shorter than this are scaled down in height and velocity).

#### Constructors

- `SwingTrajectoryPlanner(Config config, size_t numFeet)`: Stores the configuration and foot count (`LeggedInterface` passes 4).

#### Public Methods

- [`update(const ModeSchedule& modeSchedule, scalar_t terrainHeight)`](#swingtrajectoryplannerupdate-terrain-height) → `void`: Plans swings on flat terrain of a single height.
- [`update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence, const feet_array_t<scalar_array_t>& touchDownHeightSequence)`](#swingtrajectoryplannerupdate-lift-off-and-touch-down-heights) → `void`: Plans swings with per-phase lift-off and touch-down heights.
- [`update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence, const feet_array_t<scalar_array_t>& touchDownHeightSequence, const feet_array_t<scalar_array_t>& maxHeightSequence)`](#swingtrajectoryplannerupdate-with-maximum-heights) → `void`: Builds one cubic-spline CPG per foot and phase.
- `getZvelocityConstraint(size_t leg, scalar_t time) const` → `scalar_t`: Returns the reference foot z-velocity of the spline active at `time`.
- `getZpositionConstraint(size_t leg, scalar_t time) const` → `scalar_t`: Returns the reference foot z-position of the spline active at `time`.

#### Private Methods

- `extractContactFlags(const std::vector<size_t>& phaseIDsStock) const` → `feet_array_t<std::vector<bool>>`: Converts each mode number to per-foot stance flags.
- [`static findIndex(size_t index, const std::vector<bool>& contactFlagStock)`](#swingtrajectoryplannerfindindex) → `std::pair<int, int>`: Finds the lift-off and touch-down event indices of a swing phase.
- `static updateFootSchedule(const std::vector<bool>& contactFlagStock)` → `std::pair<std::vector<int>, std::vector<int>>`: Calls `findIndex` for every swing phase of one foot (stance phases keep `{0, 0}`).
- [`static checkThatIndicesAreValid(int leg, int index, int startIndex, int finalIndex, const std::vector<size_t>& phaseIDsStock)`](#swingtrajectoryplannercheckthatindicesarevalid) → `void`: Throws when a swing has no defined lift-off or touch-down.
- `static swingTrajectoryScaling(scalar_t startTime, scalar_t finalTime, scalar_t swingTimeScale)` → `scalar_t`: Returns $\min(1, (t_f - t_s)/T_{\mathrm{scale}})$.

#### Private Properties

- `config_` (`const Config`), `numFeet_` (`const size_t`).
- `feetHeightTrajectories_` (`feet_array_t<std::vector<SplineCpg>>`): One spline per foot and phase.
- `feetHeightTrajectoriesEvents_` (`feet_array_t<std::vector<scalar_t>>`): Event times used to look up the active spline.

### EndEffectorLinearConstraint

Defines a linear constraint on an end-effector position (xee) and linear velocity (vee): $g = A_x p + A_v v + b$. Near-copy of `ocs2_legged_robot`.

**Declaration:** `class EndEffectorLinearConstraint final : public StateInputConstraint` (namespace `ocs2::legged_robot`)

**Files:** [EndEffectorLinearConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/EndEffectorLinearConstraint.h), [EndEffectorLinearConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/EndEffectorLinearConstraint.cpp)

#### Nested Types

- `Config` (struct): `b` (`vector_t`), `Ax` (`matrix_t`), `Av` (`matrix_t`). An empty `Ax` or `Av` drops that term.

#### Constructors

- [`EndEffectorLinearConstraint(const EndEffectorKinematics<scalar_t>& endEffectorKinematics, size_t numConstraints, Config config = Config())`](#endeffectorlinearconstraintendeffectorlinearconstraint): Clones the kinematics; linear constraint order.
- `EndEffectorLinearConstraint(const EndEffectorLinearConstraint& rhs)` (private): Clones the kinematics of `rhs`.

#### Public Methods

- `~EndEffectorLinearConstraint() override = default`; `clone() const override` → `EndEffectorLinearConstraint*`.
- `configure(Config&& config)` → `void`: Sets new coefficients (dimension checks are `assert`s only).
- `configure(const Config& config)` → `void`: Copies and forwards to the rvalue overload.
- `getEndEffectorKinematics()` → `EndEffectorKinematics<scalar_t>&`: Returns the kinematics.
- `getNumConstraints(scalar_t time) const override` → `size_t`: Returns `numConstraints_`.
- [`getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override`](#endeffectorlinearconstraintgetvalue) → `vector_t`: Evaluates $g$.
- [`getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override`](#endeffectorlinearconstraintgetlinearapproximation) → `VectorFunctionLinearApproximation`: Evaluates $g$ and its Jacobians.

#### Private Properties

- `endEffectorKinematicsPtr_` (`std::unique_ptr<EndEffectorKinematics<scalar_t>>`), `numConstraints_` (`const size_t`), `config_` (`Config`).

### FrictionConeConstraint

Implements the constraint $h(t,x,u) \ge 0$ on the contact force of one 3-DoF foot. Near-copy of `ocs2_legged_robot`.

**Declaration:** `class FrictionConeConstraint final : public StateInputConstraint` (namespace `ocs2::legged_robot`)

**Files:** [FrictionConeConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/FrictionConeConstraint.h), [FrictionConeConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/FrictionConeConstraint.cpp)

#### Nested Types

- `Config` (struct): `frictionCoefficient` (default 0.7), `regularization` (25.0), `gripperForce` (0.0), `hessianDiagonalShift` (1e-6); constructor `explicit Config(scalar_t frictionCoefficientParam = 0.7, scalar_t regularizationParam = 25.0, scalar_t gripperForceParam = 0.0, scalar_t hessianDiagonalShiftParam = 1e-6)` asserts $\mu > 0$, regularization $> 0$, shift $\ge 0$.
- `LocalForceDerivatives` (private struct): `dF_du` (`matrix3_t`).
- `ConeLocalDerivatives` (private struct): `dCone_dF` (`vector3_t`), `d2Cone_dF2` (`matrix3_t`).
- `ConeDerivatives` (private struct): `dCone_du` (`vector3_t`), `d2Cone_du2` (`matrix3_t`).

#### Constructors

- `FrictionConeConstraint(const SwitchedModelReferenceManager& referenceManager, Config config, size_t contactPointIndex, CentroidalModelInfo info)`: Quadratic constraint order.
- `FrictionConeConstraint(const FrictionConeConstraint& other) = default` (private).

#### Public Methods

- `~FrictionConeConstraint() override = default`; `clone() const override` → `FrictionConeConstraint*`.
- `isActive(scalar_t time) const override` → `bool`: Determines whether the foot is in planned stance.
- `getNumConstraints(scalar_t time) const override` → `size_t`: Returns 1.
- [`getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override`](#frictionconeconstraintgetvalue) → `vector_t`: Evaluates the cone.
- [`getLinearApproximation(...) const override`](#frictionconeconstraintgetlinearapproximation) → `VectorFunctionLinearApproximation`: Evaluates value and input Jacobian.
- [`getQuadraticApproximation(...) const override`](#frictionconeconstraintgetquadraticapproximation) → `VectorFunctionQuadraticApproximation`: Adds the shifted Hessians.
- [`setSurfaceNormalInWorld(const vector3_t& surfaceNormalInWorld)`](#frictionconeconstraintsetsurfacenormalinworld) → `void`: Always throws (not implemented).

#### Private Methods

- `coneConstraint(const vector3_t& localForces) const` → `vector_t`: Evaluates the regularized cone.
- `computeLocalForceDerivatives(const vector3_t& forcesInBodyFrame) const` → `LocalForceDerivatives`: Returns `t_R_w`.
- `computeConeLocalDerivatives(const vector3_t& localForces) const` → `ConeLocalDerivatives`: Gradient and Hessian with respect to the local force.
- `computeConeConstraintDerivatives(const ConeLocalDerivatives& coneLocalDerivatives, const LocalForceDerivatives& localForceDerivatives) const` → `ConeDerivatives`: Chain rule to world-frame force.
- `frictionConeInputDerivative(size_t inputDim, const ConeDerivatives& coneDerivatives) const` → `matrix_t`: Places the gradient in the foot's input columns.
- `frictionConeSecondDerivativeInput(size_t inputDim, const ConeDerivatives& coneDerivatives) const` → `matrix_t`: Places the Hessian and subtracts the diagonal shift.
- `frictionConeSecondDerivativeState(size_t stateDim, const ConeDerivatives& coneDerivatives) const` → `matrix_t`: Returns $-\epsilon I$.

#### Private Properties

- `referenceManagerPtr_` (`const SwitchedModelReferenceManager*`), `config_` (`const Config`), `contactPointIndex_` (`const size_t`), `info_` (`const CentroidalModelInfo`), `t_R_w` (`matrix3_t`, identity: rotation world to terrain).

### ZeroForceConstraint

Forces the contact force of a swing foot to zero. Near-copy of `ocs2_legged_robot`.

**Declaration:** `class ZeroForceConstraint final : public StateInputConstraint` (namespace `ocs2::legged_robot`)

**Files:** [ZeroForceConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/ZeroForceConstraint.h), [ZeroForceConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/ZeroForceConstraint.cpp)

- `ZeroForceConstraint(const SwitchedModelReferenceManager& referenceManager, size_t contactPointIndex, CentroidalModelInfo info)`: Linear constraint order.
- `isActive(scalar_t time) const override` → `bool`: Determines whether the foot is in planned swing.
- `getNumConstraints(scalar_t time) const override` → `size_t`: Returns 3.
- [`getValue(...) const override`](#zeroforceconstraintgetvalue) → `vector_t`: Returns $\mathbf{f}_i$.
- `getLinearApproximation(...) const override` → `VectorFunctionLinearApproximation`: Returns $\mathbf{f}_i$, $\partial/\partial x = 0$ and an identity block in columns $3i \ldots 3i+2$ of $\partial/\partial u$.
- Private: `referenceManagerPtr_` (`const SwitchedModelReferenceManager*`), `contactPointIndex_` (`const size_t`), `info_` (`const CentroidalModelInfo`).

### ZeroVelocityConstraintCppAd

Specializes the CppAd version of zero velocity constraint on an end-effector position and linear velocity; constructs the member `EndEffectorLinearConstraint` with 3 constraints. Near-copy of `ocs2_legged_robot`.

**Declaration:** `class ZeroVelocityConstraintCppAd final : public StateInputConstraint` (namespace `ocs2::legged_robot`)

**Files:** [ZeroVelocityConstraintCppAd.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/ZeroVelocityConstraintCppAd.h), [ZeroVelocityConstraintCppAd.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/ZeroVelocityConstraintCppAd.cpp)

- `ZeroVelocityConstraintCppAd(const SwitchedModelReferenceManager& referenceManager, const EndEffectorKinematics<scalar_t>& endEffectorKinematics, size_t contactPointIndex, EndEffectorLinearConstraint::Config config = EndEffectorLinearConstraint::Config())`: Creates the 3-row linear end-effector constraint.
- `ZeroVelocityConstraintCppAd(const ZeroVelocityConstraintCppAd& rhs)` (private): Clones the inner constraint.
- `isActive(scalar_t time) const override` → `bool`: Determines whether the foot is in planned stance.
- `getNumConstraints(scalar_t time) const override` → `size_t`: Returns 3.
- `getValue(...) const override` → `vector_t`, `getLinearApproximation(...) const override` → `VectorFunctionLinearApproximation`: Forward to the inner [`EndEffectorLinearConstraint`](#endeffectorlinearconstraintgetvalue); with the config from [`getZeroVelocityConstraint`](#leggedinterfacegetzerovelocityconstraint) this is $\mathbf{v}_i = 0$ (plus $k\,p_{i,z}$ when `positionErrorGain` $\neq 0$).
- Private: `referenceManagerPtr_`, `eeLinearConstraintPtr_` (`std::unique_ptr<EndEffectorLinearConstraint>`), `contactPointIndex_` (`const size_t`).

### NormalVelocityConstraintCppAd

Specializes the CppAd version of normal velocity constraint on an end-effector position and linear velocity; constructs the member `EndEffectorLinearConstraint` with 1 constraint. Near-copy of `ocs2_legged_robot`.

**Declaration:** `class NormalVelocityConstraintCppAd final : public StateInputConstraint` (namespace `ocs2::legged_robot`)

**Files:** [NormalVelocityConstraintCppAd.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/NormalVelocityConstraintCppAd.h), [NormalVelocityConstraintCppAd.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/NormalVelocityConstraintCppAd.cpp)

- `NormalVelocityConstraintCppAd(const SwitchedModelReferenceManager& referenceManager, const EndEffectorKinematics<scalar_t>& endEffectorKinematics, size_t contactPointIndex)`: Creates the 1-row linear end-effector constraint with an empty config.
- `NormalVelocityConstraintCppAd(const NormalVelocityConstraintCppAd& rhs)` (private): Clones the inner constraint.
- `isActive(scalar_t time) const override` → `bool`: Determines whether the foot is in planned swing.
- `getNumConstraints(scalar_t time) const override` → `size_t`: Returns 1.
- `getValue(...) const override` → `vector_t`, `getLinearApproximation(...) const override` → `VectorFunctionLinearApproximation`: Casts `preComp` to `LeggedRobotPreComputation`, configures the inner constraint with `getEeNormalVelocityConstraintConfigs()[contactPointIndex_]` (see [`request`](#leggedrobotprecomputationrequest)), then forwards. The resulting equation is $v_{i,z} - \dot z^{\mathrm{ref}}_i(t) + k\,(p_{i,z} - z^{\mathrm{ref}}_i(t)) = 0$.
- Private: `referenceManagerPtr_`, `eeLinearConstraintPtr_` (`std::unique_ptr<EndEffectorLinearConstraint>`), `contactPointIndex_` (`const size_t`).

### LeggedSelfCollisionConstraint

Implements the self-collision distance constraint using the Pinocchio data cached by `LeggedRobotPreComputation`.

**Declaration:** `class LeggedSelfCollisionConstraint final : public SelfCollisionConstraint` (namespace `legged`)

**File:** [LeggedSelfCollisionConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/LeggedSelfCollisionConstraint.h)

- `LeggedSelfCollisionConstraint(const CentroidalModelPinocchioMapping& mapping, PinocchioGeometryInterface pinocchioGeometryInterface, scalar_t minimumDistance)`: Forwards to `ocs2::SelfCollisionConstraint`, which evaluates $d_k(q) - d_{\min} \ge 0$ for each collision pair $k$.
- `~LeggedSelfCollisionConstraint() override = default`; `LeggedSelfCollisionConstraint(const LeggedSelfCollisionConstraint& other) = default`; `clone() const override` → `LeggedSelfCollisionConstraint*`.
- `getPinocchioInterface(const PreComputation& preComputation) const override` → `const PinocchioInterface&`: Returns the precomputation's Pinocchio interface (so `forwardKinematics` is already done).

### LeggedRobotStateInputQuadraticCost

State-input tracking cost used for intermediate times. Near-copy of `ocs2_legged_robot` (Farshidian, 2021).

**Declaration:** `class LeggedRobotStateInputQuadraticCost final : public QuadraticStateInputCost` (namespace `ocs2::legged_robot`)

**File:** [LeggedRobotQuadraticTrackingCost.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/cost/LeggedRobotQuadraticTrackingCost.h)

- `LeggedRobotStateInputQuadraticCost(matrix_t Q, matrix_t R, CentroidalModelInfo info, const SwitchedModelReferenceManager& referenceManager)`: Stores weights and a non-owning reference-manager pointer.
- `clone() const override` → `LeggedRobotStateInputQuadraticCost*`; copy constructor private and defaulted.
- [`getStateInputDeviation(scalar_t time, const vector_t& state, const vector_t& input, const TargetTrajectories& targetTrajectories) const override`](#leggedrobotstateinputquadraticcostgetstateinputdeviation) → `std::pair<vector_t, vector_t>` (private): Returns the state and input deviations.
- Private: `info_` (`const CentroidalModelInfo`), `referenceManagerPtr_` (`const SwitchedModelReferenceManager*`).

### LeggedRobotStateQuadraticCost

State tracking cost used for the final time. Declared in the same header; `LeggedInterface` never adds it to the problem.

**Declaration:** `class LeggedRobotStateQuadraticCost final : public QuadraticStateCost` (namespace `ocs2::legged_robot`)

**File:** [LeggedRobotQuadraticTrackingCost.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/cost/LeggedRobotQuadraticTrackingCost.h)

- `LeggedRobotStateQuadraticCost(matrix_t Q, CentroidalModelInfo info, const SwitchedModelReferenceManager& referenceManager)`.
- `clone() const override` → `LeggedRobotStateQuadraticCost*`.
- `getStateDeviation(scalar_t time, const vector_t& state, const TargetTrajectories& targetTrajectories) const override` → `vector_t` (private): Returns $\mathbf{x} - \mathbf{x}^{\mathrm{ref}}(t)$; the local `contactFlags` it computes is unused.

### LeggedRobotInitializer

Provides the initial input and state guess for the solver. Near-copy of `ocs2_legged_robot` (Farshidian, 2021).

**Declaration:** `class LeggedRobotInitializer final : public Initializer` (namespace `ocs2::legged_robot`)

**Files:** [LeggedRobotInitializer.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/initialization/LeggedRobotInitializer.h), [LeggedRobotInitializer.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/initialization/LeggedRobotInitializer.cpp)

- `LeggedRobotInitializer(CentroidalModelInfo info, const SwitchedModelReferenceManager& referenceManager, bool extendNormalizedMomentum = false)`: If `extendNormalizedMomentum` is true, it extrapolates the normalized momenta; otherwise sets them to zero. `LeggedInterface` passes `true`.
- `~LeggedRobotInitializer() override = default`; `clone() const override` → `LeggedRobotInitializer*`; copy constructor private and defaulted.
- [`compute(scalar_t time, const vector_t& state, scalar_t nextTime, vector_t& input, vector_t& nextState) override`](#leggedrobotinitializercompute) → `void`.
- Private: `info_` (`const CentroidalModelInfo`), `referenceManagerPtr_` (`const SwitchedModelReferenceManager*`), `extendNormalizedMomentum_` (`const bool`).

## Functions

### Shared symbols

Used throughout the sections below, for the 12-joint, 4-foot robots configured in `legged_controllers/config/*/task.info` (`centroidalModelType 0`, full centroidal dynamics).

- $n_c = 4$: `info.numThreeDofContacts`; $n_j = 12$: `info.actuatedDofNum`; $m$: `info.robotMass`.
- $\mathbf{x} \in \mathbb{R}^{24}$: centroidal state `state`, `stateDim = 24`.
- $\mathbf{u} \in \mathbb{R}^{24}$: input `input`, `inputDim = 24`.
- $c_i(t) \in \{0,1\}$: planned stance flag of foot $i$, `referenceManager.getContactFlags(t)[i]`.
- $\mathbf{p}_i$, $\mathbf{v}_i$: world-frame position and linear velocity of foot $i$ from `EndEffectorKinematics`.
- $z^{\mathrm{ref}}_i(t)$, $\dot z^{\mathrm{ref}}_i(t)$: swing reference, `getZpositionConstraint`, `getZvelocityConstraint`.
- $k$: `modelSettings_.positionErrorGain` (0.0 in every shipped `task.info`).

### LeggedInterface::LeggedInterface

Checks the input files and loads the solver settings.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
LeggedInterface(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                bool useHardFrictionConeConstraint = false);
```

#### Parameters

- `taskFile` (`const std::string&`): Path to `task.info` (model, solver, cost, constraint, WBC and filter settings).
- `urdfFile` (`const std::string&`): Path to the generated URDF (`/tmp/legged_control/<robot_type>.urdf`).
- `referenceFile` (`const std::string&`): Path to `reference.info` (gait schedule, default joint state, COM height).
- `useHardFrictionConeConstraint` (`bool`, default `false`): Adds the friction cone as an inequality constraint instead of a soft barrier.

#### Exceptions

- `std::invalid_argument`: Any of the three files does not exist.
- Exceptions of `loadData` / `boost::property_tree` when a settings block is malformed (propagated).

#### Algorithmic Pseudocode

```text
foreach file in (taskFile, urdfFile, referenceFile)
    if file does not exist
        throw invalid_argument

read legged_robot_interface.verbose from taskFile
modelSettings_   = loadModelSettings(taskFile, "model_settings")
mpcSettings_     = mpc::loadSettings(taskFile, "mpc")
ddpSettings_     = ddp::loadSettings(taskFile, "ddp")
sqpSettings_     = sqp::loadSettings(taskFile, "sqp")
ipmSettings_     = ipm::loadSettings(taskFile, "ipm")
rolloutSettings_ = rollout::loadSettings(taskFile, "rollout")
```

### LeggedInterface::setupOptimalControlProblem

Builds the model, reference manager, optimal control problem, rollout and initializer.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
virtual void setupOptimalControlProblem(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                        bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Task file path.
- `urdfFile` (`const std::string&`): URDF path.
- `referenceFile` (`const std::string&`): Reference file path.
- `verbose` (`bool`): Prints the loaded parameters.

#### Exceptions

- Exceptions of the callees (`setupModel`, `loadEigenMatrix`, `loadGaitSchedule`, CppAD code generation, `PinocchioGeometryInterface`) are propagated.

#### Mathematical Formulation

The assembled problem is solved by `SqpMpc` (multiple shooting, `sqp.dt` = 0.015 s, horizon `mpc.timeHorizon` = 1.0 s).

**State** (`centroidal_model` layout)

$$
\mathbf{x} = \begin{bmatrix} \mathbf{h}_{\mathrm{com}}/m \\ \mathbf{q}_b \\ \mathbf{q}_j \end{bmatrix} \in \mathbb{R}^{6 + 6 + 12}
$$

- $\mathbf{h}_{\mathrm{com}}/m$: normalized centroidal momentum (linear part = COM velocity, then angular momentum / mass).
- $\mathbf{q}_b = (\mathbf{p}_b, \theta_z, \theta_y, \theta_x)$: base position and ZYX Euler angles.
- $\mathbf{q}_j$: joint angles, order LF, LH, RF, RH × (HAA, HFE, KFE).

**Input**

$$
\mathbf{u} = \begin{bmatrix} \mathbf{f}_c \\ \mathbf{v}_j \end{bmatrix} \in \mathbb{R}^{12 + 12}
$$

- $\mathbf{f}_c = (\mathbf{f}_1, \ldots, \mathbf{f}_4)$: world-frame contact forces; $\mathbf{v}_j$: joint velocities.

**Dynamics** (`LeggedRobotDynamicsAD`, implemented in `ocs2_legged_robot` / `ocs2_centroidal_model`, not in this package)

$$
\frac{d}{dt}\left(\frac{\mathbf{h}_{\mathrm{com}}}{m}\right) = \begin{bmatrix} \mathbf{g} + \frac{1}{m}\sum_i \mathbf{f}_i \\ \frac{1}{m}\sum_i (\mathbf{p}_i - \mathbf{p}_{\mathrm{com}}) \times \mathbf{f}_i \end{bmatrix}
$$

$$
\dot{\mathbf{q}}_b = \mathbf{A}_b^{-1}\left(\mathbf{h}_{\mathrm{com}} - \mathbf{A}_j \mathbf{v}_j\right)
$$

$$
\dot{\mathbf{q}}_j = \mathbf{v}_j
$$

- $\mathbf{A} = [\mathbf{A}_b\ \mathbf{A}_j]$: centroidal momentum matrix, with Euler-angle-rate base coordinates.

**Cost** (`"baseTrackingCost"`, see [`getBaseTrackingCost`](#leggedinterfacegetbasetrackingcost); no final-time cost is added)

$$
J = \int_{t_0}^{t_0+T} \tfrac{1}{2}\,\|\mathbf{x} - \mathbf{x}^{\mathrm{ref}}(t)\|^2_{\mathbf{Q}} + \tfrac{1}{2}\,\|\mathbf{u} - \mathbf{u}^{\mathrm{wc}}(t)\|^2_{\mathbf{R}}\, dt
$$

**Stance foot** ($c_i = 1$): friction cone (soft, [`FrictionConeConstraint`](#frictionconeconstraintgetvalue)) and zero foot velocity

$$
\mu\, f_{i,z} - \sqrt{f_{i,x}^2 + f_{i,y}^2 + \varepsilon} \ge 0
$$

$$
\mathbf{v}_i = \mathbf{0}
$$

**Swing foot** ($c_i = 0$): zero force and vertical velocity tracking

$$
\mathbf{f}_i = \mathbf{0}
$$

$$
v_{i,z} - \dot z^{\mathrm{ref}}_i(t) + k\,(p_{i,z} - z^{\mathrm{ref}}_i(t)) = 0
$$

**Self-collision** (soft state constraint, all times)

$$
d_k(\mathbf{q}) - d_{\min} \ge 0
$$

Soft constraints enter the cost through the relaxed log barrier (`RelaxedBarrierPenalty`, parameters $\mu_b$ = `mu`, $\delta$ = `delta`)

$$
p(h) = \begin{cases} -\mu_b \ln h & h > \delta \\ \mu_b \left( \tfrac{1}{2}\left(\left(\tfrac{h - 2\delta}{\delta}\right)^2 - 1\right) - \ln\delta \right) & h \le \delta \end{cases}
$$

#### Algorithmic Pseudocode

```text
setupModel(...)                         // pinocchioInterfacePtr_, centroidalModelInfo_
initialState_ = zeros(stateDim); load "initialState" from taskFile
setupReferenceManager(...)              // swing planner + gait schedule

problemPtr_ = new OptimalControlProblem
problemPtr_.dynamicsPtr = LeggedRobotDynamicsAD(pinocchio, info, "dynamics", modelSettings_)
problemPtr_.costPtr.add("baseTrackingCost", getBaseTrackingCost(taskFile, info))

frictionCoefficient, barrierPenaltyConfig = loadFrictionConeSettings(taskFile)
for i in 0 .. numThreeDofContacts - 1
    footName = modelSettings_.contactNames3DoF[i]
    eeKinematics = getEeKinematicsPtr({footName}, footName)    // CppAD
    if useHardFrictionConeConstraint_
        inequalityConstraintPtr.add(footName + "_frictionCone", FrictionConeConstraint)
    else
        softConstraintPtr.add(footName + "_frictionCone", soft FrictionConeConstraint)
    equalityConstraintPtr.add(footName + "_zeroForce", ZeroForceConstraint)
    equalityConstraintPtr.add(footName + "_zeroVelocity", getZeroVelocityConstraint(eeKinematics, i))
    equalityConstraintPtr.add(footName + "_normalVelocity", NormalVelocityConstraintCppAd)

stateSoftConstraintPtr.add("selfCollision", getSelfCollisionConstraint(..., "selfCollision"))
setupPreComputation(...)
rolloutPtr_ = TimeTriggeredRollout(dynamics, rolloutSettings_)
initializerPtr_ = LeggedRobotInitializer(info, referenceManager, extendNormalizedMomentum = true)
```

#### Diagram

```mermaid
flowchart LR
    T[task.info] --> M[setupModel]
    U[URDF] --> M
    R[reference.info] --> RM[setupReferenceManager]
    M --> P[OptimalControlProblem]
    RM --> P
    P --> D[LeggedRobotDynamicsAD]
    P --> C[baseTrackingCost]
    P --> K[per-foot constraints]
    P --> S[selfCollision]
    P --> PC[LeggedRobotPreComputation]
    P --> RO[TimeTriggeredRollout]
    RM --> I[LeggedRobotInitializer]
```

#### Assumptions and Limitations

- Constraint activity follows the **planned** mode schedule, not measured contact.
- `legged_controllers` constructs `LeggedInterface` with three arguments, so the friction cone is always soft.
- The friction cone assumes a horizontal surface (`t_R_w` = identity) and the swing planner assumes terrain height 0.

### LeggedInterface::setupModel

Creates the Pinocchio interface and the centroidal model information.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
virtual void setupModel(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile, bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Supplies `centroidalModelType`.
- `urdfFile` (`const std::string&`): URDF loaded with a free-flyer root and `modelSettings_.jointNames`.
- `referenceFile` (`const std::string&`): Supplies `defaultJointState` (size `nq - 6`).
- `verbose` (`bool`): Unused.

#### Algorithmic Pseudocode

```text
pinocchioInterfacePtr_ = centroidal_model::createPinocchioInterface(urdfFile, modelSettings_.jointNames)
centroidalModelInfo_ = centroidal_model::createCentroidalModelInfo(
    pinocchio, loadCentroidalType(taskFile), loadDefaultJointState(nq - 6, referenceFile),
    modelSettings_.contactNames3DoF, modelSettings_.contactNames6DoF)
```

### LeggedInterface::setupReferenceManager

Creates the swing planner and the switched-model reference manager.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
virtual void setupReferenceManager(const std::string& taskFile, const std::string& urdfFile, const std::string& referenceFile,
                                   bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Supplies `swing_trajectory_config`.
- `urdfFile` (`const std::string&`): Unused.
- `referenceFile` (`const std::string&`): Supplies the gait schedule.
- `verbose` (`bool`): Prints the loaded settings.

#### Algorithmic Pseudocode

```text
swingTrajectoryPlanner = SwingTrajectoryPlanner(loadSwingTrajectorySettings(taskFile, "swing_trajectory_config"), 4)
referenceManagerPtr_ = SwitchedModelReferenceManager(loadGaitSchedule(referenceFile), swingTrajectoryPlanner)
```

### LeggedInterface::loadGaitSchedule

Loads the initial mode schedule and default gait template.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
std::shared_ptr<GaitSchedule> loadGaitSchedule(const std::string& file, bool verbose) const;
```

#### Parameters

- `file` (`const std::string&`): Reference file with `initialModeSchedule` and `defaultModeSequenceTemplate`.
- `verbose` (`bool`): Prints both schedules.

#### Returns

- `std::shared_ptr<GaitSchedule>`: Schedule built from the initial schedule, default template and `modelSettings_.phaseTransitionStanceTime`.

#### Mathematical Formulation

**Event phases of the default gait** (the `defaultGait` lambda; computed but not used)

$$
\phi_k = \frac{t_k}{t_{\mathrm{end}}}, \quad k = 1, \ldots, K-1
$$

- $t_k$: `defaultModeSequenceTemplate.switchingTimes[k]`; $t_{\mathrm{end}}$: its last entry (`gait.duration`).

#### Assumptions and Limitations

- The local `defaultGait` is constructed and then discarded; only the template is passed to `GaitSchedule`.

### LeggedInterface::initializeInputCostWeight

Maps the task-space input weight to joint-velocity space.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
matrix_t initializeInputCostWeight(const std::string& taskFile, const CentroidalModelInfo& info);
```

#### Parameters

- `taskFile` (`const std::string&`): Supplies `R` (`inputDim` × `inputDim`).
- `info` (`const CentroidalModelInfo&`): Dimensions.

#### Returns

- `matrix_t` (`inputDim` × `inputDim`): `R` with its joint-velocity block replaced.

#### Mathematical Formulation

**Base-to-feet Jacobian at the initial state**

$$
\mathbf{J}_{bf} = \begin{bmatrix} \mathbf{J}_{1,\,v_j} \\ \vdots \\ \mathbf{J}_{4,\,v_j} \end{bmatrix} \in \mathbb{R}^{12 \times 12}
$$

- $\mathbf{J}_{i,\,v_j}$: translational rows, joint columns of the `LOCAL_WORLD_ALIGNED` frame Jacobian of foot $i$ at $\mathbf{q}$ = `getGeneralizedCoordinates(initialState_)`.

**Joint-velocity weight**

$$
\mathbf{R}_{v_j} = \mathbf{J}_{bf}^{\top}\, \mathbf{R}^{\mathrm{task}}_{v}\, \mathbf{J}_{bf}
$$

- $\mathbf{R}^{\mathrm{task}}_{v}$: lower-right $12 \times 12$ block of `R` (foot velocity weights).

#### Preconditions

- `initialState_` is loaded (it is, in `setupOptimalControlProblem`, before `getBaseTrackingCost`).

### LeggedInterface::getBaseTrackingCost

Builds the quadratic tracking cost.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
std::unique_ptr<StateInputCost> getBaseTrackingCost(const std::string& taskFile, const CentroidalModelInfo& info, bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Supplies `Q` and `R`.
- `info` (`const CentroidalModelInfo&`): Dimensions.
- `verbose` (`bool`): Prints `Q` and the mapped `R`.

#### Returns

- `std::unique_ptr<StateInputCost>`: A [`LeggedRobotStateInputQuadraticCost`](#leggedrobotstateinputquadraticcost) with `Q` and [`initializeInputCostWeight`](#leggedinterfaceinitializeinputcostweight).

### LeggedInterface::loadFrictionConeSettings

Loads the friction coefficient and barrier penalty.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
static std::pair<scalar_t, RelaxedBarrierPenalty::Config> loadFrictionConeSettings(const std::string& taskFile, bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Supplies `frictionConeSoftConstraint.{frictionCoefficient, mu, delta}`.
- `verbose` (`bool`): Prints the values.

#### Returns

- `std::pair<scalar_t, RelaxedBarrierPenalty::Config>`: Friction coefficient (default 1.0 if absent) and barrier `{mu, delta}`.

### LeggedInterface::getEeKinematicsPtr

Creates CppAD-generated foot kinematics.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
std::unique_ptr<EndEffectorKinematics<scalar_t>> getEeKinematicsPtr(const std::vector<std::string>& footNames,
                                                                    const std::string& modelName);
```

#### Parameters

- `footNames` (`const std::vector<std::string>&`): End-effector frame names (one foot per call here).
- `modelName` (`const std::string&`): Name of the generated CppAD library (in `modelSettings_.modelFolderCppAd`).

#### Returns

- `std::unique_ptr<EndEffectorKinematics<scalar_t>>`: A `PinocchioEndEffectorKinematicsCppAd` whose velocity callback runs `updateCentroidalDynamics` on $\mathbf{q}$ from the state.

#### Side Effects

- Generates or loads compiled CppAD libraries (`recompileLibrariesCppAd`).

### LeggedInterface::getZeroVelocityConstraint

Creates the stance-foot zero-velocity constraint.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
std::unique_ptr<StateInputConstraint> getZeroVelocityConstraint(const EndEffectorKinematics<scalar_t>& eeKinematics,
                                                                size_t contactPointIndex);
```

#### Parameters

- `eeKinematics` (`const EndEffectorKinematics<scalar_t>&`): Kinematics of the foot.
- `contactPointIndex` (`size_t`): Foot index.

#### Returns

- `std::unique_ptr<StateInputConstraint>`: A [`ZeroVelocityConstraintCppAd`](#zerovelocityconstraintcppad) with `b = 0`, `Av = I_3`, and, when $k \neq 0$, `Ax` = zeros with `Ax(2,2)` = $k$.

#### Mathematical Formulation

**Stance-foot constraint**

$$
\mathbf{v}_i + \begin{bmatrix} 0 \\ 0 \\ k\, p_{i,z} \end{bmatrix} = \mathbf{0}
$$

### LeggedInterface::getSelfCollisionConstraint

Creates the geometry interface and the soft self-collision constraint.

**Files:** [LeggedInterface.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedInterface.h), [LeggedInterface.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedInterface.cpp)

**Declaration:**

```cpp
std::unique_ptr<StateCost> getSelfCollisionConstraint(const PinocchioInterface& pinocchioInterface, const std::string& taskFile,
                                                      const std::string& prefix, bool verbose);
```

#### Parameters

- `pinocchioInterface` (`const PinocchioInterface&`): Model whose collision geometry is used.
- `taskFile` (`const std::string&`): Supplies `<prefix>.{mu, delta, minimumDistance, collisionObjectPairs, collisionLinkPairs}`.
- `prefix` (`const std::string&`): Block name (`"selfCollision"`).
- `verbose` (`bool`): Prints the settings and pair count.

#### Returns

- `std::unique_ptr<StateCost>`: `StateSoftConstraint(LeggedSelfCollisionConstraint, RelaxedBarrierPenalty{mu, delta})`; defaults `mu` = 1e-2, `delta` = 1e-3, `minimumDistance` = 0.0.

#### Side Effects

- Sets `geometryInterfacePtr_` (used by `LeggedSelfCollisionVisualization` in `legged_controllers`).

### LeggedRobotPreComputation::request

Updates the cached normal-velocity configs and Pinocchio data.

**Files:** [LeggedRobotPreComputation.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/LeggedRobotPreComputation.h), [LeggedRobotPreComputation.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/LeggedRobotPreComputation.cpp)

**Declaration:**

```cpp
void request(RequestSet request, scalar_t t, const vector_t& x, const vector_t& u) override;
```

#### Parameters

- `request` (`RequestSet`): Requested quantities (`Cost`, `Constraint`, `SoftConstraint`, `Approximation`).
- `t` (`scalar_t`): Time [s].
- `x` (`const vector_t&`): State, size 24.
- `u` (`const vector_t&`): Input, size 24.

#### Mathematical Formulation

**Normal-velocity constraint coefficients of foot $i$** (when `Constraint` is requested)

$$
\mathbf{A}_v = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}
$$

$$
b = -\dot z^{\mathrm{ref}}_i(t) - k\, z^{\mathrm{ref}}_i(t)
$$

$$
\mathbf{A}_x = \begin{bmatrix} 0 & 0 & k \end{bmatrix} \quad (\text{only if } k \neq 0)
$$

#### Algorithmic Pseudocode

```text
if request contains none of Cost, Constraint, SoftConstraint
    return

if request contains Constraint
    foreach foot i
        set eeNormalVelConConfigs_[i] from the equations above

q = mappingPtr_.getPinocchioJointPosition(x)
if request contains Approximation
    forwardKinematics(q); updateFramePlacements; updateGlobalPlacements; computeJointJacobians
    updateCentroidalDynamics(q)
    v = mappingPtr_.getPinocchioJointVelocity(x, u)
    updateCentroidalDynamicsDerivatives(q, v)
else
    forwardKinematics(q); updateFramePlacements
```

### SwitchedModelReferenceManager::getContactFlags

Returns the planned stance flags at a time.

**Files:** [SwitchedModelReferenceManager.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/SwitchedModelReferenceManager.h), [SwitchedModelReferenceManager.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/SwitchedModelReferenceManager.cpp)

**Declaration:**

```cpp
contact_flag_t getContactFlags(scalar_t time) const;
```

#### Parameters

- `time` (`scalar_t`): Query time [s].

#### Returns

- `contact_flag_t` (`std::array<bool, 4>`): `modeNumber2StanceLeg(getModeSchedule().modeAtTime(time))`.

### SwitchedModelReferenceManager::modifyReferences

Regenerates the mode schedule and swing trajectories for the new horizon.

**Files:** [SwitchedModelReferenceManager.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/SwitchedModelReferenceManager.h), [SwitchedModelReferenceManager.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/SwitchedModelReferenceManager.cpp)

**Declaration:**

```cpp
void modifyReferences(scalar_t initTime, scalar_t finalTime, const vector_t& initState, TargetTrajectories& targetTrajectories,
                      ModeSchedule& modeSchedule) override;
```

#### Parameters

- `initTime` (`scalar_t`): Horizon start $t_0$ [s].
- `finalTime` (`scalar_t`): Horizon end $t_f$ [s].
- `initState` (`const vector_t&`): Unused.
- `targetTrajectories` (`TargetTrajectories&`): Unmodified.
- `modeSchedule` (`ModeSchedule&`): Output schedule.

#### Mathematical Formulation

**Schedule window**

$$
[\,t_0 - T,\; t_f + T\,], \quad T = t_f - t_0
$$

#### Algorithmic Pseudocode

```text
timeHorizon = finalTime - initTime
modeSchedule = gaitSchedulePtr_.getModeSchedule(initTime - timeHorizon, finalTime + timeHorizon)
terrainHeight = 0.0
swingTrajectoryPtr_.update(modeSchedule, terrainHeight)
```

#### Assumptions and Limitations

- Flat ground at height 0; no perception input.

### SwingTrajectoryPlanner::update (terrain height)

Plans swings on flat terrain of a single height.

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

**Declaration:**

```cpp
void update(const ModeSchedule& modeSchedule, scalar_t terrainHeight);
```

#### Parameters

- `modeSchedule` (`const ModeSchedule&`): Mode sequence and event times.
- `terrainHeight` (`scalar_t`): Ground height [m], world frame.

#### Exceptions

- `std::runtime_error`: Propagated from [`checkThatIndicesAreValid`](#swingtrajectoryplannercheckthatindicesarevalid).

#### Algorithmic Pseudocode

```text
fill every foot's lift-off and touch-down height sequence with terrainHeight (one entry per phase)
update(modeSchedule, liftOffHeightSequence, touchDownHeightSequence)
```

### SwingTrajectoryPlanner::update (lift-off and touch-down heights)

Plans swings with per-phase lift-off and touch-down heights.

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

**Declaration:**

```cpp
void update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence,
            const feet_array_t<scalar_array_t>& touchDownHeightSequence);
```

#### Parameters

- `modeSchedule` (`const ModeSchedule&`): Mode sequence and event times.
- `liftOffHeightSequence` (`const feet_array_t<scalar_array_t>&`): Per foot, per phase lift-off height [m].
- `touchDownHeightSequence` (`const feet_array_t<scalar_array_t>&`): Per foot, per phase touch-down height [m].

#### Exceptions

- `std::runtime_error`: Propagated from [`checkThatIndicesAreValid`](#swingtrajectoryplannercheckthatindicesarevalid).

#### Mathematical Formulation

**Maximum height of phase $p$, foot $j$**

$$
h^{\max}_{j,p} = \max\left(h^{\mathrm{lo}}_{j,p},\; h^{\mathrm{td}}_{j,p}\right)
$$

Then forwards to the [four-argument overload](#swingtrajectoryplannerupdate-with-maximum-heights).

### SwingTrajectoryPlanner::update (with maximum heights)

Builds one cubic-spline CPG per foot and phase.

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

**Declaration:**

```cpp
void update(const ModeSchedule& modeSchedule, const feet_array_t<scalar_array_t>& liftOffHeightSequence,
            const feet_array_t<scalar_array_t>& touchDownHeightSequence, const feet_array_t<scalar_array_t>& maxHeightSequence);
```

#### Parameters

- `modeSchedule` (`const ModeSchedule&`): Mode sequence and event times.
- `liftOffHeightSequence` (`const feet_array_t<scalar_array_t>&`): Lift-off heights [m].
- `touchDownHeightSequence` (`const feet_array_t<scalar_array_t>&`): Touch-down heights [m].
- `maxHeightSequence` (`const feet_array_t<scalar_array_t>&`): Base heights for the apex [m].

#### Exceptions

- `std::runtime_error`: A swing phase has no preceding stance (undefined lift-off) or reaches the last phase (undefined touch-down).

#### Mathematical Formulation

**Swing scaling** (`swingTrajectoryScaling`)

$$
s = \min\left(1,\; \frac{t_{\mathrm{td}} - t_{\mathrm{lo}}}{T_{\mathrm{scale}}}\right)
$$

- $t_{\mathrm{lo}}$ = `eventTimes[swingStartIndex]`, $t_{\mathrm{td}}$ = `eventTimes[swingFinalIndex]`, $T_{\mathrm{scale}}$ = `config_.swingTimeScale`.

**Spline nodes of a swing phase** (`CubicSpline::Node{time, position, velocity}`)

$$
\mathrm{liftOff} = \left(t_{\mathrm{lo}},\; h^{\mathrm{lo}}_{j,p},\; s\, \dot z_{\mathrm{lo}}\right)
$$

$$
\mathrm{touchDown} = \left(t_{\mathrm{td}},\; h^{\mathrm{td}}_{j,p},\; s\, \dot z_{\mathrm{td}}\right)
$$

$$
z_{\mathrm{mid}} = h^{\max}_{j,p} + s\, h_{\mathrm{sw}}
$$

- $\dot z_{\mathrm{lo}}$ = `liftOffVelocity`, $\dot z_{\mathrm{td}}$ = `touchDownVelocity`, $h_{\mathrm{sw}}$ = `swingHeight`. `SplineCpg(liftOff, midHeight, touchDown)` joins two cubic segments through $z_{\mathrm{mid}}$ at the mid time (implemented in `ocs2_legged_robot`).

**Stance phase**: a constant spline from $(0, h^{\mathrm{lo}}_{j,p}, 0)$ to $(1, h^{\mathrm{lo}}_{j,p}, 0)$ with mid height $h^{\mathrm{lo}}_{j,p}$.

#### Algorithmic Pseudocode

```text
contactFlags = extractContactFlags(modeSequence)          // per foot, per phase
foreach foot j
    startIdx[j], finalIdx[j] = updateFootSchedule(contactFlags[j])

foreach foot j
    clear feetHeightTrajectories_[j]
    foreach phase p
        if foot j swings in phase p
            checkThatIndicesAreValid(j, p, startIdx[j][p], finalIdx[j][p], modeSequence)
            compute s, liftOff, touchDown, midHeight
            append SplineCpg(liftOff, midHeight, touchDown)
        else
            append constant SplineCpg at lift-off height
    feetHeightTrajectoriesEvents_[j] = eventTimes
```

### SwingTrajectoryPlanner::findIndex

Finds the lift-off and touch-down event indices of a swing phase.

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

**Declaration:**

```cpp
static std::pair<int, int> findIndex(size_t index, const std::vector<bool>& contactFlagStock);
```

#### Parameters

- `index` (`size_t`): Phase index.
- `contactFlagStock` (`const std::vector<bool>&`): Stance flag of one foot for every phase.

#### Returns

- `std::pair<int, int>`: `{0, 0}` for a stance phase; otherwise `{startTimesIndex, finalTimesIndex}`, where `eventTimes[startTimesIndex]` is the lift-off time (−1 if no earlier stance) and `eventTimes[finalTimesIndex]` the touch-down time (`numPhases - 1` if no later stance).

#### Algorithmic Pseudocode

```text
if contactFlagStock[index]
    return 0, 0

startTimesIndex = -1
for ip = index - 1 down to 0
    if contactFlagStock[ip]
        startTimesIndex = ip; stop

finalTimesIndex = numPhases - 1
for ip = index + 1 to numPhases - 1
    if contactFlagStock[ip]
        finalTimesIndex = ip - 1; stop

return startTimesIndex, finalTimesIndex
```

### SwingTrajectoryPlanner::checkThatIndicesAreValid

Throws when a swing has no defined lift-off or touch-down.

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

**Declaration:**

```cpp
static void checkThatIndicesAreValid(int leg, int index, int startIndex, int finalIndex, const std::vector<size_t>& phaseIDsStock);
```

#### Parameters

- `leg` (`int`): Foot index.
- `index` (`int`): Phase index.
- `startIndex` (`int`): Lift-off event index.
- `finalIndex` (`int`): Touch-down event index.
- `phaseIDsStock` (`const std::vector<size_t>&`): Mode sequence (printed on failure).

#### Exceptions

- `std::runtime_error`: `startIndex < 0` ("The time of take-off for the first swing … is not defined.").
- `std::runtime_error`: `finalIndex >= numSubsystems - 1` ("The time of touch-down for the last swing … is not defined.").

#### Side Effects

- Prints the mode sequence to `std::cerr` before throwing.

### loadSwingTrajectorySettings

Loads a `SwingTrajectoryPlanner::Config` from an `.info` file.

**Files:** [SwingTrajectoryPlanner.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/SwingTrajectoryPlanner.h), [SwingTrajectoryPlanner.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/SwingTrajectoryPlanner.cpp)

**Declaration:**

```cpp
SwingTrajectoryPlanner::Config loadSwingTrajectorySettings(const std::string& fileName,
                                                           const std::string& fieldName = "swing_trajectory_config", bool verbose = true);
```

#### Parameters

- `fileName` (`const std::string&`): `.info` file path.
- `fieldName` (`const std::string&`, default `"swing_trajectory_config"`): Block name.
- `verbose` (`bool`, default `true`): Prints the values.

#### Returns

- `SwingTrajectoryPlanner::Config`: `liftOffVelocity`, `touchDownVelocity`, `swingHeight`, `swingTimeScale`; struct defaults kept for missing keys.

#### Exceptions

- `boost::property_tree::info_parser_error`: The file cannot be read or parsed.

### EndEffectorLinearConstraint::EndEffectorLinearConstraint

Clones the kinematics and stores the coefficients.

**Files:** [EndEffectorLinearConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/EndEffectorLinearConstraint.h), [EndEffectorLinearConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/EndEffectorLinearConstraint.cpp)

**Declaration:**

```cpp
EndEffectorLinearConstraint(const EndEffectorKinematics<scalar_t>& endEffectorKinematics, size_t numConstraints,
                            Config config = Config());
```

#### Parameters

- `endEffectorKinematics` (`const EndEffectorKinematics<scalar_t>&`): The kinematic interface to the target end-effector.
- `numConstraints` (`size_t`): The number of constraints {1, 2, 3}.
- `config` (`Config`, default empty): The constraint coefficients.

#### Exceptions

- `std::runtime_error`: The kinematics has more or fewer than one end-effector.

### EndEffectorLinearConstraint::getValue

Evaluates the linear end-effector constraint.

**Files:** [EndEffectorLinearConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/EndEffectorLinearConstraint.h), [EndEffectorLinearConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/EndEffectorLinearConstraint.cpp)

**Declaration:**

```cpp
vector_t getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override;
```

#### Parameters

- `time` (`scalar_t`): Unused.
- `state` (`const vector_t&`): State.
- `input` (`const vector_t&`): Input.
- `preComp` (`const PreComputation&`): Unused.

#### Returns

- `vector_t` (size `numConstraints_`): $g$.

#### Mathematical Formulation

**Constraint value** (terms with empty matrices are omitted)

$$
\mathbf{g} = \mathbf{A}_x \mathbf{p}(\mathbf{x}) + \mathbf{A}_v \mathbf{v}(\mathbf{x}, \mathbf{u}) + \mathbf{b}
$$

### EndEffectorLinearConstraint::getLinearApproximation

Evaluates the constraint and its Jacobians.

**Files:** [EndEffectorLinearConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/EndEffectorLinearConstraint.h), [EndEffectorLinearConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/EndEffectorLinearConstraint.cpp)

**Declaration:**

```cpp
VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                         const PreComputation& preComp) const override;
```

#### Parameters

- `time`, `state`, `input`, `preComp`: As in [`getValue`](#endeffectorlinearconstraintgetvalue).

#### Returns

- `VectorFunctionLinearApproximation`: `f`, `dfdx`, `dfdu`.

#### Mathematical Formulation

**State Jacobian**

$$
\frac{\partial \mathbf{g}}{\partial \mathbf{x}} = \mathbf{A}_x \frac{\partial \mathbf{p}}{\partial \mathbf{x}} + \mathbf{A}_v \frac{\partial \mathbf{v}}{\partial \mathbf{x}}
$$

**Input Jacobian**

$$
\frac{\partial \mathbf{g}}{\partial \mathbf{u}} = \mathbf{A}_v \frac{\partial \mathbf{v}}{\partial \mathbf{u}}
$$

### FrictionConeConstraint::getValue

Evaluates the regularized friction cone for one foot.

**Files:** [FrictionConeConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/FrictionConeConstraint.h), [FrictionConeConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/FrictionConeConstraint.cpp)

**Declaration:**

```cpp
vector_t getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override;
```

#### Parameters

- `time` (`scalar_t`), `state` (`const vector_t&`), `preComp` (`const PreComputation&`): Unused.
- `input` (`const vector_t&`): Input; force of foot `contactPointIndex_` read with `centroidal_model::getContactForces`.

#### Returns

- `vector_t` (size 1): $h$.

#### Mathematical Formulation

**Local force**

$$
\mathbf{F} = {}^{t}\mathbf{R}_{w}\, \mathbf{f}_i
$$

**Cone value** (`coneConstraint`)

$$
h = \mu\,(F_z + f_g) - \sqrt{F_x^2 + F_y^2 + \varepsilon}
$$

- ${}^{t}\mathbf{R}_{w}$ = `t_R_w` (identity), $\mu$ = `frictionCoefficient`, $f_g$ = `gripperForce` (0), $\varepsilon$ = `regularization` (25.0 [N²]). With $F_x = F_y = 0$, $h = 0$ at $F_z = \sqrt{\varepsilon}/\mu$, a parabolic safety margin.

### FrictionConeConstraint::getLinearApproximation

Evaluates the cone and its input Jacobian.

**Files:** [FrictionConeConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/FrictionConeConstraint.h), [FrictionConeConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/FrictionConeConstraint.cpp)

**Declaration:**

```cpp
VectorFunctionLinearApproximation getLinearApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                         const PreComputation& preComp) const override;
```

#### Parameters

- As in [`getValue`](#frictionconeconstraintgetvalue).

#### Returns

- `VectorFunctionLinearApproximation`: `f` = $h$, `dfdx` = 0 (1 × `stateDim`), `dfdu` with the gradient in columns $3i \ldots 3i+2$.

#### Mathematical Formulation

**Local gradient** (`computeConeLocalDerivatives`, $n_t = \sqrt{F_x^2 + F_y^2 + \varepsilon}$)

$$
\frac{\partial h}{\partial \mathbf{F}} = \begin{bmatrix} -F_x / n_t & -F_y / n_t & \mu \end{bmatrix}
$$

**Input gradient** (`computeConeConstraintDerivatives`)

$$
\frac{\partial h}{\partial \mathbf{f}_i} = \frac{\partial h}{\partial \mathbf{F}}\, {}^{t}\mathbf{R}_{w}
$$

### FrictionConeConstraint::getQuadraticApproximation

Adds the shifted Hessians to the linear approximation.

**Files:** [FrictionConeConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/FrictionConeConstraint.h), [FrictionConeConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/FrictionConeConstraint.cpp)

**Declaration:**

```cpp
VectorFunctionQuadraticApproximation getQuadraticApproximation(scalar_t time, const vector_t& state, const vector_t& input,
                                                               const PreComputation& preComp) const override;
```

#### Parameters

- As in [`getValue`](#frictionconeconstraintgetvalue).

#### Returns

- `VectorFunctionQuadraticApproximation`: The linear terms plus `dfdxx` = $-\epsilon I$, `dfduu` (below), `dfdux` = 0.

#### Mathematical Formulation

**Local Hessian**

$$
\frac{\partial^2 h}{\partial \mathbf{F}^2} = \frac{1}{n_t^3}\begin{bmatrix} -(F_y^2 + \varepsilon) & F_x F_y & 0 \\ F_x F_y & -(F_x^2 + \varepsilon) & 0 \\ 0 & 0 & 0 \end{bmatrix}
$$

**Input Hessian with diagonal shift**

$$
\frac{\partial^2 h}{\partial \mathbf{u}^2} = \mathbf{E}_i^{\top}\, {}^{t}\mathbf{R}_{w}^{\top} \frac{\partial^2 h}{\partial \mathbf{F}^2}\, {}^{t}\mathbf{R}_{w}\, \mathbf{E}_i - \epsilon\, \mathbf{I}
$$

- $\mathbf{E}_i$: selects input columns $3i \ldots 3i+2$; $\epsilon$ = `hessianDiagonalShift` (1e-6). The shift keeps the quadratic approximation strictly concave for $h \ge 0$.

### FrictionConeConstraint::setSurfaceNormalInWorld

Sets the estimated terrain normal expressed in the world frame (not implemented).

**Files:** [FrictionConeConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/FrictionConeConstraint.h), [FrictionConeConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/FrictionConeConstraint.cpp)

**Declaration:**

```cpp
void setSurfaceNormalInWorld(const vector3_t& surfaceNormalInWorld);
```

#### Parameters

- `surfaceNormalInWorld` (`const vector3_t&`): Unused.

#### Exceptions

- `std::runtime_error`: Always ("setSurfaceNormalInWorld() is not implemented!"), after resetting `t_R_w` to identity.

### ZeroForceConstraint::getValue

Returns the contact force of a swing foot (constrained to zero).

**Files:** [ZeroForceConstraint.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/constraint/ZeroForceConstraint.h), [ZeroForceConstraint.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/constraint/ZeroForceConstraint.cpp)

**Declaration:**

```cpp
vector_t getValue(scalar_t time, const vector_t& state, const vector_t& input, const PreComputation& preComp) const override;
```

#### Parameters

- `input` (`const vector_t&`): Input; other parameters unused.

#### Returns

- `vector_t` (3,): $\mathbf{f}_i$ = `centroidal_model::getContactForces(input, contactPointIndex_, info_)`.

### LeggedRobotStateInputQuadraticCost::getStateInputDeviation

Returns the state and input deviations used by `QuadraticStateInputCost`.

**File:** [LeggedRobotQuadraticTrackingCost.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/cost/LeggedRobotQuadraticTrackingCost.h)

**Declaration:**

```cpp
std::pair<vector_t, vector_t> getStateInputDeviation(scalar_t time, const vector_t& state, const vector_t& input,
                                                     const TargetTrajectories& targetTrajectories) const override;
```

#### Parameters

- `time` (`scalar_t`): Time [s].
- `state` (`const vector_t&`): State.
- `input` (`const vector_t&`): Input.
- `targetTrajectories` (`const TargetTrajectories&`): Interpolated reference.

#### Returns

- `std::pair<vector_t, vector_t>`: $(\mathbf{x} - \mathbf{x}^{\mathrm{ref}}(t),\; \mathbf{u} - \mathbf{u}^{\mathrm{wc}}(t))$.

#### Mathematical Formulation

**Weight-compensating input** (`weightCompensatingInput`, `ocs2_legged_robot`; joint velocities zero)

$$
\mathbf{f}^{\mathrm{wc}}_i = \begin{cases} \dfrac{m g}{n_{\mathrm{st}}}\, \hat{\mathbf{z}} & c_i(t) = 1 \\ \mathbf{0} & c_i(t) = 0 \end{cases}
$$

- $n_{\mathrm{st}}$: number of stance feet at $t$; $\mathbf{x}^{\mathrm{ref}}(t)$ = `targetTrajectories.getDesiredState(time)`.

**Cost evaluated by the base class**

$$
l = \tfrac{1}{2}\, \delta\mathbf{x}^{\top} \mathbf{Q}\, \delta\mathbf{x} + \tfrac{1}{2}\, \delta\mathbf{u}^{\top} \mathbf{R}\, \delta\mathbf{u}
$$

### LeggedRobotInitializer::compute

Provides the initial input and next-state guess for the solver.

**Files:** [LeggedRobotInitializer.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/include/legged_interface/initialization/LeggedRobotInitializer.h), [LeggedRobotInitializer.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_interface/src/initialization/LeggedRobotInitializer.cpp)

**Declaration:**

```cpp
void compute(scalar_t time, const vector_t& state, scalar_t nextTime, vector_t& input, vector_t& nextState) override;
```

#### Parameters

- `time` (`scalar_t`): Time [s].
- `state` (`const vector_t&`): Current state.
- `nextTime` (`scalar_t`): Unused.
- `input` (`vector_t&`): Output; the weight-compensating input $\mathbf{u}^{\mathrm{wc}}(t)$.
- `nextState` (`vector_t&`): Output; `state`, with the normalized momentum zeroed if `extendNormalizedMomentum_` is false.

## Notes

- `LeggedRobotStateQuadraticCost` is declared but never added; the OCP has no terminal cost.
- Ground assumptions are hard-coded: `t_R_w` is identity (and `setSurfaceNormalInWorld` throws) and `modifyReferences` uses `terrainHeight = 0.0`, so neither the friction cone nor the swing apex adapts to terrain.
- `loadFrictionConeSettings` defaults the friction coefficient to 1.0 when the key is missing, while `setupOptimalControlProblem` initializes it to 0.7 before overwriting; the shipped `task.info` files set 0.3.
- The `defaultGait` built in `loadGaitSchedule` is unused.
- The swing planner is constructed with a hard-coded foot count of 4.
