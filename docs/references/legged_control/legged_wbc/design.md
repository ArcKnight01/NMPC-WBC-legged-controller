# Design

Formulates the whole-body control (WBC) tasks of a floating-base quadruped and solves them, once per control tick, as a weighted QP or a strict-priority hierarchy of QPs (qpOASES).

## File Structure

```text
legged_wbc/
├── design.md
├── CMakeLists.txt
├── package.xml
├── include/legged_wbc/
│   ├── Task.h
│   ├── WbcBase.h
│   ├── WeightedWbc.h
│   ├── HierarchicalWbc.h
│   └── HoQp.h
├── src/
│   ├── WbcBase.cpp
│   ├── WeightedWbc.cpp
│   ├── HierarchicalWbc.cpp
│   └── HoQp.cpp
└── test/
    └── HoQp_test.cpp
```

Dependencies ([CMakeLists.txt](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/CMakeLists.txt)): `roscpp`, `ocs2_legged_robot` (centroidal model, `PinocchioEndEffectorKinematics`, motion-phase definitions), `qpoases_catkin`, Eigen 3.3, pinocchio.

## Topics

### Classes

- [`Task`](#task): Stores one block of linear equality and inequality constraints on the WBC decision vector.
- [`WbcBase`](#wbcbase): Evaluates the measured and desired robot model and formulates every WBC task.
- [`WeightedWbc`](#weightedwbc): Solves hard constraints plus weighted soft tasks in a single QP. This is the WBC used by `legged::LeggedController`.
- [`HierarchicalWbc`](#hierarchicalwbc): Solves the same tasks in three strict priority levels with [`HoQp`](#hoqp).
- [`HoQp`](#hoqp): Solves one level of a hierarchical, null-space-projected QP with inequality slack variables.

### Namespaces

- `legged`: All symbols of this package.

## Decision Vector and Symbols

Every task is linear in the decision vector

$$
\mathbf{x} = \begin{bmatrix} \ddot{\mathbf{q}} \\ \mathbf{f} \\ \boldsymbol{\tau} \end{bmatrix} \in \mathbb{R}^{n_v + 3 n_c + n_j}
$$

with $n_v = 18$ (`info_.generalizedCoordinatesNum`), $n_c = 4$ (`info_.numThreeDofContacts`) and $n_j = 12$ (`info_.actuatedDofNum`), so `numDecisionVars_` $= 42$. The header comment writes it as $[\dot u^T, F^T, \tau^T]^T$.

- $\ddot{\mathbf{q}}$: Generalized acceleration in Pinocchio's velocity coordinates of the OCS2 centroidal mapping (base linear part, base ZYX-Euler-rate part, joints).
- $\mathbf{f} = [\mathbf{f}_1; \dots; \mathbf{f}_4]$: Contact forces in the world frame, 3 per foot.
- $\boldsymbol{\tau}$: Joint torques.
- $\mathbf{M}$, $\mathbf{h}$: Mass matrix `data.M` and nonlinear effects `data.nle` at the measured state.
- $\mathbf{J}_i$, $\dot{\mathbf{J}}_i$: Translational foot Jacobian and its time variation (`LOCAL_WORLD_ALIGNED`, top 3 rows), stacked in `j_` and `dj_` (each $12 \times 18$).
- $\mathbf{S} = [\mathbf{0}_{12\times6}\ \mathbf{I}_{12}]$: Actuation selection matrix.
- $c_i$: Contact flag of foot $i$ from the planned MPC mode (`contactFlag_` = `modeNumber2StanceLeg(mode)`), not from measured contact.

## Classes

### Task

Stores one block of linear equality and inequality constraints on the WBC decision vector: $\mathbf{A}\mathbf{x} = \mathbf{b}$ and $\mathbf{D}\mathbf{x} \le \mathbf{f}$.

**Declaration:** `class Task`

**File:** [Task.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/include/legged_wbc/Task.h)

#### Constructors

- `Task() = default`: Initializes an empty task.
- `Task(matrix_t a, vector_t b, matrix_t d, vector_t f)`: Initializes the task from its equality pair `(a, b)` and inequality pair `(d, f)`.
- `explicit Task(size_t numDecisionVars)`: Initializes a task with zero rows and `numDecisionVars` columns.

#### Public Properties

- `a_` (`matrix_t`): Equality matrix $\mathbf{A}$.
- `d_` (`matrix_t`): Inequality matrix $\mathbf{D}$.
- `b_` (`vector_t`): Equality target $\mathbf{b}$.
- `f_` (`vector_t`): Inequality upper bound $\mathbf{f}$.

#### Public Methods

- `operator+(const Task& rhs) const` → `Task`: Stacks the rows of both tasks (`[a; rhs.a]`, `[b; rhs.b]`, `[d; rhs.d]`, `[f; rhs.f]`).
- `operator*(scalar_t rhs) const` → `Task`: Scales every nonempty block by `rhs`.

#### Public Static Methods

- `static concatenateMatrices(matrix_t m1, matrix_t m2)` → `matrix_t`: Stacks two matrices vertically; returns the other matrix when one has no columns.
- `static concatenateVectors(const vector_t& v1, const vector_t& v2)` → `vector_t`: Stacks two vectors; returns the other vector when one is empty.

### WbcBase

Evaluates the measured and desired robot model and formulates every WBC task.

**Declaration:** `class WbcBase`

**Files:** [WbcBase.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/include/legged_wbc/WbcBase.h), [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

#### Constructors

- `WbcBase(const PinocchioInterface& pinocchioInterface, CentroidalModelInfo info, const PinocchioEndEffectorKinematics& eeKinematics)`: Copies the Pinocchio interface twice (measured, desired), clones the end-effector kinematics and sets `numDecisionVars_` $= n_v + 3n_c + n_j$.

#### Public Methods

- [`loadTasksSetting(const std::string& taskFile, bool verbose)`](#wbcbaseloadtaskssetting) → `void` (`virtual`): Loads torque limits, friction coefficient and swing gains.
- [`update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode, scalar_t period)`](#wbcbaseupdate) → `vector_t` (`virtual`): Updates the contact set and both model evaluations; returns an empty vector.

#### Protected Methods

- [`updateMeasured(const vector_t& rbdStateMeasured)`](#wbcbaseupdatemeasured) → `void`: Evaluates dynamics and foot Jacobians at the measured state.
- [`updateDesired(const vector_t& stateDesired, const vector_t& inputDesired)`](#wbcbaseupdatedesired) → `void`: Evaluates kinematics and centroidal dynamics at the MPC state.
- `getNumDecisionVars() const` → `size_t`: Returns `numDecisionVars_`.
- [`formulateFloatingBaseEomTask()`](#wbcbaseformulatefloatingbaseeomtask) → `Task`: Floating-base equations of motion.
- [`formulateTorqueLimitsTask()`](#wbcbaseformulatetorquelimitstask) → `Task`: Symmetric joint-torque bounds.
- [`formulateNoContactMotionTask()`](#wbcbaseformulatenocontactmotiontask) → `Task`: Zero acceleration of stance feet.
- [`formulateFrictionConeTask()`](#wbcbaseformulatefrictionconetask) → `Task`: Zero force on swing feet and a friction pyramid on stance feet.
- [`formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period)`](#wbcbaseformulatebaseacceltask) → `Task`: Base acceleration consistent with the MPC centroidal momentum rate.
- [`formulateSwingLegTask()`](#wbcbaseformulateswinglegtask) → `Task`: PD foot-acceleration tracking for swing feet.
- [`formulateContactForceTask(const vector_t& inputDesired) const`](#wbcbaseformulatecontactforcetask) → `Task`: Tracks the MPC contact forces.

#### Protected Properties

- `numDecisionVars_` (`size_t`): Length of $\mathbf{x}$ (42).
- `pinocchioInterfaceMeasured_`, `pinocchioInterfaceDesired_` (`PinocchioInterface`): Model data at the measured and at the desired state.
- `info_` (`CentroidalModelInfo`): OCS2 centroidal model dimensions, mass and frame indices.
- `eeKinematics_` (`std::unique_ptr<PinocchioEndEffectorKinematics>`): Foot position and velocity evaluator.
- `mapping_` (`CentroidalModelPinocchioMapping`): Converts OCS2 centroidal state and input to Pinocchio $(\mathbf{q}, \mathbf{v})$.
- `qMeasured_`, `vMeasured_` (`vector_t`): Measured Pinocchio configuration and velocity, $\mathbb{R}^{18}$ each.
- `inputLast_` (`vector_t`): MPC input of the previous call, used for joint-acceleration differencing.
- `j_`, `dj_` (`matrix_t`): Stacked foot Jacobians and their time variation, $12 \times 18$.
- `contactFlag_` (`contact_flag_t`): Planned stance flags.
- `numContacts_` (`size_t`): Number of planned stance feet.
- `torqueLimits_` (`vector_t`): Per-leg torque limits (HAA, HFE, KFE), $\mathbb{R}^3$.
- `frictionCoeff_`, `swingKp_`, `swingKd_` (`scalar_t`): Friction coefficient and swing-foot PD gains.

#### Nested Types

- `Vector6` (`Eigen::Matrix<scalar_t, 6, 1>`), `Matrix6` (`Eigen::Matrix<scalar_t, 6, 6>`): Private aliases.

### WeightedWbc

Solves the hard constraints plus weighted soft tasks in a single QP.

**Declaration:** `class WeightedWbc : public WbcBase`

**Files:** [WeightedWbc.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/include/legged_wbc/WeightedWbc.h), [WeightedWbc.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WeightedWbc.cpp)

#### Constructors

- `using WbcBase::WbcBase`: Inherits the base constructor.

#### Public Methods

- [`update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode, scalar_t period)`](#weightedwbcupdate) → `vector_t` (`override`): Returns the QP solution $\mathbf{x}^*$.
- [`loadTasksSetting(const std::string& taskFile, bool verbose)`](#weightedwbcloadtaskssetting) → `void` (`override`): Also loads the task weights.

#### Protected Methods

- `formulateConstraints()` → `Task` (`virtual`): Returns EoM + torque limits + friction cone + no-contact-motion.
- `formulateWeightedTasks(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period)` → `Task` (`virtual`): Returns swing-leg × `weightSwingLeg_` + base-accel × `weightBaseAccel_` + contact-force × `weightContactForce_`.

#### Private Properties

- `weightSwingLeg_`, `weightBaseAccel_`, `weightContactForce_` (`scalar_t`): Task weights (`weight.swingLeg`, `weight.baseAccel`, `weight.contactForce`).

### HierarchicalWbc

Solves the WBC tasks in three strict priority levels.

**Declaration:** `class HierarchicalWbc : public WbcBase`

**Files:** [HierarchicalWbc.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/include/legged_wbc/HierarchicalWbc.h), [HierarchicalWbc.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/HierarchicalWbc.cpp)

#### Constructors

- `using WbcBase::WbcBase`: Inherits the base constructor.

#### Public Methods

- [`update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode, scalar_t period)`](#hierarchicalwbcupdate) → `vector_t` (`override`): Returns the solution of the lowest-priority level.

### HoQp

Solves one level of a hierarchical, null-space-projected QP; the constructor chains to a higher-priority `HoQp` and solves immediately.

**Declaration:** `class HoQp`

**Files:** [HoQp.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/include/legged_wbc/HoQp.h), [HoQp.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/HoQp.cpp)

#### Constructors

- `explicit HoQp(const Task& task)`: Solves `task` as the highest priority (delegates with `nullptr`).
- [`HoQp(Task task, HoQpPtr higherProblem)`](#hoqphoqp): Solves `task` in the null space of `higherProblem`.

#### Public Methods

- `getStackedZMatrix() const` → `matrix_t`: Returns the null-space basis $\mathbf{Z}$ of all equalities up to this level.
- `getStackedTasks() const` → `Task`: Returns all tasks up to this level.
- `getStackedSlackSolutions() const` → `vector_t`: Returns the slack solutions of all levels up to this one.
- `getSolutions() const` → `vector_t`: Returns $\mathbf{x} = \mathbf{x}_{\mathrm{prev}} + \mathbf{Z}_{\mathrm{prev}}\mathbf{z}^*$.
- `getSlackedNumVars() const` → `size_t`: Returns the number of stacked inequality rows.

#### Private Methods

- `initVars()` → `void`: Reads the higher problem (or identity basis, zero solution for the top level) and stacks the tasks.
- `formulateProblem()` → `void`: Calls `buildHMatrix()`, `buildCVector()`, `buildDMatrix()`, `buildFVector()`.
- `buildHMatrix()`, `buildCVector()`, `buildDMatrix()`, `buildFVector()` → `void`: Build the QP (see [HoQp::HoQp](#hoqphoqp)).
- `solveProblem()` → `void`: Solves the QP with qpOASES and splits the result into $\mathbf{z}^*$ and $\mathbf{v}^*$.
- `buildZMatrix()` → `void`: Computes the null-space basis passed to the next level.
- `stackSlackSolutions()` → `void`: Appends this level's slack solution to the higher levels'.

#### Private Properties

- `task_`, `stackedTasksPrev_`, `stackedTasks_` (`Task`): This level's task, all higher tasks, and both together.
- `higherProblem_` (`HoQpPtr`): Higher-priority problem, or `nullptr`.
- `hasEqConstraints_`, `hasIneqConstraints_` (`bool`): Whether `task_` has equality or inequality rows.
- `numSlackVars_`, `numDecisionVars_`, `numPrevSlackVars_` (`size_t`): Slack count of this level, null-space dimension, slack count of higher levels.
- `stackedZPrev_`, `stackedZ_` (`matrix_t`): Null-space basis before and after this level.
- `stackedSlackSolutionsPrev_`, `xPrev_` (`vector_t`): Higher-level slacks and solution.
- `h_`, `d_` (row-major `Eigen::Matrix<double, Dynamic, Dynamic, RowMajor>`), `c_`, `f_` (`vector_t`): QP data.
- `stackedSlackVars_`, `slackVarsSolutions_`, `decisionVarsSolutions_` (`vector_t`): Solutions.
- `eyeNvNv_`, `zeroNvNx_` (`matrix_t`): Cached identity and zero blocks.

#### Nested Types

- `HoQpPtr` (`std::shared_ptr<HoQp>`): Shared pointer alias.

## Functions

### WbcBase::loadTasksSetting

Loads torque limits, friction coefficient and swing-foot gains from the task file.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
virtual void loadTasksSetting(const std::string& taskFile, bool verbose);
```

#### Parameters

- `taskFile` (`const std::string&`): Path of the OCS2 `.info` task file.
- `verbose` (`bool`): Prints the loaded values when `true`.

#### Assumptions and Limitations

- Keys: `torqueLimitsTask` (3×1, HAA HFE KFE), `frictionConeTask.frictionCoefficient`, `swingLegTask.kp`, `swingLegTask.kd`. `torqueLimits_` is sized `actuatedDofNum / 4`, so four legs of three joints are assumed.

### WbcBase::update

Updates the contact set and both model evaluations for this tick.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
virtual vector_t update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                        scalar_t period);
```

#### Parameters

- `stateDesired` (`const vector_t&`): MPC optimized centroidal state, $\mathbb{R}^{24}$.
- `inputDesired` (`const vector_t&`): MPC optimized input $[\mathbf{f}; \mathbf{v}_j]$, $\mathbb{R}^{24}$.
- `rbdStateMeasured` (`const vector_t&`): Estimated rigid-body state, $\mathbb{R}^{36}$ (layout in [legged_estimation](../legged_estimation/design.md#rbd-state-layout)).
- `mode` (`size_t`): Planned OCS2 mode number at the current time.
- `period` (`scalar_t`): Control period in seconds (unused here).

#### Returns

- `vector_t`: An empty vector; derived classes return the solution.

#### Algorithmic Pseudocode

```text
contactFlag_ = modeNumber2StanceLeg(mode)
numContacts_ = number of true entries in contactFlag_
updateMeasured(rbdStateMeasured)
updateDesired(stateDesired, inputDesired)
return empty vector
```

### WbcBase::updateMeasured

Evaluates the mass matrix, nonlinear effects, foot Jacobians and their time variation at the measured state.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
void updateMeasured(const vector_t& rbdStateMeasured);
```

#### Parameters

- `rbdStateMeasured` (`const vector_t&`): Estimated rigid-body state, $\mathbb{R}^{36}$.

#### Mathematical Formulation

**Measured configuration** (position first, then ZYX angles, then joints)

$$
\mathbf{q} = \begin{bmatrix} \mathbf{p}_b \\ \boldsymbol{\theta}_{zyx} \\ \mathbf{q}_j \end{bmatrix}
$$

**Measured velocity**, with the global angular velocity $\boldsymbol{\omega}$ converted to ZYX Euler-angle rates

$$
\mathbf{v} = \begin{bmatrix} \dot{\mathbf{p}}_b \\ \mathbf{E}(\boldsymbol{\theta}_{zyx})^{-1}\boldsymbol{\omega} \\ \dot{\mathbf{q}}_j \end{bmatrix}
$$

- $\mathbf{E}^{-1}\boldsymbol{\omega}$: `getEulerAnglesZyxDerivativesFromGlobalAngularVelocity`.

#### Mathematical Pseudocode

```text
qMeasured_ = [rbd[3:6], rbd[0:3], rbd[6:18]]
vMeasured_ = [rbd[21:24], eulerZyxRates(qMeasured_[3:6], rbd[18:21]), rbd[24:36]]

forwardKinematics(q, v); computeJointJacobians; updateFramePlacements
M = crba(q); copy upper triangle of M into its strictly lower triangle
nle = nonLinearEffects(q, v)

foreach foot i
    j_[3i:3i+3, :] = top 3 rows of getFrameJacobian(foot_i, LOCAL_WORLD_ALIGNED)

computeJointJacobiansTimeVariation(q, v)
foreach foot i
    dj_[3i:3i+3, :] = top 3 rows of getFrameJacobianTimeVariation(foot_i, LOCAL_WORLD_ALIGNED)
```

### WbcBase::updateDesired

Evaluates kinematics and centroidal dynamics of the desired model at the MPC state and input.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
void updateDesired(const vector_t& stateDesired, const vector_t& inputDesired);
```

#### Parameters

- `stateDesired` (`const vector_t&`): MPC centroidal state.
- `inputDesired` (`const vector_t&`): MPC input.

#### Algorithmic Pseudocode

```text
qDesired = mapping_.getPinocchioJointPosition(stateDesired)
forwardKinematics(qDesired); computeJointJacobians(qDesired); updateFramePlacements
updateCentroidalDynamics(pinocchioInterfaceDesired_, info_, qDesired)
vDesired = mapping_.getPinocchioJointVelocity(stateDesired, inputDesired)
forwardKinematics(qDesired, vDesired)   // desired foot velocities for the swing task
```

### WbcBase::formulateFloatingBaseEomTask

Formulates the floating-base equations of motion as an equality task.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateFloatingBaseEomTask();
```

#### Returns

- `Task`: 18 equality rows, no inequalities.

#### Mathematical Formulation

**Equations of motion**

$$
\mathbf{M}\ddot{\mathbf{q}} + \mathbf{h} = \mathbf{J}^{\top}\mathbf{f} + \mathbf{S}^{\top}\boldsymbol{\tau}
$$

**Task rows**

$$
\begin{bmatrix} \mathbf{M} & -\mathbf{J}^{\top} & -\mathbf{S}^{\top} \end{bmatrix} \mathbf{x} = -\mathbf{h}
$$

#### Assumptions and Limitations

- $\mathbf{J}$ includes all four feet; swing-foot forces are driven to zero by [`formulateFrictionConeTask`](#wbcbaseformulatefrictionconetask).

### WbcBase::formulateTorqueLimitsTask

Formulates symmetric joint-torque bounds.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateTorqueLimitsTask();
```

#### Returns

- `Task`: 24 inequality rows.

#### Mathematical Formulation

**Torque bounds**

$$
\begin{bmatrix} \mathbf{0} & \mathbf{0} & \mathbf{I} \\ \mathbf{0} & \mathbf{0} & -\mathbf{I} \end{bmatrix} \mathbf{x} \le \begin{bmatrix} \boldsymbol{\tau}_{\max} \\ \boldsymbol{\tau}_{\max} \end{bmatrix}
$$

- $\boldsymbol{\tau}_{\max}$: `torqueLimits_` repeated for each leg (8 copies of 3).

### WbcBase::formulateNoContactMotionTask

Formulates zero Cartesian acceleration for every planned stance foot.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateNoContactMotionTask();
```

#### Returns

- `Task`: $3 n_{\mathrm{st}}$ equality rows.

#### Mathematical Formulation

**Stance-foot acceleration**, for each $i$ with $c_i = 1$

$$
\mathbf{J}_i\ddot{\mathbf{q}} = -\dot{\mathbf{J}}_i\mathbf{v}
$$

### WbcBase::formulateFrictionConeTask

Formulates zero force on swing feet (equality) and a linearised friction pyramid on stance feet (inequality).

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateFrictionConeTask();
```

#### Returns

- `Task`: $3(n_c - n_{\mathrm{st}})$ equality rows and $5 n_{\mathrm{st}} + 3(n_c - n_{\mathrm{st}})$ inequality rows.

#### Mathematical Formulation

**Swing-foot force**, for each $i$ with $c_i = 0$

$$
\mathbf{f}_i = \mathbf{0}
$$

**Friction pyramid**, for each $i$ with $c_i = 1$

$$
\begin{bmatrix} 0 & 0 & -1 \\ 1 & 0 & -\mu \\ -1 & 0 & -\mu \\ 0 & 1 & -\mu \\ 0 & -1 & -\mu \end{bmatrix} \mathbf{f}_i \le \mathbf{0}
$$

- $\mu$: `frictionCoeff_`.

#### Assumptions and Limitations

- The pyramid is axis-aligned in the world frame (flat ground, normal $+z$); there is no minimum or maximum normal force.
- The inequality matrix has $3(n_c - n_{\mathrm{st}})$ extra zero rows with zero bound; they are trivially satisfied.

### WbcBase::formulateBaseAccelTask

Formulates the base acceleration that reproduces the MPC centroidal momentum rate.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period);
```

#### Parameters

- `stateDesired` (`const vector_t&`): MPC centroidal state.
- `inputDesired` (`const vector_t&`): MPC input.
- `period` (`scalar_t`): Control period in seconds, used for finite differencing.

#### Returns

- `Task`: 6 equality rows on $\ddot{\mathbf{q}}_b$.

#### Mathematical Formulation

**Desired joint acceleration** (finite difference of MPC joint velocities)

$$
\ddot{\mathbf{q}}_j^{\mathrm{des}} = \frac{\mathbf{v}_j^{\mathrm{des}}(t) - \mathbf{v}_j^{\mathrm{des}}(t - \Delta t)}{\Delta t}
$$

**Centroidal momentum** with the centroidal momentum matrix $\mathbf{A} = [\mathbf{A}_b\ \mathbf{A}_j]$

$$
\mathbf{h}_G = \mathbf{A}\mathbf{v}
$$

**Momentum rate**, differentiated

$$
\dot{\mathbf{h}}_G = \mathbf{A}_b\ddot{\mathbf{q}}_b + \mathbf{A}_j\ddot{\mathbf{q}}_j + \dot{\mathbf{A}}\mathbf{v}
$$

**Base acceleration target**

$$
\ddot{\mathbf{q}}_b = \mathbf{A}_b^{-1}\left(m\,\dot{\bar{\mathbf{h}}}_G - \dot{\mathbf{A}}\mathbf{v}^{\mathrm{des}} - \mathbf{A}_j\ddot{\mathbf{q}}_j^{\mathrm{des}}\right)
$$

- $m$: `info_.robotMass`.
- $\dot{\bar{\mathbf{h}}}_G$: Normalized centroidal momentum rate implied by the MPC contact forces (`getNormalizedCentroidalMomentumRate`).
- $\mathbf{A}_b^{-1}$: `computeFloatingBaseCentroidalMomentumMatrixInverse(Ab)`.
- $\dot{\mathbf{A}}$: `pinocchio::dccrba` at $(\mathbf{q}^{\mathrm{des}}, \mathbf{v}^{\mathrm{des}})$.

#### Mathematical Pseudocode

```text
jointAccel = getJointVelocities(inputDesired - inputLast_) / period
inputLast_ = inputDesired

A = getCentroidalMomentumMatrix(desired); Ab = A[:, 0:6]; Aj = A[:, 6:18]
ADot = dccrba(qDesired, vDesired)
rate = robotMass * getNormalizedCentroidalMomentumRate(desired, inputDesired)
rate = rate - ADot * vDesired - Aj * jointAccel

b = inv(Ab) * rate
return Task(a = [I6 0], b)
```

#### Side Effects

- Overwrites `inputLast_`.

#### Assumptions and Limitations

- The first call differences against a zero `inputLast_`, so the first joint-acceleration estimate is $\mathbf{v}_j^{\mathrm{des}}/\Delta t$.
- Evaluated at the desired state, not the measured state; it is a pure feedforward task with no base pose or velocity feedback.

### WbcBase::formulateSwingLegTask

Formulates PD foot-acceleration tracking for every planned swing foot.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateSwingLegTask();
```

#### Returns

- `Task`: $3(n_c - n_{\mathrm{st}})$ equality rows.

#### Mathematical Formulation

**Commanded foot acceleration**, for each $i$ with $c_i = 0$

$$
\ddot{\mathbf{p}}_i^{*} = k_p(\mathbf{p}_i^{\mathrm{des}} - \mathbf{p}_i) + k_d(\dot{\mathbf{p}}_i^{\mathrm{des}} - \dot{\mathbf{p}}_i)
$$

**Task rows**

$$
\mathbf{J}_i\ddot{\mathbf{q}} = \ddot{\mathbf{p}}_i^{*} - \dot{\mathbf{J}}_i\mathbf{v}
$$

- $k_p$, $k_d$: `swingKp_`, `swingKd_`.
- $\mathbf{p}_i^{\mathrm{des}}$, $\dot{\mathbf{p}}_i^{\mathrm{des}}$: Foot position and velocity of the desired model (MPC state and joint velocities).
- $\mathbf{p}_i$, $\dot{\mathbf{p}}_i$: Foot position and velocity of the measured model.

#### Side Effects

- Switches `eeKinematics_` between the measured and the desired Pinocchio interfaces; it is left on the desired one.

### WbcBase::formulateContactForceTask

Formulates tracking of the MPC contact forces.

**File:** [WbcBase.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WbcBase.cpp)

**Declaration:**

```cpp
Task formulateContactForceTask(const vector_t& inputDesired) const;
```

#### Parameters

- `inputDesired` (`const vector_t&`): MPC input; its first 12 entries are $\mathbf{f}^{\mathrm{des}}$.

#### Returns

- `Task`: 12 equality rows.

#### Mathematical Formulation

**Force tracking**

$$
\mathbf{f} = \mathbf{f}^{\mathrm{des}}
$$

### WeightedWbc::update

Solves the hard constraints and weighted tasks in one QP.

**File:** [WeightedWbc.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WeightedWbc.cpp)

**Declaration:**

```cpp
vector_t update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                scalar_t period) override;
```

#### Parameters

- Same as [`WbcBase::update`](#wbcbaseupdate).

#### Returns

- `vector_t`: Primal solution $\mathbf{x}^* = [\ddot{\mathbf{q}}^*; \mathbf{f}^*; \boldsymbol{\tau}^*]$, $\mathbb{R}^{42}$. The caller takes `x.tail(12)` as the feedforward torque.

#### Mathematical Formulation

**Weighted task stack**, with $w$ applied to both $\mathbf{A}_k$ and $\mathbf{b}_k$ by `Task::operator*`

$$
\tilde{\mathbf{A}} = \begin{bmatrix} w_{sw}\mathbf{A}_{sw} \\ w_{b}\mathbf{A}_{b} \\ w_{f}\mathbf{A}_{f} \end{bmatrix}
$$

**QP**

$$
\min_{\mathbf{x}}\ \tfrac{1}{2}\mathbf{x}^{\top}\tilde{\mathbf{A}}^{\top}\tilde{\mathbf{A}}\mathbf{x} - (\tilde{\mathbf{A}}^{\top}\tilde{\mathbf{b}})^{\top}\mathbf{x} \quad \text{s.t.} \quad \mathbf{A}_{eq}\mathbf{x} = \mathbf{b}_{eq},\ \ \mathbf{D}\mathbf{x} \le \mathbf{f}
$$

- Hard constraints: EoM, torque limits, friction cone / zero swing force, no-contact-motion.
- $w_{sw}, w_b, w_f$: `weightSwingLeg_`, `weightBaseAccel_`, `weightContactForce_`.

#### Algorithmic Pseudocode

```text
WbcBase::update(...)
constraints = formulateConstraints()
A   = [constraints.a_; constraints.d_]
lbA = [constraints.b_; -INFTY]
ubA = [constraints.b_; constraints.f_]

weighted = formulateWeightedTasks(stateDesired, inputDesired, period)
H = weighted.a_^T * weighted.a_
g = -weighted.a_^T * weighted.b_

create qpOASES::QProblem(42, rows of A) with setToMPC options, enableEqualities
init(H, g, A, no variable bounds, lbA, ubA, nWsr = 20)
return primal solution
```

#### Assumptions and Limitations

- Weights enter the cost squared ($w^2$), because they scale the task rows before $\mathbf{A}^{\top}\mathbf{A}$ is formed.
- A new `QProblem` is built every tick (cold start); the qpOASES return code is not checked, so an infeasible or truncated solve still returns whatever primal solution qpOASES holds.

### WeightedWbc::loadTasksSetting

Loads the base settings and the task weights.

**File:** [WeightedWbc.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/WeightedWbc.cpp)

**Declaration:**

```cpp
void loadTasksSetting(const std::string& taskFile, bool verbose) override;
```

#### Parameters

- `taskFile` (`const std::string&`): Path of the task file; keys `weight.swingLeg`, `weight.baseAccel`, `weight.contactForce`.
- `verbose` (`bool`): Prints the values when `true`.

### HierarchicalWbc::update

Solves the WBC in three strict priority levels.

**File:** [HierarchicalWbc.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/HierarchicalWbc.cpp)

**Declaration:**

```cpp
vector_t update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured, size_t mode,
                scalar_t period) override;
```

#### Parameters

- Same as [`WbcBase::update`](#wbcbaseupdate).

#### Returns

- `vector_t`: Solution of priority 2, $\mathbb{R}^{42}$.

#### Algorithmic Pseudocode

```text
WbcBase::update(...)
task0 = EoM + torque limits + friction cone + no-contact-motion   // priority 0
task1 = base accel + swing leg                                     // priority 1
task2 = contact force                                              // priority 2
hoQp = HoQp(task2, HoQp(task1, HoQp(task0)))
return hoQp.getSolutions()
```

### HoQp::HoQp

Solves one priority level in the null space of all higher-priority equalities while keeping their inequality slacks.

**Files:** [HoQp.h](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/include/legged_wbc/HoQp.h), [HoQp.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/src/HoQp.cpp)

**Declaration:**

```cpp
HoQp(Task task, HoQpPtr higherProblem);
```

#### Parameters

- `task` (`Task`): This level's task $(\mathbf{A}, \mathbf{b}, \mathbf{D}, \mathbf{f})$.
- `higherProblem` (`HoQpPtr`): Solved higher-priority level, or `nullptr` for the top level.

#### Mathematical Formulation

**Parameterisation** of the decision vector in the higher-level null space

$$
\mathbf{x} = \mathbf{x}_{p} + \mathbf{Z}_{p}\mathbf{z}
$$

- $\mathbf{x}_p$, $\mathbf{Z}_p$: `xPrev_`, `stackedZPrev_` (zero and identity at the top level).
- $\mathbf{v} \in \mathbb{R}^{n_s}$: Slack of this level's inequalities, $n_s$ = `numSlackVars_`.

**QP of one level**

$$
\min_{\mathbf{z}, \mathbf{v}}\ \tfrac{1}{2}\|\mathbf{A}(\mathbf{x}_p + \mathbf{Z}_p\mathbf{z}) - \mathbf{b}\|^2 + \tfrac{1}{2}\|\mathbf{v}\|^2
$$

**Constraints** (rows of `d_` / `f_`, in that order)

$$
\begin{bmatrix} \mathbf{0} & -\mathbf{I} \\ \mathbf{D}_{p}\mathbf{Z}_p & \mathbf{0} \\ \mathbf{D}\mathbf{Z}_p & -\mathbf{I} \end{bmatrix} \begin{bmatrix} \mathbf{z} \\ \mathbf{v} \end{bmatrix} \le \begin{bmatrix} \mathbf{0} \\ \mathbf{f}_p - \mathbf{D}_p\mathbf{x}_p + \mathbf{v}_p^{*} \\ \mathbf{f} - \mathbf{D}\mathbf{x}_p \end{bmatrix}
$$

- $\mathbf{D}_p$, $\mathbf{f}_p$, $\mathbf{v}_p^{*}$: Stacked higher inequalities and their slack solutions.

**Hessian and gradient** as built

$$
\mathbf{H} = \begin{bmatrix} \mathbf{Z}_p^{\top}\mathbf{A}^{\top}\mathbf{A}\mathbf{Z}_p + 10^{-12}\mathbf{I} & \mathbf{0} \\ \mathbf{0} & \mathbf{I} \end{bmatrix}
$$

$$
\mathbf{c} = \begin{bmatrix} (\mathbf{A}\mathbf{Z}_p)^{\top}(\mathbf{A}\mathbf{x}_p - \mathbf{b}) \\ \mathbf{0} \end{bmatrix}
$$

**Null-space basis for the next level**

$$
\mathbf{Z} = \mathbf{Z}_p\,\ker(\mathbf{A}\mathbf{Z}_p)
$$

#### Algorithmic Pseudocode

```text
initVars()
    if higherProblem exists
        Z_p, tasks_p, v_p, x_p, numPrevSlack = from higherProblem
        n = columns of Z_p
    else
        n = max(cols of A, cols of D); Z_p = I(n); x_p = 0; no previous tasks or slacks
    stackedTasks_ = task_ + stackedTasksPrev_

formulateProblem()     // H, c, D, f as above; H upper-left is zero if no equalities

solveProblem()
    qpOASES::QProblem(n + n_s, rows of f) with setToMPC options
    init(H, c, D, no variable bounds, lbA = none, ubA = f, nWsr = 20)
    z* = first n entries; v* = last n_s entries

buildZMatrix()         // Z = Z_p * fullPivLu(A Z_p).kernel(), or Z_p if no equalities
stackSlackSolutions()  // [v_p*; v*]
```

#### Assumptions and Limitations

- Inequalities are soft at every level (slack minimised), then frozen for lower levels; equalities are hard for lower levels only through $\mathbf{Z}$.
- The kernel is computed with `fullPivLu`, whose rank threshold is Eigen's default; a nearly rank-deficient $\mathbf{A}\mathbf{Z}_p$ changes the null-space dimension discontinuously.
- The qpOASES return code is not checked.

#### References

- Bellicoso et al., "Perception-less terrain adaptation through whole body control and hierarchical optimization," Humanoids 2016.
- [bernhardpg/quadruped_locomotion](https://github.com/bernhardpg/quadruped_locomotion) (cited in the source headers).

## Notes

- `legged::LeggedController` instantiates `WeightedWbc` only; `HierarchicalWbc` is built but unused.
- [test/HoQp_test.cpp](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_wbc/test/HoQp_test.cpp) (`TEST(HoQP, twoTask)`) solves two random 2×4 levels and checks the equalities when the slacks are zero and $\mathbf{D}\mathbf{x} \le \mathbf{f} + \mathbf{v}$ for each level.
- No WBC task uses the measured base pose or velocity as feedback; base tracking is left to the MPC (re-solved at 100 Hz) and to the joint-level damping in the controller.
