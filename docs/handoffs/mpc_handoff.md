# MPC Handoff: `terrain_aware_legged_mpc`

> **Status (2026-12-07):** resolved — historical teaching handoff; terrain_aware_legged_mpc implemented.
>
> **Status (2026-12-07, later):** not covered here: the Grandia et al. options `foothold_mode: convex_region` (`FootholdRegionConstraints`) and `swing_collision_avoidance` (`SwingCollisionConstraints`), added in c80fa4a and split into their own files in 2ef9c92. Both are off by default and not fed (`support_region` empty, no SDF producer). Equations: 09.07 Sec. 7; review: `docs/audits/elevation_mapping_custom_review_2026-12-07.audit.md`; next steps: [grandia_plane_footholds_review_2026-12-07.md](grandia_plane_footholds_review_2026-12-07.md).

Self-contained briefing on the Go2 MPC package for a ChatGPT session. The reader cannot open the repository, so every equation, name and contract needed is written out here. Repository paths are collected in Section 10.

Status labels used throughout:

- **Exists**: compiled code or configuration in a repository today.
- **Stub**: a declaration (header) or companion pseudocode with no body. This is a proposal.
- **Running (third-party)**: code from OCS2, legubiao's `ocs2_quadruped_controller` (QRC, ROS 2) or qiayuanl's `legged_control` (ROS 1) that runs, or ran, in place of ours.
- **Decision**: an open choice, listed in Section 7.

---

## 1. Purpose and scope

`terrain_aware_legged_mpc` is the planned terrain-aware nonlinear MPC for the Unitree Go2. It solves an OCS2 switched-system optimal control problem: full centroidal dynamics with full kinematics, state $\mathbf x \in \mathbb R^{24}$, input $\mathbf u \in \mathbb R^{24}$ (four contact forces and twelve joint velocities), horizon 1 s, multiple shooting with RK2, one SQP iteration per solve with HPIPM, at 100 Hz. It publishes the whole optimized policy for the WBC, which runs as a separate node.

**What exists.**

- A composable ROS 2 node `terrain_aware_legged_mpc::MpcNode` (node name `mpc_node`). It creates its subscriptions, its policy publisher and a 100 Hz wall timer. Every callback and `mpcUpdate()` has an empty body; `mpcUpdate()` holds pseudocode.
- `CMakeLists.txt` and `package.xml` that find and link the OCS2 packages; the package builds.

**What is a stub.**

- Eight headers declaring free functions with pseudocode in their Doxygen blocks, and no `.cpp`: `CentroidalObservation`, `PredictionModel`, `ReferenceManager`, `CostManager`, `ConstraintsManager`, `OptimalControlProblem`, `MpcSolver`, `MessageConversions`.
- A companion markdown file for each in `pseudocode/` (the authoritative proposed names, equations and pseudocode). They match the headers.
- `TrajectoryReferenceGeneration.hpp` and `.cpp`: empty files, not in `CMakeLists.txt`.
- `pseudocode/mpc_pseudo.md` and `mpc_pseudo.py`: an older narrative draft (it still uses the MPC-MRT thread; see Decision D11).
- `pseudocode/old_traj_ref`: an older reference-generation sketch.
- The Python module `terrain_aware_legged_mpc/__init__.py` is empty.

**What runs instead today.** In the Go2 Gazebo launch the MPC is QRC's `ocs2_quadruped_controller` (OCS2 `SqpMpc` + HPIPM, same settings as above). Its observation comes from OCS2's linear Kalman filter, its mode schedule from `GaitManager` templates selected by `/control_input`, swing is vertical only (0.08 m), there is no foothold input, perceptive mode is off (flat ground), the twist enters through `TargetManager`'s own `/cmd_vel` subscription, and the policy is feedforward only (`useFeedbackPolicy false`).

**Owner decision recorded in memory and changelog (2026-12-04):** full centroidal MPC with forces and joint velocities as input; the MPC is its own node (`MpcNode` timer plus `mpc_policy` topic), and the WBC is a separate package that evaluates the policy. The MPC-MRT thread option is kept commented out.

---

## 2. Where the MPC sits

### 2.1 Pipeline

```mermaid
flowchart LR
    SE["State Estimation<br/>state_estimation_node"] -->|"/state_estimation/odom<br/>nav_msgs/Odometry"| MPC
    JS["joint_state_broadcaster"] -->|"/joint_states<br/>sensor_msgs/JointState"| MPC
    TF["Trajectory Follower"] -->|"/cmd_vel<br/>geometry_msgs/Twist"| MPC
    TF -->|"/cmd_vel"| LR
    SE --> LR
    subgraph LR["Locomotion Reference (locomotion_reference)"]
        GS["gait_scheduler"] --> FP["foothold_planner"]
        GS --> SW["swing_leg_controller"]
        FP --> SW
    end
    GS -->|"/gait_scheduler/gait_schedule<br/>GaitSchedule (option A)"| MPC
    FP -.->|"/foothold_planner/footholds<br/>Float64MultiArray (not subscribed yet)"| MPC
    FP -.->|"/foothold_planner/foothold_plan<br/>FootholdPlan (msg file missing)"| MPC
    KB["OCS2 gait command"] -.->|"mpc_mode_schedule<br/>ocs2_msgs/ModeSchedule (option B)"| MPC
    MPC["MPC<br/>mpc_node, 100 Hz"] -->|"mpc_policy<br/>ocs2_msgs/MpcFlattenedController"| WBC["WBC<br/>wbc_node, 200 Hz"]
    SE --> WBC
    JS --> WBC
    SW -->|"/swing_leg_controller/joint_positions"| WBC
    WBC -->|"/ctrl_msgs/torque_output<br/>Float64MultiArray, 12 torques"| EI["Execution Interface"]
    EI -->|"/effort_controller/commands"| SIM["Gazebo / ros2_control"]
```

Dashed arrows are planned or optional connections that do not exist in `MpcNode` today.

### 2.2 Topics of `MpcNode` (exists, callbacks empty)

All topic names are relative and can be remapped.

| Direction | Topic | Type | QoS | Callback / object |
|---|---|---|---|---|
| in | `odom` | `nav_msgs/msg/Odometry` | `SensorDataQoS` (best effort) | `odometryCallback` |
| in | `joint_states` | `sensor_msgs/msg/JointState` | `SensorDataQoS` | `jointStatesCallback` |
| in | `cmd_vel` | `geometry_msgs/msg/Twist` | KeepLast(1), reliable | `cmdVelCallback` |
| in (option A, active) | `gait_scheduler/gait_schedule` | `traversability_aware_legged_interfaces/msg/GaitSchedule` | KeepLast(1), reliable | `gaitScheduleCallback` |
| in (option B, commented out) | `mpc_mode_schedule` | `ocs2_msgs/msg/ModeSchedule` | KeepLast(1), reliable | `modeScheduleCallback` |
| out | `mpc_policy` | `ocs2_msgs/msg/MpcFlattenedController` | KeepLast(1), reliable, transient local | `policyPublisher` |
| timer | — | wall timer, `mpc_rate` parameter, default 100 Hz | — | `mpcUpdate()` |

Not subscribed yet: measured contacts (no message exists), footholds and swing references ("deferred until their message contracts are defined", README). A comment in `MpcNode.cpp` reads "TODO add support for receiving the normal forces".

### 2.3 Neighbouring topics (facts from the repository)

| Topic | Type | Publisher | Rate | Notes |
|---|---|---|---|---|
| `/state_estimation/odom` | `nav_msgs/Odometry` | `state_estimation_node` | about 1 kHz (every IMU sample) | `frame_id: odom`, `child_frame_id: base`. Twist in **base** frame by default (`twist_frame: base`); world twist with `twist_frame: world`. Reliable, depth 10. |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` | about 1 kHz | Joints in **alphabetical** order (`FL_calf, FL_hip, FL_thigh, ...`); always match by name. |
| `/cmd_vel` | `geometry_msgs/Twist` | trajectory follower (`waypoint_follower`, 20 Hz) | 20 Hz | Heading-frame planar velocity and yaw rate. |
| `/gait_scheduler/gait_schedule` | `GaitSchedule` | `gait_scheduler` | 100 Hz (`publish_period` 0.01 s) | One gait period window (0.6 s); trot only. |
| `/foothold_planner/footholds` | `std_msgs/Float64MultiArray` | `foothold_planner` | 100 Hz | 12 values, `[x, y, z]` per leg FL, FR, RL, RR, odom, m. No header. |
| `/foothold_planner/foothold_plan` | `traversability_aware_legged_interfaces/FootholdPlan` | `foothold_planner` | 100 Hz | Per leg: position, unit terrain normal, `is_valid`; odom; stamped. Added in NMPC commit `0a636bf`; **the `.msg` files `FootholdPlan.msg` and `Foothold.msg` are not in the interfaces package** (only `GaitSchedule.msg` and `RigidBodyState.msg` are tracked). |
| `mpc_policy` | `MpcFlattenedController` | `mpc_node` | 100 Hz (planned) | `wbc_node` subscribes with the same QoS (reliable, transient local, depth 1). |

### 2.4 Frames and rates

- **Frames.** $W$ is the continuous odometry frame `odom` ($z$ up, no jumps). $B$ is the base (trunk) frame. $C_i$ is the contact frame of foot $i$, $z$ along the terrain normal. The MPC works entirely in $W$ (`odom`); map-frame goals are transformed upstream.
- **Leg order** in every array and mode bit: FL, FR, RL, RR (OCS2's LF, RF, LH, RH). Joint order within a leg: hip, thigh, calf.
- **Rates.** MPC 100 Hz (`mpc_rate`). WBC 200 Hz (`control_rate`, Gazebo; QRC uses 500 Hz on hardware). Odometry and joint states about 1 kHz. Gait schedule and footholds 100 Hz. Elevation map 5 Hz.
- **Clock.** All MPC times come from message stamps, so every node needs `use_sim_time` under Gazebo. `MpcNode` uses `create_wall_timer` (wall clock), while `locomotion_reference` uses a node-clock timer that follows sim time (Decision D11).

---

## 3. Architecture

### 3.1 Files and grouping

```text
terrain_aware_legged_mpc/
├── include/terrain_aware_legged_mpc/
│   ├── MpcNode.hpp                    exists   ROS node class
│   ├── MessageConversions.hpp         stub     ROS messages <-> core types
│   ├── CentroidalObservation.hpp      stub     rigid-body state -> centroidal state -> SystemObservation
│   ├── ReferenceManager.hpp           stub     mode schedule, base trajectory, x_ref, u_ref, OCS2 handoff
│   ├── PredictionModel.hpp            stub     centroidal flow map, RK2, shooting defect (math reference)
│   ├── CostManager.hpp                stub     tracking cost, relaxed barrier, horizon cost (math reference)
│   ├── ConstraintsManager.hpp         stub     contact selection, contact frame, friction cone, equalities
│   ├── OptimalControlProblem.hpp      stub     fills ocs2::OptimalControlProblem (OCS2 classes)
│   ├── MpcSolver.hpp                  stub     initializer, SqpMpc, update, policy
│   └── TrajectoryReferenceGeneration.hpp   empty
├── src/MpcNode.cpp                    exists   constructor, empty callbacks, mpcUpdate() pseudocode
├── src/TrajectoryReferenceGeneration.cpp   empty
└── pseudocode/<Header>.md             stub companions; mpc_pseudo.md/.py; old_traj_ref
```

Two layers are mixed in the stubs (Decision D14):

- **Math-reference layer** (`PredictionModel`, `CostManager`, most of `ConstraintsManager`, `CentroidalObservation` blocks 1-8): building blocks that restate what OCS2 classes already compute (`PinocchioCentroidalDynamicsAD`, `QuadraticStateInputCost`, `FrictionConeConstraint`, `RelaxedBarrierPenalty`, `CentroidalModelRbdConversions`). Each companion says which OCS2 call computes the same map.
- **Assembly layer** (`OptimalControlProblem`, `MpcSolver`, `ReferenceManager` blocks 17-19, `MessageConversions`): the OCS2 objects actually handed to the solver. At the owner's request their pseudocode is the OCS2 calls themselves.

Equation reference 09/06 recommends reusing `LeggedRobotDynamicsAD` and `LeggedRobotInitializer` unchanged and writing only new terms (terrain-frame cone, foothold, clearance) as OCS2 components.

### 3.2 Naming conventions in use (team `code_format.md`)

C++ functions are `camelCase` with an intent prefix:

| Prefix | Meaning (team standard) | Examples in this package |
|---|---|---|
| `compute` | one mathematical calculation returning a value | `computeEulerAngleRates`, `computeMomentumRate`, `computeFrictionConeValue` |
| `get` | extraction without calculation (slice, field, stacked array) | `getGeneralizedConfiguration`, `getCentroidalState`, `getJointRate`, `getMpcPolicy` |
| `convert` | same data, another type; named `convertXToY` | `convertJointStateMessageToJointVectors`, `convertMpcPolicyToFlattenedControllerMessage` |
| `set` | assign to an existing object, build nothing new | `setPredictionModel`, `setReferenceManagerReferences` |
| `build` | construct a new structure by composing calls | `buildEstimatedCentroidalState`, `buildModeSchedule`, `buildOptimalControlProblem` |
| `update` | one recursive step folding in new information | `updateMpc` |
| `apply` | apply a defined operation (motion model, gate, frame transform) | none yet |
| `initialize` | object life cycle | `initializeMpc` |
| `is`, `has`, `can`, `should` | predicates | `isFootInStance` |
| `solve` | run a solver to completion | none yet |
| `run` | complete pipeline with its loop | none yet |
| suffix `Callback` | externally triggered event, named after the event or topic | `odometryCallback`, `jointStatesCallback`, `cmdVelCallback`, `gaitScheduleCallback`, `modeScheduleCallback` |

Building blocks contain exactly one calculation; higher-level functions are sequences of named calls. `implement` is not used. A new prefix needs the owner's approval.

### 3.3 Per-header inventories (all stubs unless marked)

Shorthand in signatures: `Vec` = `Eigen::VectorXd`, `Mat` = `Eigen::MatrixXd`, `V3` = `Eigen::Vector3d`, `V2` = `Eigen::Vector2d`, `M3` = `Eigen::Matrix3d`, `V6` = `Eigen::Matrix<double,6,1>`, `V12` = `Eigen::Matrix<double,12,1>`, `M6` = `Eigen::Matrix<double,6,6>`, `M6x12` = `Eigen::Matrix<double,6,12>`, `PI` = `ocs2::PinocchioInterface`, `CMI` = `ocs2::CentroidalModelInfo`, `SMRM` = `ocs2::legged_robot::SwitchedModelReferenceManager`, `OCP` = `ocs2::OptimalControlProblem`. Equation numbers refer to Section 4.

#### `MpcNode.hpp` / `MpcNode.cpp` (exists)

| Member | Signature | Purpose |
|---|---|---|
| constructor | `explicit MpcNode( const rclcpp::NodeOptions& )` | subscriptions, publisher, `mpc_rate` parameter, wall timer |
| `odometryCallback` | `void ( nav_msgs::msg::Odometry::ConstSharedPtr )` | empty |
| `jointStatesCallback` | `void ( sensor_msgs::msg::JointState::ConstSharedPtr )` | empty |
| `cmdVelCallback` | `void ( geometry_msgs::msg::Twist::ConstSharedPtr )` | empty |
| `gaitScheduleCallback` | `void ( GaitSchedule::ConstSharedPtr )` | empty; pseudocode `plannedContactSchedule = convertGaitScheduleMessageToPlannedContactSchedule( message )` |
| `modeScheduleCallback` | `void ( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr )` | empty; pseudocode `modeSequenceTemplate = convertModeScheduleMessageToModeSequenceTemplate( message )` |
| `mpcUpdate` | `void ()` | timer body; pseudocode in Section 5 |

#### `MessageConversions.hpp`

Struct `JointVectors { V12 positions; V12 velocities; }` (rad, rad/s, order FL, FR, RL, RR × hip, thigh, calf).

| Function | Signature | Purpose | Eq. |
|---|---|---|---|
| `computeTimeInSeconds` | `double ( const builtin_interfaces::msg::Time& )` | stamp to seconds | (M1) |
| `convertJointStateMessageToJointVectors` | `JointVectors ( const JointState&, const std::vector<std::string>& jointNames )` | reorder joints by name | (M2) |
| `computeEulerAnglesFromQuaternion` | `V3 ( const Eigen::Quaterniond& )` | quaternion to ZYX | (M3) |
| `computeWorldFrameVector` | `V3 ( const Eigen::Quaterniond&, const V3& )` | rotate a base-frame vector into odom | (M4) |
| `buildRigidBodyState` | `RigidBodyState ( const Odometry&, const JointVectors& )` | 36-vector from odometry + joints | (M5) |
| `convertRigidBodyStateMessageToRigidBodyState` | `RigidBodyState ( const RigidBodyState msg& )` | copy 36 values | — |
| `convertTwistMessageToVelocityCommand` | `VelocityCommand ( const Twist& )` | $(v_x, v_y)$, $\omega_z$ | (M6) |
| `convertGaitScheduleMessageToPlannedContactSchedule` | `PlannedContactSchedule ( const GaitSchedule& )` | option A input | (M7) |
| `convertFootholdsMessageToFootholds` | `std::vector<Foothold> ( const Float64MultiArray& )` | footholds, normal placeholder $\mathbf e_z$ | (M8) |
| `convertModeScheduleMessageToModeSequenceTemplate` | `ModeSequenceTemplate ( const ocs2_msgs::msg::ModeSchedule& )` | option B input | (M9) |
| `convertMpcPolicyToFlattenedControllerMessage` | `MpcFlattenedController ( const MpcPolicy&, std::uint64_t resetEpoch, std::uint64_t policySequence )` | policy message via `MPC_ROS_Interface::createMpcPolicyMsg` | Section 4.10 |

#### `CentroidalObservation.hpp`

Alias `RigidBodyState = Eigen::Matrix<double,36,1>`, OCS2 order $(\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, \boldsymbol\omega_W, \dot{\mathbf p}_b, \dot{\mathbf q}_j)$. Sections: 1 Convert coordinates, 2 Compute centroidal momentum, 3 Normalize state, 4 Assemble observation.

| Function | Signature | Purpose | Eq. |
|---|---|---|---|
| `getGeneralizedConfiguration` | `Vec ( const RigidBodyState& )` | $\mathbf q \in \mathbb R^{18}$, position before orientation | (O1) |
| `computeEulerAngleRates` | `V3 ( const V3& baseOrientation, const V3& angularVelocity )` | $\dot{\boldsymbol\theta}_b = \mathbf T^{-1}\boldsymbol\omega_W$ | (O2) |
| `buildGeneralizedVelocity` | `Vec ( const RigidBodyState& )` | $\mathbf v \in \mathbb R^{18}$ with Euler rates | (O3) |
| `computeCentroidalMomentumMatrix` | `Mat ( PI&, const Vec& q )` | $\mathbf A_G(\mathbf q)$, 6×18 | (O4) |
| `computeCentroidalMomentum` | `V6 ( const Mat& A_G, const Vec& v )` | $\mathbf h_G = \mathbf A_G\mathbf v$ | (O5) |
| `computeNormalizedMomentum` | `V6 ( const V6& h_G, double m )` | $\mathbf h_G/m$ | (O6) |
| `computeUnwrappedYaw` | `double ( double measuredYaw, double previousYaw )` | continuous yaw | (O7) |
| `getCentroidalState` | `Vec ( const V6&, const V3& p_b, const V3& theta_b, const V12& q_j )` | stack $\mathbf x_{\mathrm{est}}$ | (O8) |
| `buildEstimatedCentroidalState` | `Vec ( const RigidBodyState&, double previousYaw, PI&, double m )` | O1-O8 composed | (O9) |
| `buildSystemObservation` | `ocs2::SystemObservation ( double t, const Vec& x_est, const ContactFlags& measured, const Vec& u_last )` | the observation | (O10) |

#### `ReferenceManager.hpp`

Types (all exist only as declarations):

| Type | Fields |
|---|---|
| `ContactFlags` | `std::array<bool,4>`, FL, FR, RL, RR, true = stance |
| `PlannedContactSchedule` | `std::vector<double> switchTimes` (s, increasing); `std::vector<ContactFlags> phaseContactFlags` (size `switchTimes.size() + 1`) |
| `Foothold` | `V3 position` (m, odom); `V3 normal` (unit, odom) |
| `BaseEstimate` | `double time` ($t_0$, s); `V3 position` (m, odom); `V3 orientation` (rad, ZYX: yaw, pitch, roll) |
| `VelocityCommand` | `V2 planarVelocity` (m/s, heading frame, x forward, y left); `double yawRate` (rad/s) |
| `BaseReferenceSample` | `double time`; `V3 position` (m, odom); `double yaw`; `V2 planarVelocity` (m/s, odom) |
| `ReferenceParameters` | `timeStep` ($\Delta t$, s); `numberOfSteps` ($N$); `nominalBaseHeight` ($z_{\mathrm{nom}}$, m); `robotMass` ($m$, kg); `gravity` ($(0,0,-9.81)$ m/s², odom); `standingJointPositions` (rad, 12) |
| `MpcReferences` | `ocs2::TargetTrajectories targetTrajectories`; `ocs2::ModeSchedule modeSchedule`; `std::vector<Foothold> footholds` |

Sections: 1 Planned contacts and terrain, 2 Desired base trajectory, 3 State reference, 4 Input reference, 5 OCS2 handoff.

| Function | Signature | Purpose | Eq. |
|---|---|---|---|
| `computeContactMode` | `std::size_t ( const ContactFlags& )` | flags to mode number | (S1) |
| `computeContactFlags` | `ContactFlags ( std::size_t mode )` | mode number to flags | (S2) |
| `buildModeSchedule` | `ocs2::ModeSchedule ( const PlannedContactSchedule& )` | option A | (S3) |
| `buildModeScheduleFromTemplate` | `ocs2::ModeSchedule ( const ModeSequenceTemplate&, double initTime, double finalTime )` | option B, tiled from $t=0$ | (S4) |
| `computeSampleTime` | `double ( double initialTime, double timeStep, int k )` | $t_k$ | (R1) |
| `computeReferenceVelocity` | `V2 ( double yaw, const V2& planarVelocity )` | rotate command into odom | (R2) |
| `computeNextPlanarPosition` | `V2 ( const V2& position, const V2& referenceVelocity, double timeStep )` | forward-Euler position | (R3) |
| `computeNextYaw` | `double ( double yaw, double yawRate, double timeStep )` | yaw step | (R4) |
| `computeBaseHeight` | `double ( double supportHeight, double nominalBaseHeight )` | $z^{\mathrm{ref}}$ | (R5) |
| `buildBaseTrajectory` | `std::vector<BaseReferenceSample> ( const BaseEstimate&, const VelocityCommand&, double supportHeight, const ReferenceParameters& )` | $N+1$ base samples | (R6) |
| `getStateReference` | `Vec ( const V6&, const V3& p, const V3& theta, const V12& q_j )` | stack $\mathbf x_{\mathrm{ref}}$ | (R7) |
| `buildStateReference` | `Vec ( const BaseReferenceSample&, const ReferenceParameters& )` | one sample of $\mathbf x_{\mathrm{ref}}$ | (R8) |
| `computeStanceFootCount` | `int ( const ContactFlags& )` | $N_{\mathrm{st}}$ | (R9) |
| `computeFootForceReference` | `V3 ( bool isStance, int stanceFootCount, double m, const V3& g )` | weight share | (R10) |
| `getInputReference` | `Vec ( const std::array<V3,4>&, const V12& )` | stack $\mathbf u_{\mathrm{ref}}$ | (R11) |
| `buildInputReference` | `Vec ( const ContactFlags&, const ReferenceParameters& )` | one sample of $\mathbf u_{\mathrm{ref}}$ | (R12) |
| `buildTargetTrajectories` | `ocs2::TargetTrajectories ( const std::vector<BaseReferenceSample>&, const ocs2::ModeSchedule&, const ReferenceParameters& )` | $\mathcal T$ | (R13) |
| `buildMpcReferences` | `MpcReferences ( const BaseEstimate&, const VelocityCommand&, const ocs2::ModeSchedule&, const std::vector<Foothold>&, const ReferenceParameters& )` | all references of one solve | (R14) |
| `setReferenceManagerReferences` | `void ( ocs2::ReferenceManagerInterface&, const MpcReferences& )` | `setTargetTrajectories`, `setModeSchedule` | (R15) |

#### `PredictionModel.hpp`

Sections: 1 Model quantities at a candidate state, 2 Centroidal dynamics (the momentum), 3 Kinematics (the base pose and joints), 4 Flow map and discretization. Named "prediction model" rather than "dynamics" because only the momentum follows dynamics; joint-level dynamics belongs to the WBC.

| Function | Signature | Purpose | Eq. |
|---|---|---|---|
| `getConfigurationFromCentroidalState` | `Vec ( const Vec& x )` | $\mathbf q = \mathbf x_{6:24}$ | (P1) |
| `computeFootPositions` | `std::array<V3,4> ( PI&, const Vec& q )` | $\mathbf p_i = FK_i(\mathbf q)$ | (P2) |
| `computeCenterOfMassPosition` | `V3 ( PI&, const Vec& q )` | $\mathbf p_G$ | (P3) |
| `computeMomentumRate` | `V6 ( const std::array<V3,4>& f, const std::array<V3,4>& p, const V3& p_G, double m, const V3& g )` | $\frac{d}{dt}(\mathbf h_G/m)$ | (P4) |
| `computeBaseMomentumMatrixInverse` | `M6 ( const M6& A_b, double m )` | closed-form $\mathbf A_b^{-1}$ | (P5) |
| `computeBasePoseRate` | `V6 ( const M6& A_b_inv, const M6x12& A_j, const V6& h_over_m, const V12& u_j, double m )` | $(\dot{\mathbf p}_b, \dot{\boldsymbol\theta}_b)$ | (P6) |
| `getJointRate` | `V12 ( const Vec& u )` | $\dot{\mathbf q}_j = \mathbf u_{12:24}$ | (P7) |
| `buildStateDerivative` | `Vec ( const Vec& x, const Vec& u, PI&, double m, const V3& g )` | $\mathbf f(\mathbf x, \mathbf u)$ | (P8) |
| `computeRungeKutta2Step` | `Vec ( const Vec& x, const Vec& k1, const Vec& k2, double dt )` | Heun step | (P9) |
| `computeShootingDefect` | `Vec ( const Vec& nextState, const Vec& simulatedState )` | $\mathbf r_k$ | (P10) |

#### `CostManager.hpp`

Struct `PenaltyParameters { double barrierWeight; double barrierRelaxation; }` ($w = 0.1$, $\delta = 5.0$ for the cone). Sections: 1 Tracking cost, 2 Soft constraints as cost, 3 Cost over the horizon.

| Function | Signature | Purpose | Eq. |
|---|---|---|---|
| `computeStateDeviation` | `Vec ( const Vec& x, const Vec& x_ref )` | $\delta\mathbf x$ | (C1) |
| `computeInputDeviation` | `Vec ( const Vec& u, const Vec& u_ref )` | $\delta\mathbf u$ | (C2) |
| `computeInputWeight` | `Mat ( const Mat& R_f, const Mat& R_v, const Mat& J )` | $\mathbf R$ with $\mathbf J^\top\mathbf R_v\mathbf J$ | (C3) |
| `computeStageCost` | `double ( const Vec& dx, const Vec& du, const Mat& Q, const Mat& R )` | $\ell$ | (C4) |
| `computeSwingFootCost` | `double ( const std::array<V3,4>& p, const std::array<V3,4>& p_ref, const ContactFlags&, const M3& W )` | tentative swing cost | (C5) |
| `computeRelaxedBarrierPenalty` | `double ( double h, double w, double delta )` | $p(h)$ | (C6) |
| `computeFrictionConeCost` | `double ( const std::array<double,4>& penalties, const ContactFlags& )` | sum over stance feet | (C7) |
| `computeHorizonCost` | `double ( const std::vector<double>& stageCosts, const std::vector<double>& timeSteps )` | $J$ | (C8) |

#### `ConstraintsManager.hpp`

Struct `ConstraintParameters { double frictionCoefficient; double coneRegularization; }` ($\mu = 0.3$, $\epsilon^2 = 25$ N²). The header keeps the owner's original comments ("get surface normal / get friction coefficient / calculate friction cone constraints"). Sections: 1 Contact selection, 2 Terrain contact geometry, 3 Friction cone (stance), 4 Contact equalities, 5 Terrain-aware additions (tentative).

| Function | Signature | Purpose | Eq. |
|---|---|---|---|
| `isFootInStance` | `bool ( const ocs2::ModeSchedule&, std::size_t footIndex, double t )` | planned stance at $t$ | (K1) |
| `getSurfaceNormal` | `V3 ( const Foothold& )` | $\mathbf n_i$ | (K2) |
| `getFrictionCoefficient` | `double ( const ConstraintParameters& )` | $\mu$ | (K3) |
| `computeFirstTangent` | `V3 ( const V3& referenceAxis, const V3& normal )` | $\mathbf t_1$ | (K4) |
| `computeSecondTangent` | `V3 ( const V3& normal, const V3& firstTangent )` | $\mathbf t_2$ | (K5) |
| `buildContactFrame` | `M3 ( const V3& referenceAxis, const V3& normal )` | $\mathbf R_{WC,i}$ | (K6) |
| `computeContactFrameForce` | `V3 ( const M3& R_WC, const V3& f )` | $\mathbf f^C_i$ | (K7) |
| `computeFrictionConeValue` | `double ( const V3& f_C, double mu, double eps2 )` | $h_i$ | (K8) |
| `computeZeroForceResidual` | `V3 ( const V3& f )` | swing $\mathbf f_i$ | (K9) |
| `computeZeroVelocityResidual` | `V3 ( const Mat& J_i, const Vec& qdot )` | stance $\mathbf J_i\dot{\mathbf q}$ | (K10) |
| `computeNormalVelocityResidual` | `double ( const V3& v, const V3& v_ref, const V3& n )` | swing normal velocity | (K11) |
| `computeTouchdownResidual` | `V3 ( const V3& footPosition, const V3& footholdPosition )` | tentative | (K12) |
| `computeSwingClearanceValue` | `double ( const V3& footPosition, double terrainHeight, double clearance )` | tentative | (K13) |

#### `OptimalControlProblem.hpp`

Struct `OptimalControlProblemParameters { Mat stateWeight; Mat inputWeight; ConstraintParameters constraints; PenaltyParameters frictionConePenalty; }`. Sections: 1 Prediction model, 2 Cost, 3 Constraints, 4 Shared computation, 5 Assembly.

| Function | Signature | Purpose (OCS2 object) |
|---|---|---|
| `setPredictionModel` | `void ( OCP&, const PI&, const CMI&, const ModelSettings& )` | `problem.dynamicsPtr` = `LeggedRobotDynamicsAD(..., "dynamics", ...)` |
| `setTrackingCost` | `void ( OCP&, const Mat& Q, const Mat& R, const CMI&, const SMRM& )` | `costPtr->add("baseTrackingCost", LeggedRobotStateInputQuadraticCost(Q, R, info, refMgr))` |
| `buildFootKinematics` | `std::unique_ptr<ocs2::EndEffectorKinematics<scalar_t>> ( const PI&, const CMI&, const ModelSettings&, const std::string& footName )` | `PinocchioEndEffectorKinematicsCppAd` |
| `setFrictionConeConstraint` | `void ( OCP&, const SMRM&, const CMI&, const OptimalControlProblemParameters&, std::size_t contactIndex, const std::string& footName )` | `softConstraintPtr->add(foot+"_frictionCone", StateInputSoftConstraint(FrictionConeConstraint, RelaxedBarrierPenalty))` |
| `setContactConstraints` | `void ( OCP&, const SMRM&, const CMI&, const EndEffectorKinematics&, std::size_t, const std::string& )` | `equalityConstraintPtr`: `_zeroForce`, `_zeroVelocity`, `_normalVelocity` |
| `setPreComputation` | `void ( OCP&, const PI&, const CMI&, const SMRM&, const ModelSettings& )` | `LeggedRobotPreComputation` |
| `buildOptimalControlProblem` | `OCP ( const PI&, const CMI&, const SMRM&, const ModelSettings&, const OptimalControlProblemParameters& )` | all of the above, no final cost |

#### `MpcSolver.hpp`

Struct `MpcPolicy { ocs2::PrimalSolution primalSolution; ocs2::CommandData commandData; ocs2::PerformanceIndex performanceIndices; }`. Sections: 1 Solver setup, 2 Solve on the MPC node timer.

| Function | Signature | Purpose |
|---|---|---|
| `buildInitializer` | `std::unique_ptr<ocs2::Initializer> ( const CMI&, const SMRM& )` | `LeggedRobotInitializer(info, refMgr, true)` |
| `buildSqpMpc` | `std::unique_ptr<ocs2::SqpMpc> ( const ocs2::mpc::Settings&, const ocs2::sqp::Settings&, const OCP&, const ocs2::Initializer&, std::shared_ptr<SMRM> )` | `SqpMpc` + `setReferenceManager` |
| `initializeMpc` | `void ( ocs2::SqpMpc&, const ocs2::TargetTrajectories& )` | `reset()` and first target |
| `updateMpc` | `bool ( ocs2::SqpMpc&, const ocs2::SystemObservation& )` | `mpc.run(observation.time, observation.state)` |
| `getMpcPolicy` | `MpcPolicy ( ocs2::SqpMpc&, const ocs2::SystemObservation& )` | primal solution, command data, performance indices |

Commented out at the end of the header (thread option): struct `PolicySample { Vec optimizedState; Vec optimizedInput; std::size_t plannedMode; }`, `buildMpcMrtInterface`, `initializeThreadedMpc`, `updateThreadedMpc`, `updateActivePolicy`, `computePolicySample`.

---

## 4. The mathematics, in pipeline order

### 4.1 State and input

**State** (OCS2 centroidal model, `centroidalModelType 0`):

$$
\mathbf x = \begin{bmatrix}\mathbf h_G/m\\ \mathbf p_b\\ \boldsymbol\theta_b\\ \mathbf q_j\end{bmatrix} \in \mathbb R^{24}
$$

| Index | Symbol | Meaning | Unit | Frame |
|---|---|---|---|---|
| 0:3 | $\mathbf l_G/m$ | linear centroidal momentum / mass = CoM velocity | m/s | axes of $W$ |
| 3:6 | $\mathbf k_G/m$ | angular momentum about the CoM / mass | m²/s | axes of $W$ |
| 6:9 | $\mathbf p_b$ | base position | m | $W$ |
| 9:12 | $\boldsymbol\theta_b = (\psi, \theta, \phi)$ | ZYX Euler angles: yaw, pitch, roll | rad | $W \to B$ |
| 12:24 | $\mathbf q_j$ | joint angles | rad | — |

**Input:**

$$
\mathbf u = \begin{bmatrix}\mathbf f_1\\ \mathbf f_2\\ \mathbf f_3\\ \mathbf f_4\\ \mathbf u_j\end{bmatrix} \in \mathbb R^{24}
$$

| Index | Symbol | Meaning | Unit | Frame |
|---|---|---|---|---|
| 0:3, 3:6, 6:9, 9:12 | $\mathbf f_{FL}, \mathbf f_{FR}, \mathbf f_{RL}, \mathbf f_{RR}$ | contact forces on the robot at each foot | N | $W$ |
| 12:24 | $\mathbf u_j = \dot{\mathbf q}_j$ | commanded joint velocities | rad/s | — |

Joint velocities are inputs, not states: the legs are planned kinematically and torques are left to the WBC. Generalized coordinates (OCS2 Euler form, Pinocchio root = translation + spherical ZYX, $n_q = n_v = 18$):

$$
\mathbf q = (\mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j) = \mathbf x_{6:24} \in \mathbb R^{18}, \qquad \mathbf v = (\dot{\mathbf p}_b,\ \dot{\boldsymbol\theta}_b,\ \dot{\mathbf q}_j) = \dot{\mathbf q} \in \mathbb R^{18}
$$

`CentroidalModelInfo`: `generalizedCoordinatesNum` 18, `actuatedDofNum` 12, `stateDim` 24, `inputDim` 24, $m$ from `pinocchio::computeTotalMass` (Go2: 15.10 kg per P2; the P1 config uses 15.098 kg). Feet `FL_foot`, `FR_foot`, `RL_foot`, `RR_foot`. Nominal joints $(0, 0.72, -1.44)$ rad per leg.

**Joint-order caution.** Force blocks follow the `feet` list (FL, FR, RL, RR). The joint block follows Pinocchio's tree order; equation reference P2 infers FL, FR, RL, RR (urdfdom sorts by name), while the comments in Go2 `task.info` say FL, RL, FR, RR. Not verified by running; print the model before writing per-leg weights.

### 4.2 Prediction model: centroidal dynamics (P1-P8)

**Configuration from state (P1):** $\mathbf q = \mathbf x_{6:24}$.

**Foot positions (P2):** $\mathbf p_i = FK_i(\mathbf q) \in \mathbb R^3$, m, $W$ (`pinocchio::forwardKinematics`, `data.oMf[foot].translation`).

**Centre of mass (P3):** $\mathbf p_G = \frac{1}{m}\sum_\ell m_\ell\,\mathbf p_\ell(\mathbf q)$ (`pinocchio::centerOfMass`).

**Momentum rate (P4)**, Newton-Euler for the whole body, $m = 15.10$ kg, $\mathbf g = (0, 0, -9.81)$ m/s² (hard-coded in OCS2):

$$
\frac{d}{dt}\Big(\frac{\mathbf h_G}{m}\Big) = \frac{1}{m}\begin{bmatrix} m\,\mathbf g + \sum_{i=1}^{4}\mathbf f_i \\ \sum_{i=1}^{4}(\mathbf p_i - \mathbf p_G)\times\mathbf f_i \end{bmatrix} \quad [\mathrm{m/s^2};\ \mathrm{m^2/s^2}]
$$

The sum runs over all four feet; swing forces are zero only because of the zero-force constraint (K9).

**Centroidal momentum matrix** (`pinocchio::computeCentroidalMap`, `data.Ag`):

$$
\mathbf h_G = \mathbf A_G(\mathbf q)\,\mathbf v = \mathbf A_b\,\dot{\mathbf q}_b + \mathbf A_j\,\dot{\mathbf q}_j, \qquad \mathbf A_G = [\mathbf A_b\ \ \mathbf A_j] \in \mathbb R^{6\times 18},\ \mathbf A_b \in \mathbb R^{6\times6},\ \mathbf A_j \in \mathbb R^{6\times12}
$$

**Base block and its inverse (P5).** Translation of the base moves the CoM with it and adds no angular momentum about the CoM:

$$
\mathbf A_b = \begin{bmatrix} m\,\mathbf I_3 & \mathbf A_{b,12} \\ \mathbf 0 & \mathbf A_{b,22} \end{bmatrix}
\quad\Longrightarrow\quad
\mathbf A_b^{-1} = \begin{bmatrix} \tfrac{1}{m}\mathbf I_3 & -\tfrac{1}{m}\mathbf A_{b,12}\mathbf A_{b,22}^{-1} \\ \mathbf 0 & \mathbf A_{b,22}^{-1} \end{bmatrix}
$$

Only the 3×3 block $\mathbf A_{b,22}$ is inverted; it is singular at pitch $\pm 90°$ (through $\mathbf T$). OCS2: `computeFloatingBaseCentroidalMomentumMatrixInverse`. The companion offers `A_b.partialPivLu().solve(...)` as a robust alternative.

**Base pose rate (P6)**, a kinematic map (`getPinocchioJointVelocity`):

$$
\begin{bmatrix}\dot{\mathbf p}_b \\ \dot{\boldsymbol\theta}_b\end{bmatrix} = \mathbf A_b^{-1}\Big(m\,\frac{\mathbf h_G}{m} - \mathbf A_j\,\mathbf u_j\Big)
$$

(Equation reference 09/02 writes the same as $\dot{\mathbf q}_b = \mathbf A_b^{-1}(\mathbf h_G - \mathbf A_j\dot{\mathbf q}_j)$.)

**Joint rate (P7):** $\dot{\mathbf q}_j = \mathbf u_j = \mathbf u_{12:24}$.

**Flow map (P8):**

$$
\dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u) = \Big(\frac{d}{dt}\frac{\mathbf h_G}{m},\ \dot{\mathbf p}_b,\ \dot{\boldsymbol\theta}_b,\ \dot{\mathbf q}_j\Big) \in \mathbb R^{24}
$$

OCS2 `PinocchioCentroidalDynamicsAD` records this with CppAD on $(\mathbf x, \mathbf u) \in \mathbb R^{48}$ and generates first-order derivatives; `LeggedRobotDynamicsAD` forwards to it. CppAD libraries go to `<modelFolderCppAd>/<name>/cppad_generated/`; Go2 uses `ocs2_cpp_ad/go2` (QRC prepends `$HOME`) with `recompileLibrariesCppAd false`, so a changed URDF, mass, foot list or model type silently loads the old library unless the folder is deleted.

**Euler-angle kinematics** (OCS2 `RotationDerivativesTransforms.h`), $c_\psi = \cos\psi$, etc.:

$$
\boldsymbol\omega_W = \mathbf T(\boldsymbol\theta_b)\,\dot{\boldsymbol\theta}_b = \begin{bmatrix} 0 & -s_\psi & c_\theta c_\psi \\ 0 & c_\psi & c_\theta s_\psi \\ 1 & 0 & -s_\theta \end{bmatrix}\dot{\boldsymbol\theta}_b,
\qquad
\dot{\boldsymbol\theta}_b = \mathbf T^{-1}\boldsymbol\omega_W = \begin{bmatrix} c_\psi s_\theta / c_\theta & s_\psi s_\theta / c_\theta & 1 \\ -s_\psi & c_\psi & 0 \\ c_\psi / c_\theta & s_\psi / c_\theta & 0 \end{bmatrix}\boldsymbol\omega_W
$$

Rates to body angular velocity (the motion subspace of Pinocchio's `SphericalZYX`, which is why $\mathbf v$ holds Euler rates):

$$
\boldsymbol\omega_B = \begin{bmatrix} -s_\theta & 0 & 1 \\ c_\theta s_\phi & c_\phi & 0 \\ c_\phi c_\theta & -s_\phi & 0 \end{bmatrix}\dot{\boldsymbol\theta}_b
$$

**Single-rigid-body alternative** (`centroidalModelType 1`, not used): $\mathbf A_j = \mathbf 0$ and $\mathbf A_b^{\mathrm{SRBD}} = \begin{bmatrix} m\mathbf I_3 & m[\mathbf r]_\times\mathbf T \\ \mathbf 0 & \mathbf R_{WB}\mathbf I_G^{\mathrm{nom}}\mathbf R_{WB}^\top\mathbf T\end{bmatrix}$, $\mathbf r = \mathbf R_{WB}\mathbf r^{\mathrm{nom}}$, $\mathbf p_G = \mathbf p_b - \mathbf R_{WB}\mathbf r^{\mathrm{nom}}$, with $\mathbf I_G^{\mathrm{nom}}$ and $\mathbf r^{\mathrm{nom}}$ from `ccrba` at the nominal posture.

### 4.3 Observation construction

**Input contract.** `MpcNode` subscribes to `odom` and `joint_states` (not to a `RigidBodyState` message, which nobody publishes). `nav_msgs/Odometry` from `state_estimation` has pose in `odom` and twist in `child_frame_id` = `base` (REP 105).

**Time (M1):** $t = t_{\mathrm{sec}} + 10^{-9}t_{\mathrm{nanosec}}$. The observation time is the odometry stamp (QRC and legged_control instead accumulate the control period).

**Joints (M2):** $q_j[j] = \texttt{position}[n_j]$, $\dot q_j[j] = \texttt{velocity}[n_j]$, $n_j$ the index of model joint name $j$ in the message.

**Quaternion to ZYX (M3)**, unit quaternion $(w, x, y, z)$ of the base in odom:

$$
\psi = \operatorname{atan2}\big(2(wz + xy),\ 1 - 2(y^2 + z^2)\big), \quad \theta = \arcsin\big(\operatorname{clip}(2(wy - zx), -1, 1)\big), \quad \phi = \operatorname{atan2}\big(2(wx + yz),\ 1 - 2(x^2 + y^2)\big)
$$

**Twist to odom (M4):** $\mathbf v_W = \mathbf R_{WB}(w,x,y,z)\,\mathbf v_B$ for both linear and angular parts.

**Rigid-body state (M5)**, 36 values, OCS2 order, same layout in legged_control, QRC and `RigidBodyState.msg`:

$$
\mathbf s = \big(\boldsymbol\theta_b,\ \mathbf p_b,\ \mathbf q_j,\ \boldsymbol\omega_W = \mathbf R_{WB}\boldsymbol\omega_B,\ \dot{\mathbf p}_b = \mathbf R_{WB}\mathbf v_B,\ \dot{\mathbf q}_j\big) \in \mathbb R^{36}
$$

| Index | 0:3 | 3:6 | 6:18 | 18:21 | 21:24 | 24:36 |
|---|---|---|---|---|---|---|
| Content | ZYX (rad) | position (m, odom) | joints (rad) | angular velocity (rad/s, **world**) | linear velocity (m/s, world) | joint velocities (rad/s) |

**Twist-frame trap.** If `state_estimation` runs with `twist_frame: world` (needed only for QRC's `FromOdomTopic`), M4 rotates the twist a second time. `child_frame_id` stays `base` either way, so the MPC cannot detect it.

**Generalized configuration and velocity (O1-O3):**

$$
\mathbf q = (\mathbf p_b,\ \boldsymbol\theta_b,\ \mathbf q_j), \qquad \mathbf v = \big(\dot{\mathbf p}_b,\ \mathbf T^{-1}(\boldsymbol\theta_b)\,\boldsymbol\omega_W,\ \dot{\mathbf q}_j\big)
$$

**Momentum (O4-O6):**

$$
\frac{\mathbf h_G}{m} = \frac{1}{m}\mathbf A_G(\mathbf q)\begin{bmatrix}\dot{\mathbf p}_b \\ \mathbf T^{-1}(\boldsymbol\theta_b)\,\boldsymbol\omega_W \\ \dot{\mathbf q}_j\end{bmatrix}
$$

Measured velocities enter the MPC state only through this momentum.

**Yaw unwrapping (O7):**

$$
\psi_k = \psi_{k-1} + \operatorname{wrap}_{(-\pi, \pi]}\big(\tilde\psi_k - \psi_{k-1}\big)
$$

Needed because the tracking cost subtracts Euler angles directly.

**Estimated state (O8-O9):**

$$
\mathbf x_{\mathrm{est}} = \Big(\tfrac{1}{m}\mathbf A_G(\mathbf q)\,\mathbf v,\ \hat{\mathbf p}_b,\ (\psi_k, \hat\theta, \hat\phi),\ \tilde{\mathbf q}_j\Big) \in \mathbb R^{24}
$$

Equivalent library call: `ocs2::CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel(s)` followed by the yaw unwrapping both running controllers add.

**Observation (O10):**

$$
\mathcal O = \big(t,\ \mathbf x_{\mathrm{est}},\ \mathbf u_{\mathrm{last}},\ \mathrm{mode}_{\mathrm{meas}}\big), \qquad \mathrm{mode}_{\mathrm{meas}} = 8\tilde c_{FL} + 4\tilde c_{FR} + 2\tilde c_{RL} + \tilde c_{RR}
$$

`ocs2::SystemObservation{mode, time, state, input}`. $\mathbf u_{\mathrm{last}}$ is the last evaluated policy input, the nominal input before the first policy. The measured mode is kept separate from the planned schedule so an early touchdown cannot rewrite the plan. Facts that bear on this:

- No topic carries measured contacts. `state_estimation` computes the flags ($\|\mathbf F\| > 15$ N, stale after 0.05 s) but does not publish them. The state-output review proposes a `bool[4]` + stamp message published from `state_estimation`.
- `SqpMpc::run` takes only `observation.time` and `observation.state` (`updateMpc` pseudocode); `input` and `mode` reach the policy message through `CommandData::mpcInitObservation_`.
- In the node design the MPC does not evaluate its policy each tick, so "last evaluated input" has no producer yet (Decision D12).

### 4.4 Mode schedule

**Encoding (S1, S2)**, 4-bit mask, bit 3 FL ... bit 0 RR, identical to OCS2's legged mode numbers (verified in `MotionPhaseDefinition.h`):

$$
\mathrm{mode} = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}, \qquad c_{FL} = \lfloor \mathrm{mode}/8 \rfloor \bmod 2,\ \dots,\ c_{RR} = \mathrm{mode} \bmod 2
$$

Trot modes: 9 = FL+RR (`LF_RH`), 6 = FR+RL (`RF_LH`), 15 = `STANCE`.

**OCS2 `ModeSchedule`**: event times $t_1 < \dots < t_n$ and modes $m_0, \dots, m_n$ ($n+1$ modes). `modeAtTime(t)` returns $m_{j(t)}$ with $j(t) = |\{i : t_i < t\}|$ (`lookup::findIndexInTimeArray`); at exactly $t = t_e$ the pre-event mode is returned.

**Option A (active): `GaitSchedule` from `locomotion_reference` (S3, M7).**

`GaitSchedule.msg` fields:

| Field | Type | Meaning |
|---|---|---|
| `header` | `std_msgs/Header` | stamp = when the schedule was computed |
| `horizon` | `float64` | window length from `header.stamp`, s (one gait period, 0.6 s) |
| `event_times` | `float64[]` | start of each phase, ROS time (sim time), sorted; `event_times[0] = header.stamp` |
| `contacts` | `uint8[]` | same length; `contacts[k]` holds from `event_times[k]` to `event_times[k+1]` (the last until `header.stamp + horizon`); leg $i$: `(contacts[k] >> (3 - i)) & 1` |
| constants | `uint8` | `TROT_FL_RR = 9`, `TROT_FR_RL = 6`, `STANCE = 15` |

Conversion: switch times $= \texttt{event\_times}[1:]$, phase flags from `contacts[k]`, so the mask equals the OCS2 mode. Example at $t = 0.1$ s: `event_times [0.1, 0.3, 0.6]`, `contacts [9, 6, 9]`. Gait parameters (`gait.yaml`): period 0.6 s, duty factor 0.5, phase offsets $\phi = (0, 0.5, 0.5, 0)$ for FL, FR, RL, RR.

**Horizon coverage problem.** The window is 0.6 s; the MPC horizon is 1.0 s. `buildModeSchedule` pseudocode: "past its end, repeat its last period (the trot is periodic) until $t_f$, or raise the gait scheduler's window to the horizon". The Diagram Description lists the gait-scheduler horizon as 1.0 s; the code publishes 0.6 s.

**Option B (commented out): OCS2 gait template (S4, M9).** `ocs2_msgs/ModeSchedule` (`float64[] event_times`, `int8[] mode_sequence`) holding a template: switching times $\tau_0 = 0, \dots, \tau_m = T$ and modes $\mathrm{mode}_0, \dots, \mathrm{mode}_{m-1}$, as OCS2's gait keyboard publisher sends. Tiled over the horizon from $t = 0$:

$$
\mathcal M = \big\{(mT + \tau_j,\ \mathrm{mode}_j)\ :\ mT + \tau_j \in (t_0, t_f)\big\}, \qquad m \ge \lfloor t_0 / T \rfloor
$$

keeping the mode in force at $t_0$ first. Tiling from $t = 0$ (not from arrival time, as `ocs2::legged_robot::GaitSchedule::insertModeSequenceTemplate` does) keeps the phase equal to the gait scheduler's $\lfloor t/(T/2) \rfloor$. Go2 `gait.info` trot template: modes `LF_RH`, `RF_LH`, switching times 0.0, 0.3, 0.6.

**What OCS2's reference manager does with a schedule (running code, matters for both options).** `ocs2::legged_robot::SwitchedModelReferenceManager`:

- `setModeSchedule(ms)` stores `ms` in the base `ReferenceManager` buffer and also calls `gaitSchedulePtr_->setModeSchedule(ms)`.
- Before every solve (`preSolverRun`) it swaps buffers and calls `modifyReferences`, which **replaces** the mode schedule with `gaitSchedulePtr_->getModeSchedule(t0 - T, tf + T)` ($T = t_f - t_0$) and updates the swing splines with `terrainHeight = 0`.
- `GaitSchedule::getModeSchedule` erases events before the lower bound (setting the first remaining mode to `STANCE`), erases the last event and mode, and tiles its stored `modeSequenceTemplate_` from the last remaining event to the upper bound.

So a schedule pushed through `setReferenceManagerReferences` into an unmodified `SwitchedModelReferenceManager` is edited and extended by OCS2's template logic (Decision D2).

### 4.5 Reference generation

**Horizon samples (R1):** $t_k = t_0 + k\,\Delta t$, $k = 0, \dots, N$, $T_h = N\Delta t$, $t_0$ the base-estimate stamp.

**Command (M6):** $\mathbf v_{\mathrm{cmd}} = (v_x, v_y)$ m/s in the heading frame (base rotated by yaw only), $\omega_{\mathrm{cmd},z}$ rad/s; `linear.z`, roll and pitch rates ignored.

**Velocity into odom (R2):**

$$
\mathbf v_{\mathrm{ref}} = \mathbf R_z(\psi^{\mathrm{ref}})\,\mathbf v_{\mathrm{cmd}}, \qquad \mathbf R_z(\psi) = \begin{bmatrix}\cos\psi & -\sin\psi\\ \sin\psi & \cos\psi\end{bmatrix}
$$

**Planar position (R3).** Proposed discrete step (forward Euler):

$$
\mathbf p_{xy}^{\mathrm{ref}}[k+1] = \mathbf p_{xy}^{\mathrm{ref}}[k] + \Delta t\,\mathbf v_{\mathrm{ref}}[k]
$$

Exact solution for a constant command (the chord of the arc along the mid-arc heading), $\operatorname{sinc}(a) = \sin a / a$, $\operatorname{sinc}(0) = 1$, $s = t - t_0$:

$$
\mathbf p_{xy}^{\mathrm{ref}}(s) = \mathbf p_{0,xy} + \int_0^s \mathbf R_z(\psi_0 + \omega\tau)\,\mathbf v_{\mathrm{cmd}}\,d\tau = \mathbf p_{0,xy} + s\,\operatorname{sinc}\!\big(\tfrac{\omega s}{2}\big)\,\mathbf R_z\big(\psi_0 + \tfrac{\omega s}{2}\big)\,\mathbf v_{\mathrm{cmd}}
$$

The Euler step equals the arc only for $\omega = 0$; otherwise its error shrinks linearly with $\Delta t$. The earlier implementation P1 (branch `feat/mpc-references`, unmerged) used the exact arc. Example: $v_x = 0.5$ m/s, $\omega = 1$ rad/s, $T_h = 1$ s: QRC's `TargetManager` aims 0.50 m straight ahead; the arc ends 0.48 m away at 0.5 rad to the side, about 0.23 m left of the chord.

**Yaw (R4):** $\psi^{\mathrm{ref}}[k+1] = \psi^{\mathrm{ref}}[k] + \Delta t\,\omega_{\mathrm{cmd},z}$ (exact for constant $\omega$); $\psi^{\mathrm{ref}}[0]$ is the unwrapped estimated yaw.

**Base height (R5):** $z_b^{\mathrm{ref}} = h_{\mathrm{support}} + z_{\mathrm{nom}}$, $z_{\mathrm{nom}} = 0.35$ m, $h_{\mathrm{support}} = 0$ for the flat-ground baseline (later from the planned footholds).

**Base trajectory (R6):** samples $(t_k,\ (\mathbf p_{xy}^{\mathrm{ref}}[k], z_b^{\mathrm{ref}}),\ \psi^{\mathrm{ref}}[k],\ \mathbf v_{\mathrm{ref}}[k])$, starting from the estimated XY and yaw.

**State reference (R7, R8):**

$$
\mathbf x_{\mathrm{ref}} = \Big(\underbrace{v_{\mathrm{ref},x},\ v_{\mathrm{ref},y},\ 0}_{\mathbf l_G/m},\ \underbrace{0, 0, 0}_{\mathbf k_G/m},\ \mathbf p_b^{\mathrm{ref}},\ (\psi^{\mathrm{ref}}, 0, 0),\ \underbrace{(0, 0.72, -1.44)\times 4}_{\mathbf q_j^{\mathrm{ref}}}\Big)
$$

Roll, pitch and angular momentum are zero (flat ground; angular momentum zero even when turning). P1 instead blended $(z, \theta, \phi)$ from the estimate to the nominal posture over $\tau = 0.2$ s: $\alpha(s) = \min(1, s/\tau)$, $(z,\theta,\phi)^{\mathrm{ref}} = (1-\alpha)(z_0,\theta_0,\phi_0) + \alpha(h_{\mathrm{sup}} + z_{\mathrm{nom}}, \theta_{\mathrm{ter}}, \phi_{\mathrm{ter}})$.

**Stance count and force reference (R9, R10):**

$$
N_{\mathrm{st}} = \sum_{i=1}^{4}c_i, \qquad \mathbf f_{\mathrm{ref},i} = \begin{cases} -m\mathbf g/N_{\mathrm{st}}, & c_i = 1,\ N_{\mathrm{st}} > 0 \\ \mathbf 0, & c_i = 0 \ \text{or}\ N_{\mathrm{st}} = 0 \end{cases}
$$

With $\mathbf g = (0, 0, -9.81)$ this is $(0, 0, mg/N_{\mathrm{st}})$: 37.0 N per foot in four-foot stance, 74.1 N in a trot ($mg = 148.1$ N). A cost reference, not a force feasible on every slope. Identical to OCS2 `weightCompensatingInput` (which hard-codes 9.81).

**Input reference (R11, R12):** $\mathbf u_{\mathrm{ref}} = (\mathbf f_{\mathrm{ref},1}, \dots, \mathbf f_{\mathrm{ref},4},\ \mathbf 0_{12})$.

**Target trajectories (R13):** $\mathbf c[k] = \mathrm{flags}(\mathcal M(t_k))$, $\mathcal T = (\{t_k\}, \{\mathbf x_{\mathrm{ref}}[k]\}, \{\mathbf u_{\mathrm{ref}}[k]\})$. OCS2 interpolates linearly between samples and holds the end values.

**All references (R14):** $\mathcal R = (\mathcal T,\ \mathcal M,\ \{(\mathbf p_i^{\mathrm{foot}}, \mathbf n_i)\})$. `TargetTrajectories` holds only state and input references; footholds and swing curves travel separately.

**Handoff (R15):** `referenceManager.setTargetTrajectories(T)`; `referenceManager.setModeSchedule(M)`. Footholds and swing trajectories "are provided separately, to the constraints"; no function does this yet.

**Fact: the input reference is not used by the OCS2 cost.** `LeggedRobotStateInputQuadraticCost` (used by `setTrackingCost`) ignores the input knots of the targets and builds $\mathbf u_{\mathrm{nom}}(t)$ itself from the planned contact flags. R10-R12 match it numerically, so they only matter if the cost is replaced (Decision D4).

**Comparison of reference generators.**

| Step | Stubs (this package) | P1 `feat/mpc-references` (unmerged) | QRC `TargetManager` | legged_control |
|---|---|---|---|---|
| Knots | $N+1$ on $\Delta t$ | 68 knots, $T_h/N$ = 0.014925 s | 2 ($t_0$, $t_0 + T_h$) | 2 |
| Position | forward Euler | exact arc | straight chord $\mathbf R(\psi,\theta,\phi)\mathbf v_{\mathrm{cmd}}T_h$ | same chord |
| Height, pitch, roll | jump to $z_{\mathrm{nom}}$, 0, 0 | 0.2 s blend | jump to 0.35 m, 0, 0 | jump to `comHeight` |
| Input knots | $mg/N_{\mathrm{st}}$ | $mg/N_{\mathrm{st}}$ | zero (cost builds its own) | zero |
| Command timeout | not specified | 0.2 s | held `frequency/5` ticks (0.2 s) | rebuilt on each message |
| Rate | each `mpcUpdate` | 100 Hz node | every controller tick | each `cmd_vel` |

### 4.6 Cost

**Deviations (C1, C2):** $\delta\mathbf x = \mathbf x - \mathbf x_{\mathrm{ref}}(t)$, $\delta\mathbf u = \mathbf u - \mathbf u_{\mathrm{nom}}(t)$.

**Input weight (C3):**

$$
\mathbf R = \begin{bmatrix}\mathbf R_f & \mathbf 0 \\ \mathbf 0 & \mathbf J^\top\mathbf R_v\,\mathbf J\end{bmatrix}, \qquad \mathbf J = \begin{bmatrix}\mathbf J_1 \\ \vdots \\ \mathbf J_4\end{bmatrix} \in \mathbb R^{12\times 12}
$$

$\mathbf J_i \in \mathbb R^{3\times12}$: joint columns of foot $i$'s translational Jacobian (`LOCAL_WORLD_ALIGNED`), evaluated once at `initialState`. Each $\mathbf J_i$ has columns only for its own leg, so the block is block-diagonal per leg. $\tfrac12\mathbf u_j^\top\mathbf J^\top\mathbf R_v\mathbf J\mathbf u_j = \tfrac52\sum_i\|\mathbf J_i\mathbf u_j\|^2$ penalizes foot speed relative to the base.

**Stage cost (C4):**

$$
\ell(\mathbf x, \mathbf u, t) = \tfrac12\,\delta\mathbf x^\top\mathbf Q\,\delta\mathbf x + \tfrac12\,\delta\mathbf u^\top\mathbf R\,\delta\mathbf u
$$

Gradient $(\mathbf Q\delta\mathbf x, \mathbf R\delta\mathbf u)$, Hessian $(\mathbf Q, \mathbf R)$, exact.

**Go2 weights (`go2_description/config/ocs2/task.info`).** $\mathbf Q$ diagonal, scaling 1:

| Block | Entries |
|---|---|
| $\mathbf h_G/m$ ($v_x, v_y, v_z, L_x/m, L_y/m, L_z/m$) | 15, 15, 100, 10, 30, 30 |
| $\mathbf p_b$ ($x, y, z$) | 1000, 1000, 1500 |
| $\boldsymbol\theta_b$ ($\psi, \theta, \phi$) | 100, 300, 300 |
| each leg (hip, thigh, calf) | 5, 5, 2.5 |

$\mathbf R$ in task space, scaling $10^{-3}$: forces 1.0 each, so $\mathbf R_f = 10^{-3}\mathbf I_{12}$; foot velocities 5000 each, so $\mathbf R_v = 5\,\mathbf I_{12}$. Initial state: height 0.35 m, joints $(0, 0.72, -1.44)$. legged_control uses identical numbers (Aliengo force weight 5.0).

**Swing-foot position cost (C5, tentative target addition, not in any running code):**

$$
\ell_{\mathrm{swing}} = \tfrac12\sum_{i:\,c_i = 0}\big\|FK_i(\mathbf q) - \mathbf p_i^{\mathrm{ref}}(t)\big\|^2_{\mathbf W_i}
$$

**Relaxed log barrier (C6)**, OCS2 `RelaxedBarrierPenalty` (verified in source):

$$
p(h) = \begin{cases} -w\ln h, & h > \delta \\ w\Big(-\ln\delta + \tfrac12\big(\tfrac{h - 2\delta}{\delta}\big)^2 - \tfrac12\Big), & h \le \delta \end{cases}
\qquad
p'(h) = \begin{cases} -w/h \\ w(h - 2\delta)/\delta^2 \end{cases}
\qquad
p''(h) = \begin{cases} w/h^2 \\ w/\delta^2 \end{cases}
$$

Value, slope ($-w/\delta$) and curvature ($w/\delta^2$) are continuous at $h = \delta$. Friction cone: $w = 0.1$, $\delta = 5.0$ (OCS2 names them `mu`, `delta`; the barrier `mu` is not the friction coefficient). Self-collision (running only): $(10^{-2}, 10^{-3})$.

**Friction cone cost (C7):** $\ell_{\mathrm{cone}}(t) = \sum_{i:\,c_i(t) = 1} p(h_i(\mathbf x, \mathbf u))$.

**Quadratic model of a soft constraint** (OCS2 `MultidimensionalPenalty`, quadratic-order constraint):

$$
\nabla^2 \ell_{\mathrm{cone}} \approx \mathbf J_h^\top\operatorname{diag}(p''(h_i))\,\mathbf J_h + \sum_i p'(h_i)\,\nabla^2 h_i
$$

$h_i$ is concave ($\nabla^2 h \preceq 0$) and $p' < 0$, so the second term is positive semidefinite; a Hessian shift $\eta = 10^{-6}$ is subtracted from the constraint Hessian on the whole $24\times24$ diagonal.

**Worked numbers.** At the nominal four-foot force, $h = 0.3\cdot37.0 - 5 = 6.1$; in a trot $h = 0.3\cdot74.1 - 5 = 17.2$ (P3 rounds to 17.1): both just inside the log branch. At $h = 17.1$: $p \approx -0.28$, $p' \approx -5.9\times10^{-3}$ N⁻¹, $p'' \approx 3.4\times10^{-4}$ N⁻². The barrier gradient is small next to the force tracking weights, so the cone is a soft guide, not a guarantee.

**Horizon cost (C8):**

$$
J = \int_{t_0}^{t_0 + T_h}\big(\ell + \ell_{\mathrm{cone}}\big)\,dt \;\approx\; \sum_{k=0}^{N-1}\Delta t_k\,\big(\ell(\mathbf x_k, \mathbf u_k, t_k) + \ell_{\mathrm{cone}}(t_k)\big)
$$

Forward-Euler (rectangle) quadrature over the shooting nodes. **No terminal cost** (`finalCostPtr` empty in all three implementations; legged_control declares `LeggedRobotStateQuadraticCost` but never uses it). Without a terminal cost or set, recursive feasibility and stability are not established.

### 4.7 Constraints

**Mode selection (K1):** $c_i(t) = \mathrm{flags}(\mathcal M(t))_i$. Stance ($c_i = 1$): friction cone, zero velocity. Swing ($c_i = 0$): zero force, normal velocity. In OCS2 each term holds a reference to the reference manager and reports `isActive(t)`; contact is never decided by the optimizer.

**Contact frame (K2-K6), proposed terrain-aware version.** $\mathbf n_i$ unit normal in odom at the planned foothold; $\mathbf a$ a reference axis (for example the heading):

$$
\mathbf t_1 = \frac{\mathbf a - (\mathbf a^\top\mathbf n)\mathbf n}{\|\mathbf a - (\mathbf a^\top\mathbf n)\mathbf n\|}, \qquad \mathbf t_2 = \mathbf n \times \mathbf t_1, \qquad \mathbf R_{WC,i} = [\mathbf t_1\ \ \mathbf t_2\ \ \mathbf n_i] \in SO(3)
$$

Undefined when $\mathbf a \parallel \mathbf n$. On flat ground $\mathbf n = \mathbf e_z$ and $\mathbf R_{WC}$ is a yaw rotation, which leaves the cone unchanged.

**Contact-frame force (K7):** $\mathbf f_i^C = \mathbf R_{WC,i}^\top\mathbf f_i$ (running code: $\mathbf R_{WC} = \mathbf I$, world frame).

**Friction cone (K8).** Exact Coulomb cone with unilateral contact: $\sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2} \le \mu f^C_{i,z}$, $f^C_{i,z} \ge 0$. Smoothed, as computed:

$$
h_i = \mu\big(f^C_{i,z} + f_{\mathrm{grip}}\big) - \sqrt{(f^C_{i,x})^2 + (f^C_{i,y})^2 + \epsilon^2} \ge 0
$$

$\mu = 0.3$ (configured, not measured; OCS2 `Config` default 0.7 is overwritten), $\epsilon^2 = 25$ N² (OCS2 `regularization`; P3 writes it as $\epsilon = 25$, same number inside the root), $f_{\mathrm{grip}} = 0$. The zero crossing at zero tangential force moves to $f_z = \sqrt{25}/0.3 = 16.7$ N. Gradient in the local force, $s = \sqrt{f_x^2 + f_y^2 + \epsilon^2}$: $\partial h/\partial\mathbf f^C = (-f_x/s,\ -f_y/s,\ \mu)$; Hessian $-\frac{1}{s^3}\begin{bmatrix} f_y^2 + \epsilon^2 & -f_xf_y & 0 \\ -f_xf_y & f_x^2 + \epsilon^2 & 0 \\ 0 & 0 & 0\end{bmatrix}$. State gradient zero.

**Terrain normal in OCS2.** `FrictionConeConstraint::setSurfaceNormalInWorld` throws "not implemented"; the terrain-frame cone needs our own constraint class (09/06 suggests `StateInputConstraintCppAd` with $\mathbf R_{WC,i}$ as a run-time parameter via `getParameters(t, ...)`).

**Hard versus soft.** On the Go2 the cone is a soft constraint (`softConstraintPtr`). The hard option (`inequalityConstraintPtr`, flag `use_hard_friction_cone_constraint`) is linearized by SQP but `SqpSolver` passes no inequality rows to HPIPM, so under SQP a hard cone is only reported in $\mathrm{SSE}_{\mathrm{ineq}}$, never enforced. Only `IpmMpc` enforces hard inequalities. `sqp.inequalityConstraintMu/Delta` (0.1, 5.0) are loaded but read nowhere.

**Zero force in swing (K9):** $\mathbf f_i = \mathbf 0$, 3 rows, exactly linear (selector Jacobian).

**Zero velocity in stance (K10):** OCS2 `EndEffectorLinearConstraint` $\mathbf A_x\mathbf p_i + \mathbf A_v\mathbf v_i + \mathbf b = \mathbf 0$ with $\mathbf A_v = \mathbf I_3$, $\mathbf b = \mathbf 0$:

$$
\mathbf v_i(\mathbf x, \mathbf u) = \mathbf J_i^{\mathrm{full}}(\mathbf q)\,\mathbf v(\mathbf x, \mathbf u) = \mathbf 0
$$

$\mathbf v(\mathbf x, \mathbf u)$ is the generalized velocity recovered from the momentum (P6), so the foot velocity depends on the forces through $\mathbf h_G$. With `positionErrorGain` $k_p \ne 0$ the third row becomes $v_{i,z} + k_p p_{i,z} = 0$ (pulls the foot to $z = 0$, a built-in flat-ground assumption); Go2 $k_p = 0$.

**Swing normal velocity (K11).** Proposed general form along the terrain normal; running form vertical only:

$$
\mathbf n^\top\dot{\mathbf p}_i - \mathbf n^\top\dot{\mathbf p}_i^{\mathrm{ref}}(t) = 0 \quad (\text{running: } \mathbf n = \mathbf e_z,\ \ \dot p_{i,z} - \dot z_i^{\mathrm{ref}}(t) = 0)
$$

1 row. OCS2: $\mathbf A_v = (0,0,1)$, $\mathbf b = -\dot z_i^{\mathrm{ref}} - k_p z_i^{\mathrm{ref}}$; the config is rebuilt by `LeggedRobotPreComputation` at every request from OCS2's own `SwingTrajectoryPlanner` (cubic Hermite in $z$: lift-off 0.05 m/s, touchdown −0.1 m/s, height 0.08 m, time scale 0.15 s, terrain height 0). `OptimalControlProblem.md` uses the vertical form; `ConstraintsManager.md` uses the normal form.

**Touchdown (K12, tentative):** $FK_i(\mathbf q(t_{\mathrm{td},i})) = \mathbf p_{\mathrm{td},i}$, 3 rows. Risk recorded in the Diagram Description: as a hard equality with stationary-stance and swing constraints it makes the OCP infeasible when the foothold is unreachable; foothold validity must gate it.

**Swing clearance (K13, tentative):** $p_{i,z} - h_{\mathrm{terrain}}(\mathbf p_{i,xy}) - d_i(t) \ge 0$, softened with the relaxed barrier. Needs a local differentiable terrain model; a raw GridMap lookup is not suitable inside SQP. QRC's perceptive variant (off) has `FootPlacementConstraint` (barrier $10^{-2}, 10^{-4}$) and `FootCollisionConstraint` (signed distance 0.03 m, barrier $10^{-2}, 10^{-3}$).

**Equality-row count.** Stance foot: 3 rows; swing foot: 4. With $N_{\mathrm{st}}$ stance feet, $m_k = 16 - N_{\mathrm{st}}$ rows and $n_{\tilde u,k} = 8 + N_{\mathrm{st}}$ free input directions (12 in full stance, 10 in a trot). Full row rank needs non-singular leg Jacobians.

**Not in the stubs, present elsewhere.**

- Self-collision (QRC and legged_control): `StateSoftConstraint`, 8 calf/foot pairs, $h_k = d_k(\mathbf q) - 0.05 \ge 0$, barrier $(10^{-2}, 10^{-3})$. Left out by `OptimalControlProblem.md` (not in upstream `ocs2_legged_robot`).
- Joint position and speed limits: listed in `mpc_pseudo.md` ("Add joint-position bounds", "Add joint-speed bounds") and in the OCP diagram ("Enforce Robot Limits"); no stub function and no term in any running OCS2 setup (the WBC has torque limits 23.7, 23.7, 35.5 N m).

### 4.8 Discretisation and SQP (OCS2 `SqpSolver`, running)

**Time grid with events.** $t_{k+1} = \min(t_k + \Delta t,\ t_e,\ t_0 + T_h)$, $\Delta t = 0.015$ s; each event becomes a `PreEvent` and a `PostEvent` node at the same time (two extra nodes per event, grid restarts at $t_e$). With no events $N = 67$ (66 intervals of 0.015 s and one of 0.01 s). At a `PreEvent` node the jump map (identity for the Go2) replaces $\mathbf F_k$.

**Decision vector:** $\mathbf Z = (\mathbf x_0, \dots, \mathbf x_N,\ \mathbf u_0, \dots, \mathbf u_{N-1})$.

**RK2 / Heun interval map (P9)**, input held constant:

$$
\mathbf k_1 = \mathbf f(t_k, \mathbf x_k, \mathbf u_k), \quad \mathbf k_2 = \mathbf f(t_k + \Delta t_k, \mathbf x_k + \Delta t_k\mathbf k_1, \mathbf u_k), \quad \mathbf F_k = \mathbf x_k + \tfrac{\Delta t_k}{2}(\mathbf k_1 + \mathbf k_2)
$$

**Exact sensitivities**, $[\mathbf A_1\ \mathbf B_1]$ and $[\mathbf A_2\ \mathbf B_2]$ the Jacobians of $\mathbf f$ at the two stages:

$$
[\mathbf A_k\ \ \mathbf B_k] = [\mathbf I\ \ \mathbf 0] + \frac{\Delta t}{2}\left([\mathbf A_1\ \ \mathbf B_1] + [\mathbf A_2\ \ \mathbf B_2]\begin{bmatrix}\mathbf I + \Delta t\,\mathbf A_1 & \Delta t\,\mathbf B_1\\ \mathbf 0 & \mathbf I\end{bmatrix}\right)
$$

**Defect (P10).** Two sign conventions appear in the sources (equivalent):

- Companion, 09/03, diagrams: $\mathbf r_k = \mathbf x_{k+1} - \mathbf F_k(\mathbf x_k, \mathbf u_k)$, linearized $\delta\mathbf x_{k+1} = \mathbf A_k\delta\mathbf x_k + \mathbf B_k\delta\mathbf u_k - \mathbf r_k$.
- OCS2 code (P4): $\mathbf b_k = \mathbf F_k(\mathbf x_k, \mathbf u_k) - \mathbf x_{k+1}$, linearized $\delta\mathbf x_{k+1} = \mathbf A_k\delta\mathbf x_k + \mathbf B_k\delta\mathbf u_k + \mathbf b_k$.

**Initial-state step:** $\delta\mathbf x_0 = \mathbf x_{\mathrm{est}} - \mathbf x_0$. The first node is not set to the observation; it is the previous plan at $t_{\mathrm{obs}}$, so the observation enters only through $\delta\mathbf x_0$ (HPIPM gets $n_{x,0} = 0$; $\delta\mathbf x_0$ is folded into stage 0).

**Stage cost model** (Gauss-Newton; quadratic models of `costPtr`, `softConstraintPtr`, `stateCostPtr`, `stateSoftConstraintPtr`, scaled by $\Delta t_k$):

$$
\ell_k(\delta\mathbf x, \delta\mathbf u) = \Delta t_k\Big(c + \mathbf q^\top\delta\mathbf x + \mathbf r^\top\delta\mathbf u + \tfrac12\delta\mathbf x^\top\mathbf Q_k\delta\mathbf x + \delta\mathbf u^\top\mathbf S_k\delta\mathbf x + \tfrac12\delta\mathbf u^\top\mathbf R_k\delta\mathbf u\Big)
$$

**Equality linearization and projection** (`projectStateInputEqualityConstraints true`): $\mathbf C_k\delta\mathbf x_k + \mathbf D_k\delta\mathbf u_k + \mathbf e_k = \mathbf 0$. Full-pivot LU of $\mathbf D_k$ gives a kernel basis $\mathbf P_{u,k}$ and a particular solution:

$$
\mathbf P_{x,k} = -\mathbf D_k^\dagger\mathbf C_k, \quad \mathbf p_k = -\mathbf D_k^\dagger\mathbf e_k, \quad \delta\mathbf u_k = \mathbf P_{x,k}\delta\mathbf x_k + \mathbf P_{u,k}\tilde{\mathbf u}_k + \mathbf p_k
$$

With $\mathbf T_k = \begin{bmatrix}\mathbf I & \mathbf 0\\ \mathbf P_{x,k} & \mathbf P_{u,k}\end{bmatrix}$: $[\tilde{\mathbf A}_k\ \tilde{\mathbf B}_k] = [\mathbf A_k\ \mathbf B_k]\mathbf T_k$, $\tilde{\mathbf b}_k = \mathbf b_k + \mathbf B_k\mathbf p_k$, Hessian $\mathbf T_k^\top\begin{bmatrix}\mathbf Q_k & \mathbf S_k^\top\\ \mathbf S_k & \mathbf R_k\end{bmatrix}\mathbf T_k$, gradient $\mathbf T_k^\top\big(\begin{bmatrix}\mathbf q_k\\ \mathbf r_k\end{bmatrix} + \begin{bmatrix}\mathbf S_k^\top\\ \mathbf R_k\end{bmatrix}\mathbf p_k\big)$.

**QP handed to HPIPM** (unconstrained except dynamics, since equalities are projected and inequalities are soft):

$$
\min_{\tilde{\mathbf u}_{0:N-1},\,\delta\mathbf x_{1:N}}\ \sum_{k=0}^{N}\tilde\ell_k(\delta\mathbf x_k, \tilde{\mathbf u}_k) \quad\text{s.t.}\quad \delta\mathbf x_{k+1} = \tilde{\mathbf A}_k\delta\mathbf x_k + \tilde{\mathbf B}_k\tilde{\mathbf u}_k + \tilde{\mathbf b}_k
$$

HPIPM is an interior-point QP solver whose linear algebra is a Riccati recursion (BLASFEO). Settings are compiled defaults, not read from file: `hpipmMode` SPEED, `iter_max` 30, `alpha_min` 1e-12, `mu0` 10, `tol_stat` 1e-6, `tol_eq/ineq/comp` 1e-8, `reg_prim` 1e-12, `warm_start` 0 (cold QP; the SQP warm start is in the linearization point), `pred_corr` 1, `ric_alg` 0 (classical Riccati). Any status other than SUCCESS throws.

**Step recovery:** $\delta\mathbf u_k = \mathbf P_{u,k}\tilde{\mathbf u}_k + \mathbf P_{x,k}\delta\mathbf x_k + \mathbf p_k$; descent metric $\Delta_A = \sum_k\tilde{\mathbf q}_k^\top\delta\mathbf x_k + \tilde{\mathbf r}_k^\top\tilde{\mathbf u}_k$.

**Metrics:** $\mathrm{SSE}_{\mathrm{dyn}} = \|\mathbf x_{\mathrm{est}} - \mathbf x_0\|^2 + \sum_k\Delta t_k\|\mathbf b_k\|^2$, $\mathrm{SSE}_{\mathrm{eq}} = \sum_k\Delta t_k\|\mathbf e_k\|^2$, $\mathrm{SSE}_{\mathrm{ineq}} = \sum_k\Delta t_k\|\min(\mathbf h_k, 0)\|^2$; merit $\Phi = \sum_k\Delta t_k\ell_k$; violation $g = \sqrt{\mathrm{SSE}_{\mathrm{dyn}} + \mathrm{SSE}_{\mathrm{eq}}}$ (inequalities excluded).

**Filter line search** from $\alpha = 1$, halving ($\alpha \leftarrow 0.5\alpha$) to $\alpha_{\min} = 10^{-4}$:

$$
\text{accept} \iff \begin{cases} g_{j+1} < (1 - \gamma_c)\,g_j, & g_{j+1} > g_{\max} \\ \Phi_{j+1} < \Phi_j + \eta\,\alpha\,\Delta_A, & g_{j+1}, g_j < g_{\min},\ \Delta_A < 0 \\ \Phi_{j+1} < \Phi_j - \gamma_c\,g_j\ \text{ or }\ g_{j+1} < (1 - \gamma_c)\,g_j, & \text{otherwise} \end{cases}
$$

$g_{\max} = 10^{-2}$ (Go2; default $10^6$), $g_{\min} = 10^{-6}$, $\gamma_c = 10^{-6}$, $\eta$ = `armijoFactor` $10^{-4}$; early stop when $\alpha\|\delta\mathbf x\|, \alpha\|\delta\mathbf u\| < \delta_{\mathrm{tol}} = 10^{-4}$.

**Real-time iteration.** `sqpIteration 1`: every solve ends after one QP (convergence tests never run). `nThreads 3` (one problem copy per thread, so every term must be cloneable and read run-time data only through the reference manager). `threadPriority 60` (legged_control 50).

**Warm start.** The new grid starts at $t_{\mathrm{obs}}$; the previous solution is interpolated at the new node times. Beyond the old horizon the initializer fills in:

$$
(\mathbf u_k, \mathbf x_{k+1}) = \begin{cases} \big(\mathbf u^{\mathrm{prev}}(t_k),\ \mathbf x^{\mathrm{prev}}(t_{k+1})\big), & t_{k+1} \le t_M^{\mathrm{prev}} \\ \big(\mathbf u_{\mathrm{wc}}(t_k),\ \mathbf x_k\big), & \text{otherwise} \end{cases}
$$

$\mathbf u_{\mathrm{wc}}$ = weight-compensating input, momentum held (`extendNormalizedMomentum = true`). At 100 Hz only the last ~10 ms come from the initializer. `trajectorySpread` first realigns the old plan with a changed mode schedule.

**Reset rule** (`MPC_BASE::run`): cold start iff $t_{\mathrm{obs}} \ge t_f^{\mathrm{prev}}$ or $t_{\mathrm{obs}} < t_{\mathrm{last}}$; $t_f = t_{\mathrm{obs}} + T_h$. An exception marks the solver unhealthy; every later `run` throws until `reset()`. QRC's thread then stops; legged_control calls `stopRequest`. Target (09/P5): catch, `reset()`, cold-start once, flag policies older than $T_h$.

**Feedback policy (off).** With `useFeedbackPolicy true` HPIPM's Riccati factors give $\tilde{\mathbf K}_k$, mapped back as $\mathbf K_k = \mathbf P_{u,k}\tilde{\mathbf K}_k + \mathbf P_{x,k}$ and $\mathbf u(t, \mathbf x) = \mathbf u_{\mathrm{ff}}(t) + \mathbf K(t)\mathbf x$; it is the LQ feedback of the last QP, not of a converged solution.

**Go2 `sqp` and `mpc` blocks:** `dt` 0.015, `sqpIteration` 1, `deltaTol` 1e-4, `g_max` 1e-2, `g_min` 1e-6, `projectStateInputEqualityConstraints` true, `useFeedbackPolicy` false, `integratorType` RK2, `nThreads` 3; `timeHorizon` 1.0 s, `solutionTimeWindow` −1, `coldStart` false, `mpcDesiredFrequency` 100 Hz. Full discrete problem:

$$
\begin{aligned}
\min_{\mathbf x_{0:N},\,\mathbf u_{0:N-1}}\ & \sum_{k=0}^{N-1}\Delta t_k\big(\ell(\mathbf x_k, \mathbf u_k, t_k) + \ell_{\mathrm{cone}}(\mathbf x_k, \mathbf u_k, t_k)\big) \\
\text{s.t.}\ & \mathbf x_0 = \mathbf x_{\mathrm{est}}, \quad \mathbf x_{k+1} = \mathbf F_k(\mathbf x_k, \mathbf u_k), \quad \mathbf g_1(\mathbf x_k, \mathbf u_k, t_k) = \mathbf 0
\end{aligned}
$$

**MPC timing in the node design.** `MpcNode` calls `mpcUpdate()` every $1/\texttt{mpc\_rate}$ = 10 ms. Running OCS2 instead uses `executeAndSleep(f, 100 Hz)` on a thread (sleep until 10 ms after the call started; a slow solve delays the next one). Policy serialization adds sub-ms to a few ms latency (MpcSolver companion).

### 4.9 Policy evaluation (performed by the WBC node in the node design)

Interval $k$ with $t_k < t \le t_{k+1}$; OCS2 stores the left weight $w = (t_{k+1} - t)/(t_{k+1} - t_k) = 1 - \alpha$:

$$
\mathbf x^*(t) = (1 - \alpha)\mathbf x_k^* + \alpha\mathbf x_{k+1}^*, \qquad \mathbf u^*(t) = (1 - \alpha)\mathbf u_k^* + \alpha\mathbf u_{k+1}^* \ (+\mathbf K(t)\mathbf x_{\mathrm{obs}}\ \text{if linear}), \qquad m^*(t) = \texttt{modeAtTime}(t)
$$

Corner cases: at exactly an event the pre-event values are returned; inputs at `PreEvent` nodes are copies of the previous node, so forces are never blended across a switch; past the horizon end the last sample is held (a dead MPC gives a frozen end state); yaw is interpolated linearly (safe because observations are unwrapped).

### 4.10 Policy output

**Message `ocs2_msgs/msg/MpcFlattenedController`** (vendored OCS2 copy in the traversability repository):

| Field | Type | Content |
|---|---|---|
| `reset_epoch` | `uint64` | successful MPC reset that owns this policy (must be nonzero) |
| `policy_sequence` | `uint64` | increasing within `reset_epoch` (must be nonzero) |
| `command_path_manifest_sha256` | `string` | producer model/input semantics, checked by configured consumers |
| `controller_type` | `uint8` | `CONTROLLER_FEEDFORWARD = 1`, `CONTROLLER_LINEAR = 2` (`0` unknown) |
| `init_observation` | `MpcObservation` | `float64 time`, `MpcState state`, `MpcInput input`, `int8 mode` |
| `plan_target_trajectories` | `MpcTargetTrajectories` | the targets of the solve |
| `state_trajectory` | `MpcState[]` | $\mathbf x_k^*$, each `float32[] value` |
| `input_trajectory` | `MpcInput[]` | $\mathbf u_k^*$, each `float32[] value` |
| `time_trajectory` | `float64[]` | $t_k$ |
| `post_event_indices` | `uint16[]` | indices of post-event nodes |
| `mode_schedule` | `ModeSchedule` | `float64[] event_times`, `int8[] mode_sequence` |
| `data` | `ControllerData[]` | flattened controller, one vector per time step |
| `performance_indices` | `MpcPerformanceIndices` | cost, dynamics and constraint violation |

Built by `ocs2::MPC_ROS_Interface::createMpcPolicyMsg(primalSolution, commandData, performanceIndices, resetEpoch, policySequence)` (static, in `ocs2_ros_interfaces`, which is not yet a dependency of this package). The WBC checks `reset_epoch` and `policy_sequence` to reject stale or out-of-order policies. States and inputs are serialized as `float32`.

**What the solver returns (`MpcPolicy`)**: `PrimalSolution` (`timeTrajectory_`, `stateTrajectory_`, `inputTrajectory_`, `postEventIndices_`, `modeSchedule_`, `controllerPtr_`), `CommandData` (`mpcInitObservation_`, `mpcTargetTrajectories_`), `PerformanceIndex`. `SqpSolver::getPrimalSolution` always returns the full horizon (`solutionTimeWindow` has no effect with SQP).

**Diagram contract (system level):** "Optimized State, Input & Mode", $(\mathbf x^*, \mathbf u^*, m^*) \in \mathbb R^{24}\times\mathbb R^{24}\times\{0,\dots,15\}$, i.e. the evaluated sample, which the thread design produced. In the node design the full policy is sent and evaluated in the WBC.

---

## 5. Process flow

### 5.1 Initialization (proposed; assembled from the stubs)

There is no stub for model loading or for constructing the reference manager. Lines marked "(OCS2, no stub)" use OCS2 calls that the companions or equation reference name.

```text
MpcNode constructor                                                  (exists)
    create subscriptions: odom, joint_states, cmd_vel, gait_scheduler/gait_schedule (option A)
                          [mpc_mode_schedule (option B), commented out]
    create publisher mpc_policy
    mpc_rate = declare_parameter( "mpc_rate", 100.0 ); create wall timer -> mpcUpdate()

Setup (proposed, not yet placed in any function)
    load task.info blocks: model_settings, sqp, mpc, Q, R, frictionConeSoftConstraint
    pinocchioInterface  = createPinocchioInterface( urdf, jointNames )                   (OCS2, no stub)
    centroidalModelInfo = createCentroidalModelInfo( ..., FullCentroidalDynamics, ... ) (OCS2, no stub)
    referenceManager    = SwitchedModelReferenceManager( gaitSchedule, swingTrajectoryPlanner )  (OCS2, no stub; Decision D2)
    parameters.stateWeight = Q
    parameters.inputWeight = computeInputWeight( R_f, R_v, J at initialState )
    problem     = buildOptimalControlProblem( pinocchioInterface, centroidalModelInfo, referenceManager,
                                              modelSettings, parameters )
        setPredictionModel; setTrackingCost
        for i in FL, FR, RL, RR:
            footKinematics = buildFootKinematics( ..., foot_i )
            setFrictionConeConstraint( ..., i, foot_i )
            setContactConstraints( ..., *footKinematics, i, foot_i )
        setPreComputation
    initializer = buildInitializer( centroidalModelInfo, referenceManager )
    mpc         = buildSqpMpc( mpcSettings, sqpSettings, problem, *initializer, referenceManager )
    on the first complete set of inputs:
        initializeMpc( *mpc, first targetTrajectories )        (reset; first solve warm-starts from the initializer only)
    resetEpoch = 1; policySequence = 0
```

### 5.2 One `mpcUpdate()` cycle (pseudocode in `MpcNode.cpp`, verbatim names)

```text
mpcUpdate()                                                          (timer, 100 Hz)
    if the odometry, joint states, command or contact schedule (option A or B) has not arrived yet: return

    s           = buildRigidBodyState( odometry, convertJointStateMessageToJointVectors( joint states, names ) )
    x_est       = buildEstimatedCentroidalState( s, previous yaw, model, m )
    observation = buildSystemObservation( t, x_est, measured contacts, last input )

    keep the line of the contact schedule option chosen in the constructor:
    modeSchedule = buildModeSchedule( plannedContactSchedule )                              (option A)
    modeSchedule = buildModeScheduleFromTemplate( modeSequenceTemplate, t, t + horizon )   (option B)

    references  = buildMpcReferences( base estimate, convertTwistMessageToVelocityCommand( cmd_vel ), modeSchedule,
                                      convertFootholdsMessageToFootholds( footholds ), parameters )
    setReferenceManagerReferences( referenceManager, references )

    if updateMpc( mpc, observation ):
        policy = getMpcPolicy( mpc, observation )
        publish convertMpcPolicyToFlattenedControllerMessage( policy, resetEpoch, ++policySequence ) on mpc_policy
```

Callbacks (proposed): `gaitScheduleCallback` stores `convertGaitScheduleMessageToPlannedContactSchedule( message )`; `modeScheduleCallback` stores `convertModeScheduleMessageToModeSequenceTemplate( message )`; the others store the latest message.

### 5.3 Expansion of the composed calls

```text
buildEstimatedCentroidalState( s, psi_prev, model, m )
    q       = getGeneralizedConfiguration( s )
    v       = buildGeneralizedVelocity( s )               -> computeEulerAngleRates( theta_b, omega_W )
    A_G     = computeCentroidalMomentumMatrix( model, q )
    h_G     = computeCentroidalMomentum( A_G, v )
    h_G / m = computeNormalizedMomentum( h_G, m )
    psi     = computeUnwrappedYaw( psi_measured, psi_prev )
    x_est   = getCentroidalState( h_G/m, p_b, ( psi, theta, phi ), q_j )

buildMpcReferences( baseEstimate, velocityCommand, modeSchedule, footholds, parameters )
    h_support          = 0
    baseTrajectory     = buildBaseTrajectory( baseEstimate, velocityCommand, h_support, parameters )
        for k = 0..N: t[k] = computeSampleTime; v_ref[k] = computeReferenceVelocity;
                      p_ref_xy[k+1] = computeNextPlanarPosition; yaw_ref[k+1] = computeNextYaw
    targetTrajectories = buildTargetTrajectories( baseTrajectory, modeSchedule, parameters )
        for k: c[k] = computeContactFlags( modeSchedule.modeAtTime( t[k] ) )
               x_ref[k] = buildStateReference( sample[k] )  -> getStateReference
               u_ref[k] = buildInputReference( c[k] )       -> computeStanceFootCount, computeFootForceReference, getInputReference
    return ( targetTrajectories, modeSchedule, footholds )

updateMpc( mpc, observation ) = mpc.run( observation.time, observation.state )
    inside OCS2: reset rule -> preRun (swap buffered targets and schedule, modifyReferences, synchronized modules)
                 -> one SQP iteration (Section 4.8) -> postRun
```

The math-layer functions (`buildStateDerivative`, `computeStageCost`, `computeFrictionConeValue`, ...) are not called by `mpcUpdate()`; with OCS2's classes they run inside `mpc.run`. They would be called only if our own OCS2 components are written from them (Decision D14).

---

## 6. Connections to `locomotion_reference` and the WBC

### 6.1 From `locomotion_reference` (exists)

- **Gait schedule** (`/gait_scheduler/gait_schedule`, Section 4.4): consumed by the MPC (option A), `foothold_planner` and `swing_leg_controller`, so all three agree on contact timing. Read with `GaitScheduleLookup.hpp` (`computeContactsAt`, `computeNextTouchdownTime`, `isLegInStance`) in `locomotion_reference`; the MPC uses its own `computeContactFlags`.
- **Footholds** (`/foothold_planner/footholds`, `Float64MultiArray`): $\mathbf p_i = (\texttt{data}[3i], \texttt{data}[3i+1], \texttt{data}[3i+2])$, $i = 0..3$ (FL, FR, RL, RR), odom, m; Raibert foothold moved by `FootholdSelector` onto the elevation map; without map data $z$ = base height − 0.35 m; foot frame offset +0.02 m (foot sphere centre). `convertFootholdsMessageToFootholds` sets $\mathbf n_i = (0,0,1)$ because this message has no normal.
- **Foothold plan** (`/foothold_planner/foothold_plan`, `FootholdPlan`): per leg `position` (m), `normal` (unit, odom), `is_valid` (false when the flat-ground fallback was used, then normal $+z$); `header.stamp` = planning time, `header.frame_id` = odometry frame. Normal from central differences one cell apart: $\boldsymbol\nu = \operatorname{normalize}(-\partial z/\partial x, -\partial z/\partial y, 1)$; one-sided at map edges. No contact frame $\mathbf R_{WC}$ is published. The `.msg` definitions are referenced but absent from `traversability_aware_legged_interfaces`. No MPC stub reads this message yet.
- **Swing references**: `swing_leg_controller` publishes only joint-angle references (`/swing_leg_controller/joint_positions`, 12 values, 200 Hz) for the WBC. No Cartesian swing reference $(\mathbf p, \mathbf v, \mathbf a)_i^{\mathrm{ref}}(t)$ message exists, although the diagrams show one. In the stubs the swing velocity reference comes from OCS2's internal `SwingTrajectoryPlanner` inside `SwitchedModelReferenceManager` (flat terrain).
- **Terrain geometry / contact capability**: shown in the diagrams as MPC inputs (`grid_map::GridMap`, terrain contact capability); no topic or stub.

### 6.2 To the WBC (`terrain_aware_legged_wbc`, exists as scaffold)

- `wbc_node` subscribes to `mpc_policy` (`MpcFlattenedController`, reliable, transient local, depth 1), `odom`, `joint_states`; publishes `ctrl_msgs/torque_output` (12 torques, best effort, depth 1); `control_rate` 200 Hz drives `controlTimerCallback()`. Callbacks empty.
- The WBC evaluates the policy at its tick (Section 4.9) to get $\mathbf x^*(t)$, $\mathbf u^*(t)$ and $m^*(t)$; it gets its measured rigid-body state separately. The MPC never outputs torques.
- Shared requirements: one clock (`use_sim_time`); stale-policy rejection by `reset_epoch`/`policy_sequence`; identical leg and joint order. The WBC handoff (`wbc_handoff.md`) covers the WBC side.

---

## 7. Decisions for Aidan

Each item states what the sources say and the options. Names in quotes inside this section that do not appear in Section 3 are suggestions, not existing names.

**D1. Contact schedule source.**
- A (active): `GaitSchedule` from `gait_scheduler`. Pro: one schedule shared with foothold planner and swing controller. Con: 0.6 s window < 1 s horizon; must repeat the last period, or raise the scheduler window (the Diagram Description already says 1.0 s); absolute ROS-time event times.
- B: OCS2 template on `mpc_mode_schedule`, tiled from $t = 0$. Pro: horizon covered by construction, OCS2-native. Con: a second source of gait truth that must stay phase-locked with `gait_scheduler` ($t=0$ tiling relies on both using the same clock origin).
- Either way, see D2: OCS2's reference manager rewrites the schedule.

**D2. Reference manager class.** `setTrackingCost`, `setFrictionConeConstraint`, `setContactConstraints`, `setPreComputation`, `buildInitializer`, `buildSqpMpc` all take `SwitchedModelReferenceManager`. Its `modifyReferences` replaces the mode schedule with its internal `GaitSchedule` (dropping the last event, tiling the stored template) and plans swing with terrain height 0. Options: (a) reuse it and feed only a template (fits option B); (b) subclass `ocs2::ReferenceManager` or `SwitchedModelReferenceManager` and override `modifyReferences` to keep our schedule, set our swing splines and terrain height (09/06 lists `modifyReferences(t0, tf, x0, targets, modeSchedule)` as the extension point); (c) receive gait changes through a `SolverSynchronizedModule` (`preSolverRun`). No stub exists for constructing it.

**D3. Where reference generation lives and how exact it is.**
- In the MPC, `ReferenceManager.hpp` (current stubs) vs the empty `TrajectoryReferenceGeneration.hpp/.cpp` vs a separate node publishing `/mpc_reference/target_trajectories` (P1 `MpcReferenceNode`, unmerged branch) vs `locomotion_reference`. The empty files should be either filled or removed; `old_traj_ref` duplicates P1's algorithm.
- Integration: forward Euler (stubs) vs exact arc (P1, 09/01 integral form). Posture: instant jump (stubs, QRC) vs 0.2 s blend (P1). Angular momentum reference zero while turning (all) vs $\omega_z$-consistent value.
- File name "ReferenceManager" collides with OCS2's `ocs2::ReferenceManager` class concept; a suggested alternative is "MpcReferences" or "ReferenceGeneration".

**D4. Input reference.** `LeggedRobotStateInputQuadraticCost` ignores target input knots. Options: keep the OCS2 cost and drop `buildInputReference` from the handoff (or keep it only for `TargetTrajectories` completeness); or write our own cost that reads $\mathbf u_{\mathrm{ref}}$ (needed if force references ever account for slope, an open note in `ReferenceManager.md`).

**D5. Friction cone.**
- Frame: world (running) vs terrain contact frame $\mathbf R_{WC,i}$ (stubs). The latter needs our own constraint class because `setSurfaceNormalInWorld` throws. Choose the reference axis $\mathbf a$ for $\mathbf t_1$ (heading is proposed; the cone value is invariant to $\mathbf t_1$ rotation about $\mathbf n$ for the isotropic cone, so $\mathbf a$ matters only for degeneracy).
- $\mu$: one configured value (stubs, 0.3) vs per-foot $\mu_i$ from terrain (OCP diagram "Future Contact Geometry" carries $\mu_i$).
- Soft (relaxed barrier, SQP) vs hard (needs `IpmMpc`; SQP silently ignores hard inequalities). Barrier $\delta = 5$ N is not normalized; 09/P6 advises keeping $\delta$ consistent with the expected stance force.

**D6. Terrain normal source.** `Float64MultiArray` footholds with placeholder normal (current `convertFootholdsMessageToFootholds`) vs the new `FootholdPlan` (positions, normals, validity, stamp; message files must first be added to the interfaces package). Also: which normal applies to a foot already in stance (the planned touchdown normal vs the current contact geometry the WBC uses), and how `is_valid = false` gates terrain terms.

**D7. Swing handling.**
- Vertical normal-velocity equality from OCS2's swing planner (running), normal-direction version (K11), Cartesian swing position cost (C5, tentative), touchdown equality (K12, tentative, infeasibility risk), clearance inequality (K13, tentative).
- Source of swing references: OCS2 internal planner vs `locomotion_reference` (no Cartesian message exists; changelog notes a review suggesting moving swing into the MPC once it has a reference manager).

**D8. Robot limits and self-collision.** Joint position and speed bounds appear in `mpc_pseudo.md` and the OCP diagram but in no stub and no running setup (OCS2 option: `StateInputSoftBoxConstraint` with a double-sided penalty). Self-collision exists in QRC and legged_control and is omitted from the stubs.

**D9. Terminal cost.** None anywhere; recursive feasibility is not established. Options: none; `finalCostPtr` quadratic state cost (legged_control declares `LeggedRobotStateQuadraticCost`); terminal constraint.

**D10. Solver settings and failure handling.** `sqpIteration` 1 vs more within 10 ms once terrain terms exist; `dt` 0.015 s; feedback policy on/off (if on, `controller_type` becomes LINEAR and the WBC must apply $\mathbf K$); behaviour on HPIPM failure (target: catch, reset, cold-start once, then safe stance). SQP vs IPM (D5).

**D11. Execution and policy message.**
- Node (current) vs thread (`MPC_MRT_Interface`, commented out) vs both composable nodes in one container with intra-process communication. `mpc_pseudo.md`/`.py` and the MPC-MRT diagram still describe the thread; the system-level diagram's MPC output is the evaluated sample $(\mathbf x^*, \mathbf u^*, m^*)$.
- Message: full `MpcFlattenedController` (current; tens of kB, `float32` states, carries targets and observation) vs a small custom message of the evaluated sample (then the WBC cannot interpolate between solves) vs a trimmed trajectory message.
- Timer: `create_wall_timer` vs node-clock timer (sim time), as `locomotion_reference` uses.
- `ocs2_ros_interfaces` dependency for `createMpcPolicyMsg`, or copying the conversion.

**D12. Observation inputs.** Measured-contact topic (state-output review recommends a `bool[4]` + stamp message from `state_estimation`); `odom` topic name (recommend an `odometry_topic` parameter defaulting to `state_estimation/odom`); keep `twist_frame: base`; Odometry + JointState vs `RigidBodyState.msg` (review recommends not publishing both); observation time from the odometry stamp; who supplies $\mathbf u_{\mathrm{last}}$ in the node design (evaluate own policy at $t_{\mathrm{obs}}$, or leave nominal, since `SqpMpc::run` does not read it).

**D13. Diagram/stub mismatches to resolve.** Diagram $\mathbf x_{\mathrm{rbd}}$ shows body-frame $(\boldsymbol\omega_b, \mathbf v_b)$; the stubs, `RigidBodyState.msg` and OCS2 use world-frame $\boldsymbol\omega_W$, $\dot{\mathbf p}_b$. Diagram desired twist is $\mathbb R^3\times\mathbb R^3$; stubs use $(v_x, v_y, \omega_z)$. Diagram touchdown is an equality and swing cost a `StateCost`; stubs mark both tentative. Diagram has "Terrain Contact Capability" and "Swing References" inputs with no stub.

**D14. Naming, grouping and file split.**
- Two layers in one package (math reference vs OCS2 assembly, Section 3.1). Options: keep math-layer headers as documentation only; move them to a `math/` or `reference/` folder; or turn them into the bodies of our own OCS2 components (`StateInputConstraintCppAd` subclasses) for new terms only. 09/06 recommends reusing `LeggedRobotDynamicsAD` and the existing constraint classes rather than rewriting them.
- `ConstraintsManager`/`CostManager` are free-function headers, not managers; the soft cone is split across both (value in `ConstraintsManager`, penalty in `CostManager`).
- `mpcUpdate()` is a timer callback; the team convention names callbacks `*Callback` after the event (it was named to match `WbcNode::controlUpdate()`). `odometryCallback` serves topic `odom`; `modeScheduleCallback` serves `mpc_mode_schedule`.
- Prefix fits under `code_format.md`: `computeWorldFrameVector` is a frame transform (`apply` covers frame transforms); `computeTimeInSeconds` rearranges a type (`convert` candidate); the `set*` functions in `OptimalControlProblem.hpp` construct OCS2 terms before assigning them (`set` "builds nothing new"); `getMpcPolicy` copies from the solver (fits `get`).
- Missing stubs: model loading (`createPinocchioInterface`, `createCentroidalModelInfo`), reference-manager construction, settings loading, policy evaluation for $\mathbf u_{\mathrm{last}}$, measured-contact conversion.

**D15. OCS2 integration route.** Subclass QRC's `LeggedInterface` (fast, ties the package to legubiao's release) vs copy it (free to change base terms, manual upstream sync) vs assemble directly from OCS2 classes (current stubs follow upstream `LeggedRobotInterface::setupOptimalConrolProblem`). 09/06 recommends a working skeleton reproducing the running controller first, then replacing pieces: our references, terrain-frame cone, terrain height in `modifyReferences`, foothold and clearance soft terms.

**D16. Constants and conventions.** Mass 15.10 kg (URDF sum) vs 15.098 kg (P1 config); read from Pinocchio instead. Verify Pinocchio joint order before per-leg weights. Pick one defect sign convention ($\mathbf r_k$ vs $\mathbf b_k$) for the written math. $h_{\mathrm{support}}$ source (footholds, elevation map, or zero).

---

## 8. Suggested visualisations to ask ChatGPT for

1. State and input vector layout: two 24-slot bars with index ranges, symbols, units and frames (Section 4.1).
2. Rigid-body (36) → generalized $(\mathbf q, \mathbf v)$ (18+18) → centroidal state (24) index map, showing the orientation/position swap and $\mathbf T^{-1}$.
3. Block structure of $\mathbf A_G = [\mathbf A_b\ \mathbf A_j]$ and of $\mathbf A_b^{-1}$, with the zero and $m\mathbf I_3$ blocks.
4. Timeline over one 1 s horizon: gait schedule (0.6 s window, trot 9/6), the repeated period, OCS2 event nodes (Pre/PostEvent), 0.015 s grid, and which constraints are active per foot.
5. One SQP iteration as a flow: interpolate warm start → transcribe (RK2, sensitivities) → quadratize → project equalities → HPIPM → line search → policy.
6. Friction cone geometry: exact cone, smoothed cone with apex shift to 16.7 N, contact frame $(\mathbf t_1, \mathbf t_2, \mathbf n)$ on a slope.
7. Relaxed barrier $p(h)$ with $w = 0.1$, $\delta = 5$: log branch, quadratic branch, nominal operating points $h = 6.1$ and $17.2$.
8. Reference generation: straight chord vs Euler-integrated vs exact arc for $v_x = 0.5$, $\omega = 1$.
9. Node sequence diagram at 100 Hz MPC and 200 Hz WBC: message timing, policy staleness, evaluation interval.
10. Equality projection dimensions: rows $16 - N_{\mathrm{st}}$, free directions $8 + N_{\mathrm{st}}$ for stance, trot, three-leg phases.

---

## 9. Glossary of symbols

| Symbol | Meaning | Dimension | Unit | Frame |
|---|---|---|---|---|
| $W$, $B$, $C_i$ | odometry (`odom`), base, contact frame of foot $i$ | — | — | — |
| $\mathbf x$ | MPC state $(\mathbf h_G/m, \mathbf p_b, \boldsymbol\theta_b, \mathbf q_j)$ | 24 | mixed | $W$ |
| $\mathbf u$ | MPC input $(\mathbf f_1..\mathbf f_4, \mathbf u_j)$ | 24 | N, rad/s | $W$ |
| $\mathbf h_G = (\mathbf l_G, \mathbf k_G)$ | centroidal momentum about the CoM | 6 | N s, N m s | axes of $W$ |
| $m$ | robot mass | 1 | kg (15.10) | — |
| $\mathbf g$ | gravity $(0,0,-9.81)$ | 3 | m/s² | $W$ |
| $\mathbf p_b$ | base position | 3 | m | $W$ |
| $\boldsymbol\theta_b = (\psi,\theta,\phi)$ | ZYX Euler angles yaw, pitch, roll | 3 | rad | $W\to B$ |
| $\mathbf q_j$, $\dot{\mathbf q}_j$, $\mathbf u_j$ | joint angles, joint velocities, commanded joint velocities | 12 | rad, rad/s | — |
| $\mathbf q$, $\mathbf v$ | generalized coordinates and velocity (Euler form) | 18 | m, rad; m/s, rad/s | $W$ |
| $\mathbf s$ | rigid-body state $(\boldsymbol\theta_b, \mathbf p_b, \mathbf q_j, \boldsymbol\omega_W, \dot{\mathbf p}_b, \dot{\mathbf q}_j)$ | 36 | mixed | $W$ |
| $\boldsymbol\omega_W$, $\boldsymbol\omega_B$ | base angular velocity | 3 | rad/s | $W$, $B$ |
| $\mathbf v_B$ | base linear velocity (odometry twist) | 3 | m/s | $B$ |
| $\mathbf R_{WB}$ | base orientation | 3×3 | — | $B\to W$ |
| $\mathbf T(\boldsymbol\theta_b)$ | Euler rates to $\boldsymbol\omega_W$ | 3×3 | — | — |
| $\mathbf A_G$, $\mathbf A_b$, $\mathbf A_j$ | centroidal momentum matrix and its base/joint columns | 6×18, 6×6, 6×12 | kg, kg m, kg m² | $W$ |
| $\mathbf p_G$ | centre of mass | 3 | m | $W$ |
| $\mathbf p_i$, $\mathbf v_i$ | foot position, velocity | 3 | m, m/s | $W$ |
| $\mathbf J_i$ | translational foot Jacobian (joint columns 3×12; full 3×18) | — | m/rad | $W$ |
| $\mathbf f_i$, $\mathbf f_i^C$ | contact force, in contact frame | 3 | N | $W$, $C_i$ |
| $\mathbf n_i$, $\mathbf t_1$, $\mathbf t_2$ | terrain normal and tangents | 3 | — | $W$ |
| $\mathbf R_{WC,i}$ | contact frame | 3×3 | — | $C_i\to W$ |
| $\mu$ | friction coefficient (0.3) | 1 | — | — |
| $\epsilon^2$ | cone regularization (25) | 1 | N² | — |
| $h_i$ | friction cone value | 1 | N | — |
| $w$, $\delta$ | relaxed-barrier weight (0.1), threshold (5.0) | 1 | —, N | — |
| $p(h)$ | relaxed log barrier | 1 | — | — |
| $c_i$, $\tilde c_i$ | planned, measured contact flag | 1 | {0,1} | — |
| $N_{\mathrm{st}}$ | number of planned stance feet | 1 | — | — |
| mode, $m_k$ | contact mode $8c_{FL}+4c_{FR}+2c_{RL}+c_{RR}$ | 1 | 0..15 | — |
| $\mathcal M$ | mode schedule (event times, modes) | — | s | — |
| $T$, $\tau_j$ | gait period, template switching times | 1 | s | — |
| $\mathbf v_{\mathrm{cmd}}$, $\omega_{\mathrm{cmd},z}$ | commanded planar velocity, yaw rate | 2, 1 | m/s, rad/s | heading frame |
| $\mathbf v_{\mathrm{ref}}$, $\psi^{\mathrm{ref}}$, $\mathbf p^{\mathrm{ref}}_{xy}$, $z_b^{\mathrm{ref}}$ | base references | 2, 1, 2, 1 | m/s, rad, m, m | $W$ |
| $z_{\mathrm{nom}}$, $h_{\mathrm{support}}$ | nominal height (0.35), support height (0) | 1 | m | $W$ |
| $\mathbf x_{\mathrm{ref}}$, $\mathbf u_{\mathrm{ref}}$, $\mathbf u_{\mathrm{nom}}$ | state reference, input reference, weight-compensating input | 24 | mixed | $W$ |
| $\mathcal T$ | target trajectories | — | — | — |
| $\mathbf Q$, $\mathbf R$, $\mathbf R_f$, $\mathbf R_v$ | state weight, input weight, force and foot-velocity blocks | 24×24, 24×24, 12×12, 12×12 | — | — |
| $\mathbf W_i$ | swing-position weight (tentative) | 3×3 | — | — |
| $\ell$, $\ell_{\mathrm{cone}}$, $\ell_{\mathrm{swing}}$, $J$ | stage, cone, swing, horizon cost | 1 | — | — |
| $t_0$, $t_k$, $t_f$, $T_h$ | horizon start, node time, end, length (1 s) | 1 | s | — |
| $\Delta t$, $\Delta t_k$, $N$ | node spacing (0.015 s), interval length, interval count | 1 | s, — | — |
| $\mathbf F_k$, $\mathbf k_1$, $\mathbf k_2$ | RK2 interval map and stages | 24 | — | — |
| $\mathbf r_k$ / $\mathbf b_k$ | shooting defect (opposite signs) | 24 | — | — |
| $\mathbf A_k$, $\mathbf B_k$ | linearized interval map | 24×24 | — | — |
| $\mathbf C_k$, $\mathbf D_k$, $\mathbf e_k$ | linearized equalities | $m_k$×24 | — | — |
| $\mathbf P_{x,k}$, $\mathbf P_{u,k}$, $\mathbf p_k$, $\tilde{\mathbf u}_k$ | projection terms, projected input | — | — | — |
| $\mathbf Z$, $\delta\mathbf Z$, $\alpha$ | NLP iterate, step, line-search step | — | — | — |
| $g$, $\Phi$, $\Delta_A$ | constraint violation, merit, descent metric | 1 | — | — |
| $\mathcal O$ | observation $(t, \mathbf x_{\mathrm{est}}, \mathbf u_{\mathrm{last}}, \mathrm{mode}_{\mathrm{meas}})$ | — | — | — |
| $\mathbf x^*, \mathbf u^*, m^*$ | optimized state, input, planned mode | 24, 24, 1 | — | $W$ |
| $\mathbf K$ | feedback gain (off) | 24×24 | — | — |
| $k_p$ | `positionErrorGain` (0) | 1 | 1/s | — |

---

## 10. METADATA FOR AGENTS

**Repositories and branches.**

- `NMPC-WBC-legged-controller`: GitHub `ArcKnight01/NMPC-WBC-legged-controller`, branch `devel` (HEAD `41ad5cb` when written; surface-normal commit `0a636bf`). Only checkout: `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller`.
- `traversability`: GitLab `eece5554_rsn_project/traversability`, branch `devel`. Vendors OCS2 (`src/ocs2`, official `leggedrobotics/ocs2` `ros2` `88ce706`, modified), QRC and `legged_control`.
- `EECE555x_Project_Diagrams`: GitLab `eece5554_rsn_project/EECE555x_Project_Diagrams`, branch `main`.

**Coding standards** (`/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/docs/coding-standards/`): `code_format.md`, `companion-doc-format.md`, `design-doc-format.md`, `readme-format.md`, `engineering-workflow.md` (also `README.md`, `devops.md`, `diagram-format.md`, `example_format.py`). A copy exists at `.../NMPC-WBC-legged-controller/docs/coding-standards/`.

**Package files** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/terrain_aware_legged_mpc/`):

- `README.md`, `CMakeLists.txt`, `package.xml`, `terrain_aware_legged_mpc/__init__.py`
- `include/terrain_aware_legged_mpc/MpcNode.hpp`, `MessageConversions.hpp`, `CentroidalObservation.hpp`, `ReferenceManager.hpp`, `PredictionModel.hpp`, `CostManager.hpp`, `ConstraintsManager.hpp`, `OptimalControlProblem.hpp`, `MpcSolver.hpp`, `TrajectoryReferenceGeneration.hpp` (empty)
- `src/MpcNode.cpp`, `src/TrajectoryReferenceGeneration.cpp` (empty)

**Companions** (same prefix, `pseudocode/`): `CentroidalObservation.md`, `PredictionModel.md`, `ReferenceManager.md`, `CostManager.md`, `ConstraintsManager.md`, `OptimalControlProblem.md`, `MpcSolver.md`, `MessageConversions.md`, `mpc_pseudo.md`, `mpc_pseudo.py`, `old_traj_ref`.

**Related NMPC repository files** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/`):

- `interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg`, `RigidBodyState.msg`
- `locomotion_reference/config/gait.yaml`, `config/footholds.yaml`, `README.md`, `docs/foothold_planner.md`, `pseudocode/MessageConversions.md`, `src/nodes/FootholdPlanner.cpp`, `src/nodes/GaitScheduler.cpp`
- `terrain_aware_legged_wbc/include/terrain_aware_legged_wbc/WbcNode.hpp`, `src/WbcNode.cpp`
- `docs/notes/ocs2-options-underactuated.md`, `docs/notes/ros_topics.md`
- `state_estimation/docs/state_output_review.md`
- `docs/changelog/changelog.md`
- `docs/references/legged_control/design.md`, `docs/references/legged_control/legged_interface/design.md`

**Equation reference** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/equations_reference/`):

- `09_mpc/README.md`, `01_references_and_observation.md`, `02_optimal_control_problem.md`, `03_sqp_and_hpipm.md`, `04_mpc_mrt_execution.md`, `05_ocs2_problem_setup.md`, `06_ocs2_component_interfaces.md`
- `09_mpc/proposed/01_mpc_reference_generator.md`, `02_ocs2_centroidal_model.md`, `03_ocs2_legged_robot_components.md`, `04_ocs2_sqp_internals.md`, `05_ocs2_mpc_mrt_internals.md`, `06_ocs2_penalties_and_soft_constraints.md`, `07_legged_control_mpc.md`
- `09_mpc/alternatives/01_convex_srbd_mpc.md`, `02_ddp_and_ilqr.md`, `03_direct_collocation_nlp.md`, `04_whole_body_and_learned_policies.md`, `05_ocs2_ddp_and_ipm_solvers.md` (listed in the 09 README; not used in detail here)
- `00_foundations/01_notation_and_frames.md` (also `02_rigid_body_dynamics.md`, `03_contact_and_friction.md`, `05_optimal_control_basics.md`, `07_time_discretization.md` referenced by 09)
- `02_robot_model/README.md`, `02_robot_model/implementation/02_pinocchio_in_the_running_stack.md` (referenced by P2)
- `08_locomotion_reference/README.md`

**Diagrams** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams/`):

- `high level/components/MPC/mpc.drawio`, `mpc.svg`
- `high level/components/MPC/subcomponents/References_and_Observation/mpc_references_and_observation.drawio`
- `high level/components/MPC/subcomponents/Optimal_Control_Problem/mpc_optimal_control_problem.drawio`
- `high level/components/MPC/subcomponents/SQP_and_HPIPM/mpc_sqp_and_hpipm.drawio`
- `high level/components/MPC/subcomponents/MPC_MRT_Execution/mpc_mpc_mrt_execution.drawio`
- `system level/go2_system_level.drawio`
- `Diagram Description.md` (sections 3.5, 4, 6, 7, 8)

**legged_control** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/reference/legged_control/`, commit `a7f381c`): `legged_interface/src/LeggedInterface.cpp`, `legged_interface/src/constraint/` (`FrictionConeConstraint`, `ZeroForceConstraint`, `ZeroVelocityConstraintCppAd`, `NormalVelocityConstraintCppAd`, `EndEffectorLinearConstraint`), `legged_interface/src/SwitchedModelReferenceManager.cpp`, `legged_interface/include/legged_interface/cost/LeggedRobotQuadraticTrackingCost.h`, `legged_controllers/src/LeggedController.cpp`, `legged_controllers/src/TargetTrajectoriesPublisher.cpp`, `legged_controllers/config/go1/task.info`.

**QRC** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/quadruped_ros2_control/`):

- `controllers/ocs2_quadruped_controller/src/interface/LeggedInterface.cpp`, `src/interface/SwitchedModelReferenceManager.cpp`, `src/interface/LeggedRobotPreComputation.cpp`, `src/interface/constraint/`, `src/control/CtrlComponent.cpp`, `src/control/TargetManager.cpp`, `src/control/GaitManager.cpp`, `include/ocs2_quadruped_controller/interface/cost/LeggedRobotQuadraticTrackingCost.h`
- `descriptions/unitree/go2_description/config/ocs2/task.info`, `reference.info`, `gait.info`; `descriptions/unitree/go2_description/config/gazebo.yaml`

**OCS2** (prefix `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/ocs2/`):

- `ocs2_core/src/penalties/penalties/RelaxedBarrierPenalty.cpp`, `ocs2_core/src/reference/ModeSchedule.cpp`, `ocs2_core/src/integration/SensitivityIntegratorImpl.cpp`
- `ocs2_oc/src/synchronized_module/ReferenceManager.cpp`, `ocs2_oc/src/multiple_shooting/Transcription.cpp`, `ocs2_oc/src/oc_data/TimeDiscretization.cpp`, `ocs2_oc/src/search_strategy/FilterLinesearch.cpp`
- `ocs2_sqp/ocs2_sqp/src/SqpSolver.cpp`, `ocs2_sqp/ocs2_sqp/include/ocs2_sqp/SqpSettings.h`, `ocs2_sqp/hpipm_catkin/include/hpipm_catkin/HpipmInterfaceSettings.h`
- `ocs2_mpc/src/MPC_BASE.cpp`, `ocs2_mpc/src/MPC_MRT_Interface.cpp`, `ocs2_mpc/src/MRT_BASE.cpp`
- `ocs2_pinocchio/ocs2_centroidal_model/src/PinocchioCentroidalDynamicsAD.cpp`, `src/ModelHelperFunctions.cpp`, `src/CentroidalModelPinocchioMapping.cpp`, `src/CentroidalModelRbdConversions.cpp`, `src/FactoryFunctions.cpp`
- `ocs2_robotic_examples/ocs2_legged_robot/src/reference_manager/SwitchedModelReferenceManager.cpp`, `src/gait/GaitSchedule.cpp`, `src/constraint/FrictionConeConstraint.cpp`, `include/ocs2_legged_robot/constraint/FrictionConeConstraint.h`, `include/ocs2_legged_robot/common/utils.h`, `src/LeggedRobotInterface.cpp`
- `ocs2_msgs/msg/MpcFlattenedController.msg`, `ModeSchedule.msg`, `MpcObservation.msg`, `MpcState.msg`, `MpcInput.msg`
- `ocs2_ros_interfaces/src/mpc/MPC_ROS_Interface.cpp`, `include/ocs2_ros_interfaces/mpc/MPC_ROS_Interface.h`

**Sibling handoffs** (same folder, written by other agents or the owner): `wbc_handoff.md`, `locomotion_reference_handoff.md`, `README.md`.
