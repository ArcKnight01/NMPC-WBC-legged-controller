# Go2 low-level component diagrams: companion notes

There are 13 separate low-level diagrams, one folder per high-level group. Each folder holds a native `.drawio` file and an SVG of the same diagram. No combined low-level diagram exists.
Sources: `Diagram Description.md`, `Formatting Requirements.md`, and `high level/go2_highlevel_grouped.drawio` / `.svg`. All of them were read. The high-level diagram was rebuilt; see §4.

| # | Group (folder) | Files |
|---|---|---|
| 1 | Sensor Interfaces (`Sensor_Interfaces/`) | `go2_ll_01_sensor_interfaces` |
| 2 | Robot Model, Pinocchio (`Robot_Model/`) | `go2_ll_02_robot_model_pinocchio` |
| 3 | Odometry / SLAM: VIO / VSLAM / VINS (`Odometry_SLAM/`) | `go2_ll_03_vio_vslam_vins` |
| 4 | Forward Kinematics (`Forward_Kinematics/`) | `go2_ll_04_forward_kinematics` |
| 5 | State Estimation, contact-aided KF (`State_Estimation/`) | `go2_ll_05_contact_aided_state_estimation` |
| 6 | Elevation Mapping (`Elevation_Mapping/`) | `go2_ll_06_elevation_mapping` |
| 7 | Path Planning, A* (`Path_Planning/`) | `go2_ll_07_astar_path_planner` |
| 8 | Trajectory Following (`Trajectory_Following/`) | `go2_ll_08_trajectory_follower` |
| 9 | Swing Leg Controller (`Swing_Leg_Controller/`) | `go2_ll_09_swing_leg_controller` |
| 10 | MPC (`MPC/`) | `go2_ll_10_mpc` |
| 11 | Whole-Body Control (`Whole_Body_Control/`) | `go2_ll_11_whole_body_control` |
| 12 | Joint Control, Joint PD (`Joint_Control/`) | `go2_ll_12_joint_pd_controller` |
| 13 | Execution Interface, ROS 2 Control (`Execution_Interface/`) | `go2_ll_13_ros2_control` |

Folder names follow the dashed group titles of the high-level diagram. A `/` in a title becomes `_` in the folder name.

---

## 1. Shared conventions

**Colors** (Formatting Requirements §5)
- Peach / orange: EECE5550.
- Yellow: EECE5550 proposed or tentative (open).
- Blue: EECE5554.
- Green: EECE5554 conditional or open option, such as LiDAR fusion or the cloud-fusion policy.
- Red: third-party library, driver, or framework. This includes the vendor sensor and driver boxes, Pinocchio, grid_map, qpOASES, the QP and NLS solvers, and ROS 2 Control.
- White with a thick black outline and bold text: data object.
- Dashed rectangle: subsystem boundary.
- A dashed rectangle with only a title, at the edge of a sheet, is an adjacent group collapsed to its interface. It is not expanded. Where it reduces crossings, the same adjacent group appears more than once on a sheet.

**Frames**
- `W`: world / odometry frame.
- `B`: base.
- `M`: map (elevation / planning).
- `S`: sensor.
- `C`: camera. The RealSense origin is infra1, the left IR camera.
- `L`: LiDAR.

**Notation**
- Measured: `q`, `dq`, `a_m`, `ω_m`, `f_i`.
- Estimated: `x_est`, `P_est`.
- Planned: `c_plan`.
- Measured contact: `c_meas`.
- Desired: `q_des`, `dq_des`, `p_des`, `x_ref`.
- Optimized: `x*`, `f*`, `z*`.
- Command: `τ_cmd`.

Planned contact (`c_plan`, from the Gait Scheduler) and measured contact (`c_meas`, inside the KF) are separate data boxes and are never merged.

**Interface labels** are defined once in `tools/diagram_gen/diagrams.py` (dict `I`). Every file, including the high-level diagram, uses the same strings.

**Evidence levels used below**
- **[V]** verified against a primary source.
- **[P]** proposed design.
- **[O]** open or unresolved. These are kept as open items and not decided here.

---

## 2. Per-group notes

### 01 Sensor Interfaces
- **Inputs:** driver parameters, used as configuration.
- **Outputs:**
  - Stereo Image Pair `I_L, I_R` (IR, infra1/2)
  - RGB Image
  - Depth Image (published only)
  - RealSense Point Cloud `P_C`
  - LiDAR Point Cloud `P_L` (fields to be confirmed)
  - IMU Measurements `a_m, ω_m`
  - Device Orientation `q_IMU`
  - Measured Joint Angles `q`
  - Measured Joint Velocities `dq`
  - Scalar Foot Forces `f_i` (normal direction unverified)
- **Sequence:**
  - RealSense: IR imagers → stereo pair → on-device stereo depth → depth image → realsense-ros pointcloud filter → `P_C`. The color imager → RGB is a separate stream.
  - LiDAR: raw returns → vendor driver → `P_L`.
  - Body IMU, encoders and foot sensors → `LowState_` (DDS) → decoder → per-field data.
- **Verified:**
  - **[V]** realsense-ros publishes `/camera/camera/depth/color/points` when `pointcloud.enable:=true`. That is why there is no Depth2PointCloud box.
  - **[V]** The stereo streams are infra1 / infra2, separate from `color`.
  - **[V]** Go2 `LowState_` contains `imu_state_` (`quaternion_`, `gyroscope_`, `accelerometer_`, `rpy_`), `motor_state_[20]` (`q_`, `dq_`, `ddq_`, `tau_est_`), `foot_force_` (int16 ×4) and `foot_force_est_` (int16 ×4). So `dq` is supplied by telemetry; its quality is unverified.
- **Open:**
  - **[O]** Camera model and enabled streams.
  - **[O]** LiDAR model, point fields and timestamps.
  - **[O]** Foot-force units and scale, and whether `foot_force_` is populated on the actual robot.
  - **[O]** Whether `LowState_` is decoded by unitree_sdk2 directly or by the ROS 2 Control `read()`. Both appear, and ownership is open.

### 02 Robot Model (Pinocchio)
- **Inputs:** URDF. Also a caller-supplied `q_gen = (p_WB, R_WB, q)` and `v_gen`. Pinocchio does not subscribe to the state estimate; each consumer passes its own state.
- **Outputs:**
  - Kinematic Model → FK and Swing Leg IK
  - Dynamic Model → MPC and WBC
  - Evaluated quantities: `T_W,f`, `J_f`, `J̇_f·v`, `M(q)`, `h(q,v)`, `p_c`, `A_G`
- **Sequence:** `buildModel` (free-flyer root) → fixed kinematic / dynamic parameters. The state-dependent algorithms run in parallel: `forwardKinematics`/`updateFramePlacements`, `computeFrameJacobian`, classical acceleration at `a = 0` (`J̇v`), `crba` (gives M), `nonLinearEffects` (gives h), `centerOfMass`/`computeCentroidalMap`.
- **Notes:**
  - **[V]** These are Pinocchio library algorithms.
  - Pinocchio is a model library, not a controller or an estimator, and it does not identify inertial parameters.
- **Open:** **[O]** The centroidal reduction for MPC, drawn as a yellow box: `m`, `I_G(q)`, and which state dimensions are used.

### 03 VIO / VSLAM / VINS
- **Inputs:**
  - Stereo pair
  - IMU measurements
  - LiDAR point cloud, only if the estimator supports it (green path)
  - Fixed calibration `K`, `T_BC`, `T_BI`, `T_BL`
- **Outputs:**
  - Odometry `T_WB_odo, v_odo, Σ_odo` → State Estimation
  - Estimator Map (optional). It is not the elevation GridMap and has no consumer.
  - Global Correction `T_map_odom`. It is explicitly not fed to the controllers.
- **Sequence:** time sync and buffering → parallel front-ends: features / stereo matching / tracking; IMU preintegration `ΔR, Δv, Δp, Σ_Δ`; LiDAR deskew / registration (green) → sliding-window estimator.
- **Back-end loop:** linearized system `H δx = −b` → NLS solver (GN / LM) → `δx` → estimator. A second loop feeds window state → marginalization (Schur complement) → prior → estimator.
- **Equations:** `min Σ‖r_reproj‖²_Σ + Σ‖r_IMU‖²_Σ (+ Σ‖r_LiDAR‖²) + ‖r_prior‖²`
- **Open:**
  - **[O]** Package: VINS-Fusion, OpenVINS, ORB-SLAM3, or LiDAR-inertial. Graph vs MSCKF.
  - **[O]** Whether LiDAR is supported.
  - **[O]** Odometry frame, covariance availability, latency, and whether output is continuous or globally corrected.

### 04 Forward Kinematics
- **Inputs:**
  - Measured `q` (and `dq`)
  - Kinematic Model
  - Foot frame names
  - Encoder noise `Σ_q`
- **Outputs:** Foot Positions rel. Base `p_B,i = FK_i(q)` → State Estimation. Optional outputs are `v_B,i` and covariance `R_i`.
- **Sequence:** SDK motor order / sign → URDF order. Then two Pinocchio calls with the base at identity: `forwardKinematics` → `ᴮT_foot,i` → translation, and `computeFrameJacobian` → `J_i`.
- **Equations:**
  - `v_B,i = J_i(q) dq`
  - `R_i = J_i Σ_q J_iᵀ`
- **Contract:** uses measured angles only; never `q_des`.
- **Open:** **[O]** Joint ordering map. Whether `v_B,i` and `R_i` are consumed depends on the KF observation model.

### 05 Contact-Aided State Estimation
- **Inputs:**
  - `a_m, ω_m`, `q_IMU`
  - `f_i`
  - `p_B,i`, `v_B,i`, `R_i`
  - Odometry
  - `q`, `dq` (pass-through)
  - Filter parameters
- **Outputs:** Estimated State `x_est, P_est` → Elevation Mapping, Trajectory Following, Swing Leg Controller, MPC, WBC.
- **Sequence:**
  1. Inertial prediction. A feedback arrow from `x_est` closes the recursion.
  2. Force conditioning and contact classification → `c_meas`.
  3. Slip rejection → valid stance set `S`.
  4. Stance-foot kinematic update.
  5. Odometry alignment → odometry update.
  6. Base estimate → state assembly.
- **Equations:**
  - Prediction: `R⁺ = R Exp((ω_m−b_g)Δt)`, `v⁺ = v + (R(a_m−b_a)+g)Δt`, `p⁺ = p + vΔt + ½(R(a_m−b_a)+g)Δt²`
  - Kinematic measurement: `z_i = p_B,i`, `h_i(x) = Rᵀ(p_f,i − p)`
  - Kalman gain: `K = P⁻Hᵀ(HP⁻Hᵀ+R_i)⁻¹`
  - Slip test: `‖R v_B,i + v_WB‖ < ε`
- **Open:**
  - **[O]** EKF vs invariant EKF, and the state vector.
  - **[O]** Force threshold and hysteresis.
  - **[O]** Handling of the shared IMU between VIO and this KF (yellow box: covariance inflation, covariance intersection, …).
  - **[O]** The frame alignment `T_W←odom`.
  - **[O]** Whether `q, dq` are carried in `x_est` (yellow state-assembly box).

### 06 Elevation Mapping
- **Inputs:**
  - `P_C`, `P_L`, RGB
  - `x_est`
  - Extrinsics and noise model
  - Map config
- **Outputs:**
  - Elevation GridMap `h, σ², τ, RGB`
  - Traversability Cost Map `C` → Path Planning
- **Sequence:**
  1. Measurement registration: crop + voxel filter per cloud; cloud fusion policy (green, alternative or joint); pose lookup; registration with variance propagation; color projection.
  2. Height Map: cell projection → per-cell Kalman fusion. A parallel color-fusion branch produces the RGB layer.
  3. Terrain Features: slope, roughness and step height in parallel.
  4. Traversability Estimation (CNN): CNN inference using weights of TBD source → `τ`.
  5. grid_map layer assembly → cost conversion.
- **Equations:**
  - Registration: `p_M = T_MB T_BS p_S`
  - Fusion: `h⁺ = (σ²_m h + σ² z)/(σ² + σ²_m)`, `σ²⁺ = σ²σ²_m/(σ² + σ²_m)`
  - Cost: `C = c(τ, σ²)`
- **Contract:**
  - The required series Height Map → Terrain Features → CNN is kept.
  - RGB is only color; no semantic claim is made.
  - A 2.5D grid holds one surface per cell.
- **Open:**
  - **[O]** Map frame, extent, resolution, rolling behavior.
  - **[O]** Fusion policy and unknown-cell policy.
  - **[O]** Feature set and the CNN training / pretrained source.
  - **[O]** Cost range and convention.

### 07 A* Path Planner
- **Inputs:**
  - Cost map `C`
  - `x_est`, for the start pose
  - Goal `g_M`, source TBD
  - Planner config: 8-connected, lethal threshold, cost weight `w`, no corner cutting
- **Outputs:**
  - Waypoints `{w_k}` (M frame, geometric only, no timing) → Trajectory Following.
  - Plan Status: found / start or goal not walkable / no path. It stays inside the group.
- **Sequence:**
  1. Grid preprocessing → planning grid. Start / goal → cells.
     - A start or goal that is lethal or unknown is refused (Plan Status). It is never moved.
  2. Search loop: initialize OPEN → pop min `f`.
     - Skip the entry if the cell is already CLOSED; otherwise mark it CLOSED.
     - Then the goal test.
  3. Otherwise, expand neighbors (valid, not CLOSED, no corner cutting) → tentative cost → relax.
     - Relax updates `g` and `π`, and pushes `f = g + h` back onto OPEN.
     - When OPEN runs empty, the status is "no path".
  4. On goal: path reconstruction → waypoint extraction (line-of-sight + cost pruning, spacing ≤ 0.4 m).
- **Equations:**
  - `f = g + h`
  - **Step cost:** `g̃ = g(n) + d(n,m)·(1 + w·(c(n)+c(m))/2)`, with `d` in metres (`res` or `res·√2`).
    - This is the line integral of `1 + w·c` along the step, so on cost-0 ground it equals the path length.
  - **Heuristic:** `h(m) = (1 + w·c_min)·octile(m,g)`, where `c_min` is the cheapest valid cost and `octile = res·(max(|dx|,|dy|) + (√2−1)·min(|dx|,|dy|))`.
    - It is admissible and consistent, so a CLOSED cell is never reopened.
- **Data structures:**
  - **OPEN:** a binary min-heap on `f`; ties go to the lower `h`.
    - Lazy deletion: a cell is pushed again when its `g` improves, and stale entries are skipped when popped.
  - **CLOSED:** one flag per cell.
- **Corner rule:** a diagonal step needs both side cells valid. Pruning applies the same rule to the cells a line only touches at a corner.
- **Pruning rule:** walk forward from an anchor. A straight line to a later path cell is allowed only if:
  - it crosses no invalid cell, and
  - its cost (the same line integral, using the cells it crosses from Amanatides & Woo traversal) is at most the cost of the path cells it replaces.
- **Waypoint spacing:** the pruned corners are filled with equal pieces of at most 0.4 m (or one cell, if a cell is larger).
- **Verified:** **[V]** AStarTileMap, branch `costmap`, commit 9b439e6:
  - `core/path_planner/PathPlanner.h` / `.cpp`
  - `core/path_planner/PlannerParameters.h`: defaults `lethalCost = 60`, `costWeight = 1`, `allowCornerCutting = false`
  - `core/waypoints/Waypoints.cpp`
- **Open:**
  - **[O]** Goal source, and the cost convention between sheet 06 and the planner.
  - **[O]** Whether corner cutting stays off. It is a parameter.
  - **[O]** How a refused start or goal is recovered. The planner never moves it; the caller must fix it.

### 08 Trajectory Follower
- **Inputs:** waypoints, `x_est`, and follower parameters.
- **Outputs:** Twist `v_cmd = (v_x, v_y, ω_z)` in B → MPC and Swing Leg Controller.
- **Sequence:**
  1. Frame alignment M → W, and planar pose extraction.
  2. Waypoint manager: acceptance radius, goal flag.
  3. Error computation.
  4. Control policy: P-control **or** bang-bang. These are a dashed group of alternatives with one active.
  5. Raw twist → saturation, rate limit and stop logic.
- **Equations:**
  - `e_ρ = ‖w_k − p‖`, `e_ψ = wrap(atan2(Δy,Δx) − ψ)`
  - P-control: `v = k_v e_ρ`, `ω = k_ω e_ψ`
  - Bang-bang: `v = v_max·sgn`, `ω = ω_max·sgn(e_ψ)` with a deadband
- **Open:** **[O]** `T_WM`, gains and limits, turn-in-place behavior, and the policy choice.

### 09 Swing Leg Controller
- **Inputs:**
  - Desired Gait (entry input; not an algorithm)
  - Twist
  - `x_est`
  - Kinematic Model
  - Nominal geometry, swing parameters, IK parameters
- **Outputs:**
  - Planned Contact Schedule `c_plan` → MPC and WBC
  - Desired Joint Angles `q_des` → WBC and Joint Control
  - Desired Foot Positions `p_des,B,i` → WBC, drawn as an open interface
- **Sequence:**
  1. Gait Scheduler: phase clock → leg phase / contact.
  2. Raibert Heuristics: hip position in W → touchdown target.
  3. Swing Motion (yellow, the required internal motion definition): trajectory generator → world → base.
  4. Numerical IK, iterative: Pinocchio `FK_i(q_k)`, `J_i` → damped least-squares step → update and clamp → `q_k`, looping back.
- **Equations:**
  - Phase: `φ_i = (φ + φ_i) mod 1`; stance if `φ_i < β`; `T_st = βT_gait`
  - Touchdown: `p_td,i = p_hip,i + (T_st/2)·v + k_v(v − v_cmd)`
  - Damped least squares: `Δq = Jᵀ(JJᵀ+λ²I)⁻¹(p_des,B,i − FK_i(q_k))`
- **Open:**
  - **[O]** Swing curve type and apex height.
  - **[O]** Stance-leg reference source (yellow).
  - **[O]** `dq_des` source.
  - **[O]** Foot-space vs joint-space target for WBC.

### 10 MPC
- **Inputs:** `x_est`, Twist, `c_plan`, Dynamic Model (or the centroidal reduction), horizon and weights.
- **Outputs:** Desired Motion / Contact Forces `x*, f*` → WBC.
- **Formulation** (shown before the solver):
  - Reference generation integrates `v_cmd` over the horizon.
  - Prediction model `ẋ = f(x,u)` (yellow: the `x` and `u` definitions are open).
  - Discretization `x_k+1 = F(x_k,u_k;Δt)`.
  - Objective `Σ‖x_k − x_ref,k‖²_Q + ‖u_k‖²_R + ‖x_N − x_ref,N‖²_Q_N`.
  - Constraints: `x_0 = x_est`; in swing, `f_i = 0`; in stance, `‖f_xy‖ ≤ μf_z` and `f_min ≤ f_z ≤ f_max`; state and input limits.
  - NLP transcription (multiple shooting).
- **Solver:** SQP loop: linearize / quadratize → QP subproblem → MPC-side QP solver → step → line search / convergence → iterate (looping back, and warm-starting the next solve) → converged solution → plan extraction at `t_now`.
- **Open:**
  - **[O]** Nonlinear vs convex MPC, model reduction, and the `x` / `u` definitions.
  - **[O]** `N`, `Δt`, update rate, the SQP and QP implementation, interpolation, and infeasibility handling.
- **Note:** legged_control uses OCS2 for this. That is precedent only, not a decision.

### 11 Whole-Body Control
- **Inputs:** `x*, f*`, `x_est`, Dynamic Model, `c_plan`, `q_des`, limits, task weights.
- **Outputs:** Joint Torques `τ_ff` → Joint Control.
- **Sequence:**
  1. Pinocchio evaluation → `M`, `h`, `J_c`, `J̇_c v`, `J_sw`, `J̇_sw v`.
  2. Contact set from planned stance.
  3. Parallel task / constraint formulation:
     - floating-base equations of motion
     - no-slip
     - friction cone / force bounds
     - torque limits
     - base-motion task
     - swing / joint task
     - contact-force task
  4. These produce equality constraints, inequality constraints and weighted tasks → QP assembly → QP → qpOASES (with warm-start feedback) → `z*` → torque extraction.
- **Equations:**
  - Equations of motion: `M v̇ + h = Sᵀτ + J_cᵀ f`
  - No-slip: `J_c v̇ + J̇_c v = 0`
  - QP: `H = Σ w_i A_iᵀA_i`, `g = −Σ w_i A_iᵀ b_i`; `min ½zᵀHz + gᵀz` subject to the equality and inequality constraints; `z = (v̇, f, τ)`
- **Distinction:** this is one QP per tick, solved by qpOASES. It is distinct from MPC's SQP subproblems and solver.
- **Verified:** **[V]** legged_control's `WeightedWbc` builds `H = AᵀA` from weighted tasks and calls `qpOASES::QProblem`; `HierarchicalWbc` uses `HoQp`. This is precedent only.
- **Open:**
  - **[O]** Weighted vs hierarchical prioritization (yellow note on the weights box).
  - **[O]** Foot-space vs joint references, and which references apply during stance.
  - **[O]** Real-time performance of qpOASES in ROS 2.

### 12 Joint PD Controller
- **Inputs:**
  - `q_des`, `dq_des` (source TBD)
  - Measured `q`, `dq`
  - `τ_ff`
  - Gains `K_p`, `K_d`
  - `τ_max`
- **Outputs:** either Joint Torque Command `τ_cmd` (Option A) or the Hybrid Joint Command (Option B) → Execution Interface.
- **Sequence:** reference completion to 12 joints (yellow) → then exactly one of:
  - **Option A, software PD:** position error → P term; velocity error → D term; sum and saturation.
  - **Option B, firmware PD:** hybrid command packing, with no software PD.
- **Equation:** `τ_cmd = sat(τ_ff + K_p(q_des − q) + K_d(dq_des − dq), τ_max)`
- **Verified:** **[V]** Go2 `MotorCmd_` has `q_`, `dq_`, `tau_`, `kp_` and `kd_` fields, so firmware PD is possible.
- **Open:** **[O]** Which option. The outer dashed group states that PD is applied once. Also open: stance-leg reference ownership, gains, and limits.

### 13 ROS 2 Control
- **Inputs:**
  - `τ_cmd` or the Hybrid Joint Command
  - URDF `<ros2_control>` and controller YAML
  - `LowState_` from the robot
- **Outputs:**
  - `LowCmd_` (`MotorCmd_` ×12) → robot
  - `/joint_states`, `/imu` → Sensor Interfaces
  - State inputs → hosted controllers
- **Sequence:** controller-manager loop `read()` → `update()` → `write()` at `update_rate`:
  - The Resource Manager loads the hardware component and gives each command interface to exactly one controller.
  - Command interface alternatives: **Effort** (standard) or **Hybrid** (custom plugin, yellow).
  - Command interfaces → `write()` packs `LowCmd_`. `read()` decodes `LowState_` → state interfaces → `update()` and broadcasters.
  - A yellow **PD Ownership Decision** box produces the motor gain policy: software PD ⇒ motor `kp = kd = 0`; firmware PD ⇒ no software PD term.
- **Verified:** **[V]** On each `update()` cycle, the controller manager reads hardware state, updates the active controllers, and writes their commands.
- **Open:**
  - **[O]** Whether a Go2 hardware plugin is available.
  - **[O]** Effort vs hybrid interface.
  - **[O]** Whether MPC / WBC / PD are hosted as controller plugins.
  - **[O]** Update timing and transport.
  - **[O]** Avoiding two controllers claiming the same interface. A generic effort controller does not expose the Unitree hybrid fields.

---

## 3. Interface consistency table

| Interface (identical label in all files) | Producer | Consumers (low-level sheets) | Kind |
|---|---|---|---|
| Stereo Image Pair I_L, I_R (IR, infra1/2) | 01 | 03 | measured |
| RGB Image I_RGB | 01 | 06 | measured |
| Depth Image D | 01 | (published only) | measured |
| RealSense Point Cloud P_C | 01 (driver) | 06 | measured |
| LiDAR Point Cloud P_L | 01 | 06; 03 (conditional) | measured |
| IMU Measurements a_m, ω_m | 01 | 03, 05 | measured |
| Device Orientation q_IMU (device estimate) | 01 | 05 | device estimate |
| Measured Joint Angles q | 01 | 04, 05 (pass-through, TBD), 12 | measured |
| Measured Joint Velocities dq | 01 | 04, 05 (TBD), 12 | measured |
| Scalar Foot Forces f_i (normal direction unverified) | 01 | 05 | measured |
| URDF | file | 02 | config |
| Kinematic Model | 02 | 04, 09 | model |
| Dynamic Model | 02 | 10, 11 | model |
| Odometry T_WB_odo, v_odo, Σ_odo | 03 | 05 | estimated |
| Estimator Map (optional) | 03 | (none; not the GridMap) | estimated |
| Foot Positions rel. Base p_B,i = FK_i(q) | 04 | 05 | measurement-derived |
| Estimated State x_est, P_est | 05 | 06, 07, 08, 09, 10, 11 | estimated |
| Elevation GridMap h, σ², τ, RGB | 06 | (map product) | estimated |
| Traversability Cost Map C | 06 | 07 | derived |
| Waypoints {w_k} | 07 | 08 | planned (geometric) |
| Twist v_cmd (v_x, v_y, ω_z) | 08 | 09, 10 | desired |
| Desired Gait T_gait, β, φ_i | entry input | 09 | config / desired |
| Planned Contact Schedule c_plan,i(t) | 09 | 10, 11 | planned (≠ c_meas) |
| Desired Joint Angles q_des | 09 | 11, 12 | desired |
| Desired Foot Positions p_des,B,i | 09 | 11 (interface open) | desired |
| Desired Motion / Contact Forces x*, f* | 10 | 11 | optimized |
| Joint Torques τ_ff | 11 | 12 | optimized (feedforward) |
| Joint Torque Command τ_cmd | 12 (Option A) | 13 | command |
| Hybrid Joint Command q_des, dq_des, K_p, K_d, τ_ff | 12 (Option B) | 13 | command |

Two edges were added relative to the old high-level diagram, both stated explicitly here:
- `q, dq → State Estimation`. The Description says joint coordinates may be carried alongside the base estimate. It is marked tentative.
- `x_est → A* start pose`, inside sheet 07 only. The Description lists start / goal as an A* requirement without adding a high-level box.

---

## 4. High-level diagram corrections (`high level/`)

The high-level diagram was rebuilt with the same generator. Group boundaries and requested stages are unchanged. What changed:

- **Boundaries and boxes**
  - A dashed **Sensor Interfaces** boundary now groups the sensors, so each low-level sheet maps to one high-level group.
  - The combined "Stereo Image Pair + RGB Image" box was split into separate Stereo and RGB boxes.
  - Measured Joint Angles and Measured Joint Velocities are now separate boxes.
- **Data boxes for formerly unboxed connectors**
  - The Planned Contact Schedule now has its own data box. Before, it was only connectors.
- **Colors and legend**
  - Gray sensor fill, which is not in the prescribed palette, became third-party red (vendor hardware + driver).
  - The text legend became a compact legend of swatches.
- **Routing**
  - All connectors are re-routed: orthogonal, line jumps at crossings, no connector through an unrelated box, no overlapping connectors.
- **Remaining warnings**
  - Two series chains still connect processes directly, without data boxes in between: Height Map → Terrain Features → CNN, and Gait Scheduler → Raibert → IK.
  - These are the named stages requested at high level; their intermediate data is shown on sheets 06 and 09.
- **Backups:** the original files were backed up before overwriting. The backup is outside the project, in the session scratch directory, and may not survive.

## 5. Validation performed (all 14 files)

`python3 tools/diagram_gen/build.py` regenerates and validates every diagram. Add `--png` for raster previews. It checks:

- **XML and IDs:** the XML is well-formed, mxCell IDs are unique, every edge's source and target exist, and there are no embedded images.
- **Drawio/SVG equivalence:** the drawio and SVG have the same cell-ID set, identical box geometry, and identical edge waypoints.
- **Labels:** each label fits its box, measured with Arial-metric Liberation Sans.
- **Boxes and groups:**
  - Boxes do not overlap and keep at least a 10 px gap.
  - No box intrudes into a group it does not belong to.
  - Groups do not partially overlap, and no box covers a group title.
- **Connectors:**
  - Every connector is orthogonal and enters its target from the declared side.
  - No connector passes through an unrelated box, a group title, or the legend.
  - No collinear overlap or T-junction between independent connectors.
  - Crossings are drawn as semicircular jumps in the SVG. Draw.io draws its own jumps (`jumpStyle=arc`).

Final result: **ALL OK**, with 0 errors. The only warnings are the four process→process high-level links noted above.

Draw.io connectors use `orthogonalEdgeStyle` with explicit corner waypoints, so the file opens with the same routes. Moving a box afterwards re-routes with the normal Draw.io elbow behavior.

## 6. Primary sources consulted
- realsense-ros README (ros2-master): `pointcloud.enable`, `/camera/camera/depth/color/points`, infra1/infra2/color stream names. https://github.com/realsenseai/realsense-ros
- unitree_sdk2 Go2 IDL: `LowState_.hpp`, `IMUState_.hpp`, `MotorState_.hpp`, `MotorCmd_.hpp`, `LowCmd_.hpp`. https://github.com/unitreerobotics/unitree_sdk2/tree/main/include/unitree/idl/go2
- unilidar_sdk (Unitree L1 ROS 2 driver parameters; publishes cloud + IMU). Applicable only if the "4D LiDAR" is the L1, which is unconfirmed. https://github.com/unitreerobotics/unilidar_sdk
- legged_control README and `legged_wbc/src/WeightedWbc.cpp` (NMPC via OCS2; WBC via qpOASES). https://github.com/qiayuanl/legged_control
- ros2_control getting-started (controller manager read / update / write; resource manager). https://control.ros.org
- Pinocchio. https://github.com/stack-of-tasks/pinocchio

## 7. Combined low-level diagram, LaTeX document, PNG updates
- `low level/go2_lowlevel_combined.drawio` / `.svg` is built by `tools/diagram_gen/combine.py`. It places every component sheet as a block and keeps each block's internal routing. Each adjacent-subsystem stub is replaced by a real connector, running from the producer's data box to the consumer's matching input data box.
- Some producer outputs have no matching input box on the consumer sheet, so they are not drawn as connectors:
  - Pinocchio's evaluated quantities go to WBC. WBC evaluates them itself.
  - `p_des,B,i` goes to WBC. This interface is open.
  - `/joint_states` and `/imu` go to Sensor Interfaces.
- `tex/main.tex` contains headings, figures, and `\nocite{*}` with `references.bib`. Its figures come from `tex/figures/*.png`.
- `./update_pngs.sh` regenerates the PNGs from every `high level/*.svg`, `low level/*.svg` and `components/*/*.svg`:
  - With no option, it converts only SVGs that changed.
  - `--all` reconverts everything.
  - `--watch` keeps running and polls for changes.
  - `--build` first regenerates the diagrams from `tools/diagram_gen`.
