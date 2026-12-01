# Go2 — High-Level Diagram Description

## Scope and reading order

This architecture follows the selected groupings for EECE5554 Robot Sensing and Navigation and EECE5550 Mobile Robotics. Read the sensor and model entry points first, then odometry, forward kinematics, contact-aided estimation, elevation mapping, path planning, trajectory following, swing-leg control, MPC, WBC, joint PD control, and ROS 2 Control. These are interacting branches, not one serial chain. Calibration is assumed complete. Granular terrain and sand models are excluded. The design is proposed; implementation, rates, exact estimators, and interface ownership remain to be confirmed.

The high-level diagram contains only the requested functional groups, their named internal stages, and the data necessary to show their interfaces. Detailed equations, implementation alternatives, and unresolved choices belong here and in the future separate low-level diagrams.

# 01  Sensor entry points

## RealSense Stereo Camera

Outputs: stereo image pair, RGB image, depth image, and driver-generated point cloud. The exact camera model is unspecified. For common RealSense depth cameras, the stereo pair is left/right infrared imagery, not a pair of RGB images; RGB generally comes from a separate color stream. Confirm the actual camera and enabled streams before choosing a visual estimator. Keep “stereo pair” distinct from “RGB image.”

Flow: stereo images → VIO/VSLAM/VINS; RGB imagery → Elevation Mapping for color or semantic features; point cloud → Elevation Mapping. Depth remains a published measurement even when downstream mapping uses the driver point cloud. No standalone Depth2PointCloud component is included because the RealSense ROS driver supports point-cloud publication with pointcloud.enable:=true. This is an explicit driver configuration, not an assumption that every camera publishes points by default. If the selected driver cannot publish points, introduce Depth2PointCloud later rather than silently changing the interface.

## 4D LiDAR

Output: point cloud. Flow: point cloud → Elevation Mapping; optional point cloud → the chosen multimodal odometry/SLAM implementation if LiDAR fusion is supported. “4D” is a product designation and does not imply a particular fourth point attribute or automatically provide odometry. Confirm the available point fields, timestamps, frame, and scan organization.

## IMU

Outputs: measured acceleration and angular rate; orientation may also be supplied by the device estimator. An IMU alone does not directly measure translational odometry. Flow: inertial measurements → VIO/VSLAM/VINS and Contact-Aided KF prediction. Odometry is the estimated output of the former group. Keep raw measurements and estimated quantities distinct.

## Joint Encoders

Primary output: measured joint angles q. Flow: q → Forward Kinematics; joint feedback → Joint PD Controller. Joint velocity q\_dot is also needed for derivative feedback and some kinematic observation models; confirm whether telemetry supplies it or it must be estimated. Joint angle is already a joint-coordinate “position.” Forward kinematics computes Cartesian foot/link positions from those angles.

## Foot Force Sensors

Output: scalar foot-force readings per foot in the Go2 low-state interface. Force scale, units, filtering, sensor availability on the actual robot, and contact thresholds require verification. Do not label these as measured 3D contact-force vectors or terrain-normal directions. A scalar load along a known sensing axis is not a measured surface-normal vector.

Flow: foot-force readings → Contact-Aided KF group, where contact classification decides which foot constraints are reliable. A stance foot is approximately fixed relative to the world when it does not slip. Contact detection and slip rejection are internal estimation responsibilities, not additional high-level boxes. The diagram retains “normal direction unverified.”

# 02  Additional entry points and Pinocchio

## Desired Gait

Represents a chosen gait pattern and its scheduling parameters: stance/swing ordering, cycle duration, duty factor, and phase offsets as applicable. Flow: Desired Gait → Gait Scheduler inside Swing Leg Controller. The resulting contact schedule is shared with MPC and WBC. Planned stance and measured contact are different quantities and must retain separate interfaces.

## Pinocchio — robot model

Input: URDF containing joint structure, geometry offsets, inertial parameters, and joint information. Output: the robot's kinematic and dynamic model representation and algorithms for evaluating it. Pinocchio loads a model; it does not identify unknown inertial parameters from the URDF.

Flow: URDF → Pinocchio → Kinematic Model → Forward Kinematics and Numerical IK. Dynamic Model → MPC and WBC. A reduced centroidal MPC model may be derived from the full model; this reduction must be specified rather than assuming MPC and WBC use identical state dimensions.

Model-dependent evaluated quantities include transforms, foot positions, Jacobians, mass matrix M(q), nonlinear effects h(q,q\_dot), and center of mass. Their evaluation also needs the current configuration and, where applicable, velocity. Distinguish fixed model parameters from evaluated quantities that change with the state. Pinocchio is a third-party library, not a physical input sensor or state estimator.

# 03  VIO / VSLAM / VINS

Inputs: synchronized stereo images and inertial measurements; LiDAR point cloud only if the selected implementation supports that fusion. These names denote overlapping estimator families or alternative implementations; do not represent them as three sequential algorithms. A purely visual-inertial implementation does not acquire LiDAR support merely because its box receives a LiDAR arrow.

Main output: odometry, including pose and velocity as available, with timestamp, reference frame, and uncertainty. Optional output: an estimator map. That map may be sparse landmarks or another representation; it is not automatically the elevation GridMap and is not connected to mapping as if they were interchangeable.

Flow: stereo \+ IMU (+ supported LiDAR) → estimator → Odometry → Contact-Aided KF. Establish whether the estimator publishes continuous odometry, globally corrected pose, or both. Loop-closure jumps must not be fed directly into a continuous locomotion controller without a defined frame interface.

Open choices: estimator package, input image streams, LiDAR support, odometry frame, covariance availability, latency, and handling of shared IMU information. Naively fusing VIO odometry and the same IMU as independent information can produce an overconfident contact-aided filter; account for correlation or define a justified approximation.

# 04  Forward Kinematics

Recommended box name: Forward Kinematics. The output should be called Foot Positions Relative to Base, not “joint positions,” which could be confused with joint angles.

Inputs: measured joint angles and the Pinocchio kinematic model. Core relation for foot i: p\_foot\_i\_in\_base \= FK\_i(q). Optional velocity relation: v\_foot\_i\_in\_base \= J\_i(q) q\_dot. Floating-base world positions additionally require the base pose; leg-relative observations can be evaluated without first knowing the world pose.

Flow: Joint Encoders → Measured Joint Angles → Forward Kinematics → Foot Positions Relative to Base → Contact-Aided KF. This is a measurement-derived branch. Do not substitute desired IK joint angles for the measured encoder angles used by state estimation.

# 05  State Estimation — Contact-Aided KF

Inputs: IMU measurements, measured foot positions from Forward Kinematics, foot-force/contact observations, and external odometry. Possible additional joint velocities depend on the chosen observation model.

Internal sequence: inertial prediction → contact classification → stance-foot kinematic corrections → odometry correction → estimated state and covariance. Orientation dynamics make this generally an extended or invariant Kalman filter; “KF” remains the high-level group name until its formulation is selected.

Output: estimated base position, orientation, linear velocity, and any chosen IMU biases/contact states, with uncertainty. Joint coordinates and velocities may be carried alongside the base estimate for control; they need not all be stochastic filter states.

Flow: Estimated State → Elevation Mapping for measurement registration; → Trajectory Follower for waypoint tracking; → Swing Leg Controller for foot-placement feedback; → MPC and WBC. Define frames, timestamp alignment, and the state subset required by each consumer. Contact constraints are valid only while the stance/slip assumptions hold.

# 06  Elevation Mapping

Inputs: RealSense and/or LiDAR point clouds, RGB imagery for registered color or semantic information, and estimated robot pose for transforming measurements into the mapping frame. The point-cloud sources can be alternatives or jointly used; they are not sequential conversions of one another.

Requested series chain: Height Map → Terrain Features Calculation → Traversability Estimation (CNN) → Elevation GridMap → Traversability Cost Map. The high-level diagram preserves this sequence. Height variance and color are retained or propagated as map layers while the features and CNN compute traversability.

Height map: project registered point measurements into a 2.5D grid; maintain per-cell elevation and variance. Terrain features may include slope, roughness, height discontinuities, and uncertainty; select features required by the chosen CNN rather than claiming a particular trained model exists. Traversability CNN: infer a traversability score or cost from the selected local features and any supported appearance inputs.

Output: GridMap with elevation/height, variance, traversability/cost, and RGB layers. The planner consumes the traversability layer through a defined cost convention. GridMap is a layered map representation, not a CNN, planning algorithm, or synonym for a point cloud. RGB values alone are color; semantic classes require an actual inference method. Specify registration and the semantic source before claiming semantic mapping.

Open choices: map frame, extent, resolution, rolling/global behavior, point-cloud fusion policy, unknown-cell policy, feature definitions, CNN training or pretrained source, cost range, and uncertainty treatment. A 2.5D grid cannot represent arbitrary multiple surfaces at one horizontal cell.

# 07  A\* Path Planner

Input: Traversability Cost Map. Output: ordered waypoints representing a geometric route. Internally, A\* also requires start and goal, map resolution, neighborhood connectivity, valid-cell policy, and a heuristic; these are documented requirements without adding new high-level entry boxes beyond the requested scope.

Flow: cost map → A\* search → Waypoints → Trajectory Follower. The edge cost must correspond to the map's traversability convention; low versus high traversability scores are not interchangeable with low versus high traversal cost. Choose an admissible heuristic if optimality is required. Waypoints are not automatically time-parameterized trajectories or dynamically feasible legged motions.

# 08  Trajectory Follower

Inputs: waypoints and estimated robot pose/state. Output: commanded base Twist, typically planar linear velocity and yaw rate, expressed in a declared frame.

Flow: waypoint selection and pose error → P-control or bang-bang policy → bounded Twist → MPC and Swing Leg Controller. These are alternative policies, not serial stages. P-control is a practical initial candidate; bang-bang control requires switching rules and may produce abrupt commands. Specify waypoint acceptance, turn behavior, command limits, and stopping behavior inside this group.

The follower converts a geometric route into base-velocity requests. It does not compute joint torques, contact forces, or a gait. Its velocity request is a reference for the locomotion controller, not a guarantee that the robot can realize the command.

# 09  Swing Leg Controller

Keep this as one high-level grouping for now. “Gait and Swing-Leg Reference Generator” is a more encompassing alternative name because the group schedules all contacts as well as producing swing-leg references. Separate its three named internal stages in low-level views, while preserving the requested boundary in the high-level view.

Inputs: Desired Gait, commanded Twist, estimated state, and kinematic model. Main sequence: Gait Scheduler → Raibert Heuristics → Numerical IK → Desired Joint Angles.

Gait Scheduler: determines each foot's stance/swing phase and time remaining. Its contact schedule also feeds MPC and WBC. Raibert heuristics: select swing-foot touchdown positions using desired velocity, measured velocity, stance time, and nominal geometry. A common conceptual placement term is (stance\_time / 2\) × base\_velocity \+ velocity\_feedback\_gain × (base\_velocity − desired\_velocity), with frame/sign conventions explicitly defined. This is a foot-placement heuristic, not the entire swing trajectory.

Numerical IK: use the kinematic model to solve for joint angles producing the desired swing-foot positions. Conceptually solve FK(q\_desired) ≈ p\_foot\_desired subject to joint limits. Pinocchio supplies kinematics and Jacobians; the numerical IK iteration and convergence policy must still be selected. Desired foot motion through the swing must be defined internally even though no additional high-level stage is introduced.

Outputs: desired joint angles to WBC and Joint PD Controller; contact schedule to MPC and WBC. Foot-space targets may also be useful for WBC; retain that as an unresolved interface rather than replacing the requested joint-angle output. Joint velocity references and stance-leg reference ownership must be defined before complete joint PD control is implemented. Swing-leg angles alone do not specify every stance joint.

# 10  MPC

Purpose: predict the robot's future motion and choose feasible control actions over a finite horizon while tracking the Twist-derived motion reference. At each update, start from the estimated current state, optimize the horizon, apply the current part of the result, then repeat with new feedback.

Inputs: estimated state, desired motion derived from commanded Twist, scheduled contacts, and the selected dynamic model. Joint/input limits, friction assumptions, objective weights, horizon, and time discretization are internal problem settings. The high-level diagram does not add separate configuration boxes.

A representative formulation is minimize Σ tracking\_cost(x\_k, reference\_k) \+ control\_cost(u\_k) \+ terminal\_cost(x\_N), subject to x\_0 \= estimated\_state, x\_(k+1) \= dynamics(x\_k,u\_k), and contact/friction/state/input constraints. The exact definition of x and u remains open. A centroidal formulation often optimizes base/centroidal motion and ground-reaction forces; other formulations include joint motion variables.

Requested solver: SQP/Optimization Solver. In nonlinear MPC, discretization produces a nonlinear program; SQP solves a sequence of local quadratic approximations. SQP is an optimization method, not a separate physical controller and not necessarily the same solver used by WBC.

Output to WBC: desired motion/state trajectory and optimized contact-force references for the current control time. Label these “Desired Motion / Contact Forces” until the actual formulation determines precise message fields. MPC does not necessarily output joint torques in this architecture. Desired joint angles come from the selected swing-reference branch, while WBC enforces full-body consistency.

Open choices: nonlinear versus convex MPC, model reduction, state/input definitions, horizon, update frequency, exact SQP implementation, interpolation of the optimized plan, and feasibility handling. No specific solver implementation is asserted by naming SQP.

# 11  WBC — Whole-Body Control

Inputs: MPC desired motion and contact-force references; estimated robot state; Pinocchio dynamic model; contact schedule; and desired joint/swing references. Purpose: convert task-level requests into joint torques while satisfying whole-body dynamics and contact constraints.

Core dynamics: M(q) q\_ddot \+ h(q,q\_dot) \= Sᵀ tau \+ J\_contact(q)ᵀ contact\_forces. For stance contacts, acceleration constraints approximately enforce J\_contact q\_ddot \+ J\_dot\_contact q\_dot \= 0 under a no-slip assumption. Friction constraints, force bounds, torque bounds, and task weights or priorities must match the selected formulation.

Representative decision variables: generalized accelerations, contact forces, and joint torques, or a reduced equivalent. Objective: track base motion, swing/joint references, and force targets. Constraints establish physically consistent torques; desired joint angles should be an objective/reference, not a replacement for the dynamic model.

Requested numerical solver: qpOASES. It solves the quadratic program assembled by WBC; it is not itself the whole-body-control formulation. Confirm compatibility and real-time performance in the chosen ROS 2 environment.

Output: joint torques tau\_feedforward → Joint PD Controller. Whether WBC directly tracks foot-space references or desired joint angles, and which references apply during stance, remain interface decisions.

# 12  Joint PD Controller

Inputs: desired joint angles; measured joint angles and velocities; desired joint velocity if specified; and WBC feedforward joint torques. Representative combined command: tau\_command \= tau\_feedforward \+ Kp(q\_desired − q\_measured) \+ Kd(q\_dot\_desired − q\_dot\_measured).

The PD loop stabilizes joint tracking around the feedforward torque. It does not convert an incoming torque into a position error. Derivative feedback requires velocity information; omitting that interface from the implementation would leave the stated PD law incomplete.

Proposed diagram flow: WBC → Joint Torques → Joint PD Controller; Desired Joint Angles → Joint PD Controller; measured joint feedback → Joint PD Controller; result → Joint Torque Command → ROS 2 Control. This represents a software effort-command architecture. If the Go2 motor interface performs PD internally using q, dq, Kp, Kd and feedforward torque fields, move the PD ownership accordingly. Apply PD exactly once. Confirm full-joint reference ownership and torque limits before implementation.

# 13  ROS 2 Control

Role: controller execution and the hardware read/update/write interface. It is not an additional mathematical control law after PD. The high-level output box indicates where the joint command reaches the execution interface; actual controller plugins may host MPC/WBC/PD within the framework.

Proposed flow: hardware feedback is read → controller update computes commands → hardware interface writes commands. The diagram retains sensors as their explicit entry points and ends at ROS 2 Control rather than adding unrequested actuator/plant boxes. The physical feedback loop closes through robot motion and the listed sensors.

Open choices: effort versus hybrid command interface; placement of PD in software or motor firmware; Go2 hardware plugin availability; controller resource ownership; update timing; and transport to the robot. Do not assume a generic ROS 2 Control effort controller automatically exposes every Unitree hybrid command field. Avoid both duplicate PD loops and simultaneous controllers writing conflicting interfaces.

# 14  Evidence and decisions to resolve

RealSense point-cloud capability and infrared/color stream distinctions: https\://github.com/realsenseai/realsense-ros

Go2 IMU fields: https\://github.com/unitreerobotics/unitree\_sdk2/blob/main/include/unitree/idl/go2/IMUState\_.hpp

Go2 scalar foot-force interface: https\://github.com/unitreerobotics/unitree\_sdk2/blob/main/include/unitree/idl/go2/LowState\_.hpp

Pinocchio model and algorithms: https\://github.com/stack-of-tasks/pinocchio

NMPC/SQP and WBC reference architecture: https\://github.com/qiayuanl/legged\_control — useful precedent, not proof of ROS 2 compatibility or of this project's implementation.

ROS 2 Control command and state interfaces: https\://control.ros.org/humble/doc/ros2\_controllers/joint\_trajectory\_controller/doc/userdoc.html — illustrates supported interface/control-law combinations; it does not prescribe using the Joint Trajectory Controller for this stack.

Priority decisions: actual RealSense model and streams; LiDAR-fusion estimator support; measured foot-force interpretation; estimator frames and shared-information handling; CNN source; MPC state/control formulation; WBC reference contract; complete joint references; and PD/ROS 2 Control ownership. Preserve these as open until verified.

# 15  Prompt for Claude — Separate Low-Level Diagrams

Use the following prompt together with this document and the new high-level diagram:

Create separate, fully editable low-level Draw.io diagrams for the Unitree Go2 EECE5550 and EECE5554 project. Do not create a combined low-level diagram yet.

First read “Formatting Requirements” pdf attached, as well as the Diagram Description pdf attached. Use the attached go2\_highlevel\_grouped.drawio and its SVG as the subsystem boundary and interface reference. If any source is inaccessible, identify it explicitly and request the missing content; do not claim to have read it.

The current Diagram Description and selected high-level diagram supersede previous combined diagrams. Assume sensors are already calibrated. Exclude calibration procedures, granular-terrain/sand models, and unrelated components. Do not silently change group boundaries or decide open architectural choices. Research uncertain technical interfaces using primary sources and distinguish verified capabilities, proposed design, and unresolved implementation.

Produce one separate .drawio file and one matching SVG for each group: (1) sensor interfaces and measurements, (2) Pinocchio robot model, (3) VIO/VSLAM/VINS, (4) Forward Kinematics, (5) Contact-Aided State Estimation, (6) Elevation Mapping, (7) A\* Path Planner, (8) Trajectory Follower, (9) Swing Leg Controller, (10) MPC, (11) WBC, (12) Joint PD Controller, and (13) ROS 2 Control. Desired Gait is an input to the swing-leg diagram, not an invented independent processing algorithm. Sensor interfaces may be delivered as one interface sheet with a separate box per sensor. Keep all processing decomposition within the corresponding group. Show external producer/consumer interfaces as concise boundary data boxes, without expanding adjacent groups.

For each diagram, decompose the group from first principles into the calculations, algorithm stages, optimization problem, numerical solver, and data needed to understand implementation. Show series chains in sequence and parallel branches explicitly. Use individual editable native boxes and connectors, not embedded flattened images. Maintain identical interface names, measured/estimated/desired distinctions, reference frames, and notation across all files. Place configuration and sensor inputs at the beginning. Keep assumptions and explanatory prose in a companion explanation rather than descriptive paragraphs inside diagrams.

Preserve these specific contracts: RealSense driver-generated point cloud means no separate Depth2PointCloud; stereo imagery is not automatically RGB stereo; raw IMU measurements are not odometry; scalar foot-force values are not measured terrain normals; FK uses measured angles and produces Cartesian foot positions; odometry feeds contact-aided estimation; its estimated state feeds mapping, following, swing reference generation, MPC, and WBC. Treat LiDAR fusion as conditional on estimator support and a SLAM map as distinct from an elevation GridMap.

Elevation Mapping must retain Height Map → Terrain Features Calculation → Traversability Estimation (CNN), producing GridMap height, variance, traversability/cost and RGB layers. A\* outputs geometric waypoints; the follower converts them to a Twist using P-control or bang-bang as alternatives. Swing Leg Controller contains Gait Scheduler → Raibert foot-placement heuristics → Numerical IK using the Pinocchio kinematic model, and outputs desired joint angles. Identify the internal swing-motion requirement and share the contact schedule with MPC/WBC. Do not conflate planned contact with measured contact.

MPC receives estimated state, desired motion from Twist, scheduled contacts and a chosen dynamic model; explain the model, discretization, objective and constraints before the SQP/optimization solver. Output desired motion and contact-force references to WBC; preserve open state/input definitions. WBC uses state, dynamic quantities, motion/force targets, gait contacts and swing/joint references, formulates the quadratic program and solves it using qpOASES to output joint torques. Distinguish the WBC QP from MPC's SQP subproblems.

The PD diagram must show measured and desired joint coordinates/velocities, feedforward WBC torque, proportional and derivative terms, and the resulting command. Do not implement PD twice. ROS 2 Control must show read/update/write and resource/interface ownership, distinguish effort and hybrid alternatives, and preserve the open question of software versus motor-firmware PD. Pinocchio provides models and evaluated algorithms, not an independent controller.

Apply every formatting rule in the Formatting Requirements document, including left-to-right (primarily things should flow left to right, very rarely top-down)/downward flow, right-angle connectors, solid dataflow arrows, semicircular line jumps at independent crossings, no connectors through unrelated boxes, dashed subsystem boundaries, concise rectangular labels, white thick black bold data boxes, prescribed ownership/library colors, and a compact legend. Arrange each separate diagram on a legible page rather than making an excessively wide chain.

Validate each XML file, unique IDs, edge endpoints, diagram/SVG equivalence, label fit, absence of overlapping boxes, and connector routing. Provide each .drawio and SVG as downloadable files with an inline SVG preview, plus concise per-group inputs, outputs, internal sequence, equations and unresolved decisions. Finish with an interface consistency table across the separate diagrams. Never generate a combined low-level diagram.

