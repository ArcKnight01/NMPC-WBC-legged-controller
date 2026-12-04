# Go2 MPC pseudocode (proposed).
# OCS2 calls are C++ examples from the local f4e7056 checkout.
# https://github.com/leggedrobotics/ocs2/tree/ros2/ocs2_msgs/msg 
# SETUP ONCE

# TODO: Load the Go2 model.
# Why: The model describes link geometry and inertia.
# Source: Go2 URDF.

# TODO: Load state tracking weights Q.
# Why: Q sets how much errors in the planned state matter.
# Type: ocs2::matrix_t Q (24 x 24) for the full state cost.
# TODO: Load input tracking weights R.
# Why: R sets how much deviations from preferred forces or joint speeds matter.
# Type: ocs2::matrix_t R (24 x 24) in control-input coordinates.
# Baseline config weights foot velocity before mapping that block to joint speeds.
# TODO: Load joint limits.
# Why: Limits describe the valid travel or speed of each joint.
# Shape: one 12-vector per lower or upper joint bound.
# TODO: Load the assumed friction coefficient.
# Why: The coefficient describes how much sideways load a stance foot can sustain for a given normal load.
# Type: ocs2::scalar_t (double); one dimensionless value for the first version.
# TODO: Load horizon settings.
# Why: The horizon sets how far ahead MPC plans.
# Horizon duration: ocs2::scalar_t in seconds.
# TODO: Load SQP settings.
# Why: SQP settings govern how the solver improves a trajectory guess.
# Baseline config: go2_description/config/ocs2/task.info.
# Baseline reference config: go2_description/config/ocs2/reference.info.

# TODO: Define centroidal dynamics: (x, u) -> x_dot.
# Why: This predicts how momentum and posture change under a proposed input.
# Type: ocs2::vector_t x (24).
# Type: ocs2::vector_t u (24).
# Type: ocs2::vector_t x_dot (24).
# Source: shared robot model.
# Input: candidate foot forces.
# Shape: 4 x 3 force components, packed into 12 entries of u.
# Input: candidate joint speeds.
# Shape: 12 entries of u.

# TODO: Compute state residuals against the desired state.
# Why: This measures how far a candidate state misses its target at the same time.
# Type: ocs2::vector_t (24) when tracking the full state.
# TODO: Compute input residuals against the nominal input.
# Why: This measures how far a candidate force or joint speed is from its preferred value.
# Type: ocs2::vector_t (24).
# TODO: Sum the weighted squared residuals over the horizon.
# Why: This turns the residuals at all horizon steps into one score.
# Type: ocs2::scalar_t (1).

# TODO: Enforce zero force on swing feet.
# Why: An airborne foot cannot get a reaction force from the ground.
# Shape: 3 equality residuals per swing foot.
# TODO: Enforce zero velocity on planted feet.
# Why: A planted foot should not slide in the ideal stance model.
# Shape: 3 Cartesian velocity residuals per stance foot.
# TODO: Add a stance friction cone.
# Why: The cone limits which directions the ground can push on the robot.

# Terrain input: normal at the planned contact. 

# Type: 3-vector of doubles per contact; unit length.
# Flat-ground default: upward normal.
# Baseline: friction is a soft penalty.
# TODO: Add joint-position bounds.
# Why: Position bounds prevent a predicted joint angle from exceeding its travel.
# TODO: Add joint-speed bounds.
# Why: Speed bounds limit how fast the optimizer can ask a joint to move.

# TODO: Assemble the optimal control problem.
# Why: The problem is the math specification that the numerical solver receives.
# C++ type: ocs2::OptimalControlProblem.
# TODO: Set problem.dynamicsPtr.
# Why: This is the OCS2 field for the prediction model.
# TODO: Register the costs.
# Why: Costs tell the solver which feasible trajectories to prefer.
# TODO: Register the constraints.
# Why: Constraints specify what is allowed independently of tracking preference.

# TODO: Construct the solver.
# Why: SqpMpc creates the solver that improves a trajectory through local quadratic subproblems.
# ocs2::SqpMpc mpc(mpcSettings, sqpSettings, problem, initializer);
# Source: ocs2_sqp/include/ocs2_sqp/SqpMpc.h.
# Example problem getter: LeggedRobotInterface::getOptimalControlProblem().
# Example initializer getter: LeggedRobotInterface::getInitializer().
# Example internal setup: setupOptimalConrolProblem() (spelling in checkout).
# The example constructor calls the internal setup helper.

# TODO: Attach the reference manager.
# Why: The reference manager makes targets and contact timing available to the solver.
# mpc.getSolverPtr()->setReferenceManager(referenceManager);

# TODO: Construct the same-process MRT interface.
# Why: MRT bridges the horizon solver to the faster control loop in the same process.
# ocs2::MPC_MRT_Interface mrt(mpc);

# EACH MPC UPDATE: OBSERVATION

# TODO: Read the estimated base pose.
# Why: Pose tells us where the base is and which way it is oriented now.
# Internal shape: position (3) plus orientation coordinates (3) in the baseline.
# A quaternion on the wire has 4 orientation components; unpack before conversion.
# TODO: Read the estimated base twist.
# Why: Twist tells us how fast the base is translating and rotating now.
# Internal shape: linear velocity (3) plus angular velocity (3).
# Source: state estimator.
# TODO: Read the measured joint angles.
# Why: Joint angles describe the current leg posture.
# Internal shape: 12 doubles.
# TODO: Read the measured joint speeds.
# Why: Joint speeds describe how fast the joints are turning now.
# Internal shape: 12 doubles.
# Source: joint sensors.
# TODO: Express the base estimate in the expected local frame.
# Why: A consistent local frame lets the estimate and reference describe the same place.
# Local frame: odom.
# TODO: Build the 24D centroidal state with the shared model.
# Why: The model converts measured motion into mass-normalized momentum for MPC.
# Rigid-body snapshot shape: 36 scalars with a six-coordinate base pose.
# Output type: ocs2::vector_t (24).
# State block: normalized centroidal momentum (6).
# State block: base pose (6).
# State block: joint angles (12).
# TODO: Pack measured contact flags into the current mode.
# Why: The mode labels which feet are estimated to be touching now.
# Flag shape: 4 Booleans in the configured foot order.
# Packed type: std::size_t (one mode ID).
# Source: contact estimator.
# TODO: Fill the observation timestamp.
# Why: The timestamp tells the solver when the state estimate applies.
# Type: ocs2::scalar_t (double), seconds.
# TODO: Fill the observation state.
# Why: This state is the starting point of the new prediction.
# Type: ocs2::vector_t (24).
# TODO: Fill the observation mode.
# Why: This field records the measured contact pattern separately from the state vector.
# Type: std::size_t (1).
# TODO: Use the last evaluated policy input if filling observation.input.
# Why: The previous input records what the controller last requested, not what the sensors measured.
# Type: ocs2::vector_t (24).
# TODO: Initialize observation.input before the first policy.
# Why: Before the first policy there is no previous evaluated input to copy.
# Type: ocs2::SystemObservation.

# EACH MPC UPDATE: REFERENCES

# TODO: Generate the base-link reference over the horizon.
# Why: The reference gives desired base poses at future times, not a prediction of what will happen.
# Input: estimated starting base pose.
# Input: commanded Twist from the trajectory follower.
# ROS type: geometry_msgs/msg/Twist.
# Payload: 3 linear and 3 angular components.
# Input: horizon times from MPC settings.
# Type: ocs2::scalar_array_t (N_ref timestamps; N_ref is variable).
# Baseline example: control/TargetManager.cpp.

# TODO: Read the planned contact schedule.
# Why: The schedule says which feet should support the robot and when.
# Type: ocs2::ModeSchedule.
# eventTimes: std::vector<ocs2::scalar_t> (M-1).
# modeSequence: std::vector<std::size_t> (M).
# Source: gait scheduler.
# The planned schedule is separate from observation.mode.
# TODO: Adapt the planned footholds for OCS2.
# Why: A foothold is the target location for the next touchdown.
# Geometry shape: 3 position coordinates per foothold.
# Proposed transport type: TBD.
# TODO: Adapt the swing trajectory for OCS2.
# Why: The swing trajectory describes how the foot should travel while airborne.
# Sample position shape: 3 coordinates per swing foot.
# Sample count depends on the horizon and gait.
# Source (proposed): locomotion reference.
# Current SwingLegNode output: swing joint references only.

# TODO: Assign nominal support force to stance feet.
# Why: The nominal stance force is a preferred load share, not a required force.
# Flat-ground default: share robot weight across planned stance feet.
# TODO: Set nominal swing-foot forces to zero.
# Why: The nominal swing force is zero because the foot has no ground contact.
# TODO: Set nominal joint speeds to zero.
# Why: Zero nominal joint speed discourages unnecessary motion without forbidding a step.

# TODO: Supply the target trajectories.
# Why: The target trajectories tell OCS2 what to track at each reference time.
# Type: ocs2::TargetTrajectories.
# timeTrajectory: ocs2::scalar_array_t (N_ref).
# stateTrajectory: ocs2::vector_array_t (N_ref vectors of length 24).
# inputTrajectory: ocs2::vector_array_t (N_ref vectors of length 24 when populated).
# referenceManager->setTargetTrajectories(targetTrajectories);
# TODO: Supply the planned schedule if our adapter owns it.
# Why: The schedule tells OCS2 when to switch between stance and swing rules.
# referenceManager->setModeSchedule(modeSchedule);
# Baseline owner: GaitManager (gait.info).

# SOLVER LOOP

# TODO: Pass the latest observation to MRT.
# Why: The observation gives the solver the latest starting point.
# mrt.setCurrentObservation(observation);
# TODO: Advance the MPC solve.
# Why: Advancing MPC asks the solver to improve the plan over the horizon.
# mrt.advanceMpc();
# Internal solve entry: MPC_BASE::run(observation.time, observation.state).
# The wrapper calls run(); do not call it again.
# Source: ocs2_mpc/src/MPC_MRT_Interface.cpp.

# FASTER CONTROL TICK

# TODO: Wait for the first policy before evaluating.
# Why: There is nothing to evaluate until the first solve has produced a policy.
# TODO: Adopt the latest completed policy.
# Why: Adopting the policy switches the control loop to the newest available result.
# mrt.updatePolicy();
# TODO: Evaluate the active policy at the current tick.
# Why: Evaluation reads the targets for now instead of sending WBC the entire horizon.
# mrt.evaluatePolicy(observation.time, observation.state,
#                    desiredState, desiredInput, plannedMode);
# Source: ocs2_mpc/include/ocs2_mpc/MRT_BASE.h.
# TODO: Pass the evaluated desired state to WBC.
# Why: This tells WBC what robot motion to track now.
# Type: ocs2::vector_t (24).
# TODO: Pass the evaluated desired input to WBC.
# Why: This gives WBC the planned contact-force and joint-speed targets for this tick.
# Type: ocs2::vector_t (24).
# Force block: 12 scalars.
# Joint speed block: 12 scalars.
# TODO: Pass the evaluated planned mode to WBC.
# Why: This gives WBC the contact pattern the evaluated policy expects now.
# Type: std::size_t (1).
