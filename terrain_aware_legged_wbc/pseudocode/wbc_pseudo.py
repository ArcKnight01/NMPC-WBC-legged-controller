# Go2 WBC pseudocode (proposed), solved with qpOASES.
# Baseline: legubiao ocs2_quadruped_controller src/wbc/WeightedWbc.cpp and WbcBase.cpp
# (the same code as qiayuanl legged_control legged_wbc).
# qpOASES 3.2: traversability/build/qpoases_colcon/download/include/qpOASES/
# Manual: docs/references/pdfs/qpOASES_user_manual.pdf
# Overview and equations: wbc_pseudo.md

# SETUP ONCE

# TODO: Load the Go2 model.
# Why: The model gives the mass matrix, nonlinear effects and foot Jacobians.
# Type: pinocchio::Model and pinocchio::Data.
# Source: Go2 URDF, same file and joint order as the MPC.
# TODO: Load the friction coefficient mu.
# Why: mu limits the sideways load a stance foot can take for a given normal load.
# Type: double. Baseline: 0.3. Target: mu_tilde = mu / sqrt(2) for the inner pyramid.
# TODO: Load the joint torque limits.
# Why: The motors cannot exceed them.
# Type: Eigen::VectorXd (12). Go2: 23.7, 23.7, 35.5 N m per leg (hip, thigh, calf).
# TODO: Load the swing-foot gains kp and kd.
# Why: They turn foot position and velocity errors into a commanded foot acceleration.
# Type: double each. Baseline: kp 350, kd 37.
# TODO: Load the task weights.
# Why: They trade off swing tracking, base acceleration and force tracking in one cost.
# Type: double each. Baseline: swingLeg 100, baseAccel 1, contactForce 0.05.
# Baseline applies w to the rows (effective w^2); target applies sqrt(w) (effective w).
# Source: go2_description/config/ocs2/task.info (weight.*).
# TODO: Load the qpOASES limits.
# Why: They bound the solve time inside one control tick.
# Type: qpOASES::int_t nWSR (baseline 20); qpOASES::real_t cputime in seconds (optional).

# TODO: Set the qpOASES options.
# Why: setToMPC() picks fast settings and turns on regularisation and equalities.
# qpOASES::Options options;
# options.setToMPC();                         // Options.cpp:191
# options.printLevel = qpOASES::PL_NONE;
# Baseline also sets options.enableEqualities = qpOASES::BT_TRUE (already on with setToMPC).
# TODO: Decide cold start or warm start.
# Why: QProblem::hotstart keeps H and A fixed, but the WBC's H and A change every tick.
# Cold start (baseline): a new qpOASES::QProblem every tick.
# Warm start (later): one qpOASES::SQProblem; init on tick 1, hotstart(H, g, A, ...) after.

# EACH CONTROL TICK: INPUTS

# TODO: Evaluate the MRT policy at the current time.
# Why: The WBC tracks the plan at this instant, not the whole horizon.
# Type: ocs2::vector_t x_star (24), u_star (24); std::size_t planned_mode.
# Source: mpc_policy (ocs2_msgs/msg/MpcFlattenedController), evaluated MRT-side.
# TODO: Build the measured rigid-body state.
# Why: The equations of motion and the Jacobians are evaluated where the robot is.
# Type: ocs2::vector_t x_rbd (36) = (base ZYX angles, base position, q_j, base angular velocity, base linear velocity, dq_j).
# Source: odom and joint_states.
# TODO: Unpack the planned mode into contact flags.
# Why: The flags choose stance rows and swing rows below.
# Type: std::array<bool, 4> contact, feet FL, FR, RL, RR. n_st = number of stance feet.

# EACH CONTROL TICK: MODEL EVALUATION

# TODO: Evaluate the measured dynamics.
# Why: They form the equations-of-motion constraint.
# M: Eigen::MatrixXd (18 x 18), mass matrix.
# b: Eigen::VectorXd (18), Coriolis, centrifugal and gravity terms.
# TODO: Evaluate the measured foot kinematics.
# Why: They form the stance and swing rows.
# J_i: Eigen::MatrixXd (3 x 18) per foot; J_c stacks all four (12 x 18).
# Jdot_v_i: Eigen::Vector3d per foot.
# p_i, pdot_i: Eigen::Vector3d per foot, world frame.
# TODO: Evaluate the desired model.
# Why: It gives the targets for the cost tasks.
# p_star_i, pdot_star_i: Eigen::Vector3d per foot, from x_star and u_star.
# f_star: Eigen::VectorXd (12) = u_star[0:12].
# vdot_b_star: Eigen::VectorXd (6), base acceleration from the desired centroidal momentum rate.

# EACH CONTROL TICK: CONSTRAINTS

# Decision vector z = (vdot (18), f (12), tau (12)), 42 entries.
# TODO: Add the equations of motion (18 equality rows).
# [M, -J_c^T, -S^T] z = -b, with S = [0 (12 x 6), I (12)].
# TODO: Add stance-foot no-motion rows (3 per stance foot, equality).
# [J_i, 0, 0] z = -Jdot_v_i.
# TODO: Add swing-foot zero-force rows (3 per swing foot, equality).
# f_i = 0.
# TODO: Add the friction pyramid (5 per stance foot, inequality).
# D(mu_tilde) R_WC_i^T f_i <= 0, rows (0, 0, -1), (+-1, 0, -mu), (0, +-1, -mu).
# Flat ground: R_WC_i = I. Terrain-aware: R_WC_i from terrain processing.
# TODO: Add the torque limits.
# Why: As variable bounds they cost less than constraint rows in an active-set solver.
# lb, ub: Eigen::VectorXd (42); entries 30-41 = tau_min, tau_max; entries 0-29 = -INFTY, +INFTY.
# Baseline: 24 inequality rows in A instead, and lb = ub = nullptr.
# TODO: Stack into A, lbA, ubA.
# Why: qpOASES takes one matrix and two bound vectors; an equality row has lbA = ubA.
# A: RowMajorMatrix (nC x 42), nC = 30 + 5 n_st (40 in trot, 50 standing).
# lbA, ubA: Eigen::VectorXd (nC); inequality rows have lbA = -qpOASES::INFTY.

# EACH CONTROL TICK: COST

# TODO: Add the swing-foot task (3 rows per swing foot).
# a_cmd_i = kp (p_star_i - p_i) + kd (pdot_star_i - pdot_i)
# [J_i, 0, 0] z ~ a_cmd_i - Jdot_v_i
# TODO: Add the base-acceleration task (6 rows).
# [I_6, 0, 0] z ~ vdot_b_star
# TODO: Add the contact-force task (12 rows).
# [0, I_12, 0] z ~ f_star
# TODO: Weight and stack the tasks.
# A_w = stack(sqrt(w_k) A_k), b_w = stack(sqrt(w_k) b_k).
# TODO: Form the Hessian and gradient.
# H: RowMajorMatrix (42 x 42) = A_w^T A_w (+ eps I).
# g: Eigen::VectorXd (42) = -A_w^T b_w.
# tau has no cost row, so H is only positive semidefinite.

# EACH CONTROL TICK: SOLVE WITH qpOASES (entry point)

# qpOASES::QProblem qp(42, nC, qpOASES::HST_SEMIDEF);      // QProblem.hpp:78
# qp.setOptions(options);
# qpOASES::int_t nWSR = 20;                                   // in: max; out: used
# qpOASES::real_t cputime = 0.002;                            // in: max seconds; out: used
# qpOASES::returnValue status = qp.init(H.data(), g.data(), A.data(),
#                                       lb.data(), ub.data(),
#                                       lbA.data(), ubA.data(),
#                                       nWSR, &cputime);      // QProblem.hpp:174
# Notes:
#   H and A must be row-major (manual Sec. 3.2); a column-major Eigen matrix gives the transposed problem.
#   H and A are shallow-copied: keep them alive and unchanged until init returns.
#   Pass nullptr for any bound vector that does not exist.
# TODO: Check the status.
# Why: The baseline ignores it, so a failed solve still reaches the motors.
# if qpOASES::getSimpleStatus(status) != 0:                  // Utils.hpp:319
#     0 solved, 1 max nWSR reached, -1 internal error, -2 infeasible, -3 unbounded
#     reject this solve; hold the last good torques or a safe fallback; count the failure
# TODO: Read the solution.
# Eigen::VectorXd z(42);
# qp.getPrimalSolution(z.data());                             // QProblemB.hpp:357

# EACH CONTROL TICK: OUTPUT

# TODO: Extract the feedforward torques.
# Why: Only the torques go to the motors; vdot and f are internal to the QP.
# tau_ff = z[30:42], 12 doubles in the joint order of the Go2 model.
# TODO: Publish them.
# Type: std_msgs/msg/Float64MultiArray on ctrl_msgs/torque_output (best effort, depth 1).
# Consumer: execution_interface, which forwards them to /effort_controller/commands.
