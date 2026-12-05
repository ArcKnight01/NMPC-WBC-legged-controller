# Kinematics and Dynamics Reference

Python reference implementations of forward and inverse kinematics and dynamics for the Go2, built with Pinocchio. They follow the Pinocchio path of `PythonIK_Code/NumericalIKSolverG1.py` (sslab_rl_deployment, G1 humanoid), adapted to a floating-base quadruped. Use them to check equations and to prototype before writing C++ in `state_estimation`, the MPC or the WBC. Nothing in the ROS packages imports them.

## Files

| File | What it computes | Main functions |
|---|---|---|
| `fk_reference.py` | Forward kinematics: frame poses, foot positions, Jacobians, J v, J̇ v | `load_robot_model`, `compute_foot_positions`, `compute_frame_jacobian`, `compute_frame_jacobian_derivative_times_velocity` |
| `ik_reference.py` | Inverse kinematics: damped least squares on a log6 error (the G1 method), and foot positions to joint angles | `solve_frame_pose_ik`, `solve_foot_positions_ik` |
| `id_reference.py` | Inverse dynamics: M, h, g, RNEA, torques with contact forces, static stance forces | `compute_mass_matrix`, `compute_inverse_dynamics_with_contacts`, `compute_static_stance_forces` |
| `fd_reference.py` | Forward dynamics: ABA, M⁻¹(τ − h), contact-constrained KKT solve, semi-implicit Euler step | `compute_forward_dynamics`, `compute_contact_forward_dynamics`, `update_state_semi_implicit_euler` |

## Equations

- Equations of motion: M(q) a + h(q, v) = Sᵀτ + J_c(q)ᵀ f, where S = [0 I] leaves the 6 base rows unactuated.
- IK step (G1 method): e = log6(T_current⁻¹ T_target), J in LOCAL axes, Δv = Jᵀ(JJᵀ + λ²I)⁻¹ e with the step norm capped at 0.25. An optional nullspace term pulls toward a home pose. Then q ← integrate(q, Δv).
- Contact FD: [M −J_cᵀ; J_c 0][a; f] = [Sᵀτ − h; −J̇_c v].

## Conventions

- Pinocchio free flyer: q = (p, quaternion x y z w, q_j) with nq 19; v = (v_base, ω_base in the base frame, q̇_j) with nv 18.
- This differs from the OCS2 centroidal state (h/m, p, θ ZYX, q_j) and from the 36-value `state_estimation` state (θ, p, q_j, ω_W, v_W, q̇_j). Convert before comparing numbers.
- Leg order is FL, FR, RL, RR, and each leg has hip, thigh, calf.
- Foot frames are `*_foot`, the foot-sphere centre, 0.020 m above the ground in stance.
- Contact forces are point forces in world axes.

## Run

```bash
source /opt/ros/jazzy/setup.bash && source ~/Repos/ROS2/EECE555x_Projects/traversability/install/setup.bash
```

```bash
cd ~/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller/docs/references/kinematics_dynamics && python3 fk_reference.py && python3 ik_reference.py && python3 id_reference.py && python3 fd_reference.py
```

Each file accepts `--urdf PATH`; the default is the installed `go2_description/urdf/robot.urdf`. Self-check results, Dec 5th, 2026 (Pinocchio 4.1.0):

- FK: J v against finite differences, 1.1e-6 m/s.
- IK: foot targets reached in 3 iterations, foot error 3.4e-6 m; calf pose IK converged.
- ID: RNEA against M a + h, 1e-14; stand Σ f_z = m g = 148.1 N (39.7 N per front foot, 34.3 N per rear foot); base residual 6e-14.
- FD: ABA against solve(M, ·), 3e-14; FD(ID(a)) = a; a 0.5 s held stand moved 1e-15 m.

## References

The course notes are in traversability [`docs/references/lecture_notes/`](https://gitlab.com/eece5554_rsn_project/traversability/-/tree/devel/docs/references/lecture_notes). The textbooks are local only, gitignored in traversability `docs/references/textbooks/`.

| Topic | File here | Lecture notes | Modern Robotics (Lynch & Park) |
|---|---|---|---|
| Poses, log/exp, `pin.integrate`, `log6` | fk, ik | EECE5550 `03_Introduction_to_Manifolds_and_Lie_Theory.pdf` | Ch. 3 (rigid-body motions, twists) |
| Forward kinematics, Jacobians | fk | EECE5550 `04a_Basic_Robot_Modeling_Kinematics.pdf` (forward/inverse/velocity kinematics) | Ch. 4 (product of exponentials, URDF), Ch. 5 (Jacobian, statics τ = Jᵀ F) |
| Numerical IK | ik | `04a` slide 38 | Ch. 6 (Newton-Raphson IK; the G1 solver is its damped form) |
| Mass matrix, RNEA, ABA, constrained dynamics | id, fd | none | Ch. 8 (8.3 Newton-Euler ID, 8.5 forward dynamics, 8.7 constrained dynamics) |
| Leg-odometry filter that uses FK | (state_estimation) | EECE5550 `07_Bayes_Filter_Implementations.pdf` (KF, EKF), EECE5554 `IMU_Part_Four.pdf` | none |

Hartley & Zisserman, *Multiple View Geometry*, is also in `textbooks/`; it serves the camera and elevation-mapping side, not these files.

## Notes

- State estimation needs FK, not IK. Foot positions and velocities come from J v. The leg-odometry measurement p_foot − p_base = R · FK(q_j) is what the filter fuses. IK is for the reference or swing-leg side.
- The static stance forces are minimum norm, with no friction cone. The WBC adds the cone and torque limits.
- Reference only: the G1 code's MuJoCo/DH Newton path is not ported.
