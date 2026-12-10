# MpcSolver

[`MpcSolver.hpp`](../include/terrain_aware_legged_mpc/MpcSolver.hpp)

![MPC: SQP & HPIPM](../../docs/diagrams/components/MPC/subcomponents/SQP_and_HPIPM/mpc_sqp_and_hpipm.svg)

## 1. Build the initializer

$$
(\mathbf u_k, \mathbf x_{k+1}) = \begin{cases} \big(\mathbf u^{\mathrm{prev}}(t_k),\ \mathbf x^{\mathrm{prev}}(t_{k+1})\big), & t_{k+1} \le t_M^{\mathrm{prev}} \\ \big(\mathbf u_{\mathrm{wc}}(t_k),\ \mathbf x_k\big), & \text{otherwise} \end{cases}
$$

- Inputs: the centroidal model information; the reference manager (planned contact flags for $\mathbf u_{\mathrm{wc}}$); $\mathbf x^{\mathrm{prev}}$, $\mathbf u^{\mathrm{prev}}$, the previous solution, ending at $t_M^{\mathrm{prev}}$.
- Outputs: the initial guess at every node of the new horizon.

```cpp
std::unique_ptr<ocs2::Initializer> buildInitializer( const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                                     const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager )
{


    // pseudo-code:
    // return std::make_unique<ocs2::legged_robot::LeggedRobotInitializer>( centroidalModelInfo,
    //                                                                      referenceManager,
    //                                                                      true )        (extend normalized momentum)
}
```

At 100 Hz only the last ~10 ms of each new horizon come from the initializer, which holds the state and applies the weight-compensating input $mg/N_{\mathrm{st}}$ per stance foot.

## 2. Build the SQP MPC

$$
\mathbf Z_{j+1} = \mathbf Z_j + \alpha_j\,\delta\mathbf Z_j, \qquad \mathbf Z = (\mathbf x_0, \dots, \mathbf x_N,\ \mathbf u_0, \dots, \mathbf u_{N-1})
$$

- Inputs: the MPC settings ($T_h = 1$ s); the SQP settings ($\Delta t = 0.015$ s, RK2, one SQP iteration, 3 threads); the optimal control problem; the initializer; the reference manager.
- Outputs: `ocs2::SqpMpc`; each iteration solves the structured QP for $\delta\mathbf Z_j$ with HPIPM and picks $\alpha_j \in (0, 1]$ by a filter line search.

```cpp
std::unique_ptr<ocs2::SqpMpc> buildSqpMpc( const ocs2::mpc::Settings &                                         mpcSettings,
                                           const ocs2::sqp::Settings &                                         sqpSettings,
                                           const ocs2::OptimalControlProblem &                                 problem,
                                           const ocs2::Initializer &                                           initializer,
                                           std::shared_ptr<ocs2::legged_robot::SwitchedModelReferenceManager>  referenceManager )
{


    // pseudo-code:
    // mpcSettings = ocs2::mpc::loadSettings( taskFile, "mpc" )        (time horizon 1 s, MPC 100 Hz)
    // sqpSettings = ocs2::sqp::loadSettings( taskFile, "sqp" )        (dt 0.015 s, RK2, 1 SQP iteration, 3 threads)
    //
    // mpc = std::make_unique<ocs2::SqpMpc>( mpcSettings, sqpSettings, problem, initializer )
    // mpc->getSolverPtr()->setReferenceManager( referenceManager )
    //
    // return mpc
}
```

With one SQP iteration per solve the convergence tests never run; the warm start carries the solution forward between solves.

## 3. Initialize the MPC

$$
\pi \leftarrow \varnothing, \qquad \mathcal T \leftarrow \mathcal T_0
$$

- Inputs: the SQP MPC; $\mathcal T_0$, the first target trajectories.
- Outputs: a cleared solver with the first target set.

```cpp
void initializeMpc( ocs2::SqpMpc & mpc, const ocs2::TargetTrajectories & targetTrajectories )
{


    // pseudo-code:
    // mpc.reset()
    // mpc.getSolverPtr()->getReferenceManager().setTargetTrajectories( targetTrajectories )
}
```

The first solve then starts from the initializer alone, since there is no previous solution to warm-start from.

## 4. Update the MPC (one receding-horizon solve)

<a id="updatempc-pseudocode"></a>

[contract:mpc-solve-request](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-solve-request) · [`mpc_system` / `ocs2`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-updatempc) · [`terrain_aware_legged_mpc::updateMpc()`](../src/MpcSolver.cpp#L71) · Exact · live OCS2 boundary.


$$
\pi \leftarrow \operatorname*{arg\,min}_{\mathbf x(\cdot),\,\mathbf u(\cdot)}\int_{t_{\mathrm{obs}}}^{t_{\mathrm{obs}} + T_h}\ell\,dt \quad \text{s.t.}\ \ \mathbf x(t_{\mathrm{obs}}) = \mathbf x_{\mathrm{obs}},\ \dot{\mathbf x} = \mathbf f(\mathbf x, \mathbf u),\ \dots
$$

- Inputs: the SQP MPC; $\mathcal O = (t_{\mathrm{obs}}, \mathbf x_{\mathrm{obs}}, \mathbf u_{\mathrm{last}}, \mathrm{mode})$, the latest observation.
- Outputs: whether a new policy $\pi$ over $[t_{\mathrm{obs}}, t_{\mathrm{obs}} + T_h]$ was solved.

```cpp
bool updateMpc( ocs2::SqpMpc & mpc, const ocs2::SystemObservation & observation )
{


    // pseudo-code:
    // return mpc.run( observation.time, observation.state )
    //     - swaps in the buffered references (modifyReferences) and the mode schedule
    //     - warm-starts from the previous solution, runs one SQP iteration (HPIPM)
    //     - false when no new solution was produced
}
```

Called from the MPC node's 100 Hz timer; the first node is the old plan at $t_{\mathrm{obs}}$, so the observation enters through $\delta\mathbf x_0 = \mathbf x_{\mathrm{obs}} - \mathbf x_0$ in the QP.

## 5. Get the policy to publish

<a id="getmpcpolicy-pseudocode"></a>

[contract:mpc-primal-export](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/04_mpc_mrt_execution.md#contract:mpc-primal-export) · [`mpc_mrt` · proposed after solve and before `publish`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getmpcpolicy) · [`terrain_aware_legged_mpc::getMpcPolicy()`](../src/MpcSolver.cpp#L88) · Exact · live policy output.


$$
\pi = \Big(\big\{(t_k,\ \mathbf x_k^*,\ \mathbf u_k^*)\big\}_{k=0}^{N},\ \mathcal M\Big), \qquad \text{with}\ (\mathcal O,\ \mathcal T)\ \text{and the performance indices}
$$

- Inputs: the SQP MPC after a successful update; $\mathcal O$, the observation of the solve.
- Outputs: the policy, its command data ($\mathcal O$, $\mathcal T$) and its performance indices, ready for `convertMpcPolicyToFlattenedControllerMessage`.

```cpp
MpcPolicy getMpcPolicy( ocs2::SqpMpc & mpc, const ocs2::SystemObservation & observation )
{


    // pseudo-code:
    // mpc.getSolverPtr()->getPrimalSolution( mpc.getSolverPtr()->getFinalTime(), &policy.primalSolution )
    //
    // policy.commandData.mpcInitObservation_    = observation
    // policy.commandData.mpcTargetTrajectories_ = mpc.getSolverPtr()->getReferenceManager().getTargetTrajectories()
    // policy.performanceIndices                 = mpc.getSolverPtr()->getPerformanceIndeces()
}
```

The WBC node evaluates this policy at its own tick by interpolating between nodes; the mode is piecewise constant and never interpolated.

## Sources

- F. Farshidian, E. Jelavic, A. Satapathy, M. Giftthaler, J. Buchli, "Real-Time Motion Planning of Legged Robots: A Model Predictive Control Approach," IEEE-RAS Humanoids, 2017.
- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- G. Frison, M. Diehl, "HPIPM: a high-performance quadratic programming framework for model predictive control," IFAC-PapersOnLine, 53(2), 6563-6569, 2020. doi:10.1016/j.ifacol.2020.12.073
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/03_sqp_and_hpipm.md`, `09_mpc/04_mpc_mrt_execution.md`, `09_mpc/proposed/04_ocs2_sqp_internals.md` and `09_mpc/proposed/05_ocs2_mpc_mrt_internals.md`.

## Notes

- The MPC runs as its own node, not an MPC-MRT thread. A node isolates a stalled solve and makes the policy a topic to echo, record and replay, but serializes it (sub-ms to a few ms of latency and jitter), needs one shared clock (`use_sim_time`) and needs the WBC to reject stale policies; a thread swaps the policy by pointer on one clock but puts the MPC and WBC in one process. Loading both composable nodes into one container with intra-process communication sits between the two.
- The thread option (`buildMpcMrtInterface`, `initializeThreadedMpc`, `updateThreadedMpc`, `updateActivePolicy`, `computePolicySample`) is kept commented out at the end of the header; its controller half runs on the WBC tick, and the WBC is in `terrain_aware_legged_wbc`, so choosing it means moving that half there or running both in one process.
