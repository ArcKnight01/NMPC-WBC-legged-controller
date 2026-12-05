# Go2 WBC pseudocode (qpOASES)

**Status:** Proposed, not fully fleshed out. This is a design draft, not executable code. It follows the WBC component diagram (`docs/diagrams/components/WBC/wbc.svg`) and the running baseline, legubiao's `WeightedWbc` (`ocs2_quadruped_controller/src/wbc/WeightedWbc.cpp`, `WbcBase.cpp`), which is the same code as qiayuanl's legged_control. The qpOASES calls are checked against qpOASES 3.2: the headers in `traversability/build/qpoases_colcon/download/include/qpOASES/` and the user manual in `docs/references/pdfs/qpOASES_user_manual.pdf`.

The line-by-line version with types is [`wbc_pseudo.py`](wbc_pseudo.py).

## 0. What the WBC solves each tick

- Decision vector: $\mathbf z = (\dot{\mathbf v}, \mathbf f, \boldsymbol\tau) \in \mathbb R^{42}$.
  - $\dot{\mathbf v} \in \mathbb R^{18}$: generalized acceleration (6 base, 12 joints).
  - $\mathbf f \in \mathbb R^{12}$: contact forces, 3 per foot, world frame, feet FL, FR, RL, RR.
  - $\boldsymbol\tau \in \mathbb R^{12}$: joint torques.
- Inputs (from `WbcNode`):
  - $\mathbf x^{*} \in \mathbb R^{24}$, $\mathbf u^{*} \in \mathbb R^{24}$ and the planned mode, from the MRT (`mpc_policy`, evaluated at the current time).
  - The measured rigid-body state $\mathbf x_{\mathrm{rbd}} \in \mathbb R^{36}$, from `odom` and `joint_states`.
  - The tick period $\Delta t \in \mathbb R_{>0}$ (1 / `control_rate`).
- Output: $\boldsymbol\tau_{\mathrm{ff}} = \mathbf z^{*}[30{:}42] \in \mathbb R^{12}$ on `ctrl_msgs/torque_output`.

The QP qpOASES expects (manual §1.1, §3.2), with all matrices stored row-major:

$$
\min_{\mathbf z}\ \tfrac12\,\mathbf z^\top\mathbf H\,\mathbf z + \mathbf z^\top\mathbf g \quad\text{s.t.}\quad \mathbf{lbA} \le \mathbf A\,\mathbf z \le \mathbf{ubA},\ \ \mathbf{lb} \le \mathbf z \le \mathbf{ub}
$$

An equality row is a row with $\mathbf{lbA}_k = \mathbf{ubA}_k$.

## 1. Set up once

- Load the shared Go2 model (Pinocchio) and confirm joint order, foot order and frames against the MPC.
- Load configuration: $\mu$, torque limits (23.7 / 23.7 / 35.5 N·m per leg), swing gains $k_p = 350$, $k_d = 37$, task weights (swing 100, base acceleration 1, contact force 0.05), the qpOASES `nWSR` limit and CPU-time limit.
- Choose the qpOASES class. Use `qpOASES::SQProblem` if warm starting is wanted later: `QProblem::hotstart` keeps $\mathbf H$ and $\mathbf A$ fixed, but the WBC's $\mathbf H$ and $\mathbf A$ change every tick because they depend on $\mathbf q$. `SQProblem::hotstart` accepts new $\mathbf H$ and $\mathbf A$. The baseline builds a new `QProblem` each tick (cold start).
- Set options once: `setToMPC()` (fast; turns on regularisation, which the semidefinite $\mathbf H$ needs, and equalities), `printLevel = PL_LOW` or `PL_NONE`.

## 2. Each control tick: evaluate the models

1. Evaluate the measured model at $(\mathbf q, \mathbf v)$ from $\mathbf x_{\mathrm{rbd}}$: mass matrix $\mathbf M \in \mathbb R^{18\times18}$, nonlinear effects $\mathbf b \in \mathbb R^{18}$ (Coriolis and gravity), foot Jacobians $\mathbf J_i \in \mathbb R^{3\times18}$, and $\dot{\mathbf J}_i\mathbf v \in \mathbb R^3$.
2. Evaluate the desired model at $(\mathbf x^{*}, \mathbf u^{*})$: desired foot positions $\mathbf p_i^{*}$ and velocities $\dot{\mathbf p}_i^{*}$, desired contact forces $\mathbf f^{*} = \mathbf u^{*}[0{:}12]$, desired joint velocities $\dot{\mathbf q}_j^{*} = \mathbf u^{*}[12{:}24]$.
3. Read the planned mode into four contact flags $c_i \in \{0, 1\}$. Compare with the measured contacts only as a consistency check; the planned mode sets the active rows.

## 3. Constraints (hard rows)

In order, with $n_{st}$ stance feet:

1. **Floating-base equations of motion** (18 equality rows), with $\mathbf J_c \in \mathbb R^{12\times18}$ all four foot Jacobians stacked and $\mathbf S = [\mathbf 0_{12\times6}\ \mathbf I_{12}]$:

$$
[\mathbf M\ \ {-\mathbf J_c^\top}\ \ {-\mathbf S^\top}]\,\mathbf z = -\mathbf b
$$

2. **Stance feet do not move** ($3 n_{st}$ equality rows):

$$
[\mathbf J_i\ \ \mathbf 0\ \ \mathbf 0]\,\mathbf z = -\dot{\mathbf J}_i\mathbf v
$$

3. **Swing feet carry no force** ($3(4 - n_{st})$ equality rows): $\mathbf f_i = \mathbf 0$.
4. **Friction pyramid** ($5 n_{st}$ inequality rows), with $\tilde\mu = \mu/\sqrt2$ in the target (inner pyramid of the cone) and plain $\mu$ in the baseline, and $\mathbf R_{WC,i} \in SO(3)$ the contact frame (identity on flat ground):

$$
\mathbf D(\tilde\mu)\,\mathbf R_{WC,i}^\top\mathbf f_i \le \mathbf 0
$$

$$
\mathbf D(\tilde\mu) = \begin{bmatrix} 0 & 0 & -1\\ 1 & 0 & -\tilde\mu\\ -1 & 0 & -\tilde\mu\\ 0 & 1 & -\tilde\mu\\ 0 & -1 & -\tilde\mu \end{bmatrix}
$$

5. **Torque limits**: $\boldsymbol\tau_{\min} \le \boldsymbol\tau \le \boldsymbol\tau_{\max}$. Two ways to hand this to qpOASES:
   - Target: as variable bounds `lb`, `ub` (entries 30–41), with $\pm$`qpOASES::INFTY` on entries 0–29. Bounds are cheaper than constraint rows in an active-set method.
   - Baseline: as 24 inequality rows of $\mathbf A$, with `lb` and `ub` passed as `nullptr`.

Row count with torque limits as bounds: 30 equalities + $5 n_{st}$ inequalities, so $n_C = 40$ in trot and $50$ when standing.

## 4. Cost (weighted tasks)

Each task is a least-squares row block $\mathbf A_k\mathbf z \approx \mathbf b_k$ with weight $w_k$:

1. **Swing feet track the optimized MPC foot motion** (3 rows per swing foot):

$$
\mathbf a_i^{\mathrm{cmd}} = k_p(\mathbf p_i^{*} - \mathbf p_i) + k_d(\dot{\mathbf p}_i^{*} - \dot{\mathbf p}_i)
$$

$$
[\mathbf J_i\ \ \mathbf 0\ \ \mathbf 0]\,\mathbf z \approx \mathbf a_i^{\mathrm{cmd}} - \dot{\mathbf J}_i\mathbf v
$$

2. **Base acceleration** (6 rows), from the desired centroidal momentum rate:

$$
\dot{\mathbf v}_b^{*} = \mathbf A_b^{-1}\big[\dot{\mathbf h}_G^{*} - \dot{\mathbf A}_G\mathbf v^{*} - \mathbf A_j\dot{\mathbf v}_j^{*}\big]
$$

$$
[\mathbf I_6\ \ \mathbf 0\ \ \mathbf 0]\,\mathbf z \approx \dot{\mathbf v}_b^{*}
$$

3. **Contact forces follow the MPC** (12 rows): $[\mathbf 0\ \ \mathbf I_{12}\ \ \mathbf 0]\,\mathbf z \approx \mathbf f^{*}$.

Stack and square, with $\epsilon \in \mathbb R_{\ge0}$ an optional small regularization:

$$
\mathbf A_w = \mathrm{stack}_k\ \sqrt{w_k}\,\mathbf A_k
$$

$$
\mathbf H = \mathbf A_w^\top\mathbf A_w + \epsilon\,\mathbf I
$$

$$
\mathbf g = -\mathbf A_w^\top\mathbf b_w
$$

- The baseline multiplies the rows by $w_k$, not $\sqrt{w_k}$, so its effective weight is $w_k^2$.
- $\boldsymbol\tau$ has no cost row, so $\mathbf H$ is only positive semidefinite; the equations of motion fix $\boldsymbol\tau$ given $\dot{\mathbf v}$ and $\mathbf f$. Tell qpOASES (`HST_SEMIDEF`) or let it detect (`HST_UNKNOWN`), and keep regularisation on.

## 5. The qpOASES entry point

The actual call sequence (qpOASES 3.2, `#include <qpOASES.hpp>`), as the target would write it. The baseline is the same except that it ignores the return value and passes the torque limits as rows.

```cpp
// Row-major storage is required: qpOASES reads matrices row-wise (manual, Sec. 3.2).
using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

const qpOASES::int_t nV = 42;                       // decision variables
const qpOASES::int_t nC = A.rows();                 // constraint rows (30 + 5 n_st)

qpOASES::QProblem qp( nV, nC, qpOASES::HST_SEMIDEF );   // QProblem.hpp:78
qpOASES::Options options;
options.setToMPC();                                 // Options.cpp:191: regularisation and equalities on
options.printLevel = qpOASES::PL_NONE;
qp.setOptions( options );

qpOASES::int_t  nWSR    = 20;                       // in: max working-set changes; out: used
qpOASES::real_t cputime = 0.002;                    // in: max seconds; out: used (optional, may pass nullptr)

// QProblem.hpp:174. H and A are shallow-copied: keep them alive and unchanged until the solve returns.
const qpOASES::returnValue status = qp.init( H.data(), g.data(), A.data(),
                                             lb.data(), ub.data(),     // nullptr if no variable bounds
                                             lbA.data(), ubA.data(),
                                             nWSR, &cputime );

// Utils.hpp:319: 0 solved, 1 max nWSR reached, -1 internal error, -2 infeasible, -3 unbounded.
if( qpOASES::getSimpleStatus( status ) != 0 ){
    // Reject: do not publish this z. Hold the last good torques (or a safe fallback) and count the failure.
}

Eigen::VectorXd z( nV );
qp.getPrimalSolution( z.data() );                   // QProblemB.hpp:357
const Eigen::VectorXd tauFF = z.tail( 12 );         // z*[30:42]
```

Warm-started variant (later): build one `qpOASES::SQProblem` in the constructor, call `init(...)` on the first tick and `hotstart( H, g, A, lb, ub, lbA, ubA, nWSR, &cputime )` after that (`SQProblem.hpp:145`). The number of rows $n_C$ must stay fixed for a hot start, so with a changing stance count either pad the friction rows (as the baseline's zero rows do) or fall back to `init` when the mode changes.

## First checks before implementing

- Standing still with four stance feet: $\mathbf f$ sums to $m\mathbf g$ (about 148 N upward for the Go2), and $\boldsymbol\tau$ matches the static gravity torques.
- Row-major: build a tiny 2-variable QP with one asymmetric constraint row and confirm qpOASES returns the hand-solved answer (a column-major `Eigen::MatrixXd` silently gives the transposed problem).
- Count rows each tick and check `nC` against $30 + 5 n_{st}$.
- Log `nWSR`, `cputime` and the simple status; a failed solve must never reach `execution_interface`.
