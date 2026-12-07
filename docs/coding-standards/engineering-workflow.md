# Engineering Workflow: From Diagrams to Mathematics and Modular Code

**Working design methodology — December 2026.** This document complements the [diagram format](diagram-format.md), [code format](code_format.md), [design documentation format](design-doc-format.md), and [README format](readme-format.md). It describes the rationale and proposed refinements discussed for the Go2 engineering workflow. It is not a claim that the proposed generator or robot model has been implemented, nor does it silently supersede existing formatting requirements.

Prefer concise prose, explanatory diagrams, equations, pseudocode and compact lists over tables. Use a table only when genuine row-and-column comparison, a structured matrix, or a dense reference inventory makes it more readable. Do not turn each definition, parameter, function, or design decision into a table.

## 1. Engineering methodology

Architecture, mathematics, algorithms, software design, implementation, and verification are different representations of the same system. Each level adds detail without silently changing the preceding semantics. A human should be able to start at a high-level diagram and descend to the exact equation and implementation, and navigate in reverse.

![Engineering methodology](engineering-workflow-figures/01-engineering-methodology.svg)

- Architecture: what information goes where?
- Mathematics: how is it transformed?
- Algorithm: in what order?
- Software design: what owns state, invariants, and responsibilities?
- Implementation: how is the approved algorithm executed?
- Verification: does the implementation preserve mathematical behavior?

Use coding agents for mechanical work, not as independent authorities over mathematics or architecture.

## 2. Hierarchical diagram decomposition

Represent the complete system as a directed graph $G=(\mathcal V,\mathcal E)$, with operations and data as vertices and dependencies as edges. Start with the complete low-level graph, group related operations into subsystems, and progressively collapse these groups. Approximately six main groups is a starting heuristic, not a limit. Each collapsed group preserves the externally observable inputs and outputs of its constituent operations. A higher-level view should not invent dependencies or change the system.

![Four levels of architecture](engineering-workflow-figures/02-diagram-hierarchy.svg)

Distinguish system, high-level, component, subcomponent and algorithm views where relevant. Group related functions into meaningful operations rather than splitting every arithmetic expression into a box. The illustrated MPC decomposition is conceptual; it is not an audit of the current code.

## 3. Computational spines

A spine is the predominant causal or computational sequence through a diagram. Place supporting inputs, models, shared dependencies and feedback beside that sequence, rather than giving every dependency equal visual prominence. Preserve actual dependencies in the detailed views.

![EKF without and with a primary computational spine](engineering-workflow-figures/03-computational-spine.svg)

Candidate spines:

- System: sensing → perception → planning → control → actuation, with explicit feedback and estimation branches.
- Perception: measurement → elevation mapping → traversability.
- Planning: traversability map → path planning → path following.
- Locomotion: reference → MPC → WBC → actuation.
- State estimation: predict → update → state estimate.
- MPC: formulate optimal control problem → solve → extract solution.
- WBC: formulate optimization → solve quadratic program → extract commands.

For an extended Kalman filter, retain full state and covariance bookkeeping, motion and measurement models, Jacobians, initialization, and measurement details in the lower-level views and equation references. The simplified spine is not a full EKF. Distinguish the live estimator from the experimental contact-aided EKF.

## 4. Geometrical organization

Align the vertical midpoints of serial process and compact data boxes so connectors can remain straight even when box heights differ. Maintain equivalent dimensions for equivalent process types; do not force every box to the same size.

![Top edge versus midpoint alignment](engineering-workflow-figures/04-centerline-alignment.svg)

For serial nodes $i,j$ with upper boundaries $y_i,y_j$ and heights $h_i,h_j$, a possible alignment penalty is

$$
E_{ij}=\left|\left(y_i+\frac{h_i}{2}\right)-\left(y_j+\frac{h_j}{2}\right)\right|.
$$

Parallel stages can share a row or column when helpful.

![Parallel operations with a shared input and combined result](engineering-workflow-figures/05-parallel-operations.svg)

Keep independent entry points to the left, primary flow rightward and then downward, and reserve routing corridors for row transitions, feedback and shared dependencies. Treat alignment and uniformity as soft objectives. Preserve existing right-angle connector, junction, line-jump, color and data-box rules in the diagram format.

## 5. Graph-driven diagram generation

The current generator was described in the call notes as consuming authored nodes, edges, groups, placement and routing hints, then sizing boxes, trimming gaps, assigning ports and routing orthogonal connectors using A*. Its connector cost is not a global placement optimizer.

The desired generator consumes a small, human-editable semantic graph with optional type, group, spine, pin and corridor hints, infers candidate placements, routes connectors, validates each result, and selects a readable valid layout. No language model should be required during the build.

![Graph-driven layout optimization](engineering-workflow-figures/06-layout-optimization.svg)

Let $\mathcal L=\{(x_i,y_i,w_i,h_i)\}_{i=1}^N$ denote a candidate placement. Optimize only valid layouts $\mathcal F$:

$$
\begin{aligned}
\mathcal L^*&=\arg\min_{\mathcal L\in\mathcal F}J(\mathcal L),\\
J(\mathcal L)&=w_cN_{\mathrm{crossings}}+w_bN_{\mathrm{bends}}+w_aE_{\mathrm{alignment}}\\
&\quad+w_sE_{\mathrm{size}}+w_lL_{\mathrm{edges}}+w_pA_{\mathrm{diagram}}.
\end{aligned}
$$

Semantics, hierarchy, valid ports, non-overlap and connector validity are hard constraints. Prefer lexicographic priorities initially: preserve reading order and legibility, then reduce crossings, bends, misalignment, inconsistent size and edge length, then compactness. Normalize objectives if later using weighted sums.

![Static snapshot of the illustrative layout cost comparison](engineering-workflow-figures/07-layout-cost-example.svg)

Illustrative metrics (crossings, bends, misalignment, area): straight spine $(0,2,0,8)$; compact $(1,4,3,2)$; balanced $(0,3,1,4)$. With weights $(10,5,3,1)$, their scores are 18, 41 and 22. These are hypothetical, not repository measurements. Start with serial, branching and row-wrap fixtures before applying optimization to the full system.

## 6. Data boxes as mathematical and software contracts

**Proposed refinement pending review:** retain the white rectangle with thick black outline and bold human-readable data name. Under the name include the verified software type, then a MathJax-rendered mathematical symbol and membership where useful. This is a proposal to extend the existing rule against standalone aliases: never show a bare alias without its meaning.

![Three-part data box examples](engineering-workflow-figures/08-data-box-convention.svg)

The examples use plausible Eigen representations; verify actual types and shapes against the implementation before treating them as interface contracts. Distinguish an entire ROS message from a matrix stored in one of its fields. For example a pose error covariance may be extracted into a $6\times6$ matrix, but a message containing that covariance is not itself a matrix.

A software type does not guarantee a mathematical invariant. A real $3\times3$ matrix has nine entries; a valid rotation additionally satisfies

$$
SO(3)=\{R\in\mathbb R^{3\times3}:R^\top R=I,\ \det R=1\}.
$$

![Mathematical membership in SO(3)](engineering-workflow-figures/09-mathematical-membership.svg)

Likewise, covariance belongs to the symmetric positive semidefinite cone $\mathbb S_+^n$. Use mathematical notation consistently across diagrams and equations, taking [Modern Robotics](https://modernrobotics.northwestern.edu/) as a starting point.

For example, Modern Robotics uses angular-first twist coordinates,

$$
\mathcal V_b=\begin{bmatrix}\omega_b\\v_b\end{bmatrix}\in\mathbb R^6,
$$

while ROS Twist provides named linear and angular fields. Do not assume that message fields, Pinocchio coordinates and internal vectors have identical ordering, frames or reference points.

![Twist representation and explicit coordinate conversion](engineering-workflow-figures/10-twist-conventions.svg)

## 7. Shared data dictionary

Use a single authoritative contract for data, with a stable ID, semantic meaning, mathematical symbol and domain, verified software representation, dimensions, units, reference frame, component order, producing interface and consuming interfaces. Link to the existing diagram data dictionary where possible; do not create duplicative configuration files merely to store static facts.

![Data dictionary linking diagrams, equations and code](engineering-workflow-figures/11-data-dictionary.svg)

Example (illustrative, not verified against the repository): DATA-KIN-001 is Body Twist, $\mathcal V_b\in\mathbb R^6$, with angular-first internal order, body frame, rad/s and m/s, a geometry_msgs/msg/Twist boundary representation, and state estimation and locomotion control as candidate producer and consumer. Record conversions at boundaries explicitly.

## 8. From equations to modular code

The sequence is:

1. Draw the computational diagram.
2. Derive and write equations in execution order, defining all symbols, spaces, frames and assumptions.
3. Write direct pseudocode that mirrors the derivation.
4. Generate empty function stubs with the pseudocode and candidate typed interfaces.
5. Review the math, names, boundaries and ownership before implementation.
6. Implement the approved mathematics directly, following the current modular function format.
7. Add the applicable documentation and navigation links.
8. Verify a hand-checkable example, then make separate, approved numerical robustness and performance improvements with regression tests.

**Agent passes (owner, 2026-12-06).** A coding agent carries a change through to code without stopping for approval between passes, but always in this order, each a separate pass, with [code_format.md](code_format.md) and [companion-doc-format.md](companion-doc-format.md) read first:

1. **Equations:** the companion-doc block (objective, equation, symbols with units and frames, assumptions).
2. **Pseudocode:** the stub under the equation and the matching empty code stub, written as a direct reading of the equation.
3. **Check pseudocode against equations:** every term, case and symbol of the equation appears in the pseudocode and nothing extra; fix before continuing.
4. **Code:** the implementation under the pseudocode, wiring included.
5. **Check code against pseudocode:** line by line, the code does what the pseudocode says and no more (no extra helpers, branches or tuning); fix before reporting.

The agent reports which passes ran and what each check found. Open questions in the math still go to the owner (section 13); the agent picks the most conservative option meanwhile and says so.

### Example: simplified Raibert-style foothold displacement

![Foothold displacement computational graph](engineering-workflow-figures/12-foothold-algorithm.svg)

For measured and desired planar velocities $v,v_d\in\mathbb R^2$ in a common frame, stance duration $T>0$ in seconds, and velocity gain $K_v\in\mathbb R^{2\times2}$ with units of seconds:

$$
\begin{aligned}
e_v&=v-v_d, \tag{1}\\
\Delta p_{\mathrm{correction}}&=K_ve_v, \tag{2}\\
\Delta p_{\mathrm{nominal}}&=\frac{T}{2}v, \tag{3}\\
\Delta p_f&=\Delta p_{\mathrm{nominal}}+\Delta p_{\mathrm{correction}}. \tag{4}
\end{aligned}
$$

This is a relative displacement, not a complete terrain-aware foothold planner. It does not establish the robot's absolute nominal foot position, workspace, contact feasibility or terrain adaptation.

~~~text
velocity_error = measured_velocity - desired_velocity
velocity_correction = velocity_gain × velocity_error
nominal_displacement = stance_duration / 2 × measured_velocity
foothold_displacement = nominal_displacement + velocity_correction
Return foothold_displacement
~~~

An illustrative C++ stub (use the actual repository's C++ naming and documentation rules when creating a real function):

~~~cpp
Eigen::Vector2d computeFootholdDisplacement(
    const Eigen::Vector2d& measuredVelocity,
    const Eigen::Vector2d& desiredVelocity,
    double stanceDuration,
    const Eigen::Matrix2d& velocityGain)
{
    // TODO: Equations (1)–(4), in execution order.
    throw std::logic_error("Not implemented");
}
~~~

Direct mathematical reference, before choosing the final function boundaries:

~~~cpp
const Eigen::Vector2d velocityError =
    measuredVelocity - desiredVelocity;
const Eigen::Vector2d velocityCorrection =
    velocityGain * velocityError;
const Eigen::Vector2d nominalDisplacement =
    (stanceDuration / 2.0) * measuredVelocity;
const Eigen::Vector2d footholdDisplacement =
    nominalDisplacement + velocityCorrection;
~~~

The existing code format requires a mathematical building block to implement one calculation, and higher-level functions to compose those blocks. Thus the reviewed production decomposition may use computeVelocityError, computeVelocityCorrection, computeNominalDisplacement and an appropriate composing function, rather than putting four unrelated calculations into one building block. Do not invent additional helpers or rename existing variables without review. The snippets are explanatory, not drop-in production code.

![Static hand-verifiable foothold calculation](engineering-workflow-figures/13-foothold-test.svg)

For a scalar test, $v=0.8$ m/s, $v_d=0.6$ m/s, $T=0.3$ s, $K_v=0.1$ s. The nominal displacement is 0.120 m, the correction is 0.020 m and the sum is 0.140 m. Include analogous hand-checkable tests for actual algorithms.

### Third-party libraries

Separate mathematical formulation from the library entry point. For an OCS2 block, document the optimal control problem and assumptions, then the actual package/version, callable, arguments assembled locally, result and conversions. Understanding solver mathematics does not require reimplementing the solver. Do not guess entry points or versions.

## 9. Object-oriented decomposition and function naming

A class supplies context for its methods and owns persistent state, resources or invariants. Pure mathematical functions should be independently testable. Use composition and constructor injection where applicable. Do not create a class merely because an operation has a diagram box.

![Illustrative ElevationMap class](engineering-workflow-figures/14-object-oriented-design.svg)

![Choosing between a class and a function](engineering-workflow-figures/15-class-or-function.svg)

Names express intent: compute calculates; get extracts without calculation; convert changes representation without altering information; set assigns; update advances state; solve executes a solver; build constructs by composition. Distinguish calculation from mutation and document side effects. Class context avoids redundant names (e.g. elevationMap.update rather than updateElevationMap). Follow the current code format, including Python snake_case and C++ lower camelCase. The current devel standard already specifies is/has/can/should predicates, despite the call notes describing the naming decision as open; apply that existing standard unless the owner decides to revise it. Flag naming gaps rather than inventing prefixes.

## 10. Runtime data versus robot model dependencies

A mathematical or library dependency need not be a ROS topic. Use runtime data-flow edges only when the consumer receives the value. Show startup configuration and library dependencies in separate views or clearly distinguish them; the proposed legend below does not replace the existing rule that runtime connectors, including feedback, are solid.

![Comparison of a runtime model server with a shared C++ library](engineering-workflow-figures/16-shared-robot-model.svg)

![Proposed distinctions between dependency types](engineering-workflow-figures/17-dependency-legend.svg)

Proposed next step: a small shared C++ library package, provisionally legged_robot_model, linked by MPC and WBC. Load the same Go2 URDF and validate joint order and foot frames. In one process an immutable Pinocchio Model can be shared; across processes each consumer constructs its own model from the same description. Give concurrent computations independent mutable Pinocchio Data workspaces.

For full-order dynamics, $M(q)\in\mathbb R^{n_v\times n_v}$. WBC may evaluate $M(\hat q)$, bias terms $h(\hat q,\hat v)$, and contact Jacobians $J_c(\hat q)$ at the measured state; full-order MPC may evaluate its model at each predicted state $q_k$. A reduced-order MPC need not compute the full mass matrix at every step. The same model does not imply the same numerical evaluation.

Publish measurements, estimated states, references and commands crossing process boundaries. Supplying robot_description at startup is fine. Do not stream Pinocchio Model objects or Jacobians as prerequisites for local calculations. Keep static YAML and tuning out of the main runtime view unless a configuration-derived value genuinely crosses a relevant execution boundary.

First implementation slice: load URDF; verify joint order and foot frames; compute foot forward kinematics and Jacobians; compare positions against the existing estimator at identical joint angles; check a pose by hand and validate a Jacobian via a small configuration perturbation in the same frame. Keep the existing Python estimator unchanged initially. Review the G1 Pinocchio interface as a reference before finalizing the boundary; it has not been independently inspected for this guide.

## 11. Traceability

Use stable algorithm IDs across diagram blocks, equation references, pseudocode, typed declarations, implementation and tests. Keep exact symbol references and links in source docstrings and local design.md files. A name or file move should not sever the mathematical identity of the algorithm.

![Stable algorithm identity across engineering representations](engineering-workflow-figures/18-traceability.svg)

Example documentation excerpt (illustrative):

~~~cpp
/**
 * @brief Compute the foot position.
 *
 * Algorithm: ALG-KIN-001
 * Equation: p_f = f(q)
 * @param configuration Robot configuration.
 * @return Foot position in the specified frame.
 */
~~~

## 12. Intellectual foundation

The approach draws on Claude Shannon's functional communication diagrams (clear transformations and interfaces), Luis Pérez-Breva's decomposition into parts at multiple scales, Seth Hutchinson's robotics abstractions, and Lynch and Park's Modern Robotics notation. The specific conventions and development workflow are the project's synthesis, not prescriptions attributed to those authors.

## 13. Human and coding-agent responsibilities

The human establishes and approves architecture, mathematics, algorithm changes, naming, boundaries and correctness criteria. Agents assist with derivation and visualizations, generate stubs, translate approved equations into direct code, organize files, generate tests, profile, and maintain references. Agents must not silently alter approved mathematics, introduce extra abstractions, or rename the owner's variables. Separate substantive algorithm changes from mechanical refactors. Robustness and optimization passes follow an approved reference implementation and are tested separately.

## 14. Consolidated specification and open decisions

![Five linked engineering specifications](engineering-workflow-figures/19-five-specifications.svg)

Architecture defines graph, hierarchy and spines; the data specification defines contracts; the mathematical specification defines equations and assumptions; the algorithm specification defines execution order and pseudocode; the implementation specification defines types, functions, code and verification. Link these with stable IDs rather than unnecessarily duplicating content across files.

Open decisions: minimal graph syntax and initial layout fixtures; which views should display mathematical membership and how to link the existing data dictionary; any proposed revision to method-prefix rules; and the shared robot-model interface after reviewing both the G1 reference and Go2 estimator.

All figures are illustrative static SVG reconstructions of the explanatory visuals. The original interactive cost and foothold demonstrations are represented by reproducible default-value snapshots and the corresponding equations. Formal project architecture diagrams remain subject to the native Draw.io and SVG export requirements of the diagram format.
