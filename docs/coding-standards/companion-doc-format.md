# Companion Documentation Format

Standard for connecting diagrams, mathematical derivations, pseudocode, software interfaces and verification in the documentation accompanying an implementation.

## Purpose and Scope

Companion documentation is the connected set of component documents, equation references, directory-level `design.md` files and source contracts that explain a mathematical implementation. It should let a maintainer trace a computation from its purpose to its exact source and change it deliberately.

Use [design-doc-format.md](design-doc-format.md) for directory structure, symbol inventories, qualified function references and their precise section format. Use this guide for the development progression, cross-document relationships and reasoning behind them. Keep the established [code format](code_format.md), [diagram format](diagram-format.md) and [engineering workflow](engineering-workflow.md) as the authoritative references for their respective subjects.

Prefer concise prose, equations, diagrams, pseudocode and compact lists. Reserve tables for comparisons or exact mappings that benefit from rows and columns. Omit sections that do not apply, and link to canonical information rather than creating another inventory of the same facts.

## Component Document Structure

For a component or algorithm walkthrough, use the following order where applicable:

1. State the purpose, responsibility and scope; distinguish implemented behaviour from a proposed design.
2. Show the relevant diagram and identify the input and output contracts.
3. Present the equations in dependency order, including assumptions and symbol-to-source correspondence.
4. Give `Mathematical Pseudocode` and, where needed, a separate `Algorithmic Pseudocode` section.
5. Link the exact qualified functions, types and external-library entry points. During design, identify proposed stubs explicitly.
6. Explain verification evidence and limitations.
7. Record consequential design rationale and references beside the decisions they explain.

This is a reading order, not a requirement to duplicate all these sections in every file. Local `design.md` files retain the expanded-function order in the design-document standard: declaration, parameters, returns, exceptions, mathematical formulation and applicable pseudocode, followed by relevant contracts, diagrams and references. Package-level documents carry the longer derivations and system-wide explanation.

## Per-Source-File Companion

A per-source-file companion is the Markdown file that accompanies one source file (`ReferenceManager.md` for `ReferenceManager.hpp`). It walks through the file's functions one block at a time, each pairing the equation with the function stub that computes it.

### Layout

1. `# <FileName>`, the name of the source file without its extension.
2. A relative link to the source file (`.hpp`, `.cpp` or `.py`) the document accompanies. If the source file is still a proposed stub, say so in one line under the link.
3. Optionally, the diagram of the component or subcomponent the file implements.
4. One block per function, in the order the functions are declared.
5. `## Sources` at the bottom.
6. `## Notes` below the sources, kept minimal.

Nothing else: no status lines beyond the one above, input and output summaries, change history, file trees or other metadata.

### Blocks

Each block documents one function, and so one equation, in this order:

1. **Objective.** A `##` heading, numbered, naming what the block computes in a short imperative phrase (`## 5. Rotate the commanded velocity into odom`).
2. **Equation.** The equation in a `$$` display block, in the notation of the equation reference. When the code computes a discrete version of a continuous equation (a forward Euler step, a finite difference, a sum for an integral), show the analytical equation first, labelled **Analytical (continuous).**, with its closed form if one exists, then the computed one, labelled **Discrete (as computed, ...).** with the method named.
3. **Variables.** Two bullets, `Inputs:` and `Outputs:`, naming each symbol with its meaning, shape and units, separated by semicolons.
4. **Stub.** A `cpp` (or `python`) code block holding the function signature, exactly as declared, and a body with only the pseudocode, laid out as in [`code_format.md`](code_format.md): two empty lines after the opening brace, then `// pseudo-code:`, then the pseudocode.
5. **Detail.** One sentence of additional detail: a convention, an assumption, an alternative or a link to another block.

A file that only assembles a third-party library (for example the OCS2 optimal control problem) may give the library calls themselves as the pseudocode, and name the library classes in Inputs and Outputs; elsewhere the pseudocode stays mathematical. The mathematical problem the library solves is still documented separately, as in [Separate Formulation from Third-Party Execution](#separate-formulation-from-third-party-execution).

### Example

````markdown
## 8. Set the terrain-relative base height

$$
z_b^{\mathrm{ref}} = h_{\mathrm{support}} + z_{\mathrm{nom}}
$$

- Inputs: $h_{\mathrm{support}}$ (m), terrain height under the support feet; $z_{\mathrm{nom}}$ (m), nominal standing height.
- Outputs: $z_b^{\mathrm{ref}}$ (m), the desired base height in odom.

```cpp
double computeBaseReferenceHeight( double terrainHeight, double nominalBaseClearance )
{


    // pseudo-code:
    // z_ref = h_support + z_nom
}
```

$h_{\mathrm{support}} = 0$ for the flat-ground baseline.
````

### Conventions

- No tables. Use bullets where a list is clearer than a sentence, and sparingly.
- Keep the stub's signature and pseudocode identical to the source file; update the companion whenever the source changes.
- Sources are full citations, one bullet each, including the equation reference files the equations were taken from.
- Notes hold only open questions or constraints the blocks cannot state.

## Engineering Workflow and Rationale

Companion documentation should let a reader understand and modify an algorithm without asking an agent to reconstruct its intent from source. The diagram, mathematical formulation, pseudocode, function contract, implementation and verification describe the same computation at different levels. Preserve its meaning as it moves between these representations.

Use the [engineering workflow](engineering-workflow.md) for the broader methodology and diagram examples, the [diagram format](diagram-format.md) for visual conventions, and the [code format](code_format.md) for source layout and naming. This section explains how those conventions inform companion documentation; it does not replace them.

### Distinguish Design from Implemented Behaviour

For existing software, the declaration and implementation determine what the companion document describes. Retain actual conditions, limitations, failure behaviour and numerical operations even when the ideal mathematical algorithm differs. Identify the discrepancy and its consequence.

For a requested new design, label equations, interfaces, stubs and pseudocode as proposed until implemented and verified. A function stub is a proposed boundary, not evidence that the function exists or runs. Keep planned work distinguishable from the implemented symbol inventory. Do not put unchecked design claims into an existing function's contract.

**Rationale:** Documentation serves both design and inspection. Explicit status prevents an intended algorithm, an illustrative example or a future interface from being mistaken for current behaviour.

### Preserve the Representations of One Algorithm

Use the following progression when developing a mathematical component:

1. **Diagram the computation.** Identify its inputs, outputs, intermediate quantities, dependencies and place in the larger system. Include the causal sequence and relevant feedback.
2. **Write the equations in evaluation order.** Define the mathematical operation before choosing its software implementation. Record the assumptions and the meaning of every quantity.
3. **Write direct mathematical pseudocode.** Make each assignment recognisable in the equations. Describe nontrivial orchestration separately as algorithmic pseudocode.
4. **Prepare function stubs.** Place the pseudocode in the candidate function bodies and specify typed inputs and outputs. Keep unresolved choices as explicit TODOs.
5. **Review the contracts and boundaries.** Confirm names, responsibilities, state ownership and the mathematical interpretation before filling in the bodies. Reuse decisions already established by the owner; routine documentation and mechanical edits do not require repeating that review.
6. **Implement the mathematics directly.** Preserve the reviewed variables, operations and evaluation order. Follow the existing distinction between a mathematical building block and a function that composes several blocks.
7. **Complete source documentation and navigation.** Keep the declaration contract, local `design.md`, equation reference and diagram links consistent. A concise provisional contract should already accompany the stub; refine it against the actual implementation.
8. **Verify the reference behaviour.** Compare a hand-checkable example with the implementation, then make separately requested numerical, robustness or performance changes against that reference.

**Rationale:** Each stage resolves a different question. The diagram establishes dependencies; equations establish the transformation; pseudocode establishes execution order; a contract establishes the software boundary; implementation executes it; verification checks the correspondence. Separating those decisions makes an error easier to locate and keeps architectural decisions under the owner's control.

This progression does not authorize replacing existing code or creating additional helpers. Apply the current task's scope and preserve existing identifiers and comments.

### Diagrams Specify Dependencies and Contracts

A diagram should show values that a downstream operation actually consumes. Start with the detailed dependency graph, group related operations into components, and collapse them into higher-level views while preserving their external inputs and outputs. Grouping hides internal detail; it must not introduce a new dependency or erase an externally relevant one.

Give the primary computational sequence visual prominence. Keep supporting data, shared models and feedback beside it. Separate startup configuration and library dependencies from runtime message flow unless a configuration-derived value actually crosses the boundary being explained. A linked library or a shared robot model does not, by itself, imply a ROS topic or separate process.

When a data contract requires clarification, identify its human-readable meaning, verified software type, mathematical symbol and domain. Also state relevant dimensions, units, frame, component order and timestamp meaning in the shared data reference. A matrix type alone does not establish a rotation invariant; a vector length alone does not identify a frame or distinguish measured, desired and optimised values. Link to the authoritative definition rather than maintaining several independent dictionaries.

**Rationale:** Readers should be able to descend through the diagram hierarchy without learning a different system at each level. Explicit contracts expose integration errors that type checking cannot detect, such as combining quantities expressed in different frames.

Use existing diagram rules for labels, boxes and routing. Record proposed notation or layout refinements as proposals until adopted; do not silently change a visual convention while documenting an algorithm.

### Equations Establish Meaning Before Code Structure

For each substantive operation, document:

- The required inputs, returned outputs and named intermediate quantities.
- Mathematical domains, shapes, physical units, coordinate frames and component ordering.
- Assumptions and conditions under which the expression is valid.
- Evaluation order and, for recursive algorithms, the distinction between the old state and the updated state.
- The exact source identifiers corresponding to mathematical symbols.
- The source of the formulation and any deliberate departures from it.

Follow the [equation-layout rules](design-doc-format.md#equation-layout) in the design-document standard: introduce each logically distinct expression, give it its own display block, and explain its role. Develop an extended derivation from first principles in the equation reference or package `docs/`; retain the actual implemented expression and its assumptions in the function reference.

**Rationale:** An equation is incomplete as an implementation contract when the reader must infer whether a vector is a position, a velocity or a force, or whether its entries are in the world or body frame. Named intermediates and dependency order make the translation into code inspectable.

### Pseudocode Is the Bridge to Implementation

Keep the existing `Mathematical Pseudocode` and `Algorithmic Pseudocode` sections distinct. Mathematical pseudocode shows the calculation; algorithmic pseudocode shows scheduling, branching, search, iteration, state transitions and orchestration where relevant. Their variables and operations must agree.

During design, a mathematical sketch may combine short `//` explanations, explicit expressions and TODOs. For example, let measured and desired planar velocities $v, v_d \in \mathbb R^2$ be expressed in the same frame, in metres per second.

**Velocity error**

$$
e_v = v - v_d
$$

Here $v$ corresponds to `measuredVelocity`, $v_d$ to `desiredVelocity`, and $e_v$ to `velocityError`. The direct sketch is:

```text
// Proposed sketch: planar velocity error
// Inputs: measuredVelocity, desiredVelocity in the same frame, m/s
// Mathematical symbol: e_v
velocityError = measuredVelocity - desiredVelocity

// TODO: Confirm the frame and exact typed interface before implementation.
// TODO: Map this operation to its equation reference and diagram block.
```

TODOs identify unresolved work; they are not executable operations or fulfilled requirements. Replace or resolve them when the work is complete. In source stubs, use `//` comments for C++ and `#` comments for Python, with the spacing required by the code format. Do not make an unfinished numerical stub appear functional by returning an arbitrary zero, identity matrix or success result.

**Rationale:** A short mathematical sketch lets the owner inspect the intended calculation before implementation details obscure it. Comments explain purpose, expressions state the operation, and TODOs expose what remains undecided.

### Function Boundaries Follow Mathematical Responsibilities

A mathematical building block implements one coherent calculation. Keep a single formula together rather than fragmenting individual arithmetic operators. When an algorithm has several distinct calculations, document the reviewed building blocks and the higher-level function that composes them, with named intermediate results. Do not introduce additional helpers solely to make the documentation look modular.

Use a class when an entity owns persistent state, resources or an invariant. Keep stateless mathematics independently testable as functions. Document which methods merely compute and return values and which mutate stored state. A diagram box does not automatically require a class, a ROS node or a separate package.

Keep the ROS boundary thin: convert incoming messages to core representations, call the mathematical component, convert its result and publish where appropriate. Document representation conversion separately from the underlying formula. Use the actual naming prefixes and language conventions, and preserve the owner's existing variable names.

**Rationale:** Mathematical boundaries explain what is calculated; object boundaries explain who owns the state; ROS boundaries explain communication. Giving each boundary a clear responsibility preserves mathematical readability and allows the same core computation to be exercised in isolated tests, bag replay, simulation and hardware integration.

### Separate Formulation from Third-Party Execution

For a library-backed operation, document the mathematical problem and the actual integration boundary separately:

- The problem supplied by this project: objective, dynamics, constraints or other relevant mathematical definitions.
- The verified dependency revision or version and exact package, type and callable used.
- The arguments constructed locally, including dimensions, units, frames and ownership where relevant.
- The returned result, status and relevant failure behaviour.
- The conversions between project data and library representations.

For example, distinguish formulating an optimal control problem from invoking OCS2, and distinguish the returned policy from evaluating that policy at the current control tick. Record actual entry points from the pinned implementation; mark an unverified interface explicitly rather than inventing an API call.

**Rationale:** Understanding the mathematical method does not require reimplementing a solver. The reader needs to see both the problem the project defines and the call that executes it. This also makes dependency upgrades and interface changes easier to assess.

### Preserve a Direct Reference Before Refinement

First establish an implementation that visibly matches the approved mathematical pseudocode. Record numerical concerns and possible alternatives without silently substituting a different formulation, adding checks, changing variable names or introducing abstractions. Existing behaviour and constraints remain part of the reference.

The mathematical model's feasibility constraints, contact conditions and cost terms belong in the initial formulation. They are not optional robustness additions. A later numerical pass may change how an expression is evaluated; clipping, damping, regularisation, fallback commands or changed constraints may also change the algorithm and must be identified as such.

When an authorised refinement is made, explain what changed, why it was needed, whether it is mathematically equivalent under the stated assumptions, and what evidence supports that claim. Preserve a reference calculation or established expected results sufficient to compare the behaviours; do not require a duplicate production implementation.

**Rationale:** Changing the mathematical model, the numerical method and the software structure simultaneously makes discrepancies difficult to diagnose. A direct reference gives later improvements an intelligible baseline. It does not establish numerical robustness or readiness for hardware by itself.

### Bidirectional Traceability and Navigation

![Traceability between diagrams, equations, algorithms, source and verification](engineering-workflow-figures/18-traceability.svg)

Give a substantive algorithm or data contract a stable identifier where the project maintains such references. Keep that identity when a display label or software symbol changes. Link the diagram block, equation entry, pseudocode, exact qualified implementation and relevant verification evidence. A shared algorithm reference may explain common mathematics, but distinct implementations still require their own expanded function references.

Keep detailed theory in its canonical location. The local `design.md` should retain enough implemented mathematics and pseudocode to explain the function and link directly to that theory. Doxygen and Python docstrings should expose the contract through editor hover and navigation, with a resolvable reference to the relevant equation or algorithm where useful. Do not copy an entire derivation into each layer or place formatting-guide section numbers in source comments.

Use the same stable equation, algorithm, or contract ID in the companion and immediately above the source pseudocode. A section number (for example, `§1.1`) and an equation number (for example, `Eq. (1.1.2)`) are display locators, not identities; do not confuse them or hard-code placeholders. In LaTeX, assign semantic `\label{}` keys and use `\eqref{}` for equations and `\ref{}` for sections or algorithms. Link the canonical [diagram description index](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/blob/main/Diagram%20Description.md#equation-and-function-index) for the reverse map. Distinguish exact, related-only, missing, and not-applicable references; for an alternative, point at its own equation or contract. Apply to new and touched blocks rather than duplicating derivations or blanket-renumbering old content.

When a formula changes, follow the links to its pseudocode, functions, consumers and tests. When a function is renamed, update its declaration links and diagram label while preserving the algorithm's identity. When implementation differs from the reference, document the difference rather than rewriting the reference to conceal it.

**Rationale:** Traceability reduces dependence on memory or repeated agent analysis. A maintainer can start with a system-level question and reach the exact calculation, or start with a source line and recover its mathematical purpose.

#### Required links for new or changed pseudocode blocks

Each block links upstream to the exact equation, algorithm, or contract ID and the diagram view/process ID; downstream it links to the source file and qualified function. The equation entry or canonical diagram-description record must link back to this exact Markdown anchor. Source comments cite the same stable ID and this block's file/anchor. Verify the chain in both directions for the chosen variant. For selected but inactive paths, identify the real or disabled caller and mark its status; a declaration alone is not stub wiring.

### Verification Should Check the Mathematical Claim

For a new or changed substantive mathematical implementation, record a small deterministic example with stated inputs, an independently obtained expected result and an appropriate numerical tolerance. Include relevant units and frames. Extend verification when a domain condition or invariance is central to the algorithm, or when a numerical refinement changes its behaviour.

For the illustrative velocity-error sketch above, measured velocity `[0.8, -0.1]` m/s and desired velocity `[0.6, 0.05]` m/s in the same frame give expected `velocityError = [0.2, -0.15]` m/s. This verifies the subtraction direction as well as the magnitudes. It does not prove the correctness of a complete controller.

**Rationale:** A test that simply repeats the implementation can reproduce the same mistake. An independent hand calculation or mathematical property provides evidence that the implementation matches the intended operation.

For a documentation-only change, verify the documentation against source, check links, equation formatting and pseudocode consistency, and inspect the rendered result where available. Do not add algorithm tests or claim simulation or hardware validation merely because a format guide changed.


## References

- [Engineering workflow](engineering-workflow.md): hierarchy, data contracts, mathematical development and modular implementation, with explanatory figures.
- [Design documentation format](design-doc-format.md): exact symbol inventories and expanded function references.
- [Code format](code_format.md): function types, naming, source contracts, comment layout and the ROS boundary.
- [Diagram format](diagram-format.md): visual conventions and runtime dependency representation.
- [Go2 engineering workflow and robot model notes](https://docs.google.com/document/d/1njRMMm2w9W-vl6Kh52uPZxEfaDeSGUiUCdhk7lglwL0/edit): source decisions and rationale for the workflow.
