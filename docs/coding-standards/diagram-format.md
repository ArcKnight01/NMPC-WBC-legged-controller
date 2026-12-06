# **Draw.io Diagram Creation Guidelines**

## **1\. Data Flow and Layout**

* The primary direction of data flow should be from left to right, with secondary data flow progressing downward.  
* Organize the diagram as one would read a page: left to right, then top to bottom.  
* Branches may diverge and subsequently converge where appropriate.  
* Backward-flowing connections should generally be reserved for feedback loops, recursive processes, and iterative algorithms.  
* Organize components strategically to minimize connector length, unnecessary crossings, and unused space.  
* Maintain consistent spacing, alignment, and component dimensions where practical.  
* Avoid excessively wide or tall diagrams by distributing subsystems across logical rows.

## **2\. Connectors**

* Use exclusively orthogonal, right-angle elbow connectors.  
* Do not use diagonal or curved connectors.  
* Use semicircular line jumps wherever independent connectors intersect.  
* All dataflow connectors should be solid, including feedback connections.  
* Use directional arrowheads to explicitly indicate the direction of data flow.  
* Ensure connectors do not pass through unrelated components or data boxes.  
* Shared data may branch to multiple components, but independent connections should remain distinguishable.  
* Avoid redundant connections and ambiguous intersections.

## **3\. Components and Subsystem Groupings**

* Represent all components, processes, algorithms, libraries, and data objects as rectangular boxes.  
* Use dashed rectangular boundaries to group related low-level components into high-level subsystems.  
* Nested dashed groupings may be used to represent additional levels of abstraction where appropriate.  
* Each subsystem should have a concise title identifying its functionality.  
* Dashed boundaries should represent organizational hierarchy, not data flow.  
* Do not include descriptive paragraphs or explanatory annotations within the diagram.  
* Component labels should be concise, technically precise, and use established terminology.  
* Use concise descriptive labels. Standalone mathematical variable names and symbolic aliases should not appear in rendered diagrams. Mathematical expressions inside low-level algorithm boxes may be retained only where indispensable and reliably rendered.

## **4\. Data Representation**

* Explicitly represent intermediate data, inputs, and outputs as standalone boxes within the pipeline.  
* Data boxes must have a white fill, a thick black outline, and bold black text.  
* Differentiate data objects visually from functional components, algorithms, and software libraries.  
* Use a concise human-readable data name as the primary label and, where verified, a smaller subtitle specifying its data type, message type, or dimensions. Do not display standalone variable names or symbolic aliases.  
* Examples include waypoints, poses, twists, transformation matrices, state vectors, covariance matrices, trajectories, Jacobians, cost maps, contact forces, and joint torques.  
* Data should flow through the relevant components rather than being represented solely as connector labels.  
* Subsystem interfaces should explicitly show the data exchanged between subsystems.

## **5\. Color Conventions**

Use color to denote implementation ownership, project boundaries, and component classification, rather than decoration.

* **Orange and peach:** EECE5550 Mobile Robotics implementations, including trajectory generation, gait planning, contact-aided state estimation, NMPC, WBC, and actuation.  
* **Blue, green, and purple:** EECE5554 Robot Sensing and Navigation implementations, including visual-inertial odometry, SLAM, sensor fusion, elevation mapping, traversability estimation, and path planning.  
* **Red and light red:** Existing third-party libraries, frameworks, and software implementations, regardless of which subsystem uses them.  
* **Yellow and gold:** Proposed, experimental, or tentative EECE5550 components, including granular-terrain interaction models.  
* **White with bold black outlines:** Data objects, regardless of project or subsystem ownership.

Use lighter fills with darker borders of the corresponding color to maintain legibility. Subsystem boundaries should follow their associated project color.

Include a compact legend defining the color conventions.

## **6\. Level of Abstraction**

* Decompose each high-level subsystem into strategically selected low-level components.  
* Think through the underlying mathematical algorithms and software architecture before constructing the diagram.  
* Explicitly show the individual calculations, processing stages, optimization formulations, solvers, and intermediate data necessary to understand the implementation.  
* Do not treat complex algorithms as single black-box components when their internal data flow is relevant.  
* Distinguish mathematical problem formulation from numerical solution, software execution, and hardware interfacing.  
* Differentiate components implemented by us from third-party implementations, even when both belong to the same subsystem.  
* Avoid unnecessary decomposition into trivial operations that do not contribute to understanding the system architecture.  
* Maintain consistency between high-level and low-level diagrams, such that high-level components correspond to identifiable subsystem groupings in the low-level diagram.

## **7\. Technical Correctness**

* Ensure that every connection represents a technically valid data dependency.  
* Clearly distinguish feedforward paths, feedback loops, and iterative optimization processes.  
* Explicitly represent sensor measurements, state estimates, reference trajectories, control commands, and actuator feedback.  
* Preserve distinctions between measured, estimated, desired, and optimized quantities.  
* Maintain consistent reference frames, data names, data types, and dimensions. Preserve mathematical symbols and variable definitions in the underlying architecture or accompanying technical documentation rather than using them as standalone diagram labels.  
* Show shared dependencies and interfaces between otherwise independent subsystems.  
* Distinguish alternative implementations from sequential processing stages.  
* Do not present proposed or unverified integrations as established implementations.  
* Preserve unresolved architectural decisions rather than making unsupported assumptions.

## **8\. Output and File Requirements**

* Produce a fully editable native `.drawio` file.  
* All components, data objects, subsystem boundaries, and connectors must be individually editable.  
* Do not embed a flattened image as a substitute for a native Draw.io diagram.  
* Provide an equivalent `.svg` export suitable for inclusion in LaTeX documents, reports, and presentations.  
* Both files must represent the same diagram.  
* Verify that the Draw.io XML is well-formed and that all connectors reference valid components.  
* Verify that the exported SVG contains no clipped labels, overlapping components, missing connections, or unintentionally obscured elements.  
* Prioritize technical correctness, completeness, organization, and readability over decorative styling.

## 9\. Spatial Organization and Geometric Consistency

* Organize primary processing chains into horizontal rows, progressing from left to right and then from top to bottom.  
* In the high-level architecture, place all independent system entry points in a dedicated leftmost column, including sensors, external commands, desired gait, configuration parameters, and model or library inputs where applicable. Preserve the existing distinction between entry points and internally generated data.  
* Vertically stack and align entry-point boxes; keep their immediate output data boxes directly to their right wherever practical. Do not intersperse independent entry points amongst downstream processing stages.  
* Apply the same leftmost-entry convention to individual component diagrams wherever practical. Place external consuming interfaces toward the rightmost side.  
* Where a chain becomes excessively wide, continue from the left of the next processing row. In the high-level diagram, this continuation must remain to the right of the dedicated entry-point column.  
* Route row-transition connectors through reserved horizontal corridors between rows. A row transition is forward logical flow, not feedback, even when its connector travels leftward.  
* Align sequential components along common horizontal centerlines and equivalent or parallel processing stages along common vertical centerlines.  
* Use sharp-cornered rectangular boxes and consistent dimensions within equivalent component categories. Expand boxes to fit labels instead of reducing font size.  
* Snap component positions, dimensions, and connector waypoints to a common grid; standardize spacing, internal padding, typography, stroke widths, arrowheads, dash patterns, and line-jump dimensions.  
* Reserve horizontal and vertical routing corridors between components and subsystems. Determine canvas dimensions from the resulting layout, with consistent outer margins and proportions appropriate to the intended publication scale.

## 10\. Connector Routing and Subsystem Encapsulation

* Prefer direct horizontal or vertical connections. Use right-angle bends only when needed. Semicircular line jumps are the sole exception to the prohibition on curved connector segments.  
* Primary inputs should enter through the left edge and primary outputs should exit through the right edge. Top and bottom edges may accommodate secondary inputs and returning feedback.  
* Every output must exit through the right edge of its producing box, including row transitions, feedback, and shared data branches (for example, the Twist from Trajectory Following). Top, bottom, and left edges are used only for entering connectors.  
* Connectors must approach and depart component boundaries perpendicularly. Use explicit connection points and waypoints where necessary to preserve routing.  
* Route local feedback beneath the corresponding forward processing chain, preferably inside the associated subsystem. Route inter-subsystem feedback through external corridors.  
* Use filled junction dots at genuine shared-data branches and semicircular line jumps at independent connector crossings. Prefer jumping the vertical segment over an uninterrupted horizontal segment when practical.  
* Independent connectors must not share overlapping segments. Maintain consistent separation between parallel connectors, and do not route connectors through unrelated boxes or across labels.  
* Minimize crossings first, then unnecessary bends, then routing length.  
* Subsystem boundaries must completely enclose their constituent components, maintain consistent internal padding, and reserve space for titles in the upper-left corner.  
* Subsystem boundaries must not partially overlap. Nested boundaries must be completely contained within their parent. Place subsystem boundaries behind their constituent components and connectors.  
* Internal connections should remain within their associated subsystem where practical. External connections should cross subsystem boundaries perpendicularly.  
* Each subsystem must be representable as a high-level functional component without losing its external data interfaces.

## 11\. Layout Verification and Order of Precedence

* Where requirements conflict, prioritize technical correctness and preservation of directed data dependencies; subsystem hierarchy and interfaces; legibility; natural reading order; crossing minimization; bend minimization; geometric consistency; connector length; and spatial compactness, in that order.  
* Separate architecture definitions and subsystem membership from spatial layout, connector routing, rendering, and validation wherever practical. Use shared formatting constants and deterministic layouts across the Python generators.  
* Inventory and compare components, underlying data definitions, directed dependencies, subsystem memberships, and external interfaces before and after a layout revision. Display-label changes authorized by the data-label conventions are permitted; do not silently change technical content.  
* Check for overlapping components, clipped labels, invalid connector endpoints, non-orthogonal segments other than line jumps, unintended connector overlaps, ambiguous branches, invalid subsystem containment, and obscured subsystem titles.  
* Inspect each rendered diagram at its intended publication scale. Preserve vector graphics in LaTeX; target a final label size of at least 9 pt where practical. Use larger pages or poster-scale output for combined diagrams where required rather than compromising legibility.

## 12\. Connector Clearance and Routing Legibility

* Every connector must have a visible straight lead-in and lead-out segment between its terminal elbow and the component boundary. No elbow or line jump may terminate directly at a box; preserve sufficient length for the complete arrowhead and an additional visible straight segment.  
* Use a minimum terminal straight segment of two routing-grid increments (or at least three arrowhead lengths), whichever is greater. Reserve equivalent clearance from nearby elbows, junctions, line jumps, and component boundaries. Increase spacing if this cannot be satisfied.  
* Route forward row transitions from the source above the target wherever possible, descending into the corridor above the receiving row and turning right into the target's left edge; avoid descending below the target and looping upward unnecessarily. For example, route the Traversability Cost Map to the A\* Path Planner from above and into its left edge, or directly left-to-right if both are on the same row.  
* Provide a dedicated, sufficiently wide distribution corridor immediately to the right of the sensor output data column. Assign distinct routing tracks to independent measurements, distributing fan-out by destination and preserving a clearly traceable source-to-destination path.  
* Do not stack independent signal paths on top of one another, compress parallel tracks into visually indistinguishable bundles, or cluster crossings and junctions immediately outside the data boxes. Increase the routing corridor width or reposition receiving components before accepting congested routing.  
* Maintain a minimum separation of two routing-grid increments between adjacent independent connector centerlines wherever they run in parallel. Maintain enough separation between adjacent ports to distinguish their arrowheads. Route shared signals as branches only when they represent identical data, and use explicit junction dots.  
* Treat sensor-output routing and shared-dependency routing as separate layout problems. Align local consumers near their input sources where practical; route long-range dependencies in dedicated corridors around processing groups rather than through dense local fan-out.  
* Inspect dense routing regions at publication scale. A route is acceptable only if a reader can trace each distinct data stream from its origin to every destination without ambiguity.

## 13\. Data Box Content and Type Conventions

* Omit standalone variable names, mathematical aliases, and subscripted symbols from displayed data labels for the time being (for example, use Waypoints rather than Waypoints w\_k). Preserve the original symbols and definitions in the underlying source or technical documentation. If it is absolutely necessary to show symbols, enable mathematical typesetting ([https\://www\.drawio.com/docs/manual/text/math-typesetting/](https://www.drawio.com/docs/manual/text/math-typesetting/))   
* Use a short, descriptive, bold primary label for each data box. Where useful, add a smaller, normal-weight subtitle describing the data type rather than its variable name.  
* For verified ROS 2 message interfaces, use the actual message type, preferably the full package/msg/Type form (for example, nav\_msgs/msg/Path or geometry\_msgs/msg/Twist). Use the abbreviated package/Type form only if applied consistently.  
* For matrices, vectors, tensors, and arrays, use a concise type and a parenthesized shape tuple, for example Matrix (4, 4), Vector (12,), or Array (N, 3). Use known fixed dimensions where established; symbolic dimensions such as N are permitted solely as shape descriptors.  
* For non-ROS data, use the actual native type or a concise structural description, such as XML/URDF, Boolean array, or Multi-layer grid. Do not imply a ROS message or fixed dimension unless it is established by the source implementation or explicitly marked as proposed.  
* Where data types or dimensions are not known, omit the subtitle or mark it TBD; do not infer an implementation decision from the name of a data object.  
* Where the data structure is known but its dimensions are not, write symbolic dimensions such as (N,), (N, N), (3, N) or N instead of "dims TBD".  
* Data boxes show at most three lines: the bold name, the programmatic type, and, only where a common robotics convention exists, the mathematical notation typeset as `[symbol] \in [space]` (for example $\mathbf{q} \in \mathbb{R}^{12}$, $\mathbf{T} \in SE(3)$, $\mathcal{V} \in \mathbb{R}^6$). Use bold lowercase for vectors, bold uppercase for matrices and Lie-group elements, and italic lowercase for scalars; state the exact space ($\mathbb{R}^n$, $SO(3)$, $SE(3)$, $\mathfrak{se}(3)$); translate symbolic shapes into lowercase dimensions ((N,) to $\mathbb{R}^n$, (6, N) to $\mathbb{R}^{6 \times n}$). Omit the notation line for composite messages (point clouds, images, grid maps, paths, odometry) and fold qualifiers into the type line.  
* Keep data boxes compact: use a consistent minimum height, modest internal padding, and widths sized to the longest label or type subtitle. Avoid unnecessarily wide boxes and unused interior space while preserving readable text and connector-port clearance.  
* Preserve the existing white fill, thick black outline, and bold black primary label for data boxes. Subtitles should be smaller, regular-weight, and legible. Preserve qualifiers that communicate technical uncertainty or optionality.

## 14. Equation citations and diagram descriptions

Keep the full traceability record in the [Diagram Description](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams/-/blob/main/Diagram%20Description.md#equation-and-function-index), not inside the canvas. In detailed function-level views only, a short final line below the function name may show an exact `Eq. (…)`, `§…`, or `Alg. …` if it improves navigation without impairing legibility. Keep system and parent views focused on stage names and child-view links. Data boxes cite a reference only when it directly defines the quantity; keep datatype, dimensions, frame, and units first.

Author the stable reference ID, not a hand-maintained equation number. When the renderer can resolve it against the matching reference edition, show the generated display citation; otherwise omit the numeric line and link through the description. No dummy numbers, duplicate derivations, or undocumented inactive branches presented as runtime flow.

### Required forward and reverse links

For each new or changed function-level process, confirm that a reader can traverse the same chain starting at either end:

1. **Diagram ↔ equation or contract.** Identify the diagram view and stable process ID and the exact equation/algorithm/contract ID. The equation entry or its canonical diagram-description record links back to that process, not just the parent diagram. Grouped parent processes may delegate the detailed links to their child view.
2. **Equation or contract ↔ companion pseudocode.** Link the exact companion block (Markdown file and anchor), using [the companion documentation format](companion-doc-format.md). The companion links back to the stable reference and distinguishes each variant or named operation. A reference that covers only part of a branch is marked as related, not exact.
3. **Companion pseudocode ↔ code implementation.** The companion links to the repository-relative source file and qualified function (plus declaration and caller where useful). The code comment immediately above pseudocode points back to the companion anchor and names the same stable reference ID. When the caller contains only an explicitly disabled or commented call, record it as stub-wired, not runtime-wired.

Keep the links in the canonical description/index or directly adjacent to the relevant artifact; do not require duplicated derivations or separate ledgers. Use distinct IDs for competing formulations and list all consumers of a shared equation. If an artifact has no math, trace to an algorithm/contract; if an artifact is missing, say which one and why. Before handoff, spot-check both directions for every affected mapping and ensure source, variant, and implementation status agree. Do not treat a PDF number, function name alone, or a diagram title as a durable link.
