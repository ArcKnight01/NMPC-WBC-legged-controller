# Design Documentation Format

Standard for directory-scoped design and API documentation for C++, Python and hybrid source directories (`design.md`), inspired by Apple's DocC and compatible with GitHub Flavored Markdown, Doxygen and Python docstrings.

## Purpose

Each `design.md` describes the responsibility, file structure, types, functions and members of the source directory in which it resides.

See the [companion documentation format](companion-doc-format.md) for the diagram-to-equation-to-code workflow, traceability and its rationale. This file specifies the exact local symbol and function-reference format.

- `README.md`: Package overview, installation, usage and integration interfaces.
- `docs/`: Architecture, theoretical foundations, algorithm derivations, design rationale and testing.
- `design.md`: Directory organization and concise documentation of software symbols, implemented equations and function-level pseudocode.
- Source documentation: Detailed declaration contracts and implementation-specific comments.

## General Conventions

- Name each directory-level design document `design.md`.
- Begin with `# Design` and a one-line description of the directory's responsibility.
- Retain the actual directory structure, file names, namespaces, symbol names, capitalization and naming conventions.
- Use one-line descriptions for classes, structures, enumerations, functions, methods, properties and enumeration values.
- Use complete, concise sentences for types and functions; use concise noun phrases for properties where appropriate.
- Use backticks for source symbols, types, declarations and file names.
- Use relative Markdown links to source files and related design documents.
- Preserve the actual parameter types, parameter names, return types, access specifiers and relevant qualifiers, including `const`, `static`, `noexcept`, `virtual`, `override` and reference qualifiers.
- Document overloads individually. Preserve template parameters and default arguments where relevant to the interface.
- Document explicitly declared symbols, including public, protected and private members; do not enumerate compiler-generated special members unless relevant.
- Omit nonapplicable sections, empty headings and redundant explanations.
- Prefer concise prose, diagrams, equations, code blocks and compact lists. Reserve tables for genuine row-and-column comparisons or dense structured reference data when they materially improve readability; avoid tables by default. Minimize metadata and development notes. Do not include AI credits or session summaries.
- Verify all descriptions and signatures against the actual source. Do not invent symbols, interfaces or behaviour. Mark unresolved details explicitly when necessary.
- Keep implemented equations and function-specific pseudocode in local `design.md` files; keep extended theoretical derivations, system-level algorithms and architecture rationale in package- or repository-level `docs/`.

## File Structure

Show the principal source files and subdirectories in tree format, equivalent to running `tree -L N` from the directory being documented.

```text
Directory/
├── design.md
├── Class.hpp / .cpp
├── Result.hpp
├── Status.hpp
└── Subdirectory/
    ├── design.md
    └── Algorithm.hpp / .cpp
```

- Select the depth necessary to show the directory's principal organization.
- Paired `.hpp` and `.cpp` files may be abbreviated as `Class.hpp / .cpp`.
- Link to the actual individual files in the corresponding symbol documentation.
- Link subdirectories to their own `design.md` rather than duplicating their contents.
- Exclude generated files, build artifacts and caches.

## Topics

Provide a DocC-inspired index of the principal symbols grouped by declaration type. Each entry consists of the symbol name and a one-line description, linked to the corresponding section where possible.

```markdown
## Topics

### Classes

- [`ClassName`](#classname): Represents the responsibility of the class.

### Structures

- [`StructName`](#structname): Encapsulates the associated data.

### Enumerations

- [`EnumName`](#enumname): Identifies the supported states.

### Functions

- [`functionName()`](#functionname): Performs the specified operation.

### Type Aliases

- `AliasName` (`UnderlyingType`): Description.

### Constants

- `constantName` (`Type`): Description.

### Namespaces

- `namespaceName`: Description.

### Subdirectories

- [`Subdirectory/`](Subdirectory/design.md): Description.
```

The Topics index is optional for small directories when it would merely duplicate the sections below. Verify heading anchors, especially when names repeat across namespaces, modules, classes or overloads. Use distinct qualified headings for expanded functions.

## Classes

Document each class under its own subheading. Use the following structure, omitting categories that do not apply.

```markdown
### ClassName

One-line description of the class's responsibility.

**Declaration:** `class ClassName`

**Files:** [ClassName.hpp](ClassName.hpp), [ClassName.cpp](ClassName.cpp)

**Inherits from:** `BaseClass`

#### Constructors

- `ClassName()`: Description.
- `ClassName(Type parameterName)`: Description.

#### Destructor

- `~ClassName()`: Description.

#### Public Properties

- `propertyName` (`Type`): Description.

#### Public Methods

- `methodName(Type parameterName) const` → `ReturnType`: Description.

#### Public Static Methods

- `static methodName()` → `ReturnType`: Description.

#### Protected Properties

- `propertyName` (`Type`): Description.

#### Protected Methods

- `methodName()` → `ReturnType`: Description.

#### Private Properties

- `propertyName` (`Type`): Description.

#### Private Methods

- `methodName()` → `ReturnType`: Description.

#### Nested Types

- `TypeName` (struct): Description.

#### Related Types

- `RelatedType`: Description.
```

- Group methods and data members by access level. Add static-member groups where necessary.
- Link expanded methods to unique, qualified function headings; never link two distinct implementations to a common ambiguous heading.
- State non-public constructor or destructor access when applicable.
- Preserve qualifiers and indicate deleted or defaulted declarations where relevant.
- Use **Properties** to denote C++ data members; it does not imply language-level computed properties.
- Link related types to their corresponding sections or design documents where possible.

## Structures

```markdown
### StructName

One-line description of the structure's purpose.

**Declaration:** `struct StructName`

**File:** [StructName.hpp](StructName.hpp)

#### Properties

- `propertyName` (`Type`): Description.

#### Constructors

- `StructName(Type parameterName)`: Description.

#### Methods

- `methodName() const` → `ReturnType`: Description.
```

For structures with non-public members or substantial behaviour, apply the class member-grouping convention.

## Enumerations

```markdown
### EnumName

One-line description of the enumeration's purpose.

**Declaration:** `enum class EnumName`

**File:** [EnumName.hpp](EnumName.hpp)

#### Cases

- `Value1`: Description.
- `Value2`: Description.
```

Preserve whether the declaration is `enum` or `enum class`. Document explicit underlying types and assigned values where they are significant.

## Functions and Methods

Use the compact format for every function or method in its owning symbol's member inventory or the directory's free-function inventory:

```markdown
- `functionName(Type parameterName)` → `ReturnType`: Description.
- `methodName(Type parameterName) const` → `ReturnType`: Description.
- [`methodName()`](#classnamemethodname) → `void`: Description.
```

The arrow is a documentation convention, not a requirement to use trailing return types in C++ source. Preserve exact declarations in expanded references, including relevant qualifiers, defaults and template parameters.

A trivial accessor, constructor, forwarding function or other simple function may require only the compact entry. Provide an expanded reference whenever a function performs meaningful mathematics, nontrivial computation or control flow, or has a consequential contract.

### Function Identity and Ownership

- Document each distinct implementation independently, regardless of whether another function has the same name, signature, purpose or overall algorithm.
- In particular, do not merge methods of different classes, separate module functions, overloads, overrides or algorithm variants into a common expanded function section.
- Use qualified headings such as `ClassName::methodName`, `namespaceName::functionName` or `module_name.function_name` where applicable. Include enough namespace or module qualification to disambiguate symbols.
- Give overloads unique headings with a signature or concise distinguishing qualifier. Preserve the exact declaration in the declaration block.
- Link each member inventory entry to its own expanded section. Verify rendered Markdown anchors; do not assume that duplicate headings resolve to the intended method.
- When several declarations genuinely refer to the same implementation (e.g., an inherited method without an override, an alias, or a header declaration and its definition), document the implementation once and link to it. Do not mistake similar implementations for the same implementation.
- Shared mathematics or helper functions may have their own canonical reference; link to that reference, but retain the function-specific equations and pseudocode required to understand each distinct implementation independently.
- Do not combine declarations, return descriptions, equations or pseudocode from different implementations merely to reduce repetition. Do not use a generic algorithm with conditional variants as a substitute for the actual separate implementations.

### Parameters, Returns and Exceptions

Every expanded function reference documents its interface contract directly beneath its declaration, in the same way as Swift DocC's `Parameters`, `Returns` and `Throws` sections, a NumPy-style docstring's `Parameters`, `Returns` and `Raises` sections, and a Doxygen block's `@param`, `@return` and `@throws` commands (see `code_format.md`).

- `#### Parameters`: List **every** parameter in declaration order, including defaulted, keyword-only and variadic parameters; omit Python's `self` and `cls`. Give each its exact name, its exact type in backticks, and a one-line description stating units, shape, frame, valid domain and default where relevant. Omit the heading only when the function takes no parameters.
- `#### Returns`: Describe the returned value or values, with their type, units, shape and frame, including each distinct outcome (for example, a found and a not-found result, or `None` / `std::nullopt`). Omit the heading only for `void` functions, constructors and Python functions that return `None` implicitly; document an explicit sentinel return such as `-1`, `false` or `None` when it carries meaning.
- `#### Exceptions`: List every exception the function throws or raises, including exceptions propagated from callees that are part of its observable contract, with the exact type and the condition. In C++ also note `noexcept` where declared; in Python list the exact exception classes (as a NumPy `Raises` section would). Omit the heading when the function cannot throw or raise under its documented preconditions; do not invent exceptions that the implementation does not produce.
- Keep these three sections in the order Parameters, Returns, Exceptions, directly after the declaration and before any mathematical formulation or pseudocode.
- Keep the wording consistent with the source's Doxygen block or docstring. Where the source documentation is missing, incomplete or wrong, document the actual behaviour and note the discrepancy rather than copying the error.
- A compact inventory entry does not need these sections; it already shows the parameters and return type in its signature. Provide an expanded reference whenever any parameter, return value or exception needs explanation beyond its type.

### Expanded Function Reference

Use the following order. Omit nonapplicable headings; Parameters, Returns and Exceptions follow the rules in [Parameters, Returns and Exceptions](#parameters-returns-and-exceptions). Every expanded function begins with its qualified name, a one-line description, source links and its exact declaration. Use one `###` heading per function within the directory's `## Functions` section (or a consistently nested equivalent beneath its owning type).

````markdown
## Functions

### ClassName::methodName

One-line description of the function's purpose.

**Files:** [ClassName.hpp](ClassName.hpp), [ClassName.cpp](ClassName.cpp)

**Declaration:**

```cpp
ReturnType methodName(Type parameterName) const;
```

#### Parameters

- `parameterName` (`Type`): Description, including units where applicable.

#### Returns

- `ReturnType`: Description.

#### Exceptions

- `ExceptionType`: Condition under which it is thrown or raised.

#### Mathematical Formulation

**Quantity or operation name**

$$
y = f(x)
$$

- $x$: Input quantity.
- $y$: Output quantity.

#### Mathematical Pseudocode

```text
y = f(x)

return y
```

#### Algorithmic Pseudocode

```text
if input is invalid
    return failure

compute output
return output
```

#### Diagram

```mermaid
flowchart LR
    A[Input] --> B[Process input]
    B --> C[Output]
```

#### Preconditions

- Required condition before invocation.

#### Postconditions

- Guaranteed condition after execution.

#### Side Effects

- Modified state or external effects.

#### Complexity

- Time: $O(n)$.
- Space: $O(n)$.

#### Assumptions and Limitations

- Relevant mathematical or implementation constraint.

#### References

- [Relevant reference](URL)
````

The template illustrates available sections, not a single coherent function implementation. Never include placeholder headings or invented operations in actual design documents.

Include ownership, lifetime, thread safety, failure behaviour, template parameters and other constraints when necessary to understand the contract. Do not claim unverified guarantees or complexity bounds.

### Mathematical Formulation

Document mathematically meaningful computations using KaTeX-compatible LaTeX syntax that also renders in GitHub Markdown. Use `$...$` for inline notation and `$$...$$` for displayed equations.

#### Equation Layout

- Use **one logically distinct equation per display block**, separated from adjacent blocks by blank lines.
- Introduce each distinct mathematical quantity or operation with a concise bold label or a short sentence. Follow it with its own equation and any definitions needed to interpret it.
- Present computations in dependency or evaluation order: definitions, intermediate quantities, updates, then final results.
- Do not concatenate independent equations using `\qquad`, `\quad`, commas, semicolons or similar spacing commands.
- Do not use `aligned`, `align`, `gathered` or a multi-row environment merely to compress separate equations. Multi-line formatting is allowed for one long expression, a single derivation, a matrix, a piecewise function, or an intrinsically coupled system of equations when separating it would obscure its meaning.
- Use inline math for short symbols, simple constraints and incidental expressions, not as a way to hide significant equations in a sentence.
- Do not group unrelated operations into a dense paragraph or a single list item.
- Define mathematical symbols and map them to exact source identifiers where the correspondence is not obvious. Define a shared symbol once per function or link to an existing definition.
- Specify relevant units, dimensions, coordinate frames, index conventions, input domains and assumptions.
- Distinguish mathematical definitions, intermediate calculations, update rules and final outputs. Use superscripts, subscripts or assignment notation to distinguish old and new values when documenting state updates.
- Document actual computations, including normalization, clamping, saturation, discretization and conditional operations where significant. Do not replace conditional logic with an unconditional mathematical update unless its equivalence and scope are clear.
- Keep mathematical conditions and guarantees distinct from implementation constraints. State conditions required for a property and identify whether and where they are actually enforced.
- Keep extensive derivations and theory in package-level `docs/`; link to them rather than duplicating them.

#### Example: Equation Separation

The following example is illustrative, not a specification of any particular implementation.

**Avoid:**

```markdown
$$
a = x - x_0, \qquad b = y - y_0, \qquad d = \sqrt{a^2+b^2}
$$
```

**Prefer:**

```markdown
**Horizontal displacement**

$$
a = x - x_0
$$

**Vertical displacement**

$$
b = y - y_0
$$

**Euclidean distance**

$$
d = \sqrt{a^2+b^2}
$$

- $(x, y)$: Current position.
- $(x_0, y_0)$: Reference position.
- $a$, $b$: Horizontal and vertical displacement.
- $d$: Euclidean distance.
```

Use a shared symbol list when the symbols span related equations; do not repeat the same definitions under every equation. A short function may need only one equation and its definitions.

### Pseudocode

Pseudocode communicates implemented operations independently of incidental programming-language syntax. It must preserve the source's significant variables, data structures, calculation order, conditions and observable behaviour.

Use exactly the following two section labels where applicable:

- `#### Mathematical Pseudocode`
- `#### Algorithmic Pseudocode`

Do not use an ambiguous `#### Pseudocode` heading in an expanded reference. Use fenced `text` code blocks for both forms.

#### Selecting and Separating the Two Forms

- Use mathematical pseudocode for substantive numerical, geometric, estimation, optimization or control computations.
- Use algorithmic pseudocode for nontrivial control flow, iteration, search, state transitions, validation, orchestration or decision-making.
- Include both as **separate sections and separate code blocks** if both kinds of logic are present. Neither replaces the other.
- For a purely mathematical function, omit algorithmic pseudocode if there is no meaningful control flow. For a purely procedural function, omit mathematical pseudocode if there is no meaningful numerical computation.
- A mathematical loop may be necessary to express a computation (e.g., a reduction or numerical integration). Include it in mathematical pseudocode as needed; describe broader execution flow separately if relevant.
- Each distinct function implementation must have its own applicable pseudocode blocks. Do not share a single block between two algorithm variants or methods just because their structure is similar.
- Within algorithmic pseudocode, use the mathematical quantity names introduced in the mathematical formulation and pseudocode. Refer to an actual helper by its exact name, or refer explicitly to a documented mathematical abstraction; do not invent a software helper to avoid showing the calculation.
- Preserve significant source identifiers and naming conventions. If conventional mathematical notation or conceptual labels are used, map them explicitly to the implementation.
- Do not copy the complete C++ or Python implementation. Omit incidental syntax, logging and boilerplate unless relevant to behaviour.
- Do not simplify away failure conditions, boundary checks, state changes, synchronization or numerical safeguards that affect correctness.

#### Mathematical Pseudocode

Use concise, ordered assignments and expressions to communicate computations. Prefer ASCII operators and unambiguous function notation for easy copying (`*`, `/`, `^` for exponentiation in pseudocode, `sqrt`, etc.).

Use blank lines between distinct computation stages. Preserve exact source variable names when present. If introducing a mathematical intermediate not explicitly stored in code, identify it as an abstraction.

Example (illustrative):

```text
delta_x = target.x - current.x
delta_y = target.y - current.y

distance = sqrt(delta_x^2 + delta_y^2)

return distance
```

For a function that also contains control flow, the mathematical pseudocode may describe the computation performed at one valid iteration or stage; label that scope clearly. Do not show a return or unconditional state change that the actual function does not perform.

#### Algorithmic Pseudocode

Use the following indentation-based style:

- Four spaces per indentation level.
- Lowercase control-flow keywords: `if`, `else if`, `else`, `while`, `for`, `foreach`, `return`.
- Use `=` for assignment, `==` for equality checks where symbolic notation is used, and ordinary comparison operators.
- Use no braces, semicolons or unnecessary language-specific syntax.
- Use descriptive natural-language conditions where clearer, preserving their precise semantics.
- Use `set`, `add`, `remove`, `compute` and similar verbs as appropriate.
- Use `skip to the next iteration` or `skip to the next neighbour` where applicable.
- Use `//` for short inline comments and blank lines between stages.
- Introduce important data structures at the beginning, with concise comments identifying their purposes and implementation names.
- Preserve initialization, branching, iteration, tie-breaking, termination, failure conditions, state updates and return values where significant.
- Distinguish actual data structures from conceptual ones, and retain implementation-specific distinctions such as logical membership versus queued entries.

Example of the preferred style (illustrative):

```text
QUEUE //pending work items
RESULT //processed items

if input is invalid
    return failure

add initial items to QUEUE

while QUEUE is not empty
    current = next item in QUEUE
    remove current from QUEUE

    if current has already been processed
        skip to the next iteration

    foreach dependency of current
        if dependency requires processing
            add dependency to QUEUE

    add current to RESULT

return RESULT
```

The example illustrates formatting, not a prescribed algorithm. Use the actual implementation when documenting a function.

#### Additional Style Example

Example of the preferred pseudocode style:

```text
OPEN //min-heap of nodes to be evaluated
CLOSED //the set of nodes already evaluated

if start node is not traversable
    return start_not_walkable

if target node is not traversable
    return goal_not_walkable

foreach node
    set g_cost to infinity
    set parent to none

compute minimum walkable cost
set g_cost of start node to 0
set h_cost of start node
add start node to OPEN

while OPEN is not empty
    current = node in OPEN with the lowest f_cost
    if tied, select the node with the lowest h_cost

    remove current from OPEN

    if current is in CLOSED
        skip to the next iteration

    add current to CLOSED

    if current is the target node //path has been found
        retrace path using parent
        return found, path, g_cost of current

    foreach traversable neighbour of the current node
        if neighbour is in CLOSED
            skip to the next neighbour

        if diagonal transition cuts a corner
            skip to the next neighbour

        new_g_cost = g_cost of current + step_cost(current, neighbour)

        if new_g_cost < g_cost of neighbour
            set g_cost of neighbour to new_g_cost
            set h_cost of neighbour
            set f_cost of neighbour = g_cost + h_cost
            set parent of neighbour to current
            add neighbour to OPEN

return no_path
```

This example establishes the preferred pseudocode formatting convention. It is not a universal specification for A* or a requirement to modify existing implementations.

### Mermaid Diagrams

Include Mermaid diagrams where a visual representation materially improves understanding of a function, algorithm, component or data flow.

Use fenced `mermaid` code blocks and `flowchart LR` for simple left-to-right flowcharts.

- Place inputs and entry points on the left; place outputs and termination points on the right.
- Use rectangular operation nodes and diamond-shaped decision nodes.
- Label conditional edges where necessary; preserve execution order and data dependencies.
- Group closely related operations using subgraphs where helpful.
- Prefer simple horizontal flow and orthogonal-looking connections where supported by the renderer.
- Minimize crossing edges, decorative styling and unnecessary feedback loops. Include essential feedback and iteration.
- Use concise labels corresponding to actual symbols or operations.
- Do not combine unrelated function diagrams or duplicate detailed pseudocode without adding information.
- Place large system architecture diagrams in package- or repository-level `docs/`.

Example:

```mermaid
---
config:
  layout: elk
---
flowchart LR
    A[Input] --> B[Validate input]
    B --> C{Valid?}
    C -->|Yes| D[Process input]
    C -->|No| E[Return failure]
    D --> F[Return output]

```

### Function Documentation Validation

- Verify each expanded reference against its own declaration and implementation.
- Verify that every expanded reference lists all parameters, its return value and every exception it can throw or raise, in that order.
- Verify that qualified headings, overloads and links uniquely identify their intended functions.
- Verify that each separate equation is accurate, legible and properly delimited.
- Verify that mathematical pseudocode describes actual computations in their proper scope and order.
- Verify that algorithmic pseudocode preserves execution order, branching, state changes and return paths.
- Verify that distinct implementations have separate expanded references and applicable pseudocode, even where there is intentional repetition.
- Verify Mermaid syntax and the represented execution or data flow.
- Report discrepancies without modifying the implementation. Do not present theoretical guarantees as implementation guarantees unless their necessary conditions are satisfied.

## Other C++ Symbols

```markdown
## Type Aliases

- `AliasName` (`UnderlyingType`): Description.

## Constants

- `constantName` (`Type`): Description.

## Namespaces

- `namespaceName`: Description.
```

Document templates, concepts, unions, function objects, operators or macros where present and relevant to the directory's responsibilities. Use the actual declaration kind and signature.

## Python and Hybrid Directories

Apply the same file tree, Topics index, one-line descriptions, function identity, equations, pseudocode, diagrams, and verification conventions regardless of implementation language.

For Python, group symbols by their actual declaration kind:

- Modules and packages.
- Classes, dataclasses and other record types.
- Enumerations.
- Initializers (`__init__`, and `__new__` where relevant).
- Instance attributes, class attributes and properties.
- Instance methods, class methods and static methods.
- Module-level functions, constants, type aliases and decorators where relevant.

Use exact signatures and annotations where present, including `async`, decorators, positional-only and keyword-only arguments, defaults and variadic parameters. Do not invent type hints. Use Python's actual public/non-public naming conventions rather than imposing C++ access specifiers. Document name-mangled attributes where relevant without claiming enforced privacy.

Example:

```markdown
### CameraModel

Represents the intrinsic parameters of a camera.

**File:** [camera_model.py](camera_model.py)

#### Initializers

- `__init__(self, fx: float)`: Initializes the camera model.

#### Instance Attributes

- `fx` (`float`): Horizontal focal length in pixels.

#### Instance Methods

- [`project(self, point)`](#cameramodelproject): Projects a point onto the image.
```

For expanded Python functions, use qualified names such as `CameraModel.project` or `camera_model.project`, and use fenced `python` declarations rather than `cpp`. Their Parameters, Returns and Exceptions sections correspond to the NumPy docstring's `Parameters`, `Returns` and `Raises`. Preserve actual decorators and type annotations. In hybrid directories, group symbols by language or module only when necessary for clarity; keep distinct implementations separate even if they expose equivalent interfaces.

Use Python docstrings for declaration-level contracts, following the existing project convention (e.g., Google, NumPy or Sphinx style). Do not require changing source comments or docstrings during a Markdown-only documentation task.

## Description Conventions

- Class: Represents, manages or implements a responsibility.
- Structure: Encapsulates or stores associated data.
- Enumeration: Represents or identifies a set of states or choices.
- Constructor: Initializes an object or establishes its initial state.
- Destructor: Releases resources or performs cleanup.
- Function or method: Begin with an active verb, such as computes, updates, converts or publishes.
- Boolean function: Determines whether a condition holds.
- Getter: Returns the requested value.
- Setter: Sets or updates the specified value.
- Property: Identify the data represented, including units or coordinate frames when relevant.
- Enumeration case: Identify the corresponding state or condition.
- Callback: Processes or handles the corresponding event or message.

Avoid descriptions that merely restate a symbol's name or type. Describe its responsibility or observable behaviour.

## Source Documentation (Doxygen and Python Docstrings)

Complement `design.md` with Doxygen-compatible comments in C++ source files. Document declaration contracts primarily in headers and implementation-specific details in `.cpp` files.

Use a single-line documentation comment when sufficient:

```cpp
/// Determines whether a cell lies within the grid boundaries.
bool isWithinBounds(int row, int col) const;
```

Use structured documentation when parameter or return semantics need clarification:

```cpp
/**
 * @brief Determines whether a cell lies within the grid boundaries.
 * @param row Row index of the cell.
 * @param col Column index of the cell.
 * @return Whether both indices lie within the grid boundaries.
 */
bool isWithinBounds(int row, int col) const;
```

Use `@tparam`, `@param`, `@return`, `@retval`, `@pre`, `@post`, `@throws`, `@note`, `@warning` and `@see` where applicable. Avoid duplicating header documentation above the corresponding implementation.

Use Python docstrings for the equivalent declaration-level contracts in Python. The source declaration and implementation are the primary evidence for actual behaviour; document discrepancies with existing source comments rather than silently treating them as correct. Keep the Markdown inventory synchronized with the source.

## Complete Example: PathPlanner/design.md

The following example uses the supplied PathPlanner directory stub. Symbol descriptions are illustrative and must be verified against the actual source. No unverified members, function signatures or enumeration cases are introduced.

````markdown
# Design

Contains graph-based path planning interfaces, algorithms and associated result types.

## File Structure

```text
PathPlanner/
├── design.md
├── Graph.hpp / .cpp
├── PathStatus.hpp
├── PathResult.hpp
├── FailureReason.hpp
├── PathPlanner.hpp / .cpp
└── Algorithms/
    ├── design.md
    ├── AStar.hpp / .cpp
    ├── TraversabilityAStar.hpp / .cpp
    └── CellBased/  (duplicates storing Cells, for reference)
```

## Topics

### Classes

- [`Graph`](#graph): Represents grid connectivity for graph-based path planning.
- [`PathPlanner`](#pathplanner): Provides a common interface for path planning algorithms.

### Structures

- [`PathResult`](#pathresult): Encapsulates the result of a path planning operation.

### Enumerations

- [`PathStatus`](#pathstatus): Represents the outcome of a path planning operation.
- [`FailureReason`](#failurereason): Identifies the reason a path planning operation failed.
- [`PathAlgorithm`](#pathalgorithm): Identifies the supported path planning algorithms.

### Functions

- [`getPathAlgorithmKeys()`](#getpathalgorithmkeys): Returns identifiers of supported path planning algorithms.
- [`getPathAlgorithm()`](#getpathalgorithm): Resolves a path planning algorithm from its identifier.

### Subdirectories

- [`Algorithms/`](Algorithms/design.md): Contains implementations of path planning algorithms.

## Classes

### Graph

Represents grid connectivity for graph-based path planning.

**Declaration:** `class Graph`

**Files:** [Graph.hpp](Graph.hpp), [Graph.cpp](Graph.cpp)

### PathPlanner

Provides a common interface for path planning algorithms.

**Declaration:** `class PathPlanner`

**Files:** [PathPlanner.hpp](PathPlanner.hpp), [PathPlanner.cpp](PathPlanner.cpp)

## Structures

### PathResult

Encapsulates the result of a path planning operation.

**Declaration:** `struct PathResult`

**File:** [PathResult.hpp](PathResult.hpp)

## Enumerations

### PathStatus

Represents the outcome of a path planning operation.

**Declaration:** `enum class PathStatus`

**File:** [PathStatus.hpp](PathStatus.hpp)

### FailureReason

Identifies the reason a path planning operation failed.

**Declaration:** `enum class FailureReason`

**File:** [FailureReason.hpp](FailureReason.hpp)

### PathAlgorithm

Identifies the supported path planning algorithms.

**Declaration:** `enum class PathAlgorithm`

**Files:** [PathPlanner.hpp](PathPlanner.hpp), [PathPlanner.cpp](PathPlanner.cpp)

## Functions

### getPathAlgorithmKeys

Returns identifiers of supported path planning algorithms.

**Files:** [PathPlanner.hpp](PathPlanner.hpp), [PathPlanner.cpp](PathPlanner.cpp)

### getPathAlgorithm

Resolves a path planning algorithm from its identifier.

**Files:** [PathPlanner.hpp](PathPlanner.hpp), [PathPlanner.cpp](PathPlanner.cpp)
````

Populate the member inventories, enumeration cases and exact function declarations after inspecting the corresponding source files. The example deliberately does not assert their contents.



## Validation

Before finalizing a `design.md`:

- Verify the file tree and relative links.
- Verify each documented symbol against its declaration and implementation.
- Check that member groups reflect actual access conventions and that overloads and distinct implementations are distinguishable.
- Apply the Function Documentation Validation checks above to every expanded function reference.
- Check that descriptions are concise, technically accurate and consistent with source documentation.
- Remove empty sections, unsupported claims and redundant documentation.
- Put function-specific constraints beside the relevant function. Reserve a brief `## Notes` section at the end for directory-wide limitations or unresolved details.

## References

- [Apple — Writing Symbol Documentation in Your Source Files](https://developer.apple.com/documentation/xcode/writing-symbol-documentation-in-your-source-files)
- [Swift DocC — Adding Structure to Your Documentation Pages](https://www.swift.org/documentation/docc/adding-structure-to-your-documentation-pages)
- [Doxygen — Documenting the Code](https://www.doxygen.nl/manual/docblocks.html)
- [Doxygen — Special Commands](https://www.doxygen.nl/manual/commands.html)
- [Markdown Guide](https://www.markdownguide.org/getting-started/)
- [GitHub Flavored Markdown](https://github.github.com/gfm/)
- [KaTeX Supported Functions](https://katex.org/docs/supported.html)
- [GitHub Mathematical Expressions](https://docs.github.com/en/get-started/writing-on-github/working-with-advanced-formatting/writing-mathematical-expressions)
- [Mermaid Flowcharts](https://mermaid.js.org/syntax/flowchart.html)
- [GitHub Diagrams](https://docs.github.com/en/get-started/writing-on-github/working-with-advanced-formatting/creating-diagrams)
- [Doxygen Documentation Commands](https://www.doxygen.nl/manual/commands.html)
- [GitHub — Basic Writing and Formatting Syntax (Heading Links)](https://docs.github.com/en/get-started/writing-on-github/getting-started-with-writing-and-formatting-on-github/basic-writing-and-formatting-syntax)
- [PEP 257 — Docstring Conventions](https://peps.python.org/pep-0257/)
