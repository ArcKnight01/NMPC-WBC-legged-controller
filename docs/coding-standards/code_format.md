# Modular Function Format

**Python, C++, and ROS 2**

Every part of a software implementation should be understandable from first principles. Code is therefore assembled from small building blocks whose bodies read like the mathematics or pseudocode they implement. Follow [example_format.py](example_format.py) for Python, with the spacing specified below, and the C++ format given in section 4.

---

## At a glance

- **Two kinds of function.** Mathematical building blocks implement one calculation directly. Higher-level functions are made of calls to building blocks. A rare hybrid has a simple formula plus one or two calls at the top.
- **Directness first.** Match the pseudocode. Prefer the explicit inverse to a solver. Note the robust alternative in a comment.
- **Prefixes state intent.** `compute_`, `get_`, `convert_`, `set_`, `plot_`, `render_`, `load_`, `save_`, `run_`, `update_`, `apply_`, `build_`, `solve_`, `visualize_`, and for predicates, interfaces, and object life cycles `is_`, `has_`, `can_`, `should_`, `parse_`, `configure_`, `initialize_`, `send_`, `receive_`, `publish_`. Callbacks take a suffix instead: `*_callback` in Python, `*Callback` in C++.
- **Case states kind.** Python classes are `PascalCase`; functions, methods, variables, and modules are `snake_case`; constants and enumeration values are `UPPER_SNAKE_CASE` (section 3.0). C++ follows section 4.0. Mathematical notation keeps its case.
- **Objects own their state.** One class per entity, built by composition and constructor injection. Classes answer questions about themselves with `is_` / `has_` / `can_` / `should_` predicates, and fixed choices or modes are enumerations dispatched with `match` / `switch`. In Python, private implementation members use two leading underscores (a project preference that also keeps ROS 2 node attributes from colliding with `Node`'s, section 3.6). ROS objects in code are named `<topic or purpose>_<kind>` (section 6.2.1).
- **Documentation first, then two blank lines, then pseudocode, then two blank lines, then code.** The same layout in Python and C++.
- **No assertions or checks, no extra helpers, and never rename the owner's variables.** The naming rules apply to new identifiers only.
- **ROS is a thin layer.** The core never imports ROS. Nodes convert, call, and publish.

## Contents

1. [Function types](#1-function-types)
2. [Naming and prefixes](#2-naming-and-prefixes)
3. [Python format](#3-python-format)
4. [C++ format](#4-c-format)
5. [Keeping IntelliSense working](#5-keeping-intellisense-working)
6. [ROS 2](#6-ros-2)
7. [Rules for AI agents working in this code](#7-rules-for-ai-agents-working-in-this-code)

---

## 1. Function types

There are two types of function, plus a rare hybrid.

| Type | Contains | Calls other functions? |
|---|---|---|
| **Mathematical building block** | Exactly one calculation, matching the pseudocode | No (only the numerical library: `numpy`, `Eigen`) |
| **Higher-level function** | A sequence of calls, each intermediate result named | Yes, almost entirely |
| **Hybrid** (rare) | A simple formula | One or two calls at the top |

### 1.1 Mathematical building blocks (lowest level)

These implement one mathematical calculation directly, so that the code matches the pseudocode line for line.

- Contain exactly *one* calculation. A multi-step calculation is not written inside a building block. It is either split into several building blocks that a higher-level function composes, or its intermediate results are passed in as parameters. Do not, however, separate a calculation arbitrarily: a single formula stays together.
- Prioritize directness and straightforwardness over robustness and efficiency, until told otherwise. The implementation should be the most intuitive transcription of the mathematics. For example, write the explicit matrix inverse, `np.linalg.inv( A ) @ b`, rather than `np.linalg.solve( A, b )`, because the inverse is the direct statement of the math.
- A more robust or efficient alternative may be recorded in a comment inside the pseudocode block (`# robust alternative: np.linalg.solve( A, b )`). The implementation itself is changed to the robust form only when asked, normally after the early design stage.
- Do not call other functions, other than the numerical library itself (`numpy`, `Eigen`).

### 1.2 Higher-level functions

These are built from calls to lower-level functions (building blocks or other higher-level functions). They may rarely contain a simple direct expression, but for the most part their bodies are a sequence of calls, with each intermediate result named.

```python
def foo( a : np.ndarray ) -> np.ndarray:
    b = f1( a )
    c = f2( b )
    return c
```

### 1.3 Hybrid functions (rare)

A hybrid contains a simple mathematical implementation together with one or two calls to other functions at the top. Use this only where the mathematics is simple. The most common case is a matrix product for a change of coordinate frame: obtain the homogeneous point with a call, then multiply.

---

## 2. Naming and prefixes

Python functions, methods, and variables use lowercase `snake_case`, and the full Python case structure (classes in `PascalCase`, constants in `UPPER_SNAKE_CASE`, and so on) is in section 3.0. C++ uses the case structure of section 4.0, where the same prefixes are written in `camelCase` (`compute_` → `compute`, so `computeStepCost`). Prefer full words to abbreviations, especially for variables. Conventional abbreviations and established mathematical notation (`T_sb`, `P`, `K`, `R`) are the only exceptions. Preserve existing variable names, notation, and naming style when editing code; never shorten, simplify, or rename them.

### 2.1 Building block prefixes

| Prefix | Meaning |
|---|---|
| `compute_` | A mathematical calculation that returns a value. This is the single prefix for calculations. |
| `get_` | Extraction of a value without calculation (a slice, a field, a stacked array). |
| `convert_` | The same data in another type, with no rules or mathematics beyond rearranging it: a ROS message to a core type and back, a core type to an image. Named `convert_x_to_y` (C++ `convertXToY`), for example `convertGridMapMessageToGrid`. |
| `set_` | Assign a value to a property of an existing object. It changes that object and builds nothing new. |
| `plot_` | One reusable plot, drawn onto supplied axes. |
| `render_` | One reusable non-plot drawing: a scene, a grid or map image, a robot pose. |
| `load_`, `save_` | File input and output, such as reading a bag file. They are separate from `get_` and `set_` because they have side effects. |
| `express_` | The same physical quantity in another coordinate frame, by a frame transform only (`expressContactForceInContactFrame`). Distinct from `convert_`, which changes the data type, and `compute_`, which calculates a new quantity. |
| `rotate_` | A vector re-expressed by a rotation alone, nothing translated (`rotateBaseVectorToWorld`). A special case of `express_` for pure rotations, kept because the name states that no translation happens. |
| `pack_` | Stack values into one vector or array in a fixed, documented order, with no calculation (`packStateReference`). Distinct from `get_`, which extracts, and `build_`, which composes calls. |
| `sample_` | Evaluate a sequence or function at one index or time on a grid (`sampleReferenceHorizonTime`). |

### 2.2 Higher-level prefixes

| Prefix | Meaning |
|---|---|
| `run_` | Execute a complete multi-step algorithm or pipeline end to end, including its loop over time or data. It is the entry point. |
| `update_` | One recursive step that folds new information into a current state (a filter measurement update, one optimizer iteration, a map update). It returns the new state. |
| `advance_` | Step a state forward in time by one interval without new measurements (`advanceReferenceYaw`, `advancePlanarReferencePose`). Distinct from `update_`, which folds in new information. |
| `integrate_` | Integrate a derivative over one interval with a named numerical method, composing its evaluations (`integrateStateDerivative`, RK2). A single integration formula on its own is a `compute_` building block (`computeRungeKutta2Step`). |
| `apply_` | Apply a defined operation to supplied data (a motion model, a gate, a filter, or a frame transform). |
| `build_` | Construct and return a new structure from inputs by composing calls (a matrix, a cost map, a graph). |
| `solve_` | Run a solver or search to completion (least squares, a QP, A*). |
| `visualize_` | Present results to a person by composing `plot_` and `render_` blocks. It also covers animations, saved figures, and published markers, not only plots. |

### 2.3 Predicate, interface, and life-cycle prefixes

These prefixes cover purposes that the prefixes of sections 2.1 and 2.2 do not: Boolean questions, communication, interpretation of external text, and the set-up of an object. They are not synonyms for the existing prefixes, and a function that fits an existing prefix keeps it.

| Prefix | Meaning | Distinct from |
|---|---|---|
| `is_` | Evaluate a Boolean condition or property of an object or value (`is_traversable()`, `is_connected()`). | `compute_`, which returns the result of a numerical calculation. |
| `has_` | Determine whether an object or state contains something (`has_layer()`, `has_received_message()`). | `get_`, which returns the contained value itself. |
| `can_` | Determine whether an operation is possible now (`can_replan()`). | `is_`, which states a property rather than a possibility. |
| `should_` | Evaluate whether an operation ought to be performed, by a policy or rule (`should_replan()`). | `can_`, which only says it is possible. |
| `parse_` | Interpret structured text, a command, a protocol message, or a serialized representation (`parse_payload_command()`). | `convert_`, which rearranges a structure that is already typed, with no interpretation. |
| `configure_` | Configure an existing object from a supplied configuration (`configure_planner( configuration )`). | `set_`, which assigns one property; `configure_` applies a whole configuration. |
| `initialize_` | Establish the initial state of an object or algorithm outside its constructor (`initialize_search()`). | `update_`, which advances a state that already exists. |
| `send_` | Transmit data through a communication interface other than a ROS topic (a socket, a serial port, a `gz` service call) (`send_state()`). | `save_`, which writes to a file; `publish_`, which uses a ROS topic. |
| `publish_` | Publish a message on a ROS topic, usually after building it from the node's state (`publish_path()`, `publish_failure()`; C++ `publishPath()`). | `send_`, which uses a non-ROS interface; `convert_`, which only builds the message. |
| `receive_` | Receive data through a communication interface (`receive_message()`). | `load_`, which reads from a file, and `get_`, which reads an object already in memory. |

The Python-to-C++ correspondence of section 2 applies: `parse_payload_command()` is `parsePayloadCommand()`, and `is_traversable()` is `isTraversable()`.

**Callbacks.** A function or method that handles an externally triggered event (a ROS 2 subscription, timer, service, or parameter callback, a socket or GUI event) is named after the event, with a suffix rather than a prefix: `*_callback` in Python (`goal_pose_callback()`, `control_timer_callback()`) and `*Callback` in C++ (`goalPoseCallback()`, `controlTimerCallback()`). The suffix distinguishes a callback, which the executor or framework calls, from an `update_` function, which the program calls itself.

### 2.4 Notes

- `get_` and `convert_` do not overlap. `get_` extracts one value or field (`getMapOrigin` reads a message's position). `convert_` turns a whole structure into another type and keeps its content (`convertPathToPathMessage`). A function that also filters, thresholds, or fills values is not a conversion: split the rules into an `apply_` step.
- `convert_` is for whole structures between types, not for lookups inside one structure: `getIndexFromCell` and `getCellFromPosition` stay `get_`.
- `set_` and `build_` do not overlap. `set_` mutates an object that already exists and performs no calculation. `build_` returns a new object assembled from other function calls.
- A Kalman filter is `run_kalman_filter`, composed of `apply_` steps (the motion model applied to the state) and `update_` steps (the measurement update). A single prediction formula on its own is a `compute_` building block.
- `implement_` is not used. Every function implements something, so the word carries no information. Choose the prefix that states what the function does.
- A function or method whose purpose is a yes-or-no answer is a predicate and starts with `is_`, `has_`, `can_`, or `should_`, whether it is a module function (`has_path_changed( previous, waypoints, min_change )`) or a method (`grid.is_traversable( cell )`). Keep `compute_` only when the Boolean is incidental to a numerical calculation, for example a building block that returns a distance and whether it is within a tolerance.
- `run_` (section 2.2) names a function that executes a whole algorithm or pipeline. A method named exactly `run()` is an object's primary execution loop (section 3.6).
- If a function does not fit a prefix, ask before inventing a new one.

### 2.5 Names of classes, functions, and Booleans

- Class names describe entities with nouns or noun phrases (`PathPlanner`, `FrontSeat`, `BuoyField`). Function and method names describe operations with verbs or verb phrases, which the prefixes supply (`compute_step_cost`, `get_position`).
- A Boolean variable or attribute states a proposition whose meaning is evident in a conditional expression: `if is_connected:`, `if has_received_message:`, `if should_replan:`. Avoid names such as `flag`, `status`, or `connection` for a Boolean.
- A class answers questions about its own state through predicate methods rather than leaving callers to inspect its attributes. The condition then reads as a sentence, and the rule behind it lives in one place:

  ```python
  # instead of repeating the rule at every use
  if self.__odometry is None or self.__path is None:
      return

  # state it once, as a predicate method
  if not self.__has_received_inputs():
      return
  ```

  A predicate method that only the class itself uses is private (`__has_received_inputs`); one that callers need is public (`is_running()`).
- Exceptions to the prefix requirement: `main()`, an object's `run()` method, callbacks, which take the `_callback` / `Callback` suffix instead (section 2.3), and Python special methods such as `__init__()`, `__repr__()`, and `__eq__()`, whose names Python defines.

---

## 3. Python format

### 3.0 Case structure

Python names follow [PEP 8](https://peps.python.org/pep-0008/#naming-conventions), with the project-specific access convention of section 3.6:

| Kind | Case | Example |
|---|---|---|
| Classes | `PascalCase` | `PathPlanner`, `FrontSeat` |
| Data classes | `PascalCase` | `PathResult` |
| Enumerations | `PascalCase` | `PathStatus` |
| Enumeration values | `UPPER_SNAKE_CASE` | `PathStatus.INVALID_START` |
| Functions | `snake_case`, starting with the section 2 prefix | `compute_step_cost()` |
| Public methods | `snake_case`, starting with the section 2 prefix | `get_position()` |
| Private methods | `__snake_case` (two leading underscores) | `__parse_message()` |
| Callbacks | `snake_case`, ending in `_callback` (section 2.3) | `goal_pose_callback()` |
| Local variables | `snake_case` | `current_position` |
| Parameters | `snake_case` | `target_position` |
| Public attributes | `snake_case` | `self.position` |
| Private attributes | `__snake_case` (two leading underscores) | `self.__position` |
| Non-public attributes intended for subclass access | `_snake_case` (one leading underscore) | `self._position` |
| Constants | `UPPER_SNAKE_CASE` | `DEFAULT_MAP_SIZE` |
| Boolean variables | `snake_case`, stating a proposition (section 2.5) | `is_connected` |
| Boolean methods | `snake_case`, with `is_`, `has_`, `can_`, or `should_` (section 2.3) | `is_traversable()` |
| Module filenames | `snake_case` | `path_planner.py` |
| Packages and directories | `snake_case` | `path_planner/` |
| Special Python methods | `__dunder__` (defined by Python) | `__init__()` |

- `PascalCase` means every word capitalized, including the first (`PathPlanner`). It is what sections 4.0 and 6.2.1 call `CamelCase` for C++ and ROS 2 class names, and it is distinct from lower `camelCase` (`computeStepCost`), which Python does not use.
- Established mathematical notation keeps its case regardless of the table (`T_sb`, `P`, `K`, `R`, `H`), as in section 2.
- Prefer full words to abbreviations, unless the abbreviation is conventional mathematical, scientific, or domain-specific notation (`dt`, `rpm`, `gps`, `qos`).
- Enumeration values differ between the languages: `PathStatus.INVALID_START` in Python is `PathStatus::InvalidStart` in C++ (section 4.0). Functions keep the same words in each language's case (section 5).
- ROS names stay lowercase `snake_case` (section 6.2.1).
- These conventions apply to newly authored identifiers. They do not authorize renaming existing identifiers (section 2, section 7).

**Structure**

- Write small, modular functions that express one calculation or extraction from first principles. Do not create additional helpers unless requested.
- Place all imports at the top of the file, never inside functions. Do not use wildcard imports. Group and order them as in section 3.7.
- Represent each entity that has its own state and behavior as a class, and keep pure mathematics in standalone functions (section 3.6).

**Documentation**

- Annotate every parameter and the return type: `parameter : type` and `-> type`.
- Use a NumPy-style docstring: a concise summary, `Parameters`, and `Returns`. State array and matrix shapes, physical units, and necessary conventions. Add other sections only when useful.
- After the docstring, leave **two empty lines**, then concise mathematical pseudocode in `#` comments. Describe the output only when it is not obvious.

**Layout**

- Leave **two empty lines** between pseudocode and implementation, between logical implementation groups, and before the final `return`.
- Use four-space indentation. Match the example's call spacing, such as `np.asarray( T_sb, dtype = float )`, and space operators consistently.
- Use vertical alignment for code formatting as much as possible ([wikipedia](https://en.wikipedia.org/wiki/Programming_style#Vertical_alignment)), including multiline calls and constructors (section 3.8).

**Checks and comments**

- Do not add assertions unless explicitly requested. Do not add checks unless explicitly specified. A check is anything that raises a `ValueError` or a similar exception, such as for an incorrectly formatted parameter.
- Preserve existing code comments. No information may be lost and no comment overwritten. If needed, comments may be moved to the bottom; only the owner deletes them.

### 3.1 Blank lines around prints, comments, and docstrings

| Location | Empty lines |
|---|---|
| After the docstring | 2 |
| After the pseudocode | 2 |
| Between logical implementation groups | 2 |
| Before the final `return` | 2 |
| Around a `print` statement | At least 1 above and 1 below |
| Around a comment or docstring beside code | At least 1 |

The two-empty-line separations take precedence over the one-empty-line minimums.

Python `print` calls use f-strings as much as possible, never `%` formatting, `str.format`, or concatenation. Name the quantity, include units where physical, and apply a format specifier to numbers, for example `print( f"Position error: {position_error:.3f} m" )`. The same f-string rule applies to displayed text in plots (section 3.5).

### 3.2 Building block example

```python
import numpy as np


def compute_body_error_transform( T_sb : np.ndarray, T_sd : np.ndarray ) -> np.ndarray:
    """
    Compute the body-frame error transform.

    Parameters
    ----------
    T_sb : array_like, shape (4, 4)
        Current end-effector pose.
    T_sd : array_like, shape (4, 4)
        Desired end-effector pose.

    Returns
    -------
    ndarray, shape (4, 4)
        Body-frame error transform.
    """


    # pseudo-code:
    # T_bd = inverse(T_sb) @ T_sd


    T_sb = np.asarray( T_sb, dtype = float )
    T_sd = np.asarray( T_sd, dtype = float )


    return np.linalg.inv( T_sb ) @ T_sd
```

A building block that records a robust alternative:

```python
def compute_kalman_gain( P : np.ndarray, H : np.ndarray, R : np.ndarray ) -> np.ndarray:
    """
    Compute the Kalman gain.

    Parameters
    ----------
    P : array_like, shape (n, n)
        Predicted state covariance.
    H : array_like, shape (m, n)
        Measurement matrix.
    R : array_like, shape (m, m)
        Measurement noise covariance.

    Returns
    -------
    ndarray, shape (n, m)
        Kalman gain.
    """


    # pseudo-code:
    # S = H @ P @ H.T + R
    # K = P @ H.T @ inverse(S)
    #
    # robust alternative: K = solve( S.T, ( P @ H.T ).T ).T


    P = np.asarray( P, dtype = float )
    H = np.asarray( H, dtype = float )
    R = np.asarray( R, dtype = float )


    return P @ H.T @ np.linalg.inv( H @ P @ H.T + R )
```

### 3.3 Higher-level example

```python
def update_state_estimate( x_predicted : np.ndarray, P_predicted : np.ndarray, z : np.ndarray, H : np.ndarray, R : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Fold one measurement into a predicted state (Kalman measurement update).

    Parameters
    ----------
    x_predicted : array_like, shape (n,)
        Predicted state.
    P_predicted : array_like, shape (n, n)
        Predicted state covariance.
    z : array_like, shape (m,)
        Measurement.
    H : array_like, shape (m, n)
        Measurement matrix.
    R : array_like, shape (m, m)
        Measurement noise covariance.

    Returns
    -------
    tuple of ndarray
        Updated state, shape (n,), and updated covariance, shape (n, n).
    """


    # pseudo-code:
    # K = compute_kalman_gain( P, H, R )
    # x = x_predicted + K @ ( z - H @ x_predicted )
    # P = ( I - K @ H ) @ P_predicted


    K = compute_kalman_gain( P_predicted, H, R )


    x_updated = compute_updated_state( x_predicted, K, z, H )
    P_updated = compute_updated_covariance( P_predicted, K, H )


    return x_updated, P_updated
```

### 3.4 Hybrid example

```python
def compute_point_in_space_frame( T_sb : np.ndarray, p_b : np.ndarray ) -> np.ndarray:
    """
    Express a point given in the body frame in the space frame.

    Parameters
    ----------
    T_sb : array_like, shape (4, 4)
        Pose of the body frame in the space frame.
    p_b : array_like, shape (3,)
        Point in the body frame.

    Returns
    -------
    ndarray, shape (3,)
        Point in the space frame.
    """


    # pseudo-code:
    # p_s = ( T_sb @ [ p_b ; 1 ] )[ 0 : 3 ]


    p_b_homogeneous = get_homogeneous_point( p_b )


    return ( T_sb @ p_b_homogeneous )[ : 3 ]
```

### 3.5 Plotting

For plotting, supply titles, labels, units, and legend text as arguments; construct displayed text with f-strings. Compose custom figures from the reusable `plot_` blocks inside a `visualize_` function.

### 3.6 Classes and program structure

This is the Python counterpart of section 4.1, adapted to Python's semantics. Where a rule is a project preference rather than general Python practice, it says so.

**Objects and classes**

- Each distinct entity with its own state and behavior (a robot, a sensor, a map, a planner, a controller, a communication interface) is a class where appropriate, named in `PascalCase` (section 3.0). Its methods are `snake_case` and use the prefixes of section 2.
- A class that does not inherit from another class is declared without parentheses: `class FrontSeat:`, not `class FrontSeat():`. A class that does inherit names its base with the project's spacing: `class BodyErrorNode( Node ):`.
- Classes for similar entities expose the same public interface, so they are used the same way: `get_position()`, `set_position( ... )`, `update_position( dt )`.
- Pure mathematical building blocks (section 1.1) stay standalone functions when they need no object state. Do not introduce a class merely to group unrelated mathematical functions; a module already groups them.

**Constructors**

- Initialize every instance attribute in `__init__()`, so the full state of an object is visible in one place.
- Give constructor parameters descriptive names, explicit type annotations, and default values where a meaningful default exists.
- A constructor parameter has the same name as the attribute it sets, apart from the access prefix of the attribute:

  ```python
  def __init__( self, port : int = 8000, warp : float = 1.0 ) -> None:
      self.__port = port
      self.__warp = warp
  ```

- Do not use a mutable default argument (`[]`, `{}`, a NumPy array, or an object). Python evaluates a default once, when the function is defined, so every call would share one object. Use `None` and create the object in the body, or `field( default_factory = list )` in a data class.
- An attribute that cannot yet hold a meaningful value is initialized to `None`, with its type annotated: `self.__connection : socket.socket | None = None`.

**Encapsulation**

- Public attributes and methods use ordinary `snake_case`: `self.position`, `get_position()`.
- Non-public attributes and methods intended for use by subclasses use one leading underscore: `self._position`. This is a naming convention only ([PEP 8](https://peps.python.org/pep-0008/#method-names-and-instance-variables)); Python does nothing with it.
- Private implementation attributes and methods use two leading underscores: `self.__position`, `__parse_message()`. Inside a class `FrontSeat`, Python rewrites the name to `_FrontSeat__position` (name mangling), so a subclass or an outside caller does not reach it by accident and a subclass's own `__position` does not collide with it.
- Neither mechanism is enforced private or protected access in the C++ sense: the mangled name is still reachable. The prefixes state intent.
- **Project preference.** Using two leading underscores for every private implementation member follows the BWSI Sandshark front-seat implementation. It is not the general PEP 8 default, which recommends one leading underscore for non-public members and keeps two for avoiding name clashes with subclasses.
- **Why it matters in ROS 2.** A ROS 2 node subclasses `rclpy.node.Node`, which keeps its own state in attributes and methods of its own (single-underscore internals such as `self._parameters`, and public methods such as `create_timer`). A subclass attribute with the same name silently replaces the base class's, and the node then fails in ways unrelated to the line that caused it. For example, `self.create_timer = self.create_timer( 0.1, ... )` replaces the node's own `create_timer` method with a timer object. Two leading underscores make the name `_WaypointFollower__control_timer`, which cannot collide with anything in `Node`. This is a technical reason for the preference in node classes, beyond consistency.
- A class with behavior keeps its internal state private and exposes a deliberate public interface: `get_position()`, `set_position( position )`, `update_position( dt )`. Do not write getters and setters mechanically: add one only when callers need that access, and prefer an operation (`update_position`) to a raw setter where the state changes by a rule.
- A getter that returns a mutable object (a NumPy array, a list) returns a copy when the caller must not change the object's state through it.
- Plain data with no behavior is a data class with public attributes, the Python counterpart of a C++ `struct` (section 4.1):

  ```python
  from dataclasses import dataclass, field
  from enum import Enum


  class PathStatus( Enum ):
      FOUND         = "found"
      INVALID_START = "invalid_start"
      INVALID_GOAL  = "invalid_goal"


  @dataclass
  class PathResult:
      """The result of one plan: its status, the cells from start to goal, and the path's cost in meters."""

      status     : PathStatus
      cells      : list[ tuple[ int, int ] ] = field( default_factory = list )
      total_cost : float                     = float( "inf" )
  ```

- The rule against additional helpers (section 3, section 7) applies to private methods as well: write the methods a design calls for, not extra ones.

**Object composition and references**

- An object that needs another object receives it through its constructor (constructor dependency injection), or constructs it itself when it owns that responsibility. It does not reach for a global mutable object.
- A `FrontSeat` that owns its vehicle, its server, and its simulated field holds them as `self.__vehicle`, `self.__server`, and `self.__simulation_field`. Each constituent object is responsible for its own state and behavior.
- Use another object's public interface (`self.__vehicle.get_heading()`), never its name-mangled implementation attributes (`self.__vehicle._Sandshark__heading`).
- An object passed in to be shared (the map, the robot model) is named after the object (`map`, `robot`) and is used, not copied or replaced.

**Enumerations and state machines**

- A fixed set of named choices or states is an enumeration, not a set of string or integer constants and not a combination of `bool` flags. Python's `enum` module provides it ([Python documentation: `enum`](https://docs.python.org/3/library/enum.html)); the enumeration is `PascalCase` and its values are `UPPER_SNAKE_CASE` (section 3.0).
- Use `StrEnum` (Python 3.11 and later; ROS 2 Jazzy on Ubuntu 24.04 has Python 3.12) when the values also appear as text, in a ROS parameter, a log line, or a protocol message: each value is also a `str`, so it compares, formats, and logs as its text. Use `Enum` otherwise.
- Dispatch on an enumeration with `match`, the Python counterpart of the C++ `enum class` and `switch` of section 4.2:

  ```python
  from enum import StrEnum


  class TrackingMode( StrEnum ):
      TRACK_PATH              = "track_path"                 # drive toward the current waypoint
      ALIGN_FINAL_ORIENTATION = "align_final_orientation"    # at the final position: turn to the final yaw
      COMPLETE                = "complete"                   # final position and yaw reached: hold still


  match self.__mode:
      case TrackingMode.TRACK_PATH:
          ...
      case TrackingMode.ALIGN_FINAL_ORIENTATION:
          ...
      case TrackingMode.COMPLETE:
          ...
  ```

- A misspelt value is then an `AttributeError` where it is written, instead of a string that silently never matches, and the editor completes the values.
- Converting text to an enumeration, `TrackingMode( text )`, raises `ValueError` for text that names no value. That is Python's own behavior, not a check added by the code (section 3); whether to catch it and fall back to a default is the owner's decision.
- `bool` flags remain for independent yes-or-no facts (`is_connected`), as in section 4.2.

**Base classes**

- Use inheritance when several implementations share a meaningful common interface, such as several controllers or several planners.
- Where an abstract interface is needed, derive from `abc.ABC` and mark each method that implementations must provide with `@abstractmethod`; Python then refuses to create an object of a class that has not implemented them:

  ```python
  from abc import ABC, abstractmethod


  class Controller( ABC ):
      """Compute velocity commands toward a waypoint; each controller provides the same interface."""


      @abstractmethod
      def compute_velocity_commands( self, position : np.ndarray, heading : float, target : np.ndarray ) -> tuple[ float, float ]:
          """Return the forward speed in m/s and the turning rate in rad/s toward target."""
  ```

- Do not introduce abstract base classes or inheritance hierarchies where one class, or composition, suffices.

**Program execution**

- An executable Python program separates object construction from execution, in a `main()` function called from a module execution guard:

  ```python
  def main() -> None:
      """Create the front seat and run it."""


      front_seat = FrontSeat()


      front_seat.run()


  if __name__ == "__main__":
      main()
  ```

- An importable library module, such as a module of building blocks, needs no `main()` function.
- An object's primary execution loop is its `run()` method. Where it applies, organize the loop in the same stages as section 4.1, marked with section comments:

  1. Setup and initialization (before the loop).
  2. Read inputs or receive messages.
  3. Update the internal state.
  4. Produce outputs: transmit messages, log, or visualize.
  5. Repeat.

- In a ROS 2 node the executor is the loop (sections 4.1 and 6.1): the constructor is the setup stage, subscription callbacks are the input stage, and a timer callback runs the update and output stages. A node does not contain its own blocking `run()` loop.

### 3.7 Imports and file headers

- Group imports in the order [PEP 8](https://peps.python.org/pep-0008/#imports) gives, with one empty line between groups: Python standard-library imports, then third-party libraries (`numpy`, `matplotlib`, `rclpy` and ROS message packages), then project-specific imports. **Project preference:** within a group, plain `import` lines come before `from ... import` lines, each sorted alphabetically.
- Use the established library aliases: `import numpy as np` and `import matplotlib.pyplot as plt`.
- Import project classes explicitly, by name:

  ```python
  from buoy_field import BuoyField
  from sandshark import Sandshark
  from sandshark_interface import SandsharkServer
  ```

- Wildcard imports (`from module import *`) and imports inside functions remain prohibited (section 3).
- An executable Python script begins with `#!/usr/bin/env python3` (section 6.2.3 explains why ROS 2 needs it).
- Every Python file begins (after the shebang line, if there is one) with a module docstring in the following format: the creation date, a description of the module, and its authors ([PEP 257](https://peps.python.org/pep-0257/)). **Project preference**, following the BWSI Sandshark files:

  ```python
  #!/usr/bin/env python3
  """
  Created on Fri Nov 20 17:39:18 2026

  Translates the waypoint follower's Twist commands into ramped Go2 joystick inputs.

  @author: Corinne Belanger, Aidan Carrier
  """
  ```

  - `Created on` is the date and time the file was first created, in the format `Sat Jul 17 16:18:55 2021`. For an existing file it is the date of the commit that added it; it does not change when the file is edited.
  - The description is one or more paragraphs on what the module is for and how it fits in. Longer implementation context (usage lines, frames, related scripts) follows in further paragraphs of the same docstring.
  - `@author` lists the people who wrote the file, the original author first, separated by commas.
  - An empty package file (`__init__.py`) carries the same header, describing the package.
- Do not add a `# -*- coding: utf-8 -*-` declaration: Python 3 reads source files as UTF-8 by default ([PEP 3120](https://peps.python.org/pep-3120/)).

### 3.8 Vertical alignment

Vertical alignment (section 3, Layout) extends to multiline function calls and object construction. Align the argument names, the `=` signs, and the values in columns:

```python
self.__vehicle = Sandshark( latlon           = self.__datum,
                            depth            = 1.0,
                            speed_knots      = 0.0,
                            heading          = 0.0,
                            rudder_position  = 0.0,
                            engine_speed     = "STOP",
                            engine_direction = "AHEAD",
                            datum            = self.__datum )
```

Apply it wherever it improves readability:

- multiline function calls and constructor arguments, as above;
- dictionaries and configurations;
- related assignments;
- parameter declarations that wrap onto a second line, aligned under the first parameter.

```python
gains = { "heading_kp"    : 1.0,
          "distance_kp"   : 0.5,
          "forward_speed" : 0.2 }

current_time  = time.monotonic()
dt            = ( current_time - previous_time ) * warp
previous_time = current_time


def compute_heading_error( robot_x : float, robot_y : float, target_x : float, target_y : float,
                           robot_yaw : float ) -> float:
```

The project's spacing conventions stay in force throughout: spaces inside parentheses and brackets, spaces around the `=` of a keyword argument, spaces around the `:` of an annotation, and two empty lines between logical implementation groups. Do not replace them with standard PEP 8 whitespace formatting, which forbids most of them.

### 3.9 Class example

The example below combines sections 3.0 to 3.8 in one executable module. It is inspired by the BWSI Sandshark front seat, but uses this document's naming and formatting. The `Sandshark` and `SandsharkServer` methods it calls are illustrative interfaces, not the published BWSI code.

```python
#!/usr/bin/env python3
"""
Created on Tue Nov 24 18:32:17 2026

This is the front seat of a simulated Sandshark autonomous underwater vehicle.

The front seat receives commands from the back seat, drives the simulated vehicle, keeps a dead-reckoned position
estimate in a local ( east, north ) frame centred on a datum, and sends the vehicle's state back.

@author: Aidan Carrier
"""

import time
from enum import StrEnum

import numpy as np

from sandshark import Sandshark
from sandshark_interface import SandsharkServer


KNOTS_TO_METERS_PER_SECOND = 1852.0 / 3600.0   # 1 knot = 1 nautical mile (1852 m) per hour
UPDATE_PERIOD              = 0.1               # s of wall time between loop iterations


class CommandName( StrEnum ):
    HEADING = "HEADING"   # set the heading, degrees
    SPEED   = "SPEED"     # set the speed, knots
    STOP    = "STOP"      # end the run


def compute_dead_reckoning_position( position : np.ndarray, speed : float, heading : float, dt : float ) -> np.ndarray:
    """
    Compute the position after moving at a constant speed and heading.

    Parameters
    ----------
    position : array_like, shape (2,)
        Current position ( east, north ) in meters, relative to the datum.
    speed : float
        Speed through the water in meters per second.
    heading : float
        Compass heading in radians, clockwise from north.
    dt : float
        Time step in seconds.

    Returns
    -------
    ndarray, shape (2,)
        Position ( east, north ) in meters after dt.
    """


    # pseudo-code:
    # p_next = p + speed * dt * [ sin( heading ), cos( heading ) ]


    position = np.asarray( position, dtype = float )


    return position + speed * dt * np.array( [ np.sin( heading ), np.cos( heading ) ] )


class FrontSeat:
    """Run the front seat: receive commands, drive the simulated vehicle, estimate its position, and send its state."""


    def __init__( self, port : int = 8000, warp : float = 1.0, datum : tuple[ float, float ] = ( 42.3601, -71.0942 ) ) -> None:
        """
        Create the vehicle and the server, which the front seat owns.

        Parameters
        ----------
        port : int
            TCP port the back seat connects to.
        warp : float
            Simulation speed-up factor; 1 is real time.
        datum : tuple[ float, float ]
            ( latitude, longitude ) in degrees of the origin of the local ( east, north ) frame.
        """


        self.__port  = port
        self.__warp  = warp
        self.__datum = datum


        self.__vehicle = Sandshark( latlon           = self.__datum,
                                    depth            = 1.0,
                                    speed_knots      = 0.0,
                                    heading          = 0.0,
                                    rudder_position  = 0.0,
                                    engine_speed     = "STOP",
                                    engine_direction = "AHEAD",
                                    datum            = self.__datum )
        self.__server  = SandsharkServer( port = self.__port )


        self.__position   = np.zeros( 2 )   # dead-reckoned ( east, north ), m
        self.__is_running = False


    def get_position( self ) -> np.ndarray:
        """
        Get the dead-reckoned position.

        Returns
        -------
        ndarray, shape (2,)
            ( east, north ) in meters, relative to the datum; a copy, so the caller cannot change the estimate.
        """


        return self.__position.copy()


    def set_warp( self, warp : float ) -> None:
        """
        Set the simulation speed-up factor.

        Parameters
        ----------
        warp : float
            Speed-up factor; 1 is real time.
        """


        self.__warp = warp


    def is_running( self ) -> bool:
        """
        Determine whether the execution loop is running.

        Returns
        -------
        bool
            True between the start of run() and a STOP command.
        """


        return self.__is_running


    def update_position( self, dt : float ) -> None:
        """
        Advance the dead-reckoned position by one time step at the vehicle's speed and heading.

        Parameters
        ----------
        dt : float
            Time step in seconds of simulated time.
        """


        # pseudo-code:
        # speed   = vehicle speed in knots * KNOTS_TO_METERS_PER_SECOND
        # heading = radians( vehicle heading in degrees )
        # p       = compute_dead_reckoning_position( p, speed, heading, dt )


        speed   = self.__vehicle.get_speed_knots() * KNOTS_TO_METERS_PER_SECOND
        heading = np.radians( self.__vehicle.get_heading() )


        self.__position = compute_dead_reckoning_position( self.__position, speed, heading, dt )


    def run( self ) -> None:
        """Run the front seat until the back seat sends STOP."""


        # setup: start the server and the clock
        self.__server.start()
        self.__is_running = True
        previous_time     = time.monotonic()


        while self.__is_running:

            # read inputs: one command from the back seat, if any
            message = self.__server.receive_message()
            if message is not None:
                self.__apply_command( message )


            # update: the simulated vehicle and the position estimate
            current_time  = time.monotonic()
            dt            = ( current_time - previous_time ) * self.__warp
            previous_time = current_time

            self.__vehicle.update_state( dt )
            self.update_position( dt )


            # output: the state to the back seat
            self.__send_state()


            # repeat
            time.sleep( UPDATE_PERIOD )


        self.__server.stop()

        print( f"Front seat stopped at ( {self.__position[ 0 ]:.1f}, {self.__position[ 1 ]:.1f} ) m from the datum" )


    def __parse_command( self, message : str ) -> tuple[ CommandName, float ]:
        """
        Parse one back-seat command.

        Parameters
        ----------
        message : str
            Command text "NAME,VALUE": "HEADING,90" (degrees), "SPEED,2.5" (knots), or "STOP" (no value).

        Returns
        -------
        tuple[ CommandName, float ]
            Command name and value; the value is 0 for a command without one. A name that is not a CommandName raises
            ValueError (from CommandName).
        """


        fields = message.strip().split( "," )


        return CommandName( fields[ 0 ] ), float( fields[ 1 ] ) if len( fields ) > 1 else 0.0


    def __apply_command( self, message : str ) -> None:
        """
        Apply one back-seat command to the vehicle.

        Parameters
        ----------
        message : str
            Command text, as for __parse_command.
        """


        name, value = self.__parse_command( message )


        match name:
            case CommandName.HEADING:
                self.__vehicle.set_heading( value )
            case CommandName.SPEED:
                self.__vehicle.set_speed_knots( value )
            case CommandName.STOP:
                self.__is_running = False


    def __send_state( self ) -> None:
        """Send the vehicle's heading (degrees), speed (knots), and dead-reckoned position (m) to the back seat."""


        east, north = self.__position


        self.__server.send_message( f"STATE,{self.__vehicle.get_heading():.1f},{self.__vehicle.get_speed_knots():.2f},{east:.2f},{north:.2f}" )


def main() -> None:
    """Create the front seat and run it."""


    front_seat = FrontSeat( port = 8000, warp = 1.0 )


    front_seat.run()


if __name__ == "__main__":
    main()
```

What the example shows: `FrontSeat`, the `CommandName` enumeration, and the constants follow section 3.0, and commands are dispatched with `match` (section 3.6); `compute_dead_reckoning_position` is a standalone building block with its pseudocode (section 1.1), and `update_position` is a higher-level method that calls it; the constructor sets every attribute, with parameter names matching the private attributes; the vehicle and the server are composed, owned objects reached only through their public interfaces; `get_position`, `set_warp`, and `is_running` are the deliberate public interface; `__parse_command`, `__apply_command`, and `__send_state` are private; `run()` follows the loop stages; and `main()` separates construction from execution. It has no assertions, checks, or exception handlers (section 3).

### 3.10 References

The sources for the Python conventions. Where they disagree with this document's layout rules (spacing, alignment, blank lines, double-underscore private members), this document governs.

- [PEP 8: Style Guide for Python Code](https://peps.python.org/pep-0008/): naming conventions, imports, and method and instance variable names
- [PEP 257: Docstring Conventions](https://peps.python.org/pep-0257/): module, class, and function docstrings
- [PEP 3120: Using UTF-8 as the default source encoding](https://peps.python.org/pep-3120/)
- [GeeksforGeeks: PEP 8 coding style guide for Python](https://www.geeksforgeeks.org/python/pep-8-coding-style-guide-python/)
- [Python tutorial: private variables and name mangling](https://docs.python.org/3/tutorial/classes.html#private-variables)
- [Python documentation: `abc`](https://docs.python.org/3/library/abc.html) and [`dataclasses`](https://docs.python.org/3/library/dataclasses.html)

---

## 4. C++ format

The C++ format mirrors the Python format as closely as the language allows, so that code in either language reads the same way. The same function types (section 1) and prefixes (section 2) apply. Names follow the C++ case structure below, so a Python function `compute_step_cost` is `computeStepCost` in C++: the same words and prefix, in the other case.

### 4.0 Case structure

Follow the case structure of the AStarTileMap repository (`core/`):

| Kind | Case | Example |
|---|---|---|
| Files (`.hpp`, `.cpp`) | `CamelCase`, named after the class or module they hold | `PlanningGrid.hpp`, `AStar.cpp` |
| Classes, structs, enums | `CamelCase` | `class PlanningGrid`, `struct PathResult`, `enum class PlanStatus` |
| Enum values | `CamelCase` | `PlanStatus::Found`, `PlanStatus::StartNotWalkable` |
| Functions and member functions | `camelCase`, starting with the section 2 prefix | `computeStepCost()`, `getNeighbours()`, `solveAStar()` |
| Callbacks | `camelCase`, ending in `Callback` (section 2.3) | `goalPoseCallback()`, `updateMapCallback()` |
| Variables, parameters, members | `camelCase` | `lethalCost`, `fromCell`, `minimumCost` |
| Compile-time constants (`constexpr`) | `UPPER_SNAKE_CASE` | `DEFAULT_MAP_SIZE` |
| Namespaces, folders | lowercase `snake_case` | `namespace path_planner`, `include/path_planner/` |

- Established mathematical notation keeps its case (`T_sb`, `P`, `K`), as in section 2.
- ROS names stay lowercase `snake_case` (section 6.2.1): packages, executables, nodes, topics, parameters and frames. A ROS parameter `lethal_cost` is read into a C++ member `lethalCost`.

**Declarations and types**

- Use Eigen for vectors and matrices. Place all `#include` directives at the top of the file, and never use `using namespace`.
- Declare every function and class in a header (`.hpp`, starting with `#pragma once`) and define it in a source file (`.cpp`) of the same name. The header holds the declarations, structs, enums, and Doxygen blocks, so it reads as the interface. The source file includes its own header and holds the bodies, with the pseudocode. A class is declared in the header with its members, and its member functions are defined in the source file as `ClassName::functionName`.
- Only templates, which the compiler needs in full wherever they are used, are defined in a header. A function defined in a header must be marked `inline`, otherwise including the header from two source files breaks the one-definition rule.
- Write the type of every parameter and the return type explicitly. Pass matrices by `const` reference and return by value. Use `double` precision. Avoid `auto` except where a type is genuinely unwieldy.

**Documentation**

- Document each function with a Doxygen block (`/** ... */`) directly above the signature, with no empty line between the block and the signature: a concise summary, then `@param` for every parameter and `@return`, stating shape, physical units, and conventions. This takes the place of the Python docstring.
- Include an `@throws` if it throws an error, with a description of what it throws and why.
- The block belongs on the declaration in the header, because that is where hover documentation is read from. The definition in the source file omits it.

**Body layout**

- Inside the body, leave **two empty lines** after the opening brace, then the concise mathematical pseudocode in `//` comments, then **two empty lines**, then the implementation. Leave **two empty lines** between logical implementation groups and before the final `return`.
- Use four-space indentation, with spaces inside parentheses and around operators (`computeBodyErrorTransform( T_sb, T_sd )`), and align declarations vertically as much as possible.
- Implement the mathematics directly. An explicit `.inverse()` is preferred to a solve, with the robust alternative recorded in the pseudocode comment (`// robust alternative: A.partialPivLu().solve( b )`). A plain `for` loop is acceptable where the pseudocode is a sum or product over an index.

**Checks, comments, and helpers**

- Do not add assertions, checks, or exceptions unless explicitly requested.
- Preserve existing comments and the blank-line rules of section 3.1 (print statements, comments, and doc blocks are separated from adjacent code by at least one empty line).
- Do not create additional helpers unless requested.

The declaration, in `Transforms.hpp`:

```cpp
#pragma once
#include <Eigen/Dense>


/**
 * Compute the body-frame error transform.
 *
 * @param T_sb  Eigen::Matrix4d : Current end-effector pose, shape (4, 4).
 * @param T_sd  Eigen::Matrix4d : Desired end-effector pose, shape (4, 4).
 * @return      Eigen::Matrix4d : Body-frame error transform, shape (4, 4).
 */
Eigen::Matrix4d computeBodyErrorTransform( const Eigen::Matrix4d & T_sb,
                                           const Eigen::Matrix4d & T_sd );
```

The definition, in `Transforms.cpp`:

```cpp
#include "Transforms.hpp"


Eigen::Matrix4d computeBodyErrorTransform( const Eigen::Matrix4d & T_sb,
                                           const Eigen::Matrix4d & T_sd )
{


    // pseudo-code:
    // T_bd = inverse( T_sb ) * T_sd
    //
    // robust alternative: T_sb.partialPivLu().solve( T_sd )


    return T_sb.inverse() * T_sd;
}
```

### 4.1 Classes and program structure

**One class per object**

- Each thing in the program (a robot, a sensor, a map, a planner) is its own class, named in `CamelCase` (as in section 6.2.1),
  declared in a `.hpp` and defined in a `.cpp`. Member functions are `camelCase` and use the prefixes of section 2.
- Classes for similar things share the same interface, so they are used the same way: `getPosition()`, `setPosition( ... )`,
  `updatePosition( dt )`, `renderFootprint( ... )`.
- A getter's name states exactly what it returns: `getBounds()` returns a bounding box, `getPosition()` a position.

**Data and access**

- Plain data with no behavior is a `struct` with public members, for example
  `struct PlannerParameters { double lethalCost; double costWeight; };`.
- A class with behavior keeps its data `private` and exposes it only through `get_` and `set_` member functions (section 2.1).
- Values that describe one thing are grouped, in a `struct` or, for numeric quantities, an Eigen vector
  (`Eigen::Vector2d position`, not separate `x` and `y`). Numbered variables (`leg1_force`, `leg2_force`) and parallel
  arrays indexed by the same counter (`footX[ i ]`, `footY[ i ]`) are not used; use a `std::vector` of the struct.

**References between objects**

- An object that needs a shared object (the map, the robot model, the planner) receives a pointer to it in its constructor
  and keeps it, instead of using a global. The pointer is named after the object (`map`, `robot`, `planner`) and is
  non-owning: it is never deleted through it.
- The owner holds objects by value, in a `std::vector`, or in a `std::unique_ptr`. Raw `new` and `delete` are not used.

**Base classes**

- Classes that share an interface (several planners, several controllers) derive from an abstract base class that declares
  it with pure virtual functions, `virtual PathResult solvePath( const PlanningGrid & grid ) = 0;`. Each implementation is
  marked `override`, and the base class has a `virtual` destructor.
- Constructor parameters have the same names as the members they set, assigned with `this->name = name;`. A default
  constructor delegates to the full one with default values: `Planner() : Planner( PlannerParameters() ) {}`.

**Program structure**

- `main()` is a higher-level function (section 1.2): it creates the objects, then runs the loop. In a console program or
  tool, each loop iteration is the same fixed sequence, marked with section comments:

  ```cpp
  // setup: create objects
  while ( running )
  {
      // read inputs
      // update
      // output: log, publish, draw
  }
  ```

  Each stage may be a call, `updateState( ... )` and `renderMap( ... )`, with the loop itself in a `run` function.
- In a ROS 2 node the executor is the loop. The constructor is the setup stage (parameters, publishers, subscriptions,
  timers), subscription callbacks are the input stage and only store what arrived, and a timer callback runs the update
  and output stages (section 6.1).

**Comments**

- Comments that explain from first principles are encouraged (section 7). When a value is changed, a short inline note may
  record the previous value and the reason (`// was <= (testing)`). Commented-out experiments may remain during
  development; only the owner removes them.

### 4.2 Optional conventions

- **State machines.** A program with modes uses `enum class RobotMode { Idle, Planning, Following };` and a `switch` (in Python, an `Enum` and `match`, section 3.6),
  instead of several `bool` flags combined in conditions. `bool` flags are kept for independent yes/no facts.
- **Range-based `for`** (`for ( const Waypoint & waypoint : waypoints )`) where the pseudocode iterates over the elements,
  and an indexed `for` where it uses the index.
- **The conditional operator** `?:` for a single two-way choice. A chain of several becomes `if` / `else if`.
- **Overloading** (one name for several parameter types) only where no Python counterpart must share the name, since
  Python has none.
- **`std::this_thread::sleep_for`** for pauses in console programs only, never in a real-time or ROS loop (use timers there).

---

### Cite the equation or algorithm before pseudocode

For a mathematical building block or a substantive algorithm, place a compact reference comment immediately above the `pseudo-code:` header, in the same comment block. Give the stable ID and, when known, the section title and number in the project's equation reference. Use `§1.1` only for a verified section number; use `Eq. (…)` only when the exact number is known for the cited edition. The ID is authoritative if the reference is renumbered. Cite the specific variant, not a nearby formula. For orchestration, predicates, or launch behavior, cite an algorithm/contract section or the companion when no equation applies. Mark missing references explicitly rather than inventing anchors or numbers.

```cpp
// Equation reference: Desired joint acceleration | eq:wbc-joint-rate-difference
// pseudo-code:
//     qddot_des = (qdot_des - qdot_prev) / (t - t_prev)
```

Use the same placement with `#` comments in Python. This does not change the existing blank-line or function-body layout.

On the next comment line, cite the companion's repository-relative Markdown file and stable block anchor (for example, `package/pseudocode/File.md#named-step`). The companion links back to this source file and qualified function. Verify that both directions refer to the same formula or algorithm variant, and mark a missing link rather than inventing one.

## 5. Keeping IntelliSense working

The formats above are designed so that hover documentation, signature help, and completion work in both languages. The two languages place the documentation differently, but each placement is the one its tooling reads.

| Requirement | Python | C++ |
|---|---|---|
| Where the documentation lives | The docstring is the first statement in the function body, directly after the `def` line. Nothing, not even a comment, comes before it. | The Doxygen block sits directly above the declaration, with no empty line between. |
| Parameter and return types | Every parameter and the return type annotated. Use `tuple[ np.ndarray, np.ndarray ]`, never a bare `tuple`, so the element types are visible (Python 3.9 or later; otherwise `typing.Tuple`). | Explicit types in the signature. Fixed-size Eigen types (`Eigen::Matrix4d`) carry the shape in the type, while dynamic sizes use `Eigen::MatrixXd` and state the shape in `@param`. |
| Shapes and units | Stated in the docstring, because `np.ndarray` does not carry them. | Stated in `@param` and `@return` when the size is dynamic. |
| Local types | Annotated parameters keep their declared type after `np.asarray` rebinding. | Avoid `auto` for Eigen results, since it captures an expression template instead of a matrix, which breaks completion and can leave a dangling reference. |
| Imports and includes | At the top of the file, never inside a function, and no wildcard imports. | `#include` at the top, with no `using namespace`, so completion lists show qualified names. |
| Pseudocode and spacing | Placed after the docstring, so it never interferes with it. | Placed inside the body after the opening brace, so it never interferes with the block above the signature. |

Keep the Python and C++ names (the same words, each in its language's case: `compute_step_cost` and `computeStepCost`), parameter order, and docstring wording identical for the same function, so that hovering in either language gives the same description.

---

## 6. ROS 2

Follow the official ROS 2 conventions and the documentation of one pinned distribution (for example Humble or Jazzy) for the whole project. Check every example against that distribution, because behavior and style guidance differ between releases.

> **Precedence.** Where a ROS convention and the formatting rules of sections 3 and 4 conflict, the formatting rules govern code layout, and the ROS convention governs ROS names, interfaces, and structure.

### 6.1 Architecture: a thin ROS layer over a pure core

- Building blocks and higher-level functions (sections 1 to 4) never import or include ROS. They contain no `rclpy`, `rclcpp`, message types, clocks, or loggers, and they operate on plain arrays and Eigen matrices. This keeps them testable without ROS, identical in simulation, on a bag file, and on hardware, and faithful to the pseudocode.
- A node is a thin wrapper. A callback converts the incoming message to arrays or core types with a `convert_` function, calls the core functions, and publishes the result (converted back with a `convert_` function). A callback contains no mathematics. The `convert_` functions live in the node's layer, since they include message types.
- A subscription callback that only stores what arrived still converts first: it reads no individual message fields and does no arithmetic itself, but calls one `convert_` function and stores its result.

  ```python
  # instead of reading fields and computing in the callback
  def odometry_callback( self, message : Odometry ) -> None:
      orientation      = message.pose.pose.orientation
      self.__robot_yaw = compute_yaw( orientation.x, orientation.y, orientation.z, orientation.w )

  # convert, then store
  def odometry_callback( self, message : Odometry ) -> None:
      self.__robot_x, self.__robot_y, self.__robot_yaw = convert_odometry_message_to_pose( message )
  ```

  The conversion can then be unit-tested without ROS running, and every node that reads that message uses the same function. A conversion between two representations of the same quantity on the robot's plane, such as an orientation quaternion to a yaw angle, still counts as a conversion; the `convert_` function calls the `compute_` building block for the formula (a hybrid, section 1.3) rather than writing it again.
- Callbacks stay short and non-blocking. Heavy computation runs on a timer or its own callback group, never inside a subscription callback that must keep up with a sensor.
- One node has one responsibility, matching one block of the data flow diagram.

### 6.2 Packages and files

#### 6.2.1 Layout, naming, and language

One package per cohesive component. Keep the core library, the node wrappers, the launch files, the parameter files, and the tests in clearly separated directories:

```
package_name/
    package.xml
    setup.py or CMakeLists.txt
    package_name/        core functions (Python) or include/ and src/ (C++)
    launch/
    config/
    test/
```

- Packages, nodes, topics, services, actions, parameters, and frame names are lowercase `snake_case`. Class names are `CamelCase` (upper camel case, called `PascalCase` in section 3.0), as the ROS 2 style guide specifies. Inside C++ code, names follow section 4.0; inside Python code, section 3.0. C++ headers use `.hpp` and sources use `.cpp`, named in `CamelCase` (section 4.0).
- In code, keep every ROS object a node creates in an attribute named for its role, `<topic or purpose>_<kind>`, so that a node with several of them stays unambiguous:

  | Kind | Python attribute | C++ member | For |
  |---|---|---|---|
  | Publisher | `self.__cmd_vel_publisher` | `cmdVelPublisher` | topic `cmd_vel` |
  | Subscription | `self.__odometry_subscription` | `odometrySubscription` | topic `odometry` |
  | Timer | `self.__control_timer` | `controlTimer` | the control loop |
  | Service server | `self.__plan_path_service` | `planPathService` | service `plan_path` |
  | Service client | `self.__plan_path_client` | `planPathClient` | service `plan_path` |
  | Action server or client | `self.__follow_path_action_server`, `self.__follow_path_action_client` | `followPathActionServer`, `followPathActionClient` | action `follow_path` |

  The `<topic or purpose>` part uses the topic's last name component in full words (`odometry` for `model/robot/odometry`). Its callback follows section 2.3 (`odometry_callback`, `control_timer_callback`). Bare names such as `publisher`, `subscriber`, or `timer` are not used, and `subscription` is the kind's name, not `subscriber`, as in rclpy and rclcpp.
- Target the language versions of the pinned distribution (C++17 for current releases, and Python 3). Keep lines within 100 characters where the formatting rules of sections 3 and 4 allow.
- Put custom messages, services, and actions in a separate `package_name_interfaces` package, and use standard types (`geometry_msgs`, `sensor_msgs`, `nav_msgs`, `tf2_msgs`) before defining new ones.

#### 6.2.2 Package types

Choose one of three package types, according to the languages the package contains. Prefer a single-language package, and use the mixed type only when one package genuinely needs both languages and the two parts are tightly coupled. Otherwise split the languages into separate packages.

| | Pure Python | Pure C++ | Mixed Python and C++ |
|---|---|---|---|
| Create | `ros2 pkg create package_name --build-type ament_python` | `ros2 pkg create package_name --build-type ament_cmake` | `ros2 pkg create package_name --build-type ament_cmake` |
| Build files | `setup.py` and `setup.cfg` | `CMakeLists.txt` | `CMakeLists.txt` only (no `setup.py` or `setup.cfg`) |
| Buildtool dependency | `ament_python` | `ament_cmake` | `ament_cmake` and `ament_cmake_python` |
| Client library | `rclpy` | `rclcpp` | `rclcpp` and `rclpy` |
| Executables | `console_scripts` entry points | `install( TARGETS ... DESTINATION lib/${PROJECT_NAME} )` | C++ with `install( TARGETS ... )`, Python scripts with `install( PROGRAMS ... )` |

C++ headers go in `include/package_name/` and sources in `src/`.

#### 6.2.3 Mixed Python and C++ packages

This follows [the Robotics Backend guide](https://roboticsbackend.com/ros2-package-for-both-python-and-cpp-nodes/). Create the package with `--build-type ament_cmake` and let CMake install the Python parts through `ament_cmake_python`. Use `ament_cmake_python`, not `ament_python`. The layout is:

```
package_name/
    CMakeLists.txt
    package.xml
    package_name/            Python module folder, with an empty __init__.py
        __init__.py
        core.py
    scripts/                 Python node scripts
        py_node.py
    include/package_name/    C++ headers
    src/                     C++ sources, each node with a main()
```

In `package.xml`, declare both build tools and both client libraries:

```xml
<buildtool_depend>ament_cmake</buildtool_depend>
<buildtool_depend>ament_cmake_python</buildtool_depend>
<depend>rclcpp</depend>
<depend>rclpy</depend>
```

In `CMakeLists.txt`, add the following before `ament_package()`:

```cmake
find_package( ament_cmake_python REQUIRED )
find_package( rclcpp REQUIRED )
find_package( rclpy REQUIRED )

include_directories( include )
add_executable( cpp_executable src/cpp_node.cpp )
ament_target_dependencies( cpp_executable rclcpp )
install( TARGETS cpp_executable DESTINATION lib/${PROJECT_NAME} )

ament_python_install_package( ${PROJECT_NAME} )
install( PROGRAMS scripts/py_node.py DESTINATION lib/${PROJECT_NAME} )
```

- Each Python script begins with `#!/usr/bin/env python3`, without which `ros2 run` and launch files fail, and is made executable with `chmod +x`. The executable bit is required when building with `--symlink-install`, otherwise `ros2 run` reports that no executable was found.
- The core library in the module folder is then imported as `from package_name.core import ...`.
- Build with `colcon build --packages-select package_name`, and run with `ros2 run package_name cpp_executable` and `ros2 run package_name py_node.py`. The Python scripts are launched with their `.py` extension in this layout.

#### 6.2.4 `package.xml` and `rosdep`

Populate `package.xml` completely, so that `rosdep` can install every dependency on a clean machine with `rosdep install --from-paths src --ignore-src -r -y`.

- Use package format 3, and fill in the name, version, description, maintainer, and license.
- Declare every package the code imports or includes, in the correct tag:

| Tag | Use |
|---|---|
| `<buildtool_depend>` | The build tool (`ament_cmake`, `ament_python`). |
| `<build_depend>` | Compile-time needs. |
| `<exec_depend>` | Run-time needs. |
| `<depend>` | Needed for both. This is the usual case for `rclcpp`, message packages, and `eigen`. |
| `<test_depend>` | Test-only packages (`ament_lint_auto`, `ament_lint_common`, `python3-pytest`). |

- Include `<export><build_type>` so the build system is identified.
- Use `rosdep` keys, not pip or CMake names. For example, use `python3-numpy` for NumPy and `eigen` for Eigen. A dependency written under a name that `rosdep` cannot resolve is skipped silently or fails the install.
- Check each key before committing it with `rosdep resolve <key>`, and run `rosdep check --from-paths src --ignore-src` after editing. Do the same for Pinocchio and any other library, since the key and its availability depend on the distribution.
- Avoid a dependency that is only available through pip. If one is unavoidable, add a custom `rosdep` rule for it and document it in the repository, so the install stays one command.
- Keep `package.xml` in step with the code. A new `import` or `#include` of a package means a new dependency tag in the same commit.

### 6.3 Frames, units, and time

- Follow REP 103 (standard units and coordinate conventions): SI units throughout (meters, radians, seconds, kilograms), right-handed frames, and body frames with x forward, y left, and z up. Camera optical frames use z forward, x right, and y down. State the frame in every docstring or `@param`.
- Follow [REP 105](https://reps.openrobotics.org/rep-0105/) for the frame tree: `map` is the parent of `odom`, and `odom` is the parent of `base_link`. A frame has exactly one parent. The `odom` frame is continuous but drifts, so use it for local quantities such as the elevation map. The `map` frame can jump, and the global estimator publishes `map` to `odom`, while the odometry source publishes `odom` to `base_link`. Every sensor frame needs a transform to `base_link`.
- Every stamped message carries a correct `header.stamp` and `header.frame_id`. Fill covariance fields (for example the 6 by 6 pose covariance) honestly, because downstream filters and maps consume them.
- Use the node clock (`self.get_clock().now()` in Python, `this->now()` in C++), never the wall clock, so that simulation and bag replay work. Every node exposes `use_sim_time`. Record with `ros2 bag record` and replay with `ros2 bag play --clock`. Synchronize sensor streams by message timestamp (`message_filters`), not by arrival order.

### 6.4 Quality of service

- Set the quality of service explicitly on every publisher and subscriber. Do not rely on defaults.
- Sensor streams use the sensor-data profile: best effort reliability, keep last history, volatile durability. A best-effort publisher does not match a reliable subscriber, so subscribe to sensor topics with a compatible profile. In Python this is `qos_profile_sensor_data`, and in C++ it is `rclcpp::SensorDataQoS()`.
- Commands, waypoints, and other messages that must not be lost use reliable reliability. Data that late joiners need (a static map, a goal) uses transient local durability.
- Choose the history depth from the sensor rate and how many frames can be dropped, and state the reason in a comment.

### 6.5 Parameters, launch, and configuration

- Declare every parameter with a default value and a descriptor (description, type, and range where meaningful). Read parameters once at startup, and use a parameter callback only when a value must change at runtime. No magic numbers in a node.
- Write each parameter's default as a module-level constant named `DEFAULT_<PARAMETER_NAME>`, with its unit and the reason for its value in a comment, and pass the constant to `declare_parameter`:

  ```python
  DEFAULT_CONTROL_PERIOD = 0.1   # s: the follower's 10 Hz control rate


  self.__control_period = self.declare_parameter( "control_period", DEFAULT_CONTROL_PERIOD, ParameterDescriptor( description = "Time between control steps, s." ) ).value
  ```

  Every default then has a name, a unit, and a reason in one place at the top of the file, and other code refers to the constant instead of repeating the number. The constant is only the fallback: the values in use belong in `config/*.yaml` (below). In C++ the constant is `constexpr` and `UPPER_SNAKE_CASE` (section 4.0).
- Keep parameter values in YAML files in `config/`, loaded by the launch file, and not in the code.
- Write launch files in Python. Declare launch arguments for everything a user may change (`use_sim_time`, configuration file path, namespace), and use remappings and namespaces. Topic names in code are relative, with no leading slash, so a node can be remapped without editing it.

#### 6.5.1 File names: launch files, parameter files and configs

Every name is lowercase `snake_case` built from full words, in a fixed order, so that a directory listing sorts related
files together and a name says what runs and on which inputs. Two abbreviations are allowed: `gt` (simulator ground
truth) and `cupy` (the CuPy elevation mapper). **Exemption:** a file whose name a third-party package expects or ships
keeps its upstream name, even when it is copied or overlaid here. Examples: `core_param.yaml`, `gait.info`, `task.info`,
`gui.config`, a vendored package's `config/*.yaml`, a controller manager's `<robot>.yaml`. Existing files keep their names
until a task renames them, and a rename keeps the old entry point working or archives it (`launch/archive/`).

**Launch files** end in `.launch.py`. Name them

    <robot>_<scenario>_<activity>[_<height source>_height_<odom source>_odom].launch.py

- `<robot>`: the robot model, for example `go2`. Omit it in a package that serves one robot only.
- `<scenario>`: the world or test, for example `rough`, `square`, `forward_stair`, `terrain_course`, `sensors`.
- `<activity>`: what the robot does, for example `trot`, `test`, `mapping`, `planner`.
- The source qualifiers are used only when a launch fixes a control input, always in the order height, then odometry.
  The sources are `gt`, `estimated` (the project state estimator) and `cupy`. Example:
  `go2_rough_trot_gt_height_estimated_odom.launch.py`.
- The controller stack is a value in the launch's config, not part of the file name, unless one launch exists per stack.
  Its value is one of `legubiao` (stock), `hybrid` (Legubiao with the project's external swing chain) or `custom` (the
  project estimator, locomotion, MPC and WBC).

**Launch configs** (one params file holding the launch's own block plus a block per node) share the launch's stem:

    config/<launch stem>.yaml                the default the launch loads
    config/<launch stem>_<preset>.yaml       a named preset of the same launch (flat, gentle, rough, single_board, stage_1)
    config/<launch stem>[_<preset>]_gui.config    its Gazebo GUI layout, when it needs its own camera
    config/<launch stem>.rviz                its RViz layout

A preset name is a noun or adjective describing the terrain or stage, never a date or a run tag. Generated configs
follow the same rule and say in their header which script wrote them.

**ROS parameter files** (one node's `ros__parameters`, loaded on top of a package default):

- Inside a package: `config/<node name>.yaml`, whose top key equals the node name. A package's commissioning or limit
  file is `config/<node name>_commissioning.yaml`.
- An overlay for one context: `config/<robot>_<node name>_<context>.yaml`, for example
  `go2_foothold_planner_gt_odom.yaml`. `<context>` names the input or situation it adapts to, not the run that used it.
- Controller bringup profiles are folders `config/profiles/<purpose>_<description>/`, where `<purpose>` is `sim`, `diag`
  (a simulation diagnostic that may use ground truth for control) or `hw`. The files inside keep the names their
  packages load (`mpc.yaml`, `wbc.yaml`, ...).

**Plain YAML configs** (data read by a script or launch helper, not ROS parameters) are named for their content as a
noun phrase, `<subject>_<content>.yaml`, for example `bag_topics.yaml` or `go2_terrain_course_zones.yaml`. Keep them
next to their reader (`config/`, or `meshes/` for world data), and start each with a comment naming that reader.

**Worlds and generated assets**: `worlds/<robot>_<terrain>.sdf`, generated by `worlds/make_<terrain>.py`, with assets
`worlds/meshes/<robot>_<terrain>.<ext>` and data `worlds/meshes/<robot>_<terrain>_<content>.<ext>` (for example
`_heights.npz`, `_zones.yaml`).

### 6.6 Composable and lifecycle nodes

Write nodes as composable nodes wherever possible, and migrate existing standalone-executable nodes to composable nodes when possible.

- A composable node is a class derived from `rclcpp::Node` whose constructor takes `const rclcpp::NodeOptions &`, registered with `RCLCPP_COMPONENTS_REGISTER_NODE` and built as a shared library through `rclcpp_components` (add `rclcpp_components` to `package.xml`). In `CMakeLists.txt` this is `rclcpp_components_register_node( target PLUGIN "package_name::NodeClass" EXECUTABLE node_name )`.
- Launch such nodes in a component container with `ComposableNodeContainer` and `ComposableNode`.
- Several composable nodes in one container communicate without serialization or copying when intra-process communication is enabled and messages are published as `std::unique_ptr`. This matters most for high-bandwidth streams such as point clouds and images.
- The standalone executable remains a thin `main()` that instantiates the same class, for debugging.
- Composition is a C++ capability. To my knowledge, a Python node cannot be loaded as a composable node in the Humble and Jazzy releases, so put high-bandwidth and latency-sensitive nodes in C++ as composable nodes, and keep Python for prototypes and low-rate nodes. Verify this against the pinned distribution.
- Use lifecycle nodes for components that need an explicit configure and activate sequence.

### 6.7 Logging

- Use the node logger and never `print` inside a node: `self.get_logger().info( f"..." )` in Python and `RCLCPP_INFO( get_logger(), "..." )` in C++. Use the throttled variants for messages in high-rate callbacks.
- The blank-line and f-string rules of section 3.1 apply to logger calls as they do to `print`. Standalone scripts outside nodes still use `print`.

### 6.8 Node example

```python
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

from package_name.core import compute_body_error_transform
from package_name.conversions import convert_pose_message_to_transform   # node layer: it reads a message type


class BodyErrorNode( Node ):

    def __init__( self ) -> None:
        super().__init__( "body_error_node" )


        self.declare_parameter( "desired_pose_topic", "desired_pose", ParameterDescriptor( description = "Topic carrying the desired end-effector pose." ) )
        self.declare_parameter( "current_pose_topic", "current_pose", ParameterDescriptor( description = "Topic carrying the current end-effector pose." ) )


        self.__T_sd = None


        self.__desired_pose_subscription = self.create_subscription( PoseStamped, self.get_parameter( "desired_pose_topic" ).value, self.desired_pose_callback, 10 )
        self.__current_pose_subscription = self.create_subscription( PoseStamped, self.get_parameter( "current_pose_topic" ).value, self.current_pose_callback, 10 )


    def desired_pose_callback( self, message : PoseStamped ) -> None:
        self.__T_sd = convert_pose_message_to_transform( message )


    def current_pose_callback( self, message : PoseStamped ) -> None:
        if not self.__has_desired_pose():
            return


        T_sb = convert_pose_message_to_transform( message )
        T_bd = compute_body_error_transform( T_sb, self.__T_sd )


        self.get_logger().info( f"Body error translation norm: {np.linalg.norm( T_bd[ : 3, 3 ] ):.3f} m" )


    def __has_desired_pose( self ) -> bool:
        return self.__T_sd is not None
```

The mathematics lives in `package_name.core`, which has no ROS imports. The node only converts, calls, and logs.

### 6.9 Build, test, and lint

- Build with `colcon` using `ament_python` or `ament_cmake`. Add `ament_lint_auto` to the test dependencies.
- Unit-test every building block directly (`pytest` for Python, `gtest` for C++), with no ROS running. Test nodes separately with launch tests.
- The default linters (`ament_flake8`, `ament_cpplint`, `ament_uncrustify`) will reject this project's layout: spaces inside parentheses, aligned columns, spaces around keyword equals, and two blank lines inside a function. Do not reformat the code to satisfy them. Run each linter once and configure it to ignore only the specific rules it reports for this style (for `flake8` these are likely `E201`, `E202`, `E203`, `E221`, `E222`, `E241`, `E251`, `E303`, and possibly `E501`), and keep every other rule enabled.

### 6.10 References

The sources for this section. Where they disagree with sections 3 and 4 on code layout, sections 3 and 4 govern (see the
precedence note at the top of section 6).

**Packages and project conventions**

- [Creating your first ROS 2 package (Jazzy tutorial)](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html): `ros2 pkg create`, the package layout, and `package.xml`
- [Robotics Backend guide to mixed Python and C++ packages](https://roboticsbackend.com/ros2-package-for-both-python-and-cpp-nodes/): section 6.2.3
- [ROS 2 developer guide (Jazzy)](https://docs.ros.org/en/jazzy/The-ROS2-Project/Contributing/Developer-Guide.html): versioning, testing, documentation, and package quality
- [ROS 2 code style and language versions](https://docs.ros.org/en/jazzy/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html)
- [ROS 2 Cookbook](https://fer.gs/ros2_cookbook/): short, practical recipes (parameters, QoS, TF, launch, rosbag, CMake)

**Frames, communication, and navigation**

- [REP 105](https://reps.openrobotics.org/rep-0105/)
- [ROS 2 quality of service settings](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
- [Nav2 transform setup guide](https://docs.nav2.org/setup_guides/transformation/setup_transforms.html)

---

## 7. Rules for AI agents working in this code

- Keep the variable names in code I provide exactly as written, in my naming style. Do not simplify, shorten, or change them.
- Apply the case structures (sections 3.0 and 4.0) and prefixes (section 2) to identifiers you author. They are not a reason to rename existing ones; ask first.
- When suggesting code, give the logic or formula and simplified pseudocode alongside it.
- Derive explanations and comments from first principles unless told otherwise.
- Do not create helper functions unless directed.
- Write code to the building block conventions above: direct, matching the pseudocode, with robustness and efficiency deferred.
- Use full words rather than abbreviations in names, follow best practices within these constraints, and keep a professional, academic tone. Do not use emojis or slang.
- Do not reference `code_format.md` (or its section numbers) in the code itself: not in comments, docstrings, Doxygen blocks, `CMakeLists.txt`, or `package.xml`. State the reason a rule applies in plain words instead, so the code stays correct when this document is renumbered or moved. Documentation files (`README.md`, `design.md`, `docs/`) may link to it.
