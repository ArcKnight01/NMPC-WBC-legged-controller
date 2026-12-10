# Design

Defines every function declared under [`include/locomotion_reference/`](../include/locomotion_reference/design.md), one source file per header, in the same tree.

The symbol-by-symbol reference (declarations, parameters, returns, equations and pseudocode) is in the `design.md` beside each header. The per-function walkthroughs, each with the full definition under its pseudocode, are in [`pseudocode/`](../pseudocode/GaitScheduleLookup.md). This document records only what the definitions add: the libraries they build into and the constants local to a source file.

## File Structure

```text
src/
├── design.md
├── GaitScheduleLookup.cpp          locomotion_reference_core
├── FrameTransforms.cpp             locomotion_reference_core
├── gait_scheduler/
│   └── TrotGait.cpp                gait_scheduler_core
├── foothold_planner/
│   ├── RaibertHeuristics.cpp       foothold_planner_core
│   ├── TerrainMap.cpp              foothold_planner_core
│   └── FootholdSelector.cpp        foothold_planner_core
├── swing_leg_controller/
│   ├── SwingTrajectory.cpp         swing_leg_controller_core
│   ├── RobotKinematics.cpp         swing_leg_controller_core
│   ├── LegKinematics.cpp           swing_leg_controller_core
│   └── SwingLegController.cpp      swing_leg_controller_core
└── nodes/
    ├── MessageConversions.cpp      message_conversions
    ├── GaitScheduler.cpp           gait_scheduler_component
    ├── FootholdPlanner.cpp         foothold_planner_component
    └── SwingLegControllerNode.cpp  swing_leg_controller_component
```

The `*_core` and `message_conversions` libraries are static and link only Eigen, Pinocchio (swing leg controller) and, for `message_conversions`, the message and grid_map packages. The three `*_component` libraries are shared, registered with `rclcpp_components_register_node`, and each also builds the standalone executable of its node.

## Topics

### Subdirectories

- [`gait_scheduler/`](../include/locomotion_reference/gait_scheduler/design.md): The trot schedule.
- [`foothold_planner/`](../include/locomotion_reference/foothold_planner/design.md): Nominal footholds, the terrain map and the terrain-aware selection.
- [`swing_leg_controller/`](../include/locomotion_reference/swing_leg_controller/design.md): The swing curve, the leg kinematics and the swing control laws.
- [`nodes/`](../include/locomotion_reference/nodes/design.md): The three ROS 2 nodes and the message conversions.

### Constants

Local to one source file, in the `locomotion_reference` namespace:

- `TOLERANCE` (`constexpr double`, `TerrainMap.cpp`): $10^{-9}$, slack on distance and index comparisons, so cell centres exactly on a radius are kept.
- `SEARCH_TOLERANCE` (`constexpr double`, `FootholdSelector.cpp`): $10^{-9}$ m of slack on the search radius.
- `FIRST_CHECKED_PROGRESS`, `LAST_CHECKED_PROGRESS` (`constexpr double`, `FootholdSelector.cpp`): 0.15 and 0.85, the swing progress range checked for clearance.
- `MINIMUM_APEX_SAMPLE_COUNT`, `MAXIMUM_APEX_SAMPLE_COUNT` (`constexpr int`, `FootholdSelector.cpp`): 15 and 256 samples.
- `INVERSE_KINEMATICS_ITERATIONS`, `INVERSE_KINEMATICS_TOLERANCE`, `INVERSE_KINEMATICS_DAMPING` (`LegKinematics.cpp`): 20, $10^{-6}$ m and $10^{-3}$ m.
- `BIAS_DIFFERENCE_STEP` (`constexpr double`, `LegKinematics.cpp`): $10^{-4}$ s, the step of the second difference for $\dot J\dot{\mathbf q}$.
- `DEFAULT_<PARAMETER>` (`nodes/*.cpp`): The default of each node parameter, with its unit and reason; listed in [`nodes/design.md`](../include/locomotion_reference/nodes/design.md).

## Notes

- Every body has the same layout: two empty lines, `// pseudo-code:`, two empty lines, the code. Explicit `.inverse()` is used where the mathematics has an inverse, with the robust solve in the pseudocode.
