# locomotion_reference Documentation

Companion documents for the locomotion reference, in the [companion documentation format](../../docs/coding-standards/companion-doc-format.md). Each document runs from the component's purpose and diagram, through its equations and pseudocode, to the exact implementation and its verification. The [package README](../README.md) covers installation and usage, the `design.md` files in [`include/locomotion_reference/`](../include/locomotion_reference/design.md) hold the symbol-by-symbol reference, and [`pseudocode/`](../pseudocode/GaitScheduleLookup.md) holds one per-source-file companion per source file: each function's equation, variables and full definition under its pseudocode.

![Locomotion Reference](../../docs/diagrams/components/Locomotion_Reference/locomotion_reference.svg)

## Components

- [gait_scheduler.md](gait_scheduler.md): the trot contact schedule and the schedule queries every node shares.
- [foothold_planner.md](foothold_planner.md): Raibert nominal footholds in the heading frame, the terrain map and the terrain-aware selection.
- [swing_leg_controller.md](swing_leg_controller.md): the swing curve, lift-off and touchdown, the Pinocchio inverse kinematics, and the analytic leg kinematics and swing control laws.

## Reviews and Tests

- [code_vs_design_review.md](code_vs_design_review.md): the code compared with the diagrams, the equation reference and the consumers, and whether to keep three nodes. Review only.
- [foothold_height_test.md](foothold_height_test.md): the Gazebo measurement behind `selector.foot_height_offset` 0.02 m, and the elevation map's height bias.
- [known_issue_odom_height.md](known_issue_odom_height.md): open issue. OCS2's odometry does not rise when the robot climbs, so the map and foothold heights are off by the height climbed. Cause, measurements, what was ruled out, options.
- [rough_terrain_proposals.md](rough_terrain_proposals.md): additions from the equation reference to write into the companion documents and wire in later, with the hardcoded values that should move to YAML.

## Data Flow

```mermaid
flowchart LR
    gait[gait.yaml] --> gs[gait_scheduler]
    gs -->|gait_schedule| fp[foothold_planner]
    gs -->|gait_schedule| sw[swing_leg_controller]
    odom[state_estimation/odom] --> fp
    odom --> sw
    cmd[cmd_vel] --> fp
    map[elevation_map_raw] --> fp
    fp -->|footholds| sw
    js[joint_states] --> sw
    sw -->|joint_positions| out[effort controller]
```

Each node is a composable component with a standalone executable of the same name. Its subscription callbacks only convert and store; one timer does the work.

## Shared Contracts

- **Contact schedule.** [`ContactSchedule`](../include/locomotion_reference/Types.hpp) is the ROS-free form of `GaitSchedule`. A mask has bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. Both consumers read contacts through `computeContactsAt`, so they agree on which legs swing ([gait_scheduler.md](gait_scheduler.md#2-diagram-and-contracts)).
- **Frames.** World means the odom frame of `state_estimation/odom`: the footholds, the terrain map and the swing targets are all in it. The odometry twist arrives in the base frame and is rotated into the odom frame on conversion. Footholds are planned in the level heading frame ([foothold_planner.md](foothold_planner.md#31-velocity-filter-and-heading-frame)); inverse kinematics targets are in the base frame.
- **Leg order.** FL, FR, RL, RR everywhere (`Leg` in [Types.hpp](../include/locomotion_reference/Types.hpp)). The 12 joints follow `joint_names`: hip, thigh, calf per leg.
- **Staleness.** A node stops publishing when an input it cannot do without is older than `input_timeout`, so the nodes after it stop too. Optional inputs fall back: no command means standing still, and no map means flat ground.

## Verification

`colcon test --packages-select locomotion_reference` runs seven gtest suites on the ROS-free cores, with hand-worked expected values (listed in each document's section 5), plus flake8, lint_cmake, pep257 and xmllint. uncrustify and cpplint are disabled because they reject the package's layout (spaces inside parentheses, aligned columns, two blank lines inside a function body); flake8 ignores only those style rules.
