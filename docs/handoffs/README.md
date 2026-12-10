# Handoffs for ChatGPT: Locomotion Reference, MPC and WBC

Three self-contained documents for working through the controller stack with ChatGPT and the voice agent Jarvis. The goal is to understand the math well enough to write it yourself, review and rename the proposed functions and files, and settle design and pseudocode decisions before the pseudocode becomes code under the team's engineering workflow.

| Document | Package | State |
|---|---|---|
| [locomotion_reference_handoff.md](locomotion_reference_handoff.md) | `locomotion_reference` | implemented and tested; names exist |
| [mpc_handoff.md](mpc_handoff.md) | `terrain_aware_legged_mpc` | historical: written when the package was a stub; now implemented |
| [wbc_handoff.md](wbc_handoff.md) | `terrain_aware_legged_wbc` | historical: written when the package was a stub; now implemented. Written to teach the dynamics and constraints step by step |
| [grandia_plane_footholds_review_2026-12-07.md](grandia_plane_footholds_review_2026-12-07.md) | `locomotion_reference`, `terrain_aware_legged_mpc` | **for review, not started**: foothold contact planes by covariance fit and plane segmentation, after grandia2023perceptive; implement after the start-up and planner test matrix |
| [../../state_estimation/docs/heading_drift_review_2026-12-09.md](../../state_estimation/docs/heading_drift_review_2026-12-09.md) | `state_estimation` | **for review**: heading drift traced to 250–500 Hz gyro z chatter in simulation from the unlumped `imu_link` of Legubiao's `gazebo.xacro` (since 2026-11-30; the sim is kept as is, §9), aliased by sample loss; estimator changes NMPC `0805671`; filter-side contributors H2, M3, M5, M6, L3, L8; fixes and decisions D1–D6 |

## How to Use Them

1. Give ChatGPT this README and one handoff at a time, in pipeline order: locomotion reference, MPC, WBC. Each handoff carries its own equations, names and contracts, so none depends on the repository being readable.
2. Ask for the visualisations each handoff suggests (its "Suggested visualisations" section) before the voice session.
3. In the Jarvis call, walk the "Decisions" section of each handoff. Record each decision (name, grouping, file split, formulation) in the companion pseudocode first (`<package>/pseudocode/*.md`). Then follow the engineering workflow: pseudocode, review, code in the team format, tests.
4. Bring the decisions back to Claude Code to apply them to the stubs, companions and design docs.

## Shared Conventions

These hold across all three packages and the state estimation that feeds them:

- **Frames.** `odom` is the world frame W (z up, drifting, REP 105); `base` is the body frame B. Footholds and the terrain map are planned in the level heading frame (yaw-only rotation of the base).
- **Leg order.** FL, FR, RL, RR everywhere. Joints per leg: hip, thigh, calf (12 joints).
- **Contact mask.** One integer per phase: bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. It equals the OCS2 mode number, so the `GaitSchedule` message and the MPC's mode schedule share it.
- **Rigid-body state (36),** the format of legged_control, quadruped_ros2_control and our `RigidBodyState.msg`: ( θ ZYX yaw-pitch-roll, p, q_j (12), ω in W, v in W, q̇_j (12) ).
- **MPC (OCS2 centroidal) state and input (24 each):** x = ( h_G/m linear and angular (6), p (3), θ ZYX (3), q_j (12) ); u = ( contact forces, 3 per foot (12), joint velocities (12) ).
- **Foot frame.** The Go2 foot frame is the centre of the 0.02 m foot sphere, so a foothold height is terrain height + 0.02 m.

## Pipeline

```mermaid
flowchart LR
    imu[IMU, joints, foot forces] --> se[state_estimation]
    se -->|odom: pose W, twist B| lr[locomotion_reference]
    se -->|odom + joint_states| mpc[terrain_aware_legged_mpc]
    se -->|odom + joint_states| wbc[terrain_aware_legged_wbc]
    map[elevation map] --> lr
    cmd[cmd_vel] --> lr
    cmd --> mpc
    lr -->|gait_schedule| mpc
    lr -.->|foothold_plan: footholds + surface normal, planned| mpc
    lr -.->|swing joint positions, planned| wbc
    mpc -->|mpc_policy| wbc
    wbc -->|torques + joint PD targets| exec[execution interface / ros2_control]
```

> **Historical (audit 2026-12-06):** this diagram dates from the stub phase. The MPC now subscribes (optionally) to `foothold_planner/foothold_plan` and the MPC and WBC callbacks are implemented; see the top-level README.

Dashed links are planned: the MPC stub does not subscribe to the foothold plan yet, and nothing consumes the swing leg controller's joint positions. The other links are declared in the code (the MPC and WBC callbacks are still empty).

The MPC is its own node: a timer runs the solve and publishes the policy on `mpc_policy`. The WBC is a separate package that evaluates the latest policy at its own, faster rate.

## Known Gaps That Cross Packages

- **No measured-contact topic.** The MPC observation and the WBC both need measured contact flags. `state_estimation` computes them but does not publish them ([state_output_review.md](../../state_estimation/docs/state_output_review.md)).
- **Odom topic name.** `locomotion_reference` reads `state_estimation/odom`, while the MPC stub subscribes to relative `odom`.
- **Odom height on climbs.** In simulation, OCS2's own estimator is off by the height climbed ([known_issue_odom_height.md](../../locomotion_reference/docs/known_issue_odom_height.md)). Our `state_estimation` does not make the feet-at-zero assumption, but it is not yet tested on slopes.

## Metadata for Agents

- Repositories:
    - NMPC-WBC-legged-controller (GitHub `ArcKnight01/NMPC-WBC-legged-controller`, branch `devel`), checked out at `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability/src/NMPC-WBC-legged-controller`;
    - traversability (GitLab `eece5554_rsn_project/traversability`, `devel`) at `/home/arcknight01/Repos/ROS2/EECE555x_Projects/traversability`;
    - EECE555x_Project_Diagrams (GitLab, `main`) at `/home/arcknight01/Repos/ROS2/EECE555x_Projects/EECE555x_Project_Diagrams`.
- Packages: `locomotion_reference/`, `terrain_aware_legged_mpc/`, `terrain_aware_legged_wbc/`, `state_estimation/`, `interfaces/traversability_aware_legged_interfaces/` (messages `GaitSchedule`, `FootholdPlan`, `RigidBodyState`).
- Equation reference: `EECE555x_Project_Diagrams/equations_reference/` (`08_locomotion_reference`, `09_mpc`, `10_wbc`, `02_robot_model`, `03_state_estimation`, `00_foundations`); the full PDF is `Go2_Equation_Reference.pdf`.
- Diagrams: `EECE555x_Project_Diagrams/high level/components/{Locomotion_Reference,MPC,WBC,State_Estimation}/`, with `Diagram Description.md` at the repository root.
- Reference implementations:
    - legged_control (ROS 1) source at `traversability/src/reference/legged_control`, with notes in `NMPC-WBC-legged-controller/docs/references/legged_control/`;
    - quadruped_ros2_control at `traversability/src/quadruped_ros2_control` (Go2 OCS2 config in `descriptions/unitree/go2_description/config/ocs2/task.info`);
    - OCS2 at `traversability/src/ocs2`.
- Format guides and workflow: `traversability/docs/coding-standards/` (`engineering-workflow.md`, `code_format.md`, `companion-doc-format.md`, `design-doc-format.md`, `readme-format.md`).
- Changelog: `NMPC-WBC-legged-controller/docs/changelog/changelog.md`.
