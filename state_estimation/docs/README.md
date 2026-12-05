# state_estimation Documentation

These are the companion documents for the contact-aided EKF, written in the [companion documentation format](../../docs/coding-standards/companion-doc-format.md). Each component document starts from the component's purpose and diagram, then gives its equations and pseudocode, the exact implementation and how it was verified. The other documentation lives here:

- [package README](../README.md): installation and interfaces.
- `design.md` files in [`state_estimation/`](../state_estimation/design.md) and [`state_estimation/robot_model/`](../state_estimation/robot_model/design.md): the reference for every symbol.
- [`pseudocode/`](../pseudocode/ekf_core.md): one companion per source module, giving each function's equation, its variables and its full definition under the pseudocode.

![State Estimation](../../docs/diagrams/components/State_Estimation/state_estimation.svg)

## Components

- [inertial_prediction.md](inertial_prediction.md): initialization, IMU propagation of the nominal state and the error-state covariance.
- [contact_and_kinematic_correction.md](contact_and_kinematic_correction.md): contact detection, the rolling-foot shift, the leg-kinematics update, the optional IMU orientation update and the hold without contact.
- [odometry_fusion_and_output.md](odometry_fusion_and_output.md): the twist frames, the covariance blocks and the `nav_msgs/Odometry` and TF output.

## Background and Integration

- [overview.md](overview.md): the method in plain terms, the results on synthetic data, in simulation and with OCS2, and the evaluation workflow.
- [team_integration.md](team_integration.md): running the package in the team workspace, feeding the OCS2 controller, scripted runs and shadow mode.
- [state_output_review.md](state_output_review.md): the output formats of this package, QRC and legged_control, and what the MPC reads; the two reference estimators compared with ours; gaps (measured contacts, topic, twist frame) and issues found in QRC. Review only.
- [code_vs_design_review.md](code_vs_design_review.md): the code compared with the diagrams and the equation reference, with proposed changes. It is a review only; none of the changes are applied.
- [proposed_stubs.md](proposed_stubs.md): index of the proposed stubs (slip test, contact confidence, hysteresis, stance-only update, reset, touchdown, flight hold, odometry fusion, rigid-body state and contact output) with their equation sources and open review questions. They raise `NotImplementedError` and are not wired into the node; all need review.

## Data Flow

```mermaid
flowchart LR
    imu[imu_sensor_broadcaster/imu] --> se[state_estimation]
    js[joint_states] --> se
    ff[foot_force/FL FR RL RR] --> se
    gz[Gazebo dynamic_pose/info] --> gt[ground_truth]
    se -->|state_estimation/odom| ctrl[controller, planner]
    se -->|state_estimation/odom| eval[tools: evaluation and replay]
    gt -->|ground_truth/odom| eval
```

Inside `state_estimation`, each processed IMU message runs one cycle: contact flags, then the rolling-foot shift, then the prediction, the kinematics correction and the optional orientation correction, and finally publication. The ROS-independent core (`ekf_core`, `contact`, `odometry_output`, `robot_model`) is identical in the live node and in the offline replay (`replay.run_replay`).

## Shared Contracts

- **Frames.** $W$ is the filter's odom frame: its origin is under the base at start-up, with the mean foot height at zero, and its heading is the IMU's at start-up. $B$ is the `base` link. $\mathbf R = \mathbf R_{WB}$, and the rotation error is on the right.
- **Leg order.** FL, FR, RL, RR everywhere (`FOOT_NAMES`). The 12 joints are matched by name from `/joint_states`.
- **Error state.** 27 entries: $[\delta\mathbf p, \delta\mathbf v, \delta\boldsymbol\theta, \delta\mathbf d_{1:4}, \delta\mathbf b_a, \delta\mathbf b_g]$ (`IDX_*` in `ekf_core.py`).
- **Time.** Each estimate carries the stamp of the IMU message that produced it. Joint states and forces are the latest received.

## Verification

`python3 -m pytest -q test` runs the unit tests on the ROS-independent core and the robot model, plus the flake8 lint test. Each component document lists the tests that cover it in its section 5. The results in simulation are in [overview.md](overview.md) and [REPORT.md](../REPORT.md).
