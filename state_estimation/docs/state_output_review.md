# State Output Review: Formats, References and the MPC Input

Purpose: compare what `state_estimation` outputs with legged_control, quadruped_ros2_control (QRC), the State Estimation diagrams and equation reference, and with what `terrain_aware_legged_mpc` reads. Review only; nothing here was changed in code.

The block-by-block comparison of the filter with the diagrams and equations is in [code_vs_design_review.md](code_vs_design_review.md). This page covers what that one does not: the output formats, and the two reference implementations.

Sources (Dec 5th, 2026):
- **Ours:** `state_estimation/` (NMPC-WBC-legged-controller `devel`).
- **legged_control:** ROS 1, `traversability/src/reference/legged_control/legged_estimation`, observation path in `legged_controllers/src/LeggedController.cpp`.
- **QRC:** legubiao's `quadruped_ros2_control/controllers/ocs2_quadruped_controller` (`src/estimator/`, `src/control/CtrlComponent.cpp`), Go2 config in `descriptions/unitree/go2_description/config/`.
- **Design:** EECE555x_Project_Diagrams `high level/components/State_Estimation/` and `equations_reference/03_state_estimation/`, `09_mpc/01_references_and_observation.md`.
- **MPC:** `terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/{MessageConversions,CentroidalObservation}.hpp`, `src/MpcNode.cpp`. Callbacks are still empty; the formats are the declared ones.

## 1. Summary

| Item | Verdict |
|---|---|
| Our odometry format for the MPC | **Matches.** Pose in `odom`, twist in `base` (REP 105). The MPC rotates the twist into odom and builds the 36-value rigid-body state. |
| Rigid-body state layout | **Same everywhere:** ( θ ZYX, p, q_j, ω_W, v_W, q̇_j ), 36 values. Ours does not publish it; the MPC builds it from Odometry + JointState. |
| Measured contacts for the MPC | **Missing.** The design and `buildOcs2SystemObservation` need them; our node computes them but does not publish them, and the MPC subscribes to no contact topic. |
| MPC odometry topic | **Mismatch.** The MPC subscribes to relative `odom`; our node publishes `/state_estimation/odom`, and `locomotion_reference` reads `state_estimation/odom`. |
| `twist_frame: world` | **Trap.** It is needed for QRC's `FromOdomTopic`, but the MPC assumes a base-frame twist and would rotate it twice. |
| Foot height | **Ours is better.** No z = 0 foot observation, so it should not have QRC's height error on climbs ([known issue](../../locomotion_reference/docs/known_issue_odom_height.md)). Not yet tested on the ramp. |
| QRC foot-force order | **Probably swapped.** FR and RL contact flags look exchanged in the baseline (§6). Invisible in a trot. |
| QRC `FromOdomTopic` | **Mode stuck at 0.** It never updates contacts, so `observation.mode` is always 0 when our estimator feeds OCS2 (§6). |

## 2. Output Formats

| | Ours | QRC `linear_kalman` | legged_control KF | QRC `FromOdomTopic` (reads) | Our MPC (reads) |
|---|---|---|---|---|---|
| Message | `nav_msgs/Odometry` | `nav_msgs/Odometry` + `PoseWithCovarianceStamped` | same as QRC | `nav_msgs/Odometry` | `nav_msgs/Odometry` + `sensor_msgs/JointState` (or `RigidBodyState.msg`) |
| Topic | `/state_estimation/odom` (`output_topic`) | relative `odom`, `pose` | relative `odom`, `pose` | absolute `/odom` | relative `odom`, `joint_states` |
| frame → child | `odom` → `base` | `odom` → `base` | `odom` → `base` | ignored | assumed `odom` → `base` |
| Linear twist | base (Rᵀv); world with `twist_frame: world` | base (Rᵀv) | base (Rᵀv) | **taken as world** | base, rotated by R |
| Angular twist | base (ω_m − b_g); world (R ω) with `twist_frame: world` | raw IMU rate, base | raw IMU rate, base | **taken as world** | base, rotated by R |
| Pose covariance | blockdiag(P_pp, P_θθ) | P_pp + IMU orientation covariance (uninitialised in QRC, see §6) | P_pp + IMU orientation covariance | – | not used |
| Twist covariance | blockdiag(P_vv in twist frame, σ_g² I) | P_vv + angular covariance (uninitialised) | P_vv + angular covariance | – | not used |
| Rate | every IMU message (`imu_decimation`) | every control cycle (200 Hz) | throttled to 200 Hz | control cycle | MPC timer |
| TF odom → base | only if `publish_tf` | none (the visualizer broadcasts it) | none (visualizer) | – | – |
| Contact output | none | inside the controller only | inside the controller only | none | needs measured flags |

## 3. Rigid-Body State and MPC State

All three agree on the rigid-body layout (legged_control `StateEstimateBase`, QRC the same, our `RigidBodyState.msg` and `CentroidalObservation.hpp`):

| Index | Content | Frame |
|---|---|---|
| 0:3 | base orientation, ZYX Euler ( yaw, pitch, roll ) | odom |
| 3:6 | base position | odom |
| 6:18 | joint positions, FL, FR, RL, RR × ( hip, thigh, calf ) | – |
| 18:21 | base angular velocity | **world** (legged_control/QRC compute it from the local rate through the Euler-angle derivatives; the same as R ω_B) |
| 21:24 | base linear velocity | world |
| 24:36 | joint velocities | – |

The MPC converts it to the OCS2 centroidal state, as both references do (`CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel`): x = ( h_G/m (6, linear then angular), p_b (3), θ_b ZYX (3), q_j (12) ), 24 values, yaw unwrapped against the previous observation. The input is ( contact forces 12, joint velocities 12 ). `observation.time` comes from the stamp in our design, but is a running sum of control periods in both references. Our header follows the references here: [`CentroidalObservation.hpp`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/CentroidalObservation.hpp).

**Our path into it.** `buildRigidBodyState` in [`MessageConversions.hpp`](../../terrain_aware_legged_mpc/include/terrain_aware_legged_mpc/MessageConversions.hpp) converts the quaternion to ZYX, takes the position, and rotates both twist vectors from base to odom with R(q). Joints come from `/joint_states` by name. This fits our default output exactly (`twist_frame: base`). `RigidBodyState.msg` (36 values, the same layout) is declared and has a converter, but nobody publishes it.

## 4. Algorithm Comparison

| | Ours (error-state EKF) | QRC / legged_control (linear KF) | Design (03) |
|---|---|---|---|
| State | 27 errors: p, v, θ, four feet d_i, b_a, b_g | 18: p, v, four feet (all world) | 27: δθ, δp, δv, δb_a, δb_g, δd_i (different order from ours) |
| Orientation | estimated (gyro + kinematics); IMU orientation optional (`orientation_source`) | IMU quaternion copied in, not estimated | estimated, IMU orientation as an optional update |
| IMU biases | estimated | none | estimated |
| Process | R Exp(ω dt), a_W = R(a − b_a) + g, constant-acceleration p, v | same p, v integration with the IMU orientation | same as ours |
| Measurement | stance and swing feet, body-frame foot position z_i = Rᵀ(d_i − p) | foot position (world), foot velocity, **foot height = 0** | stance feet only, z_i = Rᵀ(d_i − p) |
| Foot height | none ("feet at zero" only in the no-contact rebuild) | z = 0 for every stance foot, noise 0.01 | "no zero-height assumption" |
| Contact | ‖F‖ > `foot_force_threshold` (15 N), stale after 0.05 s | QRC: F > `feet_force_threshold` (Go2 4.0 N); legged_control: hardware flag (Go1 40) | F > F_th (TBD), planned contacts never override |
| Swing feet | process walk `foot_swing_walk` (100) | Q and R × 100 | Q "∞" (10²–10⁶ ×) |
| Slip / outliers | none | none | χ² gate, contact confidence (proposed) |
| Covariance update | Joseph form, no reset Jacobian | standard, symmetrised | Joseph + reset G |
| Extras | rolling-foot term, no-contact rebuild | legged_control only: external odometry reset (tracking camera) | odometry fusion by covariance intersection (proposed) |

**What this means.** Our filter is the design's target (Bloesch-style, Hartley-style anchors) and does more than the references: it estimates orientation and biases, and it does not pin feet to z = 0. That last point is the cause of the reference KF's height error on slopes and stairs. QRC's KF is simpler and leans on the simulator's perfect IMU orientation, which a real Go2 will not give.

## 5. Gaps Between Our Output and the MPC

1. **Measured contacts.** The MPC's `buildOcs2SystemObservation( t, x_est, measuredContactFlags, u_last )` needs them; so do the diagrams (`Measured Contacts`, `contact_flag_t`, mode = 8c₁ + 4c₂ + 2c₃ + c₄). The node already computes the flags, so it could publish them. Options:
    - a small message in `traversability_aware_legged_interfaces` (`bool[4]` FL, FR, RL, RR plus a stamp);
    - the MPC thresholds the foot forces itself, which would duplicate the threshold.

    Publishing from `state_estimation` keeps one threshold.
2. **Topic name.** The MPC reads relative `odom`, so a remap to `state_estimation/odom` is needed at launch. Better: declare the topic as a parameter, as `locomotion_reference` does (`odometry_topic`).
3. **Twist frame.** Keep the MPC on `twist_frame: base`. If `state_estimation` must feed QRC's `FromOdomTopic` at the same time, it needs a second publisher with a world twist on `/odom`, or `FromOdomTopic` rotates the twist itself. One topic cannot serve both, and `child_frame_id` stays `base` either way, so the MPC cannot tell.
4. **Rigid-body state output.** The design has `state_estimation` export x_rbd (36). The MPC already handles Odometry + JointState, which is standard and avoids a second joint path. Recommendation: drop the x_rbd output from the design, or publish `RigidBodyState.msg` only if the WBC needs a single message. Do not publish both.
5. **Time.** The MPC uses the odometry stamp, and the joint states come with their own stamp. That is fine at 1 kHz IMU and 200+ Hz joint states, but if the MPC builds one observation from both, it should take the odometry stamp, as the header says.
6. **Covariance.** Our orientation covariance is in the filter's right-perturbation (body) error, while `nav_msgs` expects it about fixed axes. The MPC does not use it; see [code_vs_design_review.md §4.3](code_vs_design_review.md).

## 6. Issues Found in the References

- **QRC foot-force order (probable).** Contacts follow `feet: [FL_foot, FR_foot, RL_foot, RR_foot]` (`go2_description/config/gazebo.yaml:59-63`, OCS2 `contactNames3DoF`). The foot-force interfaces are listed as `[FL, RL, FR, RR]` (`gazebo.yaml:81-85`) and stored in that order (`Ocs2QuadrupedController.cpp:180-188`). If ros2_control loans them in the requested order, `contact_flag_[1]` is RL's force but is used as FR, and the reverse. In a trot, FR and RL are always in the same phase, which hides it. It would show in a walk, a stand on three legs, or the KF's swing inflation during a stumble. **Not confirmed at runtime**; a 1-minute check is lifting one rear foot and reading the contact flags. Ours is not affected: it reads four named topics, `/foot_force/{FL,FR,RL,RR}`.
- **QRC `FromOdomTopic`** never calls `updateContact()` (`FromOdomTopic.cpp`). `contact_flag_` stays `{}` (all false), so `observation.mode` is 0 (no feet in contact) every cycle when OCS2 runs on our estimator. The solver's modes come from the mode schedule, so the effect is probably small, but anything reading the observation mode sees flight.
- **QRC covariances.** `orientationCovariance_` and `angularVelCovariance_` are never assigned (assignment commented out, `StateEstimateBase.cpp:73-75`), so the published odometry carries uninitialised values in those blocks.
- **QRC `FromOdomTopic`** expects a world-frame twist on a message whose child frame says `base`, contrary to REP 105. Our `twist_frame: world` exists only for this.
- **Design diagram label.** "Convert Orientation & Rates" shows ω_b = ω_m − b_g (body rate), but 03 "Exported state" and the rigid-body layout need ω_W = R(ω_m − b_g).

## 7. Recommendations

1. Publish the measured contact flags from `state_estimation` (one threshold, `foot_force_threshold` in YAML), and subscribe to them in the MPC.
2. Give the MPC an `odometry_topic` parameter defaulting to `state_estimation/odom`, matching `locomotion_reference`.
3. Keep `twist_frame: base` for our own consumers. Treat `twist_frame: world` on `/odom` as a QRC-only bridge.
4. Remove x_rbd as a `state_estimation` output from the diagram (or mark it optional), and fix the ω label.
5. Check the QRC foot-force order at runtime before using the baseline for anything but a trot.
6. Test our estimator on the multi-terrain ramp (shadow mode, with OCS2 still on its own KF) to confirm it avoids the climb height error.
