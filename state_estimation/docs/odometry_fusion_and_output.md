# Odometry Fusion and Output

Companion document for the output stage of the estimator: the twist in the requested frame, the covariance blocks, and the `nav_msgs/Odometry` message with its optional `odom → base` transform. It follows the [companion documentation format](../../docs/coding-standards/companion-doc-format.md).

## 1. Purpose and Scope

After each predict-correct cycle, the node publishes the base pose, the twist and the 6 × 6 covariances for the controller, the planner and the evaluation tools.

**Implemented:**

- The base pose in `odom`.
- The twist in the base frame (REP 105) or in the world frame, which is what the OCS2 controller's `FromOdomTopic` expects.
- Covariance blocks taken from the error-state covariance.
- An optional TF broadcast of the pose.

**Not implemented (drawn in the diagram as proposed):**

- **External Odometry Fusion** with the Localization input.
- **Align Timestamps.** The estimate is stamped with the IMU message that produced it, and the joint states and forces are the latest received, not interpolated.

**Gate & Fall Back** is only partly implemented:

- Samples with an invalid $\Delta t$ or stale forces are skipped.
- The no-contact hold is described in [contact_and_kinematic_correction.md](contact_and_kinematic_correction.md#35-reinitialization-without-contact).
- No innovation gating and no fallback source.

## 2. Diagram and Contracts

![State Estimation: Odometry Fusion & Output](../../docs/diagrams/components/State_Estimation/subcomponents/Odometry_Fusion_and_Output/state_estimation_odometry_fusion_and_output.svg)

How the diagram's blocks map onto the implementation:

- **Rigid-Body State Assembly**: [`odometry_output.compute_twist`](../pseudocode/odometry_output.md#1-express-the-twist-in-the-requested-frame), with the pose from the `EkfState`.
- **Export Covariance**:
  - [`compute_pose_covariance`](../pseudocode/odometry_output.md#3-assemble-the-pose-covariance);
  - [`compute_twist_covariance`](../pseudocode/odometry_output.md#4-assemble-the-twist-covariance);
  - [`compute_linear_velocity_covariance`](../pseudocode/odometry_output.md#2-express-the-linear-velocity-covariance-in-the-twist-frame).
- **Publish Odometry & TF**:
  - `StateEstimationNode.publish_odometry` and `publish_transform`;
  - the message built by [`ros_conversions.convert_state_to_odometry_message`](../pseudocode/ros_conversions.md) and [`convert_odometry_message_to_transform`](../pseudocode/ros_conversions.md).
- **Gate & Fall Back**: the $\Delta t$ and stale-force checks in [`StateEstimationNode.imu_callback`](../pseudocode/state_estimation_node.md).
- **Align Timestamps** and **External Odometry Fusion**: proposed, not implemented.

**Input**

- The corrected state $\hat{\mathbf x}'$, $\mathbf P'$ (`EkfState`).
- The latest gyroscope sample $\tilde{\boldsymbol\omega}$.

**Outputs**

- `nav_msgs/Odometry` on `output_topic` (default `/state_estimation/odom`), stamped with the IMU message:
  - `header.frame_id` = `odom_frame` (`odom`);
  - `child_frame_id` = `base_frame` (`base`).
- With `publish_tf: true`, the transform `odom` → `base`.

QoS: the odometry publisher uses reliable delivery with depth `odometry_qos_depth` (10 in `config/state_estimation.yaml`).

## 3. Equations

### 3.1 Twist

$$
{}^{B}\boldsymbol\omega = \tilde{\boldsymbol\omega} - \hat{\mathbf b}_g
$$

For `twist_frame: base`:

$$
(\mathbf v_{\mathrm{out}},\ \boldsymbol\omega_{\mathrm{out}}) = \big(\hat{\mathbf R}^\top\hat{\mathbf v},\ {}^{B}\boldsymbol\omega\big)
$$

For `twist_frame: world`:

$$
(\mathbf v_{\mathrm{out}},\ \boldsymbol\omega_{\mathrm{out}}) = \big(\hat{\mathbf v},\ \hat{\mathbf R}\,{}^{B}\boldsymbol\omega\big)
$$

### 3.2 Covariance

$$
\boldsymbol\Sigma_{\mathrm{pose}} = \begin{bmatrix} \mathbf P_{pp} & \mathbf 0 \\ \mathbf 0 & \mathbf P_{\theta\theta} \end{bmatrix}
$$

$$
\boldsymbol\Sigma_v = \hat{\mathbf R}^\top\mathbf P_{vv}\,\hat{\mathbf R}
$$

That is $\boldsymbol\Sigma_v$ for `base`. For `world`:

$$
\boldsymbol\Sigma_v = \mathbf P_{vv}
$$

$$
\boldsymbol\Sigma_{\mathrm{twist}} = \begin{bmatrix} \boldsymbol\Sigma_v & \mathbf 0 \\ \mathbf 0 & \sigma_g^2\mathbf I_3 \end{bmatrix}
$$

### 3.3 Pose

$$
\mathbf q = \mathrm{quat}(\hat{\mathbf R})
$$

$$
\text{pose} = (\hat{\mathbf p},\ \mathbf q)
$$

The quaternion uses Shepperd's method in [`ekf_core.compute_quaternion_from_rotation`](../pseudocode/ekf_core.md#7-convert-a-rotation-matrix-to-a-quaternion).

## 4. Pseudocode and Implementation

### Mathematical Pseudocode

```text
w_b = w_m - b_g
base:  v_out = R^T v, w_out = w_b, Sigma_v = R^T P_vv R
world: v_out = v,     w_out = R w_b, Sigma_v = P_vv
Sigma_pose = blockdiag( P_pp, P_thth ) ; Sigma_twist = blockdiag( Sigma_v, sigma_g^2 I )
```

### Algorithmic Pseudocode

```text
odom = convert_state_to_odometry_message( state, w_m, imu stamp, odom_frame, base_frame, twist_frame, sigma_g )
publish odom
if publish_tf: broadcast convert_odometry_message_to_transform( odom )
```

Implementation:

- [`odometry_output.md`](../pseudocode/odometry_output.md): blocks 1–4.
- [`ros_conversions.md`](../pseudocode/ros_conversions.md): the message builders.
- [`state_estimation_node.md`](../pseudocode/state_estimation_node.md): `publish_odometry` and `publish_transform`.

## 5. Verification

- `test/test_odometry_output.py`:
  - `test_base_twist_is_body_frame`;
  - `test_world_twist_is_world_frame`, which also checks the frame of the velocity covariance;
  - `test_unknown_frame_rejected`;
  - `test_pose_and_twist_covariance_blocks`.
- The world-frame twist fed the OCS2 controller's `FromOdomTopic` in closed loop. The robot stood and walked straight, but fell in the waypoint runs ([overview.md](overview.md#results-with-the-ocs2-controller), [REPORT.md](../REPORT.md) Phase 4 and Level 2).

## 6. Rationale and Limitations

- **Two twist frames.** REP 105 puts the twist in the child frame. `FromOdomTopic` reads it as a world-frame velocity, so `twist_frame: world` exists only for that consumer ([team_integration.md](team_integration.md#4-feeding-the-ocs2-controller)).
- **The covariance is approximate:**
  - $\mathbf P_{\theta\theta}$ is the base-axis (right) error covariance, while `nav_msgs/Odometry` documents fixed axes;
  - the position–orientation cross terms are dropped;
  - the base-frame $\boldsymbol\Sigma_v$ leaves out the attitude uncertainty;
  - $\sigma_g$ is a noise density (rad/s/√Hz), so its square is not a per-sample variance.

  Do not use the covariance as a validated input to another fusion stage yet.
- **No staleness signal.** If the node stops, `FromOdomTopic` keeps using the last message.
- **Python latency.** At the full IMU rate the node holds one core, with a p95 latency of about 45 ms. Use `imu_decimation: 2` or a small `sensor_qos_depth` in the closed loop ([REPORT.md](../REPORT.md) Task D and Level 2).

## References

- W. Meeussen, ["REP 105: Coordinate Frames for Mobile Platforms"](https://www.ros.org/reps/rep-0105.html), 2010.
- [`nav_msgs/msg/Odometry`](https://docs.ros2.org/latest/api/nav_msgs/msg/Odometry.html) message definition.
- S. W. Shepperd, "Quaternion from rotation matrix", Journal of Guidance and Control 1(3), 1978.
- Go2 equation reference: 03_state_estimation/03_odometry_fusion_and_output.md (target design), in the `EECE555x_Project_Diagrams` repository.
