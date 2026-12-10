# Rough Terrain Proposals for locomotion_reference

Proposed additions to the companion documents (`docs/*.md` and `pseudocode/*.md`), to be wired into the code later. Each one names the equation reference block in `EECE555x_Project_Diagrams/equations_reference` it comes from, what the code does today, and what to add. None of these are implemented, except the foot height offset items marked as done. The Gazebo measurements that motivate the first two are in [foothold_height_test.md](foothold_height_test.md).

Priority: **P1** fixes a measured error, **P2** is needed before rough terrain, **P3** improves rough-terrain behaviour.

## P1. Foot Radius in the Touchdown Target (08.02, 06.01)

**Reference.** 08.02 lifts the selected foothold onto the surface: $\mathbf p_{\mathrm{td},i} = \big(\mathbf p_{\mathrm{sel},i},\ h(\mathbf p_{\mathrm{sel},i})\big)$. That is the contact point. The equation reference does not say that the swing controller, the MPC and OCS2 track the foot frame, which for the Go2 is the centre of the 0.02 m collision sphere.

**Code.** `z = h + foot_height_offset`, with `foot_height_offset: 0.0` in `footholds.yaml`.

**Measured.** In every world, the stance foot frame sits 0.020 m above the true surface (median, p10–p90 within ±0.5 mm). See [foothold_height_test.md](foothold_height_test.md).

**Add.**

$$
\mathbf p_{\mathrm{td},i} = \begin{bmatrix}\mathbf p_{\mathrm{sel},i} \\ h(\mathbf p_{\mathrm{sel},i}) + r_f\end{bmatrix}
$$

$r_f$ is the foot radius (`selector.foot_height_offset`, 0.02 m on the Go2; also OCS2's `footRadius` in `task.info`). The same $r_f$ goes on the flat-ground fallback: $z = z_{\mathrm{fb}} + r_f$ (done in code). The equation reference block 08.02 should gain the $+ r_f$ term and say that the target is a foot-frame position.

**Alternative.** Read $r_f$ from the URDF collision sphere of each foot link through Pinocchio, which `swing_leg_controller` already loads, so it cannot drift from the model.

## P1. Elevation Map Height Bias (06, 08.02)

**Measured.** On flat ground in simulation, `elevation_map_raw` reads 0.03–0.06 m below the true ground in odom (median −0.043 m on the flat world; −0.021 m on the boards). OCS2's odometry height is right to within a few millimetres, so the offset is in the map. With it, footholds land 4–6 cm below where the foot actually stands.

**Add** a stance-foot height anchor in the foothold planner. While a foot $i$ is in planned stance and its velocity is near zero:

$$
b_k = \frac{1}{|\mathcal S_k|}\sum_{i\in\mathcal S_k}\Big(p^{\mathrm{foot}}_{i,z} - r_f - h\big(\mathbf p^{\mathrm{foot}}_{i,xy}\big)\Big)
$$

$$
\hat b_{k} = \hat b_{k-1} + \alpha\,(b_k - \hat b_{k-1}), \qquad |\hat b| \le b_{\max}
$$

$$
h_{\mathrm{corr}}(\mathbf p) = h(\mathbf p) + \hat b
$$

$\mathcal S_k$ is the set of stance feet, $p^{\mathrm{foot}}_i$ comes from forward kinematics of the measured joint angles in odom, $\alpha$ is a low-pass gain, and $b_{\max}$ is a safety clamp. This is the same idea as elevation_mapping_cupy's drift compensation (which corrects the map against itself, not against the feet).

**Drift compensation** stays on: an A/B test showed no consistent difference (one run in nine slid to −0.12 m; [foothold_height_test.md](foothold_height_test.md)). The stance-foot anchor would replace it, because it corrects the map against the feet, not against itself. Find the cause of the remaining bias before relying on the correction. Candidates: the D435 extrinsic in `gazebo.xacro` (pitch 0.1 rad) against the sensor frame Gazebo renders from, the point-cloud frame, and drift compensation. A raw-cloud check is in [foothold_height_test.md](foothold_height_test.md).

## P2. Predict the Hip at Touchdown (08.02 Step 1)

**Reference.** Integrate the commanded velocity and yaw rate from now to the touchdown time $t_{\mathrm{td}}$, then place the hip there:

$$
\mathbf p_{\mathrm{hip},i} = \mathbf p_b(t_0) + \int_{t_0}^{t_{\mathrm{td}}}\mathbf R_{WB}^{\mathrm{pred}}(t)\,\mathbf v^B_{\mathrm{cmd}}\,dt + \mathbf R_{WB}^{\mathrm{pred}}(t_{\mathrm{td}})\,\mathbf r^B_{\mathrm{hip},i}
$$

**Code.** `RaibertHeuristics::computeNominalFootholds` uses the current base position and heading. During a swing the hip moves $\mathbf v\,(t_{\mathrm{td}} - t)$ before touchdown, so the foothold lags by up to $v T_{\mathrm{sw}}$ (5 cm at 0.2 m/s), and turning is ignored.

**Add** $t_{\mathrm{td},i}$ from the gait schedule (next stance start of leg $i$) and the prediction above, in a new block of `pseudocode/RaibertHeuristics.md`.

## P2. Feasibility Set and Failure (08.02 Step 3, 06.01)

**Reference.**

$$
\mathcal F_i = \big\{\mathbf p \in \mathcal P_i : \|\mathbf p - \mathbf p_{\mathrm{hip},i,xy}\| \le r_{\max},\ \sigma_h^2(\mathbf p) \le \sigma_{\max}^2,\ \mathrm{steppable}(\mathbf p) = 1\big\}
$$

If $\mathcal F_i$ is empty, the planner reports failure; it does not invent a foothold.

**Code.** Edge spread, variance and traversability are soft costs only. There is no reach limit. With no known cell, the nominal point at the fallback height is returned.

**Add** the hard filters (`selector.max_reach`, `selector.max_variance`, `selector.require_steppable`), and a per-leg validity flag in the output (with `isFromMap` and `cost`, which are computed but not published).

## P2. Local Plane Fit, Normal and Steppability (06.01)

**Reference.** For the 3 × 3 patch around a candidate:

$$
\boldsymbol\Sigma = \frac1N\sum_j(\mathbf p_j - \bar{\mathbf p})(\mathbf p_j - \bar{\mathbf p})^\top, \qquad \mathbf n = \mathbf v_{\min}(\boldsymbol\Sigma), \qquad \sigma_n = \sqrt{\lambda_{\min}(\boldsymbol\Sigma)}
$$

$$
\mathrm{steppable} = \mathbb 1\big[\sigma_n \le 0.02\ \mathrm{m}\big]\cdot\mathbb 1\big[n_z \ge 0.82\big]
$$

**Code.** `TerrainMap::computeHeightSpread` (max minus min over `edge_radius`) stands in for roughness. No normal is computed. The MPC's `convertFootholdsMessageToFootholds` sets $\mathbf n = (0, 0, 1)$ because the message carries none.

**Add** the plane fit as a `TerrainMap` method. Use $\sigma_n$ in place of the spread, use steppability in $\mathcal F_i$, and publish $\mathbf n_i$ with each foothold. This needs a message with a normal per foot, for the MPC's friction cone and the contact frame $\mathbf R_{WC} = [\mathbf t_1\ \mathbf t_2\ \mathbf n]$.

## P2. Gait Schedule Covers the MPC Horizon (08.01)

**Code.** `gait_scheduler` publishes one period (0.6 s). The MPC horizon is 1 s.

**Add** a `gait.horizon` parameter (default 1.0 s) so the published schedule covers the MPC horizon, instead of the MPC repeating the last period.

## P3. Swing Apex from the Map and Clearance Check (08.03)

**Reference.**

$$
z_{\mathrm{apex}} = \max_{s\in\mathcal S}h\big(\mathbf p_{xy}^{\mathrm{ref}}(s)\big) + h_{\mathrm{clear}}, \qquad p_z^{\mathrm{ref}}(s) - h\big(\mathbf p_{xy}^{\mathrm{ref}}(s)\big) \ge d(s)
$$

**Code.** `computeSwingApexHeight` exists in `FootholdSelector.cpp` and is tested, but no node calls it. `swing_leg_controller` uses the fixed `swing.height` 0.08 m. Its constants (`FIRST_CHECKED_PROGRESS` 0.15, `LAST_CHECKED_PROGRESS` 0.85, sample counts) are hardcoded.

**Add** a call in the swing node with `swing.clearance`, `swing.maximum_height` and the checked progress range as parameters. Also add OCS2's lift-off and touchdown vertical velocities (0.05 and −0.1 m/s in `task.info`) as the end velocities of the vertical profile: today both are zero, so the foot arrives with no downward speed and touches down late or not at all on a lower surface.

## P3. Freeze the Touchdown Target (08.03)

**Code.** The swing target is re-read from the latest footholds every control step, so it moves during the swing (stickiness only damps it).

**Add** a rule: latch the touchdown target at lift-off, and allow updates only above a threshold or in the first fraction of the swing.

## P3. Event-Based Timing (08.A4 Option 2)

**Reference.** An early touchdown switches the leg to stance at once. A late touchdown keeps the foot moving down to search for ground, carrying no force. A lost contact in stance is treated as swing.

**Code.** The schedule is open loop in time.

**Add** this once state_estimation publishes contact flags. On rough terrain the planned and actual touchdowns differ by the height error of the map.

## P3. Terrain-Relative Base Reference (MPC side, 06 and 08)

**Code.** The MPC reference uses `h_support = 0`.

**Add** the support height and slope from the planned footholds: $h_{\mathrm{support}} = \frac14\sum_i p_{\mathrm{td},i,z} - r_f$, and the pitch and roll of the plane through the four footholds. These go in `ReferenceManager::buildBaseReferenceTrajectory`. They only become meaningful once P1 is fixed.

## Hardcoded Values that Should Move to YAML

Already parameters (in `config/*.yaml`): periods, timeouts, topics, selector weights and radii, `foot_height_offset`, swing height, IK settings, geometry.

Suggested moves:

- **`fallback.base_height`**, the base height above the ground used for the no-map fallback. Today `FootholdPlanner` reuses `raibert.nominal_height` (the Raibert gain height) for it.
- **`terrain.elevation_layer`**, and the variance and traversability layer names. Today they are hardcoded `"elevation"`, `"variance"`, `"traversability"` in `FootholdPlanner.cpp` and `MessageConversions.cpp`. A parameter lets the planner use `elevation_map_filter`'s `inpaint` or `smooth` layer.
- **Swing apex settings**, when apex planning is wired: `FIRST_CHECKED_PROGRESS`, `LAST_CHECKED_PROGRESS`, `MINIMUM_APEX_SAMPLE_COUNT`, `MAXIMUM_APEX_SAMPLE_COUNT` (`FootholdSelector.cpp`).
- **Lift-off and touchdown velocities** of the swing profile (new; see above).
- **Geometry from the URDF.** Instead of moving more values into YAML, read the leg offsets, link lengths and foot radius from the URDF. Today `geometry.yaml` duplicates the URDF.

Leave in code: numerical tolerances (`SEARCH_TOLERANCE`, `TOLERANCE`, `PHASE_BOUNDARY_EPSILON`), `GRAVITY`, `NUM_LEGS`, the trot contact masks, and the smoothstep and bump polynomial coefficients. These are definitions, not tuning.

The elevation mapping configuration `config/go2_elevation_mapping.yaml` (traversability repository) sets `initialize_frame_id` to the foot frames with `initialize_tf_offset: 0.0`. The ROS 2 node reads both but never uses them. If initialization is ever wired, the offset must be $-r_f$ = −0.02 m.
