# elevation_mapping_cupy: as-implemented reference (basis of diagram 06B)

This is a reverse-engineered summary of the vendored ROS 2 port at `traversability/src/elevation_mapping_cupy`, as configured for the Go2 (`config/go2_elevation_mapping.yaml` + `config/go2_planner_mapping.yaml`). It was read on 2026-12-02 and nothing was executed. Below, `EMC/` = `elevation_mapping_cupy/elevation_mapping_cupy/`.

## Key facts for the architecture

- **Single Python `rclpy` node driving CuPy kernels; no C++.**
  - Entry point: `EMC/elevation_mapping_node.py` `ElevationMappingNode`.
  - GPU core: `EMC/elevation_mapping.py` `ElevationMap`.
  - Kernels: `EMC/kernels/custom_kernels.py`.
- **Input:** one subscriber on `/rgbd_d435/points` (xyz only).
  - TF `odom ← camera` at the cloud stamp; falls back to the latest TF.
  - Map frame `odom`, base frame `base`.
  - Resolution 0.05 m, length 8 m (`cell_n` 162 including a 1-cell border; 160×160 published).
- **Noise model:** `σ² = sensor_noise_factor · ‖p_S‖²` (0.05).
  - The node passes position/orientation noise = 0, so **drift compensation never applies**, even though it is enabled.
- **Height fusion** (`add_points_kernel`): each point is fused against the previous cell value by a 1-D Kalman update, `h' = (h σ² + z σ_m²)/(σ_m² + σ²)`, `σ'² = σ_m² σ²/(σ_m² + σ²)`. Results are then **averaged per cell**, not applied sequentially.
  - Mahalanobis-style outlier test: |h − z| > σ_m² · 2.0.
  - Edge sharpening.
- **Finalize** (`finalize_map_kernel`):
  - mean height and variance
  - variance reset above `max_variance`
  - outlier variance inflation
  - upper-bound handling
- **Overlap clearance:** central 4 m, ±2 m.
- **Visibility ray casting** (DDA cleanup, upper-bound proposals) is **disabled in the Go2 planner launch**.
- **Map management:**
  - Rolling grid shifted by `cp.roll` on a 10 Hz pose timer (TF `odom ← base` at the last cloud stamp).
  - Variance growth `σ² += 1e-4 · valid` at 5 Hz.
  - Time layer.
- **Traversability:**
  - `dilation_filter_kernel` fills the upper-bound map.
  - A torch filter bank: 3 dilated 3×3 convolutions (1→4), |·|, 1×1 convolution (12→1), `T = exp(−out)`, weights `config/core/weights.dat`.
  - This is a fixed linear filter bank, not a deep CNN.
- **Normals:** `normal_filter_kernel`, forward differences. Not published.
- **Plugins:** lazy, evaluated only when a published layer needs them.
  - min_filter → smooth
  - elevation → near_base_filtered → despiked_coarse → despiked → inpaint (OpenCV, CPU)
  - erosion: loaded but never requested; its parameters are also misnamed in the YAML
- **Published:**
  - `/elevation_mapping_node/elevation_map_raw` (elevation, traversability, variance; 5 Hz). Consumed by `path_planner`.
  - `/elevation_mapping_node/elevation_map_filter` (min_filter, smooth, inpaint, elevation; 3 Hz).
- **Services** (`/elevation_mapping_cupy/`): `masked_replace` (used by `test_go2_planner.sh` to fill the footprint), `save_map`, `load_map`, `clear_map`.
- **Dormant:**
  - `MapInitializer` is never called, so the `initialize_frame_id` feet setting has no effect.
  - The `Initialize` and `CheckSafety` services are defined but not served.
  - Polygon traversability.
  - The semantic/image path is broken in this port: its attributes are never assigned.

## Data-type summary

| Object | Type |
|---|---|
| Sensor points | numpy / CuPy `(N, 3) float32`, sensor frame |
| Map state | CuPy `(7, 162, 162) float32`: elevation (relative to centre z), variance, is_valid, traversability, time, upper_bound, is_upper_bound |
| Update buffers | CuPy `(7, 162, 162)`: Σh, Σσ², count, inliers, points, outliers |
| Normal map | CuPy `(3, 162, 162)` |
| Plugin layers | CuPy `(P, 162, 162)` |
| Output | `grid_map_msgs/msg/GridMap` (column-major multiarray) |

The agent analysis notes above cite file:line evidence. Re-verify after any upstream update.
