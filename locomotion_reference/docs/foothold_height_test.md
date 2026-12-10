# Foothold Height Test in Gazebo

Does `foothold_planner` put the touchdown target at the height where the Go2's foot frame actually stands? Measured on December 5th, 2026, in headless Gazebo with legubiao's OCS2 controller (`ocs2_quadruped_controller`), `elevation_mapping_cupy` on the D435 cloud, and `gait_scheduler` with `foothold_planner` reading OCS2's `/odom`.

## Answer

- **The foot frame is 0.020 m above the surface it stands on, in every world.** This is the centre of the 0.02 m collision sphere, as the URDF says and as OCS2's estimator assumes (`footRadius 0.02` in `task.info`). `selector.foot_height_offset` was 0.0, so it is now 0.02 m in `config/footholds.yaml`. The no-map fallback now adds the offset too.
- **The elevation map reads 2–4 cm below the true surface** (once, with drift compensation on, 12 cm). The raw D435 cloud is already low before it enters `elevation_mapping_cupy`, even when transformed with the true base pose. So the bias comes from the simulated camera or its extrinsic chain, not from the estimator or the mapper. With both errors, the footholds were 4–6 cm below the stance foot frame. The offset fix removes 2 cm of that; the map bias remains. See [rough_terrain_proposals.md](rough_terrain_proposals.md#p1-elevation-map-height-bias-06-0802) for the proposed stance-foot anchor.
- **"Seen working with legubiao's controller" does not test the foothold height.** OCS2 plans its own swing on flat ground (`terrainHeight = 0`) and nothing reads `/foothold_planner/footholds` or `/swing_leg_controller/joint_positions`. A foothold that is too low cannot show up in that setup.

## Method

For each world, the Go2 spawns, stands (command 2), trots (command 3), walks forward (`ly` 0.5, about 0.18 m/s) and trots in place. A recorder logs at 50 Hz:

- the true base pose (Gazebo `pose/info`, model `robot`) and forward kinematics from the TF base → `*_foot`, giving the true foot positions;
- the foot positions in OCS2's odom (TF);
- the elevation map's `elevation` layer at each foot, with the same cell indexing as `grid_map` (it agrees with the planner's own reading to within a millimetre);
- the published footholds and the map height under them.

A stance sample is a foot moving slower than 0.03 m/s while the base stands above 0.25 m. For the box worlds, samples within 3 cm of a box edge are dropped. The true surface height comes from the SDF: boxes, and the analytic height field for the mesh. The test harness lives outside the repository (it was a one-off run in the session scratchpad).

## Results

Medians over stance samples, with the 10th–90th percentile range:

- **Flat** (`default`, gz_quadruped_playground):
    - foot frame above the true surface: +0.0199 m (+0.0196 to +0.0201);
    - foot frame above the mapped surface: +0.063 m;
    - map minus truth: −0.043 m;
    - odom base height minus truth: −0.0005 m.
- **Rough tiles** (`worlds/go2_rough_tiles.sdf`, 6–29 mm under the feet):
    - foot frame above the true surface: +0.0200 m (+0.0196 to +0.0202);
    - foot frame above the mapped surface: +0.047 m;
    - map minus truth: −0.027 m.
- **Scattered boards** (`worlds/go2_scattered_boards.sdf`, 0–63 mm under the feet):
    - foot frame above the true surface: +0.0200 m (+0.0196 to +0.0202);
    - foot frame above the mapped surface: +0.041 m;
    - map minus truth: −0.021 m.
    - The robot fell sideways at x ≈ 2.2 m, about 23 s in, while walking onto the boards at 0.18 m/s (OCS2 walks blind).
- **Gentle mesh** (`worlds/go2_gentle_terrain.sdf`, 14–44 mm under the feet):
    - foot frame above the true surface: +0.0200 m (+0.0197 to +0.0203);
    - foot frame above the mapped surface: +0.055 m;
    - map minus truth: −0.035 m.
- **Multi-terrain rough patch** (`worlds/go2_multi_terrain.sdf`, start at x = 12.8 m, 0–48 mm under the feet):
    - foot frame above the true surface: +0.0200 m (+0.0196 to +0.0202);
    - foot frame above the mapped surface: +0.043 m;
    - map minus truth: −0.024 m.
    - The robot crossed the patch (x 12.8 to 15.8 m).
- **Baylands** (`baylands`, gz_quadruped_playground; no ground truth for the mesh terrain):
    - foot frame above the mapped surface: +0.056 m.

**Raw cloud check** (flat world, standing). The D435 ground points, transformed with OCS2's odom and separately with the true base pose, give the same result: −0.039 m at 0.3–1 m range, −0.035 m at 1–2 m and −0.021 m at 2–4 m. OCS2's attitude matched the truth to within 0.1°. The error falls with range, so it is not a pitch error in the extrinsic. That would grow with range.

**Drift compensation.** It is on in `go2_elevation_mapping.yaml` (from `core_param.yaml`). Map error against the truth, as medians over stance samples:

- First pair, flat world:
    - on: −0.141 m; the map sank from −0.044 m to −0.124 m while the robot walked 1.5 m.
    - off: −0.043 m, steady.
- A/B after the reboot (walk 12 s, same settings otherwise):
    - flat, on: −0.042 m;
    - flat, off: −0.036 m;
    - rough tiles, on: −0.017 m;
    - rough tiles, off: −0.035 m.
- The six earlier runs with it on (one per world): −0.021 to −0.043 m.

So drift compensation makes no consistent difference. One run in nine with it on slid to −0.12 m, once. In the others it stayed within the 2–4 cm camera bias, or did slightly better (tiles). It was turned off briefly and then back on, unchanged from the committed configuration. The one slide is worth watching for. A real fix belongs in a later comparison against the custom elevation mapping pipeline.

In all runs, the footholds were exactly 0.020 m above the map, so the new offset is applied.

**OCS2's odom height** follows the truth to within a few millimetres on flat ground. When the robot starts on raised terrain, odom is offset by the starting terrain height (−0.015 to −0.032 m), because OCS2's estimator assumes the feet start at z = 0. This is a constant offset that the map shares, so footholds in odom stay consistent.

## Stairs and Ramp: OCS2 Odom Height While Climbing

Six more runs in `worlds/go2_multi_terrain.sdf`, drift compensation on (`file`) and off. The script is `log/foothold_test/drift_series.py` (traversability). It reports odom base z minus true base z, relative to the start, and stance foot frame − 0.02 − map under the foot. Both are medians in 2 s bins.

- **Stairs from the floor** (start x = 7.2 m): the robot fell at the first 8 cm riser, in both runs. There is no landing at the top (the last step is 0.25 m deep), so it cannot start up there either.
- **12° ramp from the floor** (start x = 1.6 m): the robot stalled against the 10 cm lip at the bottom of the ramp. The true base rose 2 cm (front feet on the lip) and odom did not follow (−0.018 m in both runs).
- **12° ramp, starting on the slope** (x = 3.0 m), walking up:

| Run | True base rise | Odom error | Stance feet vs map |
|---|---|---|---|
| on  | +0.12 m (0.535 → 0.654) | −0.129 m | −0.07 m |
| off | +0.22 m (0.536 → 0.755) | −0.261 m | −0.13 m |

The robot then fell off the 2 m wide ramp in both runs, so each run gives 4–6 s of climbing.

**What this shows.** OCS2's odom height does not rise when the robot climbs: the error equals the height climbed. This is the `linear_kalman` estimator's design. Its observation pins every stance foot at z = 0 (`feet_heights_` is all zeros) and trusts that strongly: `footHeightSensorNoise 0.01` in the Go2 `task.info`, against `footSensorNoisePosition 0.005`. So odom z is the base height above the stance feet, not the world height. On flat ground and small bumps that is the same thing, which is why the earlier runs looked exact.

The map is built in odom, so terrain mapped before the climb ends up too high relative to the robot's feet. That is the negative "stance feet vs map" column. Drift compensation is meant to undo exactly this: it shifts the map toward new measurements. In the one pair it kept the inconsistency smaller (−0.07 m against −0.13 m), but its 0.1 m clamp and α = 0.1 limit how far it can follow. The two runs climbed different amounts, so this is one data point, not a measurement.

**Options, best first:**
1. Keep drift compensation on (done). It is the only z correction the map has, and the one pair where it matters favours it.
2. Stop the estimator pinning the feet at z = 0. Either feed the map height under each stance foot into `feet_heights_`, or let our `state_estimation` package supply odom. Leg odometry would then hold each stance foot fixed where it touched down, rather than at z = 0. Raising `footHeightSensorNoise` (e.g. to 1e3) is a one-line test of the second idea. z would then follow climbs but random-walk slowly, which is what drift compensation or the P1 stance-foot anchor would correct.
3. Anchor the map to the stance feet (proposal P1). This corrects the camera bias and this climb error together.

**Raising `footHeightSensorNoise` to 1000 (tested, reverted).** Two runs with drift compensation on, the value restored to 0.01 afterwards:

- Flat world, 12 s walk: odom z drifted up steadily, by +0.13 m over 30 s. OCS2 holds its base height target in odom, so the robot really sank, from 0.345 m to 0.244 m. With the default value, the same run stayed within 2 mm (`ab_flat_on`).
- Ramp, starting on the slope: odom z was already 0.13 m off before the walk started. The robot slid back and fell off the ramp.

Without the z = 0 observation, the filter's height is unobservable and wanders, and the controller acts on it. So option 2 needs a real height observation: the map height under each stance foot in `feet_heights_`, or an estimator that keeps a stance foot's touchdown height. Simply loosening the noise is not enough. This also means a bad odom height moves the robot, not only the map.

The same estimator also under-reads horizontal distance by about 20% (odom 3.11 m against a true 3.86 m on flat walks), a separate problem.

## What It Means for the Parameters

- `selector.foot_height_offset: 0.02` (done). It is right for every world tested.
- `enable_drift_compensation` stays on (unchanged). An A/B test showed no consistent difference; revisit it when comparing against the custom elevation mapping pipeline.
- Do not fold the map bias into `foot_height_offset`. The map bias depends on range and world (2–4 cm), and a real D435 will have a different one. Anchor the map to the stance feet instead (proposal P1), or find the cause in the simulated camera: depth versus range in Gazebo's point cloud, or the camera frame against the sensor's render pose.
