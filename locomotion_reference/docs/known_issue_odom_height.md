# Known Issue: Odometry Height on Slopes and Stairs

Status: open, not being fixed for now (decided Dec 5th, 2026). This page explains what goes wrong, why, how it was measured, and what has already been ruled out, so the issue can be picked up later without redoing the tests. The measurements are in [foothold_height_test.md](foothold_height_test.md).

## 1. Summary

In simulation, `locomotion_reference` works in the `odom` frame. The footholds, the terrain map and the swing targets all use it, and so does elevation_mapping_cupy's map. That frame comes from the OCS2 controller's Kalman filter in `quadruped_ros2_control` (legubiao's `ocs2_quadruped_controller`). The filter assumes every foot in stance is at height z = 0, which has two effects:

- On flat ground, odom height is correct to within a few millimetres.
- When the robot climbs, odom height does not rise. The odom error equals the height climbed: −0.13 m after 0.12 m and −0.26 m after 0.22 m on a 12° ramp.

The map is built in odom, so terrain mapped before a climb sits too high relative to the robot's feet afterwards: 0.07–0.13 m in the tests. Footholds take their height from that map, so their z is wrong by the same amount on slopes and stairs. On flat ground and small bumps (up to about 5 cm) the problem does not show.

## 2. Where Odometry Comes From

| Item | Value |
|---|---|
| Estimator | `KalmanFilterEstimate`, `controllers/ocs2_quadruped_controller/src/estimator/LinearKalmanFilter.cpp` (`quadruped_ros2_control`) |
| Selected by | `estimator_type`, default `linear_kalman` (`Ocs2QuadrupedController.h`); the Go2 `gazebo.yaml` does not set it |
| Noise parameters | `kalmanFilter` block of `descriptions/unitree/go2_description/config/ocs2/task.info` |
| Output | TF `odom` → `base` and `/odom`. The nodes read it through their `odometry_topic` parameter (the tests set `/odom`; the default is `state_estimation/odom`) |
| Not used | Gazebo ground truth, and our `state_estimation` package |

Ground truth is used only to evaluate tests, in a recorder script and in `go2_sensors.launch.py ground_truth:=true`. It must not be wired into the estimator: the real Go2 has none, and the stack has to behave the same way in sim.

## 3. Why It Happens

The filter's state holds the base position and velocity and the four foot positions. Its measurement vector `y` has three parts:

1. the foot positions relative to the base, from leg kinematics;
2. the foot velocities, from leg kinematics;
3. one height per foot: `feet_heights_`, which is set to zero once and never updated.

For a foot in stance, the height measurement says that foot is at z = 0, with noise `footHeightSensorNoise 0.01`. That is about as strong as the kinematics (`footSensorNoisePosition 0.005`). The filter therefore keeps the stance feet at z = 0 and puts the base at "leg length above the feet". So odom z is the base height above the current stance feet, not the height in the world. Swing feet are down-weighted ×100 and don't matter.

On a slope or stair, the feet are really at z > 0, but the filter pulls them back to 0. The whole robot's odom height then lags the true height by the height of the terrain under the feet.

The same filter under-reads horizontal distance by about 20% (odom 3.11 m against a true 3.86 m on flat walks). Yaw is exact. That is a separate problem.

## 4. What It Does to locomotion_reference

- **Terrain map.** elevation_mapping_cupy transforms each D435 cloud with the odom pose. Cells seen from the bottom of a slope are stored at their height in the odom frame of that moment. After the climb the odom frame has slid down relative to the world, so those cells are too high relative to the robot's current feet.
- **Footholds.** `FootholdSelector` takes the foothold height from the map and adds `selector.foot_height_offset` (0.02 m, the foot sphere radius). If the map is too high under the target, the foothold is too high: swing ends early, and touchdown comes before the planned time. Footholds on terrain seen after the climb are less affected, because they were mapped in the current odom frame.
- **Swing targets.** They inherit the foothold z.
- **OCS2 itself.** It holds its base height target in odom. That is harmless with the z = 0 assumption, but any change to the filter moves the real robot (see §6).

Drift compensation in elevation_mapping_cupy (`enable_drift_compensation: true` in `config/go2_elevation_mapping.yaml`, traversability repository) partly counters this. It shifts the map toward new measurements, by at most `alpha` 0.1 of the mean error per update, and only when the mean error is under `max_drift` 0.1 m. In the one A/B pair on the ramp, the stance feet were 0.07 m off the map with it on and 0.13 m with it off. It stays on.

A separate 2–4 cm low bias in the sim map comes from the simulated D435 or its extrinsic chain, not from odometry. See [foothold_height_test.md](foothold_height_test.md).

## 5. How It Was Measured

- Worlds: `worlds/go2_multi_terrain.sdf` (traversability). 12° ramp: box centre (4, −2), 3 m × 2 m, top at 0.72 m. Staircase: 6 steps of 0.08 m × 0.25 m at x = 8.0–9.5 m, no landing at the top.
- Stack: headless Gazebo, OCS2 controller (blind, trot), `gait_scheduler` and `foothold_planner`, elevation_mapping_cupy.
- Recording at 50 Hz: true pose (gz-transport `/world/<name>/pose/info`), odom pose, each foot in odom and in truth, the map height under each foot, and each foothold.
- Metric: odom z minus true z, relative to the start, plus "stance foot frame − 0.02 − map under the foot" as medians in 2 s bins.

The harness lives only on Aidan's machine, in `traversability/log/foothold_test/` (gitignored): `foothold_test.launch.py`, `record.py`, `run_one.sh`, `analyze.py`, `drift_series.py`. Ask for a copy rather than rebuilding it.

Each run puts the laptop's CPU at 85–89 °C. A 12-run batch once hard-froze the machine, so keep batches to about 4 runs and let it cool between them.

Results:

| Run | What happened | Odom z error |
|---|---|---|
| Stairs from the floor (×2) | fell at the first 8 cm riser | not usable |
| Ramp from the floor (×2) | stalled at the 10 cm lip at the ramp's foot | −0.018 m (body rose 2 cm on the lip) |
| Start on the ramp, walk up, drift comp. on | climbed 0.12 m, then fell off the side | −0.129 m |
| Start on the ramp, walk up, drift comp. off | climbed 0.22 m, then fell off the side | −0.261 m |
| Flat, 30 s | walked 3.4 m | within 2 mm |

The blind controller cannot climb the stairs or the ramp lip, so the climbing samples are short (4–6 s per run).

## 6. Ruled Out

- **Loosening the z = 0 observation** (`footHeightSensorNoise` 0.01 → 1000). Tested and reverted. Without that observation, height is unobservable:
    - odom z drifted +0.13 m over 30 s on flat ground;
    - OCS2 then lowered the real body from 0.345 m to 0.244 m to hold its odom target;
    - on the ramp, the robot slid off before it walked.
- **Ground truth as odometry.** Not allowed (see §2).
- **Folding the error into `foot_height_offset`.** The error depends on how far the robot has climbed, so no constant fits.

## 7. Options for Later

None are started:

1. **A real height observation in the filter.** Fill `feet_heights_` with the map height under each stance foot, so z = 0 becomes "z = terrain". This needs a change to `quadruped_ros2_control`, which is vendored in the traversability repository.
2. **Odometry from our `state_estimation`.** Leg odometry that holds each stance foot at the height where it touched down, instead of at 0. OCS2 would then have to take its state from that estimator.
3. **Anchor the map to the stance feet.** This is proposal P1 in [rough_terrain_proposals.md](rough_terrain_proposals.md). Estimate the offset between the stance feet and the map under them, low-pass it, clamp it, and apply it to the map or the footholds. It also removes the camera bias.
4. **Keep drift compensation** in elevation_mapping_cupy, or an equivalent in the custom elevation mapping pipeline. It is the only correction in place today.

Any option that changes odom z also moves the real robot, because OCS2 tracks its base height in odom. Test on flat ground first, with a 30 s stand and walk, and check that the true body height stays at about 0.345 m.
