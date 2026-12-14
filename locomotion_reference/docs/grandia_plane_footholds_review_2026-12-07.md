# Review: foothold contact planes after grandia2023perceptive

> **Status (2026-12-14):** record, moved here from `docs/handoffs/` when the handoffs were consolidated per package. Kept for the comparison with grandia2023perceptive, proposed changes 1-4, body and leg collisions and the test list (for review, not started). Open work from it is now in [`locomotion_reference.handoff.md`](locomotion_reference.handoff.md); item 6 (planner footprint) is done.

Status (2026-12-07): **for review, not started.** Implement after the sim test matrix of the start-up map initializer, `allow_unknown_start` and the frontier subgoal is in. Every item below changes approved math, so each needs the owner's approval first, and then the five passes (equations in `EECE555x_Project_Diagrams/equations_reference/`, pseudocode stubs, check, code, check).

## Intent

The legged controller's contact model is a flat plane at each foothold, tilted by the surface normal: the foothold height lies on the plane, and the normal tilts the friction cone and the foothold region. Grandia et al. (`docs/references/pdfs/grandia2023perceptive.pdf`, sections III-A, III-B, IV-E) obtain that plane by a least-squares fit over a segmented region of terrain and project each foothold onto it.

## What the code does now

| Step | grandia2023perceptive | Ours | Where |
|---|---|---|---|
| Map pre-processing | Inpainting (minimum along the occlusion border), median filter (III-A) | Mapper plugins (min filter, smoothing); no median filter before the foothold planner | elevation mapper plugin lists |
| Local normal | Covariance plane fit over a 3 x 3 neighbourhood (N = 9): mu = (1/N) sum c_i, S = (1/N) sum c_i c_i^T, Sigma = S - mu mu^T; n = eigenvector of the smallest eigenvalue, sigma_n^2 = that eigenvalue (eq. 1) | Central finite difference, one cell (5 cm) to each side: n = normalize( -dz/dx, -dz/dy, 1 ) | `locomotion_reference/src/foothold_planner/TerrainMap.cpp` `computeSurfaceNormal` (`alg:locomotion-compute-surface-normal`) |
| Foothold height | On the fitted plane | Bilinear interpolation of the 2 x 2 cell centres, else the nearest valid cell | `TerrainMap.cpp` `computeElevation` (`alg:locomotion-compute-elevation`) |
| Steppable cells | sigma_n <= 0.02 m and n_z >= 0.82, at most 35 deg (eq. 2) | The mapper's traversability layer | |
| Plane | Connected steppable regions, the same covariance fit over the whole region; accepted if sigma_n <= 0.025 m, n_z >= 0.87, N >= 4 (eq. 3), else RANSAC; plane = region mean and normal; contour with holes, shrunk by a margin (III-B) | None: each foothold has its own tangent plane | `terrain_plane_segmentation` (traversability repo) implements this step but is not connected |
| Foothold | Nominal below the hip plus Raibert feedback (eq. 12), projected onto the closest segmented plane with a kinematic penalty (eq. 13) | Nominal plus Raibert, then a search over map cells scored by height spread, variance and traversability (the batch search [15] the paper replaces) | `FootholdSelector.cpp` `solveFoothold` |
| MPC contact plane | The plane's normal and a local convex region of it (eq. 21) | The foothold's finite-difference normal; `foothold_mode: convex_region` exists but `support_region` is never filled in sim, so it is inert | `terrain_aware_legged_mpc/src/MessageConversions.cpp:247-268` |
| Base reference | Least-squares fit through the four hip positions on a smoothed torso layer plus h_nom (IV-E) | Not checked | |

Consequence: with a map error of about 2 cm (both mappers, measured against exact ground truth height: mean 2.4-2.6 cm), a finite difference over 10 cm gives a slope error of up to 0.2, about 11 deg of normal noise. The mappers' own normal layers (`surface_normal_x/y/z`) are not read by the foothold planner. Height and normal also come from two different models (bilinear height, finite-difference normal).

Who uses the normal: only our MPC-WBC controller implementation (friction cone, foothold region). The hybrid controller (Legubiao quadruped_ros2_control with our swing leg controller) uses only the foothold height; Legubiao's MPC and WBC keep a flat contact with a +z normal.

## Proposed changes

1. **Covariance plane fit at each foothold (small).** Replace the finite-difference normal with eq. 1 over the known cells of a neighbourhood (radius a parameter; 3 x 3 cells as in the paper), height = the fitted plane at the foothold, normal = the smallest-eigenvalue eigenvector (sign: n_z > 0). Keep the one-sided difference and the nearest valid cell as fallbacks when fewer than 3 cells are known. Affects `alg:locomotion-compute-surface-normal`, `alg:locomotion-compute-elevation`.
2. **Footholds on segmented planes (Grandia's method).** Feed `terrain_plane_segmentation`'s planes (normal, mean, contour with holes) to the foothold planner; select the foothold by eq. 13 (closest point of each plane region to the nominal foothold, plus the kinematic penalty); send the plane's normal and a local convex region of it (the iterative inner approximation, section IV-F) in `Foothold.msg` `support_region`. This makes `foothold_mode: convex_region` live.
3. **Keep the current cell search as a selectable mode**, so each change is tested on and off (as `map_initializer`, `allow_unknown_start` and `unknown_goal_policy` were).
4. **Check the base reference** against IV-E (least-squares fit through the hip positions on a smoothed torso layer).

## Body and leg collisions (added 2026-12-07)

Grandia et al. avoid terrain collisions in the MPC, not by inflating the map: a signed distance field (SDF) is built from the elevation map after raising non-steppable cells by 2 cm and dilating them by one cell (section III-C), and collision spheres stay clear of it (eq. 23, as penalties): the knees of stance legs, the feet and knees of swing legs (Fig. 5). The torso is not a collision body; its height follows a smoothed torso reference layer (IV-E).

Ours: `SwingCollisionConstraints` implements the SDF constraint but is off (`swing_collision_avoidance`) and not fed (nothing builds the SDF in sim). `path_planner` plans for a point robot: elevation_mapping_cupy's `traversability_inflated` (radius 0.25 m) is computed but not read, and elevation_mapping_custom's `applyLethalInflation` belongs to a costmap stage that is not wired.

5. **Build the SDF in sim and enable the knee and foot sphere constraints** (section III-C, eq. 23), with the +2 cm and one-cell dilation of non-steppable cells.
6. **Planner footprint:** have `path_planner` read an inflated layer (or inflate by the Go2's half-width, about 0.2-0.25 m) so the body keeps clear of lethal cells; for elevation_mapping_custom this is the `inflation_owner: costmap` stage.



- The start-up map initializer fills the area under the feet with the plane through the four feet (piecewise linear between them), then copies nearest values outward (dilation, 2 passes of radius 2). A covariance fit across that copied band will see small steps; flat ground is unaffected.
- Filled cells carry high variance (10 m^2 interpolated, 1000 m^2 dilated). If the fit or the plane segmentation weights by variance, decide how seeded cells count.
- `traversability_aware_legged_interfaces/msg/Foothold.msg` already has `normal`, `is_valid`, `is_unknown` and `support_region`; the MPC reads all four.

## Tests to add with the change

- Unit: the covariance fit recovers a known tilted plane exactly, and its normal noise on a plane with 2 cm Gaussian noise is below the finite difference's.
- Unit: eq. 13 projection picks the closest plane point inside the contour and avoids holes.
- Sim: the terrain course and forward stair with our MPC-WBC controller implementation, cell search vs plane projection, comparing falls, waypoint times and foothold normal error against the exact ground truth height.

## References

- `docs/references/pdfs/grandia2023perceptive.pdf`: eq. 1-3 (III-A, III-B), eq. 12-13 (IV-E), eq. 21 (convex foothold constraints), IV-F (local convex approximation).
- Equations already in `EECE555x_Project_Diagrams/equations_reference/`: 09.07 section 7 (convex foothold regions and SDF), `06_terrain_processing/alternatives/06_grandia_sdf_from_elevation_map.md`.
- Code review that found `support_region` unfed: `docs/audits/elevation_mapping_custom_review_2026-12-07.audit.md`.
