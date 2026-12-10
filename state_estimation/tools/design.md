# Design

Analysis and evaluation scripts for state_estimation.

## File Structure

```text
tools/
├── design.md
├── analyze_distance_metric.py
├── analyze_foot_forces.py
├── analyze_foot_slip.py
├── check_integration_options.py
├── evaluate_ocs2_waypoints.py
├── evaluate_run.py
├── evaluate_shadow_run.py
├── evaluate_waypoints.py
├── investigate_distance_bias.py
├── make_worlds.py
├── plot_synthetic_results.py
├── probe_gt_links.py
├── profile_node.py
├── replay_bag.py
├── summarize_level2.py
├── summarize_results.py
└── tune_noise.py
```

Offline analysis, evaluation, tuning and world-generation scripts for the estimator. They are run from the source tree (not installed), import the package from `../state_estimation`, and write into `results/`; the ROS-independent cores they call are documented in [`../state_estimation/design.md`](../state_estimation/design.md).

- [`analyze_distance_metric.py`](analyze_distance_metric.py): How the evaluation's distance numbers depend on the metric (REPORT.md, Task B, hypothesis 7).
- [`analyze_foot_forces.py`](analyze_foot_forces.py): Summarize foot-force magnitudes per driver segment and check the trot contact pattern.
- [`analyze_foot_slip.py`](analyze_foot_slip.py): Separate foot rolling from foot slip during stance, using ground truth (REPORT.md, Task B, hypothesis 3).
- [`check_integration_options.py`](check_integration_options.py): Check a bag from scripts/test_integration_options.sh.
- [`evaluate_ocs2_waypoints.py`](evaluate_ocs2_waypoints.py): Score a waypoint run of the team's trajectory_follower (scripts/run_ocs2_experiment.sh waypoints).
- [`evaluate_run.py`](evaluate_run.py): Evaluate a recorded run: estimate vs ground truth, CSV metrics and a PNG.
- [`evaluate_shadow_run.py`](evaluate_shadow_run.py): Score a shadow-mode run: the controller's own estimate and this EKF against ground truth, on the same run.
- [`evaluate_waypoints.py`](evaluate_waypoints.py): Score a closed-loop waypoint run (scripts/run_waypoint_test.sh) against ground truth.
- [`investigate_distance_bias.py`](investigate_distance_bias.py): Run the distance-bias experiments on recorded bags (REPORT.md, Task B).
- [`make_worlds.py`](make_worlds.py): Generate the Task C Gazebo worlds into worlds/ (reproducible, fixed seed).
- [`plot_synthetic_results.py`](plot_synthetic_results.py): Plot EKF results on synthetic trotting data (no ROS needed).
- [`probe_gt_links.py`](probe_gt_links.py): Check which link the ground truth describes (REPORT.md, Task B, hypothesis 6). Needs a running simulation.
- [`profile_node.py`](profile_node.py): Profile the state estimation node live (Task D). Needs a running simulation
- [`replay_bag.py`](replay_bag.py): Replay a recorded run through the ROS-independent filter and evaluate it.
- [`summarize_level2.py`](summarize_level2.py): Collect the per-run shadow-mode CSVs (tools/evaluate_shadow_run.py) into the Level 2 results table.
- [`summarize_results.py`](summarize_results.py): Collect per-run metrics CSVs into one summary CSV and a Markdown table.
- [`tune_noise.py`](tune_noise.py): Tune EKF noise parameters offline against ground truth.

## Topics

### Classes

- [`LinkProbe`](#linkprobe): Collect Gazebo link poses together with the latest joint state.

### Functions

**[analyze_distance_metric.py](analyze_distance_metric.py)**

- [`compute_mean_along_track_velocity(trajectory: Trajectory, direction: np.ndarray)`](#analyze_distance_metriccompute_mean_along_track_velocity) → `float`: Compute the mean world-frame horizontal velocity component along a direction.
- [`main()`](#analyze_distance_metricmain) → `None`: Print the metric comparison for every bag on the command line.

**[analyze_foot_forces.py](analyze_foot_forces.py)**

- [`get_force_magnitudes_on_grid(run: RunLog, times: np.ndarray)`](#analyze_foot_forcesget_force_magnitudes_on_grid) → `np.ndarray`: Interpolate each foot's |f| onto a common time grid, (N, 4).
- [`compute_pattern_metrics(contact: np.ndarray, duration: float)`](#analyze_foot_forcescompute_pattern_metrics) → `dict`: Return diagonal-pair agreement, pattern shares and transition rate.
- [`run_analysis(bag_dir: str, threshold: float, prefix: str)`](#analyze_foot_forcesrun_analysis) → `None`: Summarize foot-force magnitudes per driver segment, check the trot pattern for candidate thresholds and plot it.
- [`compute_contact_flags_rows(magnitudes: np.ndarray, threshold: float)`](#analyze_foot_forcescompute_contact_flags_rows) → `np.ndarray`: Apply is_foot_in_stance to every row of an (N, 4) array.

**[analyze_foot_slip.py](analyze_foot_slip.py)**

- [`run_slip_analysis(bag: str)`](#analyze_foot_sliprun_slip_analysis) → `dict`: Sum measured foot-centre drift, rolling prediction and slip over every stance phase of one bag.
- [`main()`](#analyze_foot_slipmain) → `None`: Print the slip analysis for every bag on the command line.

**[check_integration_options.py](check_integration_options.py)**

- [`get_tf_samples(bag_path: str, parent: str = 'odom', child: str = 'base')`](#check_integration_optionsget_tf_samples) → `dict[float, np.ndarray]`: Return stamp -> translation (3,) for parent -> child transforms on /tf.
- [`main(bag: str)`](#check_integration_optionsmain) → `None`: Print the /tf consistency check and the twist RMSE in the world and base frames for one bag.

**[evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)**

- [`load_path_waypoints(bag_path: str)`](#evaluate_ocs2_waypointsload_path_waypoints) → `np.ndarray`: Load the waypoints of a run, odom frame: the last /path in the bag, else <bag>_logs/waypoints.txt.
- [`apply_world_from_odom_transform(xy: np.ndarray, odom_origin: np.ndarray, odom_yaw: float, world_origin: np.ndarray, world_yaw: float)`](#evaluate_ocs2_waypointsapply_world_from_odom_transform) → `np.ndarray`: Apply the planar transform that ties the odom frame to the world at one instant.
- [`compute_reach_rows(estimate_times: np.ndarray, estimate_xy: np.ndarray, waypoints: np.ndarray, tolerance: float, end_time: float)`](#evaluate_ocs2_waypointscompute_reach_rows) → `list[dict]`: Compute when the estimate reached each waypoint, as the follower decides it.
- [`save_waypoint_rows(path: str, rows: list[dict])`](#evaluate_ocs2_waypointssave_waypoint_rows) → `None`: Save the per-waypoint rows as CSV.
- [`visualize_waypoint_run(path: str, title: str, truth_xy: np.ndarray, estimate_world_xy: np.ndarray, waypoints_world: np.ndarray, start_xy: np.ndarray)`](#evaluate_ocs2_waypointsvisualize_waypoint_run) → `None`: Plot the commanded waypoints, the true path and the estimate (feedback) in the world frame and save the figure.
- [`run_ocs2_waypoint_evaluation(bag: str, name: str, out_dir: str, twist_frame: str, tolerance: float)`](#evaluate_ocs2_waypointsrun_ocs2_waypoint_evaluation) → `list[dict]`: Score one waypoint run: save the per-waypoint CSV and the figure, and return the rows.
- [`main()`](#evaluate_ocs2_waypointsmain) → `None`: Parse the command line, score the run and print one line per waypoint.

**[evaluate_run.py](evaluate_run.py)**

- [`get_odometry_trajectory(odom: OdometryLog, twist_frame: str = 'base')`](#evaluate_runget_odometry_trajectory) → `Trajectory`: Trajectory from a bag_reader.OdometryLog.
- [`get_run_window(run: RunLog, truth: Trajectory)`](#evaluate_runget_run_window) → `tuple[float, float, float]`: Get the evaluation window for a run: (t_start, t_end, fall_time or NaN).
- [`get_fall_truncated_end(truth: Trajectory, t_start: float, t_end: float)`](#evaluate_runget_fall_truncated_end) → `tuple[float, float]`: End the window FALL_MARGIN_S before the truth height first drops below STUMBLE_HEIGHT_M.
- [`compute_total_yaw_change(traj: Trajectory)`](#evaluate_runcompute_total_yaw_change) → `float`: Net heading change of a trajectory over its span, deg (unwrapped).
- [`write_metrics_csv(path: str, row: dict)`](#evaluate_runwrite_metrics_csv) → `None`: Write one metrics row with a header.
- [`run_plot(errors: ErrorSeries, metrics: dict, title: str, path: str)`](#evaluate_runrun_plot) → `None`: Four-panel figure: path, position error, velocity, attitude error.
- [`run_evaluation(run: RunLog, estimate_traj: Trajectory, run_name: str, out_dir: str, title: str, extra: dict | None = None)`](#evaluate_runrun_evaluation) → `dict`: Compute, save and return metrics for one estimate of one run.
- [`get_arguments()`](#evaluate_runget_arguments) → `argparse.Namespace`: Parse the command line.
- [`main()`](#evaluate_runmain) → `None`: Score the bag's estimate topic and print the metrics.

**[evaluate_shadow_run.py](evaluate_shadow_run.py)**

- [`compute_cumulative_path_length(times: np.ndarray, positions: np.ndarray, period: float = PATH_SAMPLE_PERIOD)`](#evaluate_shadow_runcompute_cumulative_path_length) → `tuple[np.ndarray, np.ndarray]`: Compute the horizontal path length walked up to each point of a regular time grid.
- [`compute_distance_error_series(errors: ErrorSeries)`](#evaluate_shadow_runcompute_distance_error_series) → `tuple[np.ndarray, np.ndarray]`: Compute the distance error over time, ( L_est( t ) - L_gt( t ) ) / L_gt( t ) * 100, %.
- [`build_metrics_row(run_name: str, scenario: str, label: str, estimate: Trajectory, truth: Trajectory, window: tuple)`](#evaluate_shadow_runbuild_metrics_row) → `tuple[dict, ErrorSeries]`: Score one estimate over the run window; return the metrics row and the error series.
- [`load_first_command_time(bag: str, run: RunLog)`](#evaluate_shadow_runload_first_command_time) → `float`: Load the stamp-time of the first /cmd_vel after "trot_in_place": the start of the walk when the "walk" segment was not recorded.
- [`build_corner_rows(run_name: str, run: RunLog, truth: Trajectory, estimates: dict, bag: str, tolerance: float)`](#evaluate_shadow_runbuild_corner_rows) → `list[dict]`: Score the waypoint corners: true distance when the follower reached each, and every estimate's error there.
- [`save_rows(path: str, rows: list[dict])`](#evaluate_shadow_runsave_rows) → `None`: Save rows (same keys) as CSV, floats with 5 significant digits.
- [`visualize_shadow_run(path: str, title: str, errors_by_label: dict)`](#evaluate_shadow_runvisualize_shadow_run) → `None`: Four panels: top-down paths, distance error over time, horizontal position error, attitude error; save the figure.
- [`run_shadow_evaluation(bag: str, name: str, out_dir: str, tolerance: float, replay_estimate: Trajectory | None = None)`](#evaluate_shadow_runrun_shadow_evaluation) → `tuple[list, list]`: Score a shadow-mode run; save the metrics CSV, the corner CSV (waypoint runs) and the figure.
- [`main()`](#evaluate_shadow_runmain) → `None`: Parse the command line, score the run and print the metrics.

**[evaluate_waypoints.py](evaluate_waypoints.py)**

- [`get_events(bag_path: str)`](#evaluate_waypointsget_events) → `list[dict]`: Read the follower's JSON events from the bag.
- [`get_events_from_log(log_path: str)`](#evaluate_waypointsget_events_from_log) → `list[dict]`: Fallback: parse the JSON events the follower also writes to its log.
- [`run_waypoint_evaluation(bag: str, name: str, out_dir: str)`](#evaluate_waypointsrun_waypoint_evaluation) → `list[dict]`: Score a closed-loop waypoint run: write the per-corner CSV and the figure, and return the rows.

**[investigate_distance_bias.py](investigate_distance_bias.py)**

- [`load_case(bag: str, urdf: str)`](#investigate_distance_biasload_case) → `tuple`: Load a bag and precompute inputs, foot angular velocities and window (cached per process).
- [`run_variant(args: tuple[str, str, str])`](#investigate_distance_biasrun_variant) → `dict`: Replay one bag with one variant and score it.
- [`main()`](#investigate_distance_biasmain) → `None`: Run every variant on every bag in parallel, write the CSV and print per-variant means.

**[make_worlds.py](make_worlds.py)**

- [`get_slab_models(count: int = 70, seed: int = 7)`](#make_worldsget_slab_models) → `str`: SDF for `count` static slabs avoiding the spawn area.
- [`run_generation()`](#make_worldsrun_generation) → `list[str]`: Generate the Task C worlds into WORLDS_DIR.

**[plot_synthetic_results.py](plot_synthetic_results.py)**

- [`run_plot(output_path: str = 'ekf_synthetic_results.png')`](#plot_synthetic_resultsrun_plot) → `dict`: Run the EKF on 10 s of synthetic trotting data, plot it against the truth and IMU-only dead reckoning, and save the figure.

**[probe_gt_links.py](probe_gt_links.py)**

- [`main()`](#probe_gt_linksmain) → `None`: Collect samples for the requested time and print the base-link and foot comparisons.

**[profile_node.py](profile_node.py)**

- [`get_cpu_seconds()`](#profile_nodeget_cpu_seconds) → `float`: Get the user + system CPU time of this process, s.
- [`main()`](#profile_nodemain) → `None`: Profile a StateEstimationNode in this process and write the timing statistics as JSON.

**[replay_bag.py](replay_bag.py)**

- [`get_node_parameters(config_path: str, overrides: list[str] | None = None)`](#replay_bagget_node_parameters) → `dict`: Read the node's ros__parameters (flattened, 'noise.x' keys) and apply key=value overrides.
- [`get_noise(params: dict)`](#replay_bagget_noise) → `EkfNoise`: Build EkfNoise from flattened parameters (missing keys keep dataclass defaults).
- [`get_replay_options(params: dict)`](#replay_bagget_replay_options) → `dict`: Return the non-noise keyword arguments for replay.run_replay.
- [`main()`](#replay_bagmain) → `None`: Parse the command line, replay the bag through the filter, evaluate the replay and print the metrics.

**[summarize_level2.py](summarize_level2.py)**

- [`load_rows(path: str)`](#summarize_level2load_rows) → `list[dict]`: Load a CSV as a list of dicts (empty if the file does not exist).
- [`compute_mean_absolute(rows: list[dict], key: str)`](#summarize_level2compute_mean_absolute) → `float`: Mean of |value| over rows with a finite value (NaN if none).
- [`build_summary_rows(rows: list[dict])`](#summarize_level2build_summary_rows) → `list[dict]`: Per scenario and overall, per estimator: the mean absolute value of every COLUMNS metric.
- [`convert_value_to_text(value: str | float | None, fmt: str)`](#summarize_level2convert_value_to_text) → `str`: Format a CSV value for the Markdown table ('–' for NaN or empty).
- [`save_markdown(path: str, rows: list[dict], summary: list[dict], corners: list[dict])`](#summarize_level2save_markdown) → `None`: Write the per-run table, the means and the corner table as Markdown.
- [`save_csv(path: str, rows: list[dict])`](#summarize_level2save_csv) → `None`: Save rows (union of keys, in first-seen order) as CSV.
- [`main()`](#summarize_level2main) → `None`: Collect the runs given on the command line and write the tables.

**[summarize_results.py](summarize_results.py)**

- [`get_rows(paths: list[str])`](#summarize_resultsget_rows) → `list[dict]`: Read every metrics CSV into one list of rows.
- [`get_cell(row: dict, key: str, fmt: str | None)`](#summarize_resultsget_cell) → `str`: Get the Markdown text of one cell of the summary table.
- [`run_summary(prefix: str, paths: list[str])`](#summarize_resultsrun_summary) → `None`: Collect per-run metrics CSVs into <prefix>.csv and a Markdown table <prefix>.md, and print the table.

**[tune_noise.py](tune_noise.py)**

- [`compute_run_cost(metrics: dict, standing: bool)`](#tune_noisecompute_run_cost) → `float`: Scalar cost for one run; each term is normalized by a 'good enough' scale.
- [`get_case(bag: str, urdf: str)`](#tune_noiseget_case) → `tuple`: Load and cache one run's replay inputs, truth and window (per process).
- [`run_case(args: tuple)`](#tune_noiserun_case) → `tuple[str, dict, float]`: Replay one bag with one noise setting; return (bag, metrics, cost).
- [`run_cases(pool: ProcessPoolExecutor, bags: list[str], noise: EkfNoise, options: dict, urdf: str)`](#tune_noiserun_cases) → `tuple[float, list]`: Replay every bag with one noise setting in the process pool.
- [`main()`](#tune_noisemain) → `None`: Tune the noise parameters by coordinate descent on the training bags, log every evaluation and print the results.

### Constants

**[analyze_distance_metric.py](analyze_distance_metric.py)**: `PERIODS`

**[analyze_foot_forces.py](analyze_foot_forces.py)**: `PERCENTILES`, `CANDIDATE_THRESHOLDS`, `SETTLE_S`

**[analyze_foot_slip.py](analyze_foot_slip.py)**: `MIN_STANCE_S`

**[evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)**: `DEFAULT_TOLERANCE`, `PATH_TOPIC`, `ODOM_TOPIC`, `CSV_COLUMNS`

**[evaluate_run.py](evaluate_run.py)**: `FALL_HEIGHT_M`, `STUMBLE_HEIGHT_M`, `FALL_MARGIN_S`, `MIN_WINDOW_S`

**[evaluate_shadow_run.py](evaluate_shadow_run.py)**: `BUILTIN_TOPIC`, `SEGMENT_TOPIC`, `COMMAND_TOPIC`, `SHADOW_TOPIC`, `DEFAULT_TOLERANCE`, `METRIC_COLUMNS`, `STYLE`

**[investigate_distance_bias.py](investigate_distance_bias.py)**: `VARIANTS`, `KEYS`, `_CASES`

**[make_worlds.py](make_worlds.py)**: `WORLDS_DIR`, `HEADER`, `FOOTER`, `SURFACE`

**[probe_gt_links.py](probe_gt_links.py)**: `DYNAMIC_POSE_TOPIC`, `DEFAULT_DURATION_S`, `SPIN_TIMEOUT_S`

**[profile_node.py](profile_node.py)**: `WARMUP_S`

**[replay_bag.py](replay_bag.py)**: `PKG_DIR`, `DEFAULT_CONFIG`

**[summarize_level2.py](summarize_level2.py)**: `COLUMNS`, `LABELS`, `ORDER`

**[summarize_results.py](summarize_results.py)**: `COLUMNS`

**[tune_noise.py](tune_noise.py)**: `TUNED_NAMES`, `FACTORS`, `_CASES`

## Classes

### LinkProbe

Collect Gazebo link poses together with the latest joint state.

**File:** [probe_gt_links.py](probe_gt_links.py)

#### Initializers

- `__init__(self)`: Start with no samples.

#### Instance Attributes

Name-mangled (`self.__name`); privacy is not enforced.

- `__samples`
- `__joint_positions`

#### Instance Methods

- [`joint_states_callback(self, message: JointState)`](#linkprobejoint_states_callback) → `None`: Store the latest joint angles.
- [`pose_callback(self, message: Pose_V)`](#linkprobepose_callback) → `None`: Store every entity pose, with the latest joint angles, once the model and feet are present.
- [`get_samples(self)`](#linkprobeget_samples) → `list[tuple[dict, dict]]`: Get the collected (entity poses, joint angles) samples.

## Functions

### analyze_distance_metric.compute_mean_along_track_velocity

Compute the mean world-frame horizontal velocity component along a direction.

**File:** [analyze_distance_metric.py](analyze_distance_metric.py)

**Declaration:**

```python
def compute_mean_along_track_velocity( trajectory : Trajectory, direction : np.ndarray ) -> float:
```

#### Parameters

- `trajectory` (`Trajectory`): Trajectory with base-frame velocities.
- `direction` (`np.ndarray`): Unit direction in the world xy plane; shape (2,).

#### Returns

- `float`: mean_k( ( R_k v_body,k )_xy . u ), m/s; estimate noise does not inflate it.

#### Mathematical Pseudocode

```text
mean_k( ( R_k v_k )_xy . u )
```

### analyze_distance_metric.main

Print the metric comparison for every bag on the command line.

**File:** [analyze_distance_metric.py](analyze_distance_metric.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
Q = noise parameters from the default node config
for each bag:  inputs, w_foot, truth, [ t0, t1 ] = load_case( bag )
    for each variant in ( baseline, rolling with w_foot ):
        e = compute_error_series( replay( inputs, Q, variant ), truth, t0, t1 )
        for each period h in PERIODS:  L_gt = L( truth, h ),  L_est = L( est, h ),  path error = L_est / L_gt - 1
        d = p_gt,xy( end ) - p_gt,xy( start ),  u = d / |d|
        net error      = ( ( p_est,xy( end ) - p_est,xy( start ) ) . u ) / |d| - 1
        speed error    = mean | v_est,xy | / mean | v_gt,xy | - 1
        along error    = mean v_est,along( u ) / mean v_gt,along( u ) - 1
        print every error in %
```

### analyze_foot_forces.get_force_magnitudes_on_grid

Interpolate each foot's |f| onto a common time grid, (N, 4).

**File:** [analyze_foot_forces.py](analyze_foot_forces.py)

**Declaration:**

```python
def get_force_magnitudes_on_grid( run : RunLog, times : np.ndarray ) -> np.ndarray:
```

#### Parameters

- `run` (`RunLog`): Recorded run with per-foot force samples (force_times, force_vectors), s and N.
- `times` (`np.ndarray`): Common time grid, s; shape (N,).

#### Returns

- `ndarray, shape (N, 4)`: |f_i|( t ) for FL, FR, RL, RR, N, linearly interpolated.

#### Algorithmic Pseudocode

```text
for each foot i:  m_i( t ) = interp( t, t_i,k, | f_i,k | )
stack the four columns
```

### analyze_foot_forces.compute_pattern_metrics

Return diagonal-pair agreement, pattern shares and transition rate.

**File:** [analyze_foot_forces.py](analyze_foot_forces.py)

**Declaration:**

```python
def compute_pattern_metrics( contact : np.ndarray, duration : float ) -> dict:
```

#### Parameters

- `contact` (`np.ndarray`): Stance flags FL, FR, RL, RR, (N, 4).
- `duration` (`float`): Time span, s.

#### Returns

- `dict`: FL==RR and FR==RL agreement, share of 1001 / 0110 / 1111 samples, and mean flag transitions per foot per second (ideal trot at 0.45 s period: 4.4 /s).

#### Mathematical Pseudocode

```text
pattern_k = the four flags of sample k as a "0"/"1" string
fl_eq_rr = mean_k( c_FL,k == c_RR,k ),  fr_eq_rl = mean_k( c_FR,k == c_RL,k )
share_p  = mean_k( pattern_k == p )  for p in 1001, 0110, 1111
transitions_per_s = mean_i( sum_k | c_i,k+1 != c_i,k | ) / duration
```

### analyze_foot_forces.run_analysis

Summarize foot-force magnitudes per driver segment, check the trot pattern for candidate thresholds and plot it.

**File:** [analyze_foot_forces.py](analyze_foot_forces.py)

**Declaration:**

```python
def run_analysis( bag_dir : str, threshold : float, prefix : str ) -> None:
```

#### Parameters

- `bag_dir` (`str`): rosbag2 directory of the run.
- `threshold` (`float`): Stance threshold used for the plot, N.
- `prefix` (`str`): Output path prefix.

#### Algorithmic Pseudocode

```text
segments = driver segments with a finite end
for each segment, skipping the first SETTLE_S:  write percentiles of | f_i | per foot
for each candidate threshold and each "forward" segment:
    contact = | f_i | > threshold ;  write compute_pattern_metrics( contact, duration )
plot 2 s of the first walking segment (from 2 s in): | f_i |( t ) and contact_i( t )
```

### analyze_foot_forces.compute_contact_flags_rows

Apply is_foot_in_stance to every row of an (N, 4) array.

**File:** [analyze_foot_forces.py](analyze_foot_forces.py)

**Declaration:**

```python
def compute_contact_flags_rows( magnitudes : np.ndarray, threshold : float ) -> np.ndarray:
```

#### Parameters

- `magnitudes` (`np.ndarray`): |f_i| for FL, FR, RL, RR per sample, N; shape (N, 4).
- `threshold` (`float`): Stance threshold, N.

#### Returns

- `ndarray of bool, shape (N, 4)`: contact_k,i = |f_k,i| > threshold.

#### Mathematical Pseudocode

```text
contact_k = is_foot_in_stance( | f_k |, threshold )  for every row k
```

### analyze_foot_slip.run_slip_analysis

Sum measured foot-centre drift, rolling prediction and slip over every stance phase of one bag.

**File:** [analyze_foot_slip.py](analyze_foot_slip.py)

**Declaration:**

```python
def run_slip_analysis( bag : str ) -> dict:
```

#### Parameters

- `bag` (`str`): Bag directory.

#### Returns

- `dict`: Base travel, drift along travel, rolling prediction, slip along and |slip| across travel (m), and the count.

#### Algorithmic Pseudocode

```text
see the module docstring; per bag:
keep samples with t0 + 3 s < t < t1 ;  contact_i = | f_i | > 15 N
for each foot i and each stance phase [ a, b ) longer than MIN_STANCE_S:
    c = p_gt + R_gt s_i  at a and b - 1 ;  dc_meas = c( b - 1 ) - c( a )
    dc_roll = sum_k R_k v_c,body,k dt_k   (rolling foot-centre velocity)
    d = p_gt,xy( b - 1 ) - p_gt,xy( a ) ;  skip if | d | < 1 mm ;  u = d / | d | ,  n = u rotated by +90 deg
    travel += | d | ,  meas += dc_meas,xy . u ,  roll += dc_roll,xy . u
    slip += ( dc_meas - dc_roll )_xy . u ,  slip_lat += | ( dc_meas - dc_roll )_xy . n | ,  n_phases += 1
```

### analyze_foot_slip.main

Print the slip analysis for every bag on the command line.

**File:** [analyze_foot_slip.py](analyze_foot_slip.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
for each bag in sys.argv[ 1: ]:  t = run_slip_analysis( bag )
    print drift, rolling prediction and slip as % of the base travel t[ "travel" ]
```

### check_integration_options.get_tf_samples

Return stamp -> translation (3,) for parent -> child transforms on /tf.

**File:** [check_integration_options.py](check_integration_options.py)

**Declaration:**

```python
def get_tf_samples( bag_path : str, parent : str = "odom", child : str = "base" ) -> dict[ float, np.ndarray ]:
```

#### Parameters

- `bag_path` (`str`): rosbag2 directory.
- `parent` (`str`): Parent frame id of the transforms to keep.
- `child` (`str`): Child frame id of the transforms to keep.

#### Returns

- `dict[ float, ndarray ]`: Header stamp (s, rounded to 1 us) -> translation ( x, y, z ) of the parent -> child transform, m.

#### Algorithmic Pseudocode

```text
for each /tf message and each transform in it with frame_id == parent and child_frame_id == child:
    out[ round( sec + 1e-9 nanosec, 6 ) ] = ( t_x, t_y, t_z )
```

### check_integration_options.main

Print the /tf consistency check and the twist RMSE in the world and base frames for one bag.

**File:** [check_integration_options.py](check_integration_options.py)

**Declaration:**

```python
def main( bag : str ) -> None:
```

#### Parameters

- `bag` (`str`): rosbag2 directory recorded by scripts/test_integration_options.sh.

#### Algorithmic Pseudocode

```text
tf = odom -> base translations on /tf ;  max_k | tf( t_k ) - p_est,k |  over stamps present in both
t_fall = 1 s before the truth height first drops below 0.25 m after first being above it (inf if never)
walking = | v_gt,xy | > 0.05 m/s and t < t_fall
v_world,gt = R_gt v_body,gt ;  v_pub = published linear twist interpolated at the truth stamps
RMSE_frame = sqrt( mean | v_pub - v_frame,gt |^2 )  for frame in ( world, base )
yaw span = range of unwrapped atan2( R_10, R_00 ) while walking
```

### evaluate_ocs2_waypoints.load_path_waypoints

Load the waypoints of a run, odom frame: the last /path in the bag, else <bag>_logs/waypoints.txt.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def load_path_waypoints( bag_path : str ) -> np.ndarray:
```

#### Parameters

- `bag_path` (`str`): rosbag2 directory of the run.

#### Returns

- `ndarray, shape (K, 2)`: Waypoints, odom frame, m.

#### Exceptions

- `RuntimeError`: If neither the bag nor the waypoint file has them.

#### Algorithmic Pseudocode

```text
path = last /path message in the bag
if found: return its (x, y) ;  else: return the rows of <bag>_logs/waypoints.txt
```

### evaluate_ocs2_waypoints.apply_world_from_odom_transform

Apply the planar transform that ties the odom frame to the world at one instant.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def apply_world_from_odom_transform( xy           : np.ndarray,
                                     odom_origin  : np.ndarray,
                                     odom_yaw     : float,
                                     world_origin : np.ndarray,
                                     world_yaw    : float ) -> np.ndarray:
```

#### Parameters

- `xy` (`np.ndarray`): Positions, odom frame, m; shape (2,).
- `odom_origin` (`np.ndarray`): p_o0 and p_w0: the estimate's and the truth's position at the tie instant, m; shape (2,).
- `odom_yaw` (`float`): psi_o0 and psi_w0: their headings at that instant, rad.
- `world_origin` (`np.ndarray`): p_o0 and p_w0: the estimate's and the truth's position at the tie instant, m; shape (2,).
- `world_yaw` (`float`): psi_o0 and psi_w0: their headings at that instant, rad.

#### Returns

- `ndarray, shape (N, 2)`: p_w = p_w0 + R( psi_w0 ) R( psi_o0 )^T ( p_o - p_o0 ), world frame, m.

#### Algorithmic Pseudocode

```text
p_w = p_w0 + R( psi_w0 ) R( psi_o0 )^T ( p_o - p_o0 )      (row vectors: ( p_o - p_o0 ) R( psi_o0 ) R( psi_w0 )^T)
```

### evaluate_ocs2_waypoints.compute_reach_rows

Compute when the estimate reached each waypoint, as the follower decides it.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def compute_reach_rows( estimate_times : np.ndarray, estimate_xy : np.ndarray, waypoints : np.ndarray, tolerance : float, end_time : float ) -> list[ dict ]:
```

#### Parameters

- `estimate_times` (`np.ndarray`): Estimate stamps from the start of the walk, s; shape (N,).
- `estimate_xy` (`np.ndarray`): Estimated positions, odom frame, m; shape (N, 2).
- `waypoints` (`np.ndarray`): Waypoints, odom frame, m; shape (K, 2).
- `tolerance` (`float`): The follower's distance_tolerance, m.
- `end_time` (`float`): Stamp of the end row (start of "trot_stop"), s.

#### Returns

- `list[ dict ]`: One row per waypoint up to the first one not reached ("reached" or "not_reached", with "time" and the waypoint index), then an "end" row.

#### Algorithmic Pseudocode

```text
k0 = 0
for each waypoint w_k in order:  t_k = first time at or after k0 with | p - w_k | <= tolerance  (else not reached: stop)
append an "end" row at end_time for the last waypoint
```

### evaluate_ocs2_waypoints.save_waypoint_rows

Save the per-waypoint rows as CSV.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def save_waypoint_rows( path : str, rows : list[ dict ] ) -> None:
```

#### Parameters

- `path` (`str`): Output CSV path.
- `rows` (`list[dict]`): Rows with every key in CSV_COLUMNS; floats are written with 4 decimals.

#### Algorithmic Pseudocode

```text
header = CSV_COLUMNS ;  for each row: write row[ c ] for c in CSV_COLUMNS ( "%.4f" for floats )
```

### evaluate_ocs2_waypoints.visualize_waypoint_run

Plot the commanded waypoints, the true path and the estimate (feedback) in the world frame and save the figure.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def visualize_waypoint_run( path : str, title : str, truth_xy : np.ndarray, estimate_world_xy : np.ndarray, waypoints_world : np.ndarray,
                            start_xy : np.ndarray ) -> None:
```

#### Parameters

- `path` (`str`): Output image path.
- `title` (`str`): Figure title.
- `truth_xy` (`np.ndarray`): True positions, world frame, m; shape (N, 2).
- `estimate_world_xy` (`np.ndarray`): Estimated positions mapped into the world frame, m; shape (M, 2).
- `waypoints_world` (`np.ndarray`): Waypoints mapped into the world frame, m; shape (K, 2).
- `start_xy` (`np.ndarray`): True position at the walk start, world frame, m (the first point of the commanded polyline); shape (2,).

#### Algorithmic Pseudocode

```text
plot [ start, w_1 ... w_K ] dashed, the true path and the estimate, equal axes ;  save and close
```

### evaluate_ocs2_waypoints.run_ocs2_waypoint_evaluation

Score one waypoint run: save the per-waypoint CSV and the figure, and return the rows.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def run_ocs2_waypoint_evaluation( bag : str, name : str, out_dir : str, twist_frame : str, tolerance : float ) -> list[ dict ]:
```

#### Parameters

- `bag` (`str`): rosbag2 directory (needs /odom, /ground_truth/odom and the driver segments).
- `name` (`str`): Output naming: <out_dir>/<name>_ocs2_waypoints.csv and .png.
- `out_dir` (`str`): Output naming: <out_dir>/<name>_ocs2_waypoints.csv and .png.
- `twist_frame` (`str`): Frame of the /odom twist ("base" or "world").
- `tolerance` (`float`): The follower's distance_tolerance, m.

#### Returns

- `list[ dict ]`: The CSV rows (CSV_COLUMNS).

#### Algorithmic Pseudocode

```text
t0 = start of "walk";  tie odom to world with the estimate and truth poses at t0
rows = compute_reach_rows( estimate after t0, waypoints, tolerance )
for each row:  err = | truth( t ) - world( w ) |,  estimator_err = | world( odom( t ) ) - truth( t ) |
save the CSV and the figure
```

### evaluate_ocs2_waypoints.main

Parse the command line, score the run and print one line per waypoint.

**File:** [evaluate_ocs2_waypoints.py](evaluate_ocs2_waypoints.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
arguments = bag_dir, run_name, [ out_dir ], --twist-frame, --tolerance
rows = run_ocs2_waypoint_evaluation( arguments ) ;  print each row
```

### evaluate_run.get_odometry_trajectory

Trajectory from a bag_reader.OdometryLog.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def get_odometry_trajectory( odom : OdometryLog, twist_frame : str = "base" ) -> Trajectory:
```

#### Parameters

- `odom` (`OdometryLog`): Recorded odometry.
- `twist_frame` (`str`): "base" (REP 105) or "world": the frame the recorded linear twist is in.

#### Returns

- `evaluation.Trajectory`: With base-frame velocity.

#### Algorithmic Pseudocode

```text
trajectory = odometry with its twist as base-frame velocity
if the twist is world-frame:  v_base = R^T v_world  per sample
```

### evaluate_run.get_run_window

Get the evaluation window for a run: (t_start, t_end, fall_time or NaN).

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def get_run_window( run : RunLog, truth : Trajectory ) -> tuple[ float, float, float ]:
```

#### Parameters

- `run` (`RunLog`): Recorded run (its driver segments give the nominal window).
- `truth` (`Trajectory`): Ground truth, world frame (its height cuts the window short if the robot stumbles).

#### Returns

- `tuple[ float, float, float ]`: Window start and end, s (stamp time), and the fall time, s, or NaN if the robot stayed up.

#### Algorithmic Pseudocode

```text
[ t_start, t_end ] = evaluation window of the driver segments
t_end, t_fall = get_fall_truncated_end( truth, t_start, t_end )
```

### evaluate_run.get_fall_truncated_end

End the window FALL_MARGIN_S before the truth height first drops below STUMBLE_HEIGHT_M.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def get_fall_truncated_end( truth : Trajectory, t_start : float, t_end : float ) -> tuple[ float, float ]:
```

#### Parameters

- `truth` (`Trajectory`): Ground truth, world frame.
- `t_start` (`float`): Window start, s.
- `t_end` (`float`): Nominal window end, s.

#### Returns

- `tuple[float, float]`: (window end, fall time or NaN if the robot stayed up).

#### Algorithmic Pseudocode

```text
t_fall = first t in ( t_start, t_end ) with z_gt( t ) < STUMBLE_HEIGHT_M ;  if none: return t_end, NaN
t_end' = max( t_start + MIN_WINDOW_S, t_fall - FALL_MARGIN_S )
```

### evaluate_run.compute_total_yaw_change

Net heading change of a trajectory over its span, deg (unwrapped).

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def compute_total_yaw_change( traj : Trajectory ) -> float:
```

#### Parameters

- `traj` (`Trajectory`): Trajectory with rotations R_k, shape (N, 3, 3).

#### Returns

- `float`: psi_N-1 - psi_0 with psi unwrapped, deg.

#### Mathematical Pseudocode

```text
psi_k = unwrap( yaw( R_k ) ) ;  return degrees( psi_N-1 - psi_0 )
```

### evaluate_run.write_metrics_csv

Write one metrics row with a header.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def write_metrics_csv( path : str, row : dict ) -> None:
```

#### Parameters

- `path` (`str`): Output CSV path.
- `row` (`dict`): Column name -> value; floats are written with 5 significant digits.

#### Algorithmic Pseudocode

```text
header = keys of row ;  write the values ( "%.5g" for floats )
```

### evaluate_run.run_plot

Four-panel figure: path, position error, velocity, attitude error.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def run_plot( errors : ErrorSeries, metrics : dict, title : str, path : str ) -> None:
```

#### Parameters

- `errors` (`ErrorSeries`): Truth and aligned estimate over the window.
- `metrics` (`dict`): Metrics from evaluation.compute_metrics (used in the titles).
- `title` (`str`): First line of the figure title.
- `path` (`str`): Output image path.

#### Algorithmic Pseudocode

```text
top-left: top-down path ( x, y ) of truth and estimate
top-right: | e_xy |( t ) and e_z( t )
bottom-left: v_x, v_y in the base frame, truth and estimate
bottom-right: roll, pitch and yaw errors, deg
title with the distance, final xy and yaw errors ;  save and close
```

### evaluate_run.run_evaluation

Compute, save and return metrics for one estimate of one run.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def run_evaluation( run : RunLog, estimate_traj : Trajectory, run_name : str, out_dir : str, title : str, extra : dict | None = None ) -> dict:
```

#### Parameters

- `run` (`RunLog`): Recorded run (needs ground truth and driver segments).
- `estimate_traj` (`Trajectory`): Estimate to score (live or replayed).
- `run_name` (`str`): Output naming.
- `out_dir` (`str`): Output naming.
- `title` (`str`): Output naming.
- `extra` (`dict | None`): Additional columns placed first in the CSV row. Optional.

#### Returns

- `dict`: The CSV row.

#### Exceptions

- `RuntimeError`: If the bag has no /ground_truth/odom.

#### Algorithmic Pseudocode

```text
truth = ground-truth trajectory ;  [ t_start, t_end ], t_fall = get_run_window( run, truth )
metrics = compute_metrics( compute_error_series( estimate, truth, t_start, t_end ) )
metrics += truth yaw turned, valid = ( min z_gt > FALL_HEIGHT_M )
row = run name, extra, window, metrics ;  save the CSV and the figure
```

### evaluate_run.get_arguments

Parse the command line.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def get_arguments() -> argparse.Namespace:
```

#### Returns

- `argparse.Namespace`: bag_dir, run_name, out_dir, estimate_topic and twist_frame.

#### Algorithmic Pseudocode

```text
positional: bag_dir, run_name, [ out_dir = results ] ;  options: --estimate-topic, --twist-frame
```

### evaluate_run.main

Score the bag's estimate topic and print the metrics.

**File:** [evaluate_run.py](evaluate_run.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
run = load_run_log( bag, estimate = --estimate-topic ) ;  exit if the topic is absent
row = run_evaluation( run, estimate trajectory in --twist-frame ) ;  print every key: value
```

### evaluate_shadow_run.compute_cumulative_path_length

Compute the horizontal path length walked up to each point of a regular time grid.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def compute_cumulative_path_length( times : np.ndarray, positions : np.ndarray, period : float = PATH_SAMPLE_PERIOD ) -> tuple[ np.ndarray, np.ndarray ]:
```

#### Parameters

- `times` (`np.ndarray`): Stamps, s; shape (N,).
- `positions` (`np.ndarray`): Positions, m; shape (N, 3).
- `period` (`float`): Grid spacing, s (the same sampling as evaluation.compute_path_length).

#### Returns

- `tuple[ ndarray, ndarray ]`: Grid times t_k = t_0 + k * period, s, and L( t_k ) = sum_{j<k} | p_xy( t_j+1 ) - p_xy( t_j ) |, m.

#### Mathematical Pseudocode

```text
grid = t_0, t_0 + h, ... ;  L_0 = 0 ;  L_k = L_k-1 + | p_xy( t_k ) - p_xy( t_k-1 ) |
```

### evaluate_shadow_run.compute_distance_error_series

Compute the distance error over time, ( L_est( t ) - L_gt( t ) ) / L_gt( t ) * 100, %.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def compute_distance_error_series( errors : ErrorSeries ) -> tuple[ np.ndarray, np.ndarray ]:
```

#### Parameters

- `errors` (`ErrorSeries`): Truth and aligned estimate over the window.

#### Returns

- `tuple[ ndarray, ndarray ]`: Times from the window start, s, and the error, % (NaN while the truth has walked less than MIN_DISTANCE).

#### Mathematical Pseudocode

```text
L_gt( t ), L_est( t ) on the same grid ;  e( t ) = ( L_est - L_gt ) / L_gt  where L_gt > MIN_DISTANCE
```

### evaluate_shadow_run.build_metrics_row

Score one estimate over the run window; return the metrics row and the error series.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def build_metrics_row( run_name : str, scenario : str, label : str, estimate : Trajectory, truth : Trajectory, window : tuple ) -> tuple[ dict, ErrorSeries ]:
```

#### Parameters

- `run_name` (`str`): Row identification.
- `scenario` (`str`): Row identification.
- `label` (`str`): Row identification.
- `estimate` (`Trajectory`): Estimate (odom frame) and ground truth (world frame).
- `truth` (`Trajectory`): Estimate (odom frame) and ground truth (world frame).
- `window` (`tuple`): (t_start, t_end, fall_time) from evaluate_run.get_run_window.

#### Returns

- `tuple[ dict, ErrorSeries ]`: The row (METRIC_COLUMNS) and the errors it was computed from.

#### Algorithmic Pseudocode

```text
errors = compute_error_series( estimate, truth, window ) ;  row = compute_metrics( errors ) + run fields
```

### evaluate_shadow_run.load_first_command_time

Load the stamp-time of the first /cmd_vel after "trot_in_place": the start of the walk when the "walk" segment was not recorded.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def load_first_command_time( bag : str, run : RunLog ) -> float:
```

#### Parameters

- `bag` (`str`): rosbag2 directory.
- `run` (`RunLog`): Recorded run (its segment times give the receive-to-stamp offset).

#### Returns

- `float`: Stamp time, s.

#### Algorithmic Pseudocode

```text
offset = stamp time - receive time of the first recorded segment ;  t0 = first /cmd_vel receive after trot_in_place + offset
```

### evaluate_shadow_run.build_corner_rows

Score the waypoint corners: true distance when the follower reached each, and every estimate's error there.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def build_corner_rows( run_name : str, run : RunLog, truth : Trajectory, estimates : dict, bag : str, tolerance : float ) -> list[ dict ]:
```

#### Parameters

- `run_name` (`str`): Row identification.
- `run` (`RunLog`): Recorded run (segments).
- `truth` (`Trajectory`): Ground truth, world frame.
- `estimates` (`dict`): "builtin" (the follower's feedback) and the other estimates, odom frame.
- `bag` (`str`): rosbag2 directory (the waypoints).
- `tolerance` (`float`): The follower's distance_tolerance, m.

#### Returns

- `list[ dict ]`: One row per waypoint (and the end of the run): event, time from the walk start, true distance to the corner (``corner_dist_m``) and ``<estimator>_err_m`` for every estimate.

#### Algorithmic Pseudocode

```text
t0 = start of "walk" ;  for each estimate: tie its odom frame to the world at t0
rows = compute_reach_rows( builtin after t0 )  (the follower's decision)
per row: corner_dist = | truth( t ) - world( w ) | ;  err_e = | world_e( est_e( t ) ) - truth( t ) |
```

### evaluate_shadow_run.save_rows

Save rows (same keys) as CSV, floats with 5 significant digits.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def save_rows( path : str, rows : list[ dict ] ) -> None:
```

#### Parameters

- `path` (`str`): Output CSV path.
- `rows` (`list[dict]`): Rows that share the keys of the first one, which give the header.

#### Algorithmic Pseudocode

```text
header = keys of rows[ 0 ] ;  for each row: write its values ( "%.5g" for floats )
```

### evaluate_shadow_run.visualize_shadow_run

Four panels: top-down paths, distance error over time, horizontal position error, attitude error; save the figure.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def visualize_shadow_run( path : str, title : str, errors_by_label : dict ) -> None:
```

#### Parameters

- `path` (`str`): Output image path.
- `title` (`str`): Figure title.
- `errors_by_label` (`dict`): Estimator label (a key of STYLE) -> its errors over the run window; all share the same truth.

#### Algorithmic Pseudocode

```text
top-left: top-down path of the truth and of every estimate
top-right: distance error %( t ) of every estimate (compute_distance_error_series)
bottom-left: | e_xy |( t ) ;  bottom-right: roll, pitch, yaw errors, deg ;  save and close
```

### evaluate_shadow_run.run_shadow_evaluation

Score a shadow-mode run; save the metrics CSV, the corner CSV (waypoint runs) and the figure.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def run_shadow_evaluation( bag : str, name : str, out_dir : str, tolerance : float, replay_estimate : Trajectory | None = None ) -> tuple[ list, list ]:
```

#### Parameters

- `bag` (`str`): rosbag2 directory (/odom, /state_estimation/odom, /ground_truth/odom and the driver segments).
- `name` (`str`): Output naming.
- `out_dir` (`str`): Output naming.
- `tolerance` (`float`): The follower's distance_tolerance, m.
- `replay_estimate` (`Trajectory | None`): A third estimate (offline replay over the same bag). Optional.

#### Returns

- `tuple[ list[ dict ], list[ dict ] ]`: Metrics rows (one per estimate) and corner rows (empty unless the run had waypoints).

#### Algorithmic Pseudocode

```text
truth, builtin (/odom), mine (/state_estimation/odom), [replay]
window = evaluate_run.get_run_window ;  one metrics row per estimate
waypoint runs: build_corner_rows ;  save CSVs and the figure
```

### evaluate_shadow_run.main

Parse the command line, score the run and print the metrics.

**File:** [evaluate_shadow_run.py](evaluate_shadow_run.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
arguments = bag_dir, run_name, [ out_dir ], --tolerance, [ --replay-config, --set ]
if --replay-config:  replay_estimate = run_replay( bag inputs, noise and options from that config with --set )
metric_rows, corner_rows = run_shadow_evaluation( ... ) ;  print one line per estimate and per corner
```

### evaluate_waypoints.get_events

Read the follower's JSON events from the bag.

**File:** [evaluate_waypoints.py](evaluate_waypoints.py)

**Declaration:**

```python
def get_events( bag_path : str ) -> list[ dict ]:
```

#### Parameters

- `bag_path` (`str`): rosbag2 directory.

#### Returns

- `list[ dict ]`: Decoded events from /waypoint_follower/events, in recording order.

#### Algorithmic Pseudocode

```text
for each /waypoint_follower/events message:  events.append( json( message.data ) )
```

### evaluate_waypoints.get_events_from_log

Fallback: parse the JSON events the follower also writes to its log.

**File:** [evaluate_waypoints.py](evaluate_waypoints.py)

**Declaration:**

```python
def get_events_from_log( log_path : str ) -> list[ dict ]:
```

#### Parameters

- `log_path` (`str`): Path of the follower's log file.

#### Returns

- `list[ dict ]`: Decoded events, in log order.

#### Algorithmic Pseudocode

```text
for each log line containing "[waypoint_follower]: {":  events.append( json( text after "[waypoint_follower]: " ) )
```

### evaluate_waypoints.run_waypoint_evaluation

Score a closed-loop waypoint run: write the per-corner CSV and the figure, and return the rows.

**File:** [evaluate_waypoints.py](evaluate_waypoints.py)

**Declaration:**

```python
def run_waypoint_evaluation( bag : str, name : str, out_dir : str ) -> list[ dict ]:
```

#### Parameters

- `bag` (`str`): rosbag2 directory (needs /ground_truth/odom and /waypoint_follower/events, or the follower log beside it).
- `name` (`str`): Run name, used in the rows and the output file names.
- `out_dir` (`str`): Output directory: <out_dir>/<name>_waypoints.csv and <out_dir>/<name>_waypoints.png.

#### Returns

- `list[ dict ]`: One row per corner and event ("reached", "dwell_done", "timeout"): waypoint, time from the start, |e|, along and cross errors (m), the estimator's own error (m) and the lowest truth height so far (m).

#### Algorithmic Pseudocode

```text
events = follower events from the bag (else from its log) ;  start = the "start" event at t0
p0, psi0 = true position and heading at t0 (the start frame)
for each waypoint w_k (side s = w_k - w_k-1, u = s / | s |, n = u rotated by +90 deg) and each event at it:
    e = R( psi0 )^T ( p_gt( t ) - p0 ) - w_k ;  along = e . u ,  cross = e . n
    belief = R( psi_fb0 )^T ( p_fb( t ) - p_fb0 ) ;  estimator error = | belief - ( e + w_k ) |
write the CSV ;  plot the commanded square, the true path, the estimate and the true stops in the start frame
```

### investigate_distance_bias.load_case

Load a bag and precompute inputs, foot angular velocities and window (cached per process).

**File:** [investigate_distance_bias.py](investigate_distance_bias.py)

**Declaration:**

```python
def load_case( bag : str, urdf : str ) -> tuple:
```

#### Parameters

- `bag` (`str`): Bag directory.
- `urdf` (`str`): Go2 URDF path.

#### Returns

- `tuple`: (ReplayInputs, foot angular velocities (N, 4, 3), truth Trajectory, (t_start, t_end)).

#### Algorithmic Pseudocode

```text
tasks arrive grouped by bag: keep one bag in memory
if bag is not cached:  clear the cache
    run = load_run_log( bag ) ;  truth = ground truth ;  [ t_start, t_end ] = get_run_window( run, truth )
    inputs = build_replay_inputs( run, kinematics, up to t_end + 0.5 s )
    cache[ bag ] = ( inputs, w_foot,body, truth, [ t_start, t_end ] )
return cache[ bag ]
```

### investigate_distance_bias.run_variant

Replay one bag with one variant and score it.

**File:** [investigate_distance_bias.py](investigate_distance_bias.py)

**Declaration:**

```python
def run_variant( args : tuple[ str, str, str ] ) -> dict:
```

#### Parameters

- `args` (`tuple[ str, str, str ]`): (bag, variant name, urdf).

#### Returns

- `dict`: Bag, variant and the metrics in KEYS.

#### Algorithmic Pseudocode

```text
parse the variant name into run_replay_variant overrides ; replay ; metrics in the evaluation window
  threshold_F:         stance threshold F, N
  hysteresis_ON_OFF:   hysteresis contact flags on | f |
  trim_Tms:            | f | > 15 N flags with T ms trimmed at both ends of each stance
  contacts_shift_Sms:  | f | > 15 N flags shifted by S samples
  *time_rebuilt:       reconstructed IMU times
  rolling_rR:          rolling foot with w_foot and radius R ;  rolling_pitch_only: w_foot about base y only
```

### investigate_distance_bias.main

Run every variant on every bag in parallel, write the CSV and print per-variant means.

**File:** [investigate_distance_bias.py](investigate_distance_bias.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
tasks = every ( bag, variant ) ;  rows = run_variant( task ) in a process pool, chunked by bag
write rows to --out
for each variant:  print mean_k( metric ) over the walking bags (names not starting with "stand") for each of KEYS
```

### make_worlds.get_slab_models

SDF for `count` static slabs avoiding the spawn area.

**File:** [make_worlds.py](make_worlds.py)

**Declaration:**

```python
def get_slab_models( count : int = 70, seed : int = 7 ) -> str:
```

#### Parameters

- `count` (`int`): Number of slabs.
- `seed` (`int`): Seed of the random generator, so the world is reproducible.

#### Returns

- `str`: Concatenated SDF <model> elements, one per slab.

#### Algorithmic Pseudocode

```text
repeat until count slabs are placed:
    ( x, y ) ~ U( [ -1, 3.5 ] x [ -1, 3 ] ) m ;  reject if sqrt( x^2 + y^2 ) < 0.6 m
    ( s_x, s_y ) ~ U( 0.15, 0.40 ) m ,  h ~ U( 0.010, 0.025 ) m ,  yaw ~ U( 0, pi )
    emit a static box of size ( s_x, s_y, h ) at pose ( x, y, h / 2, 0, 0, yaw )
```

### make_worlds.run_generation

Generate the Task C worlds into WORLDS_DIR.

**File:** [make_worlds.py](make_worlds.py)

**Declaration:**

```python
def run_generation() -> list[ str ]:
```

#### Returns

- `list[ str ]`: Paths of the written .sdf files.

#### Algorithmic Pseudocode

```text
worlds = { flat_mu04: ground mu 0.4, flat_mu02: ground mu 0.2, bumps: stock ground + get_slab_models() }
for each world:  write HEADER( name, surface ) + extra models + FOOTER to WORLDS_DIR/<name>.sdf
```

### plot_synthetic_results.run_plot

Run the EKF on 10 s of synthetic trotting data, plot it against the truth and IMU-only dead reckoning, and save the figure.

**File:** [plot_synthetic_results.py](plot_synthetic_results.py)

**Declaration:**

```python
def run_plot( output_path : str = "ekf_synthetic_results.png" ) -> dict:
```

#### Parameters

- `output_path` (`str`): Output image path.

#### Returns

- `dict[ str, float ]`: Metrics from test_ekf_core.compute_metrics: velocity_rmse (m/s), roll_pitch_max_err (rad), final_xy_err and final_z_err (m), final_yaw_err (rad).

#### Algorithmic Pseudocode

```text
log = synthetic trot (10 s) ;  x_hat = EKF over the log ;  v_imu = IMU-only dead reckoning
e_att = attitude error of R_hat vs R ;  metrics = compute_metrics( log, x_hat )
panels: forward velocity, | v_hat - v | and | v_imu - v | (log scale), roll / pitch / yaw error, top-down path
```

### LinkProbe.joint_states_callback

Store the latest joint angles.

**File:** [probe_gt_links.py](probe_gt_links.py)

**Declaration:**

```python
def joint_states_callback( self, message : JointState ) -> None:
```

#### Parameters

- `message` (`JointState`): Joint state with names and positions, rad.

#### Algorithmic Pseudocode

```text
q = { name_j : q_j }
```

### LinkProbe.pose_callback

Store every entity pose, with the latest joint angles, once the model and feet are present.

**File:** [probe_gt_links.py](probe_gt_links.py)

**Declaration:**

```python
def pose_callback( self, message : Pose_V ) -> None:
```

#### Parameters

- `message` (`Pose_V`): Gazebo dynamic poses with entity names: position, m, and orientation quaternion (links relative to their model).

#### Algorithmic Pseudocode

```text
poses = { name : pose } ;  if "robot", "FL_foot" and a joint state are present:
    samples.append( ( { name : ( p, q_wxyz ) }, copy of the latest joint angles ) )
```

### LinkProbe.get_samples

Get the collected (entity poses, joint angles) samples.

**File:** [probe_gt_links.py](probe_gt_links.py)

**Declaration:**

```python
def get_samples( self ) -> list[ tuple[ dict, dict ] ]:
```

#### Returns

- `list[ tuple[ dict, dict ] ]`: Copy of the samples: { entity name : ( position (3,), m, quaternion wxyz (4,) ) } and { joint name : angle, rad }.

#### Algorithmic Pseudocode

```text
return a copy of samples
```

### probe_gt_links.main

Collect samples for the requested time and print the base-link and foot comparisons.

**File:** [probe_gt_links.py](probe_gt_links.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
collect ( Gazebo poses, joint angles ) for `duration` s, spinning rclpy for /joint_states
for each sample:  base offset = ( p_base, R( q_base ) - I ) relative to the model
    foot error_i = | p_i,gz - FK_i( q ) |  (both relative to the model / base frame)
print the largest base offsets and the median and max foot error per foot
```

### profile_node.get_cpu_seconds

Get the user + system CPU time of this process, s.

**File:** [profile_node.py](profile_node.py)

**Declaration:**

```python
def get_cpu_seconds() -> float:
```

#### Returns

- `float`: t_user + t_system, s.

#### Mathematical Pseudocode

```text
t_cpu = t_user + t_system
```

### profile_node.main

Profile a StateEstimationNode in this process and write the timing statistics as JSON.

**File:** [profile_node.py](profile_node.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
wrap ekf.apply_imu_prediction, ekf.update_state_with_kinematics and sen.compute_foot_positions_body with timers
start the node with the package config, the URDF, sim time and the given IMU decimation
wrap publish_odometry (count, latency = t_sim,now - t_imu stamp) and re-subscribe the IMU through a timed wrapper
spin WARMUP_S s ;  then measure for `seconds` s of wall time:  wall, sim and CPU time spent
per timer:  n, mean, p50, p95, max in ms ;  rates per sim second, real-time factor, CPU % of one core
write and print the result as JSON
```

### replay_bag.get_node_parameters

Read the node's ros__parameters (flattened, 'noise.x' keys) and apply key=value overrides.

**File:** [replay_bag.py](replay_bag.py)

**Declaration:**

```python
def get_node_parameters( config_path : str, overrides : list[ str ] | None = None ) -> dict:
```

#### Parameters

- `config_path` (`str`): Path of the node's YAML config (state_estimation: ros__parameters: ...).
- `overrides` (`list[str] | None`): "key=value" strings; each value is parsed as YAML and replaces or adds the flattened key. Optional.

#### Returns

- `dict`: Flattened parameters: top-level keys as they are, the noise block as "noise.<name>" keys.

#### Algorithmic Pseudocode

```text
params = yaml( config )[ state_estimation ][ ros__parameters ]
flat = params without "noise" + { "noise.k" : v for k, v in params[ noise ] }
for each "key=value" override:  flat[ key ] = yaml( value )
```

### replay_bag.get_noise

Build EkfNoise from flattened parameters (missing keys keep dataclass defaults).

**File:** [replay_bag.py](replay_bag.py)

**Declaration:**

```python
def get_noise( params : dict ) -> EkfNoise:
```

#### Parameters

- `params` (`dict`): Flattened parameters from get_node_parameters ("noise.<name>" keys).

#### Returns

- `ekf_core.EkfNoise`: Noise settings, each field float( params[ "noise.<field>" ] ) or its default.

#### Algorithmic Pseudocode

```text
for each field n of EkfNoise:  n = float( params[ "noise.n" ] ) if present else the default
```

### replay_bag.get_replay_options

Return the non-noise keyword arguments for replay.run_replay.

**File:** [replay_bag.py](replay_bag.py)

**Declaration:**

```python
def get_replay_options( params : dict ) -> dict:
```

#### Parameters

- `params` (`dict`): Flattened parameters from get_node_parameters.

#### Returns

- `dict`: foot_force_threshold (N), foot_force_timeout (s), assume_stance_without_force, imu_decimation, rolling_foot_radius (m), no_contact_hold_time (s) and orientation_source, with the node's defaults.

#### Algorithmic Pseudocode

```text
each option = params[ key ] if present else the node's default, cast to its type
```

### replay_bag.main

Parse the command line, replay the bag through the filter, evaluate the replay and print the metrics.

**File:** [replay_bag.py](replay_bag.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
arguments = bag, run_name, --config, --set, --out, --urdf
params = get_node_parameters( config, overrides )
estimate = run_replay( build_replay_inputs( run, kinematics ), get_noise( params ), get_replay_options( params ) )
row = run_evaluation( run, estimate ) ;  print every key: value
```

### summarize_level2.load_rows

Load a CSV as a list of dicts (empty if the file does not exist).

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def load_rows( path : str ) -> list[ dict ]:
```

#### Parameters

- `path` (`str`): CSV path.

#### Returns

- `list[ dict ]`: One dict per data row, keyed by the header (values are strings).

#### Algorithmic Pseudocode

```text
if the file is missing: return [] ;  else: return its rows as dicts
```

### summarize_level2.compute_mean_absolute

Mean of |value| over rows with a finite value (NaN if none).

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def compute_mean_absolute( rows : list[ dict ], key : str ) -> float:
```

#### Parameters

- `rows` (`list[dict]`): Rows with a numeric (or numeric-string) value under key.
- `key` (`str`): Column to average.

#### Returns

- `float`: mean_k | x_k | over the finite x_k, in the column's unit; NaN if there are none.

#### Mathematical Pseudocode

```text
mean_k | x_k |  over finite x_k
```

### summarize_level2.build_summary_rows

Per scenario and overall, per estimator: the mean absolute value of every COLUMNS metric.

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def build_summary_rows( rows : list[ dict ] ) -> list[ dict ]:
```

#### Parameters

- `rows` (`list[dict]`): Per-run metric rows with "scenario" and "estimator" keys.

#### Returns

- `list[ dict ]`: One row per group (each scenario in first-seen order, then "all") and estimator present in it, in ORDER.

#### Algorithmic Pseudocode

```text
for each group in ( scenarios..., all ) and each estimator: row = mean |metric| over its runs
```

### summarize_level2.convert_value_to_text

Format a CSV value for the Markdown table ('–' for NaN or empty).

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def convert_value_to_text( value : str | float | None, fmt : str ) -> str:
```

#### Parameters

- `value` (`str | float | None`): Cell value (a CSV string, a float from the summary, or None if missing).
- `fmt` (`str`): str.format template for the number, e.g. "{:.3f} m".

#### Returns

- `str`: fmt applied to float( value ), or "–" if the value is not a finite number.

#### Algorithmic Pseudocode

```text
x = float( value ) ;  return "–" if that fails or x is not finite, else fmt( x )
```

### summarize_level2.save_markdown

Write the per-run table, the means and the corner table as Markdown.

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def save_markdown( path : str, rows : list[ dict ], summary : list[ dict ], corners : list[ dict ] ) -> None:
```

#### Parameters

- `path` (`str`): Output Markdown path.
- `rows` (`list[dict]`): Per-run metric rows.
- `summary` (`list[dict]`): Mean rows from build_summary_rows.
- `corners` (`list[dict]`): Waypoint corner rows (may be empty, then the corner table is left out).

#### Algorithmic Pseudocode

```text
title and description ;  per-run table: one line per row with every COLUMNS value
means table: one line per summary row (formats without the sign)
if corners: corner table with the true corner distance and every estimator's error ;  write the lines
```

### summarize_level2.save_csv

Save rows (union of keys, in first-seen order) as CSV.

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def save_csv( path : str, rows : list[ dict ] ) -> None:
```

#### Parameters

- `path` (`str`): Output CSV path.
- `rows` (`list[dict]`): Rows; a missing key is written empty, floats with 5 significant digits.

#### Algorithmic Pseudocode

```text
header = union of the row keys in first-seen order ;  for each row: write its values ( "%.5g" for floats )
```

### summarize_level2.main

Collect the runs given on the command line and write the tables.

**File:** [summarize_level2.py](summarize_level2.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
rows = shadow metric rows of every run, sorted by run order then ORDER ;  corners = their corner rows
summary = build_summary_rows( rows ) ;  write level2_results.csv, level2_corners.csv and level2_results.md
```

### summarize_results.get_rows

Read every metrics CSV into one list of rows.

**File:** [summarize_results.py](summarize_results.py)

**Declaration:**

```python
def get_rows( paths : list[ str ] ) -> list[ dict ]:
```

#### Parameters

- `paths` (`list[str]`): Per-run metrics CSV paths (tools/evaluate_run.py or tools/replay_bag.py).

#### Returns

- `list[ dict ]`: All data rows, in file order, keyed by each file's header (values are strings).

#### Algorithmic Pseudocode

```text
rows = concatenation of the rows of every CSV
```

### summarize_results.get_cell

Get the Markdown text of one cell of the summary table.

**File:** [summarize_results.py](summarize_results.py)

**Declaration:**

```python
def get_cell( row : dict, key : str, fmt : str | None ) -> str:
```

#### Parameters

- `row` (`dict`): Metrics row (string values).
- `key` (`str`): Column key.
- `fmt` (`str | None`): str.format template for numeric columns, or None to copy the value.

#### Returns

- `str`: For "fall_time": "no" or "yes (window cut)"; otherwise the value as it is (no format or empty), "n/a" for NaN, or fmt applied to the number.

#### Algorithmic Pseudocode

```text
fall_time:  "no" if empty or NaN else "yes (window cut)"
no format or empty value:  str( value ) ;  else:  "n/a" if NaN else fmt( float( value ) )
```

### summarize_results.run_summary

Collect per-run metrics CSVs into <prefix>.csv and a Markdown table <prefix>.md, and print the table.

**File:** [summarize_results.py](summarize_results.py)

**Declaration:**

```python
def run_summary( prefix : str, paths : list[ str ] ) -> None:
```

#### Parameters

- `prefix` (`str`): Output path prefix.
- `paths` (`list[str]`): Per-run metrics CSV paths.

#### Algorithmic Pseudocode

```text
rows = get_rows( paths ) ;  write them with the union of their keys to <prefix>.csv
table = header of COLUMNS labels + one line of get_cell values per row ;  write it to <prefix>.md and print it
```

### tune_noise.compute_run_cost

Scalar cost for one run; each term is normalized by a 'good enough' scale.

**File:** [tune_noise.py](tune_noise.py)

**Declaration:**

```python
def compute_run_cost( metrics : dict, standing : bool ) -> float:
```

#### Parameters

- `metrics` (`dict`): Metrics from evaluation.compute_metrics (vel_rmse_mps, final_xy_err_m, speed_error_pct, yaw_rms_deg, roll_rms_deg, pitch_rms_deg).
- `standing` (`bool`): True for a standing run, which uses the standing scales.

#### Returns

- `float`: Dimensionless cost, lower is better.

#### Mathematical Pseudocode

```text
rp = roll_rms + pitch_rms
standing:  J = v_rmse / 0.01 + e_xy / 0.01 + yaw_rms / 0.5 + rp / 0.5
walking:   J = v_rmse / 0.05 + e_xy / 0.10 + | speed err | / 5 + yaw_rms / 2 + rp / 0.5
```

### tune_noise.get_case

Load and cache one run's replay inputs, truth and window (per process).

**File:** [tune_noise.py](tune_noise.py)

**Declaration:**

```python
def get_case( bag : str, urdf : str ) -> tuple:
```

#### Parameters

- `bag` (`str`): Bag directory.
- `urdf` (`str`): Go2 URDF path.

#### Returns

- `tuple`: (ReplayInputs, truth Trajectory, (t_start, t_end), standing), standing being True when the bag name contains "stand".

#### Algorithmic Pseudocode

```text
if bag is not cached:
    run = load_run_log( bag ) ;  truth = ground truth ;  [ t_start, t_end ] = get_run_window( run, truth )
    inputs = build_replay_inputs( run, kinematics, up to t_end + 0.5 s )
    cache[ bag ] = ( inputs, truth, [ t_start, t_end ], "stand" in the bag name )
return cache[ bag ]
```

### tune_noise.run_case

Replay one bag with one noise setting; return (bag, metrics, cost).

**File:** [tune_noise.py](tune_noise.py)

**Declaration:**

```python
def run_case( args : tuple ) -> tuple[ str, dict, float ]:
```

#### Parameters

- `args` (`tuple`): (bag, ekf_core.EkfNoise, replay options dict, urdf), packed for ProcessPoolExecutor.map.

#### Returns

- `tuple[ str, dict, float ]`: The bag, its metrics over the evaluation window and compute_run_cost of them.

#### Algorithmic Pseudocode

```text
estimate = run_replay( inputs, noise, options ) ;  metrics = compute_metrics( errors in [ t_start, t_end ] )
cost = compute_run_cost( metrics, standing )
```

### tune_noise.run_cases

Replay every bag with one noise setting in the process pool.

**File:** [tune_noise.py](tune_noise.py)

**Declaration:**

```python
def run_cases( pool : ProcessPoolExecutor, bags : list[ str ], noise : EkfNoise, options : dict, urdf : str ) -> tuple[ float, list ]:
```

#### Parameters

- `pool` (`ProcessPoolExecutor`): Worker pool.
- `bags` (`list[str]`): Bag directories.
- `noise` (`EkfNoise`): Noise setting to evaluate.
- `options` (`dict`): Non-noise replay options (replay_bag.get_replay_options).
- `urdf` (`str`): Go2 URDF path.

#### Returns

- `tuple[ float, list ]`: Mean cost over the bags, and the per-bag (bag, metrics, cost) results.

#### Algorithmic Pseudocode

```text
results = run_case( bag, noise, options, urdf ) for every bag ;  J = mean of their costs
```

### tune_noise.main

Tune the noise parameters by coordinate descent on the training bags, log every evaluation and print the results.

**File:** [tune_noise.py](tune_noise.py)

**Declaration:**

```python
def main() -> None:
```

#### Algorithmic Pseudocode

```text
Q = noise from the config with --set ;  J* = mean training cost of Q
repeat --passes times:  for each tuned parameter n and each factor f in FACTORS:
    Q' = Q with n scaled by f ;  if J( Q' ) < J*:  Q, J* = Q', J( Q' )
write every evaluation to --log ;  print initial -> tuned values
for the train and check bags:  print the cost and metrics of the initial and tuned Q
```
