# How state_estimation works, and how well

Background, method, results and the evaluation workflow for the `state_estimation` package. The README covers installation and interfaces; [`state_estimation/design.md`](../state_estimation/design.md) and [`state_estimation/robot_model/design.md`](../state_estimation/robot_model/design.md) document every module and function; [`REPORT.md`](../REPORT.md) records every experiment and number.

## What it estimates

The joint positions and velocities come straight from the encoders, so the estimator's job is the floating base: **position, orientation, linear velocity and angular velocity**. These cannot be measured directly on a legged robot, so the filter combines two imperfect sources:

- **The IMU** measures acceleration and rotation rate at high rate, but integrating it alone drifts quickly; velocity error grows without bound.
- **Leg kinematics** give the foot positions relative to the body from the joint angles. A foot in contact with the ground is not moving, so if the body moves, the measured foot position shifts by the opposite amount. That is a drift-free reference for the body's motion.

The EKF uses the IMU to predict and the stance feet to correct, following Bloesch et al. (RSS 2012).

## Method

**State.** Base position p, velocity v and orientation R (world frame); the four foot positions d₁…d₄ (world frame); and the accelerometer and gyroscope biases. Uncertainty is tracked in a 27-dimensional error state, with the orientation error as a small rotation vector so the math stays valid on SO(3).

**Rolling feet (before each prediction).** The kinematics measure the centre of each foot sphere (radius 0.02 m on the Go2), not the ground contact point. When a stance foot rolls, its centre moves by ω_foot × (r ẑ) per second, about 6 % of the distance walked. The nominal stance-foot positions are moved by that amount before each step (`rolling_foot_radius`, REPORT.md Task B). Without it, the filter under-reads distance by 5–7 %.

**No foot in contact (hold).** With no stance foot for longer than `no_contact_hold_time` (0.5 s), nothing observes velocity and IMU-only integration would drift by metres within seconds (the robot lying with limp legs before it stands up, or lifted). The state is then rebuilt every sample from the IMU orientation and the kinematics: zero velocity, feet at height zero, horizontal position and biases kept. OCS2 stands up using the estimate, so this matters with `FromOdomTopic` (REPORT.md Phase 4).

**Prediction (every IMU sample).**
- Remove the estimated biases from the accelerometer and gyroscope readings.
- Rotate the acceleration into the world frame and add gravity: a = R(a_meas − b_a) + g.
- Integrate: p ← p + v·dt + ½a·dt², v ← v + a·dt, R ← R·Exp((ω_meas − b_g)·dt).
- Feet stay where they are. Stance feet get a small process noise (they can only slip a little); swing feet get a huge one (they are free to move). This is the "zero foot velocity" assumption.

**Correction (every IMU sample, with the latest joint angles).**
- Pinocchio computes each foot's position in the body frame from the joint angles ([`robot_model/forward_kinematics.py`](../state_estimation/robot_model/forward_kinematics.py)).
- The filter predicts the same quantity from its state: R⁻¹(dᵢ − p).
- The difference corrects position, velocity, orientation, foot positions and biases through the Kalman gain. Stance feet carry most of the information; swing feet are uncertain enough that they barely affect the body estimate.

**Contact.** A foot is in stance when the magnitude of its Gazebo foot force exceeds 15 N (measured: swing 0.5–8 N, stance 33–100 N).

**What it cannot observe.** Absolute x, y position and yaw (heading) are unobservable from IMU plus legs alone, so they drift slowly. That is true of every proprioceptive legged estimator. Roll, pitch and velocity are observable and stay accurate.

## Results on synthetic data

`test/test_ekf_core.py` generates a 10 s trot at 0.3 m/s with a slow turn, body sway and bounce, IMU noise and biases, kinematics noise, and a deliberate initial tilt error:

- Velocity RMSE (after 1 s): 0.015 m/s, against 0.61 m/s for the IMU alone.
- Roll and pitch error: under 1° after convergence (the IMU alone drifts).
- Position drift over 3 m walked: 4.7 cm.

The EKF converges from the initial tilt error within about a second. A sub-degree steady pitch offset remains because a small accelerometer bias looks almost identical to a slight tilt; with no accelerometer bias the offset drops to about 0.2°. `tools/plot_synthetic_results.py` regenerates the figure.

## Results in simulation

Gazebo Harmonic, Go2 with `unitree_guide_controller`, scored against the simulator's ground truth (REPORT.md and `results/`):

- **Distance walked:** −5 to −7 % without the rolling-foot term, −0.8 to +1.0 % with it (offline replay of 10 walking runs; live boxes +0.4 and +0.7 %). The team measured about −20 % for the controller's built-in estimator.
- **Final horizontal error:** 0.01–0.16 m with the rolling term over 2–10 m walked (replay); 0.07 and 0.32 m on two live 8 m constant-heading boxes (the 0.32 m comes from an 18.9° yaw error).
- **Velocity RMSE:** 0.02–0.04 m/s while walking.
- **Roll and pitch:** a constant 0.4–0.6° offset, which is the simulated accelerometer bias (0.1 m/s² per axis) and cannot be told apart from a tilt.
- **Yaw:** drifts by a few degrees per minute. The rolling term made yaw worse in 2 of 10 walking runs (REPORT.md Task B).
- **Slippery ground:** −8.4 % (friction 0.4) and −10.2 % (friction 0.2) distance error from 7–8 % true foot slip (REPORT.md Task C).
- **Throughput:** the Python node receives 95–99 % of the 1 kHz IMU stream and holds one core at about 92 %; at `imu_decimation: 2` it publishes at about 480 Hz with p95 latency 2–4 ms (REPORT.md Task D).

## Results with the OCS2 controller

Gazebo, Go2 with `ocs2_quadruped_controller` in the team workspace (REPORT.md Phase 4):

- **The controller's own estimator** (`linear_kalman`) under-reads distance by 12.7 % on a 2.2 m straight walk and 18–20 % on the 2 m square (the team's "about 20 %"). With it, the trajectory follower completes the square, stopping 0.3–0.85 m from the waypoints.
- **This EKF offline on the same motion:** −1.1 % on the straight walk, but on the square its yaw drifts 25–48° and roll/pitch RMS reaches 2–5°, much worse than with unitree_guide. `imu_decimation: 2` accounts for part of this (dropping samples aliases the OCS2 gait's vibration).
- **Closed loop (`estimator_type: "odom"`):** the robot stands and walks straight at 0.2 m/s (−0.4 % distance), but fell in all three waypoint runs (under-read pitch during a stand-up, noisy vertical velocity).

## Evaluation workflow

`scripts/run_experiment.sh <scenario> <run_name>` does one complete run: a fresh headless simulation, the estimator, a rosbag2 recording on sim time, the scripted drive, a clean shutdown with a check that no `gz` process or `/clock` publisher is left, and the evaluation. It writes `results/<run_name>_metrics.csv` and `results/<run_name>.png`.

```bash
scripts/run_phase3.sh                                        # 8 live runs, about 25 min
python3 tools/summarize_results.py results/phase3_summary results/{stand,straight,square,box}_{1,2}_metrics.csv
python3 tools/replay_bag.py results/bags/box_1 box_1_replay  # one bag, offline, current config
python3 tools/tune_noise.py --train results/bags/*_2 --check results/bags/stand_1 results/bags/straight_1 results/bags/square_1 results/bags/box_1
```

`drive_robot` replaces the keyboard: it walks the `unitree_guide_controller` state machine (Passive → FixedDown → FixedStand → Trotting) and plays a schedule on sim time. Scenarios are `stand`, `straight`, `square`, `box` and `turn_test` (see `gait_commands.py`). Bags are git-ignored (about 2 MB/s). The estimate is aligned to the truth once, at the start of the window, by translation and yaw only, so everything after that is drift.

## Assumptions

- **Topic names** in `config/state_estimation.yaml` are checked against the Gazebo simulation. Check them again on hardware.
- **Foot forces** come from the Gazebo foot force/torque sensors (`gz.msgs.Wrench`, one topic per foot, 1 kHz), bridged one way to `/foot_force/*`. On hardware the source will differ; only the force magnitude is used, so the frame does not matter.
- **Leg order** is FL, FR, RL, RR throughout ([`robot_model/go2_constants.py`](../state_estimation/robot_model/go2_constants.py)); `foot_force_topics` is listed in that order.
- **Velocity frame.** The twist defaults to the base frame (REP 105). The OCS2 controller's `FromOdomTopic` reads it as world-frame velocity, so use `twist_frame:=world` for it.
- **Noise values** are tuned in simulation, where the feet barely slip and IMU noise is small. Raise `foot_stance_walk`, `accel_noise` and `gyro_noise` on hardware.
- **IMU offset.** The Go2 URDF places the IMU at the body origin, so no lever-arm correction is applied.

## Next steps

1. Before the OCS2 controller relies on this estimator: an IMU orientation measurement for roll and pitch, averaging of the skipped IMU samples instead of dropping them, and a look at the yaw drift on the OCS2 gait.
2. Include the rolling-foot term in the covariance prediction, so the filter knows the stance foot moves; it may fix the occasional yaw degradation.
3. Keep every IMU sample live: a C++ port (a node or a `StateEstimateBase` subclass in the controller) removes the rclpy overhead and the dt = 0 duplicate-stamp skips.
4. Tune `foot_stance_walk` for slip; raise it for sand, where stance feet are not truly stationary.
5. Optional upgrades: terrain-height measurements under stance feet from the elevation map, outlier rejection for slipping feet, and the invariant EKF (Hartley et al. 2020) for better consistency.
