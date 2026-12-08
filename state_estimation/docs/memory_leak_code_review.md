# state_estimation: memory-growth code review checklist

**Status (Dec 8th, 2026):** open. Observed, not fixed. Written for a reviewer who looks for the cause of the resident
memory growth of `state_estimation_node` and for related correctness issues. Nothing in the package has been changed.

## 1. What was observed

| Run (Dec 8th) | Window | Resident memory (VmRSS) | Rate | Notes |
|---|---|---|---|---|
| 12:52 leak run | 12:52:57 to 12:57:01 | 121 to 350 MB | about 57 MB/min | no profiler |
| 12:58 leak run | 12:58:49 to 13:00:51 | 132 to 241 MB | about 55 MB/min | no profiler |
| 12:58 leak run | 13:01 to 13:06 | 241 to 1062 MB | inflated | memray attached (`--native --aggregate`); its own bookkeeping counts |
| 12:58 leak run | 13:06 to 13:13 | 1062 to 1103 MB | about 6 MB/min | after memray detached |

- During the same runs the node used about 107 to 112 % CPU (more than one core), and it logged
  `Foot forces missing or stale for ...; skipping IMU samples` for one to three feet at a time.
- Sources: `diag/memlog_1252.csv`, `diag/memlog_1258.csv`, `~/sim_logs/diag_leak30_125814.log`, and the memray capture
  `~/sim_logs/memray_state_est.bin` (aggregate mode: `memray summary` and `memray flamegraph --leaks` work, `memray stats`
  does not).

## 2. What has been ruled out (read in the code)

The node is written in Python, but every object it keeps is bounded:

| State | Where | Why it is bounded |
|---|---|---|
| `__joint_state_history` | `state_estimation_node.py:296-302` | appended only when `joint_state_matching: at_or_before`; the default (`DEFAULT_JOINT_STATE_MATCHING = "latest"`, `config/state_estimation.yaml:21`) never appends, and the `at_or_before` branch trims to `JOINT_STATE_HISTORY_SPAN` |
| `__contact_history` | `state_estimation_node.py:243` | `deque( maxlen = CONTACT_HISTORY_CAPACITY )` per foot |
| `__state` (EKF) | `ekf_core.py` | fixed error dimension `ERROR_DIM` (the four feet are always in the state; nothing is augmented at touchdown) |
| Pinocchio model and data | `robot_model/urdf_model.py:82-83` | built once at start; `compute_foot_positions_body` reuses `kinematics.data` |
| `__joint_positions`, `__joint_velocities`, `__last_contact_messages` | node | replaced, not appended, at each message |
| Subscriptions, publishers, timers | constructor only | none are created in a callback |

A Python-level leak would need a container that grows per message. None was found, so the growth is most likely
**native memory** (C or C++ allocations below Python), which `tracemalloc` cannot see.

## 3. Leading hypothesis: the EventsExecutor's event queue grows while the node is CPU-bound

`main()` spins on `rclpy.experimental.EventsExecutor` (`state_estimation_node.py`, `main`), chosen because the default
executor could not keep up with the about 6 kHz of sensor messages (IMU, joint states and four foot forces).

The mechanism to check:

1. The EventsExecutor records one event per arriving message in its own queue and runs the callbacks from that queue.
   The subscription QoS (`KEEP_LAST`, `sensor_qos_depth`) bounds the messages DDS keeps, not the number of queued events.
2. When the callbacks take longer than the message period (107 % CPU means the node is behind), events arrive faster
   than they are served, and the queue grows without bound: memory grows linearly at the excess message rate.
3. The queued events are served late, so samples look old when they are processed. That matches the
   `Foot forces missing or stale` warnings: the forces are present, but are judged stale on arrival.

Rough size check: 55 MB/min at an excess of a few kHz of events is a few hundred bytes per event, which is the scale
of a small native queue entry plus its bookkeeping. This is an estimate, not a measurement.

**Evidence that would confirm it:**
- memray's native frames for the surviving allocations point into `_rclpy` / the events executor, not into numpy,
  Pinocchio or the Python object heap (`memray summary` of the capture above).
- The processing lag grows over the run: the age of each IMU sample when it is processed (node clock minus
  `header.stamp`) increases steadily instead of staying near one period.
- The growth stops when the node keeps up: with `imu_decimation` raised, fewer foot-force topics, or the default
  executor, the slope falls to about zero.

## 4. Other hypotheses to rule in or out

| Hypothesis | Why it is plausible | Test |
|---|---|---|
| glibc malloc arena fragmentation | numpy creates and frees many small arrays per IMU step (`dataclasses.replace`, Jacobians, `np.eye`); with several threads glibc keeps per-thread arenas whose free space is not returned, so RSS rises and then levels off (the 6 MB/min tail fits a plateau) | rerun with `MALLOC_ARENA_MAX=2`; if the slope drops sharply, it is fragmentation, not a leak |
| DDS (Fast DDS / Cyclone) history or discovery buffers | the node publishes `/odom` and `/tf` at up to 1 kHz to several readers | compare RSS with `publish_tf: false`; check the RMW in use (`ros2 doctor --report`) |
| `TransformBroadcaster` at the IMU rate | one `TFMessage` per estimate | same as above (`publish_tf: false`) |
| A Pinocchio binding allocation per call | `pin.neutral( model )` and `pin.getFrameVelocity( ... )` return new objects at each call | memray native frames in `pinocchio`; a 10^6-call loop of `compute_foot_positions_body` outside ROS with RSS printed |
| Throttled logging | `get_logger().warning( ..., throttle_duration_sec = ... )` in a 1 kHz path | rclpy keeps one throttle record per call site, so this should be bounded; confirm in memray |

## 5. Review checklist

Read the files in this order: `state_estimation/state_estimation_node.py`, `state_estimation/ekf_core.py`,
`state_estimation/robot_model/forward_kinematics.py`, `state_estimation/ros_conversions.py`.

**Memory and resources**
- [ ] Every container that is appended to in a callback has a bound (`maxlen`, a trim, or a fixed size).
- [ ] No subscription, publisher, timer, client or broadcaster is created outside the constructor.
- [ ] No message object is stored beyond the callback, except the latest one per topic.
- [ ] Pinocchio `Data` is created once and reused; no per-call model or data copies.
- [ ] The executor can drain its work: measured callback time per second is below one core for the configured rates.
- [ ] With the EventsExecutor, the event backlog is bounded (or the node is proven to keep up).

**Timing and staleness**
- [ ] The staleness test (`foot_force_timeout`) compares stamps on one clock, and its timeout is larger than the
      processing lag under load.
- [ ] `max_dt` rejects only real gaps, not samples delayed by the executor.
- [ ] The decimation (`imu_decimation`, `imu_period`, `decimation_mode`) matches the IMU rate in the launch.

**Shutdown**
- [ ] `foot_force_callback` (around line 365) cannot run after the context is shut down (it raised during shutdown).
- [ ] `ground_truth_node.py:179/197`: the gz-transport callback publishes after rclpy shutdown and ends in SIGABRT
      ("GIL released"); the callback must stop before `rclpy.try_shutdown()`.
- [ ] `executor.spin()` exits on `ExternalShutdownException` as well as `KeyboardInterrupt`.

**Numerics (floating point)**
- [ ] Every `np.linalg.inv` of a covariance or innovation matrix is of a matrix that stays positive definite (log the
      condition number in a test; the robust alternative is a Cholesky solve).
- [ ] The covariance stays symmetric after each update (Joseph form or explicit symmetrisation).
- [ ] Quaternion norms are checked against `MIN_QUATERNION_NORM` before conversion (already done at the call sites).
- [ ] Time differences are taken in float64 seconds from integer nanoseconds, never by subtracting large floats.

## 6. How to collect the evidence

```bash
~/.local/bin/memray summary -r 25 ~/sim_logs/memray_state_est.bin
```

```bash
~/.local/bin/memray flamegraph --leaks -f ~/sim_logs/memray_state_est.bin -o ~/sim_logs/memray_state_est_leaks.html
```

Then rerun with `diagnostic_logger` watching `state_estimation` (its `resident_memory_slope_mb_per_min` and
`cpu_usage_percent`), and repeat with `MALLOC_ARENA_MAX=2` and with `imu_decimation: 2` to separate the hypotheses of
sections 3 and 4.
