# Swing Leg Controller

Companion document for the `swing_leg_controller` node: the swing foot trajectory, the lift-off and touchdown logic, the Pinocchio inverse kinematics, and the analytic leg kinematics and swing control laws in the same core library. It follows the [companion documentation format](../../docs/coding-standards/companion-doc-format.md).

## 1. Purpose and Scope

The swing leg controller turns the footholds into joint-angle references. For each swing leg it interpolates the foot from where it lifted off to its foothold, with a vertical bump for clearance. For each stance leg it holds the foot where its swing ended. It converts every foot target into hip, thigh and calf angles by inverse kinematics on the robot's URDF.

**Implemented and used by the node:**

- Lift-off and touchdown detection from the gait schedule.
- The swing curve: a smoothstep blend plus a quartic bump of fixed height `swing.height`.
- Damped least squares inverse kinematics with Pinocchio, clamped to the URDF joint limits.
- Publication of the 12 joint angles.

**Implemented in the core but not called by the node:**

- `computeSwingApexHeight`, the terrain-aware apex height; the node uses the fixed height.
- `LegKinematics` and `buildJointReference`, the analytic leg kinematics and the joint velocity and acceleration references.
- The swing control laws `PdSwingLegController` and `CustomSwingLegController`, meant for the whole-body controller's swing task.

These are documented here because they are part of the component's implemented mathematics and are tested.

**Not implemented (proposed in the diagram):** the cubic Hermite vertical profile through an apex, and publication of the foot velocity and acceleration references. The node computes both but publishes only joint positions.

## 2. Diagram and Contracts

![Locomotion Reference: Swing Trajectory Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.svg)

The diagram's blocks, with their identifiers in the [data dictionary](../../docs/diagrams/components/DATA_DICTIONARY.md), map onto the implementation as follows:

- **Swing Segment Construction** (`seg`): the lift-off branch of [`controlTimerCallback`](#41-locomotion_referenceswinglegcontrollernodecontroltimercallback). The first swing starts at the measured foot (forward kinematics); later swings start at the previous planted position.
- **Terrain Clearance Estimation** (`clr`) and **Apex Selection** (`apx`): [`computeSwingApexHeight`](#48-locomotion_referencecomputeswingapexheight), implemented but not wired; the node uses `swing.height`.
- **Normalized Phase** (`np`): $s = t_{\mathrm{sw}} / T_{\mathrm{sw}}$, inside [`SwingTrajectory::computeFootReference`](#44-locomotion_referenceswingtrajectorycomputefootreference-explicit-height), with $T_{\mathrm{sw}}$ and $t_{\mathrm{sw}}$ from [`computeSwingDuration`](#42-locomotion_referencecomputeswingduration) and [`computeSwingTime`](#43-locomotion_referencecomputeswingtime).
- **Horizontal Interpolation** (`hor`) and **Vertical Cubic Hermite** (`ver`): one smoothstep blend $b(s) = 3s^2 - 2s^3$ for all three axes, plus a quartic bump $16 s^2 (1-s)^2$ on $z$. Discrepancy: this is not a piecewise cubic through an apex. The curve's height above the straight line is $h$ at $s = 1/2$, and its velocity and acceleration are continuous at both ends.
- **Reference Evaluation** (`ev`): `computeFootReference` returns position, velocity and acceleration.

**Inputs** (converted in the callbacks, then stored)

- `gait_scheduler/gait_schedule` (`GaitSchedule`): which legs swing, and the next touchdown time of each.
- `foothold_planner/footholds` (`Float64MultiArray`, 12 values): $\mathbf p_{\mathrm{td},i}$, odom frame, m; a message without exactly 12 values is ignored with a warning.
- `state_estimation/odom` (`nav_msgs/Odometry`): $\mathbf p_b$, $\mathbf q_b$, odom frame.
- `joint_states` (`sensor_msgs/JointState`): the measured angles $\mathbf q_m$, matched by name into the `joint_names` order. Only a message with all 12 joints is accepted.
- The robot model: the URDF at `urdf_path` (default `go2_description/urdf/robot.urdf`) as a fixed-base Pinocchio model; `joint_names` and `foot_frames`.

**Output**

- `~/joint_positions` (`/swing_leg_controller/joint_positions`, `Float64MultiArray`), reliable, depth 1, at `control_period` (200 Hz): the 12 joint angles $\mathbf q^{\mathrm{ref}}$, rad, in the `joint_names` order (FL FR RL RR; hip thigh calf), the order of `/effort_controller/commands`. Nothing is published while any input is older than `input_timeout`.

## 3. Equations

### 3.1 Swing timing

**Swing duration**

$$
T_{\mathrm{sw}} = \max\!\big((t_{\mathrm{td}} - t_{\mathrm{lo}})\,\alpha,\ \Delta t\big)
$$

$\alpha$ is `swing_time_fraction` (0.85) and $\Delta t$ is `control_period`. $t_{\mathrm{td}}$ is the leg's next touchdown from the schedule; when the schedule has none, the current time $t$ is used, which gives $T_{\mathrm{sw}} = \Delta t$. The trajectory reaches the foothold at $\alpha$ of the swing and then holds it.

**Swing time**

$$
t_{\mathrm{sw}} = \min\!\big(t - t_{\mathrm{lo}},\ T_{\mathrm{sw}}\big)
$$

**Swing progress**

$$
s = \frac{t_{\mathrm{sw}}}{T_{\mathrm{sw}}} \in [0, 1]
$$

### 3.2 Swing curve

**Blend**

$$
b(s) = 3s^2 - 2s^3
$$

**Blend derivatives**

$$
b'(s) = 6s(1 - s)
$$

$$
b''(s) = 6 - 12s
$$

**Bump**

$$
\beta(s) = 16\,s^2(1 - s)^2
$$

**Bump derivatives**

$$
\beta'(s) = 32\,s(1 - s)(1 - 2s)
$$

$$
\beta''(s) = 32\big((1 - 2s)^2 - 2s(1 - s)\big)
$$

The blend has zero slope at both ends. The bump is zero with zero slope at both ends and equals 1 at $s = 1/2$.

**Foot position**

$$
\mathbf p^{\mathrm{ref}}(s) = \mathbf p_{\mathrm{lo}} + (\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b(s) + h\,\beta(s)\,\hat{\mathbf z}
$$

**Foot velocity** (chain rule with $\mathrm ds / \mathrm dt = 1 / T_{\mathrm{sw}}$)

$$
\mathbf v^{\mathrm{ref}}(s) = \frac{(\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b'(s) + h\,\beta'(s)\,\hat{\mathbf z}}{T_{\mathrm{sw}}}
$$

**Foot acceleration**

$$
\mathbf a^{\mathrm{ref}}(s) = \frac{(\mathbf p_{\mathrm{td}} - \mathbf p_{\mathrm{lo}})\,b''(s) + h\,\beta''(s)\,\hat{\mathbf z}}{T_{\mathrm{sw}}^2}
$$

$h$ is `swing.height` (0.08 m), and the positions are in the odom frame. The acceleration is not continuous at $s = 0$ and $s = 1$, since $b''(0) = 6$; the velocity is.

### 3.3 Lift-off, touchdown and stance

**Lift-off position** (set once, at the first swing tick of each swing)

$$
\mathbf p_{\mathrm{lo},i} =
\begin{cases}
\mathbf p_{\mathrm{plant},i} & \text{the leg has been planted before} \\
\mathbf p_b + \mathbf R_b\,\mathrm{FK}_i(\mathbf q_m) & \text{otherwise}
\end{cases}
$$

**Planted position** (set once, at the first stance tick after a swing)

$$
\mathbf p_{\mathrm{plant},i} = \mathbf p^{\mathrm{ref}}_i \text{ of the last swing tick}
$$

**Foot target**

$$
\mathbf p^{*}_i =
\begin{cases}
\mathbf p^{\mathrm{ref}}_i(s) & \text{swing} \\
\mathbf p_{\mathrm{plant},i} & \text{stance after the first swing} \\
\text{none: } \mathbf q^{\mathrm{ref}}_i = \mathbf q_{m,i} & \text{stance before the first swing}
\end{cases}
$$

**Target in the base frame**

$$
\mathbf p^{*B}_i = \mathbf R_b^{\top}\big(\mathbf p^{*}_i - \mathbf p_b\big)
$$

### 3.4 Inverse kinematics (Pinocchio)

At iteration $n$, starting from $\mathbf q^{(0)} = \mathbf q_m$ (all 12 joints; only leg $i$'s three change):

**Foot position error**

$$
\mathbf e^{(n)} = \mathbf p^{*B}_i - \mathrm{FK}_i\big(\mathbf q^{(n)}\big)
$$

The iteration stops when $\|\mathbf e^{(n)}\| < \varepsilon$, or after $N$ iterations.

**Leg Jacobian**

$$
\mathbf J^{(n)} = \frac{\partial\,\mathrm{FK}_i}{\partial \mathbf q_i}\bigg|_{\mathbf q^{(n)}} \in \mathbb R^{3\times3}
$$

These are the linear rows, in the base axes (`LOCAL_WORLD_ALIGNED`), of the foot frame Jacobian, restricted to the leg's three columns.

**Damped least squares step**

$$
\Delta\mathbf q_i^{(n)} = \mathbf J^{(n)\top}\left(\mathbf J^{(n)}\mathbf J^{(n)\top} + \lambda^2 \mathbf I_3\right)^{-1}\mathbf e^{(n)}
$$

**Joint-limit clamp**

$$
\mathbf q_i^{(n+1)} = \operatorname{clamp}\!\big(\mathbf q_i^{(n)} + \Delta\mathbf q_i^{(n)},\ \mathbf q_{i,\min},\ \mathbf q_{i,\max}\big)
$$

**Residual**

$$
r_i = \big\|\mathbf p^{*B}_i - \mathrm{FK}_i(\mathbf q^{(\mathrm{final})})\big\|
$$

$N$, $\varepsilon$ and $\lambda$ are `ik.maximum_iterations` (20), `ik.tolerance` (10⁻⁵ m) and `ik.damping` (10⁻³ m). The node warns when $r_i$ exceeds `ik.warn_residual` (0.01 m), that is, when the target is out of reach. The solution is then the closest point within the joint limits.

### 3.5 Terrain-aware apex height (core, not called by the node)

**Line height along the swing**

$$
\ell_z(s) = p_{\mathrm{lo},z} + (p_{\mathrm{td},z} - p_{\mathrm{lo},z})\,b(s)
$$

**Sample count**

$$
n = \operatorname{clamp}\!\left(\left\lceil \frac{0.7 \cdot 1.5\,\|\mathbf p_{\mathrm{td},xy} - \mathbf p_{\mathrm{lo},xy}\|}{\delta / 2} \right\rceil + 1,\ 15,\ 256\right)
$$

The horizontal speed is at most $1.5\,\|\Delta\mathbf p_{xy}\|$ per unit $s$ (at $s = 1/2$), so this keeps the samples within half a cell $\delta / 2$ of each other over $s \in [0.15, 0.85]$.

**Sample progress**

$$
s_k = 0.15 + 0.7\,\frac{k}{n - 1}
$$

**Height needed at a sample** (from $\ell_z(s_k) + h\,\beta(s_k) \ge T_k + z_{\mathrm{off}} + c\,\beta(s_k)$)

$$
h_k = \frac{T_k + z_{\mathrm{off}} - \ell_z(s_k)}{\beta(s_k)} + c
$$

$T_k$ is the terrain height at $\mathbf p_{\mathrm{lo},xy} + \Delta\mathbf p_{xy}\,b(s_k)$; samples of unknown terrain are skipped.

**Apex height**

$$
h = \min\!\Big(\max\big(h_{\min},\ \max_k h_k\big),\ h_{\max}\Big)
$$

When the map is empty the result is $\min(h_{\min}, h_{\max})$. The clearance fades with $\beta(s)$ toward lift-off and touchdown, so on flat ground the result is $h_{\min}$ whenever $c \le h_{\min}$.

### 3.6 Analytic leg kinematics and swing control laws (core, not called by the node)

**Forward kinematics** (hip about $x$, thigh and calf about $y$, body frame)

$$
\mathbf p(\mathbf q) = \mathbf p_{\mathrm{hip}} + \mathbf R_x(q_1)\Big(\mathbf p_{\mathrm{thigh}} + \mathbf R_y(q_2)\big(-L_1\hat{\mathbf z} + \mathbf R_y(q_3)(-L_2\hat{\mathbf z})\big)\Big)
$$

**Jacobian column of joint $k$**

$$
\mathbf J_{:,k} = \mathbf a_k \times (\mathbf p - \mathbf p_k)
$$

The axes are $\mathbf a_1 = \hat{\mathbf x}$ and $\mathbf a_2 = \mathbf a_3 = \mathbf R_x(q_1)\hat{\mathbf y}$. The joint positions are $\mathbf p_1 = \mathbf p_{\mathrm{hip}}$, $\mathbf p_2 = \mathbf p_{\mathrm{hip}} + \mathbf R_x(q_1)\mathbf p_{\mathrm{thigh}}$ and $\mathbf p_3 = \mathbf p_2 - L_1 \mathbf R_x(q_1)\mathbf R_y(q_2)\hat{\mathbf z}$.

**Bias acceleration** (second central difference along $\mathbf q + \dot{\mathbf q}\,t$, step $\Delta = 10^{-4}$ s)

$$
\dot{\mathbf J}\dot{\mathbf q} \approx \frac{\mathbf p(\mathbf q + \dot{\mathbf q}\Delta) - 2\,\mathbf p(\mathbf q) + \mathbf p(\mathbf q - \dot{\mathbf q}\Delta)}{\Delta^2}
$$

`LegKinematics::solveInverseKinematics` is the damped least squares step of section 3.4 without the joint-limit clamp.

**Foot reference relative to the body** (`buildJointReference`; $\boldsymbol\omega^B = \mathbf R_b^\top \boldsymbol\omega_b$)

$$
\mathbf r = \mathbf R_b^{\top}(\mathbf p^{\mathrm{ref}} - \mathbf p_b)
$$

$$
\dot{\mathbf r} = \mathbf R_b^{\top}(\mathbf v^{\mathrm{ref}} - \mathbf v_b) - \boldsymbol\omega^B \times \mathbf r
$$

$$
\ddot{\mathbf r} = \mathbf R_b^{\top}\mathbf a^{\mathrm{ref}}
$$

The base's own acceleration and the rotational terms are left out of $\ddot{\mathbf r}$; the tracking law's feedback corrects them.

**Joint reference**

$$
\mathbf q^{\mathrm{ref}} = \mathrm{IK}(\mathbf r,\ \mathbf q_m)
$$

$$
\dot{\mathbf q}^{\mathrm{ref}} = \mathbf J^{-1}\dot{\mathbf r}
$$

$$
\ddot{\mathbf q}^{\mathrm{ref}} = \mathbf J^{-1}\big(\ddot{\mathbf r} - \dot{\mathbf J}\dot{\mathbf q}^{\mathrm{ref}}\big)
$$

**Swing control law** (`PdSwingLegController`; `CustomSwingLegController` is currently the same law)

$$
\ddot{\mathbf q}^{\mathrm{cmd}} = \ddot{\mathbf q}^{\mathrm{ref}} + k_p\,(\mathbf q^{\mathrm{ref}} - \mathbf q) + k_d\,(\dot{\mathbf q}^{\mathrm{ref}} - \dot{\mathbf q})
$$

### 3.7 Symbol-to-source correspondence

- $t$: `tNow`; $t_{\mathrm{lo}}$: `liftOffTimes[ leg ]`; $t_{\mathrm{td}}$: `touchdownTime`; $\alpha$: `swingTimeFraction`; $\Delta t$: `controlPeriod`; $T_{\mathrm{sw}}$: `swingDuration`; $t_{\mathrm{sw}}$: `swingTime`; $s$: `s`.
- $b$, $b'$, $b''$: `blend`, `blendDerivative`, `blendSecondDerivative`; $\beta$, $\beta'$, $\beta''$: `bump`, `bumpDerivative`, `bumpSecondDerivative`; $h$: `swingHeight`.
- $\mathbf p_{\mathrm{lo}}$: `liftOffPositions[ leg ]` / `startPosition`; $\mathbf p_{\mathrm{td}}$: `( *footholds )[ leg ]` / `endPosition`; $\mathbf p_{\mathrm{plant}}$: `plantedPositions[ leg ]`; $\mathbf p^{\mathrm{ref}}$ of the last swing tick: `lastSwingTargets[ leg ]`; $\mathbf p^*$: `footTarget`; $\mathbf p^{*B}$: `footInBase`.
- $\mathbf p_b$, $\mathbf R_b$: `basePosition`, `baseOrientation`; $\mathbf q_m$: `measuredJointPositions`; $\mathbf q^{\mathrm{ref}}$: `jointPositions`.
- $\mathbf e$: `error`; $\mathbf J$: `legJacobian`; $\mathbf J\mathbf J^\top + \lambda^2\mathbf I$: `damped`; $\Delta\mathbf q_i$: `step`; $r_i$: `residual`; $N$, $\varepsilon$, $\lambda$: `settings.maximumIterations`, `settings.tolerance`, `settings.damping`.
- Apex: $h_{\min}$, $h_{\max}$, $c$: `minimumSwingHeight`, `maximumSwingHeight`, `clearance`; $h_k$: the argument of `std::max` that updates `neededHeight`; $\ell_z$: `lineHeight`; $T_k$: `terrainHeight`.
- Leg kinematics: $L_1$, $L_2$: `thighLength`, `calfLength`; $\mathbf p_{\mathrm{hip}}$, $\mathbf p_{\mathrm{thigh}}$: `hipPosition`, `thighOffset`; $\mathbf r$, $\dot{\mathbf r}$, $\ddot{\mathbf r}$: `footPosition`, `footVelocity`, `footAcceleration`; $k_p$, $k_d$: `gains.kp`, `gains.kd`.

## 4. Pseudocode and Implementation

### Mathematical Pseudocode

One swing tick of leg $i$:

```text
T_sw   = max( ( t_td - t_lo ) * alpha, dt )
t_sw   = min( t - t_lo, T_sw )
s      = t_sw / T_sw

b      = 3 * s^2 - 2 * s^3
beta   = 16 * s^2 * ( 1 - s )^2
p_ref  = p_lo + ( p_td - p_lo ) * b + h * beta * z_hat

p_B    = R_b^T * ( p_ref - p_b )

q = q_m
repeat up to N times
    e = p_B - FK_i( q )
    stop if |e| < epsilon
    J = d FK_i / d q_i                         // 3 x 3
    q_i = clamp( q_i + J^T * ( J * J^T + lambda^2 * I )^-1 * e, q_min, q_max )
residual = | p_B - FK_i( q ) |
```

### Algorithmic Pseudocode

```text
isSwinging, liftOffTimes, liftOffPositions         // per leg: swing state and where and when it began
lastSwingTargets                                   // per leg: the latest swing foot reference, odom frame
plantedPositions                                   // per leg: where the last swing ended, or none

// every tick of controlTimer (SwingLegControllerNode::controlTimerCallback)
if any of schedule, odometry, footholds, joint states is missing, or the schedule has no contacts
    log "waiting" and return
if any input is older than input_timeout
    log "input lost" and return

t = now
jointPositions = measured angles
contacts = computeContactsAt( schedule, t )
foreach leg
    if leg is in stance in contacts
        if isSwinging[ leg ]                       // touchdown
            set isSwinging[ leg ] to false
            set plantedPositions[ leg ] to lastSwingTargets[ leg ]
        footTarget = plantedPositions[ leg ]       // none before the first swing
    else
        if not isSwinging[ leg ]                   // lift-off
            set isSwinging[ leg ] to true
            set liftOffTimes[ leg ] to t
            set liftOffPositions[ leg ] to plantedPositions[ leg ], or the measured foot in the odom frame
        touchdownTime = computeNextTouchdownTime( schedule, leg, t ), or t
        swingDuration = computeSwingDuration( liftOffTimes[ leg ], touchdownTime, alpha, dt )
        swingTime     = computeSwingTime( t, liftOffTimes[ leg ], swingDuration )
        footReference = computeFootReference( liftOffPositions[ leg ], footholds[ leg ], swingTime, swingDuration )
        set lastSwingTargets[ leg ] to footReference.position
        footTarget = footReference.position
    if footTarget exists
        footInBase = computeFramePosition( p_b, q_b, footTarget )
        jointPositions[ leg ] = solveInverseKinematics( leg, footInBase, measured angles, residual )
        if residual > ik.warn_residual
            log "foot target out of reach"

publish convertJointVectorToJointPositionsMessage( jointPositions )
```

### 4.1 locomotion_reference::SwingLegControllerNode::controlTimerCallback

**Files:** [SwingLegControllerNode.hpp](../include/locomotion_reference/nodes/SwingLegControllerNode.hpp), [SwingLegControllerNode.cpp](../src/nodes/SwingLegControllerNode.cpp)

<!-- CODE src/nodes/SwingLegControllerNode.cpp SwingLegControllerNode::controlTimerCallback -->

```cpp
void SwingLegControllerNode::controlTimerCallback()
{


    // pseudo-code:
    // wait for every input; stop when any is older than input_timeout
    // for each leg i:
    //     stance: at touchdown planted_i = last swing target_i;  target_i = planted_i (none before the first swing)
    //     swing:  at lift-off t_lo_i = t, p_lo_i = planted_i or computeWorldPosition( p, q, FK_i( q_measured ) )
    //             T_swing   = computeSwingDuration( t_lo_i, next touchdown or t, swing_time_fraction, dt )
    //             t_swing   = computeSwingTime( t, t_lo_i, T_swing )
    //             target_i  = SwingTrajectory( p_lo_i, foothold_i, t_swing, T_swing ).position
    //     q_i = IK_i( computeFramePosition( p, q, target_i ), seed q_measured ) when there is a target, else q_measured_i
    // publish q


    // Wait for every input
    const bool hasJointStates = jointStatesTime.nanoseconds() != 0;
    if ( !latestGaitSchedule || !latestOdometry || !footholds || !hasJointStates || latestGaitSchedule->contacts.empty() )
    {
        RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 2000, "Waiting for %s%s%s%s",
                              latestGaitSchedule ? "" : "the gait schedule, ", footholds ? "" : "the footholds, ",
                              latestOdometry ? "" : "the odometry, ", hasJointStates ? "" : "the joint states" );
        return;
    }


    // Stop publishing when any input is lost: a reference built on a frozen input is wrong
    const double ages[ 4 ] = { computeAge( gaitScheduleTime ), computeAge( footholdsTime ), computeAge( odometryTime ), computeAge( jointStatesTime ) };
    if ( *std::max_element( ages, ages + 4 ) > inputTimeout )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing: gait schedule %.3f s, footholds %.3f s, "
                              "odometry %.3f s, joint states %.3f s old (input_timeout %.3f s)", ages[ 0 ], ages[ 1 ], ages[ 2 ], ages[ 3 ], inputTimeout );
        return;
    }


    const double tNow = now().seconds();


    // Base pose, odom frame
    const Eigen::Vector3d    basePosition    = latestOdometry->p;
    const Eigen::Quaterniond baseOrientation = latestOdometry->q;

    JointVector   jointPositions = measuredJointPositions;
    const uint8_t contacts       = computeContactsAt( *latestGaitSchedule, tNow );


    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        std::optional<Eigen::Vector3d> footTarget;     // odom frame; none: repeat the measured angles

        if ( isLegInStance( contacts, leg ) )
        {
            // Touchdown: the foot is planted where its swing ended
            if ( isSwinging[ leg ] )
            {
                isSwinging[ leg ]       = false;
                plantedPositions[ leg ] = lastSwingTargets[ leg ];
            }
            footTarget = plantedPositions[ leg ];     // none before the leg's first swing
        }
        else
        {
            // 1. Lift-off: remember when, and where the foot left the ground (odom frame, so it stays fixed as the body moves)
            if ( !isSwinging[ leg ] )
            {
                isSwinging[ leg ]       = true;
                liftOffTimes[ leg ]     = tNow;
                liftOffPositions[ leg ] = plantedPositions[ leg ].value_or(
                    computeWorldPosition( basePosition, baseOrientation, robotKinematics->computeFootPosition( leg, measuredJointPositions ) ) );
            }

            // 2. Desired foot position: the trajectory takes swing_time_fraction of the swing, then holds the foothold
            const std::optional<double> touchdownTime = computeNextTouchdownTime( *latestGaitSchedule, leg, tNow );
            const double                swingDuration = computeSwingDuration( liftOffTimes[ leg ], touchdownTime.value_or( tNow ), swingTimeFraction, controlPeriod );
            const double                swingTime     = computeSwingTime( tNow, liftOffTimes[ leg ], swingDuration );

            const FootReference footReference = swingTrajectory->computeFootReference(
                liftOffPositions[ leg ], ( *footholds )[ leg ], swingTime, swingDuration );
            lastSwingTargets[ leg ] = footReference.position;
            footTarget              = footReference.position;
        }

        // 3. Joint angles (Pinocchio IK), with the target in the base frame
        if ( footTarget )
        {
            const Eigen::Vector3d footInBase = computeFramePosition( basePosition, baseOrientation, *footTarget );
            double                residual   = 0.0;
            jointPositions.segment<3>( 3 * leg ) = robotKinematics->solveInverseKinematics( leg, footInBase, measuredJointPositions, &residual );
            if ( residual > inverseKinematicsWarnResidual )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Leg %d foot target out of reach: IK is %.3f m off "
                                      "(ik.warn_residual %.3f m)", leg, residual, inverseKinematicsWarnResidual );
            }
        }
    }


    // Publish the 12 angles in the joint_names order
    jointPositionsPublisher->publish( convertJointVectorToJointPositionsMessage( jointPositions ) );
}
```

### 4.2 locomotion_reference::computeSwingDuration

**Files:** [SwingTrajectory.hpp](../include/locomotion_reference/swing_leg_controller/SwingTrajectory.hpp), [SwingTrajectory.cpp](../src/swing_leg_controller/SwingTrajectory.cpp)

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp computeSwingDuration -->

```cpp
double computeSwingDuration( double liftOffTime,
                             double touchdownTime,
                             double swingTimeFraction,
                             double minimumDuration )
{


    // pseudo-code:
    // T_swing = max( ( t_touchdown - t_liftoff ) * swingTimeFraction, minimumDuration )


    return std::max( ( touchdownTime - liftOffTime ) * swingTimeFraction, minimumDuration );
}
```

### 4.3 locomotion_reference::computeSwingTime

**Files:** [SwingTrajectory.hpp](../include/locomotion_reference/swing_leg_controller/SwingTrajectory.hpp), [SwingTrajectory.cpp](../src/swing_leg_controller/SwingTrajectory.cpp)

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp computeSwingTime -->

```cpp
double computeSwingTime( double t,
                         double liftOffTime,
                         double swingDuration )
{


    // pseudo-code:
    // t_swing = min( t - t_liftoff, T_swing )


    return std::min( t - liftOffTime, swingDuration );
}
```

### 4.4 locomotion_reference::SwingTrajectory::computeFootReference (explicit height)

The overload without a height, which the node calls, forwards to this one with the stored `swingHeight`.

**Files:** [SwingTrajectory.hpp](../include/locomotion_reference/swing_leg_controller/SwingTrajectory.hpp), [SwingTrajectory.cpp](../src/swing_leg_controller/SwingTrajectory.cpp)

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp SwingTrajectory::computeFootReference#2 -->

```cpp
FootReference SwingTrajectory::computeFootReference( const Eigen::Vector3d & startPosition,
                                                     const Eigen::Vector3d & endPosition,
                                                     double                  swingTime,
                                                     double                  swingDuration,
                                                     double                  swingHeight ) const
{


    // pseudo-code:
    // s        = swingTime / swingDuration                      progress through the swing, 0 to 1
    //
    // b        = 3 s^2 - 2 s^3                                  smooth blend from start to end, zero slope at both ends
    // b'       = 6 s ( 1 - s )
    // b''      = 6 - 12 s
    //
    // bump     = 16 s^2 ( 1 - s )^2                             0 at both ends, 1 at mid-swing
    // bump'    = 32 s ( 1 - s )( 1 - 2 s )
    // bump''   = 32 ( ( 1 - 2 s )^2 - 2 s ( 1 - s ) )
    //
    // position     = p0 + ( p1 - p0 ) b  + h bump  z
    // velocity     = ( ( p1 - p0 ) b' + h bump' z ) / swingDuration      chain rule: d/dt = d/ds * ds/dt, ds/dt = 1 / swingDuration
    // acceleration = ( ( p1 - p0 ) b'' + h bump'' z ) / swingDuration^2


    const double s = swingTime / swingDuration;


    const double blend                 = 3.0 * s * s - 2.0 * s * s * s;
    const double blendDerivative       = 6.0 * s * ( 1.0 - s );
    const double blendSecondDerivative = 6.0 - 12.0 * s;


    const double bump                 = 16.0 * s * s * ( 1.0 - s ) * ( 1.0 - s );
    const double bumpDerivative       = 32.0 * s * ( 1.0 - s ) * ( 1.0 - 2.0 * s );
    const double bumpSecondDerivative = 32.0 * ( ( 1.0 - 2.0 * s ) * ( 1.0 - 2.0 * s ) - 2.0 * s * ( 1.0 - s ) );


    FootReference footReference;
    footReference.position = startPosition + ( endPosition - startPosition ) * blend
                           + swingHeight * bump * Eigen::Vector3d::UnitZ();
    footReference.velocity = ( ( endPosition - startPosition ) * blendDerivative
                           + swingHeight * bumpDerivative * Eigen::Vector3d::UnitZ() ) / swingDuration;
    footReference.acceleration = ( ( endPosition - startPosition ) * blendSecondDerivative
                               + swingHeight * bumpSecondDerivative * Eigen::Vector3d::UnitZ() ) / ( swingDuration * swingDuration );


    return footReference;
}
```

### 4.5 locomotion_reference::RobotKinematics::solveInverseKinematics

**Files:** [RobotKinematics.hpp](../include/locomotion_reference/swing_leg_controller/RobotKinematics.hpp), [RobotKinematics.cpp](../src/swing_leg_controller/RobotKinematics.cpp)

<!-- CODE src/swing_leg_controller/RobotKinematics.cpp RobotKinematics::solveInverseKinematics -->

```cpp
Eigen::Vector3d RobotKinematics::solveInverseKinematics( int                     leg,
                                                         const Eigen::Vector3d & footPosition,
                                                         const JointVector &     seed,
                                                         double *                residual ) const
{


    // pseudo-code:
    // q = seed
    // repeat up to maximumIterations:
    //     e  = p_target - FK( q )                           foot position error, base frame
    //     stop if |e| < tolerance
    //     J  = d FK / d q_leg                               3 x 3, the leg's columns of the foot frame Jacobian
    //     q_leg += J^T ( J J^T + lambda^2 I )^-1 e         damped least squares step
    //     clamp q_leg to the URDF joint limits
    // residual = | p_target - FK( q ) |
    //
    // robust alternative: ( J J^T + lambda^2 I ).ldlt().solve( e )


    Eigen::VectorXd             q             = convertJointVectorToPinocchioConfiguration( seed );
    Eigen::MatrixXd             frameJacobian = Eigen::MatrixXd::Zero( 6, model.nv );
    const pinocchio::FrameIndex frameId       = footFrameIds[ leg ];


    for ( int iteration = 0; iteration < settings.maximumIterations; ++iteration )
    {
        pinocchio::forwardKinematics( model, data, q );
        const Eigen::Vector3d error = footPosition - pinocchio::updateFramePlacement( model, data, frameId ).translation();
        if ( error.norm() < settings.tolerance )
        {
            break;
        }

        // linear rows of the Jacobian in the base axes ( LOCAL_WORLD_ALIGNED ), only this leg's three columns
        frameJacobian.setZero();
        pinocchio::computeFrameJacobian( model, data, q, frameId, pinocchio::LOCAL_WORLD_ALIGNED, frameJacobian );
        Eigen::Matrix3d legJacobian;
        for ( int joint = 0; joint < 3; ++joint )
        {
            legJacobian.col( joint ) = frameJacobian.block<3, 1>( 0, vIndices[ 3 * leg + joint ] );
        }

        const Eigen::Matrix3d damped = legJacobian * legJacobian.transpose() + settings.damping * settings.damping * Eigen::Matrix3d::Identity();
        const Eigen::Vector3d step   = legJacobian.transpose() * damped.inverse() * error;    // was damped.ldlt().solve( error )

        for ( int joint = 0; joint < 3; ++joint )
        {
            const int index = qIndices[ 3 * leg + joint ];
            q[ index ] = std::clamp( q[ index ] + step[ joint ], model.lowerPositionLimit[ index ], model.upperPositionLimit[ index ] );
        }
    }


    if ( residual != nullptr )
    {
        pinocchio::forwardKinematics( model, data, q );
        *residual = ( footPosition - pinocchio::updateFramePlacement( model, data, frameId ).translation() ).norm();
    }


    return Eigen::Vector3d( q[ qIndices[ 3 * leg ] ], q[ qIndices[ 3 * leg + 1 ] ], q[ qIndices[ 3 * leg + 2 ] ] );
}
```

Pinocchio entry points (Pinocchio 4.1.0, `ros-jazzy-pinocchio`): `pinocchio::urdf::buildModel` (fixed base), `pinocchio::forwardKinematics( model, data, q )`, `pinocchio::updateFramePlacement( model, data, frameId )` and `pinocchio::computeFrameJacobian( model, data, q, frameId, LOCAL_WORLD_ALIGNED, J )`. `model.lowerPositionLimit` and `upperPositionLimit` come from the URDF.

### 4.6 locomotion_reference::RobotKinematics::computeFootPosition

Used for the first lift-off position.

**Files:** [RobotKinematics.hpp](../include/locomotion_reference/swing_leg_controller/RobotKinematics.hpp), [RobotKinematics.cpp](../src/swing_leg_controller/RobotKinematics.cpp)

<!-- CODE src/swing_leg_controller/RobotKinematics.cpp RobotKinematics::computeFootPosition -->

```cpp
Eigen::Vector3d RobotKinematics::computeFootPosition( int leg, const JointVector & jointPositions ) const
{


    // pseudo-code:
    // p_foot = translation of the foot frame placement FK( q ), base frame


    const Eigen::VectorXd q = convertJointVectorToPinocchioConfiguration( jointPositions );


    pinocchio::forwardKinematics( model, data, q );


    return pinocchio::updateFramePlacement( model, data, footFrameIds[ leg ] ).translation();
}
```

### 4.7 locomotion_reference::computeFramePosition

**Files:** [FrameTransforms.hpp](../include/locomotion_reference/FrameTransforms.hpp), [FrameTransforms.cpp](../src/FrameTransforms.cpp)

<!-- CODE src/FrameTransforms.cpp computeFramePosition -->

```cpp
Eigen::Vector3d computeFramePosition( const Eigen::Vector3d &    framePosition,
                                      const Eigen::Quaterniond & frameOrientation,
                                      const Eigen::Vector3d &    worldPosition )
{


    // pseudo-code:
    // p_in_frame = inverse( R_frame ) ( p_world - p_frame )


    return frameOrientation.inverse() * ( worldPosition - framePosition );
}
```

### 4.8 locomotion_reference::computeSwingApexHeight

Declared with the foothold selector because it reads the same terrain map; not called by the node yet.

**Files:** [FootholdSelector.hpp](../include/locomotion_reference/foothold_planner/FootholdSelector.hpp), [FootholdSelector.cpp](../src/foothold_planner/FootholdSelector.cpp)

<!-- CODE src/foothold_planner/FootholdSelector.cpp computeSwingApexHeight -->

```cpp
double computeSwingApexHeight( const TerrainMap &      terrain,
                               const Eigen::Vector3d & start,
                               const Eigen::Vector3d & end,
                               double                  minimumSwingHeight,
                               double                  maximumSwingHeight,
                               double                  clearance,
                               double                  footHeightOffset )
{


    // pseudo-code:
    // the swing curve (same as SwingTrajectory):
    //     b( s )      = 3 s^2 - 2 s^3,  bump( s ) = 16 s^2 ( 1 - s )^2
    //     xy( s )     = start.xy + ( end.xy - start.xy ) b( s )
    //     line_z( s ) = start.z  + ( end.z  - start.z  ) b( s )
    //     z( s )      = line_z( s ) + h bump( s )
    // for s_k evenly spaced in [ 0.15, 0.85 ] with a known terrain height T_k = terrain( xy( s_k ) ):
    //     z( s_k ) >= T_k + footHeightOffset + clearance bump( s_k )   <=>   h >= ( T_k + footHeightOffset - line_z( s_k ) ) / bump( s_k ) + clearance
    // (the clearance fades with bump( s ) toward lift-off and touchdown, so flat ground needs only the clearance at the apex)
    // h = min( max( minimumSwingHeight, max_k needed_k ), maximumSwingHeight )
    //
    // sample count: the xy speed is at most 1.5 |end.xy - start.xy| per unit s (at s = 1/2), so
    // n - 1 >= 0.7 * 1.5 * length / ( resolution / 2 ) keeps the samples within half a cell of each other


    if ( terrain.isEmpty() )
    {
        return std::min( minimumSwingHeight, maximumSwingHeight );
    }


    const double horizontalLength = ( end.head<2>() - start.head<2>() ).norm();
    const double progressRange    = LAST_CHECKED_PROGRESS - FIRST_CHECKED_PROGRESS;
    const double denseSampleCount = std::ceil( progressRange * 1.5 * horizontalLength / ( 0.5 * terrain.getResolution() ) ) + 1.0;
    const int    sampleCount      = static_cast<int>( std::clamp( denseSampleCount,
                                                                  static_cast<double>( MINIMUM_APEX_SAMPLE_COUNT ),
                                                                  static_cast<double>( MAXIMUM_APEX_SAMPLE_COUNT ) ) );

    double neededHeight = minimumSwingHeight;

    for ( int k = 0; k < sampleCount; ++k )
    {
        const double s     = FIRST_CHECKED_PROGRESS + progressRange * k / ( sampleCount - 1 );
        const double blend = 3.0 * s * s - 2.0 * s * s * s;
        const double bump  = 16.0 * s * s * ( 1.0 - s ) * ( 1.0 - s );

        const Eigen::Vector2d       samplePosition = start.head<2>() + ( end.head<2>() - start.head<2>() ) * blend;
        const double                lineHeight     = start.z() + ( end.z() - start.z() ) * blend;
        const std::optional<double> terrainHeight  = terrain.computeElevation( samplePosition );

        if ( !terrainHeight )
        {
            continue;
        }

        neededHeight = std::max( neededHeight, ( *terrainHeight + footHeightOffset - lineHeight ) / bump + clearance );
    }


    return std::min( std::max( neededHeight, minimumSwingHeight ), maximumSwingHeight );
}
```

### 4.9 locomotion_reference::LegKinematics::computeFootPosition

**Files:** [LegKinematics.hpp](../include/locomotion_reference/swing_leg_controller/LegKinematics.hpp), [LegKinematics.cpp](../src/swing_leg_controller/LegKinematics.cpp)

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::computeFootPosition -->

```cpp
Eigen::Vector3d LegKinematics::computeFootPosition( const Eigen::Vector3d & jointPositions ) const
{


    // pseudo-code:
    // p = p_hip + Rx( q_hip ) ( p_thigh + Ry( q_thigh ) ( ( 0, 0, -L_thigh ) + Ry( q_calf ) ( 0, 0, -L_calf ) ) )


    const Eigen::Matrix3d hipRotation   = Eigen::AngleAxisd( jointPositions( 0 ), Eigen::Vector3d::UnitX() ).toRotationMatrix();
    const Eigen::Matrix3d thighRotation = Eigen::AngleAxisd( jointPositions( 1 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();
    const Eigen::Matrix3d calfRotation  = Eigen::AngleAxisd( jointPositions( 2 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();


    const Eigen::Vector3d thigh( 0.0, 0.0, -geometry.thighLength );
    const Eigen::Vector3d calf( 0.0, 0.0, -geometry.calfLength );


    return geometry.hipPosition + hipRotation * ( geometry.thighOffset + thighRotation * ( thigh + calfRotation * calf ) );
}
```

### 4.10 locomotion_reference::LegKinematics::computeFootJacobian

**Files:** [LegKinematics.hpp](../include/locomotion_reference/swing_leg_controller/LegKinematics.hpp), [LegKinematics.cpp](../src/swing_leg_controller/LegKinematics.cpp)

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::computeFootJacobian -->

```cpp
Eigen::Matrix3d LegKinematics::computeFootJacobian( const Eigen::Vector3d & jointPositions ) const
{


    // pseudo-code:
    // column i = a_i x ( p_foot - p_i )        a revolute joint moves the foot along its axis crossed with the lever arm
    //   hip:   a = x,                      p_i = p_hip
    //   thigh: a = Rx( q_hip ) y,          p_i = p_hip + Rx( q_hip ) p_thigh
    //   calf:  a = Rx( q_hip ) y,          p_i = thigh joint + Rx( q_hip ) Ry( q_thigh ) ( 0, 0, -L_thigh )
    //          (a rotation about y keeps the y axis, so the calf axis is the thigh axis)


    const Eigen::Matrix3d hipRotation   = Eigen::AngleAxisd( jointPositions( 0 ), Eigen::Vector3d::UnitX() ).toRotationMatrix();
    const Eigen::Matrix3d thighRotation = Eigen::AngleAxisd( jointPositions( 1 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();


    const Eigen::Vector3d footPosition       = computeFootPosition( jointPositions );
    const Eigen::Vector3d thighJointPosition = geometry.hipPosition + hipRotation * geometry.thighOffset;
    const Eigen::Vector3d calfJointPosition  = thighJointPosition
                                             + hipRotation * thighRotation * Eigen::Vector3d( 0.0, 0.0, -geometry.thighLength );


    const Eigen::Vector3d hipAxis   = Eigen::Vector3d::UnitX();
    const Eigen::Vector3d thighAxis = hipRotation * Eigen::Vector3d::UnitY();


    Eigen::Matrix3d jacobian;
    jacobian.col( 0 ) = hipAxis.cross( footPosition - geometry.hipPosition );
    jacobian.col( 1 ) = thighAxis.cross( footPosition - thighJointPosition );
    jacobian.col( 2 ) = thighAxis.cross( footPosition - calfJointPosition );


    return jacobian;
}
```

### 4.11 locomotion_reference::LegKinematics::computeFootBiasAcceleration

**Files:** [LegKinematics.hpp](../include/locomotion_reference/swing_leg_controller/LegKinematics.hpp), [LegKinematics.cpp](../src/swing_leg_controller/LegKinematics.cpp)

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::computeFootBiasAcceleration -->

```cpp
Eigen::Vector3d LegKinematics::computeFootBiasAcceleration( const Eigen::Vector3d & jointPositions,
                                                            const Eigen::Vector3d & jointVelocities ) const
{


    // pseudo-code:
    // Along q( t ) = q + qdot t (no joint acceleration), d^2 p / dt^2 = Jdot qdot, so with a small step dt
    // Jdot qdot = ( p( q + qdot dt ) - 2 p( q ) + p( q - qdot dt ) ) / dt^2


    const double dt = BIAS_DIFFERENCE_STEP;


    return ( computeFootPosition( jointPositions + jointVelocities * dt )
             - 2.0 * computeFootPosition( jointPositions )
             + computeFootPosition( jointPositions - jointVelocities * dt ) ) / ( dt * dt );
}
```

### 4.12 locomotion_reference::LegKinematics::solveInverseKinematics

**Files:** [LegKinematics.hpp](../include/locomotion_reference/swing_leg_controller/LegKinematics.hpp), [LegKinematics.cpp](../src/swing_leg_controller/LegKinematics.cpp)

<!-- CODE src/swing_leg_controller/LegKinematics.cpp LegKinematics::solveInverseKinematics -->

```cpp
Eigen::Vector3d LegKinematics::solveInverseKinematics( const Eigen::Vector3d & footPosition,
                                                       const Eigen::Vector3d & jointSeed ) const
{


    // pseudo-code:
    // q = seed
    // repeat: e = p_target - p( q ); stop when |e| < tolerance
    //         q = q + J^T ( J J^T + lambda^2 I )^-1 e          damped least squares Newton step
    //
    // robust alternative: ( J J^T + lambda^2 I ).ldlt().solve( e )


    Eigen::Vector3d jointPositions = jointSeed;
    for ( int iteration = 0; iteration < INVERSE_KINEMATICS_ITERATIONS; ++iteration )
    {
        const Eigen::Vector3d error = footPosition - computeFootPosition( jointPositions );
        if ( error.norm() < INVERSE_KINEMATICS_TOLERANCE )
        {
            break;
        }


        const Eigen::Matrix3d jacobian = computeFootJacobian( jointPositions );
        const Eigen::Matrix3d damping  = INVERSE_KINEMATICS_DAMPING * INVERSE_KINEMATICS_DAMPING * Eigen::Matrix3d::Identity();
        jointPositions += jacobian.transpose() * ( jacobian * jacobian.transpose() + damping ).inverse() * error;
    }


    return jointPositions;
}
```

### 4.13 locomotion_reference::buildJointReference

**Files:** [LegKinematics.hpp](../include/locomotion_reference/swing_leg_controller/LegKinematics.hpp), [LegKinematics.cpp](../src/swing_leg_controller/LegKinematics.cpp)

<!-- CODE src/swing_leg_controller/LegKinematics.cpp buildJointReference -->

```cpp
JointReference buildJointReference( const LegKinematics &   legKinematics,
                                    const FootReference &   footReference,
                                    const BaseState &       baseState,
                                    const Eigen::Vector3d & jointSeed )
{


    // pseudo-code:
    // R = base orientation,  w = R^T w_world                        base angular velocity in the body frame
    // r      = R^T ( p_ref - p_base )                               foot relative to the body, body frame
    // rdot   = R^T ( v_ref - v_base ) - w x r                       its rate of change as seen from the body
    // rddot  = R^T a_ref                                            (the base's acceleration and rotation are left out;
    //                                                                the tracking law's feedback corrects them)
    // q      = inverse kinematics( r, seed )
    // qdot   = J( q )^-1 rdot
    // qddot  = J( q )^-1 ( rddot - Jdot qdot )
    //
    // robust alternative: J.partialPivLu().solve( ... )


    const Eigen::Matrix3d R               = baseState.q.toRotationMatrix();
    const Eigen::Vector3d angularVelocity = R.transpose() * baseState.w;


    const Eigen::Vector3d footPosition     = R.transpose() * ( footReference.position - baseState.p );
    const Eigen::Vector3d footVelocity     = R.transpose() * ( footReference.velocity - baseState.v ) - angularVelocity.cross( footPosition );
    const Eigen::Vector3d footAcceleration = R.transpose() * footReference.acceleration;


    JointReference jointReference;
    jointReference.positions = legKinematics.solveInverseKinematics( footPosition, jointSeed );


    const Eigen::Matrix3d jacobianInverse = legKinematics.computeFootJacobian( jointReference.positions ).inverse();
    jointReference.velocities    = jacobianInverse * footVelocity;
    jointReference.accelerations = jacobianInverse * ( footAcceleration
                                   - legKinematics.computeFootBiasAcceleration( jointReference.positions, jointReference.velocities ) );


    return jointReference;
}
```

### 4.14 locomotion_reference::PdSwingLegController::computeJointAcceleration

**Files:** [SwingLegController.hpp](../include/locomotion_reference/swing_leg_controller/SwingLegController.hpp), [SwingLegController.cpp](../src/swing_leg_controller/SwingLegController.cpp)

<!-- CODE src/swing_leg_controller/SwingLegController.cpp PdSwingLegController::computeJointAcceleration -->

```cpp
Eigen::Vector3d PdSwingLegController::computeJointAcceleration( const JointReference & desired,
                                                                const JointState &     measured ) const
{


    // pseudo-code:
    // qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )
    //
    // The reference acceleration carries the swing's motion; a spring (kp) and a damper (kd) correct the errors.
    // Near the reference this is the Cartesian PD law with the same gains, since delta p = J delta q.


    return desired.accelerations + gains.kp * ( desired.positions - measured.positions )
                                 + gains.kd * ( desired.velocities - measured.velocities );
}
```

`CustomSwingLegController::computeJointAcceleration` is a separate implementation with, for now, the same body; `buildSwingLegController( "custom", gains )` selects it.

## 5. Verification

- **Swing curve** ([TestSwingTrajectory.cpp](../test/swing_leg_controller/TestSwingTrajectory.cpp)). At $s = 1/2$ with $\mathbf p_{\mathrm{lo}} = \mathbf 0$, $\mathbf p_{\mathrm{td}} = (0.3, 0, 0.1)$ m and $h = 0.15$ m: $b = 1/2$, $\beta = 1$, so $x = 0.15$ m and $z = 0.05 + 0.15$ m. The ends equal $\mathbf p_{\mathrm{lo}}$ and $\mathbf p_{\mathrm{td}}$, and both overloads agree.
- **Swing timing.** Lift-off at 1.0 s, touchdown at 1.3 s, $\alpha = 0.85$: $T_{\mathrm{sw}} = 0.255$ s. With no touchdown, $T_{\mathrm{sw}} = 0.005$ s. $t_{\mathrm{sw}}$ is 0.1 s at 1.1 s and holds at 0.255 s at 1.4 s.
- **Analytic leg kinematics** ([TestLegKinematics.cpp](../test/swing_leg_controller/TestLegKinematics.cpp)), on the Go2 FL leg ($\mathbf p_{\mathrm{hip}} = (0.1934, 0.0465, 0)$ m, $\mathbf p_{\mathrm{thigh}} = (0, 0.0955, 0)$ m, $L_1 = L_2 = 0.213$ m):
  - At $\mathbf q = \mathbf 0$ the foot is at $(0.1934, 0.142, -0.426)$ m.
  - At $q_2 = \pi/2$ the foot is at $(-0.2326, 0.142, 0)$ m; both to $10^{-12}$ m.
  - The Jacobian matches central differences to $10^{-6}$, and $\dot{\mathbf J}\dot{\mathbf q}$ matches the central difference of the Jacobian along $\dot{\mathbf q}$.
  - The inverse kinematics round trip is within $10^{-6}$ m, and `buildJointReference` recovers known $\mathbf q$ and $\dot{\mathbf q}$.
- **Swing control law.** With $\mathbf q^{\mathrm{ref}} = (0.1, 0.2, 0.3)$, $\ddot{\mathbf q}^{\mathrm{ref}} = (1, 1, 1)$, $\dot{\mathbf q} = (0.1, 0, 0)$, $k_p = 100$ and $k_d = 10$: $\ddot{\mathbf q}^{\mathrm{cmd}} = (10, 21, 31)$ rad/s².
- **Pinocchio kinematics** ([TestRobotKinematics.cpp](../test/swing_leg_controller/TestRobotKinematics.cpp)): `RobotKinematics::computeFootPosition` on the Go2 URDF matches the analytic model to $10^{-6}$ m for all four legs, and the inverse kinematics reaches nearby targets.
- **Apex height** ([TestFootholdSelector.cpp](../test/foothold_planner/TestFootholdSelector.cpp)): flat ground and empty maps give the minimum, a bump midway raises the swing to clear it, and a tall obstacle clamps to the maximum.

All seven gtest suites pass. The node loaded the URDF in a component container and waited for its inputs; no closed-loop walking test was run for this refactor.

## 6. Rationale and Limitations

- **Planted position as the next lift-off.** Starting each swing where the previous one ended keeps the reference continuous at lift-off; the measured foot is used only before the first touchdown. A foot that slipped during stance is not noticed.
- **Holding the foothold after $\alpha$.** The foot reaches its target before the scheduled touchdown, so a late touchdown finds the foot already at the foothold, not still descending.
- **Inverse kinematics seeded with the measured angles.** This keeps each solution on the measured knee branch, and from there two or three Newton steps converge. The joint-limit clamp keeps an unreachable target from producing an impossible angle; the warning reports it.
- **Explicit inverse.** The damped step uses `( J J^T + lambda^2 I ).inverse()`, the direct statement of the formula, with the robust form `ldlt().solve( e )` noted in the pseudocode. The matrix is symmetric positive definite and 3 × 3, so the two agree to rounding. This refactor changed the step from the `ldlt` solve to the inverse, and the IK tests still pass at their tolerances.
- **Open loop in contact.** The schedule, not the measured contact, decides touchdown. The fixed `swing.height` does not use the terrain-aware apex height, although `computeSwingApexHeight` exists and is tested; wiring it in requires lift-off and touchdown heights from the map.
- **Joint references only.** The foot velocity and acceleration, and `buildJointReference`'s joint velocities and accelerations, are not published. The WBC's swing task is designed around its own Cartesian PD law (proposed; see `computeSwingFootAccelerationCommand` in the WBC headers).

## References

- C. Gehring et al., "Practice Makes Perfect: An Optimization-Based Approach to Controlling Agile Motions for a Quadruped Robot," IEEE RAM, 2016: swing trajectories as blended curves.
- S. R. Buss, "Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods," 2004: the damped least squares step.
- K. M. Lynch, F. C. Park, *Modern Robotics*, Cambridge University Press, 2017, chapters 5 and 6: Jacobian columns of revolute joints and Newton inverse kinematics.
- J. Carpentier et al., Pinocchio ([stack-of-tasks/pinocchio](https://github.com/stack-of-tasks/pinocchio)): the URDF model, frame placements and Jacobians.
- OCS2 legged robot example, `task.info` ([leggedrobotics/ocs2](https://github.com/leggedrobotics/ocs2)): `swingHeight` 0.08 m and `swingTimeFraction` 0.85.
- [Data dictionary: Swing Trajectory Planner](../../docs/diagrams/components/DATA_DICTIONARY.md#locomotion-reference-swing-trajectory-planner).
