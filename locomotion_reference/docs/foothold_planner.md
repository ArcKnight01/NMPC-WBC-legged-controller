# Foothold Planner

Companion document for the `foothold_planner` node: the Raibert nominal footholds, the terrain-aware foothold selection, the terrain map it queries, and the heading frame it plans in. It follows the [companion documentation format](../../docs/coding-standards/companion-doc-format.md).

## 1. Purpose and Scope

For every leg, the foothold planner chooses where the foot will touch down at its next touchdown, in the odom frame. It first computes a nominal foothold from the commanded and measured base velocity (Raibert's heuristic), then moves it to the cheapest nearby cell of the elevation map and gives it the terrain height there.

**Implemented:**

- Raibert nominal footholds in the level heading frame, with a low-pass filtered velocity in the feedback term.
- Candidate search over map cells within a radius, scored by distance, stickiness, step-edge spread, traversability and variance.
- Flat-ground fallback when the map is empty, unmapped or stale.
- Stickiness during swing, so a foothold chosen at lift-off does not jump while the foot is in the air.
- The terrain surface normal at each chosen foothold (central differences of the elevation), published with the position and a map-or-fallback validity flag as `FootholdPlan`.

**Not implemented (proposed in the diagrams):**

- Prediction of the body pose and hip positions at the touchdown time: the current pose is used.
- Reachability and steppability masks, and contact frames ("Future Contact Geometry"); only the terrain normal at the touchdown point is computed.
- A per-foot plan validity from feasibility tests: the published `is_valid` only says whether the map answered.

## 2. Diagram and Contracts

![Locomotion Reference: Foothold Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Foothold_Planner/locomotion_reference_foothold_planner.svg)

![Foothold Planner: Terrain-Aware Selection](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Foothold_Planner/subcomponents/Terrain_Aware_Selection/locomotion_reference_foothold_planner_terrain_aware_selection.svg)

The diagrams' blocks map onto the implementation as follows:

- **Command Rotation** (`rot`) and **Body Pose Prediction** (`bp`): replaced by the heading frame. The commanded twist stays in the body frame and the footholds are computed in the level frame that shares the body's yaw ([`computeHeadingOrientation`](#43-locomotion_referencecomputeheadingorientation)); no prediction to $t_{\mathrm{td}}$.
- **Hip Prediction** (`hp`): the hip offsets are constants, `geometry.nominal_foot_offsets` (the hip plus the thigh offset in $y$, 2D).
- **Raibert Nominal Foot Placement** (`rai`): [`RaibertHeuristics::computeNominalFootholds`](#44-locomotion_referenceraibertheuristicscomputenominalfootholds), with the filter [`computeFilteredBaseVelocity`](#42-locomotion_referencecomputefilteredbasevelocity).
- **Candidate Generation** (`cand`), **Candidate Cost** (`cost`), **Selection** (`arg`), **Contact Lift** (`lift`): [`FootholdSelector::solveFoothold`](#49-locomotion_referencefootholdselectorsolvefoothold).
- **Feasibility Tests** (`feas`): only "Observed" is implemented. A candidate whose elevation is unknown is skipped; reachability and steppability are not tested.

Discrepancy: the diagram's terrain query offers height, normal, plane residual and validity; the implementation reads height, height spread, variance and traversability for the selection, and the normal only at the chosen point; there is no plane residual.

**Inputs** (all converted in the subscription callbacks by [MessageConversions](../include/locomotion_reference/nodes/MessageConversions.hpp), then stored; the timer does the planning)

- `gait_scheduler/gait_schedule` (`GaitSchedule`): the contact schedule; see [gait_scheduler.md](gait_scheduler.md).
- `state_estimation/odom` (`nav_msgs/Odometry`): the base state $\mathbf p_b$ (m), $\mathbf q_b$, odom frame; twist in the base frame, rotated into the odom frame by `convertOdometryMessageToBaseState`, so $\mathbf v_b$ (m/s) is in the odom frame.
- `cmd_vel` (`geometry_msgs/Twist`): the commanded twist, body frame; only $\mathbf v_{\mathrm{cmd}}$ (m/s) is used.
- `elevation_mapping_node/elevation_map_raw` (`grid_map_msgs/GridMap`): layers `elevation` (m, odom $z$), `variance` (m²) and `traversability` ([0, 1]); converted to a [`TerrainMap`](../include/locomotion_reference/foothold_planner/TerrainMap.hpp) by `convertGridMapToTerrainMap`.
- Parameters: [footholds.yaml](../config/footholds.yaml) and [geometry.yaml](../config/geometry.yaml).

**Output**

- `~/footholds` (`/foothold_planner/footholds`, `std_msgs/Float64MultiArray`), reliable, depth 1, at `planning_period` (100 Hz): $[\,\mathbf p_{\mathrm{td,FL}}, \mathbf p_{\mathrm{td,FR}}, \mathbf p_{\mathrm{td,RL}}, \mathbf p_{\mathrm{td,RR}}\,]$, $x\,y\,z$ each, odom frame, m. This is `ptd` in the [data dictionary](../../docs/diagrams/components/DATA_DICTIONARY.md#locomotion-reference-foothold-planner). Nothing is published while the schedule or the odometry is older than `input_timeout`.
- `~/foothold_plan` (`/foothold_planner/foothold_plan`, [`traversability_aware_legged_interfaces/FootholdPlan`](../../interfaces/traversability_aware_legged_interfaces/msg/FootholdPlan.msg)), reliable, depth 1, published right after `~/footholds` on every tick: per leg (FL FR RL RR) the same $\mathbf p_{\mathrm{td},i}$, the unit terrain normal $\boldsymbol\nu_{\mathrm{td},i}$ there and `is_valid` (`isFromMap`), odom frame; `header.stamp` is the planning time and `header.frame_id` the odometry's frame (`odom` when it names none). This is `fplan` in the data dictionary, without the contact frame $R_{WC}$.

**Frames.** World means the odom frame of the odometry topic. The terrain map must be in the same frame. The node warns once when the frame names differ, but it cannot detect two sources that use the same name.

## 3. Equations

### 3.1 Velocity filter and heading frame

**Horizontal base velocity**

$$
\mathbf v_h = \begin{bmatrix} v_{b,x} & v_{b,y} & 0 \end{bmatrix}^\top
$$

**Filtered base velocity** (one step of a first-order low-pass filter)

$$
\mathbf v_f^{+} = \mathbf v_f + \min\!\left(\frac{\Delta t}{\tau_v}, 1\right)\left(\mathbf v_h - \mathbf v_f\right)
$$

$\Delta t$ is `planning_period`, $\tau_v$ is `raibert.velocity_filter_time`; $\mathbf v_f$ starts at zero and is the node's state.

**Yaw of the base**

$$
\psi = \operatorname{atan2}\!\left(R_{10}, R_{00}\right)
$$

Here $\mathbf R = \mathbf R(\mathbf q_b)$ is the base rotation matrix; $\psi$ is the heading of the body $x$ axis in the world $xy$ plane.

**Heading orientation**

$$
\mathbf R_\psi = \mathbf R_z(\psi)
$$

**Heading base state.** The Raibert heuristic receives $(\mathbf p_b, \mathbf R_\psi, \mathbf v_f)$ in place of the measured state, so a roll or pitch of the body does not tilt the footholds.

### 3.2 Raibert nominal footholds

**Pendulum gain**

$$
k = \sqrt{\frac{h}{g}}
$$

$h$ is `raibert.nominal_height` (0.35 m) and $g = 9.81$ m/s² (`GRAVITY`). The nominal height is used, not the measured one, so the gain stays steady.

**Base velocity in the heading frame**

$$
\mathbf v^{H} = \mathbf R_\psi^{\top}\,\mathbf v_f
$$

**Nominal foothold, horizontal part**

$$
\mathbf p^{H}_{i,xy} = \mathbf r_{i} + \frac{T_{\mathrm{st}}}{2}\,\mathbf v_{\mathrm{cmd},xy} + k\left(\mathbf v^{H} - \mathbf v_{\mathrm{cmd}}\right)_{xy}
$$

$\mathbf r_i$ is the nominal foot offset of leg $i$ in the body frame, and $T_{\mathrm{st}}$ is the stance duration from the schedule ([gait_scheduler.md](gait_scheduler.md#3-equations)). The feedforward term uses the commanded velocity; the measured velocity enters only the feedback term, which corrects velocity errors. See the rationale in section 6.

**Nominal foothold, height**

$$
p^{H}_{i,z} = -h
$$

**Nominal foothold in the world**

$$
\mathbf p_{\mathrm{nom},i} = \mathbf p_b + \mathbf R_\psi\,\mathbf p^{H}_{i}
$$

Only its $xy$ part is used from here on. Its $z$ is overwritten by the terrain height or the fallback height.

### 3.3 Terrain map queries

A `TerrainMap` has origin $\mathbf o$ (the centre of cell $(0, 0)$), resolution $\delta$, and $N_r \times N_c$ cells. Row $i$ grows with $+x$ and column $j$ with $+y$, so the centre of cell $(i, j)$ is

**Cell centre**

$$
\mathbf c_{ij} = \mathbf o + \delta \begin{bmatrix} i \\ j \end{bmatrix}
$$

**Continuous cell coordinates** of a position $\mathbf p = (x, y)$

$$
\begin{bmatrix} u \\ v \end{bmatrix} = \frac{\mathbf p - \mathbf o}{\delta}
$$

**Inside the map**

$$
-\tfrac12 \le u \le N_r - \tfrac12 \;\wedge\; -\tfrac12 \le v \le N_c - \tfrac12
$$

**Clamped coordinates** (the half cell beyond the outermost centres takes the edge value)

$$
\bar u = \operatorname{clamp}(u,\, 0,\, N_r - 1)
$$

The same holds for $\bar v$ with $N_c$.

**Lower corner of the interpolation block**

$$
i_0 = \min\!\left(\lfloor \bar u \rfloor,\ \max(N_r - 2, 0)\right)
$$

**Upper corner**

$$
i_1 = \min(i_0 + 1,\ N_r - 1)
$$

$j_0$ and $j_1$ are defined in the same way from $\bar v$.

**Fractions inside the block**

$$
f_u = \bar u - i_0
$$

$f_v = \bar v - j_0$ in the same way.

**Bilinear elevation** (when all four heights are finite)

$$
z(\mathbf p) = (1 - f_u)(1 - f_v)\,z_{i_0 j_0} + f_u (1 - f_v)\,z_{i_1 j_0} + (1 - f_u) f_v\,z_{i_0 j_1} + f_u f_v\,z_{i_1 j_1}
$$

**Nearest valid cell** (when some of the four are unknown)

$$
(i^*, j^*) = \operatorname*{arg\,min}_{(i,j) \in \mathcal N(\mathbf p),\ z_{ij} \text{ finite}} \big\|\mathbf c_{ij} - \mathbf p\big\|^2
$$

**Fallback elevation**

$$
z(\mathbf p) = z_{i^* j^*}
$$

$\mathcal N(\mathbf p)$ is the containing cell $(\operatorname{round}(u), \operatorname{round}(v))$ and its eight neighbours, clipped to the map. The elevation is unknown when $\mathbf p$ is outside the map or $\mathcal N(\mathbf p)$ has no finite height.

**Containing-cell layers.** `getVariance` and `getTraversability` return $\sigma^2_{ij}$ and $\tau_{ij}$ of the containing cell, or nothing when the position is outside the map, the value is NaN, or the layer is missing.

**Surface normal** (`computeSurfaceNormal`), from central differences of the elevation one cell to either side

$$
\frac{\partial z}{\partial x} \approx \frac{z(\mathbf p + \delta\,\mathbf e_x) - z(\mathbf p - \delta\,\mathbf e_x)}{2\delta}
$$

$$
\boldsymbol\nu(\mathbf p) = \frac{\left(-\partial z / \partial x,\ -\partial z / \partial y,\ 1\right)}{\left\|\left(-\partial z / \partial x,\ -\partial z / \partial y,\ 1\right)\right\|}
$$

$\partial z / \partial y$ is the same along $\mathbf e_y$. When one of the two samples is unknown, the one-sided difference to $z(\mathbf p)$ over $\delta$ is used; the normal is unknown when no slope can be formed along $x$ or $y$. The bilinear elevation reproduces a plane exactly, so on $z = a x + b y$ the normal is $(-a, -b, 1) / \sqrt{a^2 + b^2 + 1}$.

**Height spread** within radius $r$

$$
\Delta h(\mathbf p, r) = \max_{(i,j) \in \mathcal S} z_{ij} - \min_{(i,j) \in \mathcal S} z_{ij}
$$

$\mathcal S$ holds the cells with a finite height whose centre lies within $r + 10^{-9}$ m of $\mathbf p$, plus the containing cell even when $r < \delta / 2$. The spread is large near a step edge and zero on a plane only if the plane is level.

### 3.4 Terrain-aware selection

**Candidate set** of leg $i$

$$
\mathcal C_i = \{\mathbf p_{\mathrm{nom},i,xy}\} \cup \big\{\, \mathbf c_{jk} : \|\mathbf c_{jk} - \mathbf p_{\mathrm{nom},i,xy}\| \le r_s \,\big\}
$$

$r_s$ is `selector.search_radius`. The nominal point comes first, so it wins ties.

**Candidate cost**

$$
J(\mathbf p) = w_d \|\mathbf p - \mathbf p_{\mathrm{nom}}\|^2 + w_s \|\mathbf p - \mathbf p_{\mathrm{prev}}\|^2 + w_e \max\!\big(0,\ \Delta h(\mathbf p, r_e) - \eta\big) + w_t\big(1 - \tau(\mathbf p)\big) + w_v\,\sigma^2(\mathbf p)
$$

Each term after the first is present only when its input exists: $\mathbf p_{\mathrm{prev}}$ during swing, and the spread, traversability and variance when the map provides them. The weights are `selector.*`: $w_d$ `distance_weight`, $w_s$ `stickiness_weight`, $w_e$ `edge_weight`, $r_e$ `edge_radius`, $\eta$ `edge_spread_threshold`, $w_t$ `traversability_weight`, $w_v$ `variance_weight`.

**Selected foothold**

$$
\mathbf p^* = \operatorname*{arg\,min}_{\mathbf p \in \mathcal C_i,\ z(\mathbf p) \text{ known}} J(\mathbf p)
$$

The first minimum in the order of $\mathcal C_i$ wins.

**Fallback height**

$$
z_{\mathrm{fb}} = p_{b,z} - h
$$

**Touchdown position**

$$
\mathbf p_{\mathrm{td},i} =
\begin{cases}
\big(\mathbf p^*,\ z(\mathbf p^*) + z_{\mathrm{off}}\big) & \text{some candidate has a known elevation} \\
\big(\mathbf p_{\mathrm{nom},i,xy},\ z_{\mathrm{fb}} + z_{\mathrm{off}}\big) & \text{otherwise}
\end{cases}
$$

$z_{\mathrm{off}}$ is `selector.foot_height_offset`, 0.02 m: the Go2 foot frame is the centre of its 0.02 m collision sphere, measured 0.020 m above the surface in Gazebo ([foothold_height_test.md](foothold_height_test.md)). `isFromMap` records which case applied, and `cost` is $J(\mathbf p^*)$, or 0 in the fallback.

**Touchdown normal**

$$
\boldsymbol\nu_{\mathrm{td},i} =
\begin{cases}
\boldsymbol\nu(\mathbf p^*) & \text{some candidate has a known elevation and } \boldsymbol\nu(\mathbf p^*) \text{ is known} \\
\mathbf e_z & \text{otherwise}
\end{cases}
$$

**Stickiness state** (evaluated after the selection of each tick)

$$
\mathbf p_{\mathrm{prev},i}^{+} =
\begin{cases}
\text{none} & s_i\big(c(t)\big) = 1 \text{ (stance)} \\
\mathbf p_{\mathrm{td},i,xy} & \text{otherwise (swing)}
\end{cases}
$$

The reset happens before the selection in a stance tick, so a stance leg is scored without stickiness.

### 3.5 Symbol-to-source correspondence

- $\mathbf p_b$, $\mathbf q_b$, $\mathbf v_b$: `baseState.p`, `baseState.q`, `baseState.v`; $\mathbf v_f$: `filteredBaseVelocity`; $\Delta t$: `planningPeriod`; $\tau_v$: `velocityFilterTime`.
- $\psi$: `yaw`; $\mathbf R_\psi$: `headingBaseState.q`; $\mathbf v_{\mathrm{cmd}}$: `targetTwist.v` / `v_cmd`; $\mathbf v^H$: `v`; $k$: `gain`; $T_{\mathrm{st}}$: `T` / `stanceDuration`; $\mathbf r_i$: `parameters.hipOffsets[ i ]`; $h$: `nominalHeight`.
- $\mathbf p^H_i$: `footholdsInHeading[ leg ]`; $\mathbf p_{\mathrm{nom},i}$: `nominal`.
- $\mathbf o$, $\delta$, $N_r$, $N_c$: `origin`, `resolution`, `getRows()`, `getColumns()`; $u$, $v$: `rowCoordinate`, `colCoordinate`; $\bar u$: `clampedRow`; $i_0$, $i_1$: `lowerRow`, `upperRow`; $f_u$: `rowFraction`.
- $\mathcal C_i$: the nominal point plus the cells visited by the `rowMinimum` to `rowMaximum` loop; $J$: `computeCandidateCost`; $\mathbf p^*$: `bestPosition`; $\mathbf p_{\mathrm{prev}}$: `previousSelection` / `previousSelections[ leg ]`; $z_{\mathrm{fb}}$: `fallbackHeight`; $\mathbf p_{\mathrm{td},i}$: `latestFootholds[ leg ].position`; $\boldsymbol\nu_{\mathrm{td},i}$: `latestFootholds[ leg ].normal`.

## 4. Pseudocode and Implementation

### Mathematical Pseudocode

One planning tick, for valid, fresh inputs:

```text
v_h   = ( v_b.x, v_b.y, 0 )
v_f   = v_f + min( dt / tau_v, 1 ) * ( v_h - v_f )

psi   = atan2( R_10, R_00 )
R_psi = Rz( psi )

k     = sqrt( h / g )
v_H   = R_psi^T * v_f
for each leg i
    p_H_i.xy = r_i + ( T_st / 2 ) * v_cmd.xy + k * ( v_H - v_cmd ).xy
    p_H_i.z  = -h
    p_nom_i  = p_b + R_psi * p_H_i

    for each candidate p in { p_nom_i.xy } + { cell centres within r_s of p_nom_i.xy } with known z( p )
        J( p ) = w_d * |p - p_nom|^2 + w_s * |p - p_prev|^2 + w_e * max( 0, spread( p, r_e ) - eta )
               + w_t * ( 1 - traversability( p ) ) + w_v * variance( p )
    p_star  = argmin J( p ), first minimum wins
    p_td_i  = ( p_star, z( p_star ) + z_off )   if a candidate had a known z
            = ( p_nom_i.xy, p_b.z - h )          otherwise
    nu_td_i = normalize( -dz/dx, -dz/dy, 1 ) at p_star, central differences one cell apart
            = ( 0, 0, 1 )                        when unknown or in the fallback
```

### Algorithmic Pseudocode

```text
latestGaitSchedule, latestOdometry, latestCmdVel    // converted inputs, none until the first message
terrain                                              // latest TerrainMap; empty until the first map
previousSelections                                   // per leg: the selection of the previous swing tick, or none
filteredBaseVelocity                                 // v_f, odom frame

// every tick of planningTimer (FootholdPlanner::planningTimerCallback)
if no gait schedule, no odometry, or the schedule has no contacts
    log "waiting" and return
if the schedule or the odometry is older than input_timeout
    log "input lost" and return                     // downstream stops too once the footholds go stale

currentTerrain = terrain if it is at most terrain_timeout old, else the empty map
filteredBaseVelocity = computeFilteredBaseVelocity( filteredBaseVelocity, v_b, planning_period, tau_v )
targetTwist = latestCmdVel if it is at most cmd_vel_timeout old, else zero

headingBaseState = ( p_b, computeHeadingOrientation( q_b ), filteredBaseVelocity )
footholdsInHeading = computeNominalFootholds( targetTwist, headingBaseState, computeStanceDuration( schedule ) )

contacts = computeContactsAt( schedule, now )
fallbackHeight = p_b.z - h
foreach leg
    if leg is in stance in contacts
        set previousSelections[ leg ] to none
    nominal = computeWorldPosition( p_b, R_psi, footholdsInHeading[ leg ] )
    latestFootholds[ leg ] = solveFoothold( nominal.xy, currentTerrain, previousSelections[ leg ], fallbackHeight )
    if leg is in swing
        set previousSelections[ leg ] to latestFootholds[ leg ].xy

publish convertFootholdsToFootholdsMessage( latestFootholds )
publish convertFootholdsToFootholdPlanMessage( latestFootholds, now, odometry frame or "odom" )
```

### 4.1 locomotion_reference::FootholdPlanner::planningTimerCallback

The ROS layer. It checks the inputs, then calls the building blocks below in the order of the equations.

**Files:** [FootholdPlanner.hpp](../include/locomotion_reference/nodes/FootholdPlanner.hpp), [FootholdPlanner.cpp](../src/nodes/FootholdPlanner.cpp)

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::planningTimerCallback -->

```cpp
void FootholdPlanner::planningTimerCallback()
{


    // pseudo-code:
    // wait for the schedule and the odometry; stop when either is older than input_timeout
    // terrain       = the map, or no map when it is older than terrain_timeout
    // v_f           = computeFilteredBaseVelocity( v_f, v, dt, tau )
    // v_cmd         = the commanded twist, or zero when older than cmd_vel_timeout
    // heading state = ( p, computeHeadingOrientation( q ), v_f )
    // nominal_i     = computeWorldPosition( p, q_psi, computeNominalFootholds( v_cmd, heading state, T_stance )_i )
    // foothold_i    = solveFoothold( nominal_i.xy, terrain, previous_i, p_z - h )
    // previous_i    = none while leg i is in stance, else foothold_i.xy
    // publish the four footholds, then the foothold plan ( positions, normals, validity ) stamped now in the odometry frame


    // Wait until the gait schedule and the base state have arrived (no /cmd_vel yet means stand still)
    if ( !latestGaitSchedule || !latestOdometry || latestGaitSchedule->contacts.empty() )
    {
        RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 2000, "Waiting for %s%s",
                              latestGaitSchedule ? "" : "the gait schedule ", latestOdometry ? "" : "the odometry" );
        return;
    }


    // Stop publishing when the schedule or the odometry is lost: footholds from a frozen base pose are wrong, and
    // downstream nodes stop too once the footholds go stale
    const double gaitScheduleAge = computeAge( gaitScheduleTime );
    const double odometryAge     = computeAge( odometryTime );
    if ( gaitScheduleAge > inputTimeout || odometryAge > inputTimeout )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing footholds: gait schedule %.3f s old, "
                              "odometry %.3f s old (input_timeout %.3f s)", gaitScheduleAge, odometryAge, inputTimeout );
        return;
    }


    // A stale map is treated as no map (flat ground at the fallback height)
    const bool         isTerrainFresh = computeAge( terrainTime ) <= terrainTimeout;
    const TerrainMap & currentTerrain = isTerrainFresh ? *terrain : *emptyTerrain;


    // Base state, odom frame (the odometry callback already rotated the twist into the odom frame)
    const BaseState baseState = *latestOdometry;


    // Low-pass the horizontal base velocity (Raibert feedback term): v_f += min( dt / tau, 1 ) ( v_h - v_f )
    filteredBaseVelocity = computeFilteredBaseVelocity( filteredBaseVelocity, baseState.v, planningPeriod, velocityFilterTime );


    // Commanded twist, body frame; a stale command means stand still
    Twist targetTwist;
    if ( latestCmdVel && computeAge( cmdVelTime ) <= cmdVelTimeout )
    {
        targetTwist = *latestCmdVel;
    }


    // 1. Nominal footholds (Raibert), in the level heading frame: a roll or pitch would tilt body-frame footholds
    //    sideways and into the ground. The commanded twist is in the body frame, which matches the heading frame on
    //    level ground.
    BaseState headingBaseState;
    headingBaseState.p = baseState.p;
    headingBaseState.q = computeHeadingOrientation( baseState.q );
    headingBaseState.v = filteredBaseVelocity;

    const std::array<Eigen::Vector3d, NUM_LEGS> footholdsInHeading = raibertHeuristics->computeNominalFootholds(
        targetTwist, headingBaseState, computeStanceDuration( *latestGaitSchedule ) );


    // 2. Move each nominal foothold onto the terrain. Stickiness only applies during swing, so a foothold chosen at
    //    lift-off does not jump around while the foot is in the air.
    // contacts at the current time (the same lookup as swing_leg_controller, so both agree on which legs swing)
    const uint8_t currentContacts = computeContactsAt( *latestGaitSchedule, now().seconds() );
    const double  fallbackHeight  = baseState.p.z() - nominalHeight;     // flat ground below the base when the map has no data

    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        const bool isInStance = isLegInStance( currentContacts, leg );
        if ( isInStance )
        {
            previousSelections[ leg ].reset();
        }

        const Eigen::Vector3d nominal = computeWorldPosition( headingBaseState.p, headingBaseState.q, footholdsInHeading[ leg ] );
        latestFootholds[ leg ]        = footholdSelector->solveFoothold( nominal.head<2>(), currentTerrain, previousSelections[ leg ], fallbackHeight );

        if ( !isInStance )
        {
            previousSelections[ leg ] = latestFootholds[ leg ].position.head<2>();
        }
    }

    RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 1000, "FL foothold ( %.3f, %.3f, %.3f )%s",
                          latestFootholds[ 0 ].position.x(), latestFootholds[ 0 ].position.y(), latestFootholds[ 0 ].position.z(),
                          latestFootholds[ 0 ].isFromMap ? "" : " (no terrain data)" );


    // 3. Publish: a 4 x 3 table, row = leg (FL FR RL RR), column = x y z, flattened row by row
    footholdsPublisher->publish( convertFootholdsToFootholdsMessage( latestFootholds ) );


    // 4. Publish the foothold plan: position, terrain normal and validity per leg, stamped now, in the odometry's frame
    const std::string footholdFrameId = odometryFrameId.empty() ? std::string( FALLBACK_FRAME_ID ) : odometryFrameId;
    footholdPlanPublisher->publish( convertFootholdsToFootholdPlanMessage( latestFootholds, now(), footholdFrameId ) );
}
```

### 4.2 locomotion_reference::computeFilteredBaseVelocity

**Files:** [RaibertHeuristics.hpp](../include/locomotion_reference/foothold_planner/RaibertHeuristics.hpp), [RaibertHeuristics.cpp](../src/foothold_planner/RaibertHeuristics.cpp)

<!-- CODE src/foothold_planner/RaibertHeuristics.cpp computeFilteredBaseVelocity -->

```cpp
Eigen::Vector3d computeFilteredBaseVelocity( const Eigen::Vector3d & filteredVelocity,
                                             const Eigen::Vector3d & baseVelocity,
                                             double                  period,
                                             double                  timeConstant )
{


    // pseudo-code:
    // v_h  = ( v_x, v_y, 0 )                                horizontal base velocity
    // v_f+ = v_f + min( dt / tau, 1 ) ( v_h - v_f )         first-order low-pass; the gain never overshoots past 1


    const Eigen::Vector3d horizontalVelocity( baseVelocity.x(), baseVelocity.y(), 0.0 );


    return filteredVelocity + std::min( period / timeConstant, 1.0 ) * ( horizontalVelocity - filteredVelocity );
}
```

### 4.3 locomotion_reference::computeHeadingOrientation

**Files:** [FrameTransforms.hpp](../include/locomotion_reference/FrameTransforms.hpp), [FrameTransforms.cpp](../src/FrameTransforms.cpp)

<!-- CODE src/FrameTransforms.cpp computeHeadingOrientation -->

```cpp
Eigen::Quaterniond computeHeadingOrientation( const Eigen::Quaterniond & orientation )
{


    // pseudo-code:
    // R     = rotation matrix of the orientation
    // psi   = atan2( R_10, R_00 )                      yaw: the heading of the body x axis in the world xy plane
    // q_psi = rotation about z by psi


    const Eigen::Matrix3d R   = orientation.toRotationMatrix();
    const double          yaw = std::atan2( R( 1, 0 ), R( 0, 0 ) );


    return Eigen::Quaterniond( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) );
}
```

### 4.4 locomotion_reference::RaibertHeuristics::computeNominalFootholds

**Files:** [RaibertHeuristics.hpp](../include/locomotion_reference/foothold_planner/RaibertHeuristics.hpp), [RaibertHeuristics.cpp](../src/foothold_planner/RaibertHeuristics.cpp)

<!-- CODE src/foothold_planner/RaibertHeuristics.cpp RaibertHeuristics::computeNominalFootholds -->

```cpp
std::array<Eigen::Vector3d, NUM_LEGS> RaibertHeuristics::computeNominalFootholds( const Twist &     targetTwist,
                                                                                  const BaseState & state,
                                                                                  double            stanceDuration ) const
{


    // pseudo-code:
    // k    = sqrt( h / g )                                  pendulum gain, s
    // v    = inverse( q ) v_world                           base velocity in the body frame
    // xy_i = hip_i + ( T / 2 ) v_cmd.xy + k ( v - v_cmd ).xy
    // p_i  = ( xy_i, -h )


    // Generate an empty array to store all of the vectors
    std::array<Eigen::Vector3d, NUM_LEGS> footholds;

    // Calculate the gain (k) of how tall the pendulum is (s)
    // Uses the nominal height instead of the measured height so the gain stays steady
    const double gain = std::sqrt( parameters.nominalHeight / GRAVITY );

    // Convert robot velocity into body frame (state.v is in world frame)
    const Eigen::Vector3d v = state.q.inverse() * state.v;

    // Get the command velocity (already in body frame)
    const Eigen::Vector3d v_cmd = targetTwist.v;

    // Get the stance duration
    const double T = stanceDuration;


    // Go through each foothold and figure out where it should be
    for ( int i = 0; i < NUM_LEGS; ++i )
    {
        // Only x and y come from the Raibert formula
        // The (T / 2) term uses the commanded velocity, not the measured one: in a static walk the body sways sideways
        // at up to about 0.25 m/s to stay over the feet on the ground, and with a long stance (0.9 s) the measured
        // velocity moved the footholds 6 to 16 cm towards the centre line, so the support shrank and the robot fell.
        // The measured velocity stays in the feedback term, gain * ( v - v_cmd ), which corrects velocity errors.
        const Eigen::Vector2d xy = parameters.hipOffsets[ i ] + ( T / 2 ) * v_cmd.head<2>() + gain * ( v - v_cmd ).head<2>();    // was (T / 2) * v.head<2>()

        // In body frame, flat ground is nominalHeight below the body center
        footholds[ i ] = Eigen::Vector3d( xy.x(), xy.y(), -parameters.nominalHeight );
    }


    return footholds;
}
```

### 4.5 locomotion_reference::computeWorldPosition

Also used by the swing leg controller for the first lift-off position; its inverse, `computeFramePosition`, is in [swing_leg_controller.md](swing_leg_controller.md#47-locomotion_referencecomputeframeposition).

**Files:** [FrameTransforms.hpp](../include/locomotion_reference/FrameTransforms.hpp), [FrameTransforms.cpp](../src/FrameTransforms.cpp)

<!-- CODE src/FrameTransforms.cpp computeWorldPosition -->

```cpp
Eigen::Vector3d computeWorldPosition( const Eigen::Vector3d &    framePosition,
                                      const Eigen::Quaterniond & frameOrientation,
                                      const Eigen::Vector3d &    positionInFrame )
{


    // pseudo-code:
    // p_world = p_frame + R_frame p_in_frame


    return framePosition + frameOrientation * positionInFrame;
}
```

### 4.6 locomotion_reference::TerrainMap::isInside

**Files:** [TerrainMap.hpp](../include/locomotion_reference/foothold_planner/TerrainMap.hpp), [TerrainMap.cpp](../src/foothold_planner/TerrainMap.cpp)

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::isInside -->

```cpp
bool TerrainMap::isInside( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // ( u, v ) = ( position - origin ) / resolution                 continuous cell index, cell centres at integers
    // inside   = -1/2 <= u <= rows - 1/2  and  -1/2 <= v <= cols - 1/2


    if ( isEmpty() )
    {
        return false;
    }


    const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
    const double colCoordinate = ( position.y() - origin.y() ) / resolution;


    return rowCoordinate >= -0.5 && rowCoordinate <= getRows() - 0.5
        && colCoordinate >= -0.5 && colCoordinate <= getColumns() - 0.5;
}
```

### 4.7 locomotion_reference::TerrainMap::computeElevation

**Files:** [TerrainMap.hpp](../include/locomotion_reference/foothold_planner/TerrainMap.hpp), [TerrainMap.cpp](../src/foothold_planner/TerrainMap.cpp)

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeElevation -->

```cpp
std::optional<double> TerrainMap::computeElevation( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // ( u, v )   = ( position - origin ) / resolution, clamped to the outermost cell centres
    // ( i, j )   = lower corner of the 2 x 2 block of cell centres around ( u, v ), ( fu, fv ) = fractions inside it
    // if all four heights are valid:
    //     z = ( 1 - fu )( 1 - fv ) z_ij + fu ( 1 - fv ) z_i+1,j + ( 1 - fu ) fv z_i,j+1 + fu fv z_i+1,j+1
    // else:
    //     z = height of the nearest valid cell among the containing cell and its 8 neighbours


    if ( !isInside( position ) )
    {
        return std::nullopt;
    }


    const int    rows          = getRows();
    const int    cols          = getColumns();
    const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
    const double colCoordinate = ( position.y() - origin.y() ) / resolution;


    // bilinear interpolation; positions in the half cell beyond the outermost centres take the edge value
    const double clampedRow    = std::clamp( rowCoordinate, 0.0, static_cast<double>( rows - 1 ) );
    const double clampedCol    = std::clamp( colCoordinate, 0.0, static_cast<double>( cols - 1 ) );
    const int    lowerRow      = std::min( static_cast<int>( std::floor( clampedRow ) ), std::max( rows - 2, 0 ) );
    const int    lowerCol      = std::min( static_cast<int>( std::floor( clampedCol ) ), std::max( cols - 2, 0 ) );
    const int    upperRow      = std::min( lowerRow + 1, rows - 1 );
    const int    upperCol      = std::min( lowerCol + 1, cols - 1 );
    const double rowFraction   = clampedRow - lowerRow;
    const double colFraction   = clampedCol - lowerCol;

    const double heightLowerLower = elevation( lowerRow, lowerCol );
    const double heightUpperLower = elevation( upperRow, lowerCol );
    const double heightLowerUpper = elevation( lowerRow, upperCol );
    const double heightUpperUpper = elevation( upperRow, upperCol );

    if ( std::isfinite( heightLowerLower ) && std::isfinite( heightUpperLower )
        && std::isfinite( heightLowerUpper ) && std::isfinite( heightUpperUpper ) )
    {
        return ( 1.0 - rowFraction ) * ( 1.0 - colFraction ) * heightLowerLower
             + rowFraction           * ( 1.0 - colFraction ) * heightUpperLower
             + ( 1.0 - rowFraction ) * colFraction           * heightLowerUpper
             + rowFraction           * colFraction           * heightUpperUpper;
    }


    // some neighbours unknown: nearest valid cell within one cell of the containing cell
    const int containingRow = std::clamp( static_cast<int>( std::lround( rowCoordinate ) ), 0, rows - 1 );
    const int containingCol = std::clamp( static_cast<int>( std::lround( colCoordinate ) ), 0, cols - 1 );

    std::optional<double> nearestHeight;
    double                nearestSquaredDistance = 0.0;

    for ( int i = std::max( containingRow - 1, 0 ); i <= std::min( containingRow + 1, rows - 1 ); ++i )
    {
        for ( int j = std::max( containingCol - 1, 0 ); j <= std::min( containingCol + 1, cols - 1 ); ++j )
        {
            const double height = elevation( i, j );

            if ( !std::isfinite( height ) )
            {
                continue;
            }

            const Eigen::Vector2d cellCentre      = origin + resolution * Eigen::Vector2d( i, j );
            const double          squaredDistance = ( cellCentre - position ).squaredNorm();

            if ( !nearestHeight || squaredDistance < nearestSquaredDistance )
            {
                nearestHeight          = height;
                nearestSquaredDistance = squaredDistance;
            }
        }
    }


    return nearestHeight;
}
```

### 4.8 locomotion_reference::TerrainMap::computeElevationSpread

**Files:** [TerrainMap.hpp](../include/locomotion_reference/foothold_planner/TerrainMap.hpp), [TerrainMap.cpp](../src/foothold_planner/TerrainMap.cpp)

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeElevationSpread -->

```cpp
std::optional<double> TerrainMap::computeElevationSpread( const Eigen::Vector2d & position, double radius ) const
{


    // pseudo-code:
    // cells  = { valid cells whose centre c has |c - position| <= radius }  plus the cell containing position
    // spread = max( z over cells ) - min( z over cells ), or nothing when cells is empty


    if ( isEmpty() )
    {
        return std::nullopt;
    }


    const int rows = getRows();
    const int cols = getColumns();

    double minimumHeight = 0.0;
    double maximumHeight = 0.0;
    bool   hasValidCell  = false;


    // the containing cell counts even when the radius is smaller than half a cell
    if ( isInside( position ) )
    {
        const int    containingRow = std::clamp( static_cast<int>( std::lround( ( position.x() - origin.x() ) / resolution ) ), 0, rows - 1 );
        const int    containingCol = std::clamp( static_cast<int>( std::lround( ( position.y() - origin.y() ) / resolution ) ), 0, cols - 1 );
        const double height        = elevation( containingRow, containingCol );

        if ( std::isfinite( height ) )
        {
            minimumHeight = height;
            maximumHeight = height;
            hasValidCell  = true;
        }
    }


    // index box around the disc, clamped to the map before converting to int
    const double radiusInCells = radius / resolution;
    const double rowCoordinate = ( position.x() - origin.x() ) / resolution;
    const double colCoordinate = ( position.y() - origin.y() ) / resolution;
    const int    rowMinimum    = static_cast<int>( std::clamp( std::ceil( rowCoordinate - radiusInCells - TOLERANCE ), 0.0, static_cast<double>( rows ) ) );
    const int    rowMaximum    = static_cast<int>( std::clamp( std::floor( rowCoordinate + radiusInCells + TOLERANCE ), -1.0, static_cast<double>( rows - 1 ) ) );
    const int    colMinimum    = static_cast<int>( std::clamp( std::ceil( colCoordinate - radiusInCells - TOLERANCE ), 0.0, static_cast<double>( cols ) ) );
    const int    colMaximum    = static_cast<int>( std::clamp( std::floor( colCoordinate + radiusInCells + TOLERANCE ), -1.0, static_cast<double>( cols - 1 ) ) );
    const double squaredRadius = ( radius + TOLERANCE ) * ( radius + TOLERANCE );

    for ( int i = rowMinimum; i <= rowMaximum; ++i )
    {
        for ( int j = colMinimum; j <= colMaximum; ++j )
        {
            const double height = elevation( i, j );

            if ( !std::isfinite( height ) )
            {
                continue;
            }

            const Eigen::Vector2d cellCentre = origin + resolution * Eigen::Vector2d( i, j );

            if ( ( cellCentre - position ).squaredNorm() > squaredRadius )
            {
                continue;
            }

            minimumHeight = hasValidCell ? std::min( minimumHeight, height ) : height;
            maximumHeight = hasValidCell ? std::max( maximumHeight, height ) : height;
            hasValidCell  = true;
        }
    }


    return hasValidCell ? std::optional<double>( maximumHeight - minimumHeight ) : std::nullopt;
}
```

`getVariance` and `getTraversability` read the containing cell in the same way; see the [design reference](../include/locomotion_reference/foothold_planner/design.md).

### 4.9 locomotion_reference::FootholdSelector::solveFoothold

A search: it scores every candidate with the cost $J$ (the lambda `computeCandidateCost`) and keeps the first minimum.

**Files:** [FootholdSelector.hpp](../include/locomotion_reference/foothold_planner/FootholdSelector.hpp), [FootholdSelector.cpp](../src/foothold_planner/FootholdSelector.cpp)

<!-- CODE src/foothold_planner/FootholdSelector.cpp FootholdSelector::solveFoothold -->

```cpp
FootholdResult FootholdSelector::solveFoothold( const Eigen::Vector2d &                 nominal,
                                                 const TerrainMap &                      terrain,
                                                 const std::optional<Eigen::Vector2d> & previousSelection,
                                                 double                                  fallbackHeight ) const
{


    // pseudo-code:
    // candidates = { nominal }  plus every cell centre c with |c - nominal| <= searchRadius
    // for each candidate p with a known elevation z( p ):
    //     cost( p ) = w_d |p - nominal|^2
    //               + w_s |p - previous|^2                                   when previous is given
    //               + w_e max( 0, spread( p, edgeRadius ) - threshold )      when the spread is known
    //               + w_t ( 1 - traversability( p ) )                         when known
    //               + w_v variance( p )                                       when known
    // best = argmin cost, ties keep the earlier candidate (the nominal point comes first)
    // result = ( best.x, best.y, z( best ) + footHeightOffset ), or ( nominal, fallbackHeight + footHeightOffset ) when no candidate is known
    // normal = computeSurfaceNormal( best ), or +z when it is unknown or no candidate is known


    // score one candidate; nothing when its elevation is unknown
    auto computeCandidateCost = [ & ]( const Eigen::Vector2d & candidate ) -> std::optional<double>
    {
        if ( !terrain.computeElevation( candidate ) )
        {
            return std::nullopt;
        }

        double cost = parameters.distanceWeight * ( candidate - nominal ).squaredNorm();

        if ( previousSelection )
        {
            cost += parameters.stickinessWeight * ( candidate - *previousSelection ).squaredNorm();
        }

        const std::optional<double> spread = terrain.computeElevationSpread( candidate, parameters.edgeRadius );

        if ( spread )
        {
            cost += parameters.edgeWeight * std::max( 0.0, *spread - parameters.edgeSpreadThreshold );
        }

        const std::optional<double> traversability = terrain.getTraversability( candidate );

        if ( traversability )
        {
            cost += parameters.traversabilityWeight * ( 1.0 - *traversability );
        }

        const std::optional<double> variance = terrain.getVariance( candidate );

        if ( variance )
        {
            cost += parameters.varianceWeight * *variance;
        }

        return cost;
    };


    bool            hasBest      = false;
    Eigen::Vector2d bestPosition = nominal;
    double          bestCost     = 0.0;


    // the nominal point itself
    const std::optional<double> nominalCost = computeCandidateCost( nominal );

    if ( nominalCost )
    {
        hasBest      = true;
        bestPosition = nominal;
        bestCost     = *nominalCost;
    }


    // every cell centre inside the search disc; index box clamped to the map before converting to int
    if ( !terrain.isEmpty() )
    {
        const int             rows          = terrain.getRows();
        const int             cols          = terrain.getColumns();
        const double          resolution    = terrain.getResolution();
        const Eigen::Vector2d origin        = terrain.getOrigin();
        const double          radiusInCells = parameters.searchRadius / resolution;
        const double          rowCoordinate = ( nominal.x() - origin.x() ) / resolution;
        const double          colCoordinate = ( nominal.y() - origin.y() ) / resolution;
        const int             rowMinimum    = static_cast<int>( std::clamp( std::ceil( rowCoordinate - radiusInCells - SEARCH_TOLERANCE ), 0.0, static_cast<double>( rows ) ) );
        const int             rowMaximum    = static_cast<int>( std::clamp( std::floor( rowCoordinate + radiusInCells + SEARCH_TOLERANCE ), -1.0, static_cast<double>( rows - 1 ) ) );
        const int             colMinimum    = static_cast<int>( std::clamp( std::ceil( colCoordinate - radiusInCells - SEARCH_TOLERANCE ), 0.0, static_cast<double>( cols ) ) );
        const int             colMaximum    = static_cast<int>( std::clamp( std::floor( colCoordinate + radiusInCells + SEARCH_TOLERANCE ), -1.0, static_cast<double>( cols - 1 ) ) );
        const double          squaredRadius = ( parameters.searchRadius + SEARCH_TOLERANCE ) * ( parameters.searchRadius + SEARCH_TOLERANCE );

        for ( int i = rowMinimum; i <= rowMaximum; ++i )
        {
            for ( int j = colMinimum; j <= colMaximum; ++j )
            {
                const Eigen::Vector2d cellCentre = origin + resolution * Eigen::Vector2d( i, j );

                if ( ( cellCentre - nominal ).squaredNorm() > squaredRadius )
                {
                    continue;
                }

                const std::optional<double> cellCost = computeCandidateCost( cellCentre );

                if ( cellCost && ( !hasBest || *cellCost < bestCost ) )
                {
                    hasBest      = true;
                    bestPosition = cellCentre;
                    bestCost     = *cellCost;
                }
            }
        }
    }


    FootholdResult result;

    if ( hasBest )
    {
        const double bestHeight = *terrain.computeElevation( bestPosition );

        result.position  = Eigen::Vector3d( bestPosition.x(), bestPosition.y(), bestHeight + parameters.footHeightOffset );
        result.normal    = terrain.computeSurfaceNormal( bestPosition ).value_or( Eigen::Vector3d::UnitZ() );
        result.isFromMap = true;
        result.cost      = bestCost;
    }
    else
    {
        result.position  = Eigen::Vector3d( nominal.x(), nominal.y(), fallbackHeight + parameters.footHeightOffset );
        result.normal    = Eigen::Vector3d::UnitZ();
        result.isFromMap = false;
        result.cost      = 0.0;
    }


    return result;
}
```

### 4.10 locomotion_reference::convertGridMapToTerrainMap

The ROS-layer conversion from grid_map's circular-buffer layout into the `TerrainMap` convention of section 3.3.

**Files:** [MessageConversions.hpp](../include/locomotion_reference/nodes/MessageConversions.hpp), [MessageConversions.cpp](../src/nodes/MessageConversions.cpp)

<!-- CODE src/nodes/MessageConversions.cpp convertGridMapToTerrainMap -->

```cpp
TerrainMap convertGridMapToTerrainMap( const grid_map::GridMap & gridMap )
{


    // pseudo-code:
    // origin = map centre - length / 2 + resolution / 2            centre of the minimum x, minimum y cell
    // for each buffer index ( r, c ) with a position ( x, y ):
    //     ( i, j ) = round( ( ( x, y ) - origin ) / resolution )
    //     copy the elevation, variance and traversability of ( r, c ) into ( i, j )


    const grid_map::Size  size       = gridMap.getSize();
    const int             rows       = size( 0 );
    const int             cols       = size( 1 );
    const double          resolution = gridMap.getResolution();
    const Eigen::Vector2d origin     = gridMap.getPosition() - 0.5 * gridMap.getLength().matrix() + 0.5 * resolution * Eigen::Vector2d::Ones();

    constexpr float nan               = std::numeric_limits<float>::quiet_NaN();
    const bool      hasVariance       = gridMap.exists( "variance" );
    const bool      hasTraversability = gridMap.exists( "traversability" );


    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( rows, cols, nan );
    Eigen::MatrixXf variance, traversability;
    if ( hasVariance )
    {
        variance.setConstant( rows, cols, nan );
    }
    if ( hasTraversability )
    {
        traversability.setConstant( rows, cols, nan );
    }

    const grid_map::Matrix & elevationData      = gridMap.get( "elevation" );
    const grid_map::Matrix * varianceData       = hasVariance ? &gridMap.get( "variance" ) : nullptr;
    const grid_map::Matrix * traversabilityData = hasTraversability ? &gridMap.get( "traversability" ) : nullptr;


    for ( int r = 0; r < rows; ++r )
    {
        for ( int c = 0; c < cols; ++c )
        {
            grid_map::Position position;
            if ( !gridMap.getPosition( grid_map::Index( r, c ), position ) )
            {
                continue;
            }

            const long i = std::lround( ( position.x() - origin.x() ) / resolution );
            const long j = std::lround( ( position.y() - origin.y() ) / resolution );
            if ( i < 0 || i >= rows || j < 0 || j >= cols )
            {
                continue;
            }

            elevation( i, j ) = elevationData( r, c );
            if ( varianceData != nullptr )
            {
                variance( i, j ) = ( *varianceData )( r, c );
            }
            if ( traversabilityData != nullptr )
            {
                traversability( i, j ) = ( *traversabilityData )( r, c );
            }
        }
    }


    return TerrainMap( origin, resolution, elevation, variance, traversability );
}
```

### 4.11 locomotion_reference::TerrainMap::computeSurfaceNormal

The terrain normal of section 3.3, read by `solveFoothold` at the chosen point only.

**Files:** [TerrainMap.hpp](../include/locomotion_reference/foothold_planner/TerrainMap.hpp), [TerrainMap.cpp](../src/foothold_planner/TerrainMap.cpp)

<!-- CODE src/foothold_planner/TerrainMap.cpp TerrainMap::computeSurfaceNormal -->

```cpp
std::optional<Eigen::Vector3d> TerrainMap::computeSurfaceNormal( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // z_0   = computeElevation( position )
    // dz/dx = ( z( x + r ) - z( x - r ) ) / 2r                          central difference, one cell r to either side
    //       = ( z( x + r ) - z_0 ) / r  or  ( z_0 - z( x - r ) ) / r      one-sided when a central sample is unknown
    // dz/dy = the same along y
    // n     = normalize( -dz/dx, -dz/dy, 1 ), or nothing when the slope along x or y cannot be formed


    const std::optional<double> centreHeight = computeElevation( position );


    // slope along one axis; nothing when neither the central nor a one-sided difference can be formed
    auto computeSlope = [ & ]( const Eigen::Vector2d & step ) -> std::optional<double>
    {
        const std::optional<double> forwardHeight  = computeElevation( position + step );
        const std::optional<double> backwardHeight = computeElevation( position - step );

        if ( forwardHeight && backwardHeight )
        {
            return ( *forwardHeight - *backwardHeight ) / ( 2.0 * resolution );
        }

        if ( forwardHeight && centreHeight )
        {
            return ( *forwardHeight - *centreHeight ) / resolution;
        }

        if ( backwardHeight && centreHeight )
        {
            return ( *centreHeight - *backwardHeight ) / resolution;
        }

        return std::nullopt;
    };


    const std::optional<double> slopeX = computeSlope( Eigen::Vector2d( resolution, 0.0 ) );
    const std::optional<double> slopeY = computeSlope( Eigen::Vector2d( 0.0, resolution ) );

    if ( !slopeX || !slopeY )
    {
        return std::nullopt;
    }


    return Eigen::Vector3d( -*slopeX, -*slopeY, 1.0 ).normalized();
}
```

## 5. Verification

Hand-worked examples, each with an independently computed expected value:

- **Raibert footholds** ([TestRaibertHeuristics.cpp](../test/foothold_planner/TestRaibertHeuristics.cpp)). With $\mathbf v_{\mathrm{cmd}} = (0.4, 0)$ m/s, $\mathbf v = (0.5, 0)$ m/s, $T_{\mathrm{st}} = 0.3$ s, $h = 0.35$ m and $\mathbf r_{\mathrm{FL}} = (0.2, 0.15)$ m:
  - $k = \sqrt{0.35 / 9.81} = 0.188886$ s.
  - $x_{\mathrm{FL}} = 0.2 + 0.15 \cdot 0.4 + 0.188886 \cdot 0.1 = 0.278889$ m, $y_{\mathrm{FL}} = 0.15$ m, $z = -0.35$ m; tolerance $10^{-6}$ m.
  - The same result holds when the body is yawed by 90° and the world velocity is $(0, 0.5)$ m/s, which checks that the measured velocity is read in the body frame.
- **Velocity filter.** From rest, with $\mathbf v_b = (1, 2, 3)$ m/s, $\Delta t = 0.01$ s and $\tau_v = 0.5$ s: $\mathbf v_f^+ = 0.02\,(1, 2, 0)$ m/s. With $\Delta t > \tau_v$ the gain stops at 1 and $\mathbf v_f^+ = (1, 2, 0)$ m/s.
- **Heading frame.** A ZYX orientation (0.7, −0.2, 0.3) rad keeps only the yaw of 0.7 rad. A frame at $(1, 2, 0)$ m yawed by 90° maps $(1, 0, 0)$ to $(1, 3, 0)$ m, and `computeFramePosition` maps it back.
- **Terrain map** ([TestTerrainMap.cpp](../test/foothold_planner/TestTerrainMap.cpp)): bilinear interpolation on a known plane, the nearest-valid fallback, edges and spread. Surface normal: $(0, 0, 1)$ on flat ground; on $z = 0.2\,x - 0.1\,y$, $(-0.2, 0.1, 1) / \sqrt{1.05} = (-0.195180, 0.097590, 0.975900)$ inside the map (central differences) and at the last cell centre (one-sided differences), tolerance $10^{-5}$; nothing in an unknown block or outside the map.
- **Foothold selection** ([TestFootholdSelector.cpp](../test/foothold_planner/TestFootholdSelector.cpp)): flat ground keeps the nominal point with normal $(0, 0, 1)$, a candidate moves off a step edge, stickiness, unknown and empty maps fall back to the nominal point at the fallback height with normal $(0, 0, 1)$ and `isFromMap` false, on $z = 0.1\,x + 0.05\,y$ the result's normal is $(-0.099381, -0.049690, 0.993808)$, and the swing apex height.

`colcon test --packages-select locomotion_reference`: all seven gtest suites pass. The node was smoke-tested in a component container: it received the schedule and waited for odometry. No closed-loop walking test was run for this refactor.

## 6. Rationale and Limitations

- **Commanded velocity in the feedforward term.** The $(T_{\mathrm{st}}/2)$ term was once $(T_{\mathrm{st}}/2)\,\mathbf v$. In a static walk the body sways sideways at up to about 0.25 m/s to stay over its feet, and with a 0.9 s stance the measured velocity moved the footholds 6 to 16 cm towards the centre line, so the support shrank and the robot fell. The measured velocity now enters only through the feedback term $k(\mathbf v - \mathbf v_{\mathrm{cmd}})$.
- **Heading frame instead of the body frame.** Body-frame footholds tilt sideways and into the ground when the base rolls or pitches. The commanded twist is in the body frame, which matches the heading frame only on level ground; on a slope the command's direction is slightly off.
- **Filtered velocity.** The trot's stance-to-stance oscillation of the base velocity would otherwise move the footholds every tick. $\tau_v = 0.5$ s is OCS2's `velocityFilterTime`.
- **Stickiness during swing only.** Without it, a selection near a tie can switch between two cells as the base moves, and the swing target jumps.
- **Fallbacks.** A stale or missing map gives flat ground at $p_{b,z} - h$, and a stale command means standing still. Stale odometry or a stale schedule stops publication: a foothold from a frozen pose is wrong, and stopping is safer than publishing it.
- **Limitations.** There is no prediction to the touchdown time, so the hip moves during the swing and the foothold lags at speed. There is no reachability test, so a candidate can lie beyond the leg's workspace within `search_radius`. The spread penalises tilted planes as if they were edges. Selection runs every tick for every leg, stance legs included, though only swing legs use it downstream.

## References

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986: the foot placement heuristic.
- OCS2 legged robot example, `task.info` and `reference.info` ([leggedrobotics/ocs2](https://github.com/leggedrobotics/ocs2)): `comHeight` 0.35 m and `velocityFilterTime` 0.5 s.
- P. Fankhauser, M. Bloesch, M. Hutter, "Probabilistic Terrain Mapping for Mobile Robots with Uncertain Localization," IEEE RA-L, 2018: the elevation, variance and traversability layers.
- T. Miki et al., elevation_mapping_cupy ([leggedrobotics/elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy)): the map source and its grid_map index convention.
- F. Jenelten, T. Miki, A. E. Vijayan, M. Bjelonic, M. Hutter, "Perceptive Locomotion in Rough Terrain: Online Foothold Optimization," IEEE RA-L, 2020: candidate scoring around a nominal foothold.
- [Data dictionary: Foothold Planner and Terrain-Aware Selection](../../docs/diagrams/components/DATA_DICTIONARY.md#locomotion-reference-foothold-planner).
