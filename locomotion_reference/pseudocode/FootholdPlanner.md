# FootholdPlanner

[`FootholdPlanner.hpp`](../include/locomotion_reference/nodes/FootholdPlanner.hpp)

![Locomotion Reference: Foothold Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Foothold_Planner/locomotion_reference_foothold_planner.svg)

## 1. Set up the node

$$
\mathcal N = \big(\text{parameters},\ \text{RaibertHeuristics}(\mathbf h_i, h),\ \text{FootholdSelector}(\cdot),\ \text{four subscriptions},\ \text{publisher},\ \text{timer}\big)
$$

- Inputs: the parameters of `footholds.yaml` and `geometry.yaml`.
- Outputs: the node, with its core objects, subscriptions, the `~/footholds` and `~/foothold_plan` publishers and the planning timer; `std::invalid_argument` when a nominal foot offset is not $[x, y]$.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::FootholdPlanner -->

```cpp
FootholdPlanner::FootholdPlanner( const rclcpp::NodeOptions & options ) : Node( "foothold_planner", options )
{


    // pseudo-code:
    // periods, timeouts, filter time, topics = parameters ( footholds.yaml )
    // hip_i = geometry.nominal_foot_offsets ( geometry.yaml ), refused unless each is [ x, y ];  h = raibert.nominal_height
    // raibertHeuristics = RaibertHeuristics( hip, h ),  footholdSelector = FootholdSelector( selector.* ),  terrain = empty map
    // create the four subscriptions, the footholds and foothold plan publishers and the planning timer ( every planning period )


    RCLCPP_INFO( get_logger(), "foothold_planner started" );


    // Load the parameters (footholds.yaml and geometry.yaml)
    rcl_interfaces::msg::ParameterDescriptor descriptor;

    descriptor.description = "Time between foothold updates, s.";
    planningPeriod = declare_parameter( "planning_period", DEFAULT_PLANNING_PERIOD, descriptor );

    descriptor.description = "Time constant of the low-pass filter on the base velocity in the Raibert feedback term, s.";
    velocityFilterTime = declare_parameter( "raibert.velocity_filter_time", DEFAULT_RAIBERT_VELOCITY_FILTER_TIME, descriptor );


    // How old an input may be before it counts as lost, s
    descriptor.description = "Age of the gait schedule or odometry after which no footholds are published, s.";
    inputTimeout = declare_parameter( "input_timeout", DEFAULT_INPUT_TIMEOUT, descriptor );     // gait schedule and odometry: stop publishing

    descriptor.description = "How far a gait schedule or odometry stamp may lie after the node clock and still count as fresh, s; 0 = strict.";
    clockSkewTolerance = declare_parameter( "clock_skew_tolerance", DEFAULT_CLOCK_SKEW_TOLERANCE, descriptor );

    descriptor.description = "Age of the commanded twist after which the plan is for standing still, s.";
    cmdVelTimeout = declare_parameter( "cmd_vel_timeout", DEFAULT_CMD_VEL_TIMEOUT, descriptor );   // commanded twist: fall back to standing still

    descriptor.description = "Age of the elevation map after which the plan is on flat ground, s.";
    terrainTimeout = declare_parameter( "terrain_timeout", DEFAULT_TERRAIN_TIMEOUT, descriptor );   // elevation map: fall back to flat ground


    descriptor.description = "Input topic of the gait schedule.";
    const std::string gaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );

    descriptor.description = "Input topic of the odometry: pose in the odom frame, twist in the base frame.";
    const std::string odometryTopic = declare_parameter( "odometry_topic", std::string( DEFAULT_ODOMETRY_TOPIC ), descriptor );

    descriptor.description = "Input topic of the commanded base twist, body frame.";
    const std::string cmdVelTopic = declare_parameter( "cmd_vel_topic", std::string( DEFAULT_CMD_VEL_TOPIC ), descriptor );

    descriptor.description = "Input topic of the elevation map (elevation, variance and traversability layers).";
    const std::string terrainTopic = declare_parameter( "terrain_topic", std::string( DEFAULT_TERRAIN_TOPIC ), descriptor );

    elevationLayer = declare_parameter( "elevation_layer", std::string( "elevation" ), descriptor );
    varianceLayer = declare_parameter( "variance_layer", std::string( "variance" ), descriptor );
    if ( elevationLayer.empty() || varianceLayer.empty() || elevationLayer == varianceLayer )
    {
        throw std::invalid_argument( "elevation_layer and variance_layer must name two distinct layers" );
    }

    traversabilityLayer = declare_parameter( "traversability_layer", std::string( "traversability" ), descriptor );
    if ( traversabilityLayer.empty() || traversabilityLayer == elevationLayer || traversabilityLayer == varianceLayer )
    {
        throw std::invalid_argument( "traversability_layer must name a distinct score layer" );
    }

    descriptor.description = "Output topic of the footholds: [ x, y, z ] per leg, FL FR RL RR, odom frame.";
    const std::string footholdsTopic = declare_parameter( "footholds_topic", std::string( DEFAULT_FOOTHOLDS_TOPIC ), descriptor );

    descriptor.description = "Output topic of the foothold plan: touchdown position, terrain normal and validity per leg, FL FR RL RR, odom frame.";
    const std::string footholdPlanTopic = declare_parameter( "foothold_plan_topic", std::string( DEFAULT_FOOTHOLD_PLAN_TOPIC ), descriptor );


    // Raibert heuristic: hip (nominal foot) offsets relative to the body center, and the nominal body height
    RaibertParameters raibertParameters;
    const std::array<std::string, NUM_LEGS> legNames = { "front_left", "front_right", "rear_left", "rear_right" };
    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        descriptor.description = "Nominal foot position [x, y] of the " + legNames[ leg ] + " leg relative to the body centre, m, body frame (geometry.yaml).";
        const std::vector<double> offset = declare_parameter<std::vector<double>>(
            "geometry.nominal_foot_offsets." + legNames[ leg ], std::vector<double>(), descriptor );
        if ( offset.size() != 2 )
        {
            throw std::invalid_argument( "geometry.nominal_foot_offsets." + legNames[ leg ] + " must be [x, y]; is geometry.yaml loaded?" );
        }
        raibertParameters.hipOffsets[ leg ] = Eigen::Vector2d( offset[ 0 ], offset[ 1 ] );
    }

    descriptor.description = "Body height used for the Raibert gain sqrt( h / g ) and the flat-ground fallback, m.";
    raibertParameters.nominalHeight = declare_parameter( "raibert.nominal_height", DEFAULT_RAIBERT_NOMINAL_HEIGHT, descriptor );
    nominalHeight                   = raibertParameters.nominalHeight;


    // Foothold selector
    FootholdSelectorParameters selectorParameters;

    descriptor.description = "Candidates lie within this distance of the nominal foothold, m.";
    selectorParameters.searchRadius = declare_parameter( "selector.search_radius", DEFAULT_SELECTOR_SEARCH_RADIUS, descriptor );

    descriptor.description = "Cost per m^2 of distance from the nominal foothold.";
    selectorParameters.distanceWeight = declare_parameter( "selector.distance_weight", DEFAULT_SELECTOR_DISTANCE_WEIGHT, descriptor );

    descriptor.description = "Cost per m^2 of distance from the previous selection, during swing.";
    selectorParameters.stickinessWeight = declare_parameter( "selector.stickiness_weight", DEFAULT_SELECTOR_STICKINESS_WEIGHT, descriptor );

    descriptor.description = "Neighbourhood radius used to detect step edges, m.";
    selectorParameters.edgeRadius = declare_parameter( "selector.edge_radius", DEFAULT_SELECTOR_EDGE_RADIUS, descriptor );

    descriptor.description = "Height spread above which a candidate counts as near an edge, m.";
    selectorParameters.edgeSpreadThreshold = declare_parameter( "selector.edge_spread_threshold", DEFAULT_SELECTOR_EDGE_SPREAD_THRESHOLD, descriptor );

    descriptor.description = "Cost per m of height spread above the threshold.";
    selectorParameters.edgeWeight = declare_parameter( "selector.edge_weight", DEFAULT_SELECTOR_EDGE_WEIGHT, descriptor );

    descriptor.description = "Cost per unit of ( 1 - traversability ).";
    selectorParameters.requireTraversability = declare_parameter( "selector.require_traversability", false );
    selectorParameters.traversabilityWeight = declare_parameter( "selector.traversability_weight", DEFAULT_SELECTOR_TRAVERSABILITY_WEIGHT, descriptor );

    descriptor.description = "Cost per m^2 of height variance.";
    selectorParameters.varianceWeight = declare_parameter( "selector.variance_weight", DEFAULT_SELECTOR_VARIANCE_WEIGHT, descriptor );

    descriptor.description = "Added to the terrain height: the foot frame's height above the contact point, m.";
    selectorParameters.footHeightOffset = declare_parameter( "selector.foot_height_offset", DEFAULT_SELECTOR_FOOT_HEIGHT_OFFSET, descriptor );
    footHeightOffset = selectorParameters.footHeightOffset;     // also the delta of the swing apex check

    descriptor.description = "Swing apex h_min, m: the apex of a swing above the straight lift-off-to-touchdown line on flat ground (alg:locomotion-select-swing-apex-height).";
    swingApexMinimumHeight = declare_parameter( "swing_apex.minimum_height", DEFAULT_SWING_APEX_MINIMUM_HEIGHT, descriptor );

    descriptor.description = "Swing apex h_max, m: the largest apex the terrain may raise a swing to.";
    swingApexMaximumHeight = declare_parameter( "swing_apex.maximum_height", DEFAULT_SWING_APEX_MAXIMUM_HEIGHT, descriptor );

    descriptor.description = "Swing apex clearance d_c, m: required gap between foot and terrain at mid-swing (fades to zero at lift-off and touchdown).";
    swingApexClearance = declare_parameter( "swing_apex.clearance", DEFAULT_SWING_APEX_CLEARANCE, descriptor );


    // Core objects (ROS-free)
    raibertHeuristics = std::make_unique<RaibertHeuristics>( raibertParameters );
    footholdSelector  = std::make_unique<FootholdSelector>( selectorParameters );
    terrain           = std::make_shared<const TerrainMap>();     // empty until the first map arrives
    emptyTerrain      = terrain;


    // Subscriptions: each callback only stores the latest input and when it arrived; the timer does the planning.
    // Depth 1 and reliable for the schedule and the odometry, since only the latest matters and they must not be
    // dropped; depth 10 for cmd_vel, so a burst of operator commands is not lost; the elevation map is large and
    // slow (5 Hz), so depth 1, reliable to match the elevation mapping publisher
    gaitScheduleSubscription = create_subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>( gaitScheduleTopic, rclcpp::QoS( 1 ).reliable(),
        std::bind( &FootholdPlanner::gaitScheduleCallback, this, std::placeholders::_1 ) );
    odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odometryTopic, rclcpp::QoS( 1 ).reliable(),
        std::bind( &FootholdPlanner::odometryCallback, this, std::placeholders::_1 ) );
    cmdVelSubscription = create_subscription<geometry_msgs::msg::Twist>( cmdVelTopic, rclcpp::QoS( 10 ).reliable(),
        std::bind( &FootholdPlanner::cmdVelCallback, this, std::placeholders::_1 ) );
    terrainSubscription = create_subscription<grid_map_msgs::msg::GridMap>( terrainTopic, rclcpp::QoS( 1 ).reliable(),
        std::bind( &FootholdPlanner::terrainCallback, this, std::placeholders::_1 ) );


    // Publisher of the footholds: reliable with depth 1, since only the latest plan matters
    footholdsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( footholdsTopic, rclcpp::QoS( 1 ).reliable() );


    // Publisher of the foothold plan (the footholds with their terrain normals and validity): the same QoS as the footholds
    footholdPlanPublisher = create_publisher<traversability_aware_legged_interfaces::msg::FootholdPlan>( footholdPlanTopic, rclcpp::QoS( 1 ).reliable() );


    // Timer on the node clock, so it follows sim time
    planningTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( planningPeriod ),
                                          std::bind( &FootholdPlanner::planningTimerCallback, this ) );
}
```

Every subscription is reliable with depth 1, except `cmd_vel` with depth 10, since only the latest plan input matters.

## 2. Store the gait schedule

$$
\mathcal S \leftarrow \operatorname{convert}(m)
$$

$$
t_{\mathcal S} \leftarrow t_{now}
$$

- Inputs: $m$, the `GaitSchedule` message.
- Outputs: the stored contact schedule and its arrival time.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::gaitScheduleCallback -->

```cpp
void FootholdPlanner::gaitScheduleCallback( const traversability_aware_legged_interfaces::msg::GaitSchedule::SharedPtr message )
{


    // pseudo-code:
    // if the session is empty, or contacts is empty, or phase_ids / event_times differ in length from contacts:
    //     latestGaitSchedule = none;  return                (no plan until a valid schedule arrives)
    // gaitRecord = message                                  (provenance copied into the foothold plan)
    // latestGaitSchedule = convert( message ),  gaitScheduleTime = message stamp


    const bool isMessageValid = !message->gait_session.empty() && !message->contacts.empty() &&
                                message->phase_ids.size() == message->contacts.size() &&
                                message->event_times.size() == message->contacts.size();
    if ( !isMessageValid )
    {
        latestGaitSchedule.reset();
        return;
    }


    gaitRecord         = message;
    latestGaitSchedule = convertGaitScheduleMessageToContactSchedule( *message );
    gaitScheduleTime   = message->header.stamp;
}
```

Callbacks only convert and store; the timer does the work.

## 3. Store the odometry

$$
(\mathbf p, q, \mathbf v, \boldsymbol\omega) \leftarrow \operatorname{convert}(m)
$$

$$
t_{odom} \leftarrow t_{now}
$$

- Inputs: $m$, the odometry: pose in the odom frame, twist in the base frame.
- Outputs: the base state in the odom frame, its frame name and its arrival time.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::odometryCallback -->

```cpp
void FootholdPlanner::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
{


    // pseudo-code:
    // latestOdometry = convert( message ) ( odom frame ),  odometry frame = message frame,  arrival = now


    latestOdometry  = convertOdometryMessageToBaseState( *message );
    odometryFrameId = message->header.frame_id;
    odometryTime    = message->header.stamp;
}
```

The frame name is kept to check the terrain map's frame in block 5 and to name the foothold plan's frame in block 6.

## 4. Store the commanded twist

$$
\mathbf v_{cmd} \leftarrow \operatorname{convert}(m)
$$

$$
t_{cmd} \leftarrow t_{now}
$$

- Inputs: $m$, the commanded twist, body frame.
- Outputs: the stored twist and its arrival time.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::cmdVelCallback -->

```cpp
void FootholdPlanner::cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message )
{


    // pseudo-code:
    // latestCmdVel = convert( message ) ( body frame ),  arrival = now


    latestCmdVel = convertTwistMessageToTwist( *message );
    cmdVelTime   = now();
}
```

No command, or one older than `cmd_vel_timeout`, means standing still.

## 5. Store the terrain map

$$
\mathcal M \leftarrow \operatorname{convertGridMapToTerrainMap}(m,\ \ell_\tau,\ \ell_z,\ \ell_{\sigma^2})
$$

$$
t_{\mathcal M} \leftarrow t_{now}
$$

- Inputs: $m$, the grid map with the height layer $\ell_z$ (`elevation_layer`, default `elevation`; e.g. the custom mapper's filtered `filled_elevation` on `elevation_map_terrain`) and optional variance layer $\ell_{\sigma^2}$ (`variance_layer`, default `variance`) and score layer $\ell_\tau$ (`traversability_layer`), odom frame.
- Outputs: the stored terrain map and its arrival time.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::terrainCallback -->

```cpp
void FootholdPlanner::terrainCallback( const grid_map_msgs::msg::GridMap::SharedPtr message )
{


    // pseudo-code:
    // terrain = empty                                     (a failed message never leaves an older map in use)
    // grid map = message's elevation_layer, variance_layer and traversability layers; ignore the message without elevation_layer
    // terrainHeader = message header,  terrainTime = message stamp
    // terrain = convertGridMapToTerrainMap( grid map )     (frame checked against the odometry at planning)


    // only the layers the selector uses; fromMessage also undoes the message's circular buffer offset
    terrain = emptyTerrain;
    grid_map::GridMap gridMap;
    if ( !grid_map::GridMapRosConverter::fromMessage( *message, gridMap, { elevationLayer, varianceLayer, traversabilityLayer }, false, false ) )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "Could not convert the terrain GridMap message" );
        return;
    }

    if ( !gridMap.exists( elevationLayer ) )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "The terrain GridMap has no '%s' layer; it is ignored", elevationLayer.c_str() );
        return;
    }


    if ( traversabilityLayer != "traversability" && !gridMap.exists( traversabilityLayer ) )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "Missing configured terrain score layer: %s", traversabilityLayer.c_str() );
        return;
    }

    // The footholds are placed on the map in the odometry's frame, so the two must be the same frame. The names
    // agreeing is necessary, not sufficient: elevation mapping's odom -> base TF must also come from the same source
    // as the odometry topic (ground truth vs the state estimator), or footholds land on the wrong part of the map.
    terrainHeader = message->header;
    terrainTime = message->header.stamp;
    terrain = std::make_shared<const TerrainMap>( convertGridMapToTerrainMap( gridMap, traversabilityLayer, elevationLayer, varianceLayer ) );
}
```

A map whose frame differs from the odometry's is used anyway, with one warning.

## 6. Plan and publish the footholds

<a id="planningtimercallback-pseudocode"></a>

[alg:locomotion-planning-timer-callback](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-planning-timer-callback) · [`lrg_system` / `select`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-planningtimercallback) · [`locomotion_reference::FootholdPlanner::planningTimerCallback()`](../src/nodes/FootholdPlanner.cpp#L331) · Exact · live planner callback.


$$
\mathbf f_i = \operatorname{solveFoothold}\Big(\big(\mathbf p + R(q_\psi)\,\mathbf p_i^{\mathrm{nom}}\big)_{xy},\ \mathcal M,\ \mathbf s_i,\ p_z - h\Big)
$$

- Inputs: the stored schedule, odometry, command and map; $q_\psi$, the heading orientation; $\mathbf p_i^{\mathrm{nom}}$, the nominal footholds from the filtered velocity and the stance duration; $\mathbf s_i$, last tick's selection while leg $i$ swings.
- Outputs: the four footholds $\mathbf f_i$ (m, odom frame) on `~/footholds`, then the same footholds with their terrain normals and validity on `~/foothold_plan` (stamped now, frame of the odometry, `odom` when it names none); nothing when the schedule or odometry is missing or older than `input_timeout`.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::planningTimerCallback -->

```cpp
void FootholdPlanner::planningTimerCallback()
{


    // pseudo-code:
    // wait for the schedule and the odometry; stop unless -clock_skew_tolerance <= age <= input_timeout for both
    //     (contract:locomotion-source-stamp-freshness; a stamp up to clock_skew_tolerance after the node clock is fresh)
    // terrain       = the map, or no map when it is older than terrain_timeout
    // v_f           = computeFilteredBaseVelocity( v_f, v, dt, tau )
    // v_cmd         = the commanded twist, or zero when older than cmd_vel_timeout
    // heading state = ( p, computeHeadingOrientation( q ), v_f )
    // nominal_i     = computeWorldPosition( p, q_psi, computeNominalFootholds( v_cmd, heading state, T_stance )_i ),  T_stance = computeStanceDurationFromSchedule( schedule )
    // foothold_i    = solveFoothold( nominal_i.xy, terrain, previous_i, p_z - h, optional query counts )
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
    const bool isInputFresh = !odometryFrameId.empty() && gaitScheduleAge >= -clockSkewTolerance && odometryAge >= -clockSkewTolerance &&    // negative age = future stamp
                              gaitScheduleAge <= inputTimeout && odometryAge <= inputTimeout;
    if ( !isInputFresh )
    {
        RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing footholds: gait schedule %.3f s old, "
                              "odometry %.3f s old (input_timeout %.3f s)", gaitScheduleAge, odometryAge, inputTimeout );
        return;
    }


    // A stale, future-stamped or other-frame map is treated as no map (flat ground at the fallback height)
    const double       terrainAge     = computeAge( terrainTime );
    const bool         isTerrainFresh = terrainHeader.frame_id == odometryFrameId && terrainAge >= 0 && terrainAge <= terrainTimeout;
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
        targetTwist, headingBaseState, computeStanceDurationFromSchedule( *latestGaitSchedule ) );


    // 2. Move each nominal foothold onto the terrain. Stickiness only applies during swing, so a foothold chosen at
    //    lift-off does not jump around while the foot is in the air.
    // contacts at the current time (the same lookup as swing_leg_controller, so both agree on which legs swing)
    const uint8_t currentContacts = computeContactsAt( *latestGaitSchedule, now().seconds() );
    const double  fallbackHeight  = baseState.p.z() - nominalHeight;     // flat ground below the base when the map has no data

    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        const bool isInStance = isLegInStance( currentContacts, leg );

        // the foothold the leg swung to (last tick's selection) becomes its planted foothold at touchdown
        plantedFootholds[ leg ] = updatePlantedFoothold( plantedFootholds[ leg ], wasInStance[ leg ], isInStance, latestFootholds[ leg ].position );
        wasInStance[ leg ]      = isInStance;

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


    // 4. Publish the foothold plan: position, terrain normal and validity per leg, stamped now, in the odometry's
    //    frame, with the gait session and revision it was planned from, the header of the map it used, and each
    //    leg's next touchdown event after the plan stamp (phase id and time, copied from the schedule)
    //
    // pseudo-code:
    //     plan.gait_session, plan.gait_revision = gaitRecord;  plan.terrain_header = terrainHeader
    //     normal_valid[ i ] = is_valid[ i ] and the map has a normal at p_i,xy
    //     touchdown[ i ]    = first k >= 1 with event_times[ k ] > stamp, leg i swing in k - 1 and stance in k
    const std::string                                        footholdFrameId = odometryFrameId.empty() ? std::string( FALLBACK_FRAME_ID ) : odometryFrameId;
    traversability_aware_legged_interfaces::msg::FootholdPlan plan          = convertFootholdsToFootholdPlanMessage( latestFootholds, now(), footholdFrameId );
    plan.gait_session   = gaitRecord->gait_session;
    plan.gait_revision  = gaitRecord->gait_revision;
    plan.terrain_header = terrainHeader;
    const double planTime = rclcpp::Time( plan.header.stamp ).seconds();
    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        traversability_aware_legged_interfaces::msg::Foothold & foot = plan.footholds[ leg ];
        foot.normal_valid  = foot.is_valid && currentTerrain.computeSurfaceNormal( latestFootholds[ leg ].position.head<2>() ).has_value();
        foot.normal_source = foot.normal_valid ? foot.NORMAL_ELEVATION_GRADIENT : foot.NORMAL_UNKNOWN;
        foot.swing_apex_height = selectSwingApexHeight( currentTerrain, plantedFootholds[ leg ], latestFootholds[ leg ].position,
                                                        swingApexMinimumHeight, swingApexMaximumHeight, swingApexClearance,
                                                        footHeightOffset );
        for ( size_t k = 1; k < gaitRecord->contacts.size(); ++k )
        {
            const bool isTouchdownEvent = gaitRecord->event_times[ k ] > planTime && !isLegInStance( gaitRecord->contacts[ k - 1 ], leg ) &&
                                          isLegInStance( gaitRecord->contacts[ k ], leg );
            if ( isTouchdownEvent )
            {
                foot.has_touchdown      = true;
                foot.touchdown_time     = gaitRecord->event_times[ k ];
                foot.touchdown_phase_id = gaitRecord->phase_ids[ k ];
                break;
            }
        }
    }
    footholdPlanPublisher->publish( plan );
}
```

A map older than `terrain_timeout` is replaced by the empty map, so the footholds fall back to flat ground at $p_z - h$.

## 7. Compute the age of an input

$$
a = t_{now} - t_{arrival}
$$

- Inputs: $t_{arrival}$, the arrival time on the node clock, zero when it never arrived.
- Outputs: $a$ (s), infinite when it never arrived.

<!-- CODE src/nodes/FootholdPlanner.cpp FootholdPlanner::computeAge -->

```cpp
double FootholdPlanner::computeAge( const rclcpp::Time & arrival ) const
{


    // pseudo-code:
    // age = now - arrival, or infinity when it never arrived


    return arrival.nanoseconds() == 0 ? std::numeric_limits<double>::infinity() : ( now() - arrival ).seconds();
}
```

Arrival times use the node clock, so the ages follow sim time.

## Sources

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986.
- F. Jenelten, T. Miki, A. E. Vijayan, M. Bjelonic, M. Hutter, "Perceptive Locomotion in Rough Terrain: Online Foothold Optimization," IEEE RA-L, 5(4), 2020. doi:10.1109/LRA.2020.3012462
- [foothold_planner.md](../docs/foothold_planner.md), the component document with the derivations and hand-checked examples.

## Notes

- Footholds are planned only from the latest inputs; nothing is predicted ahead of the stored odometry.

### Query diagnostics

With a query-count publisher configured, decode the optional inference mask on the same terrain snapshot as height and variance. Accumulate counts for one planning tick and publish them with the plan time and admitted terrain stamp, or stamp zero when the terrain header fails admission.
