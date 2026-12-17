/**
 * This node plans where each foot lands at its next touchdown.
 *
 * Each planning step:
 *   1. RaibertHeuristics: nominal foothold per leg from the base state, the commanded twist and the stance duration
 *   2. FootholdSelector:  moves each nominal foothold to the best nearby spot on the TerrainMap and sets its height
 *                         and terrain normal
 */

#include "locomotion_reference/nodes/FootholdPlanner.hpp"

#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "locomotion_reference/FrameTransforms.hpp"
#include "locomotion_reference/GaitScheduleLookup.hpp"
#include "locomotion_reference/nodes/MessageConversions.hpp"


namespace locomotion_reference
{

    /// Default time between planning steps: 100 Hz, faster than a swing changes, s.
    constexpr double DEFAULT_PLANNING_PERIOD              = 0.01;

    /// Default velocity filter time constant: velocityFilterTime in OCS2's task.info, s.
    constexpr double DEFAULT_RAIBERT_VELOCITY_FILTER_TIME = 0.5;

    /// Default clock skew tolerance: mpc.yaml clock_skew_tolerance, s.
    constexpr double DEFAULT_CLOCK_SKEW_TOLERANCE         = 0.02;

    /// Default input timeout: ten planning steps without schedule or odometry, s.
    constexpr double DEFAULT_INPUT_TIMEOUT                = 0.1;

    /// Default commanded-twist timeout: an operator command older than this means stand still, s.
    constexpr double DEFAULT_CMD_VEL_TIMEOUT              = 0.5;

    /// Default terrain timeout: ten updates of the 5 Hz elevation map, s.
    constexpr double DEFAULT_TERRAIN_TIMEOUT              = 2.0;

    /// Default nominal body height: the Go2's comHeight in OCS2's reference.info, m.
    constexpr double DEFAULT_RAIBERT_NOMINAL_HEIGHT       = 0.35;

    // Foothold selector: the starting values for the Go2 on the rough course, the same as FootholdSelectorParameters'
    /// Default search radius: candidates within this distance of the nominal foothold, m.
    constexpr double DEFAULT_SELECTOR_SEARCH_RADIUS          = 0.10;

    /// Default cost per m^2 of distance from the nominal foothold.
    constexpr double DEFAULT_SELECTOR_DISTANCE_WEIGHT        = 100.0;

    /// Default cost per m^2 of distance from the previous selection.
    constexpr double DEFAULT_SELECTOR_STICKINESS_WEIGHT      = 50.0;

    /// Default neighbourhood radius used to detect step edges, m.
    constexpr double DEFAULT_SELECTOR_EDGE_RADIUS            = 0.05;

    /// Default height spread above which a candidate counts as near an edge, m.
    constexpr double DEFAULT_SELECTOR_EDGE_SPREAD_THRESHOLD  = 0.015;

    /// Default cost per m of spread above the threshold.
    constexpr double DEFAULT_SELECTOR_EDGE_WEIGHT            = 20.0;

    /// Default cost per unit of ( 1 - traversability ).
    constexpr double DEFAULT_SELECTOR_TRAVERSABILITY_WEIGHT  = 1.0;

    /// Default cost per m^2 of height variance.
    constexpr double DEFAULT_SELECTOR_VARIANCE_WEIGHT        = 100.0;

    /// Default swing apex h_min: the task file's swingHeight (OCS2 task.info, Go2), m.
    constexpr double DEFAULT_SWING_APEX_MINIMUM_HEIGHT       = 0.08;

    /// Default swing apex h_max: conservative starting value, not measured, m.
    constexpr double DEFAULT_SWING_APEX_MAXIMUM_HEIGHT       = 0.20;

    /// Default swing apex clearance d_c: conservative starting value, not measured, m.
    constexpr double DEFAULT_SWING_APEX_CLEARANCE            = 0.05;

    /// Default foot height offset: none; core_param.yaml sets 0.02 m, the radius of the Go2 foot sphere, m.
    constexpr double DEFAULT_SELECTOR_FOOT_HEIGHT_OFFSET     = 0.0;

    // Topics: relative, so a namespace or a remapping moves them without editing the code
    /// Default input topic of the gait schedule.
    constexpr char DEFAULT_GAIT_SCHEDULE_TOPIC[] = "gait_scheduler/gait_schedule";

    /// Default input topic of the odometry.
    constexpr char DEFAULT_ODOMETRY_TOPIC[]      = "state_estimation/odom";

    /// Default input topic of the commanded base twist.
    constexpr char DEFAULT_CMD_VEL_TOPIC[]       = "cmd_vel";

    /// Default input topic of the elevation map.
    constexpr char DEFAULT_TERRAIN_TOPIC[]       = "elevation_mapping_node/elevation_map_raw";

    /// Default output topic of the footholds; resolves to /foothold_planner/footholds.
    constexpr char DEFAULT_FOOTHOLDS_TOPIC[]     = "~/footholds";

    /// Default output topic of the foothold plan; resolves to /foothold_planner/foothold_plan.
    constexpr char DEFAULT_FOOTHOLD_PLAN_TOPIC[] = "~/foothold_plan";

    /// Frame of the foothold plan when the odometry message names none: the odom frame of REP 105.
    constexpr char FALLBACK_FRAME_ID[] = "odom";


    FootholdPlanner::FootholdPlanner( const rclcpp::NodeOptions & options ) : Node( "foothold_planner", options )
    {


        // pseudo-code:
        // periods, timeouts, filter time, topics = parameters ( footholds.yaml )
        // hip_i = geometry.nominal_foot_offsets ( geometry.yaml ), refused unless each is [ x, y ];  h = raibert.nominal_height
        // raibertHeuristics = RaibertHeuristics( hip, h ),  footholdSelector = FootholdSelector( selector.* ),  terrain = empty map
        // create the four subscriptions, the footholds and foothold plan publishers and the planning timer ( every planning period )


        RCLCPP_INFO( get_logger(), "foothold_planner started" );


        // Load the parameters (core_param.yaml, setups/go2/go2.yaml, design_config.yaml, tuning_config.yaml and overlays)
        // every parameter is read once at startup ( read_only ), except the selector weights ( tuning_config.yaml ),
        // which can be set live: the callback below range-checks them and rebuilds the selector for the next plan
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;

        // update_rate (Hz) is the Legubiao quadruped_ros2_control baseline's name; planning_period (s) is read for one release when set
        descriptor.description = "Rate of foothold updates, Hz.";
        planningPeriod = 1.0 / declare_parameter( "update_rate", 1.0 / DEFAULT_PLANNING_PERIOD, descriptor );
        descriptor.description = "Deprecated: time between foothold updates, s; use update_rate.";
        const double deprecatedPlanningPeriod = declare_parameter( "planning_period", std::numeric_limits<double>::quiet_NaN(), descriptor );
        if ( std::isfinite( deprecatedPlanningPeriod ) )
        {
            RCLCPP_WARN( get_logger(), "planning_period is deprecated; use update_rate (Hz)" );
            planningPeriod = deprecatedPlanningPeriod;
        }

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
        std::string gaitScheduleTopic = declare_parameter( "subscribers.gait_schedule.topic_name", std::string( DEFAULT_GAIT_SCHEDULE_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.gait_schedule.topic_name.";
        const std::string deprecatedGaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string(), descriptor );
        if ( !deprecatedGaitScheduleTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "gait_schedule_topic is deprecated; use subscribers.gait_schedule.topic_name" );
            gaitScheduleTopic = deprecatedGaitScheduleTopic;
        }

        descriptor.description = "Input topic of the odometry: pose in the odom frame, twist in the base frame.";
        std::string odometryTopic = declare_parameter( "subscribers.odometry.topic_name", std::string( DEFAULT_ODOMETRY_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.odometry.topic_name.";
        const std::string deprecatedOdometryTopic = declare_parameter( "odometry_topic", std::string(), descriptor );
        if ( !deprecatedOdometryTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "odometry_topic is deprecated; use subscribers.odometry.topic_name" );
            odometryTopic = deprecatedOdometryTopic;
        }

        descriptor.description = "Input topic of the commanded base twist, body frame.";
        std::string cmdVelTopic = declare_parameter( "subscribers.cmd_vel.topic_name", std::string( DEFAULT_CMD_VEL_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.cmd_vel.topic_name.";
        const std::string deprecatedCmdVelTopic = declare_parameter( "cmd_vel_topic", std::string(), descriptor );
        if ( !deprecatedCmdVelTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "cmd_vel_topic is deprecated; use subscribers.cmd_vel.topic_name" );
            cmdVelTopic = deprecatedCmdVelTopic;
        }

        descriptor.description = "Input topic of the elevation map (elevation, variance and traversability layers).";
        std::string terrainTopic = declare_parameter( "subscribers.terrain.topic_name", std::string( DEFAULT_TERRAIN_TOPIC ), descriptor );
        descriptor.description = "Deprecated name of subscribers.terrain.topic_name.";
        const std::string deprecatedTerrainTopic = declare_parameter( "terrain_topic", std::string(), descriptor );
        if ( !deprecatedTerrainTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "terrain_topic is deprecated; use subscribers.terrain.topic_name" );
            terrainTopic = deprecatedTerrainTopic;
        }

        descriptor.description = "Grid map layer read as the height, m (e.g. filled_elevation for the custom mapper's filtered heights).";
        elevationLayer = declare_parameter( "elevation_layer", std::string( "elevation" ), descriptor );
        descriptor.description = "Grid map layer read as the height variance, m^2 (e.g. filled_variance with filled_elevation).";
        varianceLayer = declare_parameter( "variance_layer", std::string( "variance" ), descriptor );
        if ( elevationLayer.empty() || varianceLayer.empty() || elevationLayer == varianceLayer )
        {
            throw std::invalid_argument( "elevation_layer and variance_layer must name two distinct layers" );
        }

        descriptor.description = "Optional 0/1 measured/inferred mask for foothold query diagnostics.";
        inferredLayer = declare_parameter( "inferred_layer", std::string(), descriptor );
        descriptor.description = "Optional per-tick candidate query count topic. Empty disables publication.";
        const std::string queryCountsTopic = declare_parameter( "publishers.query_counts.topic_name", std::string(), descriptor );
        if ( !queryCountsTopic.empty() )
        {
            queryCountsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( queryCountsTopic, rclcpp::QoS( 1 ).reliable() );
        }

        descriptor.description = "Grid map layer read as the traversability score.";
        traversabilityLayer = declare_parameter( "traversability_layer", std::string( "traversability" ), descriptor );
        if ( traversabilityLayer.empty() || traversabilityLayer == elevationLayer || traversabilityLayer == varianceLayer )
        {
            throw std::invalid_argument( "traversability_layer must name a distinct score layer" );
        }

        descriptor.description = "Output topic of the footholds: [ x, y, z ] per leg, FL FR RL RR, odom frame.";
        std::string footholdsTopic = declare_parameter( "publishers.footholds.topic_name", std::string( DEFAULT_FOOTHOLDS_TOPIC ), descriptor );
        descriptor.description = "Most footholds messages per second, Hz; 0 publishes every one.";
        footholdsFps = declare_parameter( "publishers.footholds.fps", 0.0, descriptor );
        if ( !( std::isfinite( footholdsFps ) && footholdsFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.footholds.fps must be finite and nonnegative" );
        }
        descriptor.description = "Deprecated name of publishers.footholds.topic_name.";
        const std::string deprecatedFootholdsTopic = declare_parameter( "footholds_topic", std::string(), descriptor );
        if ( !deprecatedFootholdsTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "footholds_topic is deprecated; use publishers.footholds.topic_name" );
            footholdsTopic = deprecatedFootholdsTopic;
        }

        descriptor.description = "Output topic of the foothold plan: touchdown position, terrain normal and validity per leg, FL FR RL RR, odom frame.";
        std::string footholdPlanTopic = declare_parameter( "publishers.foothold_plan.topic_name", std::string( DEFAULT_FOOTHOLD_PLAN_TOPIC ), descriptor );
        descriptor.description = "Most foothold_plan messages per second, Hz; 0 publishes every one.";
        footholdPlanFps = declare_parameter( "publishers.foothold_plan.fps", 0.0, descriptor );
        if ( !( std::isfinite( footholdPlanFps ) && footholdPlanFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.foothold_plan.fps must be finite and nonnegative" );
        }
        descriptor.description = "Deprecated name of publishers.foothold_plan.topic_name.";
        const std::string deprecatedFootholdPlanTopic = declare_parameter( "foothold_plan_topic", std::string(), descriptor );
        if ( !deprecatedFootholdPlanTopic.empty() )
        {
            RCLCPP_WARN( get_logger(), "foothold_plan_topic is deprecated; use publishers.foothold_plan.topic_name" );
            footholdPlanTopic = deprecatedFootholdPlanTopic;
        }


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

        descriptor.description = "Candidates lie within this distance of the nominal foothold, m.";
        selectorParameters.searchRadius = declare_parameter( "selector.search_radius", DEFAULT_SELECTOR_SEARCH_RADIUS, descriptor );

        descriptor.description = "Cost per m^2 of distance from the nominal foothold.";
        descriptor.read_only = false;
        selectorParameters.distanceWeight = declare_parameter( "selector.distance_weight", DEFAULT_SELECTOR_DISTANCE_WEIGHT, descriptor );
        descriptor.read_only = true;

        descriptor.description = "Cost per m^2 of distance from the previous selection, during swing.";
        descriptor.read_only = false;
        selectorParameters.stickinessWeight = declare_parameter( "selector.stickiness_weight", DEFAULT_SELECTOR_STICKINESS_WEIGHT, descriptor );
        descriptor.read_only = true;

        descriptor.description = "Neighbourhood radius used to detect step edges, m.";
        selectorParameters.edgeRadius = declare_parameter( "selector.edge_radius", DEFAULT_SELECTOR_EDGE_RADIUS, descriptor );

        descriptor.description = "Height spread above which a candidate counts as near an edge, m.";
        selectorParameters.edgeSpreadThreshold = declare_parameter( "selector.edge_spread_threshold", DEFAULT_SELECTOR_EDGE_SPREAD_THRESHOLD, descriptor );

        descriptor.description = "Cost per m of height spread above the threshold.";
        descriptor.read_only = false;
        selectorParameters.edgeWeight = declare_parameter( "selector.edge_weight", DEFAULT_SELECTOR_EDGE_WEIGHT, descriptor );
        descriptor.read_only = true;

        descriptor.description = "Cost per unit of ( 1 - traversability ).";
        descriptor.description = "Reject candidates without a traversability value.";
        selectorParameters.requireTraversability = declare_parameter( "selector.require_traversability", false, descriptor );
        descriptor.description = "Cost per unit of ( 1 - traversability ).";
        descriptor.read_only = false;
        selectorParameters.traversabilityWeight = declare_parameter( "selector.traversability_weight", DEFAULT_SELECTOR_TRAVERSABILITY_WEIGHT, descriptor );
        descriptor.read_only = true;

        descriptor.description = "Cost per m^2 of height variance.";
        descriptor.read_only = false;
        selectorParameters.varianceWeight = declare_parameter( "selector.variance_weight", DEFAULT_SELECTOR_VARIANCE_WEIGHT, descriptor );
        descriptor.read_only = true;

        descriptor.description = "q_missing: ( 1 - traversability ) charged where a candidate has no traversability (1: as bad as a score of 0; missing data never lowers the cost).";
        selectorParameters.missingTraversabilityScore = declare_parameter( "selector.missing_traversability_score", 1.0, descriptor );
        descriptor.description = "P_missing, m^2: height variance charged where a candidate has no variance.";
        selectorParameters.missingVariance = declare_parameter( "selector.missing_variance", 0.01, descriptor );
        if ( !( std::isfinite( selectorParameters.missingTraversabilityScore ) && selectorParameters.missingTraversabilityScore >= 0.0
             && std::isfinite( selectorParameters.missingVariance ) && selectorParameters.missingVariance >= 0.0 ) )
        {
            throw std::invalid_argument( "selector.missing_traversability_score and selector.missing_variance must be finite and nonnegative" );
        }

        descriptor.description = "Added to the terrain height: the foot frame's height above the contact point, m.";
        selectorParameters.footHeightOffset = declare_parameter( "selector.foot_height_offset", DEFAULT_SELECTOR_FOOT_HEIGHT_OFFSET, descriptor );
        footHeightOffset = selectorParameters.footHeightOffset;     // also the delta of the swing apex check

        descriptor.description = "g_P: exclude foothold candidates whose support variance is missing or above selector.maximum_variance (eq:locomotion-variance-admission); false keeps the existing selection.";
        selectorParameters.enableVarianceBound = declare_parameter( "selector.enable_variance_bound", false, descriptor );
        descriptor.description = "P_max, m^2: largest admissible support variance when selector.enable_variance_bound is true.";
        selectorParameters.maximumVariance = declare_parameter( "selector.maximum_variance", 0.01, descriptor );
        descriptor.description = "g_I: choose candidates with inferred support only when no measured or unknown-provenance candidate is admitted, cost J within each class (eq:locomotion-support-class); needs inferred_layer.";
        selectorParameters.preferMeasuredSupport = declare_parameter( "selector.prefer_measured_support", false, descriptor );
        descriptor.description = "Delta r, m: outer ring r_1 < |c - nominal| <= min( r_1 + Delta r, rho ) searched only when the search disc has no admissible candidate (eq:locomotion-outer-ring); 0 disables it.";
        selectorParameters.outerRadiusExtension = declare_parameter( "selector.outer_radius_extension", 0.0, descriptor );
        descriptor.description = "rho, m: largest horizontal distance a selection may move from the nominal foothold; caps the outer ring (0: no ring).";
        selectorParameters.maximumReach = declare_parameter( "selector.maximum_reach", 0.0, descriptor );
        if ( !( std::isfinite( selectorParameters.maximumVariance ) && selectorParameters.maximumVariance >= 0.0
             && std::isfinite( selectorParameters.outerRadiusExtension ) && selectorParameters.outerRadiusExtension >= 0.0
             && std::isfinite( selectorParameters.maximumReach ) && selectorParameters.maximumReach >= 0.0 ) )
        {
            throw std::invalid_argument( "selector.maximum_variance, selector.outer_radius_extension and selector.maximum_reach must be finite and nonnegative" );
        }


        // Stance-foot ground prior (alg:lr-foot-ground-prior), off by default: off, the map is used as received and no
        // robot model or joint states are needed
        descriptor.description = "g_G: fuse a plane through the feet in contact into the planner's copy of the map near the base (alg:lr-foot-ground-prior).";
        groundPriorParameters.enabled = declare_parameter( "ground_prior.enabled", false, descriptor );
        descriptor.description = "Feet giving contact points: latest_touchdown (each foot's latest stance position, at most contact_timeout old) or stance_only (feet in stance now; needs 3).";
        const std::string contactSource = declare_parameter( "ground_prior.contact_source", std::string( "latest_touchdown" ), descriptor );
        descriptor.description = "R, m: cells within this horizontal distance of the base receive the prior.";
        groundPriorParameters.radius = declare_parameter( "ground_prior.radius", 0.5, descriptor );
        descriptor.description = "r_f, m: foot sphere radius, from the foot frame down to the contact point.";
        groundPriorParameters.footRadius = declare_parameter( "ground_prior.foot_radius", 0.022, descriptor );
        descriptor.description = "T_c, s: a foot's latest stance position counts this long (latest_touchdown).";
        groundPriorParameters.contactTimeout = declare_parameter( "ground_prior.contact_timeout", 2.0, descriptor );
        descriptor.description = "sigma_0, m: prior standard deviation at a contact point.";
        groundPriorParameters.priorStd = declare_parameter( "ground_prior.prior_std", 0.01, descriptor );
        descriptor.description = "sigma_g^2, dimensionless: prior variance growth per m^2 of distance from the nearest contact point.";
        groundPriorParameters.gradientVariance = declare_parameter( "ground_prior.gradient_variance", 0.01, descriptor );
        descriptor.description = "rho_max, m: largest RMS plane-fit residual for which the feet count as coplanar.";
        groundPriorParameters.maximumResidual = declare_parameter( "ground_prior.maximum_residual", 0.01, descriptor );
        if ( contactSource != "latest_touchdown" && contactSource != "stance_only" )
        {
            throw std::invalid_argument( "ground_prior.contact_source must be latest_touchdown or stance_only" );
        }
        groundPriorParameters.contactSource = contactSource == "stance_only" ? GroundPriorContactSource::stance_only : GroundPriorContactSource::latest_touchdown;
        if ( !( groundPriorParameters.radius >= 0.0 && groundPriorParameters.footRadius >= 0.0 && groundPriorParameters.contactTimeout >= 0.0
             && groundPriorParameters.priorStd > 0.0 && groundPriorParameters.gradientVariance >= 0.0 && groundPriorParameters.maximumResidual >= 0.0
             && std::isfinite( groundPriorParameters.radius ) && std::isfinite( groundPriorParameters.contactTimeout )
             && std::isfinite( groundPriorParameters.gradientVariance ) && std::isfinite( groundPriorParameters.maximumResidual ) ) )
        {
            throw std::invalid_argument( "ground_prior.* must be finite and nonnegative, prior_std positive" );
        }

        std::string jointStatesTopic;
        if ( groundPriorParameters.enabled )
        {
            // the robot model, read as in swing_leg_controller (same parameter names): foot positions from the measured
            // joint angles, on-robot data only
            descriptor.description = "Ground prior: path of the robot's URDF; empty for robot_pkg's urdf/robot.urdf.";
            std::string urdfPath = declare_parameter( "urdf_path", std::string(), descriptor );
            if ( urdfPath.empty() )
            {
                urdfPath = ament_index_cpp::get_package_share_directory( declare_parameter( "robot_pkg", std::string( "go2_description" ) ) ) + "/urdf/robot.urdf";
            }
            descriptor.description = "Ground prior: the 12 joint names, FL FR RL RR, each hip thigh calf.";
            const std::vector<std::string> jointNameList = declare_parameter<std::vector<std::string>>( "joints", std::vector<std::string>(), descriptor );
            if ( jointNameList.size() != NUM_JOINTS )
            {
                throw std::invalid_argument( "ground_prior.enabled needs joints: the 12 joint names" );
            }
            std::copy( jointNameList.begin(), jointNameList.end(), jointNames.begin() );
            descriptor.description = "Ground prior: the 4 foot frame names in the URDF, FL FR RL RR.";
            const std::vector<std::string> footFrameList = declare_parameter<std::vector<std::string>>( "feet", { "FL_foot", "FR_foot", "RL_foot", "RR_foot" }, descriptor );
            if ( footFrameList.size() != NUM_LEGS )
            {
                throw std::invalid_argument( "feet must list the 4 feet, FL FR RL RR" );
            }
            std::array<std::string, NUM_LEGS> footFrames;
            std::copy( footFrameList.begin(), footFrameList.end(), footFrames.begin() );
            robotKinematics = std::make_unique<RobotKinematics>( urdfPath, jointNames, footFrames, InverseKinematicsSettings() );
            descriptor.description = "Ground prior: measured joint states topic.";
            jointStatesTopic = declare_parameter( "subscribers.joint_states.topic_name", std::string( "joint_states" ), descriptor );
        }

        descriptor.description = "Swing apex h_min, m: the apex of a swing above the straight lift-off-to-touchdown line on flat ground (alg:locomotion-select-swing-apex-height).";
        swingApexMinimumHeight = declare_parameter( "swing_apex.minimum_height", DEFAULT_SWING_APEX_MINIMUM_HEIGHT, descriptor );

        descriptor.description = "Swing apex h_max, m: the largest apex the terrain may raise a swing to.";
        swingApexMaximumHeight = declare_parameter( "swing_apex.maximum_height", DEFAULT_SWING_APEX_MAXIMUM_HEIGHT, descriptor );

        descriptor.description = "Swing apex clearance d_c, m: required gap between foot and terrain at mid-swing (fades to zero at lift-off and touchdown).";
        swingApexClearance = declare_parameter( "swing_apex.clearance", DEFAULT_SWING_APEX_CLEARANCE, descriptor );


        // Core objects (ROS-free)
        raibertHeuristics = std::make_unique<RaibertHeuristics>( raibertParameters );
        footholdSelector  = std::make_unique<FootholdSelector>( selectorParameters );


        // Live tuning of the selector weights: all must be nonnegative and finite, else nothing changes; the
        // single-threaded container runs this between planning ticks, and the selector holds no state but its parameters
        tuningCallbackHandle = add_on_set_parameters_callback( [ this ]( const std::vector<rclcpp::Parameter> & parameters ){
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            FootholdSelectorParameters updatedParameters = selectorParameters;
            for ( const rclcpp::Parameter & parameter : parameters )
            {
                const std::string & name = parameter.get_name();
                double * weight = name == "selector.distance_weight"       ? &updatedParameters.distanceWeight
                                : name == "selector.stickiness_weight"     ? &updatedParameters.stickinessWeight
                                : name == "selector.edge_weight"           ? &updatedParameters.edgeWeight
                                : name == "selector.traversability_weight" ? &updatedParameters.traversabilityWeight
                                : name == "selector.variance_weight"       ? &updatedParameters.varianceWeight
                                : nullptr;
                if ( weight == nullptr ) continue;     // read-only, or declared after this callback
                if ( !( std::isfinite( parameter.as_double() ) && parameter.as_double() >= 0.0 ) )
                {
                    result.successful = false;
                    result.reason     = name + " must be nonnegative and finite";
                    return result;
                }
                *weight = parameter.as_double();
                RCLCPP_INFO( get_logger(), "tuning: %s = %g from the next plan", name.c_str(), parameter.as_double() );
            }
            selectorParameters = updatedParameters;
            footholdSelector   = std::make_unique<FootholdSelector>( selectorParameters );
            return result;
        } );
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
        if ( groundPriorParameters.enabled )
        {
            jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( jointStatesTopic, rclcpp::QoS( 10 ).reliable(),
                std::bind( &FootholdPlanner::jointStatesCallback, this, std::placeholders::_1 ) );
        }


        // Publisher of the footholds: reliable with depth 1, since only the latest plan matters
        footholdsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( footholdsTopic, rclcpp::QoS( 1 ).reliable() );


        // Publisher of the foothold plan (the footholds with their terrain normals and validity): the same QoS as the footholds
        footholdPlanPublisher = create_publisher<traversability_aware_legged_interfaces::msg::FootholdPlan>( footholdPlanTopic, rclcpp::QoS( 1 ).reliable() );


        // Timer on the node clock, so it follows sim time
        planningTimer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( planningPeriod ),
                                              std::bind( &FootholdPlanner::planningTimerCallback, this ) );
    }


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


    void FootholdPlanner::odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message )
    {


        // pseudo-code:
        // latestOdometry = convert( message ) ( odom frame ),  odometry frame = message frame,  arrival = now


        latestOdometry  = convertOdometryMessageToBaseState( *message );
        odometryFrameId = message->header.frame_id;
        odometryTime    = message->header.stamp;
    }


    void FootholdPlanner::cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message )
    {


        // pseudo-code:
        // latestCmdVel = convert( message ) ( body frame ),  arrival = now


        latestCmdVel = convertTwistMessageToTwist( *message );
        cmdVelTime   = now();
    }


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
        // Reference: contract:locomotion-foothold-grid-layers
        std::vector<std::string> layers = { elevationLayer, varianceLayer, traversabilityLayer };
        if ( queryCountsPublisher && !inferredLayer.empty() )
        {
            layers.push_back( inferredLayer );
        }
        if ( !grid_map::GridMapRosConverter::fromMessage( *message, gridMap, layers, false, false ) )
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
        terrain = std::make_shared<const TerrainMap>( convertGridMapToTerrainMap( gridMap, traversabilityLayer, elevationLayer, varianceLayer, queryCountsPublisher ? inferredLayer : std::string() ) );
    }


    void FootholdPlanner::jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message )
    {


        // pseudo-code:
        // when all 12 joints were found by name: measured q = q


        const std::optional<JointVector> positions = convertJointStateMessageToJointVector( *message, jointNames );
        if ( positions )
        {
            measuredJointPositions = *positions;
        }
    }


    double FootholdPlanner::computeAge( const rclcpp::Time & arrival ) const
    {


        // pseudo-code:
        // age = now - arrival, or infinity when it never arrived


        return arrival.nanoseconds() == 0 ? std::numeric_limits<double>::infinity() : ( now() - arrival ).seconds();
    }


    void FootholdPlanner::planningTimerCallback()
    {


        // Reference: alg:locomotion-planning-timer-callback
        // Companion: ../../pseudocode/FootholdPlanner.md#planningtimercallback-pseudocode
        // pseudo-code:
        // wait for the schedule and the odometry; stop unless -clock_skew_tolerance <= age <= input_timeout for both
        //     (contract:locomotion-source-stamp-freshness; a stamp up to clock_skew_tolerance after the node clock is fresh)
        // terrain       = the map, or no map when it is older than terrain_timeout
        // v_f           = computeFilteredBaseVelocity( v_f, v, dt, tau )
        // v_cmd         = the commanded twist, or zero when older than cmd_vel_timeout
        // heading state = ( p, computeHeadingOrientation( q ), v_f )
        // nominal_i     = computeWorldPosition( p, q_psi, computeNominalFootholds( v_cmd, heading state, T_stance )_i ),  T_stance = computeStanceDurationFromSchedule( schedule )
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
        const TerrainMap & receivedTerrain = isTerrainFresh ? *terrain : *emptyTerrain;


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


        // Stance-foot ground prior (alg:lr-foot-ground-prior): t_k^td and p_k^contact = p + R( q ) FK_k( q_joints ) of
        // each leg in stance now; fuse the plane through the selected contact points into a planner-local copy of the
        // map. Off (the default), the received map is used as is.
        std::optional<TerrainMap> priorTerrain;
        if ( groundPriorParameters.enabled && measuredJointPositions )
        {
            const double             planningTime = now().seconds();
            std::array<bool, NUM_LEGS> isLegInStanceNow;
            for ( int leg = 0; leg < NUM_LEGS; ++leg )
            {
                isLegInStanceNow[ leg ] = isLegInStance( currentContacts, leg );
                if ( isLegInStanceNow[ leg ] )
                {
                    touchdownTimes[ leg ]         = planningTime;
                    touchdownFootPositions[ leg ] = computeWorldPosition( baseState.p, baseState.q, robotKinematics->computeFootPosition( leg, *measuredJointPositions ) );
                }
            }
            const std::vector<Eigen::Vector3d> contactPoints = selectContactPoints( touchdownFootPositions, touchdownTimes, isLegInStanceNow, planningTime, groundPriorParameters );
            priorTerrain = applyGroundPrior( receivedTerrain, contactPoints, baseState.p.head<2>(), groundPriorParameters );
        }
        const TerrainMap & currentTerrain = priorTerrain ? *priorTerrain : receivedTerrain;
        const double  fallbackHeight  = baseState.p.z() - nominalHeight;     // flat ground below the base when the map has no data
        FootholdQueryCounts queryCounts;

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
            latestFootholds[ leg ]        = footholdSelector->solveFoothold( nominal.head<2>(), currentTerrain, previousSelections[ leg ], fallbackHeight,
                                                                          queryCountsPublisher ? &queryCounts : nullptr );

            if ( !isInStance )
            {
                previousSelections[ leg ] = latestFootholds[ leg ].position.head<2>();
            }
        }

        RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 1000, "FL foothold ( %.3f, %.3f, %.3f )%s",
                              latestFootholds[ 0 ].position.x(), latestFootholds[ 0 ].position.y(), latestFootholds[ 0 ].position.z(),
                              latestFootholds[ 0 ].isFromMap ? "" : " (no terrain data)" );


        // 3. Publish: a 4 x 3 table, row = leg (FL FR RL RR), column = x y z, flattened row by row
        // publishers.footholds.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double footholdsClockTime = get_clock()->now().seconds();
        if ( !( footholdsFps > 0.0 && footholdsClockTime >= lastFootholdsMessageTime && footholdsClockTime - lastFootholdsMessageTime < 1.0 / footholdsFps ) )
        {
            lastFootholdsMessageTime = footholdsClockTime;
            footholdsPublisher->publish( convertFootholdsToFootholdsMessage( latestFootholds ) );
        }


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

        if ( queryCountsPublisher )
        {
            std_msgs::msg::Float64MultiArray queryMessage;
            queryMessage.data = { planTime, isTerrainFresh ? rclcpp::Time( plan.terrain_header.stamp ).seconds() : 0.0,
                static_cast<double>( queryCounts.bilinear ), static_cast<double>( queryCounts.nearest ),
                static_cast<double>( queryCounts.direct ), static_cast<double>( queryCounts.missing ),
                static_cast<double>( queryCounts.fallback ), static_cast<double>( queryCounts.measured ),
                static_cast<double>( queryCounts.inferred ), static_cast<double>( queryCounts.unknownSupport ) };
            queryCountsPublisher->publish( queryMessage );
        }

        // publishers.foothold_plan.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double footholdPlanClockTime = get_clock()->now().seconds();
        if ( !( footholdPlanFps > 0.0 && footholdPlanClockTime >= lastFootholdPlanMessageTime && footholdPlanClockTime - lastFootholdPlanMessageTime < 1.0 / footholdPlanFps ) )
        {
            lastFootholdPlanMessageTime = footholdPlanClockTime;
            footholdPlanPublisher->publish( plan );
        }
    }
}


RCLCPP_COMPONENTS_REGISTER_NODE( locomotion_reference::FootholdPlanner )
