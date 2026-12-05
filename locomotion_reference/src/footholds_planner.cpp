/**
 * This node plans where each foot lands at its next touchdown.
 *
 * Subscribes
 *   /gait_scheduler/gait_schedule              traversability_aware_legged_interfaces/GaitSchedule   when each foot lands
 *   /state_estimation/odom                     nav_msgs/Odometry      base pose (odom frame) and twist (base frame)
 *   /cmd_vel                                   geometry_msgs/Twist    commanded base velocity (body frame)
 *   /elevation_mapping_node/elevation_map_raw  grid_map_msgs/GridMap  terrain height, variance, traversability (odom frame)
 * Publishes
 *   /footholds_planner/footholds  std_msgs/Float64MultiArray  next touchdown point of each leg, odom frame, m:
 *                                 [ FL x, y, z,  FR x, y, z,  RL x, y, z,  RR x, y, z ]  (12 values)
 *
 * Each planning step:
 *   1. RaibertHeuristics: nominal foothold per leg from the base state, the commanded twist and the stance duration
 *   2. FootholdSelector:  moves each nominal foothold to the best nearby spot on the TerrainMap and sets its height
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "locomotion_reference/Constants.h"
#include "locomotion_reference/GaitScheduleLookup.hpp"
#include "locomotion_reference/Types.h"
#include "locomotion_reference/footholds_planner/FootholdSelector.h"
#include "locomotion_reference/footholds_planner/RaibertHeuristics.h"
#include "locomotion_reference/footholds_planner/TerrainMap.h"

using traversability_aware_legged_interfaces::msg::GaitSchedule;
using locomotion_reference::BaseState;
using locomotion_reference::FootholdResult;
using locomotion_reference::FootholdSelector;
using locomotion_reference::FootholdSelectorParameters;
using locomotion_reference::NUM_LEGS;
using locomotion_reference::RaibertHeuristics;
using locomotion_reference::RaibertParameters;
using locomotion_reference::TerrainMap;
using locomotion_reference::Twist;


/**
 * Convert elevation_mapping_cupy's grid map into the ROS-free TerrainMap (from TerrainMapReceiver::convert).
 *
 * grid_map: index ( 0, 0 ) of the unwrapped map is its maximum x, maximum y corner, and the data matrices are a
 * circular buffer starting at getStartIndex(). getPosition( buffer index ) accounts for both, so every cell is placed
 * by its centre: TerrainMap row i = ( x - x_min ) / resolution, column j = ( y - y_min ) / resolution, with
 * ( x_min, y_min ) the centre of the minimum corner cell. Missing variance / traversability layers stay empty (0 x 0),
 * which TerrainMap reads as "no layer".
 */
TerrainMap convertGridMapToTerrainMap( const grid_map::GridMap & gridMap )
{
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
    if( hasVariance ){ variance.setConstant( rows, cols, nan ); }
    if( hasTraversability ){ traversability.setConstant( rows, cols, nan ); }

    const grid_map::Matrix & elevationData      = gridMap.get( "elevation" );
    const grid_map::Matrix * varianceData       = hasVariance ? &gridMap.get( "variance" ) : nullptr;
    const grid_map::Matrix * traversabilityData = hasTraversability ? &gridMap.get( "traversability" ) : nullptr;

    for( int r = 0; r < rows; ++r ){
        for( int c = 0; c < cols; ++c ){
            grid_map::Position position;
            if( !gridMap.getPosition( grid_map::Index( r, c ), position ) ){ continue; }

            const long i = std::lround( ( position.x() - origin.x() ) / resolution );
            const long j = std::lround( ( position.y() - origin.y() ) / resolution );
            if( i < 0 || i >= rows || j < 0 || j >= cols ){ continue; }

            elevation( i, j ) = elevationData( r, c );
            if( varianceData != nullptr ){ variance( i, j ) = ( *varianceData )( r, c ); }
            if( traversabilityData != nullptr ){ traversability( i, j ) = ( *traversabilityData )( r, c ); }
        }
    }

    return TerrainMap( origin, resolution, elevation, variance, traversability );
}


class FootholdsPlanner : public rclcpp::Node{
  public:
    FootholdsPlanner() : Node( "footholds_planner" ){
        RCLCPP_INFO( get_logger(), "footholds_planner started" );

        // Load the parameters (footholds.yaml and geometry.yaml)
        planningPeriod     = declare_parameter( "planning_period", 0.01 );
        velocityFilterTime = declare_parameter( "raibert.velocity_filter_time", 0.5 );

        // How old an input may be before it counts as lost, s
        inputTimeout   = declare_parameter( "input_timeout", 0.1 );     // gait schedule and odometry: stop publishing
        cmdVelTimeout  = declare_parameter( "cmd_vel_timeout", 0.5 );   // commanded twist: fall back to standing still
        terrainTimeout = declare_parameter( "terrain_timeout", 2.0 );   // elevation map: fall back to flat ground

        const std::string gaitScheduleTopic = declare_parameter( "gait_schedule_topic", std::string( "/gait_scheduler/gait_schedule" ) );
        const std::string odometryTopic     = declare_parameter( "odometry_topic", std::string( "/state_estimation/odom" ) );
        const std::string cmdVelTopic       = declare_parameter( "cmd_vel_topic", std::string( "/cmd_vel" ) );
        const std::string terrainTopic      = declare_parameter( "terrain_topic", std::string( "/elevation_mapping_node/elevation_map_raw" ) );
        const std::string footholdsTopic    = declare_parameter( "footholds_topic", std::string( "/footholds_planner/footholds" ) );

        // Raibert heuristic: hip (nominal foot) offsets relative to the body center, and the nominal body height
        RaibertParameters raibertParameters;
        const std::array<std::string, NUM_LEGS> legNames = { "front_left", "front_right", "rear_left", "rear_right" };
        for( int leg = 0; leg < NUM_LEGS; ++leg ){
            const std::vector<double> offset = declare_parameter<std::vector<double>>(
                "geometry.nominal_foot_offsets." + legNames[ leg ], std::vector<double>() );
            if( offset.size() != 2 ){
                throw std::invalid_argument( "geometry.nominal_foot_offsets." + legNames[ leg ] + " must be [x, y]; is geometry.yaml loaded?" );
            }
            raibertParameters.hipOffsets[ leg ] = Eigen::Vector2d( offset[ 0 ], offset[ 1 ] );
        }
        raibertParameters.nominalHeight = declare_parameter( "raibert.nominal_height", 0.35 );
        nominalHeight                   = raibertParameters.nominalHeight;

        // Foothold selector: the defaults are FootholdSelectorParameters' own
        FootholdSelectorParameters selectorParameters;
        selectorParameters.searchRadius         = declare_parameter( "selector.search_radius",          selectorParameters.searchRadius );
        selectorParameters.distanceWeight       = declare_parameter( "selector.distance_weight",        selectorParameters.distanceWeight );
        selectorParameters.stickinessWeight     = declare_parameter( "selector.stickiness_weight",      selectorParameters.stickinessWeight );
        selectorParameters.edgeRadius           = declare_parameter( "selector.edge_radius",            selectorParameters.edgeRadius );
        selectorParameters.edgeSpreadThreshold  = declare_parameter( "selector.edge_spread_threshold",  selectorParameters.edgeSpreadThreshold );
        selectorParameters.edgeWeight           = declare_parameter( "selector.edge_weight",            selectorParameters.edgeWeight );
        selectorParameters.traversabilityWeight = declare_parameter( "selector.traversability_weight",  selectorParameters.traversabilityWeight );
        selectorParameters.varianceWeight       = declare_parameter( "selector.variance_weight",        selectorParameters.varianceWeight );
        selectorParameters.footHeightOffset     = declare_parameter( "selector.foot_height_offset",     selectorParameters.footHeightOffset );

        // Core objects (ROS-free)
        raibertHeuristics = std::make_unique<RaibertHeuristics>( raibertParameters );
        footholdSelector  = std::make_unique<FootholdSelector>( selectorParameters );
        terrain           = std::make_shared<const TerrainMap>();     // empty until the first map arrives
        emptyTerrain      = terrain;

        // Subscriptions: each callback only stores the latest input and when it arrived; the timer does the planning
        gaitScheduleSubscription = create_subscription<GaitSchedule>( gaitScheduleTopic, rclcpp::QoS( 1 ).reliable(),
            [ this ]( const GaitSchedule::SharedPtr msg ){ latestGaitSchedule = msg; gaitScheduleTime = now(); } );
        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odometryTopic, rclcpp::QoS( 1 ).reliable(),
            [ this ]( const nav_msgs::msg::Odometry::SharedPtr msg ){ latestOdometry = msg; odometryTime = now(); } );
        cmdVelSubscription = create_subscription<geometry_msgs::msg::Twist>( cmdVelTopic, rclcpp::QoS( 10 ).reliable(),
            [ this ]( const geometry_msgs::msg::Twist::SharedPtr msg ){ latestCmdVel = msg; cmdVelTime = now(); } );
        terrainSubscription = create_subscription<grid_map_msgs::msg::GridMap>( terrainTopic, rclcpp::QoS( 1 ),
            [ this ]( const grid_map_msgs::msg::GridMap::SharedPtr msg ){ terrainCallback( msg ); } );

        // Publisher of the footholds: reliable with depth 1, since only the latest plan matters
        footholdsPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( footholdsTopic, rclcpp::QoS( 1 ).reliable() );

        // Timer on the node clock, so it follows sim time
        timer = rclcpp::create_timer( this, get_clock(), rclcpp::Duration::from_seconds( planningPeriod ), [ this ]{
            onTimer();
        } );
    }

  private:
    // parameters
    double planningPeriod;
    double velocityFilterTime;
    double nominalHeight;
    double inputTimeout;
    double cmdVelTimeout;
    double terrainTimeout;

    // core objects
    std::unique_ptr<RaibertHeuristics> raibertHeuristics;
    std::unique_ptr<FootholdSelector>  footholdSelector;
    std::shared_ptr<const TerrainMap>  terrain;
    std::shared_ptr<const TerrainMap>  emptyTerrain;     // used while the map is stale

    // latest inputs (nullptr until the first message arrives) and when each arrived (node clock)
    GaitSchedule::SharedPtr              latestGaitSchedule;
    nav_msgs::msg::Odometry::SharedPtr   latestOdometry;
    geometry_msgs::msg::Twist::SharedPtr latestCmdVel;
    rclcpp::Time gaitScheduleTime{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time odometryTime{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time cmdVelTime{ 0, 0, RCL_ROS_TIME };
    rclcpp::Time terrainTime{ 0, 0, RCL_ROS_TIME };
    bool         hasWarnedTerrainFrame = false;

    // planning state
    Eigen::Vector3d                                    filteredBaseVelocity = Eigen::Vector3d::Zero();   // odom frame, horizontal
    std::array<std::optional<Eigen::Vector2d>, NUM_LEGS> previousSelections;                             // reset while a leg is in stance
    std::array<FootholdResult, NUM_LEGS>               latestFootholds;                                   // odom frame

    rclcpp::Subscription<GaitSchedule>::SharedPtr                gaitScheduleSubscription;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr     odometrySubscription;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr   cmdVelSubscription;
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr terrainSubscription;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr footholdsPublisher;
    rclcpp::TimerBase::SharedPtr                                 timer;


    void terrainCallback( const grid_map_msgs::msg::GridMap::SharedPtr msg ){
        // only the layers the selector uses; fromMessage also undoes the message's circular buffer offset
        grid_map::GridMap gridMap;
        if( !grid_map::GridMapRosConverter::fromMessage( *msg, gridMap, { "elevation", "variance", "traversability" }, false, false ) ){
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "Could not convert the terrain GridMap message" );
            return;
        }
        if( !gridMap.exists( "elevation" ) ){
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "The terrain GridMap has no 'elevation' layer; it is ignored" );
            return;
        }

        // The footholds are placed on the map in the odometry's frame, so the two must be the same frame. The names
        // agreeing is necessary, not sufficient: elevation mapping's odom -> base TF must also come from the same source
        // as the odometry topic (ground truth vs the state estimator), or footholds land on the wrong part of the map.
        if( latestOdometry && msg->header.frame_id != latestOdometry->header.frame_id && !hasWarnedTerrainFrame ){
            RCLCPP_WARN( get_logger(), "Terrain map frame '%s' differs from the odometry frame '%s'; footholds will be placed "
                         "as if they were the same", msg->header.frame_id.c_str(), latestOdometry->header.frame_id.c_str() );
            hasWarnedTerrainFrame = true;
        }

        terrain     = std::make_shared<const TerrainMap>( convertGridMapToTerrainMap( gridMap ) );
        terrainTime = now();
    }


    /**
     * @return Age of an input that arrived at the given time, s; infinite when it never arrived.
     */
    double computeAge( const rclcpp::Time & arrival ) const{
        return arrival.nanoseconds() == 0 ? std::numeric_limits<double>::infinity() : ( now() - arrival ).seconds();
    }


    void onTimer(){
        // Wait until the gait schedule and the base state have arrived (no /cmd_vel yet means stand still)
        if( !latestGaitSchedule || !latestOdometry || latestGaitSchedule->contacts.empty() ){
            RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 2000, "Waiting for %s%s",
                latestGaitSchedule ? "" : "the gait schedule ", latestOdometry ? "" : "the odometry" );
            return;
        }

        // Stop publishing when the schedule or the odometry is lost: footholds from a frozen base pose are wrong, and
        // downstream nodes stop too once the footholds go stale
        const double gaitScheduleAge = computeAge( gaitScheduleTime );
        const double odometryAge     = computeAge( odometryTime );
        if( gaitScheduleAge > inputTimeout || odometryAge > inputTimeout ){
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Input lost, not publishing footholds: gait schedule %.3f s old, "
                                  "odometry %.3f s old (input_timeout %.3f s)", gaitScheduleAge, odometryAge, inputTimeout );
            return;
        }

        // A stale map is treated as no map (flat ground at the fallback height)
        const bool                        isTerrainFresh = computeAge( terrainTime ) <= terrainTimeout;
        const TerrainMap &                currentTerrain = isTerrainFresh ? *terrain : *emptyTerrain;

        // Base state, odom frame: the estimator's twist is in the base frame, so rotate it into the odom frame
        const BaseState baseState = convertOdometryToBaseState( *latestOdometry );

        // Low-pass the horizontal base velocity (Raibert feedback term): v_f += min( dt / tau, 1 ) ( v_h - v_f )
        const Eigen::Vector3d horizontalVelocity( baseState.v.x(), baseState.v.y(), 0.0 );
        filteredBaseVelocity += std::min( planningPeriod / velocityFilterTime, 1.0 ) * ( horizontalVelocity - filteredBaseVelocity );

        // Commanded twist, body frame; a stale command means stand still
        Twist targetTwist;
        if( latestCmdVel && computeAge( cmdVelTime ) <= cmdVelTimeout ){
            targetTwist.v = Eigen::Vector3d( latestCmdVel->linear.x, latestCmdVel->linear.y, latestCmdVel->linear.z );
            targetTwist.w = Eigen::Vector3d( latestCmdVel->angular.x, latestCmdVel->angular.y, latestCmdVel->angular.z );
        }

        // 1. Nominal footholds (Raibert), in the level heading frame: a roll or pitch would tilt body-frame footholds
        //    sideways and into the ground. The commanded twist is in the body frame, which matches the heading frame on
        //    level ground.
        const Eigen::Matrix3d R   = baseState.q.toRotationMatrix();
        const double          yaw = std::atan2( R( 1, 0 ), R( 0, 0 ) );

        BaseState headingBaseState;
        headingBaseState.p = baseState.p;
        headingBaseState.q = Eigen::Quaterniond( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) );
        headingBaseState.v = filteredBaseVelocity;

        const std::array<Eigen::Vector3d, NUM_LEGS> footholdsInHeading = raibertHeuristics->getOptimalFootPlacement(
            targetTwist, headingBaseState, computeStanceDuration( *latestGaitSchedule ) );

        // 2. Move each nominal foothold onto the terrain. Stickiness only applies during swing, so a foothold chosen at
        //    lift-off does not jump around while the foot is in the air.
        // contacts at the current time (the same lookup as swing_leg_controller, so both agree on which legs swing)
        const uint8_t currentContacts = locomotion_reference::computeContactsAt( *latestGaitSchedule, now().seconds() );
        const double  fallbackHeight  = baseState.p.z() - nominalHeight;     // flat ground below the base when the map has no data

        for( int leg = 0; leg < NUM_LEGS; ++leg ){
            const bool isInStance = locomotion_reference::isLegInStance( currentContacts, leg );
            if( isInStance ){
                previousSelections[ leg ].reset();
            }

            const Eigen::Vector3d nominal = headingBaseState.p + headingBaseState.q * footholdsInHeading[ leg ];
            latestFootholds[ leg ]        = footholdSelector->selectFoothold( nominal.head<2>(), currentTerrain, previousSelections[ leg ], fallbackHeight );

            if( !isInStance ){
                previousSelections[ leg ] = latestFootholds[ leg ].position.head<2>();
            }
        }

        RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 1000, "FL foothold ( %.3f, %.3f, %.3f )%s",
            latestFootholds[ 0 ].position.x(), latestFootholds[ 0 ].position.y(), latestFootholds[ 0 ].position.z(),
            latestFootholds[ 0 ].isFromMap ? "" : " (no terrain data)" );

        // 3. Publish: a 4 x 3 table, row = leg (FL FR RL RR), column = x y z, flattened row by row
        std_msgs::msg::Float64MultiArray footholdsMsg;
        footholdsMsg.layout.dim.resize( 2 );
        footholdsMsg.layout.dim[ 0 ].label  = "legs";
        footholdsMsg.layout.dim[ 0 ].size   = NUM_LEGS;
        footholdsMsg.layout.dim[ 0 ].stride = NUM_LEGS * 3;
        footholdsMsg.layout.dim[ 1 ].label  = "xyz";
        footholdsMsg.layout.dim[ 1 ].size   = 3;
        footholdsMsg.layout.dim[ 1 ].stride = 3;

        footholdsMsg.data.reserve( NUM_LEGS * 3 );
        for( int leg = 0; leg < NUM_LEGS; ++leg ){
            footholdsMsg.data.push_back( latestFootholds[ leg ].position.x() );
            footholdsMsg.data.push_back( latestFootholds[ leg ].position.y() );
            footholdsMsg.data.push_back( latestFootholds[ leg ].position.z() );
        }
        footholdsPublisher->publish( footholdsMsg );
    }


    static BaseState convertOdometryToBaseState( const nav_msgs::msg::Odometry & message ){
        BaseState state;
        state.p = Eigen::Vector3d( message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z );
        state.q = Eigen::Quaterniond( message.pose.pose.orientation.w,     // Eigen takes w first
                                      message.pose.pose.orientation.x,
                                      message.pose.pose.orientation.y,
                                      message.pose.pose.orientation.z );

        const Eigen::Vector3d linearVelocityBody( message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.linear.z );
        const Eigen::Vector3d angularVelocityBody( message.twist.twist.angular.x, message.twist.twist.angular.y, message.twist.twist.angular.z );
        state.v = state.q * linearVelocityBody;
        state.w = state.q * angularVelocityBody;

        return state;
    }


    /**
     * Stance duration from the schedule. In a trot (duty factor 0.5) every phase is one stance, so it is the time between
     * two consecutive switches: event_times[ 1 ] and [ 2 ] (event_times[ 0 ] is the stamp, inside a phase). With fewer
     * events the horizon (one period) holds two phases.
     */
    static double computeStanceDuration( const GaitSchedule & schedule ){
        if( schedule.event_times.size() >= 3 ){
            return schedule.event_times[ 2 ] - schedule.event_times[ 1 ];
        }
        return schedule.horizon / 2.0;
    }
};


int main( int argc, char ** argv )
{
    rclcpp::init( argc, argv );
    rclcpp::spin( std::make_shared<FootholdsPlanner>() );  // Block until Ctrl+C
    rclcpp::shutdown();
    return 0;
}
