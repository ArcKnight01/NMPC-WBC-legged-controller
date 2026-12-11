#pragma once
#include <limits>
#include <array>
#include <memory>
#include <optional>
#include <string>

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/foothold_plan.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/foothold_planner/FootholdSelector.hpp"
#include "locomotion_reference/foothold_planner/RaibertHeuristics.hpp"
#include "locomotion_reference/foothold_planner/TerrainMap.hpp"


namespace locomotion_reference
{

    /**
     * This node plans where each foot lands at its next touchdown.
     *
     * Subscribes
     *   gait_scheduler/gait_schedule              traversability_aware_legged_interfaces/GaitSchedule   when each foot lands
     *   state_estimation/odom                     nav_msgs/Odometry      base pose (odom frame) and twist (base frame)
     *   cmd_vel                                   geometry_msgs/Twist    commanded base velocity (body frame)
     *   elevation_mapping_node/elevation_map_raw  grid_map_msgs/GridMap  terrain height, variance, traversability (odom frame)
     * Publishes
     *   ~/footholds ( /foothold_planner/footholds )  std_msgs/Float64MultiArray  next touchdown point of each leg, odom frame, m:
     *                                 [ FL x, y, z,  FR x, y, z,  RL x, y, z,  RR x, y, z ]  (12 values)
     *   ~/foothold_plan ( /foothold_planner/foothold_plan )  traversability_aware_legged_interfaces/FootholdPlan  per leg
     *                                 (FL FR RL RR): touchdown position, terrain surface normal and validity, odom frame,
     *                                 stamped when computed
     *
     * Each planning step:
     *   1. RaibertHeuristics: nominal foothold per leg from the base state, the commanded twist and the stance duration
     *   2. FootholdSelector:  moves each nominal foothold to the best nearby spot on the TerrainMap and sets its height
     *                         and terrain normal
     */
    class FootholdPlanner : public rclcpp::Node
    {
        public:
            /**
             * Load the parameters, build the core objects, and create the subscriptions, the publishers and the timer.
             *
             * @param options  Node options; a component container passes its own.
             * @throws std::invalid_argument when a geometry.nominal_foot_offsets entry is not [x, y].
             */
            explicit FootholdPlanner( const rclcpp::NodeOptions & options );

        private:
        std::string traversabilityLayer;

            // parameters
            double planningPeriod;
            double velocityFilterTime;
            double nominalHeight;
            double inputTimeout;
            double clockSkewTolerance;
            double cmdVelTimeout;
            double terrainTimeout;

            // core objects
            std::unique_ptr<RaibertHeuristics> raibertHeuristics;
            std::unique_ptr<FootholdSelector>  footholdSelector;
            FootholdSelectorParameters         selectorParameters;     // selector.* ; the weights are live-tunable
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr tuningCallbackHandle;
            std::shared_ptr<const TerrainMap>  terrain;
            std::shared_ptr<const TerrainMap>  emptyTerrain;     // used while the map is stale

            // latest inputs, converted (nothing until the first message arrives), and when each arrived (node clock)
            std::optional<ContactSchedule> latestGaitSchedule;
            std::optional<BaseState>       latestOdometry;       // odom frame
            std::optional<Twist>           latestCmdVel;         // body frame
            std::string                    odometryFrameId;
            rclcpp::Time gaitScheduleTime{ 0, 0, RCL_ROS_TIME };
            rclcpp::Time odometryTime{ 0, 0, RCL_ROS_TIME };
            rclcpp::Time cmdVelTime{ 0, 0, RCL_ROS_TIME };
            rclcpp::Time terrainTime{ 0, 0, RCL_ROS_TIME };
            std_msgs::msg::Header                                                    terrainHeader;   // header of the map in use; copied into the plan
            traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr gaitRecord;      // last valid schedule; its session, revision and phases go into the plan

            // planning state
            Eigen::Vector3d                                    filteredBaseVelocity = Eigen::Vector3d::Zero();   // odom frame, horizontal
            std::array<std::optional<Eigen::Vector2d>, NUM_LEGS> previousSelections;                             // reset while a leg is in stance
            std::array<FootholdResult, NUM_LEGS>               latestFootholds;                                   // odom frame
            std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> plantedFootholds;                               // odom frame; the foothold each leg last landed on (none before its first swing)
            std::array<bool, NUM_LEGS>                         wasInStance = { true, true, true, true };           // contacts at the previous planning tick
            double swingApexMinimumHeight = 0.0;     // m, h_min (swing_apex.minimum_height)
            double swingApexMaximumHeight = 0.0;     // m, h_max (swing_apex.maximum_height)
            double swingApexClearance     = 0.0;     // m, d_c (swing_apex.clearance)
            double footHeightOffset       = 0.0;     // m, delta (selector.foot_height_offset)

            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                                   odometrySubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr                                 cmdVelSubscription;
            rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr                               terrainSubscription;
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr                             footholdsPublisher;
            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::FootholdPlan>::SharedPtr    footholdPlanPublisher;
            double footholdsFps = 0.0;    // publishers.footholds.fps, Hz; 0: every message
            double lastFootholdsMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            double footholdPlanFps = 0.0;    // publishers.foothold_plan.fps, Hz; 0: every message
            double lastFootholdPlanMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            rclcpp::TimerBase::SharedPtr                                                               planningTimer;

            /**
             * Store the latest gait schedule and when it arrived.
             *
             * @param message  Gait schedule from gait_scheduler.
             */
            void gaitScheduleCallback( const traversability_aware_legged_interfaces::msg::GaitSchedule::SharedPtr message );

            /**
             * Store the latest base state (odom frame), its frame name and when it arrived.
             *
             * @param message  Odometry: pose in the odom frame, twist in the base frame.
             */
            void odometryCallback( const nav_msgs::msg::Odometry::SharedPtr message );

            /**
             * Store the latest commanded twist (body frame) and when it arrived.
             *
             * @param message  Commanded base twist.
             */
            void cmdVelCallback( const geometry_msgs::msg::Twist::SharedPtr message );

            /**
             * Convert the elevation map into a TerrainMap and store it with its arrival time; warn once when its frame
             * differs from the odometry frame.
             *
             * @param message  Elevation map with an "elevation" layer, odom frame.
             */
            void terrainCallback( const grid_map_msgs::msg::GridMap::SharedPtr message );

            /**
             * Plan and publish the footholds of all four legs from the latest inputs, then the foothold plan with their
             * terrain normals and validity.
             */
            void planningTimerCallback();

            /**
             * Compute the age of an input.
             *
             * @param arrival  Arrival time on the node clock; zero when it never arrived.
             * @return         Age, s; infinite when it never arrived.
             */
            double computeAge( const rclcpp::Time & arrival ) const;
    };
}
