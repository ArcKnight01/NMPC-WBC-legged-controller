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
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traversability_aware_legged_interfaces/msg/foothold_plan.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/Constants.hpp"
#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/foothold_planner/FootholdSelector.hpp"
#include "locomotion_reference/foothold_planner/GroundPrior.hpp"
#include "locomotion_reference/foothold_planner/RaibertHeuristics.hpp"
#include "locomotion_reference/foothold_planner/TerrainMap.hpp"
#include "locomotion_reference/swing_leg_controller/RobotKinematics.hpp"


namespace locomotion_reference
{

    /**
     * Implements the foothold_planner node: plans where each foot lands at its next touchdown and the swing apex to it.
     *
     * Callbacks only store the latest inputs; the planning timer (node clock) does all the work. All callbacks run on
     * one single-threaded executor, so the stored state needs no lock.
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
     *
     * @see design.md
     * @see ../../../pseudocode/FootholdPlanner.md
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

            /// Name of the grid map layer read as the traversability score (traversability_layer).
            std::string traversabilityLayer;
            std::string elevationLayer;   // elevation_layer: the grid map layer read as the height, m
            std::string inferredLayer;    // Optional inference mask for diagnostic queries.
            std::string varianceLayer;    // variance_layer: the grid map layer read as the height variance, m^2

            // parameters
            /// Time between planning steps, s: 1 / update_rate, or the deprecated planning_period.
            double planningPeriod;

            /// Time constant tau of the low-pass filter on the base velocity (raibert.velocity_filter_time), s.
            double velocityFilterTime;

            /// Nominal body height h (raibert.nominal_height), m; sets the flat-ground fallback height p_z - h.
            double nominalHeight;

            /// Age of the gait schedule or odometry after which no footholds are published (input_timeout), s.
            double inputTimeout;

            /// How far an input stamp may lie after the node clock and still count as fresh (clock_skew_tolerance), s.
            double clockSkewTolerance;

            /// Age of the commanded twist after which the plan is for standing still (cmd_vel_timeout), s.
            double cmdVelTimeout;

            /// Age of the elevation map after which the plan is on flat ground (terrain_timeout), s.
            double terrainTimeout;

            // core objects
            /// Nominal (Raibert) foothold of every leg.
            std::unique_ptr<RaibertHeuristics> raibertHeuristics;

            /// Moves each nominal foothold onto the terrain; rebuilt when a selector weight is tuned live.
            std::unique_ptr<FootholdSelector>  footholdSelector;

            /// Selector parameters (selector.*); the weights are live-tunable.
            FootholdSelectorParameters         selectorParameters;

            /// Handle that keeps the live selector-weight tuning callback registered.
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr tuningCallbackHandle;

            /// Latest converted elevation map, odom frame; the empty map until a valid map arrives.
            std::shared_ptr<const TerrainMap>  terrain;

            /// Empty map, used while the map is stale, from another frame, or failed to convert.
            std::shared_ptr<const TerrainMap>  emptyTerrain;

            // latest inputs, converted (nothing until the first message arrives), and their times: header stamps, except
            // cmd_vel, which has no header and uses its node-clock arrival
            /// Latest valid gait schedule; reset when an invalid schedule arrives.
            std::optional<ContactSchedule> latestGaitSchedule;

            /// Latest base state, odom frame.
            std::optional<BaseState>       latestOdometry;

            /// Latest commanded twist, body frame.
            std::optional<Twist>           latestCmdVel;

            /// Frame of the latest odometry; the map must share it and the plan is stamped in it.
            std::string                    odometryFrameId;

            /// Header stamp of the latest valid gait schedule; zero until one arrives.
            rclcpp::Time gaitScheduleTime{ 0, 0, RCL_ROS_TIME };

            /// Header stamp of the latest odometry; zero until one arrives.
            rclcpp::Time odometryTime{ 0, 0, RCL_ROS_TIME };

            /// Node-clock arrival time of the latest commanded twist; zero until one arrives.
            rclcpp::Time cmdVelTime{ 0, 0, RCL_ROS_TIME };

            /// Header stamp of the map in use; zero until one arrives.
            rclcpp::Time terrainTime{ 0, 0, RCL_ROS_TIME };

            /// Header of the map in use; copied into the plan.
            std_msgs::msg::Header                                                    terrainHeader;

            /// Last valid schedule; its session, revision and phases go into the plan.
            traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr gaitRecord;

            // planning state
            /// Low-pass filtered horizontal base velocity v_f, m/s, odom frame.
            Eigen::Vector3d                                    filteredBaseVelocity = Eigen::Vector3d::Zero();

            /// Last tick's selection of each leg during swing, m, odom x, y; reset while a leg is in stance.
            std::array<std::optional<Eigen::Vector2d>, NUM_LEGS> previousSelections;

            /// Chosen foothold of each leg at the latest planning tick, odom frame.
            std::array<FootholdResult, NUM_LEGS>               latestFootholds;

            /// The foothold each leg last landed on, m, odom frame (none before its first swing).
            std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> plantedFootholds;

            /// Stance of each leg at the previous planning tick.
            std::array<bool, NUM_LEGS>                         wasInStance = { true, true, true, true };

            // stance-foot ground prior (ground_prior.*, alg:lr-foot-ground-prior); only used when groundPriorParameters.enabled
            /// The ground prior tuning.
            GroundPriorParameters                                groundPriorParameters;

            /// Foot forward kinematics from the URDF; built only when the prior is enabled.
            std::unique_ptr<RobotKinematics>                     robotKinematics;

            /// The 12 joint names (joints), FL FR RL RR, hip thigh calf; the order of measuredJointPositions.
            std::array<std::string, NUM_JOINTS>                  jointNames;

            /// Latest complete measured joint angles, rad, joints order; none before the first.
            std::optional<JointVector>                           measuredJointPositions;

            /// p_k^contact: foot frame position of each leg at its latest stance tick, m, odom frame (forward kinematics + odometry).
            std::array<std::optional<Eigen::Vector3d>, NUM_LEGS> touchdownFootPositions;

            /// t_k^td: the latest planning time each leg was in stance, s.
            std::array<std::optional<double>, NUM_LEGS>          touchdownTimes;

            /// Subscription to the measured joint states (ground prior only).
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscription;

            /// Swing apex h_min (swing_apex.minimum_height), m.
            double swingApexMinimumHeight = 0.0;

            /// Swing apex h_max (swing_apex.maximum_height), m.
            double swingApexMaximumHeight = 0.0;

            /// Swing apex clearance d_c (swing_apex.clearance), m.
            double swingApexClearance     = 0.0;

            /// Foot height offset delta (selector.foot_height_offset), m.
            double footHeightOffset       = 0.0;

            /// Subscription to the gait schedule.
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;

            /// Subscription to the odometry.
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                                   odometrySubscription;

            /// Subscription to the commanded twist.
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr                                 cmdVelSubscription;

            /// Subscription to the elevation map.
            rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr                               terrainSubscription;

            /// Publisher of the footholds table (12 values, odom frame).
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr                             footholdsPublisher;

            /// Optional publisher of per-planning-tick candidate query counts.
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr queryCountsPublisher;

            /// Publisher of the foothold plan.
            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::FootholdPlan>::SharedPtr    footholdPlanPublisher;

            /// Most footholds messages per second (publishers.footholds.fps), Hz; 0 publishes every message.
            double footholdsFps = 0.0;

            /// Node-clock time of the last published footholds message, s.
            double lastFootholdsMessageTime = -std::numeric_limits<double>::infinity();

            /// Most foothold plan messages per second (publishers.foothold_plan.fps), Hz; 0 publishes every message.
            double footholdPlanFps = 0.0;

            /// Node-clock time of the last published foothold plan, s.
            double lastFootholdPlanMessageTime = -std::numeric_limits<double>::infinity();

            /// Timer that runs a planning step every planningPeriod, on the node clock.
            rclcpp::TimerBase::SharedPtr                                                               planningTimer;

            /**
             * Store the latest gait schedule and its header stamp; an invalid schedule (no session, no contacts, or
             * phase_ids / event_times of another length) clears the stored one.
             *
             * @param message  Gait schedule from gait_scheduler.
             */
            void gaitScheduleCallback( const traversability_aware_legged_interfaces::msg::GaitSchedule::SharedPtr message );

            /**
             * Store the latest base state (odom frame), its frame name and its header stamp.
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
             * Convert the elevation map into a TerrainMap and store it with its header; a message that fails to convert,
             * lacks the "elevation" layer, or lacks a configured non-default score layer leaves the empty map in use. The
             * frame is compared with the odometry frame at planning time.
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
             * Compute the age of an input against the node clock.
             *
             * @param arrival  The input's time: its header stamp (schedule, odometry, map) or its node-clock arrival
             *                 (cmd_vel); zero when it never arrived.
             * @return         Age, s; negative for a stamp after the node clock; infinite when it never arrived.
             */
            double computeAge( const rclcpp::Time & arrival ) const;


            /**
             * Store the measured joint angles (ground prior only).
             *
             * @param message  Joint states, any order; matched by name.
             */
            void jointStatesCallback( const sensor_msgs::msg::JointState::SharedPtr message );
    };
}
