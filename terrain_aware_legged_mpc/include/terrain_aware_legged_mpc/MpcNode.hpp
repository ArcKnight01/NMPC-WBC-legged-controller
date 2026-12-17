/**
 * @file MpcNode.hpp
 * @brief Declaration of the ROS 2 MPC component.
 */

#ifndef TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_
#define TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_

#include <limits>
#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_core/initialization/Initializer.h>
#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_msgs/msg/mode_schedule.hpp>
#include <ocs2_msgs/msg/mpc_flattened_controller.hpp>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_sqp/SqpMpc.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <traversability_aware_legged_interfaces/msg/foothold_plan.hpp>
#include <traversability_aware_legged_interfaces/msg/gait_schedule.hpp>

#include "locomotion_reference/foothold_planner/TerrainMap.hpp"

#include "terrain_aware_legged_mpc/MpcSolver.hpp"
#include "terrain_aware_legged_mpc/OptimalControlProblem.hpp"
#include "terrain_aware_legged_mpc/ReferenceManager.hpp"

namespace terrain_aware_legged_mpc{

    /**
     * Implements the ROS 2 MPC component: converts the measured state, command, contact schedule and terrain inputs into
     * the OCS2 observation and references, runs the SQP MPC on a wall timer and publishes the solved policy.
     *
     * The robot model, the optimal control problem, the solver and every design selection are built once in the
     * constructor; every parameter is read only there. The callbacks only store the newest messages, and mpcUpdate checks
     * their frames and source-stamp freshness at each tick. A new gait session or revision and a backward jump of the node
     * clock reset the solve state and increment the reset epoch published with the policy. Positions and orientations are
     * in odom_frame (W); times are in seconds.
     *
     * @see ../../pseudocode/mpc_pseudo.md
     */
    class MpcNode : public rclcpp::Node{
        public:

            /**
             * Read the parameters, build the robot model, the optimal control problem and the SQP solver, then create the
             * subscriptions, the policy publisher and the solve timer.
             *
             * @param options  Node options (parameter overrides, intra-process settings).
             * @throws std::invalid_argument  if a selector or a parameter value is invalid or a required commissioning value is missing.
             */
            explicit MpcNode( const rclcpp::NodeOptions& options );

        private:

            /**
             * Store the newest odometry message; it is checked and used at the next solve.
             *
             * @param message  Base odometry in odom_frame.
             */
            void odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message );

            /**
             * Store the newest joint state that holds every model joint, and keep the stamp-ordered history of the last
             * input_timeout seconds when observation_matching is stamp_matched; a message missing a model joint is dropped.
             *
             * @param message  Joint state message, joints in any order.
             */
            void jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message );

            /**
             * Store the commanded twist and its receipt time on the node clock (a Twist carries no stamp).
             *
             * @param message  Commanded twist.
             */
            void cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr message );

            /**
             * Store the elevation map as the terrain preview with its source stamp, after checking its frame, resolution and
             * elevation layout; an inconsistent message clears the preview.
             *
             * @param message  Elevation map in odom_frame with an elevation layer.
             */
            void terrainPreviewCallback( grid_map_msgs::msg::GridMap::ConstSharedPtr message );

            // Contact schedule: the constructor subscribes gaitScheduleCallback (option A) unless contact_schedule_source is
            // ocs2_gait_schedule (option C, template read from gait_file, no subscription); the option B subscription that
            // would call modeScheduleCallback is commented out
            /**
             * Validate a gait schedule, reset the solve state on a new gait session or revision, and merge it into the
             * stored planned contact schedule (contact schedule option A).
             *
             * @param message  Gait schedule with session, revision, event times, contact modes and phase ids.
             */
            void gaitScheduleCallback( traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr message );

            /**
             * Store an OCS2 mode schedule as the gait template (contact schedule option B).
             *
             * @param message  OCS2 mode schedule (event times and mode sequence).
             */
            void modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr message );

            // Terrain source T2: the foothold plan (subscribed only when terrainSource is FootholdPlan)
            /**
             * Store the stamped foothold plan; its frame, age, provenance and phase are checked at the next solve.
             *
             * @param message  Foothold plan of locomotion_reference's foothold planner.
             */
            void footholdPlanCallback( traversability_aware_legged_interfaces::msg::FootholdPlan::ConstSharedPtr message );

            /**
             * Run one MPC cycle on the timer: build the observation, the contact schedule, the terrain references and the
             * target trajectories, solve, and publish the policy on mpc_policy.
             */
            void mpcUpdate();

            /**
             * Report whether the odometry, the joint states, a command and a contact schedule have all arrived.
             *
             * @return  true when every input needed for a solve is stored.
             */
            bool hasReceivedInputs() const;

            /// Subscription to the base odometry.
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometrySubscription;

            /// Subscription to the joint states.
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscription;

            /// Subscription to the commanded twist.
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSubscription;

            /// Subscription to the elevation map of the terrain preview; created only with terrain_preview.enabled, terrain_source foothold_plan and map foothold heights.
            rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr terrainPreviewSubscription;

            /// Subscription to the gait schedule, contact schedule option A.
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;

            /// Subscription to the OCS2 mode schedule, contact schedule option B (not created; its line is commented out).
            rclcpp::Subscription<ocs2_msgs::msg::ModeSchedule>::SharedPtr modeScheduleSubscription;

            /// Subscription to the foothold plan, terrain source T2.
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::FootholdPlan>::SharedPtr footholdPlanSubscription;

            /// Subscription to the stand-up trigger; created only with stand_up.enabled.
            rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr standUpSubscription;

            /// Publisher of the solved policy on mpc_policy.
            rclcpp::Publisher<ocs2_msgs::msg::MpcFlattenedController>::SharedPtr policyPublisher;

            /// Most mpc_policy messages per second (publishers.mpc_policy.fps), Hz; 0 publishes every solve.
            double mpcPolicyFps = 0.0;

            /// Node-clock time of the last published mpc_policy message, seconds.
            double lastMpcPolicyMessageTime = -std::numeric_limits<double>::infinity();

            /// Timer that runs mpcUpdate at update_rate, on the steady clock or the node clock (mpc_clock).
            rclcpp::TimerBase::SharedPtr mpcTimer;

            // robot model and solver, built once in the constructor
            /// The 12 joint names in the model order FL, FR, RL, RR (hip, thigh, calf).
            std::vector<std::string>                                            jointNames;

            /// Pinocchio model of the robot built from the URDF.
            std::unique_ptr<ocs2::PinocchioInterface>                           pinocchioInterface;

            /// OCS2 conversion from the rigid-body state to the centroidal state (observation_implementation ocs2).
            std::unique_ptr<ocs2::CentroidalModelRbdConversions>                rbdConversions;

            /// OCS2 centroidal model information (dimensions, mass, contact frames).
            ocs2::CentroidalModelInfo                                           centroidalModelInfo;

            /// Reference manager shared with the solver: target trajectories, mode schedule and terrain references.
            std::shared_ptr<TerrainAwareReferenceManager>                       referenceManager;

            /// Initializer of the solver's state and input guesses.
            std::unique_ptr<ocs2::Initializer>                                  initializer;

            /// SQP MPC solver.
            std::unique_ptr<ocs2::SqpMpc>                                       mpc;

            /// Fixed settings of the reference over the horizon.
            ReferenceParameters                                                 referenceParameters;

            /// MPC horizon from the task file (mpc.timeHorizon), s.
            double                                                              timeHorizon;

            /// Foot sphere radius, m; foot-frame heights minus this are terrain heights.
            double                                                              footRadius;

            // implementation choices, set once in the constructor (REVIEW: one place to swap OCS2 and building blocks)
            /// Implementation of the observation: OCS2 conversion or building blocks.
            Implementation     observationImplementation;

            /// Source of the terrain plane under the robot.
            TerrainSource      terrainSource; // TODO: Make the comment contain the different options.

            // latest inputs, stored by the callbacks
            /// Newest odometry message; empty until one arrives.
            nav_msgs::msg::Odometry::ConstSharedPtr                  latestOdometry;

            /// Newest joint state that holds every model joint; empty until one arrives.
            sensor_msgs::msg::JointState::ConstSharedPtr             latestJointStates;

            /// Newest commanded velocity; empty until a Twist arrives.
            std::optional<SpatialVelocityCommand>                    latestVelocityCommand;

            /// Newest valid elevation map of the terrain preview; empty when none is valid.
            std::optional<locomotion_reference::TerrainMap>          latestTerrainPreview;

            /// Source stamp of the terrain preview, s.
            double                                                   terrainPreviewTime = 0.0; //MARK: Need to review this.

            /// Half extent in x and y of the nominal footprint, the largest |x| and |y| of the standing feet, m.
            Eigen::Vector2d                                          terrainPreviewHalfExtent = Eigen::Vector2d::Zero();

            /// Planned contact schedule, contact schedule option A; empty until a valid gait schedule arrives.
            std::optional<PlannedContactSchedule>                    latestPlannedContactSchedule;

            /// OCS2 gait template: option B from a mode schedule message, or option C from gait_file.
            std::optional<ocs2::legged_robot::ModeSequenceTemplate>  latestModeSequenceTemplate;

            /// OCS2 gait schedule, also read by option C.
            std::shared_ptr<ocs2::legged_robot::GaitSchedule>        gaitSchedule;

            /// The contact schedule is OCS2's gait schedule (contact_schedule_source ocs2_gait_schedule, option C).
            bool                                                     isOcs2GaitScheduleUsed = false; //TODO: move to MpcDesign.hpp

            /// The option C template has been inserted at the first accepted tick.
            bool                                                     isOcs2GaitInserted     = false; //MARK: Possibly move to MpcDesign.hpp, but need to review this, otherwise move to its own file

            /// Newest stamped foothold plan, checked at the tick.
            traversability_aware_legged_interfaces::msg::FootholdPlan::ConstSharedPtr footholdRecord;

            /// Newest accepted gait schedule (session, revision, phase ids).
            traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr gaitRecord;

            /// Node-clock time the newest Twist arrived, s.
            double                                                    commandReceipt = 0.0;

            /// Largest receipt age of the Twist (cmd_vel_timeout), s.
            double                                                    commandTimeout;

            /// Largest source age of odometry, joint states, gait schedule and foothold plan (input_timeout), s.
            double                                                    inputTimeout;

            /// How far a source stamp may lie after the node clock and still count as fresh (clock_skew_tolerance), s.
            double                                                    clockSkewTolerance;

            /// Largest age of the map behind the foothold plan (terrain_timeout), s.
            double                                                    terrainTimeout;

            /// Copy of the OCS2 gait schedule at startup, restored when the clock jumps back.
            std::optional<ocs2::legged_robot::GaitSchedule> initialGaitSchedule;

            /// Node-clock time of the previous mpcUpdate, s; a smaller time resets the node state.
            double lastClockTime = 0.0;

            /// Observation time of the last solved policy, s.
            double                                                    lastSolveTime  = 0.0;

            /// Frame of the odometry and foothold plan.
            std::string                                               odomFrame;

            /// Child frame of the odometry.
            std::string                                               baseFrame;

            /// The XY touchdown cost is installed (touchdown_xy_tracking).
            bool                                                      touchdownTracking;

            /// A stale Twist is replaced by a zero command instead of rejecting the solve (stale_cmd_vel_response zero_command).
            bool                                                      isStaleCommandZeroed;

            /// Pair the odometry with the joint state at or before its stamp (observation_matching stamp_matched) instead of the newest.
            bool                                                      isObservationStampMatched;

            /// Joint states of the last input_timeout seconds, ordered by stamp; filled only with stamp_matched.
            std::deque<sensor_msgs::msg::JointState::ConstSharedPtr>  jointStateHistory;

            /// Footholds of the plan with raw map heights, terrain source T2; empty until a plan arrives.
            std::vector<Foothold>                                    latestFootholds;

            /// Foothold heights come from the measured stance feet (foothold_height_source stance_feet) instead of the map.
            bool                                                      isFootholdHeightFromStanceFeet;

            /// Valid foothold heights are shifted by the estimator-minus-map bias (foothold_height_bias_correction, map heights only).
            bool                                                      isFootholdBiasCorrected;

            /// Time constant of the first-order low-pass of the foothold height bias, s.
            double                                                    footholdBiasTimeConstant;

            /// Largest magnitude of the foothold height bias, m.
            double                                                    footholdBiasLimit;

            // solve state
            /// Yaw of the previous observation, rad, for yaw unwrapping; empty after a reset.
            std::optional<double>                          previousYaw;

            /// p_sup,i, position of each foot at its last planned stance, m, W.
            std::optional<std::array<Eigen::Vector3d, 4>>  supportPositions;

            /// Raw map height of each leg's pending and landed touchdown, terrain source T2.
            TouchdownHeightRecord                          touchdownHeights;

            /// b, low-passed estimator-minus-map foot height, added to valid footholds, m.
            double                                         footholdBias        = 0.0;

            /// Observation time of the last bias update, s.
            std::optional<double>                          footholdBiasTime;

            /// Foothold height bias at the last INFO log line, m.
            double                                         loggedFootholdBias  = 0.0; //MARK: For debugging purposes only, may want to reorganize this somewhere else

            /// Node-clock time of the last INFO log line of the bias, s.
            double                                         footholdBiasLogTime = 0.0; //MARK: For debugging purposes only, may want to reorganize this somewhere else


            /// Newest solved policy; empty after a reset.
            std::optional<MpcPolicy> latestPolicy; //MARK: Do we actually want it empty?

            /// The solver has been initialized since the last reset.
            bool                     isMpcInitialized = false;

            // MPC stand-up (09.01 "MPC stand-up")
            /// Hold the pose, then ramp to standing on the trigger (stand_up.enabled).
            bool             isStandUpEnabled   = false; // TODO: Move to MpcDesign.hpp

            /// A stand_up message arrived.
            bool             isStandUpTriggered = false;

            /// The stand-up is running: t_a is fixed and the anchor frozen.
            bool             isStandUpActive    = false;

            /// Stand-up reference: activation time t_a, duration T_up, anchor clearance z_a above the support and anchor joint angles q_a.
            StandUpReference standUp{ 0.0, 1.0, 0.0, Eigen::Matrix<double, 12, 1>::Zero() };

            /// Reset counter published with each policy; incremented on a new gait session or a clock jump back. // MARK: Need to test/review if these resets cause issues
            std::uint64_t            resetEpoch       = 1; 

            /// Number of policies solved in the current reset epoch.
            std::uint64_t            policySequence   = 0;

            /// Solves since the last timing report.
            int                      solveCount       = 0;

            /// Wall time of updateMpc summed since the last timing report, s. // MARK: Should we use SIM time?
            double                   solveDurationSum = 0.0;

            /// Longest wall time of updateMpc since the last timing report, s. // MARK: Should we use SIM time?
            double                   solveDurationMax = 0.0;
    };

}  // namespace terrain_aware_legged_mpc

#endif  // TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_
