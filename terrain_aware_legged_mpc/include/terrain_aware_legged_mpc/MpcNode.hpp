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

    class MpcNode : public rclcpp::Node{
        public:
            explicit MpcNode( const rclcpp::NodeOptions& options );

        private:
            void odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message );
            void jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message );
            void cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr message );
            void terrainPreviewCallback( grid_map_msgs::msg::GridMap::ConstSharedPtr message );
            // Contact schedule: both callbacks exist; the constructor subscribes to one of them (option A or B)
            void gaitScheduleCallback( traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr message );
            void modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr message );
            // Terrain source T2: the foothold plan (subscribed only when terrainSource is FootholdPlan)
            void footholdPlanCallback( traversability_aware_legged_interfaces::msg::FootholdPlan::ConstSharedPtr message );
            void mpcUpdate();

            bool hasReceivedInputs() const;

            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometrySubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscription;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSubscription;
            rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr terrainPreviewSubscription;
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>::SharedPtr gaitScheduleSubscription;    // option A
            rclcpp::Subscription<ocs2_msgs::msg::ModeSchedule>::SharedPtr modeScheduleSubscription;                                  // option B
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::FootholdPlan>::SharedPtr footholdPlanSubscription;    // terrain source T2
            rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr standUpSubscription;                                                 // stand_up.enabled: the trigger

            rclcpp::Publisher<ocs2_msgs::msg::MpcFlattenedController>::SharedPtr policyPublisher;
            double mpcPolicyFps = 0.0;    // publishers.mpc_policy.fps, Hz; 0: every message
            double lastMpcPolicyMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s

            rclcpp::TimerBase::SharedPtr mpcTimer;

            // robot model and solver, built once in the constructor
            std::vector<std::string>                                            jointNames;
            std::unique_ptr<ocs2::PinocchioInterface>                           pinocchioInterface;
            std::unique_ptr<ocs2::CentroidalModelRbdConversions>                rbdConversions;
            ocs2::CentroidalModelInfo                                           centroidalModelInfo;
            std::shared_ptr<TerrainAwareReferenceManager>                       referenceManager;
            std::unique_ptr<ocs2::Initializer>                                  initializer;
            std::unique_ptr<ocs2::SqpMpc>                                       mpc;
            ReferenceParameters                                                 referenceParameters;
            double                                                              timeHorizon;
            double                                                              footRadius;

            // implementation choices, set once in the constructor (REVIEW: one place to swap OCS2 and building blocks)
            Implementation     observationImplementation;
            TerrainSource      terrainSource;

            // latest inputs, stored by the callbacks
            nav_msgs::msg::Odometry::ConstSharedPtr                  latestOdometry;
            sensor_msgs::msg::JointState::ConstSharedPtr             latestJointStates;
            std::optional<SpatialVelocityCommand>                    latestVelocityCommand;
            std::optional<locomotion_reference::TerrainMap>          latestTerrainPreview;
            double                                                   terrainPreviewTime = 0.0;
            Eigen::Vector2d                                          terrainPreviewHalfExtent = Eigen::Vector2d::Zero();
            std::optional<PlannedContactSchedule>                    latestPlannedContactSchedule;    // option A
            std::optional<ocs2::legged_robot::ModeSequenceTemplate>  latestModeSequenceTemplate;      // option B
            std::shared_ptr<ocs2::legged_robot::GaitSchedule>        gaitSchedule;                    // OCS2 gait schedule, also read by option C
            bool                                                     isOcs2GaitScheduleUsed = false;  // contact_schedule_source: ocs2_gait_schedule (option C)
            bool                                                     isOcs2GaitInserted     = false;  // option C: template inserted at the first accepted tick
            traversability_aware_legged_interfaces::msg::FootholdPlan::ConstSharedPtr footholdRecord;   // stamped foothold plan, checked at the tick
            traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr gaitRecord;       // newest accepted gait schedule (session, revision, phase ids)
            double                                                    commandReceipt = 0.0;   // s, node time the newest Twist arrived
            double                                                    commandTimeout;         // s, largest receipt age of the Twist
            double                                                    inputTimeout;           // s, largest source age of odometry, joints, schedule, plan
            double                                                    clockSkewTolerance;     // s, how far a source stamp may lie after the node clock
            double                                                    terrainTimeout;         // s, largest age of the map behind the plan
            std::optional<ocs2::legged_robot::GaitSchedule> initialGaitSchedule;
            double lastClockTime = 0.0;
            double                                                    lastSolveTime  = 0.0;   // s, observation time of the last published policy
            std::string                                               odomFrame;              // frame of the odometry and foothold plan
            std::string                                               baseFrame;              // child frame of the odometry
            bool                                                      touchdownTracking;      // XY touchdown cost installed
            bool                                                      isStaleCommandZeroed;   // stale Twist: stand still instead of rejecting
            bool                                                      isObservationStampMatched;   // observation_matching: stamp_matched | latest
            std::deque<sensor_msgs::msg::JointState::ConstSharedPtr>  jointStateHistory;      // the last input_timeout s, stamp_matched
            std::vector<Foothold>                                    latestFootholds;                 // terrain source T2, raw map heights; empty until a plan arrives
            bool                                                      isFootholdHeightFromStanceFeet;   // foothold_height_source: stance_feet (true) | map
            bool                                                      isFootholdBiasCorrected;   // foothold_height_bias_correction (map heights only)
            double                                                    footholdBiasTimeConstant;  // s, low-pass time constant of the bias
            double                                                    footholdBiasLimit;         // m, largest |bias|

            // solve state
            std::optional<double>                          previousYaw;
            std::optional<std::array<Eigen::Vector3d, 4>>  supportPositions;    // p_sup,i: each foot's position at its last planned stance, W
            TouchdownHeightRecord                          touchdownHeights;    // T2: raw map height of each leg's pending and landed touchdown
            double                                         footholdBias        = 0.0;   // m, b: estimator minus map foot height, added to valid footholds
            std::optional<double>                          footholdBiasTime;            // s, observation time of the last bias update
            double                                         loggedFootholdBias  = 0.0;   // m, bias at the last INFO line
            double                                         footholdBiasLogTime = 0.0;   // s, node time of the last INFO line
            std::optional<MpcPolicy> latestPolicy;
            bool                     isMpcInitialized = false;

            // MPC stand-up (09.01 "MPC stand-up")
            bool             isStandUpEnabled   = false;   // stand_up.enabled: hold the pose, then ramp to standing on the trigger
            bool             isStandUpTriggered = false;   // a stand_up message arrived
            bool             isStandUpActive    = false;   // t_a fixed and the anchor frozen
            StandUpReference standUp{ 0.0, 1.0, 0.0, Eigen::Matrix<double, 12, 1>::Zero() };   // t_a, T_up, z_a, q_a
            std::uint64_t            resetEpoch       = 1;
            std::uint64_t            policySequence   = 0;
            int                      solveCount       = 0;      // solves since the last timing report
            double                   solveDurationSum = 0.0;    // s, updateMpc wall time summed since the last report
            double                   solveDurationMax = 0.0;    // s, longest updateMpc wall time since the last report
    };

}  // namespace terrain_aware_legged_mpc

#endif  // TERRAIN_AWARE_LEGGED_MPC__MPC_NODE_HPP_
