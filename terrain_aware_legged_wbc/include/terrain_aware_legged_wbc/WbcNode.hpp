/**
 * @file WbcNode.hpp
 * @brief Declaration of the ROS 2 WBC component: it buffers the stamped inputs, admits the MPC policy, freezes one
 *        snapshot per tick, calls runWbc and publishes only accepted torques. Every rejection is published with
 *        its reason on ~/status, and no torque is sent for that tick.
 */

#ifndef TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_
#define TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_

#include <limits>
#include <traversability_aware_legged_interfaces/msg/joint_effort_command.hpp>
#include <array>
#include <deque>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_msgs/msg/mpc_flattened_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <traversability_aware_legged_interfaces/msg/measured_foot_contact.hpp>

#include "locomotion_reference/foothold_planner/TerrainMap.hpp"
#include "terrain_aware_legged_wbc/WbcTick.hpp"

namespace terrain_aware_legged_wbc{

    /** One thresholded force sample of one foot. */
    struct ContactRecord{
        double stamp;        // s, force-sensor stamp
        double touchdown;    // s, stamp of the observed swing-to-stance edge; 0 when none
        bool   isInStance;
    };

    /** One elevation map at its stamp. */
    struct MapRecord{
        double                           stamp;      // s
        locomotion_reference::TerrainMap terrain;    // odom-frame elevation grid
    };

    /** The contact frame frozen at a physical touchdown, kept until lift-off. */
    struct FrozenContact{
        double          touchdown;    // s, touchdown stamp it belongs to
        double          mapStamp;     // s, stamp of the map the normal came from
        Eigen::Vector3d position;     // m, foot centre at touchdown, odom
        Eigen::Matrix3d frame;        // R_WC, columns t_1, t_2, n
    };

    class WbcNode : public rclcpp::Node{
        public:
            explicit WbcNode( const rclcpp::NodeOptions& options );

        private:
            // callbacks: subscriptions only convert and store; the timer runs the tick
            void policyCallback( ocs2_msgs::msg::MpcFlattenedController::ConstSharedPtr message, const rclcpp::MessageInfo & messageInfo );
            void odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message );
            void jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message );
            void measuredContactCallback( traversability_aware_legged_interfaces::msg::MeasuredFootContact::ConstSharedPtr message );
            void elevationMapCallback( grid_map_msgs::msg::GridMap::ConstSharedPtr message );

            /**
             * Run one control tick on the control timer and respond to a rejected tick.
             *
             * Calls dispatchControlTick() and returns when it publishes a torque or when rejected_tick_response is
             * hold. With resend_last, publishes lastDispatch->command again only when it belongs to the current policy
             * sequence, isLastTorqueResendable( true, now, lastDispatch->time, stateMaxAge ) holds, the policy source
             * stamp is fresh, now does not exceed the end of the policy time trajectory and no mode-schedule event
             * lies between lastDispatch->time and now.
             */
            void controlTimerCallback();

            /** One control tick (the former timer body): true when a torque was published, false on a rejected tick. */
            bool dispatchControlTick();

            static bool isLastTorqueResendable( bool hasLastTorque, double now, double lastTime, double maximumAge );

            /**
             * Build the terrain contact frames of the planned stance feet: the elevation normal at the measured
             * touchdown position, frozen per physical contact. Measured contact also reports disagreement.
             *
             * @param time   s, evaluation time.
             * @param flags  Planned contact flags.
             * @return       R_WC per foot (identity for planned swing feet).
             * @throws std::runtime_error  if a planned stance foot has no fresh touchdown, map or normal.
             */
            std::array<Eigen::Matrix3d, 4> buildTerrainContactFrames( double time, const ContactFlags & flags );

            /**
             * Report the measured contact of each foot as a diagnostic only (world_up geometry).
             *
             * @param time   s, evaluation time.
             * @param flags  Planned contact flags.
             */
            void publishContactDiagnostics( double time, const ContactFlags & flags );

            /**
             * Publish a rejection or diagnostic on ~/status with the tick and policy identity.
             *
             * @param reason  Plain-text cause.
             */
            void publishStatus( const std::string & reason );

            /** Clear every buffer, the policy and the history (after the clock jumps back). */
            void resetInputs();

            // configuration (read once)
            std::vector<std::string> jointNames;
            std::string              odomFrame;
            std::string              baseFrame;
            WbcTickParameters        tickParameters;
            double                   stateMaxAge;
            double                   stateMaxSkew;
            double                   policyMaxAge;
            double                   contactMaxAge;
            double                   terrainTimeout;
            double                   clockSkewTolerance;      // s, source stamps up to this far after the node clock are accepted
            double                   controlDeadline;
            bool                     isTerrainContactGeometry;
            bool                     isWorldUpFrameFallback;           // contact_frame_fallback: world_up
            bool                     isCurrentTickSampleTime;
            bool                     isContinuousAcrossSwitches;    // contact_switch_handling: continuous | strict
            bool                     isLastTorqueResent;            // rejected_tick_response: resend_last | hold
            bool                     isEqualJointStampReplaced;     // joint_state_duplicate_stamps: replace | reject

            /** The last dispatched joint-rate reference and torque, for rejected_tick_response resend_last. */
            struct DispatchedCommand{
                double                           time;                  // s, sample time
                uint64_t policySequence;
                traversability_aware_legged_interfaces::msg::JointEffortCommand command;
            };
            std::optional<DispatchedCommand> lastDispatch;
            bool                     isFeedbackDiagnosticEnabled;

            // models (separate measured and desired data)
            std::unique_ptr<ocs2::PinocchioInterface> measuredModel;
            std::unique_ptr<ocs2::PinocchioInterface> desiredModel;

            // stamped input records
            std::deque<StampedBase>                   baseRecords;
            std::deque<StampedJoints>                 jointRecords;
            std::deque<MapRecord>                     mapRecords;
            std::array<std::deque<ContactRecord>, 4>  contactRecords;
            std::array<std::optional<FrozenContact>, 4> frozenContacts;

            // admitted policy and its identity
            std::optional<ocs2::PrimalSolution> policy;
            std::string                         policyWriter;
            std::set<std::string>               retiredPolicyWriters;
            uint64_t                            policyEpoch    = 0;
            uint64_t                            policySequence = 0;
            double                              policyOrigin   = 0.0;

            // tick state
            DesiredJointVelocityHistory jointVelocityHistory;
            uint64_t                    tickCount     = 0;
            double                      lastClockTime = 0.0;

            rclcpp::Subscription<ocs2_msgs::msg::MpcFlattenedController>::SharedPtr                   policySubscription;
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                                  odometrySubscription;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr                             jointStatesSubscription;
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::MeasuredFootContact>::SharedPtr measuredContactSubscription;
            rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr                              elevationMapSubscription;
            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::JointEffortCommand>::SharedPtr commandPublisher;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr                                       statusPublisher;
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr                            evaluatedPolicyInputPublisher;
            double statusFps = 0.0;    // publishers.status.fps, Hz; 0: every message
            double lastStatusMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            double evaluatedPolicyInputFps = 0.0;    // publishers.evaluated_policy_input.fps, Hz; 0: every message
            double lastEvaluatedPolicyInputMessageTime = -std::numeric_limits<double>::infinity();    // node clock, s
            rclcpp::TimerBase::SharedPtr                                                              controlTimer;
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr                         tuningCallbackHandle;
    };

}  // namespace terrain_aware_legged_wbc

#endif  // TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_
