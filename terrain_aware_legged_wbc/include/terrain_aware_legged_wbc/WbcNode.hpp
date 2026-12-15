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

    /**
     * Represents one measured-contact sample of one foot (the estimator's thresholded foot force), at its source stamp.
     *
     * Kept in stamp order per foot in WbcNode::contactRecords; read by the terrain contact frames and the contact
     * diagnostics.
     */
    struct ContactRecord{

        /// Force-sensor stamp, s.
        double stamp;

        /// Stamp of the observed swing-to-stance edge, s; 0 when no edge was observed (foot already loaded).
        double touchdown;

        /// Measured stance of the foot (the message's in_contact flag).
        bool   isInStance;
    };

    /**
     * Represents one elevation map at its source stamp, converted to the terrain query type.
     *
     * Kept in stamp order in WbcNode::mapRecords (contact_geometry terrain only).
     */
    struct MapRecord{

        /// Source stamp of the elevation map, s.
        double                           stamp;

        /// Elevation grid, odom frame.
        locomotion_reference::TerrainMap terrain;
    };

    /**
     * Represents the contact frame frozen at one physical touchdown of one foot, kept until lift-off or a new touchdown.
     *
     * Built from the newest causal map and the measured kinematics at the touchdown, for every foot in measured stance
     * (also a planned swing foot); retired on measured lift-off or a changed touchdown stamp.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct FrozenContact{

        /// Touchdown stamp this contact belongs to, s; a different touchdown retires it.
        double          touchdown;

        /// Stamp of the map the normal came from, s.
        double          mapStamp;

        /// Foot position at the touchdown (at the evaluation time when the touchdown is unknown), m, odom frame.
        Eigen::Vector3d position;

        /// Contact frame R_WC with columns t_1, t_2, n, odom axes.
        Eigen::Matrix3d frame;
    };

    /**
     * Implements the ROS 2 whole-body-control component: it buffers stamped inputs, admits the MPC policy, freezes one
     * snapshot per control tick, calls runWbc and publishes only accepted torques.
     *
     * Owns the measured and desired Pinocchio models, the stamped input buffers, the admitted policy and its writer
     * identity, the joint-rate history and the last dispatched command. Every parameter is read once in the
     * constructor, except the six live-tunable ones (mu, swing gains, task weights). Subscription callbacks only convert
     * and store; the control timer runs the tick. The callbacks, the timer and the tuning callback run on one
     * single-threaded executor, so they never overlap. Stored poses and velocities are in the odom frame.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    class WbcNode : public rclcpp::Node{
        public:

            /**
             * Load the model and task values, read every parameter once and create the interfaces and the control timer.
             *
             * @param options  Node options from the component container.
             * @throws std::invalid_argument  if the joint order, model, torque limits, foot frames or a parameter is
             *                                invalid, or any commissioning value is missing.
             */
            explicit WbcNode( const rclcpp::NodeOptions& options );

        private:

            // callbacks: subscriptions only convert and store; the timer runs the tick

            /**
             * Admit a new MPC policy from its current writer, or reject it on ~/status.
             *
             * A policy is rejected when its writer is unknown or retired, its origin init_observation.time is stale,
             * it is not newer than the stored one (epoch, then sequence and origin), a new writer's origin precedes
             * the stored one, or it fails decodeWbcPolicy. A new writer or epoch retires the previous writer and
             * clears the joint-rate history and the last dispatch.
             *
             * @param message      Flattened MPC policy.
             * @param messageInfo  Receive information; its publisher GID identifies the writer.
             */
            void policyCallback( ocs2_msgs::msg::MpcFlattenedController::ConstSharedPtr message, const rclcpp::MessageInfo & messageInfo );

            /**
             * Store a fresh odometry sample in baseRecords, or report its rejection on ~/status.
             *
             * @param message  Odometry with header frame odom_frame and child frame base_name, twist in the base frame.
             */
            void odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message );

            /**
             * Store a fresh, finite joint state in the controller joint order in jointRecords, or report its rejection.
             *
             * @param message  Joint state; a repeated stamp replaces the newest record only with joint_state_duplicate_stamps replace.
             */
            void jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message );

            /**
             * Store a fresh measured contact sample in its foot's contactRecords, or report its rejection.
             *
             * @param message  Measured contact of one foot; rejected unless foot_index < 4, the frame is set and
             *                 0 <= touchdown_time <= stamp.
             */
            void measuredContactCallback( traversability_aware_legged_interfaces::msg::MeasuredFootContact::ConstSharedPtr message );

            /**
             * Store a fresh odom-frame elevation map in mapRecords, or report its rejection (contact_geometry terrain only).
             *
             * @param message  Grid map with an elevation layer, header frame odom_frame.
             */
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

            /**
             * Run one control tick: freeze a snapshot, sample the policy, call runWbc and publish an accepted torque.
             *
             * A clock that went back resets the inputs first. Every rejection publishes its reason on ~/status.
             *
             * @return  True when a torque was published; false on a rejected tick.
             */
            bool dispatchControlTick();

            /**
             * Decide whether the last dispatched torque may be sent again on a rejected tick.
             *
             * @param hasLastTorque  A torque has been dispatched since the last input reset.
             * @param now            s, node clock at the tick.
             * @param lastTime       s, sample time of the last dispatched torque.
             * @param maximumAge     s, state_max_age.
             * @return               hasLastTorque and now >= lastTime and now - lastTime <= maximumAge.
             */
            static bool isLastTorqueResendable( bool hasLastTorque, double now, double lastTime, double maximumAge );

            /**
             * Build the terrain contact frames of the planned stance feet: the elevation normal under the foot at its
             * measured touchdown, frozen per physical contact. A planned / measured contact disagreement is reported.
             *
             * With contact_frame_fallback world_up, a planned stance foot without a valid frame keeps the identity and
             * the cause is published on ~/status; with reject, the tick is rejected.
             *
             * @param time   s, evaluation time.
             * @param flags  Planned contact flags.
             * @return       R_WC per foot (identity for planned swing feet and for world_up fallback feet).
             * @throws std::runtime_error  with contact_frame_fallback reject, if a planned stance foot has no fresh
             *                             measured support, map or normal.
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
             * With publishers.status.fps > 0, a message within 1 / fps s of the last published one is dropped.
             *
             * @param reason  Plain-text cause.
             */
            void publishStatus( const std::string & reason );

            /**
             * Clear the input buffers, frozen contacts, policy, joint-rate history and last dispatch, after the node
             * clock jumps back. The policy identity (writer, epoch, sequence, origin) is kept.
             */
            void resetInputs();

            // configuration (read once)
            /// Controller joint order FL, FR, RL, RR (hip, thigh, calf); must equal the Go2 default order.
            std::vector<std::string> jointNames;

            /// Required header frame of the odometry and the elevation map (odom_frame).
            std::string              odomFrame;

            /// Required child frame of the odometry (base_name).
            std::string              baseFrame;

            /// Fixed tick parameters; the live-tunable gains, weights and mu are rewritten between ticks.
            WbcTickParameters        tickParameters;

            /// Oldest admissible odometry and joint-state stamp, the largest derivative interval and resend age, s.
            double                   stateMaxAge;

            /// Largest odometry to joint-state stamp difference, and the widest interpolation bracket, s.
            double                   stateMaxSkew;

            /// Oldest admissible policy origin init_observation.time, s.
            double                   policyMaxAge;

            /// Oldest admissible measured-contact stamp, s.
            double                   contactMaxAge;

            /// Oldest admissible elevation map, at receipt and at a touchdown, s.
            double                   terrainTimeout;

            /// How far a source stamp may lie after the node clock and still be accepted, s.
            double                   clockSkewTolerance;

            /// Steady-clock budget from tick start to dispatch, s.
            double                   controlDeadline;

            /// contact_geometry: terrain (true) | world_up (false).
            bool                     isTerrainContactGeometry;

            /// contact_frame_fallback: world_up (true) | reject (false).
            bool                     isWorldUpFrameFallback;

            /// sample_time: current_tick (true) | aligned_state (false).
            bool                     isCurrentTickSampleTime;

            /// contact_switch_handling: continuous (true) | strict (false).
            bool                     isContinuousAcrossSwitches;

            /// rejected_tick_response: resend_last (true) | hold (false).
            bool                     isLastTorqueResent;

            /// joint_state_duplicate_stamps: replace (true) | reject (false).
            bool                     isEqualJointStampReplaced;

            /**
             * Represents the last dispatched joint-rate reference and torque, kept for rejected_tick_response resend_last.
             */
            struct DispatchedCommand{

                /// Sample time of the dispatched command, s.
                double                           time;

                /// policy_sequence of the policy the command was computed from.
                uint64_t policySequence;

                /// The published joint-rate reference and torque, re-sent unchanged.
                traversability_aware_legged_interfaces::msg::JointEffortCommand command;
            };

            /// Last dispatched command; cleared by a new policy writer or epoch and by an input reset.
            std::optional<DispatchedCommand> lastDispatch;

            /// feedback_diagnostics: publish u_ff + K (x_meas - x_nom) on ~/evaluated_policy_input.
            bool                     isFeedbackDiagnosticEnabled;

            // models (separate measured and desired data)
            /// Pinocchio model and data evaluated at the measured state.
            std::unique_ptr<ocs2::PinocchioInterface> measuredModel;

            /// Copy of the model with its own data, evaluated at the planned state.
            std::unique_ptr<ocs2::PinocchioInterface> desiredModel;

            // stamped input records
            /// Odometry records in stamp order, retained for state_max_age + contact_max_age.
            std::deque<StampedBase>                   baseRecords;

            /// Joint-state records in stamp order, retained for state_max_age + contact_max_age.
            std::deque<StampedJoints>                 jointRecords;

            /// Elevation maps in stamp order, retained for terrain_timeout + state_max_age.
            std::deque<MapRecord>                     mapRecords;

            /// Measured contact records per foot (FL, FR, RL, RR) in stamp order, retained for state_max_age.
            std::array<std::deque<ContactRecord>, 4>  contactRecords;

            /// Contact frame frozen at each foot's current touchdown; empty in swing or before the first frame.
            std::array<std::optional<FrozenContact>, 4> frozenContacts;

            // admitted policy and its identity
            /// The admitted MPC policy; empty until the first one and after an input reset.
            std::optional<ocs2::PrimalSolution> policy;

            /// DDS publisher GID (hexadecimal) of the admitted policy's writer.
            std::string                         policyWriter;

            /// Earlier writers, whose policies are rejected from then on.
            std::set<std::string>               retiredPolicyWriters;

            /// reset_epoch of the admitted policy.
            uint64_t                            policyEpoch    = 0;

            /// policy_sequence of the admitted policy.
            uint64_t                            policySequence = 0;

            /// Origin init_observation.time of the admitted policy, s.
            double                              policyOrigin   = 0.0;

            // tick state
            /// Previous admitted policy sample, for the joint-rate backward difference.
            DesiredJointVelocityHistory jointVelocityHistory;

            /// Number of control ticks run, reported on ~/status.
            uint64_t                    tickCount     = 0;

            /// Node clock at the previous tick, s; a later tick at an earlier time resets the inputs.
            double                      lastClockTime = 0.0;

            /// Subscription to the MPC policy (reliable, transient local, depth 1).
            rclcpp::Subscription<ocs2_msgs::msg::MpcFlattenedController>::SharedPtr                   policySubscription;

            /// Subscription to the estimator odometry.
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                                  odometrySubscription;

            /// Subscription to the joint states.
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr                             jointStatesSubscription;

            /// Subscription to the measured foot contact.
            rclcpp::Subscription<traversability_aware_legged_interfaces::msg::MeasuredFootContact>::SharedPtr measuredContactSubscription;

            /// Subscription to the elevation map; created only for contact_geometry terrain.
            rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr                              elevationMapSubscription;

            /// Publisher of the joint-rate reference and torque, every accepted tick.
            rclcpp::Publisher<traversability_aware_legged_interfaces::msg::JointEffortCommand>::SharedPtr commandPublisher;

            /// Publisher of rejections and diagnostics on ~/status.
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr                                       statusPublisher;

            /// Publisher of the evaluated feedback policy input; created only with feedback_diagnostics.
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr                            evaluatedPolicyInputPublisher;

            /// publishers.status.fps, Hz; 0: every message.
            double statusFps = 0.0;

            /// Node clock of the last published status message, s.
            double lastStatusMessageTime = -std::numeric_limits<double>::infinity();

            /// publishers.evaluated_policy_input.fps, Hz; 0: every message.
            double evaluatedPolicyInputFps = 0.0;

            /// Node clock of the last published evaluated-policy-input message, s.
            double lastEvaluatedPolicyInputMessageTime = -std::numeric_limits<double>::infinity();

            /// Control timer at update_rate, on the steady clock or the node clock (control_clock).
            rclcpp::TimerBase::SharedPtr                                                              controlTimer;

            /// Keeps the live-tuning parameter callback registered.
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr                         tuningCallbackHandle;
    };

}  // namespace terrain_aware_legged_wbc

#endif  // TERRAIN_AWARE_LEGGED_WBC__WBC_NODE_HPP_
