/**
 * @file WbcNode.cpp
 * @brief ROS 2 component for the Go2 WBC: input buffering and admission, per-tick snapshot, supervised dispatch.
 */


// Register the inputs: the MPC policy, the estimated base state, the joint states, the measured foot contacts and
// (terrain geometry only) the elevation map. Store each one, converted, at its source stamp.
// Run the control update at the controller rate: freeze one snapshot, call runWbc, publish the accepted torques.
// A rejected tick publishes its reason on ~/status and no torque.


#include <set>
#include <pinocchio/fwd.hpp>

#include "terrain_aware_legged_wbc/WbcNode.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "locomotion_reference/nodes/MessageConversions.hpp"
#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include "terrain_aware_legged_mpc/MessageConversions.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"


namespace terrain_aware_legged_wbc{


    namespace{

        /// Default update_rate, Hz (go2_description gazebo.yaml controller update_rate).
        constexpr double DEFAULT_CONTROL_RATE                    = 200.0;

        /// Default contact_max_age, s (state_estimation.yaml foot_force_timeout).
        constexpr double DEFAULT_CONTACT_MAX_AGE                 = 0.05;

        /// Default terrain_timeout, s (footholds.yaml terrain_timeout, 5 Hz map).
        constexpr double DEFAULT_TERRAIN_TIMEOUT                 = 2.0;

        /// Default clock_skew_tolerance, s; 0 rejects any source stamp after the node clock.
        constexpr double DEFAULT_CLOCK_SKEW_TOLERANCE            = 0.0;

        /// Default max_working_set_recalculations: the qpOASES nWSR of the reference WeightedWbc.cpp.
        constexpr int    DEFAULT_MAX_WORKING_SET_RECALCULATIONS  = 20;

        /// Default robot_pkg holding the URDF and task.info, the same package the MPC loads.
        constexpr char   DEFAULT_ROBOT_DESCRIPTION_PACKAGE[]     = "go2_description";

        /// Default odom_frame (state_estimation.yaml odom_frame).
        constexpr char   DEFAULT_ODOM_FRAME[]                    = "odom";

        /// Default base_name (state_estimation.yaml base_frame).
        constexpr char   DEFAULT_BASE_FRAME[]                    = "base";

        /// Default contact_geometry: terrain | world_up.
        constexpr char   DEFAULT_CONTACT_GEOMETRY[]              = "terrain";

        /// Default contact_frame_fallback: world_up | reject (hand-off dropout, 2026-12-09).
        constexpr char   DEFAULT_CONTACT_FRAME_FALLBACK[]        = "world_up";

        /// Default sample_time: aligned_state | current_tick.
        constexpr char   DEFAULT_SAMPLE_TIME[]                   = "aligned_state";

        /// Default contact_switch_handling: strict | continuous (fall audit 2026-12-06, F3).
        constexpr char   DEFAULT_CONTACT_SWITCH_HANDLING[]       = "strict";

        /// Default control_clock: steady | ros (F4).
        constexpr char   DEFAULT_CONTROL_CLOCK[]                 = "steady";

        /// Default friction_pyramid: inner | outer (F6).
        constexpr char   DEFAULT_FRICTION_PYRAMID[]              = "inner";

        /// Default rejected_tick_response: hold | resend_last (R26).
        constexpr char   DEFAULT_REJECTED_TICK_RESPONSE[]        = "hold";

        /// Default qp_regularisation: none | qpoases (R21).
        constexpr char   DEFAULT_QP_REGULARISATION[]             = "none";

        /// Default joint_state_duplicate_stamps: reject | replace.
        constexpr char   DEFAULT_JOINT_STATE_DUPLICATE_STAMPS[]  = "reject";

        /// Default of a commissioning parameter that has no default; NaN makes the node refuse to start until it is set.
        constexpr double MISSING_COMMISSIONING_VALUE             = std::numeric_limits<double>::quiet_NaN();

        /// Go2 effort-controller joint order FL, FR, RL, RR (hip, thigh, calf); the only accepted joints value.
        const std::vector<std::string> DEFAULT_JOINT_NAMES = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                                               "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                                               "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                                               "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };

        /// Foot frames of the URDF, order FL, FR, RL, RR; each must exist in the model.
        const std::vector<std::string> FOOT_FRAME_NAMES    = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };


        /**
         * Decide whether a source stamp lies inside the freshness window ending at a time.
         *
         * @param stamp          s, source stamp.
         * @param time           s, the time it is judged at.
         * @param maxAge         s, largest admissible age.
         * @param skewTolerance  s, how far the stamp may lie after time (receiver clock behind the source clock); 0 for
         *                       comparisons between stamps of the same clock.
         * @return               True when 0 < stamp <= time + skewTolerance and time - stamp <= maxAge.
         */
        bool isSourceStampFresh( double stamp, double time, double maxAge, double skewTolerance = 0.0 )
        {
            return stamp > 0.0 && stamp <= time + skewTolerance && time - stamp <= maxAge;
        }


        /**
         * Get the DDS publisher identity of a received message, as a hexadecimal string.
         *
         * @param messageInfo  Receive information of the message.
         * @return             The publisher GID in hexadecimal; empty when the middleware gave none.
         */
        std::string getPublisherIdentity( const rclcpp::MessageInfo & messageInfo )
        {
            const auto & gid = messageInfo.get_rmw_message_info().publisher_gid;


            std::ostringstream identity;
            bool               isKnown = false;
            for ( const uint8_t byte : gid.data )
            {
                isKnown = isKnown || byte != 0;
                identity << std::hex << std::setw( 2 ) << std::setfill( '0' ) << static_cast<unsigned>( byte );
            }


            return isKnown ? identity.str() : std::string();
        }


        /**
         * Build a parameter descriptor with its description; every parameter except the live-tunable ones is read-only.
         *
         * @param description    Text shown by ros2 param describe and rqt.
         * @param isLiveTunable  True for the tuning parameters that may be set while the node runs.
         * @return               The descriptor, read_only = !isLiveTunable.
         */
        rcl_interfaces::msg::ParameterDescriptor describeParameter( const std::string & description, bool isLiveTunable = false )
        {

            // core and design parameters are read once at startup: read_only makes rqt and ros2 param set refuse them
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.description = description;
            descriptor.read_only   = !isLiveTunable;
            return descriptor;
        }

    }  // namespace


    WbcNode::WbcNode( const rclcpp::NodeOptions& options )
        : rclcpp::Node( "wbc_node", options )
    {


        // pseudo-code:
        // load the model ( URDF, Go2 joint order ) and task.info values; check joint order, foot frames, torque limits
        // read every parameter once; collect every missing commissioning value and refuse to start if any
        // create the subscriptions, publishers and the control timer


        // --- model: the same URDF and task file as the MPC (empty paths mean the go2_description defaults)
        // robot keys in the Legubiao quadruped_ros2_control baseline's names (robot_pkg, joints, base_name, update_rate);
        // the earlier names joint_names, base_frame and control_rate are read for one release when set, with a warning
        const std::string robotPackage     = declare_parameter( "robot_pkg", std::string( DEFAULT_ROBOT_DESCRIPTION_PACKAGE ), describeParameter( "Description package holding the URDF and task.info." ) );
        const std::string descriptionShare = ament_index_cpp::get_package_share_directory( robotPackage );
        std::string       taskFile         = declare_parameter( "task_file", std::string(), describeParameter( "OCS2 task file; empty: go2_description config/ocs2/task.info." ) );
        std::string       urdfFile         = declare_parameter( "urdf_file", std::string(), describeParameter( "Robot URDF; empty: go2_description urdf/robot.urdf." ) );
        taskFile = taskFile.empty() ? descriptionShare + "/config/ocs2/task.info"   : taskFile;
        urdfFile = urdfFile.empty() ? descriptionShare + "/urdf/robot.urdf"         : urdfFile;


        jointNames = declare_parameter( "joints", DEFAULT_JOINT_NAMES, describeParameter( "Controller joint order FL, FR, RL, RR (hip, thigh, calf); must equal the effort controller's." ) );
        const std::vector<std::string> deprecatedJointNames = declare_parameter( "joint_names", std::vector<std::string>(), describeParameter( "Deprecated name of joints." ) );
        if ( !deprecatedJointNames.empty() )
        {
            RCLCPP_WARN( get_logger(), "joint_names is deprecated; use joints" );
            jointNames = deprecatedJointNames;
        }
        if ( jointNames != DEFAULT_JOINT_NAMES )
        {
            throw std::invalid_argument( "joints must be the Go2 effort-controller order FL, FR, RL, RR (hip, thigh, calf)" );
        }


        measuredModel = std::make_unique<ocs2::PinocchioInterface>( ocs2::centroidal_model::createPinocchioInterface( urdfFile, jointNames ) );
        desiredModel  = std::make_unique<ocs2::PinocchioInterface>( *measuredModel );
        const pinocchio::Model & model = measuredModel->getModel();
        if ( model.nq != 18 || model.nv != 18 )
        {
            throw std::invalid_argument( "WBC model must have the 18-coordinate translation + ZYX root chart" );
        }


        // torque limits per joint from task.info torqueLimitsTask, each inside the URDF effort limit
        Eigen::Vector3d legTorqueLimits;
        ocs2::loadData::loadEigenMatrix( taskFile, "torqueLimitsTask", legTorqueLimits );
        for ( size_t i = 0; i < jointNames.size(); ++i )
        {
            const pinocchio::JointIndex jointId = model.getJointId( jointNames[ i ] );
            const bool isOrderMatched = jointId < static_cast<pinocchio::JointIndex>( model.njoints ) &&
                                        model.joints[ jointId ].idx_q() == static_cast<int>( i + 6 ) &&
                                        model.joints[ jointId ].idx_v() == static_cast<int>( i + 6 );
            if ( !isOrderMatched )
            {
                throw std::invalid_argument( "Model joint order differs from joint_names" );
            }
            tickParameters.torqueLimits[ i ] = legTorqueLimits[ i % 3 ];
            if ( !( tickParameters.torqueLimits[ i ] > 0.0 && tickParameters.torqueLimits[ i ] <= model.effortLimit[ i + 6 ] ) )
            {
                throw std::invalid_argument( "task.info torque limit outside the URDF effort limit" );
            }
        }
        for ( const std::string & footName : FOOT_FRAME_NAMES )
        {
            if ( !model.existFrame( footName ) )
            {
                throw std::invalid_argument( "Missing foot frame " + footName );
            }
        }
        tickParameters.mass = pinocchio::computeTotalMass( model );


        // --- numerical parameters. Commissioning parameters have no default: every missing, non-finite or
        // out-of-range one is collected and reported together, so the node never starts on a guessed number.
        std::vector<std::string> invalidParameters;
        const auto declarePositive = [ this, &invalidParameters ]( const std::string & name, double defaultValue, const std::string & description, bool isLiveTunable = false ){
            const double value = declare_parameter( name, defaultValue, describeParameter( description, isLiveTunable ) );
            if ( !( value > 0.0 && std::isfinite( value ) ) ) invalidParameters.push_back( name );
            return value;
        };
        const auto declareNonnegative = [ this, &invalidParameters ]( const std::string & name, double defaultValue, const std::string & description, bool isLiveTunable = false ){
            const double value = declare_parameter( name, defaultValue, describeParameter( description, isLiveTunable ) );
            if ( !( value >= 0.0 && std::isfinite( value ) ) ) invalidParameters.push_back( name );
            return value;
        };
        const auto loadTaskValue = [ &taskFile ]( const std::string & key ){
            double value = std::numeric_limits<double>::quiet_NaN();
            ocs2::loadData::loadCppDataType( taskFile, key, value );
            return value;
        };


        // reference-controller values for the same friction pyramid and Cartesian swing PD law (task.info)
        tickParameters.frictionCoefficient = declarePositive( "friction_coefficient", loadTaskValue( "frictionConeTask.frictionCoefficient" ), "Friction coefficient mu of the inner pyramid; default task.info frictionConeTask.", true );
        tickParameters.taskSettings.kp     = declareNonnegative( "swing_kp", loadTaskValue( "swingLegTask.kp" ), "Swing-foot position gain, s^-2; default task.info swingLegTask.kp.", true );
        tickParameters.taskSettings.kd     = declareNonnegative( "swing_kd", loadTaskValue( "swingLegTask.kd" ), "Swing-foot velocity gain, s^-1; default task.info swingLegTask.kd.", true );


        // task weights: no approved value (task.info's row multipliers are the reference controller's convention)
        tickParameters.taskSettings.baseWeight  = declareNonnegative( "base_acceleration_weight", MISSING_COMMISSIONING_VALUE, "Base acceleration task weight; tuning value (tuning_config.yaml).", true );
        tickParameters.taskSettings.swingWeight = declareNonnegative( "swing_weight", MISSING_COMMISSIONING_VALUE, "Swing-foot task weight; tuning value (tuning_config.yaml).", true );
        tickParameters.taskSettings.forceWeight = declareNonnegative( "contact_force_weight", MISSING_COMMISSIONING_VALUE, "Contact-force task weight; tuning value (tuning_config.yaml).", true );


        // ages and timing // MARK: Test this!! make it less strict, you may possibly test multiple at once, loosening it.
        stateMaxAge     = declarePositive( "state_max_age", MISSING_COMMISSIONING_VALUE, "Oldest admissible odometry and joint-state stamp, and the largest derivative interval, s." );
        stateMaxSkew    = declarePositive( "state_max_skew", MISSING_COMMISSIONING_VALUE, "Largest odometry to joint-state stamp difference, and the widest interpolation bracket, s." );
        policyMaxAge    = declarePositive( "policy_max_age", MISSING_COMMISSIONING_VALUE, "Oldest admissible policy init_observation.time, s." );
        controlDeadline = declarePositive( "control_deadline", MISSING_COMMISSIONING_VALUE, "Steady-clock budget from tick start to dispatch, s." );
        contactMaxAge   = declarePositive( "contact_max_age", DEFAULT_CONTACT_MAX_AGE, "Oldest admissible measured-contact stamp, s." );
        terrainTimeout  = declarePositive( "terrain_timeout", DEFAULT_TERRAIN_TIMEOUT, "Oldest admissible elevation map at a touchdown, s." );
        clockSkewTolerance = declareNonnegative( "clock_skew_tolerance", DEFAULT_CLOCK_SKEW_TOLERANCE, "How far a source stamp may lie after the node clock (sim /clock behind the sensor stamps), s." );


        // acceptance tolerances // MARK: Test this!! make it less strict, you may possibly test multiple at once, loosening it.
        WbcAcceptanceTolerances & tolerances = tickParameters.tolerances;
        tolerances.minimumReciprocalCondition = declarePositive( "minimum_reciprocal_condition", MISSING_COMMISSIONING_VALUE, "rcond floor of A_b and |cos pitch| floor, in (0, 1]." );
        tolerances.linearMomentum             = declarePositive( "linear_momentum_tolerance", MISSING_COMMISSIONING_VALUE, "Velocity reconstruction residual, linear rows, kg m/s." );
        tolerances.angularMomentum            = declarePositive( "angular_momentum_tolerance", MISSING_COMMISSIONING_VALUE, "Velocity reconstruction residual, angular rows, kg m^2/s." );
        tolerances.linearMomentumRate         = declarePositive( "linear_momentum_rate_tolerance", MISSING_COMMISSIONING_VALUE, "Acceleration reconstruction residual, linear rows, N." );
        tolerances.angularMomentumRate        = declarePositive( "angular_momentum_rate_tolerance", MISSING_COMMISSIONING_VALUE, "Acceleration reconstruction residual, angular rows, N m." );
        tolerances.baseForce                  = declarePositive( "base_force_residual", MISSING_COMMISSIONING_VALUE, "QP dynamics rows 0-2 residual, N." );
        tolerances.generalizedTorque          = declarePositive( "generalized_torque_residual", MISSING_COMMISSIONING_VALUE, "QP dynamics rows 3-17 residual, N m." );
        tolerances.stanceAcceleration         = declarePositive( "stance_acceleration_residual", MISSING_COMMISSIONING_VALUE, "QP planned-stance rows residual, m/s^2." );
        tolerances.swingForce                 = declarePositive( "swing_force_residual", MISSING_COMMISSIONING_VALUE, "QP planned-swing rows residual, N." );
        tolerances.frictionForce              = declarePositive( "friction_force_residual", MISSING_COMMISSIONING_VALUE, "QP friction rows residual, N." );


        tickParameters.maximumWorkingSetRecalculations = declare_parameter( "max_working_set_recalculations", DEFAULT_MAX_WORKING_SET_RECALCULATIONS,
                                                                            describeParameter( "qpOASES nWSR, active-set iteration budget." ) );
        double controlRate = declarePositive( "update_rate", DEFAULT_CONTROL_RATE, "Control rate, Hz." );
        const double deprecatedControlRate = declare_parameter( "control_rate", std::numeric_limits<double>::quiet_NaN(), describeParameter( "Deprecated name of update_rate." ) );
        if ( std::isfinite( deprecatedControlRate ) )
        {
            RCLCPP_WARN( get_logger(), "control_rate is deprecated; use update_rate" );
            controlRate = deprecatedControlRate;
        }


        if ( !invalidParameters.empty() )
        {
            std::string names;
            for ( const std::string & name : invalidParameters ) names += " " + name;
            throw std::invalid_argument( "wbc_node needs positive finite (weights and gains: nonnegative finite) startup values for:" + names +
                                         " (see config/core/wbc_commissioning.yaml and config/tuning_config.yaml)" );
        }
        if ( tolerances.minimumReciprocalCondition > 1.0 || tickParameters.maximumWorkingSetRecalculations <= 0 )
        {
            throw std::invalid_argument( "minimum_reciprocal_condition must be in (0, 1] and max_working_set_recalculations positive" );
        }


        // --- live tuning (rqt_reconfigure, ros2 param set): the tuning parameters are range-checked here and written
        // into tickParameters; the single-threaded container runs this between control ticks, so the next tick uses them
        // and a rejected set leaves every value unchanged
        tuningCallbackHandle = add_on_set_parameters_callback( [ this ]( const std::vector<rclcpp::Parameter> & parameters ){
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            const std::set<std::string> tuningNames{ "friction_coefficient", "swing_kp", "swing_kd", "base_acceleration_weight", "swing_weight", "contact_force_weight" };
            for ( const rclcpp::Parameter & parameter : parameters )
            {
                if ( !tuningNames.count( parameter.get_name() ) ) continue;  // every other parameter is read-only or declared after this callback
                const double value      = parameter.as_double();
                const bool   isPositive = parameter.get_name() == "friction_coefficient";
                if ( !( std::isfinite( value ) && ( isPositive ? value > 0.0 : value >= 0.0 ) ) )
                {
                    result.successful = false;
                    result.reason     = parameter.get_name() + ( isPositive ? " must be positive and finite" : " must be nonnegative and finite" );
                    return result;
                }
            }
            for ( const rclcpp::Parameter & parameter : parameters )
            {
                const std::string & name = parameter.get_name();
                if ( !tuningNames.count( name ) ) continue;
                if ( name == "friction_coefficient" )     tickParameters.frictionCoefficient      = parameter.as_double();
                if ( name == "swing_kp" )                 tickParameters.taskSettings.kp          = parameter.as_double();
                if ( name == "swing_kd" )                 tickParameters.taskSettings.kd          = parameter.as_double();
                if ( name == "base_acceleration_weight" ) tickParameters.taskSettings.baseWeight  = parameter.as_double();
                if ( name == "swing_weight" )             tickParameters.taskSettings.swingWeight = parameter.as_double();
                if ( name == "contact_force_weight" )     tickParameters.taskSettings.forceWeight = parameter.as_double();
                RCLCPP_INFO( get_logger(), "tuning: %s = %g from the next control tick", name.c_str(), parameter.as_double() );
            }
            return result;
        } );


        // --- frames and startup selections (structural; never switched at runtime)
        odomFrame = declare_parameter( "odom_frame", std::string( DEFAULT_ODOM_FRAME ), describeParameter( "Header frame of the odometry and elevation map." ) );
        baseFrame = declare_parameter( "base_name", std::string( DEFAULT_BASE_FRAME ), describeParameter( "Child frame of the odometry (the base link)." ) );
        const std::string deprecatedBaseFrame = declare_parameter( "base_frame", std::string(), describeParameter( "Deprecated name of base_name." ) );
        if ( !deprecatedBaseFrame.empty() )
        {
            RCLCPP_WARN( get_logger(), "base_frame is deprecated; use base_name" );
            baseFrame = deprecatedBaseFrame;
        }


        const std::string contactGeometry = declare_parameter( "contact_geometry", std::string( DEFAULT_CONTACT_GEOMETRY ), describeParameter( "terrain (frozen normal at measured touchdown) or world_up." ) );
        const std::string sampleTime      = declare_parameter( "sample_time", std::string( DEFAULT_SAMPLE_TIME ), describeParameter( "aligned_state (newest common measured stamp) or current_tick." ) );
        const std::string frameFallback   = declare_parameter( "contact_frame_fallback", std::string( DEFAULT_CONTACT_FRAME_FALLBACK ),
                                                               describeParameter( "terrain geometry, a planned stance leg without a valid frame: world_up (R_WC = I for that leg, the tick is solved) or reject (the tick is rejected)." ) );
        if ( ( contactGeometry != "terrain" && contactGeometry != "world_up" ) || ( sampleTime != "aligned_state" && sampleTime != "current_tick" ) ||
             ( frameFallback != "world_up" && frameFallback != "reject" ) )
        {
            throw std::invalid_argument( "contact_geometry must be terrain or world_up, sample_time aligned_state or current_tick, contact_frame_fallback world_up or reject" );
        }
        isTerrainContactGeometry    = contactGeometry == "terrain";
        isWorldUpFrameFallback      = frameFallback == "world_up";
        isCurrentTickSampleTime     = sampleTime == "current_tick";

        // fall-audit selections (docs/notes/custom_stack_fall_audit_2026-12-06.md): the defaults keep the earlier behaviour
        const std::string switchHandling  = declare_parameter( "contact_switch_handling", std::string( DEFAULT_CONTACT_SWITCH_HANDLING ),
                                                               describeParameter( "strict (reject ticks across a contact switch) or continuous (qddot* = 0 without a predecessor, interpolate and dispatch across switches)." ) );
        const std::string controlClock    = declare_parameter( "control_clock", std::string( DEFAULT_CONTROL_CLOCK ),
                                                               describeParameter( "steady (wall timer) or ros (node clock: simulated time with use_sim_time)." ) );
        const std::string frictionPyramid = declare_parameter( "friction_pyramid", std::string( DEFAULT_FRICTION_PYRAMID ),
                                                               describeParameter( "inner (mu / sqrt 2 per face, inside the cone) or outer (mu per face, legubiao's)." ) );
        if ( ( switchHandling != "strict" && switchHandling != "continuous" ) || ( controlClock != "steady" && controlClock != "ros" ) ||
             ( frictionPyramid != "inner" && frictionPyramid != "outer" ) )
        {
            throw std::invalid_argument( "contact_switch_handling must be strict or continuous, control_clock steady or ros, friction_pyramid inner or outer" );
        }
        isContinuousAcrossSwitches            = switchHandling == "continuous";
        tickParameters.isOuterFrictionPyramid = frictionPyramid == "outer";
        const bool isNodeClockTimer           = controlClock == "ros";

        const std::string tickResponse    = declare_parameter( "rejected_tick_response", std::string( DEFAULT_REJECTED_TICK_RESPONSE ),
                                                               describeParameter( "hold (send nothing on a rejected tick) or resend_last (re-send the last torque while younger than state_max_age)." ) );
        const std::string regularisation  = declare_parameter( "qp_regularisation", std::string( DEFAULT_QP_REGULARISATION ),
                                                               describeParameter( "none or qpoases (qpOASES enableRegularisation)." ) );
        const std::string duplicateStamps = declare_parameter( "joint_state_duplicate_stamps", std::string( DEFAULT_JOINT_STATE_DUPLICATE_STAMPS ),
                                                               describeParameter( "reject or replace (a joint state repeating the previous stamp replaces it)." ) );
        if ( ( tickResponse != "hold" && tickResponse != "resend_last" ) || ( regularisation != "none" && regularisation != "qpoases" ) ||
             ( duplicateStamps != "reject" && duplicateStamps != "replace" ) )
        {
            throw std::invalid_argument( "rejected_tick_response must be hold or resend_last, qp_regularisation none or qpoases, joint_state_duplicate_stamps reject or replace" );
        }
        isLastTorqueResent             = tickResponse == "resend_last";
        tickParameters.isQpRegularised = regularisation == "qpoases";
        isEqualJointStampReplaced      = duplicateStamps == "replace";

        isFeedbackDiagnosticEnabled = declare_parameter( "feedback_diagnostics", true, describeParameter( "Publish u_ff + K (x_meas - x_nom) on ~/evaluated_policy_input; never dispatched." ) );


        // --- ROS interfaces. Sensor streams are best effort; the policy is reliable and transient local, depth 1
        // (matching the MPC publisher); the torque output is best effort, depth 1 (matching execution_interface).
        const rclcpp::QoS stateQos  = rclcpp::SensorDataQoS();
        const rclcpp::QoS policyQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local(); // MARK: Test this!! make it less strict, you may possibly test multiple at once, loosening it.
        const rclcpp::QoS torqueQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).best_effort(); // MARK: Test this!! make it less strict, you may possibly test multiple at once, loosening it.


        // topic names ( subscribers.<name>.topic_name, publishers.<name>.topic_name; defaults: the names used before ) and
        // publisher rates ( publishers.<name>.fps, Hz; 0 publishes every message ), read once at start
        const std::string mpcPolicyTopicName = declare_parameter( "subscribers.mpc_policy.topic_name", std::string( "mpc_policy" ), describeParameter( "Topic of the mpc_policy subscriber." ) );
        const std::string odomTopicName = declare_parameter( "subscribers.odom.topic_name", std::string( "odom" ), describeParameter( "Topic of the odom subscriber." ) );
        const std::string jointStatesTopicName = declare_parameter( "subscribers.joint_states.topic_name", std::string( "joint_states" ), describeParameter( "Topic of the joint_states subscriber." ) );
        const std::string measuredContactTopicName = declare_parameter( "subscribers.measured_contact.topic_name", std::string( "state_estimation/measured_contact" ), describeParameter( "Topic of the measured_contact subscriber." ) );
        const std::string elevationMapTopicName = declare_parameter( "subscribers.elevation_map.topic_name", std::string( "elevation_mapping_node/elevation_map_raw" ), describeParameter( "Topic of the elevation_map subscriber." ) );
        const std::string statusTopicName = declare_parameter( "publishers.status.topic_name", std::string( "~/status" ), describeParameter( "Topic of the status publisher." ) );
        statusFps = declare_parameter( "publishers.status.fps", 0.0, describeParameter( "Most status messages per second, Hz; 0 publishes every one." ) );
        if ( !( std::isfinite( statusFps ) && statusFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.status.fps must be finite and nonnegative" );
        }
        const std::string evaluatedPolicyInputTopicName = declare_parameter( "publishers.evaluated_policy_input.topic_name", std::string( "~/evaluated_policy_input" ), describeParameter( "Topic of the evaluated_policy_input publisher." ) );
        evaluatedPolicyInputFps = declare_parameter( "publishers.evaluated_policy_input.fps", 0.0, describeParameter( "Most evaluated_policy_input messages per second, Hz; 0 publishes every one." ) );
        if ( !( std::isfinite( evaluatedPolicyInputFps ) && evaluatedPolicyInputFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.evaluated_policy_input.fps must be finite and nonnegative" );
        }

        // the torque command has no fps: skipping torques would starve the actuators ( its rate is update_rate )
        const std::string jointEffortCommandTopicName = declare_parameter( "publishers.joint_effort_command.topic_name", std::string( "ctrl_msgs/joint_effort_command" ),
                                                                           describeParameter( "Topic of the joint effort command publisher (no fps: every control tick)." ) );

        statusPublisher = create_publisher<std_msgs::msg::String>( statusTopicName, rclcpp::QoS( 10 ).reliable() );
        if ( isFeedbackDiagnosticEnabled )
        {
            evaluatedPolicyInputPublisher = create_publisher<std_msgs::msg::Float64MultiArray>( evaluatedPolicyInputTopicName, stateQos );
        }
        commandPublisher = create_publisher<traversability_aware_legged_interfaces::msg::JointEffortCommand>(
            jointEffortCommandTopicName, torqueQos );


        policySubscription      = create_subscription<ocs2_msgs::msg::MpcFlattenedController>( mpcPolicyTopicName, policyQos, std::bind( &WbcNode::policyCallback, this, std::placeholders::_1, std::placeholders::_2 ) );
        odometrySubscription    = create_subscription<nav_msgs::msg::Odometry>( odomTopicName, stateQos, std::bind( &WbcNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( jointStatesTopicName, stateQos, std::bind( &WbcNode::jointStatesCallback, this, std::placeholders::_1 ) );
        measuredContactSubscription = create_subscription<traversability_aware_legged_interfaces::msg::MeasuredFootContact>(
            measuredContactTopicName, rclcpp::QoS( 10 ).reliable(), std::bind( &WbcNode::measuredContactCallback, this, std::placeholders::_1 ) );
        if ( isTerrainContactGeometry )
        {
            elevationMapSubscription = create_subscription<grid_map_msgs::msg::GridMap>( elevationMapTopicName, rclcpp::QoS( 1 ).reliable(),
                                                                                         std::bind( &WbcNode::elevationMapCallback, this, std::placeholders::_1 ) );
        }


        // control_clock: steady ticks on wall time; ros ticks on the node clock, which follows /clock in simulation
        const std::chrono::duration<double> controlPeriod( 1.0 / controlRate );
        // Reference: contract:wbc-control-clock
        controlTimer = isNodeClockTimer ? rclcpp::create_timer( this, get_clock(), rclcpp::Duration( controlPeriod ), std::bind( &WbcNode::controlTimerCallback, this ) )
                                        : create_wall_timer( controlPeriod, std::bind( &WbcNode::controlTimerCallback, this ) );
    }


    // Subscribers: convert, check the source contract, and store at the source stamp

    void WbcNode::policyCallback( ocs2_msgs::msg::MpcFlattenedController::ConstSharedPtr message, const rclcpp::MessageInfo & messageInfo )
    {


        // pseudo-code:
        // writer = DDS publisher identity; reject unknown, retired, stale, or old epoch / sequence from the same writer
        // candidate = decodeWbcPolicy( message )
        // new writer or epoch: retire the previous writer, prime the derivative history again
        // store the policy and its identity


        const std::string writer = getPublisherIdentity( messageInfo );
        const double      origin = message->init_observation.time;
        const bool isSameSession = writer == policyWriter && message->reset_epoch == policyEpoch;
        const bool isNewer       = writer != policyWriter || message->reset_epoch > policyEpoch ||
                                   ( isSameSession && message->policy_sequence > policySequence && origin >= policyOrigin );
        if ( writer.empty() || retiredPolicyWriters.count( writer ) > 0 || !isSourceStampFresh( origin, now().seconds(), policyMaxAge, clockSkewTolerance ) || !isNewer ||
             ( writer != policyWriter && policy.has_value() && origin < policyOrigin ) )
        {
            publishStatus( "Rejected policy: unknown or retired writer, stale origin, or out of order" ); // MARK: Test this!! make it less strict, you may possibly test multiple at once, loosening it.
            return;
        }


        ocs2::PrimalSolution candidate;
        try
        {
            candidate = decodeWbcPolicy( *message );
        }
        catch ( const std::exception & error )
        {
            publishStatus( std::string( "Rejected policy: " ) + error.what() );
            return;
        }


        if ( !isSameSession )
        {
            if ( !policyWriter.empty() && writer != policyWriter )
            {
                retiredPolicyWriters.insert( policyWriter );
            }
            jointVelocityHistory = DesiredJointVelocityHistory();
            lastDispatch.reset();
        }
        policy         = std::move( candidate );
        policyWriter   = writer;
        policyOrigin   = origin;
        policyEpoch    = message->reset_epoch;
        policySequence = message->policy_sequence;
    }


    void WbcNode::odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message )
    {


        // pseudo-code:
        // require odom / base frames;  record = convertMeasuredBase( message ), fresh;  append in stamp order


        try
        {
            if ( message->header.frame_id != odomFrame || message->child_frame_id != baseFrame )
            {
                throw std::runtime_error( "Odometry frames differ from odom_frame / base_frame" );
            }
            const StampedBase record = convertMeasuredBase( *message );
            if ( !isSourceStampFresh( record.stamp, now().seconds(), stateMaxAge, clockSkewTolerance ) )
            {
                throw std::runtime_error( "Stale odometry" );
            }
            updateRecordBuffer( baseRecords, record, stateMaxAge + contactMaxAge );
        }
        catch ( const std::exception & error )
        {
            publishStatus( std::string( "Rejected odometry: " ) + error.what() );
        }
    }


    void WbcNode::jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message )
    {


        // pseudo-code:
        // values = convertJointStateMessageToJointVectors( message, controller order ), finite, fresh;  append in stamp order


        try
        {
            const double stamp = terrain_aware_legged_mpc::convertTimeToSeconds( message->header.stamp );
            if ( !isSourceStampFresh( stamp, now().seconds(), stateMaxAge, clockSkewTolerance ) )
            {
                throw std::runtime_error( "Stale joint states" );
            }
            const terrain_aware_legged_mpc::JointVectors values = terrain_aware_legged_mpc::convertJointStateMessageToJointVectors( *message, jointNames );
            if ( !values.positions.allFinite() || !values.velocities.allFinite() )
            {
                throw std::runtime_error( "Nonfinite joint state" );
            }
            updateRecordBuffer( jointRecords, StampedJoints{ stamp, values }, stateMaxAge + contactMaxAge, isEqualJointStampReplaced );
        }
        catch ( const std::exception & error )
        {
            publishStatus( std::string( "Rejected joint states: " ) + error.what() );
        }
    }


    void WbcNode::measuredContactCallback( traversability_aware_legged_interfaces::msg::MeasuredFootContact::ConstSharedPtr message )
    {


        // pseudo-code:
        // require leg < 4, fresh force stamp, a frame, 0 <= touchdown <= stamp;  append to that leg's records


        try
        {
            const double stamp = terrain_aware_legged_mpc::convertTimeToSeconds( message->header.stamp );
            if ( message->foot_index >= 4 || !isSourceStampFresh( stamp, now().seconds(), contactMaxAge, clockSkewTolerance ) || message->header.frame_id.empty() ||
                 !std::isfinite( message->touchdown_time ) || message->touchdown_time < 0.0 || message->touchdown_time > stamp )
            {
                throw std::runtime_error( "Invalid leg, stamp, frame or touchdown provenance" );
            }
            updateRecordBuffer( contactRecords[ message->foot_index ], ContactRecord{ stamp, message->touchdown_time, message->in_contact }, stateMaxAge );
        }
        catch ( const std::exception & error )
        {
            publishStatus( std::string( "Rejected measured contact: " ) + error.what() );
        }
    }


    void WbcNode::elevationMapCallback( grid_map_msgs::msg::GridMap::ConstSharedPtr message )
    {


        // pseudo-code:
        // require a fresh stamp, the odom frame and an elevation layer;  terrain = convertGridMapToTerrainMap;  append


        try
        {
            const double stamp = terrain_aware_legged_mpc::convertTimeToSeconds( message->header.stamp );
            if ( !isSourceStampFresh( stamp, now().seconds(), terrainTimeout, clockSkewTolerance ) || message->header.frame_id != odomFrame )
            {
                throw std::runtime_error( "Stale map or map frame differs from odom_frame" );
            }
            grid_map::GridMap gridMap;
            if ( !grid_map::GridMapRosConverter::fromMessage( *message, gridMap, { "elevation" }, false, false ) || !gridMap.exists( "elevation" ) )
            {
                throw std::runtime_error( "Invalid elevation grid" );
            }
            updateRecordBuffer( mapRecords, MapRecord{ stamp, locomotion_reference::convertGridMapToTerrainMap( gridMap ) }, terrainTimeout + stateMaxAge );
        }
        catch ( const std::exception & error )
        {
            publishStatus( std::string( "Rejected elevation map: " ) + error.what() );
        }
    }


    std::array<Eigen::Matrix3d, 4> WbcNode::buildTerrainContactFrames( double time, const ContactFlags & flags )
    {


        // Reference: contract:wbc-terrain-contact-frames
        // Companion: ../pseudocode/wbc_pseudo.md#buildterraincontactframes-pseudocode
        // pseudo-code:
        // for each foot i: record = newest measured contact at or before t (fresh); report a planned / measured disagreement
        //     lift-off or a different touchdown: retire the frozen contact
        //     planned stance: require stance and an observed touchdown
        //         not frozen: map = newest map at or before the touchdown (fresh); p_i = FK( measured state at touchdown )
        //                     n = normal( map, p_i ) (reject unknown); freeze R_WC,i = buildContactFrame( least-aligned axis, n )
        //         R_WC,i = frozen frame
        // a planned stance leg without a valid frame: R_WC,i = I and report ( world_up fallback ) | reject the tick ( reject )


        std::array<Eigen::Matrix3d, 4> frames = buildFlatGroundContactFrames();
        std::string rejection;
        for ( size_t i = 0; i < 4; ++i )
        {
            const std::deque<ContactRecord> & records = contactRecords[ i ];
            const auto newest = std::upper_bound( records.begin(), records.end(), time, []( double t, const ContactRecord & record ){ return t < record.stamp; } );
            if ( newest == records.begin() || !isSourceStampFresh( std::prev( newest )->stamp, time, contactMaxAge ) )
            {
                if ( flags[ i ] && rejection.empty() )
                {
                    rejection = "Missing or stale measured contact for leg " + std::to_string( i );
                }
                continue;
            }

            const ContactRecord & record = *std::prev( newest );
            if ( flags[ i ] != record.isInStance )
            {
                publishStatus( "Planned and measured contact disagree on leg " + std::to_string( i ) );
            }
            if ( !record.isInStance || ( frozenContacts[ i ] && frozenContacts[ i ]->touchdown != record.touchdown ) )
            {
                frozenContacts[ i ].reset();
            }
            if ( !record.isInStance )
            {
                if ( flags[ i ] && rejection.empty() )
                {
                    rejection = "No measured support for planned stance leg " + std::to_string( i );
                }
                continue;
            }

            try
            {
                if ( !frozenContacts[ i ] )
                {

                    // An already-loaded foot may predate the estimator. Use contemporaneous measured stance evidence
                    // and a causal map, while keeping the unknown touchdown marker in the cached identity.
                    const double geometryTime = record.touchdown > 0.0 ? record.touchdown : time;
                    const auto newestMap = std::upper_bound( mapRecords.begin(), mapRecords.end(), geometryTime,
                        []( double stamp, const MapRecord & map ){ return stamp < map.stamp; } );
                    if ( newestMap == mapRecords.begin() || !isSourceStampFresh( std::prev( newestMap )->stamp, geometryTime, terrainTimeout ) )
                    {
                        throw std::runtime_error( "No causal fresh map for contact geometry" );
                    }
                    const MapRecord & map = *std::prev( newestMap );
                    const auto stateAtContact = convertMeasuredState( baseRecords, jointRecords, geometryTime, stateMaxSkew, ocs2::ModeSchedule() );
                    const auto footPositions = terrain_aware_legged_mpc::computeFootPositions( *measuredModel,
                        terrain_aware_legged_mpc::getGeneralizedConfigurationFromRigidBodyState( stateAtContact ) );
                    const auto normal = map.terrain.computeSurfaceNormal( footPositions[ i ].head<2>() );
                    if ( !normal || !normal->allFinite() || normal->z() <= 0.0 )
                    {
                        throw std::runtime_error( "Unknown terrain normal for contact geometry" );
                    }

                    const Eigen::Vector3d unitNormal = normal->normalized();
                    Eigen::Index axis;
                    unitNormal.cwiseAbs().minCoeff( &axis );
                    frozenContacts[ i ] = FrozenContact{ record.touchdown, map.stamp, footPositions[ i ],
                        terrain_aware_legged_mpc::buildContactFrame( Eigen::Vector3d::Unit( axis ), unitNormal ) };
                }
                if ( flags[ i ] )
                {
                    frames[ i ] = frozenContacts[ i ]->frame;
                }
            }
            catch ( const std::exception & error )
            {
                if ( flags[ i ] && rejection.empty() )
                {
                    rejection = "Leg " + std::to_string( i ) + ": " + error.what();
                }
            }
        }
        if ( !rejection.empty() )
        {
            if ( !isWorldUpFrameFallback )
            {
                throw std::runtime_error( rejection );
            }
            publishStatus( rejection + " (flat-ground frame used)" );   // frames[ i ] of every failed leg is still I
        }

        return frames;
    }


    void WbcNode::publishContactDiagnostics( double time, const ContactFlags & flags )
    {


        // pseudo-code:
        // for each foot: report a missing or stale measured contact, or a planned / measured disagreement; never reject


        for ( size_t i = 0; i < 4; ++i )
        {
            const std::deque<ContactRecord> & records = contactRecords[ i ];
            const auto newest = std::upper_bound( records.begin(), records.end(), time, []( double t, const ContactRecord & record ){ return t < record.stamp; } );
            if ( newest == records.begin() || !isSourceStampFresh( std::prev( newest )->stamp, time, contactMaxAge ) )
            {
                publishStatus( "Measured contact missing or stale for leg " + std::to_string( i ) );
            }
            else if ( flags[ i ] != std::prev( newest )->isInStance )
            {
                publishStatus( "Planned and measured contact disagree on leg " + std::to_string( i ) );
            }
        }
    }


    void WbcNode::publishStatus( const std::string & reason )
    {
        std_msgs::msg::String message;
        message.data = "tick=" + std::to_string( tickCount ) + " writer=" + policyWriter + " epoch=" + std::to_string( policyEpoch ) +
                       " sequence=" + std::to_string( policySequence ) + " " + reason;

        // publishers.status.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        const double statusClockTime = get_clock()->now().seconds();
        if ( !( statusFps > 0.0 && statusClockTime >= lastStatusMessageTime && statusClockTime - lastStatusMessageTime < 1.0 / statusFps ) )
        {
            lastStatusMessageTime = statusClockTime;
            statusPublisher->publish( message );
        }
    }


    void WbcNode::resetInputs()
    {
        policy.reset();
        baseRecords.clear();
        jointRecords.clear();
        mapRecords.clear();
        contactRecords       = {};
        frozenContacts       = {};
        jointVelocityHistory = DesiredJointVelocityHistory();
        lastDispatch.reset();
    }


    // Control update: freeze one snapshot, run the tick, dispatch only an accepted result

    void WbcNode::controlTimerCallback()
    {


        // Reference: contract:wbc-rejected-tick-response
        // Companion: ../pseudocode/wbc_pseudo.md#r1-respond-to-a-rejected-tick
        // pseudo-code:
        // if dispatchControlTick(): return
        // resend_last and isLastTorqueResendable( last dispatch, now, state_max_age ): publish the last reference and torque again
        // hold: nothing ( the effort controller keeps the last torque until the execution_interface watchdog )


        if ( dispatchControlTick() || !isLastTorqueResent )
        {
            return;
        }
        const double retryTime = now().seconds();
        if ( lastDispatch && policy && lastDispatch->policySequence == policySequence &&
             isLastTorqueResendable( true, retryTime, lastDispatch->time, stateMaxAge ) &&
             isSourceStampFresh( policyOrigin, retryTime, policyMaxAge, clockSkewTolerance ) &&
             retryTime <= policy->timeTrajectory_.back() )
        {
            const auto & events = policy->modeSchedule_.eventTimes;
            if ( std::lower_bound( events.begin(), events.end(), lastDispatch->time ) ==
                 std::lower_bound( events.begin(), events.end(), retryTime ) )
            {
                commandPublisher->publish( lastDispatch->command );
            }
        }
    }


    bool WbcNode::isLastTorqueResendable( bool hasLastTorque, double now, double lastTime, double maximumAge )
    {


        // Reference: contract:wbc-rejected-tick-response
        // Companion: ../pseudocode/wbc_pseudo.md#r1-respond-to-a-rejected-tick
        // pseudo-code:
        // return hasLastTorque and now - lastTime <= maximumAge


        return hasLastTorque && now >= lastTime && now - lastTime <= maximumAge;
    }


    bool WbcNode::dispatchControlTick()
    {


        // Reference: contract:wbc-tick-dispatch
        // Companion: ../pseudocode/wbc_pseudo.md#controltimercallback-wbcnode-pseudocode
        // pseudo-code:
        // clock went back: resetInputs
        // require a policy, measurements, a fresh policy and bounded odometry / joint-state skew
        // t = newest common measured stamp ( aligned_state ) or the tick time ( current_tick );  require t fresh
        // sample = sampleWbcPolicy( policy, t );  qddot_j* = updateDesiredJointVelocityHistory( history, t, sample, events )
        // s = convertMeasuredState( buffers, t );  R_WC = terrain frames or flat frames ( + contact diagnostics )
        // feedback diagnostic: u = controller( t, x_est ), published, never dispatched
        // result = runWbc( { t, s, sample, qddot_j*, R_WC }, parameters, models )
        // require: accepted, policy and state still fresh at dispatch, same contact phase, deadline met
        // publish tau and qdot_j*( t ) together on ctrl_msgs/joint_effort_command, remember them and
        // return true; otherwise publish the reason, no torque, and return false


        const std::chrono::steady_clock::time_point started  = std::chrono::steady_clock::now();
        const double                                tickTime = now().seconds();
        ++tickCount;
        if ( tickTime < lastClockTime )
        {
            resetInputs();
        }
        lastClockTime = tickTime;


        if ( !policy || baseRecords.empty() || jointRecords.empty() )
        {
            publishStatus( "Waiting for policy and measurements" );
            return false;
        }
        if ( !isSourceStampFresh( policyOrigin, tickTime, policyMaxAge, clockSkewTolerance ) || std::abs( baseRecords.back().stamp - jointRecords.back().stamp ) > stateMaxSkew )
        {
            publishStatus( "Stale policy or odometry / joint-state skew" );
            return false;
        }
        const double time = isCurrentTickSampleTime ? tickTime : std::min( baseRecords.back().stamp, jointRecords.back().stamp );
        if ( !isSourceStampFresh( time, tickTime, stateMaxAge, clockSkewTolerance ) )
        {
            publishStatus( "Stale evaluation time" );
            return false;
        }


        try
        {
            const NominalSample                  sample       = sampleWbcPolicy( *policy, time );
            const DesiredJointAccelerationResult acceleration = updateDesiredJointVelocityHistory( jointVelocityHistory, time, sample, policy->modeSchedule_.eventTimes, stateMaxAge,
                                                                                                     isContinuousAcrossSwitches );
            if ( !acceleration.isAvailable )
            {
                publishStatus( acceleration.reason );
                return false;
            }


            // continuous: the measured state is interpolated across a contact switch (an empty schedule has no events)
            const terrain_aware_legged_mpc::RigidBodyState measuredState = convertMeasuredState( baseRecords, jointRecords, time, stateMaxSkew,
                                                                                                 isContinuousAcrossSwitches ? ocs2::ModeSchedule() : policy->modeSchedule_ );
            const ContactFlags                             flags         = terrain_aware_legged_mpc::computeContactFlagsFromMode( sample.mode );
            std::array<Eigen::Matrix3d, 4>                 frames;
            if ( isTerrainContactGeometry )
            {
                frames = buildTerrainContactFrames( time, flags );
            }
            else
            {
                frames = buildFlatGroundContactFrames();
                publishContactDiagnostics( time, flags );
            }


            if ( isFeedbackDiagnosticEnabled )
            {
                const Eigen::VectorXd estimatedState = terrain_aware_legged_mpc::buildCentroidalState( measuredState, sample.state[ 9 ], *measuredModel, tickParameters.mass );
                const Eigen::VectorXd evaluated      = policy->controllerPtr_->computeInput( time, estimatedState );
                std_msgs::msg::Float64MultiArray diagnostic;
                diagnostic.data.assign( evaluated.data(), evaluated.data() + evaluated.size() );

                // publishers.evaluated_policy_input.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
                const double evaluatedPolicyInputClockTime = get_clock()->now().seconds();
                if ( !( evaluatedPolicyInputFps > 0.0 && evaluatedPolicyInputClockTime >= lastEvaluatedPolicyInputMessageTime && evaluatedPolicyInputClockTime - lastEvaluatedPolicyInputMessageTime < 1.0 / evaluatedPolicyInputFps ) )
                {
                    lastEvaluatedPolicyInputMessageTime = evaluatedPolicyInputClockTime;
                    evaluatedPolicyInputPublisher->publish( diagnostic );
                }
            }


            WbcModelWorkspaces  workspaces{ measuredModel.get(), desiredModel.get() };
            const WbcTickResult result = runWbc( WbcTickInputs{ time, measuredState, sample, acceleration.acceleration, frames }, tickParameters, workspaces );
            if ( !result.isAccepted )
            {
                publishStatus( result.reason );
                return false;
            }


            // Reference: eq:wbc-dispatch-deadline, contract:wbc-contact-switch-handling
            // Companion: terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md#f33-admit-an-accepted-solution-for-dispatch
            // dispatch gate: the solution must still be valid when it is sent
            const double dispatchTime = now().seconds();
            const std::vector<double> & events = policy->modeSchedule_.eventTimes;
            const bool isSamePhase = isContinuousAcrossSwitches ||    // continuous: a switch between sample and dispatch is allowed
                                     std::upper_bound( events.begin(), events.end(), time ) == std::upper_bound( events.begin(), events.end(), dispatchTime );   // k( t ), R4
            const double elapsed   = std::chrono::duration<double>( std::chrono::steady_clock::now() - started ).count();
            if ( dispatchTime < tickTime || dispatchTime > policy->timeTrajectory_.back() || !isSourceStampFresh( policyOrigin, dispatchTime, policyMaxAge, clockSkewTolerance ) ||
                 !isSourceStampFresh( time, dispatchTime, stateMaxAge, clockSkewTolerance ) || !isSamePhase || elapsed > controlDeadline )
            {
                publishStatus( "Dispatch gate: policy or state expired, contact phase changed, or deadline exceeded" );
                return false;
            }


            const Eigen::VectorXd jointRateReference = sample.input.tail( result.torque.size() );
            traversability_aware_legged_interfaces::msg::JointEffortCommand command;
            std::copy_n( jointRateReference.data(), command.joint_rate_reference.size(), command.joint_rate_reference.begin() );
            std::copy_n( result.torque.data(), command.torque.size(), command.torque.begin() );
            commandPublisher->publish( command );
            lastDispatch = DispatchedCommand{ time, policySequence, command };
            return true;
        }
        catch ( const std::exception & error )
        {
            publishStatus( error.what() );
        }
        return false;
    }

}  // namespace terrain_aware_legged_wbc

RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_wbc::WbcNode )
