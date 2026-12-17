/**
 * @file MpcNode.cpp
 * @brief ROS 2 component of the Go2 MPC: builds the OCS2 problem once, solves on a timer, publishes the policy.
 */


// Register the input subscriptions.
// Register the policy publisher.
// Run the MPC update at the MPC rate.
// Subscription callbacks only store what arrived; the timer callback runs the solve and publishes.


#include "terrain_aware_legged_mpc/MpcNode.hpp"

#include <limits>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <cstdlib>
#include <functional>

#include <pinocchio/fwd.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_legged_robot/common/ModelSettings.h>
#include <ocs2_legged_robot/foot_planner/SwingTrajectoryPlanner.h>
#include <ocs2_legged_robot/gait/GaitSchedule.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_sqp/SqpSettings.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "locomotion_reference/nodes/MessageConversions.hpp"

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/CostManager.hpp"
#include "terrain_aware_legged_mpc/MessageConversions.hpp"
#include "terrain_aware_legged_mpc/OptimalControlProblem.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"


namespace
{

    /// Default MPC solve rate (update_rate), Hz; about 100 Hz, slower than the 200 Hz controller.
    constexpr double DEFAULT_MPC_RATE                     = 100.0;

    /// Default mpc_clock: steady | ros; steady keeps the earlier wall timer.
    constexpr char   DEFAULT_MPC_CLOCK[]                  = "steady";

    /// Default friction cone regularization epsilon^2, N^2; OCS2's default, keeps the cone differentiable at zero force.
    constexpr double DEFAULT_FRICTION_CONE_REGULARIZATION = 25.0;

    /// Gravitational acceleration along z of W, m/s^2.
    constexpr double GRAVITY                              = -9.81;

    /// Default of touchdown_xy_tracking; off keeps the comparison without XY touchdown terms until a weight is commissioned.
    constexpr bool   DEFAULT_TOUCHDOWN_XY_TRACKING        = false;

    /// Default of stale_cmd_vel_response: no new policy on a stale command (no motion command is injected).
    constexpr char   DEFAULT_STALE_CMD_VEL_RESPONSE[]     = "reject";

    /// Default of terrain_clearance; off because the barrier parameters are not commissioned.
    constexpr bool   DEFAULT_TERRAIN_CLEARANCE            = false;

    /// Number of solves per logged updateMpc timing (about 2 s at 100 Hz).
    constexpr int    SOLVE_TIMING_REPORT_COUNT            = 200;

    /// Default largest receipt age of the Twist command (cmd_vel_timeout), s; as footholds.yaml cmd_vel_timeout.
    constexpr double DEFAULT_CMD_VEL_TIMEOUT              = 0.5;

    /// Default largest source age of odometry, joint states, gait schedule and foothold plan (input_timeout), s; as footholds.yaml input_timeout.
    constexpr double DEFAULT_INPUT_TIMEOUT                = 0.1;

    /// Default clock skew tolerance, s; wbc.yaml clock_skew_tolerance is 0.005; Gazebo odometry led the bridged /clock by 1-10 ms (2026-12-06).
    constexpr double DEFAULT_CLOCK_SKEW_TOLERANCE         = 0.02;

    /// Default largest age of the elevation map behind the foothold plan (terrain_timeout), s; as footholds.yaml terrain_timeout.
    constexpr double DEFAULT_TERRAIN_TIMEOUT              = 2.0;

    /// Default odometry frame, as state_estimation.yaml odom_frame.
    constexpr char   DEFAULT_ODOM_FRAME[]                 = "odom";

    /// Default child frame of the odometry, as state_estimation.yaml base_frame.
    constexpr char   DEFAULT_BASE_FRAME[]                 = "base";

    /// Default foot sphere radius, m; the Go2 foot frame is the centre of its 0.02 m foot sphere (foothold height test).
    constexpr double DEFAULT_FOOT_RADIUS                  = 0.02;

    /// Default foothold height source; map: plan heights (with the bias correction) | stance_feet: T1 plane under the plan's xy.
    constexpr char   DEFAULT_FOOTHOLD_HEIGHT_SOURCE[]     = "map";

    /// Default of foothold_height_bias_correction; on because the estimator's z drifts against the map (no absolute height), seen 5-7 cm in sim.
    constexpr bool   DEFAULT_FOOTHOLD_BIAS_CORRECTION     = true;

    /// Default time constant of the foothold height bias low-pass, s; below a step's few touchdowns, far above the 3.3 Hz step rate.
    constexpr double DEFAULT_FOOTHOLD_BIAS_TIME_CONSTANT  = 0.5;

    /// Default largest magnitude of the foothold height bias, m; larger offsets point at a broken map or estimator, not drift.
    constexpr double DEFAULT_FOOTHOLD_BIAS_LIMIT          = 0.15;

    /// Default stand-up duration T_up, s; slow enough for the WBC torque limits from the lying pose.
    constexpr double DEFAULT_STAND_UP_DURATION            = 2.0;

    /// Change of the foothold height bias that triggers an INFO line, m.
    constexpr double FOOTHOLD_BIAS_LOG_CHANGE             = 0.01;

    /// Shortest period between INFO lines of the foothold height bias, s.
    constexpr double FOOTHOLD_BIAS_LOG_PERIOD             = 2.0;

    /// Default description package; holds the URDF and the OCS2 task and reference files.
    constexpr char   DEFAULT_ROBOT_DESCRIPTION_PACKAGE[]  = "go2_description";

    /// Default folder of the generated CppAD libraries, relative to $HOME; our own, separate from legubiao's.
    constexpr char   DEFAULT_MODEL_FOLDER_CPP_AD[]        = "ocs2_cpp_ad/terrain_aware_legged_mpc";

    /// Default joint names, model order FL, FR, RL, RR (hip, thigh, calf).
    const std::vector<std::string> DEFAULT_JOINT_NAMES = { "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                                                           "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                                                           "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                                                           "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint" };    // model order FL, FR, RL, RR

    /// Default foot frame names, order FL, FR, RL, RR.
    const std::vector<std::string> DEFAULT_FOOT_NAMES  = { "FL_foot", "FR_foot", "RL_foot", "RR_foot" };


    /**
     * Build a read-only parameter descriptor, since every mpc_node parameter is read once at startup.
     *
     * @param description  Text shown by ros2 param describe and rqt.
     * @return             Descriptor with the description and read_only set.
     */
    rcl_interfaces::msg::ParameterDescriptor describeParameter( const std::string & description )
    {

        // every mpc_node parameter is read once at startup: read_only makes rqt and ros2 param set refuse it
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.description = description;
        descriptor.read_only   = true;
        return descriptor;
    }

}


namespace terrain_aware_legged_mpc{

    MpcNode::MpcNode( const rclcpp::NodeOptions& options )
        : rclcpp::Node( "mpc_node", options ){
        const auto stateQos = rclcpp::SensorDataQoS();
        const auto latestQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable();
        const auto policyQos = rclcpp::QoS( rclcpp::KeepLast( 1 ) ).reliable().transient_local();


        // --- parameters
        // robot keys in the Legubiao quadruped_ros2_control baseline's names (robot_pkg, joints, feet, base_name, update_rate);
        // the earlier names joint_names, foot_names, base_frame and mpc_rate are read for one release when set, with a warning
        const std::string robotPackage     = declare_parameter( "robot_pkg", std::string( DEFAULT_ROBOT_DESCRIPTION_PACKAGE ), describeParameter( "Description package holding the URDF and the OCS2 .info files." ) );
        const std::string descriptionShare = ament_index_cpp::get_package_share_directory( robotPackage );

        const std::string taskFile      = declare_parameter( "task_file", descriptionShare + "/config/ocs2/task.info", describeParameter( "OCS2 task file: weights, solver and MPC settings." ) );
        const std::string referenceFile = declare_parameter( "reference_file", descriptionShare + "/config/ocs2/reference.info", describeParameter( "OCS2 reference file: default gait, standing joint angles, nominal height." ) );
        const std::string urdfFile      = declare_parameter( "urdf_file", descriptionShare + "/urdf/robot.urdf", describeParameter( "Robot URDF." ) );
        const int64_t sqpThreads        = declare_parameter<int64_t>( "sqp_threads", 0, describeParameter( "SQP worker threads; 0 keeps the task file's sqp.nThreads." ) );
        std::string modelFolderCppAd    = declare_parameter( "model_folder_cpp_ad", std::string( DEFAULT_MODEL_FOLDER_CPP_AD ), describeParameter( "Folder of the generated CppAD libraries; relative paths start at $HOME." ) );
        jointNames                      = declare_parameter( "joints", DEFAULT_JOINT_NAMES, describeParameter( "The 12 joint names in the model's order FL, FR, RL, RR (hip, thigh, calf)." ) );
        std::vector<std::string> footNames = declare_parameter( "feet", DEFAULT_FOOT_NAMES, describeParameter( "Foot frame names, order FL, FR, RL, RR." ) );
        const std::vector<std::string> deprecatedJointNames = declare_parameter( "joint_names", std::vector<std::string>(), describeParameter( "Deprecated name of joints." ) );
        const std::vector<std::string> deprecatedFootNames  = declare_parameter( "foot_names", std::vector<std::string>(), describeParameter( "Deprecated name of feet." ) );
        if ( !deprecatedJointNames.empty() )
        {
            RCLCPP_WARN( get_logger(), "joint_names is deprecated; use joints" );
            jointNames = deprecatedJointNames;
        }
        if ( !deprecatedFootNames.empty() )
        {
            RCLCPP_WARN( get_logger(), "foot_names is deprecated; use feet" );
            footNames = deprecatedFootNames;
        }
        const double coneRegularization = declare_parameter( "friction_cone_regularization", DEFAULT_FRICTION_CONE_REGULARIZATION, describeParameter( "epsilon^2 of the smoothed friction cone, N^2." ) );
        double mpcRate                  = declare_parameter<double>( "update_rate", DEFAULT_MPC_RATE, describeParameter( "Rate of the MPC solve, Hz." ) );
        const double deprecatedMpcRate  = declare_parameter<double>( "mpc_rate", std::numeric_limits<double>::quiet_NaN(), describeParameter( "Deprecated name of update_rate." ) );
        if ( std::isfinite( deprecatedMpcRate ) )
        {
            RCLCPP_WARN( get_logger(), "mpc_rate is deprecated; use update_rate" );
            mpcRate = deprecatedMpcRate;
        }
        const std::string mpcClock      = declare_parameter( "mpc_clock", std::string( DEFAULT_MPC_CLOCK ),
                                                             describeParameter( "steady (wall timer) or ros (node clock: simulated time with use_sim_time)." ) );
        if ( mpcClock != "steady" && mpcClock != "ros" )
        {
            throw std::invalid_argument( "mpc_clock must be steady or ros" );
        }
        footRadius                      = declare_parameter<double>( "foot_radius", DEFAULT_FOOT_RADIUS, describeParameter( "Foot sphere radius, m: foot-frame heights minus this are terrain heights." ) );


        // --- implementation choices, read once at startup: OCS2's single calls or our building blocks, one word each.
        // Both paths of every pair compute the same quantity (docs/ocs2_equivalence_audit.md); the building blocks spell
        // out the intermediate steps of the equation reference and are slower inside the solver (finite differences).
        //   observation_implementation: building_blocks (buildCentroidalState) | ocs2 (convertRigidBodyStateToCentroidalState)
        //   prediction_model:           ocs2 (LeggedRobotDynamicsAD)              | building_blocks (CentroidalDynamics)
        //   tracking_cost:              ocs2 (LeggedRobotStateInputQuadraticCost) | building_blocks (QuadraticStateInputTrackingCost)
        //   friction_cone:              ocs2 (FrictionConeConstraint, normal z)   | building_blocks (per-foot contact normal)
        //   contact_constraints:        ocs2 (CppAD contact constraints)          | building_blocks
        //   terrain_source:             foothold_plan (T2) | measured_stance_feet (T1) | flat_ground
        //   terrain_swing_heights:      true (TerrainAware) | false (Ocs2FlatGround)
        //   contact_schedule_source:    gait_scheduler (option A) | ocs2_gait_schedule (option C, OCS2 GaitSchedule)
        const auto declareImplementation = [ this ]( const char * name, const char * value )
        {
            const std::string strategy = declare_parameter<std::string>( name, value, describeParameter( "ocs2 or building_blocks; read once at startup." ) );
            if ( strategy == "ocs2" )
            {
                return Implementation::Ocs2;
            }
            if ( strategy == "building_blocks" )
            {
                return Implementation::Project;
            }
            throw std::invalid_argument( std::string( name ) + " must be ocs2 or building_blocks" );
        };
        observationImplementation = declareImplementation( "observation_implementation", "building_blocks" );
        ProblemImplementation problemImplementation;
        problemImplementation.predictionModel    = declareImplementation( "prediction_model", "ocs2" );
        problemImplementation.trackingCost       = declareImplementation( "tracking_cost", "ocs2" );
        problemImplementation.frictionCone       = declareImplementation( "friction_cone", "ocs2" );
        problemImplementation.contactConstraints = declareImplementation( "contact_constraints", "ocs2" );


        const std::string terrainSourceName = declare_parameter<std::string>( "terrain_source", "foothold_plan",
                                                                               describeParameter( "foothold_plan (T2), measured_stance_feet (T1) or flat_ground." ) );
        if ( terrainSourceName == "foothold_plan" )
        {
            terrainSource = TerrainSource::FootholdPlan;
        }
        else if ( terrainSourceName == "measured_stance_feet" )
        {
            terrainSource = TerrainSource::MeasuredStanceFeet;
        }
        else if ( terrainSourceName == "flat_ground" )
        {
            terrainSource = TerrainSource::FlatGround;
        }
        else
        {
            throw std::invalid_argument( "terrain_source must be foothold_plan, measured_stance_feet or flat_ground" );
        }
        const bool isTerrainSwingHeight = declare_parameter( "terrain_swing_heights", terrainSource != TerrainSource::FlatGround,
                                                             describeParameter( "Swing apex above the terrain (true) or OCS2's flat ground (false)." ) );
        const SwingHeightSource swingHeightSource = isTerrainSwingHeight ? SwingHeightSource::TerrainAware : SwingHeightSource::Ocs2FlatGround;

        // vertical swing reference: OCS2's spline, or our swing curve with the foothold plan's apex (09.01 "Swing heights from
        // our swing curve"); only the building-block normal-velocity constraint reads ours, so it needs contact_constraints building_blocks
        const std::string swingTrajectorySourceName = declare_parameter<std::string>( "swing_trajectory_source", "ocs2",
            describeParameter( "ocs2 (OCS2's swing spline, apex min(z_lo, z_td) + swingHeight) or locomotion_reference (our swing curve, apex from the foothold plan; needs contact_constraints building_blocks)." ) );
        if ( swingTrajectorySourceName != "ocs2" && swingTrajectorySourceName != "locomotion_reference" )
        {
            throw std::invalid_argument( "swing_trajectory_source must be ocs2 or locomotion_reference" );
        }
        const SwingTrajectorySource swingTrajectorySource = swingTrajectorySourceName == "locomotion_reference" ? SwingTrajectorySource::LocomotionReference
                                                                                                            : SwingTrajectorySource::Ocs2;
        if ( swingTrajectorySource == SwingTrajectorySource::LocomotionReference && problemImplementation.contactConstraints != Implementation::Project )
        {
            throw std::invalid_argument( "swing_trajectory_source locomotion_reference needs contact_constraints building_blocks "
                                         "(OCS2's normal-velocity constraint reads only OCS2's swing spline)" );
        }


        // contact schedule source: option A, locomotion_reference's gait_scheduler, or option C, OCS2's own gait schedule
        // with a gait.info template (sim A/B; companion ../pseudocode/mpc_pseudo.md#ocs2-gait-schedule-pseudocode)
        const std::string contactScheduleSource = declare_parameter<std::string>( "contact_schedule_source", "gait_scheduler",
                                                                                   describeParameter( "gait_scheduler (option A) or ocs2_gait_schedule (option C, OCS2 GaitSchedule with a gait.info template)." ) );
        if ( contactScheduleSource != "gait_scheduler" && contactScheduleSource != "ocs2_gait_schedule" )
        {
            throw std::invalid_argument( "contact_schedule_source must be gait_scheduler or ocs2_gait_schedule" );
        }
        isOcs2GaitScheduleUsed = contactScheduleSource == "ocs2_gait_schedule";
        const std::string gaitFile = declare_parameter( "gait_file", descriptionShare + "/config/ocs2/gait.info", describeParameter( "OCS2 gait templates (option C)." ) );
        const std::string ocs2Gait = declare_parameter<std::string>( "ocs2_gait", "trot", describeParameter( "Template name in gait_file used by option C." ) );
        if ( isOcs2GaitScheduleUsed )
        {
            if ( terrainSource == TerrainSource::FootholdPlan )
            {
                throw std::invalid_argument( "contact_schedule_source ocs2_gait_schedule cannot be used with terrain_source foothold_plan (its plan carries gait_scheduler phase ids)" );
            }
            latestModeSequenceTemplate = ocs2::legged_robot::loadModeSequenceTemplate( gaitFile, ocs2Gait, false );
            RCLCPP_INFO( get_logger(), "Contact schedule: OCS2 gait schedule, template %s from %s", ocs2Gait.c_str(), gaitFile.c_str() );
        }


        // XY touchdown tracking (R17): a soft pre-jump cost at each in-horizon touchdown event. Its weight has no verified
        // value, so it has no usable default: enabling tracking requires a positive finite touchdown_xy_weight.
        touchdownTracking            = declare_parameter( "touchdown_xy_tracking", DEFAULT_TOUCHDOWN_XY_TRACKING,
                                                          describeParameter( "Add the soft foot-centre XY touchdown cost (requires terrain_source foothold_plan)." ) );
        const double touchdownWeight = declare_parameter( "touchdown_xy_weight", std::numeric_limits<double>::quiet_NaN(),
                                                          describeParameter( "Weight of the XY touchdown cost, cost per m^2; commissioning value, no default." ) );
        const bool   isTouchdownWeightUsable = std::isfinite( touchdownWeight ) && touchdownWeight > 0;
        if ( touchdownTracking && ( terrainSource != TerrainSource::FootholdPlan || !isTouchdownWeightUsable ) )
        {
            throw std::invalid_argument( "touchdown_xy_tracking requires terrain_source foothold_plan and a positive finite touchdown_xy_weight (cost/m^2)" );
        }


        // swing-foot terrain clearance (the "Terrain Clearance" box): p_z - h_plane( p_xy ) - r_foot >= 0 on swing feet, a
        // relaxed barrier. Its barrier parameters have no verified value: enabling it requires both, positive and finite.
        const bool   isTerrainClearanceUsed = declare_parameter( "terrain_clearance", DEFAULT_TERRAIN_CLEARANCE,
                                                                 describeParameter( "Add the swing-foot clearance above the terrain plane (soft)." ) );
        const double clearanceBarrierWeight = declare_parameter( "terrain_clearance_barrier_weight", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "Relaxed-barrier weight of the clearance; commissioning value, no default." ) );
        const double clearanceRelaxation    = declare_parameter( "terrain_clearance_barrier_relaxation", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "Relaxed-barrier threshold of the clearance, m; commissioning value, no default." ) );
        const bool   isClearanceBarrierUsable = std::isfinite( clearanceBarrierWeight ) && clearanceBarrierWeight > 0 &&
                                                std::isfinite( clearanceRelaxation ) && clearanceRelaxation > 0;
        if ( isTerrainClearanceUsed && !isClearanceBarrierUsable )
        {
            throw std::invalid_argument( "terrain_clearance requires positive finite terrain_clearance_barrier_weight and terrain_clearance_barrier_relaxation (m)" );
        }


        // foothold mode (Grandia et al., Sec. IV-C): selected_point keeps the XY touchdown cost toward one planned point;
        // convex_region instead lets the MPC choose the touchdown inside the planner's convex region (FootholdPlan
        // support_region), eq:perceptive-region-constraint-value, as a relaxed barrier at each touchdown event. Its
        // margins and barrier have no verified values: enabling it requires all four, finite.
        const std::string footholdMode = declare_parameter<std::string>( "foothold_mode", "selected_point",
                                                                         describeParameter( "selected_point (XY touchdown cost, touchdown_xy_tracking) or convex_region (touchdown inside the planner's convex region)." ) );
        if ( footholdMode != "selected_point" && footholdMode != "convex_region" )
        {
            throw std::invalid_argument( "foothold_mode must be selected_point or convex_region" );
        }
        const bool   isRegionConstraintUsed = footholdMode == "convex_region";
        const double regionFootprintRadius  = declare_parameter( "foothold_region_footprint_radius", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "r_patch, footprint radius kept inside the region, m; commissioning value, no default." ) );
        const double regionEdgeMargin       = declare_parameter( "foothold_region_edge_margin", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "m_edge, extra margin from the region edges, m; commissioning value, no default." ) );
        const double regionBarrierWeight    = declare_parameter( "foothold_region_barrier_weight", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "Relaxed-barrier weight of the region constraint; commissioning value, no default." ) );
        const double regionRelaxation       = declare_parameter( "foothold_region_barrier_relaxation", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "Relaxed-barrier threshold of the region constraint, m; commissioning value, no default." ) );
        const bool   isRegionSettingUsable  = std::isfinite( regionFootprintRadius ) && regionFootprintRadius >= 0 &&
                                              std::isfinite( regionEdgeMargin ) && regionEdgeMargin >= 0 &&
                                              std::isfinite( regionBarrierWeight ) && regionBarrierWeight > 0 &&
                                              std::isfinite( regionRelaxation ) && regionRelaxation > 0;
        if ( isRegionConstraintUsed && ( terrainSource != TerrainSource::FootholdPlan || touchdownTracking || !isRegionSettingUsable ) )
        {
            throw std::invalid_argument( "foothold_mode convex_region requires terrain_source foothold_plan, touchdown_xy_tracking false, non-negative finite "
                                         "foothold_region_footprint_radius and foothold_region_edge_margin (m), and positive finite foothold_region_barrier_weight "
                                         "and foothold_region_barrier_relaxation (m)" );
        }


        // swing collision avoidance (Grandia et al., Sec. IV-D): foot and knee spheres of each swing leg kept out of the
        // signed distance field, eq:perceptive-sdf-clearance-jacobian. No node input sets the SDF yet
        // (TerrainAwareReferenceManager::setSignedDistanceField), so the constraint stays inactive: unknown is not clear.
        const bool isSwingCollisionUsed = declare_parameter( "swing_collision_avoidance", false,
                                                             describeParameter( "Add the SDF collision constraint on the foot and knee spheres of swing legs (soft)." ) );
        const std::vector<std::string> kneeFrameNames = declare_parameter( "swing_collision_knee_frames", std::vector<std::string>{ "FL_calf", "FR_calf", "RL_calf", "RR_calf" },
                                                                           describeParameter( "Knee sphere frames, order FL, FR, RL, RR." ) );
        const double footSphereRadius   = declare_parameter( "swing_collision_foot_radius", std::numeric_limits<double>::quiet_NaN(),
                                                             describeParameter( "Foot collision sphere radius, m; commissioning value, no default." ) );
        const double kneeSphereRadius   = declare_parameter( "swing_collision_knee_radius", std::numeric_limits<double>::quiet_NaN(),
                                                             describeParameter( "Knee collision sphere radius, m; commissioning value, no default." ) );
        const double collisionClearance = declare_parameter( "swing_collision_clearance", std::numeric_limits<double>::quiet_NaN(),
                                                             describeParameter( "m_clr, required distance beyond the sphere radius, m; commissioning value, no default." ) );
        const double collisionBarrierWeight = declare_parameter( "swing_collision_barrier_weight", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "Relaxed-barrier weight of the collision constraint; commissioning value, no default." ) );
        const double collisionRelaxation    = declare_parameter( "swing_collision_barrier_relaxation", std::numeric_limits<double>::quiet_NaN(),
                                                                 describeParameter( "Relaxed-barrier threshold of the collision constraint, m; commissioning value, no default." ) );
        const bool   isCollisionSettingUsable = kneeFrameNames.size() == 4 &&
                                                std::isfinite( footSphereRadius ) && footSphereRadius > 0 &&
                                                std::isfinite( kneeSphereRadius ) && kneeSphereRadius > 0 &&
                                                std::isfinite( collisionClearance ) && collisionClearance >= 0 &&
                                                std::isfinite( collisionBarrierWeight ) && collisionBarrierWeight > 0 &&
                                                std::isfinite( collisionRelaxation ) && collisionRelaxation > 0;
        if ( isSwingCollisionUsed && !isCollisionSettingUsable )
        {
            throw std::invalid_argument( "swing_collision_avoidance requires 4 swing_collision_knee_frames, positive finite swing_collision_foot_radius and "
                                         "swing_collision_knee_radius (m), non-negative finite swing_collision_clearance (m), and positive finite "
                                         "swing_collision_barrier_weight and swing_collision_barrier_relaxation (m)" );
        }
        if ( isSwingCollisionUsed )
        {
            RCLCPP_WARN( get_logger(), "swing_collision_avoidance is on, but no input supplies the signed distance field yet: the constraint stays inactive" );
        }


        commandTimeout = declare_parameter( "cmd_vel_timeout", DEFAULT_CMD_VEL_TIMEOUT, describeParameter( "Largest receipt age of the Twist command, s." ) );
        const std::string staleCommandResponse = declare_parameter<std::string>( "stale_cmd_vel_response", DEFAULT_STALE_CMD_VEL_RESPONSE,
                                                                                  describeParameter( "reject (no new policy) or zero_command (stand still, as the foothold planner does)." ) );
        if ( staleCommandResponse != "reject" && staleCommandResponse != "zero_command" )
        {
            throw std::invalid_argument( "stale_cmd_vel_response must be reject or zero_command" );
        }
        isStaleCommandZeroed = staleCommandResponse == "zero_command";
        const std::string observationMatching = declare_parameter<std::string>( "observation_matching", "latest",
                                                                                 describeParameter( "latest (newest odometry with the newest joint state) or stamp_matched (the joint state at or before the odometry stamp)." ) );
        if ( observationMatching != "latest" && observationMatching != "stamp_matched" )
        {
            throw std::invalid_argument( "observation_matching must be latest or stamp_matched" );
        }
        isObservationStampMatched = observationMatching == "stamp_matched";
        inputTimeout   = declare_parameter( "input_timeout", DEFAULT_INPUT_TIMEOUT, describeParameter( "Largest source age of odometry, joint states, gait schedule and foothold plan, s." ) );
        clockSkewTolerance = declare_parameter( "clock_skew_tolerance", DEFAULT_CLOCK_SKEW_TOLERANCE, describeParameter( "How far a source stamp may lie after the node clock and still count as fresh, s; 0 = strict." ) );
        terrainTimeout = declare_parameter( "terrain_timeout", DEFAULT_TERRAIN_TIMEOUT, describeParameter( "Largest age of the map behind the foothold plan, s." ) );
        odomFrame      = declare_parameter<std::string>( "odom_frame", DEFAULT_ODOM_FRAME, describeParameter( "Frame of the odometry and foothold plan." ) );
        baseFrame      = declare_parameter<std::string>( "base_name", DEFAULT_BASE_FRAME, describeParameter( "Child frame of the odometry (the base link)." ) );
        const std::string deprecatedBaseFrame = declare_parameter<std::string>( "base_frame", "", describeParameter( "Deprecated name of base_name." ) );
        if ( !deprecatedBaseFrame.empty() )
        {
            RCLCPP_WARN( get_logger(), "base_frame is deprecated; use base_name" );
            baseFrame = deprecatedBaseFrame;
        }


        // foothold heights (T2): the plan always gives where to step; its heights come from the map, or from the T1 plane
        // through the measured stance feet (stance_feet: the map has holes and disagrees with the estimator's height)
        const std::string footholdHeightSource = declare_parameter<std::string>( "foothold_height_source", DEFAULT_FOOTHOLD_HEIGHT_SOURCE,
                                                                                  describeParameter( "map (plan heights, bias-corrected, T2 plane) or stance_feet (plan xy only; heights and plane from the measured stance feet, T1)." ) );
        if ( footholdHeightSource != "map" && footholdHeightSource != "stance_feet" )
        {
            throw std::invalid_argument( "foothold_height_source must be map or stance_feet" );
        }
        isFootholdHeightFromStanceFeet = footholdHeightSource == "stance_feet";


        // foothold height bias (T2, map heights): the estimator's height drifts against the map, so foothold heights are shifted by the
        // low-passed mean of ( estimated stance-foot height - planned map height ) of the legs standing on a planned touchdown
        isFootholdBiasCorrected  = declare_parameter( "foothold_height_bias_correction", DEFAULT_FOOTHOLD_BIAS_CORRECTION,
                                                      describeParameter( "Shift valid foothold heights by the estimator-minus-map height bias (terrain_source foothold_plan)." ) );
        footholdBiasTimeConstant = declare_parameter( "foothold_height_bias_time_constant", DEFAULT_FOOTHOLD_BIAS_TIME_CONSTANT,
                                                      describeParameter( "First-order low-pass time constant of the foothold height bias, s." ) );
        footholdBiasLimit        = declare_parameter( "foothold_height_bias_limit", DEFAULT_FOOTHOLD_BIAS_LIMIT,
                                                      describeParameter( "Largest magnitude of the foothold height bias, m." ) );
        if ( !( footholdBiasTimeConstant > 0 ) || !( footholdBiasLimit >= 0 ) || !std::isfinite( footholdBiasTimeConstant + footholdBiasLimit ) )
        {
            throw std::invalid_argument( "foothold_height_bias_time_constant must be positive and foothold_height_bias_limit non-negative, both finite" );
        }


        const bool isGo2Order     = jointNames == DEFAULT_JOINT_NAMES && footNames == DEFAULT_FOOT_NAMES;
        const bool isTimingValid = inputTimeout > 0 && terrainTimeout > 0 && commandTimeout > 0 && mpcRate > 0 &&
                                    std::isfinite( inputTimeout + terrainTimeout + commandTimeout + mpcRate );
        if ( !isGo2Order || !isTimingValid )
        {
            throw std::invalid_argument( "joints / feet must be the Go2 order, and input ages and update_rate positive and finite" );
        }

        // an empty path in the YAML means the go2_description default
        const std::string taskPath      = taskFile.empty() ? descriptionShare + "/config/ocs2/task.info" : taskFile;
        const std::string referencePath = referenceFile.empty() ? descriptionShare + "/config/ocs2/reference.info" : referenceFile;
        const std::string urdfPath      = urdfFile.empty() ? descriptionShare + "/urdf/robot.urdf" : urdfFile;

        if ( !modelFolderCppAd.empty() && modelFolderCppAd.front() != '/' && std::getenv( "HOME" ) != nullptr )
        {
            modelFolderCppAd = std::string( std::getenv( "HOME" ) ) + "/" + modelFolderCppAd;
        }


        // --- robot model: OCS2 settings, Pinocchio model and centroidal model info
        ocs2::legged_robot::ModelSettings modelSettings = ocs2::legged_robot::loadModelSettings( taskPath, "model_settings", false );
        modelSettings.jointNames       = jointNames;
        modelSettings.contactNames3DoF = footNames;
        modelSettings.modelFolderCppAd = modelFolderCppAd;

        // Reference: eq:mpc-horizon-end, eq:mpc-reference-interval-count
        // Companion: terrain_aware_legged_mpc/pseudocode/MpcSolver.md#2-build-the-sqp-mpc
        const ocs2::mpc::Settings mpcSettings = ocs2::mpc::loadSettings( taskPath, "mpc", false );
        ocs2::sqp::Settings sqpSettings       = ocs2::sqp::loadSettings( taskPath, "sqp", false );
        if ( sqpThreads > 0 )
        {
            sqpSettings.nThreads = static_cast<size_t>( sqpThreads );    // a run setting (CPU load and heat), not a model value
        }
        timeHorizon = mpcSettings.timeHorizon_;

        pinocchioInterface  = std::make_unique<ocs2::PinocchioInterface>( ocs2::centroidal_model::createPinocchioInterface( urdfPath, jointNames ) );
        const Eigen::VectorXd standingJointPositions = ocs2::centroidal_model::loadDefaultJointState( jointNames.size(), referencePath );
        centroidalModelInfo = ocs2::centroidal_model::createCentroidalModelInfo( *pinocchioInterface, ocs2::centroidal_model::loadCentroidalType( taskPath ),
                                                                                 standingJointPositions, modelSettings.contactNames3DoF,
                                                                                 modelSettings.contactNames6DoF );
        rbdConversions = std::make_unique<ocs2::CentroidalModelRbdConversions>( *pinocchioInterface, centroidalModelInfo );    // OCS2 observation path


        // --- reference manager: OCS2 gait schedule (overwritten by our planned schedule each solve) and swing planner
        gaitSchedule = std::make_shared<ocs2::legged_robot::GaitSchedule>( ocs2::legged_robot::loadModeSchedule( referencePath, "initialModeSchedule", false ),
                                                                                ocs2::legged_robot::loadModeSequenceTemplate( referencePath, "defaultModeSequenceTemplate", false ),
                                                                                modelSettings.phaseTransitionStanceTime );
        initialGaitSchedule = *gaitSchedule;
        const ocs2::legged_robot::SwingTrajectoryPlanner::Config swingTrajectorySettings = ocs2::legged_robot::loadSwingTrajectorySettings( taskPath, "swing_trajectory_config", false );
        auto swingTrajectoryPlanner = std::make_shared<ocs2::legged_robot::SwingTrajectoryPlanner>( swingTrajectorySettings, footNames.size() );
        referenceManager = std::make_shared<TerrainAwareReferenceManager>( gaitSchedule, swingTrajectoryPlanner );
        referenceManager->setSwingHeightSource( swingHeightSource );
        referenceManager->setSwingTrajectorySource( swingTrajectorySource, swingTrajectorySettings.swingHeight );     // h_sw: the task file's swingHeight
        RCLCPP_INFO( get_logger(), "swing_trajectory_source %s (nominal apex %.3f m)", swingTrajectorySourceName.c_str(), swingTrajectorySettings.swingHeight );


        // --- weights: Q as given; R with the joint-velocity block mapped from foot velocities at the nominal posture
        Eigen::MatrixXd stateWeight( centroidalModelInfo.stateDim, centroidalModelInfo.stateDim );
        Eigen::MatrixXd footSpaceInputWeight( centroidalModelInfo.inputDim, centroidalModelInfo.inputDim );
        Eigen::VectorXd initialState( centroidalModelInfo.stateDim );
        ocs2::loadData::loadEigenMatrix( taskPath, "Q", stateWeight );
        ocs2::loadData::loadEigenMatrix( taskPath, "R", footSpaceInputWeight );
        ocs2::loadData::loadEigenMatrix( taskPath, "initialState", initialState );


        // startup tuning: Q_diagonal and R_diagonal ( tuning_config.yaml ) replace the diagonals of task.info's Q and
        // foot-space R ( scaling applied ); off-diagonal entries are kept. Default: task.info's own diagonals.
        const auto toVector = []( const Eigen::VectorXd & diagonal ){ return std::vector<double>( diagonal.data(), diagonal.data() + diagonal.size() ); };
        const std::vector<double> stateWeightDiagonal = declare_parameter( "Q_diagonal", toVector( stateWeight.diagonal() ),
                                                                           describeParameter( "Diagonal of Q (24, state order of task.info); default task.info Q." ) );
        const std::vector<double> inputWeightDiagonal = declare_parameter( "R_diagonal", toVector( footSpaceInputWeight.diagonal() ),
                                                                           describeParameter( "Diagonal of the foot-space R (24: forces FL, FR, RL, RR, then foot velocities); default task.info R." ) );
        if ( stateWeightDiagonal.size() != static_cast<std::size_t>( stateWeight.rows() ) || inputWeightDiagonal.size() != static_cast<std::size_t>( footSpaceInputWeight.rows() ) )
        {
            throw std::invalid_argument( "Q_diagonal and R_diagonal need 24 entries each" );
        }
        for ( std::size_t k = 0; k < stateWeightDiagonal.size(); k++ )
        {
            if ( !( std::isfinite( stateWeightDiagonal[ k ] ) && stateWeightDiagonal[ k ] >= 0.0 && std::isfinite( inputWeightDiagonal[ k ] ) && inputWeightDiagonal[ k ] > 0.0 ) )
            {
                throw std::invalid_argument( "Q_diagonal entries must be nonnegative and R_diagonal entries positive (finite), index " + std::to_string( k ) );
            }
            stateWeight( k, k )          = stateWeightDiagonal[ k ];
            footSpaceInputWeight( k, k ) = inputWeightDiagonal[ k ];
        }

        const Eigen::Matrix<double, 12, 12> footJointJacobian = computeFootJointJacobian( *pinocchioInterface, getConfigurationFromCentroidalState( initialState ) );
        const Eigen::MatrixXd               inputWeight       = computeInputWeightMatrix( footSpaceInputWeight.topLeftCorner( 12, 12 ),
                                                                                          footSpaceInputWeight.bottomRightCorner( 12, 12 ), footJointJacobian );


        // --- friction cone: mu, and the relaxed barrier w, delta
        double frictionCoefficient = 0.0;
        double barrierWeight       = 0.0;
        double barrierRelaxation   = 0.0;
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.frictionCoefficient", frictionCoefficient );
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.mu", barrierWeight );
        ocs2::loadData::loadCppDataType( taskPath, "frictionConeSoftConstraint.delta", barrierRelaxation );

        OptimalControlProblemParameters problemParameters{ stateWeight, inputWeight, { frictionCoefficient, coneRegularization },
                                                           { barrierWeight, barrierRelaxation }, Eigen::Vector3d( 0.0, 0.0, GRAVITY ), touchdownTracking ? touchdownWeight : 0.0,
                                                           isTerrainClearanceUsed, footRadius, { clearanceBarrierWeight, clearanceRelaxation } };
        problemParameters.isRegionConstraintUsed = isRegionConstraintUsed;
        problemParameters.regionFootprintRadius  = regionFootprintRadius;
        problemParameters.regionEdgeMargin       = regionEdgeMargin;
        problemParameters.regionPenalty          = { regionBarrierWeight, regionRelaxation };
        problemParameters.isSwingCollisionUsed   = isSwingCollisionUsed;
        problemParameters.kneeFrameNames         = kneeFrameNames;
        problemParameters.footSphereRadius       = footSphereRadius;
        problemParameters.kneeSphereRadius       = kneeSphereRadius;
        problemParameters.collisionClearance     = collisionClearance;
        problemParameters.collisionPenalty       = { collisionBarrierWeight, collisionRelaxation };


        // --- optimal control problem and solver (the first start generates the CppAD libraries, which takes minutes)
        RCLCPP_INFO( get_logger(), "Building the optimal control problem (CppAD libraries in %s)", modelFolderCppAd.c_str() );

        const ocs2::OptimalControlProblem problem = buildOptimalControlProblem( *pinocchioInterface, centroidalModelInfo, *referenceManager, modelSettings,
                                                                                problemParameters, problemImplementation );
        initializer = buildInitializer( centroidalModelInfo, *referenceManager );
        mpc         = buildSqpMpc( mpcSettings, sqpSettings, problem, *initializer, referenceManager );


        // --- reference generation parameters: sampled at the SQP time step over the MPC horizon
        double nominalBaseClearance = 0.0;
        ocs2::loadData::loadCppDataType( referencePath, "comHeight", nominalBaseClearance );        // reference.info comHeight: the base height on flat ground

        referenceParameters.timeStep               = sqpSettings.dt;
        referenceParameters.numberOfSteps          = static_cast<int>( std::ceil( timeHorizon / sqpSettings.dt ) );
        referenceParameters.nominalBaseClearance      = nominalBaseClearance;
        referenceParameters.robotMass              = centroidalModelInfo.robotMass;
        referenceParameters.gravity                = Eigen::Vector3d( 0.0, 0.0, GRAVITY );
        referenceParameters.standingJointPositions = standingJointPositions;

        // --- terrain attitude weighting ( eq:mpc-terrain-attitude-weighting ): 1 aligns the base with the terrain, 0 holds it level
        referenceParameters.pitchAlignmentWeight = declare_parameter( "terrain_attitude.pitch_weight", 1.0,
            describeParameter( "Pitch alignment weight alpha_theta in [ 0, 1 ]: scales the terrain-aligned reference pitch." ) );
        referenceParameters.rollAlignmentWeight  = declare_parameter( "terrain_attitude.roll_weight", 1.0,
            describeParameter( "Roll alignment weight alpha_phi in [ 0, 1 ]: scales the terrain-aligned reference roll." ) );
        if ( !( referenceParameters.pitchAlignmentWeight >= 0.0 && referenceParameters.pitchAlignmentWeight <= 1.0 )
             || !( referenceParameters.rollAlignmentWeight >= 0.0 && referenceParameters.rollAlignmentWeight <= 1.0 ) )
        {
            throw std::invalid_argument( "terrain_attitude.pitch_weight and terrain_attitude.roll_weight must lie in [ 0, 1 ]" );
        }


        // --- MPC stand-up (09.01 "MPC stand-up"): off unless stand_up.enabled; T_up from stand_up.duration
        isStandUpEnabled = declare_parameter( "stand_up.enabled", false,
                                              describeParameter( "Hold the current pose with all feet in stance, and ramp to the standing height and posture when a message arrives on stand_up." ) );
        standUp.duration = declare_parameter( "stand_up.duration", DEFAULT_STAND_UP_DURATION, describeParameter( "Stand-up duration T_up, s ( > 0 )." ) );
        if ( standUp.duration <= 0.0 )
        {
            throw std::invalid_argument( "stand_up.duration must be > 0" );
        }


        // --- subscriptions, publisher and timer
        // topic names ( subscribers.<name>.topic_name, publishers.<name>.topic_name; defaults: the names used before ) and
        // publisher rates ( publishers.<name>.fps, Hz; 0 publishes every message ), read once at start
        const std::string odomTopicName = declare_parameter( "subscribers.odom.topic_name", std::string( "odom" ), describeParameter( "Topic of the odom subscriber." ) );
        const std::string jointStatesTopicName = declare_parameter( "subscribers.joint_states.topic_name", std::string( "joint_states" ), describeParameter( "Topic of the joint_states subscriber." ) );
        const std::string cmdVelTopicName = declare_parameter( "subscribers.cmd_vel.topic_name", std::string( "cmd_vel" ), describeParameter( "Topic of the cmd_vel subscriber." ) );
        const std::string gaitScheduleTopicName = declare_parameter( "subscribers.gait_schedule.topic_name", std::string( "gait_scheduler/gait_schedule" ), describeParameter( "Topic of the gait_schedule subscriber." ) );
        const std::string footholdPlanTopicName = declare_parameter( "subscribers.foothold_plan.topic_name", std::string( "foothold_planner/foothold_plan" ), describeParameter( "Topic of the foothold_plan subscriber." ) );
        const std::string standUpTopicName = declare_parameter( "subscribers.stand_up.topic_name", std::string( "stand_up" ), describeParameter( "Topic of the stand_up subscriber." ) );
        const std::string mpcPolicyTopicName = declare_parameter( "publishers.mpc_policy.topic_name", std::string( "mpc_policy" ), describeParameter( "Topic of the mpc_policy publisher." ) );
        mpcPolicyFps = declare_parameter( "publishers.mpc_policy.fps", 0.0, describeParameter( "Most mpc_policy messages per second, Hz; 0 publishes every one." ) );
        if ( !( std::isfinite( mpcPolicyFps ) && mpcPolicyFps >= 0.0 ) )
        {
            throw std::invalid_argument( "publishers.mpc_policy.fps must be finite and nonnegative" );
        }

        odometrySubscription = create_subscription<nav_msgs::msg::Odometry>( odomTopicName, stateQos, std::bind( &MpcNode::odometryCallback, this, std::placeholders::_1 ) );
        jointStatesSubscription = create_subscription<sensor_msgs::msg::JointState>( jointStatesTopicName, stateQos, std::bind( &MpcNode::jointStatesCallback, this, std::placeholders::_1 ) );
        cmdVelSubscription = create_subscription<geometry_msgs::msg::Twist>( cmdVelTopicName, latestQos, std::bind( &MpcNode::cmdVelCallback, this, std::placeholders::_1 ) );

        const bool isTerrainPreviewEnabled = declare_parameter( "terrain_preview.enabled", true,
            describeParameter( "Use elevation-map preview for height and tilt in map-based foothold mode." ) );
        const std::string terrainPreviewTopic = declare_parameter( "subscribers.terrain_preview.topic_name",
            std::string( "/elevation_mapping_node/elevation_map_raw" ), describeParameter( "Elevation map for the base reference preview." ) );
        if ( isTerrainPreviewEnabled && terrainSource == TerrainSource::FootholdPlan && !isFootholdHeightFromStanceFeet )
        {
            Eigen::VectorXd nominalConfiguration = Eigen::VectorXd::Zero( centroidalModelInfo.generalizedCoordinatesNum );
            nominalConfiguration.tail( standingJointPositions.size() ) = standingJointPositions;
            const auto nominalFeet = computeFootPositions( *pinocchioInterface, nominalConfiguration );
            for ( const Eigen::Vector3d & nominalFoot : nominalFeet )
            {
                terrainPreviewHalfExtent = terrainPreviewHalfExtent.cwiseMax( nominalFoot.head<2>().cwiseAbs() );
            }
            terrainPreviewSubscription = create_subscription<grid_map_msgs::msg::GridMap>(
                terrainPreviewTopic, rclcpp::QoS( 1 ).reliable(), std::bind( &MpcNode::terrainPreviewCallback, this, std::placeholders::_1 ) );
        }

        // Contact schedule source: keep exactly one of the two options (and the matching line in mpcUpdate).
        // Option A: locomotion_reference's gait_scheduler, the schedule its foothold planner and swing controller also use
        if ( !isOcs2GaitScheduleUsed )
        {
            gaitScheduleSubscription = create_subscription<traversability_aware_legged_interfaces::msg::GaitSchedule>( gaitScheduleTopicName, latestQos, std::bind( &MpcNode::gaitScheduleCallback, this, std::placeholders::_1 ) );
        }

        // Option B: an OCS2 gait template ( event times 0..T, mode sequence ), as OCS2's gait keyboard publisher sends
        // modeScheduleSubscription = create_subscription<ocs2_msgs::msg::ModeSchedule>( "mpc_mode_schedule", latestQos, std::bind( &MpcNode::modeScheduleCallback, this, std::placeholders::_1 ) );

        // Terrain source T2: the foothold plan of locomotion_reference's foothold_planner
        if ( terrainSource == TerrainSource::FootholdPlan )
        {
            footholdPlanSubscription = create_subscription<traversability_aware_legged_interfaces::msg::FootholdPlan>( footholdPlanTopicName, latestQos, std::bind( &MpcNode::footholdPlanCallback, this, std::placeholders::_1 ) );
        }

        if ( isStandUpEnabled )
        {
            standUpSubscription = create_subscription<std_msgs::msg::Empty>( standUpTopicName, rclcpp::QoS( 1 ).reliable(),
                                                                             [ this ]( std_msgs::msg::Empty::ConstSharedPtr ){ isStandUpTriggered = true; } );
        }

        policyPublisher = create_publisher<ocs2_msgs::msg::MpcFlattenedController>( mpcPolicyTopicName, policyQos );

        // mpc_clock: steady solves on wall time; ros solves on the node clock, which follows /clock in simulation (as the WBC's control_clock)
        const std::chrono::duration<double> mpcPeriod( 1.0 / mpcRate );
        // Reference: contract:mpc-timer-clock
        mpcTimer = ( mpcClock == "ros" ) ? rclcpp::create_timer( this, get_clock(), rclcpp::Duration( mpcPeriod ), std::bind( &MpcNode::mpcUpdate, this ) )
                                         : create_wall_timer( mpcPeriod, std::bind( &MpcNode::mpcUpdate, this ) );

        RCLCPP_INFO( get_logger(), "MPC ready: horizon %.2f s, %d reference samples, %.0f Hz", timeHorizon, referenceParameters.numberOfSteps + 1, mpcRate );
    }


    // Subscribers:

    // Base pose and twist from state estimation
    void MpcNode::odometryCallback( nav_msgs::msg::Odometry::ConstSharedPtr message )
    {
        latestOdometry = message;
    }

    void MpcNode::jointStatesCallback( sensor_msgs::msg::JointState::ConstSharedPtr message )
    {

        // a message missing a model joint, a position or a velocity is dropped (convertJointStateMessageToJointVectors throws)
        try
        {
            convertJointStateMessageToJointVectors( *message, jointNames );
            latestJointStates = message;
            if ( isObservationStampMatched )    // keep the last input_timeout seconds, ordered by stamp
            {
                const double stamp = convertTimeToSeconds( message->header.stamp );
                if ( !jointStateHistory.empty() && stamp <= convertTimeToSeconds( jointStateHistory.back()->header.stamp ) )
                {
                    jointStateHistory.clear();
                }
                jointStateHistory.push_back( message );
                while ( jointStateHistory.size() > 1 && convertTimeToSeconds( jointStateHistory[ 1 ]->header.stamp ) < stamp - inputTimeout )
                {
                    jointStateHistory.pop_front();
                }
            }
        }
        catch ( const std::runtime_error & error )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "Dropping joint state: %s", error.what() );
        }
    }

    // Twist command input
    void MpcNode::cmdVelCallback( geometry_msgs::msg::Twist::ConstSharedPtr message )
    {
        commandReceipt        = now().seconds();        // a Twist has no stamp: its age is the receipt age
        latestVelocityCommand = convertTwistMessageToSpatialVelocityCommand( *message );
    }

    void MpcNode::terrainPreviewCallback( grid_map_msgs::msg::GridMap::ConstSharedPtr message )
    {

        // Reference: eq:mpc-terrain-preview-footprint
        // Companion: ../pseudocode/mpc_pseudo.md#mpcupdate-pseudocode
        // pseudo-code:
        // clear the old snapshot; require consistent geometry, elevation storage and odometry frame
        // store the source stamp for freshness checks at the solve
        latestTerrainPreview.reset();
        const auto elevationLayer = std::find( message->layers.begin(), message->layers.end(), "elevation" );
        const double resolution = message->info.resolution;
        if ( message->header.frame_id != odomFrame || !std::isfinite( resolution ) || resolution <= 0.0
          || !std::isfinite( message->info.pose.position.x ) || !std::isfinite( message->info.pose.position.y )
          || elevationLayer == message->layers.end() || message->layers.size() != message->data.size() )
        {
            return;
        }

        // GridMapRosConverter indexes both layout dimensions and maps the raw buffer by their sizes.
        const double cellsAlongX = std::round( message->info.length_x / resolution );
        const double cellsAlongY = std::round( message->info.length_y / resolution );
        if ( !( cellsAlongX >= 1.0 && cellsAlongX <= std::numeric_limits<int>::max()
             && cellsAlongY >= 1.0 && cellsAlongY <= std::numeric_limits<int>::max() ) )
        {
            return;
        }
        const auto & elevation = message->data[ elevationLayer - message->layers.begin() ];
        const auto & dimensions = elevation.layout.dim;
        if ( dimensions.size() != 2 || dimensions[ 0 ].label != "column_index" || dimensions[ 1 ].label != "row_index"
          || dimensions[ 0 ].size != cellsAlongY || dimensions[ 1 ].size != cellsAlongX
          || elevation.layout.data_offset != 0 || elevation.data.size() != static_cast<std::size_t>( cellsAlongX ) * static_cast<std::size_t>( cellsAlongY )
          || message->outer_start_index >= cellsAlongX || message->inner_start_index >= cellsAlongY )
        {
            return;
        }

        grid_map::GridMap gridMap;
        if ( !grid_map::GridMapRosConverter::fromMessage( *message, gridMap, { "elevation" }, false, false )
          || !gridMap.exists( "elevation" ) )
        {
            return;
        }

        latestTerrainPreview = locomotion_reference::convertGridMapToTerrainMap( gridMap );
        terrainPreviewTime = convertTimeToSeconds( message->header.stamp );
    }

    // Contact schedule, option A: planned contact schedule from gait_scheduler
    void MpcNode::gaitScheduleCallback( traversability_aware_legged_interfaces::msg::GaitSchedule::ConstSharedPtr message )
    {


        // pseudo-code:
        // plannedContactSchedule = convertGaitScheduleMessageToPlannedContactSchedule( message )
        // plannedContactSchedule = updatePlannedContactSchedule( stored schedule, plannedContactSchedule, horizon )        (keeps the lift-off of the swing in progress)
        //
        // reject: no session or revision, unequal array lengths, a mode > 15, a nonfinite time, or non-increasing
        //         event times or phase ids                                                   (stored schedule cleared)
        // new gait session or revision: clear the schedule, policy, yaw, support feet; restart the solver; new epoch
        // same session: ignore a message that is not newer than the stored one


        bool isMessageValid = !message->event_times.empty() && !message->gait_session.empty() && message->gait_revision != 0 &&
                              message->contacts.size() == message->event_times.size() && message->phase_ids.size() == message->contacts.size();
        for ( size_t k = 0; isMessageValid && k < message->contacts.size(); ++k )
        {
            const bool isIncreasing = ( k == 0 ) || ( message->phase_ids[ k ] > message->phase_ids[ k - 1 ] && message->event_times[ k ] > message->event_times[ k - 1 ] );
            isMessageValid = message->contacts[ k ] <= 15 && std::isfinite( message->event_times[ k ] ) && isIncreasing;
        }
        if ( !isMessageValid )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Rejected gait schedule: missing identity or malformed arrays" );
            latestPlannedContactSchedule.reset();
            return;
        }


        const bool isNewGaitSession = gaitRecord && ( message->gait_session != gaitRecord->gait_session || message->gait_revision != gaitRecord->gait_revision );
        if ( isNewGaitSession )
        {
            latestPlannedContactSchedule.reset();
            latestPolicy.reset();
            previousYaw.reset();
            supportPositions.reset();
            touchdownHeights = TouchdownHeightRecord();
            footholdBias     = 0.0;
            footholdBiasTime.reset();
            isMpcInitialized = false;
            ++resetEpoch;             // the stand-up state is kept: a gait change ( gait.preset ) must not re-arm it
            policySequence = 0;
            lastSolveTime  = 0.0;
        }
        else if ( gaitRecord && message->event_times.front() <= gaitRecord->event_times.front() )
        {
            return;
        }
        gaitRecord = message;


        const PlannedContactSchedule receivedSchedule = convertGaitScheduleMessageToPlannedContactSchedule( *message );

        latestPlannedContactSchedule = latestPlannedContactSchedule.has_value()
                                     ? updatePlannedContactSchedule( *latestPlannedContactSchedule, receivedSchedule, timeHorizon )
                                     : receivedSchedule;
    }

    // Contact schedule, option B: OCS2 gait template
    void MpcNode::modeScheduleCallback( ocs2_msgs::msg::ModeSchedule::ConstSharedPtr message )
    {


        // pseudo-code:
        // modeSequenceTemplate = convertModeScheduleMessageToModeSequenceTemplate( message )


        latestModeSequenceTemplate = convertModeScheduleMessageToModeSequenceTemplate( *message );
    }


    // Terrain source T2: planned footholds from foothold_planner
    void MpcNode::footholdPlanCallback( traversability_aware_legged_interfaces::msg::FootholdPlan::ConstSharedPtr message )
    {


        // pseudo-code:
        // store the stamped record; frame, age, provenance and phase are checked at the tick (mpcUpdate), where the
        // matching gait schedule and the observation time are known


        footholdRecord = message;
    }


    bool MpcNode::hasReceivedInputs() const
    {
        const bool hasContactSchedule = latestPlannedContactSchedule.has_value() || latestModeSequenceTemplate.has_value();

        return latestOdometry != nullptr && latestJointStates != nullptr && latestVelocityCommand.has_value() && hasContactSchedule;
    }


    // MPC loop
    void MpcNode::mpcUpdate()
    {


        // Reference: contract:mpc-node-tick
        // Companion: ../pseudocode/mpc_pseudo.md#mpcupdate-pseudocode
        // pseudo-code:
        // if the odometry, joint states, command or contact schedule ( option A or B ) has not arrived yet: return
        //
        // joint states = newest ( latest ) | history[ selectJointStateAtOrBefore( history, t_odom ) ] ( stamp_matched; none: return )
        // s           = buildRigidBodyState( odometry, convertJointStateMessageToJointVectors( joint states, names ) )
        // x_est       = buildCentroidalState( s, previous yaw, model, m )                                         (building blocks)
        //             = convertRigidBodyStateToCentroidalState( s ), yaw = computeUnwrappedYaw( yaw, previous )   (OCS2)
        // observation = buildOcs2SystemObservation( t, x_est, measured contacts, last input )
        //
        // Reference: contract:mpc-contact-schedule-source
        // Companion: terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#3-build-the-planned-mode-schedule
        // keep the line of the contact schedule option chosen in the constructor:
        // modeSchedule = buildOcs2ModeSchedule( extendPlannedContactSchedule( plannedContactSchedule, t + 2 T ) )  (option A)
        // modeSchedule = buildModeScheduleFromOcs2GaitTemplate( modeSequenceTemplate, t, t + horizon )               (option B)
        // modeSchedule = gaitSchedule.getModeSchedule( t - horizon, t + 2 horizon ), template inserted once         (option C)
        // Companion: ../pseudocode/mpc_pseudo.md#ocs2-gait-schedule-pseudocode
        //
        // p_sup        = updateFootSupportPositions( p_sup, computeFootPositions( model, q( x_est ) ), planned flags at t )
        //
        // footholds ( T2 only; never skips the solve ):
        //     plan rejected ( frame, age, map age, gait session or revision ):  footholds = none, plane as T1
        //     otherwise footholds = convertFootholdPlanMessageToFootholds( plan ), and for each leg i:
        //         planned stance and no touchdown:  foothold_i invalid
        //         touchdown not matched ( no touchdown | planner fallback | nonfinite | phase not in schedule |
        //                                 not swing-to-stance | time mismatch | already passed ):
        //                                           foothold_i invalid, throttled warning          ( only that leg )
        //         otherwise:                        foothold_i.touchdownTime = touchdown time
        //
        // foothold height bias ( T2, foothold_height_bias_correction; reset with a new gait session ):
        //     record    = updateTouchdownHeightRecord( record, footholds ( raw map z ), flags, t )
        //     b         = updateFootholdHeightBias( b, computeFootholdHeightResidual( p_sup, record, flags ), t - t_prev, tau, b_max )
        //     footholds = applyFootholdHeightBias( footholds, b )        ( a copy: the record keeps raw map heights )
        // foothold_height_source stance_feet ( T2 ): no bias; plane as T1, then
        //     footholds = projectFootholdsOntoTerrainPlane( footholds, plane, r_foot )   ( plan xy, z = h_plane( xy ) + r_foot )
        //
        // plane        = ( 0, 0, 0 )                                                                         (FlatGround)
        //              = computeTerrainPlaneFromFootPositions( p_sup, r_foot )                              (T1, measured stance feet; T2 with the plan rejected or stance_feet heights)
        //              = computeTerrainPlaneFromFootPositions( buildTerrainSupportPoints( p_sup, footholds, flags ), r_foot )   (T2)
        //
        // stand_up.enabled ( 09.01 "MPC stand-up" ):
        //     t_a          = t at the first tick after a stand_up message;  before it t_a = t + 2 T ( sigma = 0 at every knot )
        //     standing up  = t < t_a + T_up
        //     modeSchedule = holdStanceModeUntil( modeSchedule, t_a + T_up )               while standing up
        //     z_a          = z_est - computeTerrainHeightAtPosition( plane, p_est_xy ),  q_a = q_meas   until the trigger
        //
        // references  = buildMpcReferences( base estimate, latestVelocityCommand, modeSchedule,
        //                                   footholds, plane, parameters )
        // references.targetTrajectories = applyStandUpToTargetTrajectories( targets, ( t_a, T_up, z_a, q_a ), parameters )   while standing up
        // setOcs2References( referenceManager, references )
        // referenceManager.setTerrainReferences( p_sup, footholds, plane, r_foot )
        //
        // if updateMpc( mpc, observation ):        (its wall time is logged as mean and max every SOLVE_TIMING_REPORT_COUNT solves)
        //     policy = getMpcPolicy( mpc, observation )
        //     publish convertMpcPolicyToFlattenedControllerMessage( policy, resetEpoch, ++policySequence ) on mpc_policy


        const double currentTime = now().seconds();
        if ( currentTime < lastClockTime )
        {
            latestOdometry.reset();
            latestJointStates.reset();
            jointStateHistory.clear();
            latestVelocityCommand.reset();
            latestTerrainPreview.reset();
            latestPlannedContactSchedule.reset();
            gaitRecord.reset();
            footholdRecord.reset();
            latestPolicy.reset();
            previousYaw.reset();
            supportPositions.reset();
            *gaitSchedule = *initialGaitSchedule;
            isOcs2GaitInserted = false;
            isMpcInitialized = false;
            isStandUpTriggered = false;           // the clock went back ( a new simulation ): stand up again on a new trigger
            isStandUpActive    = false;
            ++resetEpoch;
            policySequence = 0;
            lastSolveTime = 0.0;
        }
        lastClockTime = currentTime;

        if ( !hasReceivedInputs() )
        {
            RCLCPP_INFO_THROTTLE( get_logger(), *get_clock(), 5000, "Waiting for odom, joint_states, cmd_vel and the contact schedule" );
            return;
        }


        // observation: what is happening now
        const double         time           = convertTimeToSeconds( latestOdometry->header.stamp );

        // Reference: contract:mpc-source-stamp-freshness
        // Companion: ../pseudocode/mpc_pseudo.md#mpcupdate-pseudocode
        // pseudo-code:
        // isFresh( t_s, a_max ) = 0 < t_s  and  t_s <= t + clockSkewTolerance  and  t - t_s <= a_max        t = the node clock now
        const double skewTolerance = clockSkewTolerance;
        const auto   isFresh     = [ currentTime, skewTolerance ]( double stamp, double maxAge ){ return stamp > 0.0 && stamp <= currentTime + skewTolerance && currentTime - stamp <= maxAge; };


        // input acceptance: matching frames, unit quaternion, fresh source stamps, finite command, a newer observation
        const geometry_msgs::msg::Quaternion & orientation = latestOdometry->pose.pose.orientation;
        const double quaternionNormSquared = Eigen::Quaterniond( orientation.w, orientation.x, orientation.y, orientation.z ).squaredNorm();
        const bool   isScheduleAccepted    = isOcs2GaitScheduleUsed || ( gaitRecord && isFresh( convertTimeToSeconds( gaitRecord->header.stamp ), inputTimeout ) );
        const bool   isStateAccepted       = isScheduleAccepted && time > lastSolveTime && isFresh( time, inputTimeout ) &&
                                             isFresh( convertTimeToSeconds( latestJointStates->header.stamp ), inputTimeout ) &&
                                             latestOdometry->header.frame_id == odomFrame && latestOdometry->child_frame_id == baseFrame &&
                                             std::abs( quaternionNormSquared - 1.0 ) <= Eigen::NumTraits<double>::dummy_precision();
        const VelocityCommand planarCommand = getPlanarVelocityCommand( *latestVelocityCommand );
        const bool   isCommandFinite       = planarCommand.planarVelocity.allFinite() && std::isfinite( planarCommand.yawRate );
        if ( !isStateAccepted || !isCommandFinite )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Rejected MPC state, command or schedule time/frame" );
            return;
        }


        // a stale command either rejects the tick or is replaced by standing still, as selected at startup
        if ( !isFresh( commandReceipt, commandTimeout ) )
        {
            if ( !isStaleCommandZeroed )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Rejected MPC tick: cmd_vel older than cmd_vel_timeout" );
                return;
            }
            latestVelocityCommand->linearVelocity.setZero();
            latestVelocityCommand->angularVelocity.setZero();
        }


        // Reference: contract:mpc-observation-matching
        // Companion: terrain_aware_legged_mpc/pseudocode/mpc_pseudo.md#build-the-observation-what-is-happening-now
        // observation_matching: the newest joint state, or the one at or before the odometry stamp
        sensor_msgs::msg::JointState::ConstSharedPtr jointStates = latestJointStates;
        if ( isObservationStampMatched )
        {
            const std::optional<std::size_t> matched = selectJointStateAtOrBefore( jointStateHistory, time );
            if ( !matched )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Rejected MPC tick: no joint state at or before the odometry stamp" );
                return;
            }
            jointStates = jointStateHistory[ *matched ];
        }
        const JointVectors   jointVectors   = convertJointStateMessageToJointVectors( *jointStates, jointNames );
        const RigidBodyState rigidBodyState = buildRigidBodyState( *latestOdometry, jointVectors );

        if ( !rigidBodyState.allFinite() )
        {
            RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Rejected MPC tick: nonfinite rigid-body state" );
            return;
        }


        // Reference: contract:mpc-observation-implementation
        // Observation: two interchangeable implementations (observationImplementation)
        Eigen::VectorXd estimatedState;
        if ( observationImplementation == Implementation::Project )
        {
            estimatedState = buildCentroidalState( rigidBodyState, previousYaw.value_or( rigidBodyState( 0 ) ),
                                                   *pinocchioInterface, centroidalModelInfo.robotMass );
        }
        else
        {
            estimatedState      = convertRigidBodyStateToCentroidalState( rigidBodyState, *rbdConversions );
            estimatedState( 9 ) = computeUnwrappedYaw( estimatedState( 9 ), previousYaw.value_or( estimatedState( 9 ) ) );    // yaw continuity, kept separate
        }
        previousYaw = estimatedState( 9 );


        // keep the line of the contact schedule option chosen in the constructor
        // option A: the gait scheduler's window (one period) is shorter than the horizon, so its cycle is repeated past
        // the window until twice the horizon (as far as OCS2's own gait schedule is read), and every swing has a touchdown
        // option C: OCS2's GaitSchedule, the template inserted once, read over legubiao's window [ t - T, t + 2T ]
        if ( isOcs2GaitScheduleUsed && !isOcs2GaitInserted )
        {
            gaitSchedule->insertModeSequenceTemplate( *latestModeSequenceTemplate, time, time + timeHorizon );
            isOcs2GaitInserted = true;
        }
        const ocs2::ModeSchedule plannedModeSchedule = isOcs2GaitScheduleUsed
                                                     ? gaitSchedule->getModeSchedule( time - timeHorizon, time + 2.0 * timeHorizon )                                       // option C
                                                     : buildOcs2ModeSchedule( extendPlannedContactSchedule( *latestPlannedContactSchedule, time + 2.0 * timeHorizon ) );   // option A

        // const ocs2::ModeSchedule plannedModeSchedule = buildModeScheduleFromOcs2GaitTemplate( *latestModeSequenceTemplate, time, time + timeHorizon );   // option B

        // MPC stand-up (09.01 "MPC stand-up"). Before the trigger t_a lies past every knot ( t + 2T ), so sigma = 0 holds
        // the pose; the trigger fixes t_a = t. Mode 15 until t_a + T_up, the planned schedule after.
        if ( isStandUpEnabled && !isStandUpActive )
        {
            standUp.activationTime = isStandUpTriggered ? time : time + 2.0 * timeHorizon;
        }
        const bool               isStandingUp = isStandUpEnabled && time < standUp.activationTime + standUp.duration;
        const ocs2::ModeSchedule modeSchedule = isStandingUp ? holdStanceModeUntil( plannedModeSchedule, standUp.activationTime + standUp.duration )
                                                             : plannedModeSchedule;


        // No measured-contact topic exists yet (state_estimation computes the flags but does not publish them), so the
        // observation carries the planned mode at t. The SQP solve reads only the observation's time and state; the mode
        // and input travel to the WBC inside the policy message.
        RCLCPP_WARN_ONCE( get_logger(), "No measured contacts: observation.mode is the planned mode until a contact topic exists" );
        const ContactFlags plannedContactFlags = computeContactFlagsFromMode( modeSchedule.modeAtTime( time ) );

        const Eigen::VectorXd lastInput = latestPolicy.has_value()
                                        ? latestPolicy->primalSolution.controllerPtr_->computeInput( time, estimatedState )
                                        : buildInputReference( plannedContactFlags, referenceParameters );

        const ocs2::SystemObservation observation = buildOcs2SystemObservation( time, estimatedState, plannedContactFlags, lastInput );


        // terrain: support positions from the measured configuration, then the plane of the chosen source (terrainSource)
        const std::array<Eigen::Vector3d, 4> footPositions = computeFootPositions( *pinocchioInterface, getConfigurationFromCentroidalState( estimatedState ) );
        supportPositions = supportPositions.has_value() ? updateFootSupportPositions( *supportPositions, footPositions, plannedContactFlags )
                                                        : footPositions;        // first tick: all four feet assumed on the ground

        // Foothold acceptance (foothold_plan only). Never skips the solve: a skipped solve lets the WBC's policy expire.
        // The plan must be odom-frame, fresh, from a fresh odom-frame map and of the schedule's gait session and
        // revision; otherwise this tick has no footholds and takes the measured-stance-feet plane (T1). A planned-stance
        // leg without a touchdown is marked invalid; every other leg's touchdown must come from the terrain map and its
        // phase id and time must match a swing-to-stance event after the observation, otherwise only that leg is marked
        // invalid (its swing ends at its last support height and its support point stays p_sup).
        bool isFootholdPlanAccepted = false;
        if ( terrainSource == TerrainSource::FootholdPlan )
        {
            isFootholdPlanAccepted = footholdRecord && footholdRecord->header.frame_id == odomFrame &&
                                     footholdRecord->terrain_header.frame_id == odomFrame &&
                                     isFresh( convertTimeToSeconds( footholdRecord->header.stamp ), inputTimeout ) &&
                                     isFresh( convertTimeToSeconds( footholdRecord->terrain_header.stamp ), terrainTimeout ) &&
                                     footholdRecord->gait_session == gaitRecord->gait_session &&
                                     footholdRecord->gait_revision == gaitRecord->gait_revision;
            if ( !isFootholdPlanAccepted )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000,
                                      "Foothold plan missing or rejected (provenance or age): measured-stance-feet plane, no footholds this tick" );
                latestFootholds.clear();
            }
        }
        if ( isFootholdPlanAccepted )
        {
            latestFootholds = convertFootholdPlanMessageToFootholds( *footholdRecord );
            std::string unusableLegs;
            for ( size_t leg = 0; leg < 4; ++leg )
            {
                const traversability_aware_legged_interfaces::msg::Foothold & foot   = footholdRecord->footholds[ leg ];
                Foothold &                                                     target = latestFootholds[ leg ];
                if ( !foot.has_touchdown && plannedContactFlags[ leg ] )
                {
                    target.isValid   = false;
                    target.isUnknown = false;        // no touchdown to fill
                    continue;
                }


                // the first failed condition names the reason; none: the touchdown is matched. Every failure only marks this
                // leg invalid ( never skips the solve ). No map data ( is_unknown ) is not a failure: fillUnknownFootholds puts
                // that foothold on the stance-feet plane below. Rejected on known terrain ( !is_valid, !is_unknown ): invalid.
                const auto     phase  = std::find( gaitRecord->phase_ids.begin(), gaitRecord->phase_ids.end(), foot.touchdown_phase_id );
                const size_t   k      = phase - gaitRecord->phase_ids.begin();
                const unsigned legBit = 1U << ( 3 - leg );
                const char *   reason = !foot.has_touchdown                                         ? "no touchdown"
                                      : !foot.is_valid && !foot.is_unknown                          ? "no admissible foothold"
                                      : !target.position.allFinite()                                ? "nonfinite position"
                                      : phase == gaitRecord->phase_ids.end()                        ? "phase not in schedule"
                                      : k == 0 || ( gaitRecord->contacts[ k - 1 ] & legBit ) ||
                                        !( gaitRecord->contacts[ k ] & legBit )                     ? "not swing-to-stance"
                                      : gaitRecord->event_times[ k ] != foot.touchdown_time         ? "time mismatch"
                                      : foot.touchdown_time <= time                                 ? "already passed"
                                                                                                    : nullptr;
                if ( reason != nullptr )
                {
                    target.isValid   = false;
                    target.isUnknown = false;        // an invalid leg is not filled from the stance-feet plane
                    unusableLegs  += ( unusableLegs.empty() ? "leg " : ", leg " ) + std::to_string( leg ) + " (" + reason + ")";
                    continue;
                }
                target.touchdownTime = foot.touchdown_time;
            }
            latestFootholds = fillUnknownFootholds( latestFootholds, *supportPositions, footRadius );   // no map data: on the stance-feet plane ( isFallback )

            // one throttled line per tick lists every unusable leg, so the throttle hides no leg
            if ( !unusableLegs.empty() )
            {
                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 1000, "Foothold unusable for %s: flat-ground fallback for that leg", unusableLegs.c_str() );
            }
        }

        // Reference: contract:mpc-foothold-height-bias-admission
        // Companion: terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#4g-correct-the-foothold-heights-for-the-estimator-map-height-bias-t2
        // Foothold height bias (T2). The estimator has no absolute height and drifts against the map; mixing its stance
        // heights with map footholds would flip the plane and swing heights every step. b is the low-passed mean of
        // ( p_sup,i,z - planned map height ) over the legs standing on a planned touchdown, added to a copy of the valid
        // footholds, so the record keeps raw map heights.
        if ( terrainSource == TerrainSource::FootholdPlan && !isFootholdHeightFromStanceFeet && isFootholdBiasCorrected )
        {

            // only map footholds measure the bias: a stance-feet-plane fill ( isFallback ) is already in estimator heights
            std::vector<Foothold> mapFootholds = isFootholdPlanAccepted ? latestFootholds : std::vector<Foothold>();
            for ( Foothold & foothold : mapFootholds )
            {
                foothold.isValid = foothold.isValid && !foothold.isFallback;
            }
            touchdownHeights = updateTouchdownHeightRecord( touchdownHeights, mapFootholds, plannedContactFlags, time );
            const std::optional<double> heightResidual = computeFootholdHeightResidual( *supportPositions, touchdownHeights, plannedContactFlags );
            const double                timeStep       = footholdBiasTime.has_value() ? time - *footholdBiasTime : 0.0;
            footholdBias     = updateFootholdHeightBias( footholdBias, heightResidual, timeStep, footholdBiasTimeConstant, footholdBiasLimit );
            footholdBiasTime = time;
            if ( std::abs( footholdBias - loggedFootholdBias ) > FOOTHOLD_BIAS_LOG_CHANGE && currentTime - footholdBiasLogTime >= FOOTHOLD_BIAS_LOG_PERIOD )
            {
                RCLCPP_INFO( get_logger(), "Foothold height bias (estimator - map): %.3f m", footholdBias );
                loggedFootholdBias  = footholdBias;
                footholdBiasLogTime = currentTime;
            }
        }
        std::vector<Foothold> footholds = isFootholdPlanAccepted ? applyFootholdHeightBias( latestFootholds, footholdBias ) : std::vector<Foothold>();   // b = 0 with stance_feet
        for ( size_t leg = 0; leg < footholds.size(); ++leg )
        {
            if ( footholds[ leg ].isFallback )
            {
                footholds[ leg ].position.z() = latestFootholds[ leg ].position.z();     // a stance-feet-plane fill gets no map bias
            }
        }

        // Reference: contract:mpc-terrain-source
        // Companion: terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#4b-build-the-terrain-support-points-terrain-sources-t1-and-t2
        const bool   isStanceFeetPlane = terrainSource == TerrainSource::MeasuredStanceFeet ||
                                         ( terrainSource == TerrainSource::FootholdPlan && ( !isFootholdPlanAccepted || isFootholdHeightFromStanceFeet ) );
        TerrainPlane terrainPlane      = { 0.0, 0.0, 0.0 };                                                                                         // FlatGround
        if ( isStanceFeetPlane )
        {
            terrainPlane = computeTerrainPlaneFromFootPositions( *supportPositions, footRadius );                                                    // T1 ( or T2 without a plan or with stance_feet heights )
        }
        else if ( terrainSource == TerrainSource::FootholdPlan )
        {
            terrainPlane = computeTerrainPlaneFromFootPositions( buildTerrainSupportPoints( *supportPositions, footholds, plannedContactFlags ), footRadius );   // T2
        }

        // foothold_height_source stance_feet: the plan's xy (and normals, touchdown times) on the T1 plane, foot-centre heights
        if ( isFootholdPlanAccepted && isFootholdHeightFromStanceFeet )
        {
            footholds = projectFootholdsOntoTerrainPlane( footholds, terrainPlane, footRadius );
        }


        // stand-up anchor: follows the estimate until the trigger, then frozen ( z_a = z_est - h_sup, q_a = q_meas )
        if ( isStandUpEnabled && !isStandUpActive )
        {
            standUp.anchorClearance      = estimatedState( 8 ) - computeTerrainHeightAtPosition( terrainPlane, estimatedState.segment<2>( 6 ) );
            standUp.anchorJointPositions = estimatedState.segment<12>( 12 );
            if ( isStandUpTriggered )
            {
                isStandUpActive = true;
                RCLCPP_INFO( get_logger(), "MPC stand-up: from clearance %.3f m to %.3f m over %.2f s", standUp.anchorClearance,
                             referenceParameters.nominalBaseClearance, standUp.duration );
            }
        }


        // references: where we want the robot to go
        const BaseEstimate  baseEstimate{ time, estimatedState.segment<3>( 6 ), estimatedState.segment<3>( 9 ) };
        const bool isTerrainPreviewFresh = latestTerrainPreview && !isStandingUp && isFresh( terrainPreviewTime, terrainTimeout );
        const TerrainPreview terrainPreview{ isTerrainPreviewFresh ? &*latestTerrainPreview : nullptr, terrainPreviewHalfExtent, footholdBias };
        MpcReferences       references = buildMpcReferences( baseEstimate, *latestVelocityCommand, modeSchedule, footholds, terrainPlane,
                                                           referenceParameters, terrainPreview );
        if ( isStandingUp )
        {
            references.targetTrajectories = applyStandUpToTargetTrajectories( references.targetTrajectories, standUp, referenceParameters );
        }

        if ( !isMpcInitialized )
        {
            initializeMpc( *mpc, references.targetTrajectories );
            isMpcInitialized = true;
        }
        setOcs2References( *referenceManager, references );
        referenceManager->setTerrainReferences( *supportPositions, footholds, terrainPlane, footRadius );        // swing heights and terrain normal: a separate route


        // REVIEW(2026-12-15) TEMPORARY DEBUG, remove: the solve hangs in setupQuadraticSubproblem with ground truth
        // odometry and accepted foothold plans; log the events inside the horizon and the smallest gap between them
        {
            size_t eventsInHorizon = 0;
            double smallestGap     = 1e9;
            double previousEvent   = time;
            for ( const double eventTime : modeSchedule.eventTimes )
            {
                if ( eventTime > time && eventTime < time + timeHorizon )
                {
                    ++eventsInHorizon;
                    smallestGap   = std::min( smallestGap, eventTime - previousEvent );
                    previousEvent = eventTime;
                }
            }
            const bool isSuspicious = eventsInHorizon > 20 || smallestGap < 1e-3;
            static size_t debugTick = 0;
            if ( isSuspicious || ++debugTick % 200 == 0 )
            {
                RCLCPP_WARN( get_logger(), "DEBUG schedule: t %.6f clock %.6f events %zu (in horizon %zu) smallest gap %.3e planned switches %zu window %.6f standing %d footholds %d",
                             time, currentTime, modeSchedule.eventTimes.size(), eventsInHorizon, smallestGap,
                             latestPlannedContactSchedule ? latestPlannedContactSchedule->switchTimes.size() : 0,
                             latestPlannedContactSchedule ? latestPlannedContactSchedule->windowStartTime : 0.0, isStandingUp, isFootholdPlanAccepted );
                if ( isSuspicious && latestPlannedContactSchedule )
                {
                    std::string switches;
                    for ( const double s : latestPlannedContactSchedule->switchTimes ) { switches += std::to_string( s ) + " "; }
                    RCLCPP_WARN( get_logger(), "DEBUG planned switches: %s", switches.c_str() );
                }
            }
        }

        // solve and hand off the policy
        const std::chrono::steady_clock::time_point solveStart = std::chrono::steady_clock::now();
        const bool                                  isSolved   = updateMpc( *mpc, observation );
        const double solveDuration = std::chrono::duration<double>( std::chrono::steady_clock::now() - solveStart ).count();
        solveDurationSum += solveDuration;
        solveDurationMax  = std::max( solveDurationMax, solveDuration );
        ++solveCount;
        if ( solveCount == SOLVE_TIMING_REPORT_COUNT )
        {
            RCLCPP_INFO( get_logger(), "updateMpc wall time over %d solves: mean %.1f ms, max %.1f ms", solveCount,
                         1e3 * solveDurationSum / solveCount, 1e3 * solveDurationMax );
            solveCount       = 0;
            solveDurationSum = 0.0;
            solveDurationMax = 0.0;
        }

        if ( isSolved )
        {
            latestPolicy = getMpcPolicy( *mpc, observation );
            policySequence++;
            lastSolveTime = time;

            // publishers.mpc_policy.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
            const double mpcPolicyClockTime = get_clock()->now().seconds();
            if ( !( mpcPolicyFps > 0.0 && mpcPolicyClockTime >= lastMpcPolicyMessageTime && mpcPolicyClockTime - lastMpcPolicyMessageTime < 1.0 / mpcPolicyFps ) )
            {
                lastMpcPolicyMessageTime = mpcPolicyClockTime;
                policyPublisher->publish( convertMpcPolicyToFlattenedControllerMessage( *latestPolicy, resetEpoch, policySequence ) );
            }
        }
    }

    //TODO add support for receiving the normal forces (check if this is already in ocs2_msgs::msg::)


}  // namespace terrain_aware_legged_mpc

RCLCPP_COMPONENTS_REGISTER_NODE( terrain_aware_legged_mpc::MpcNode )
