/**
 * @file ReferenceManager.hpp
 * @brief Declarations of the MPC reference generation: planned mode schedule, desired base
 *        trajectory, state and input references, and their handoff to the OCS2 reference manager.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <mutex>
#include <optional>

#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_legged_robot/reference_manager/SwitchedModelReferenceManager.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerInterface.h>

namespace locomotion_reference { class TerrainMap; }


// get planned contact schedule
// adapt contact schedule to ocs2 modeSchedule
// mode = 8*c_FL + ...

// get trajectory reference
// compute nominal body motion get the desired body trajectory

// calcualte terrain relative height and altitude
// zb = h + z_nom

// calculate gravity compensating input foot force reference
// account for surface normal, and terrain?

// Nst = sum(c_FL + c_FR + c_HL + c_HR)

// f_ref,i = -mg/Nst,   stance
// f_ref,i = 0,         swing

// get foothold plan (position, normal)
// get terrain geometry 
// terrain param preperation

// switched reference manager
// get cost and constraint references for the OCS2 optimal control problem

// output cost and constraint references so that we can formulate the OCS2 optimal control problem

// MPC reference generation only. Measured contact mode belongs in Observation.

// 1. Planned contacts and terrain
// TODO Get the planned contact flags and switch times from the gait scheduler.
// TODO Encode each phase: mode = 8*c_FL + 4*c_FR + 2*c_RL + c_RR.
// TODO Build ocs2::ModeSchedule(switch_times, modes).
// TODO Get each planned foothold and its surface normal in W.

// 2. Desired base trajectory
// TODO Start from the estimated base XY, yaw, and timestamp t_0.
// TODO Sample the horizon: t[k] = t_0 + k*dt, k = 0, ..., N.
// TODO At each sample, rotate commanded XY velocity into the world frame W: v_ref = R_z(yaw_ref)*v_cmd.
// TODO Advance desired XY: p_ref_xy[k+1] = p_ref_xy[k] + dt*v_ref[k].
// TODO Advance desired yaw: yaw_ref[k+1] = yaw_ref[k] + dt*yaw_rate_cmd.
// TODO Set desired base height: z_ref = h_support + z_nom.

// 3. State reference (24 values per sample)
// TODO Set nominal roll and pitch to zero for the flat-ground baseline.
// TODO Use the nominal standing joint angles (12 values).
// TODO Approximate normalized momentum: h_ref/m = [v_ref_x, v_ref_y, 0, 0, 0, 0].
// TODO Pack x_ref = [h_ref/m, base position, yaw/pitch/roll, joint angles].

// 4. Input reference (24 values per sample)
// TODO Count planned stance feet: N_st = sum_i(c_i).
// TODO Set each stance foot's force reference to -m*g_W/N_st when N_st > 0.
// TODO Set swing-foot force references to zero.
// TODO Set all force references to zero if N_st = 0.
// TODO Set nominal joint velocities to zero (12 values).
// TODO Pack u_ref = [four 3D foot force references, joint velocities].

// 5. OCS2 handoff
// TODO Build ocs2::TargetTrajectories(times, state_refs, input_refs).
// TODO Pass the planned mode schedule separately to the reference manager.
// TODO Provide swing trajectories and planned footholds separately.
// TODO Use the planned normals for friction constraints, not nominal weight sharing.


namespace terrain_aware_legged_mpc{


    /** Planned contact flags of the four feet, in the order FL, FR, RL, RR (true = stance). */
    using ContactFlags = std::array<bool, 4>;


    /**
     * Which of two interchangeable implementations of one step runs: OCS2's single call, or our building blocks, which
     * spell out the intermediate steps of the equation reference and the diagrams. Both compute the same quantity; each
     * pair is listed in ../../docs/ocs2_equivalence_audit.md and selected by a ROS parameter declared in MpcNode's constructor.
     */
    enum class Implementation{ // TODO: Move to MpcDesign.hpp

        /// OCS2's function or class (CppAD derivatives where it has them).
        Ocs2,

        /// This package's building blocks (finite-difference derivatives inside the solver). // TODO: Rename to Custom
        Project
    };


    /** Where the terrain plane under the robot comes from (REVIEW: which source to keep is open; both are kept). */
    enum class TerrainSource{ // //TODO: Move to MpcDesign.hpp

        /// Plane ( 0, 0, 0 ): the flat-ground baseline.
        FlatGround,

        /// T1: FK of the measured joint state at each foot's last planned stance.
        MeasuredStanceFeet,

        /// T2: T1, with each swing foot replaced by its valid planned foothold (FootholdPlan.msg).
        FootholdPlan
    };


    /** How OCS2's swing planner gets its lift-off and touch-down heights. */
    enum class SwingHeightSource{

        /// OCS2's flat-ground heights, update( modeSchedule, 0 ).
        Ocs2FlatGround,

        /// Terrain-aware heights from buildSwingHeightSequences: support heights and planned footholds.
        TerrainAware
    };


    /** Which curve gives the MPC's vertical swing reference (read by the building-block normal-velocity constraint). */
    enum class SwingTrajectorySource{

        /// OCS2's SwingTrajectoryPlanner spline: apex min( z_lo, z_td ) + kappa h_sw.
        Ocs2,

        /// Our swing curve (08.03, locomotion_reference SwingTrajectory) with the foothold plan's apex (eq:mpc-swing-height-reference-ours).
        LocomotionReference
    };


    /**
     * Planned contact schedule from the gait scheduler, in the layout of ocs2::ModeSchedule:
     * phase i lies between switchTimes[ i - 1 ] and switchTimes[ i ], so there is one more phase
     * than there are switch times.
     */
    struct PlannedContactSchedule{

        /// Earliest time the schedule covers (event_times[ 0 ], the stamp of the message), s.
        double                    windowStartTime;

        /// Contact switch times, increasing, all after windowStartTime, s.
        std::vector<double>       switchTimes;

        /// Contact flags of each phase, size switchTimes.size() + 1.
        std::vector<ContactFlags> phaseContactFlags;
    };


    /**
     * Convex support region of one foothold in its plane chart (Grandia et al., Sec. IV-C): the planner's polygon,
     * expressed through eq:perceptive-plane-chart and eq:perceptive-polygon-edge-normal.
     */
    struct FootholdRegion{

        /// Plane origin o (the planned foothold), m, W.
        Eigen::Vector3d              origin;

        /// Tangent basis U = [ t_1  t_2 ] of the plane, orthonormal, U^T n = 0, W.
        Eigen::Matrix<double, 3, 2>  tangentBasis;

        /// Polygon vertices u_j in the plane chart, counter-clockwise, N >= 3, m.
        std::vector<Eigen::Vector2d> vertices;

        /// Unit outward normal a_j of each edge u_j -> u_{j+1}, plane chart.
        std::vector<Eigen::Vector2d> edgeNormals;
    };


    /**
     * Signed distance field sampled on a regular grid (eq:perceptive-sdf-trilinear): positive outside obstacles.
     * Sample ( a, b, c ) lies at origin + spacing ( a, b, c ) and is stored at values[ a + size_x ( b + size_y c ) ].
     */
    struct SignedDistanceField{

        /// Grid origin g_0, the centre of voxel ( 0, 0, 0 ), m, W.
        Eigen::Vector3d     origin;

        /// Grid spacing Delta, m.
        double              spacing;

        /// Number of samples along x, y, z.
        Eigen::Vector3i     size;

        /// Signed distance samples d_abc, m.
        std::vector<double> values;
    };


    /** One planned foothold from the foothold planner, expressed in W. */
    struct Foothold{

        /// Foothold position, m, W.
        Eigen::Vector3d position;

        /// Unit surface normal, W.
        Eigen::Vector3d normal;

        /// The foothold may serve as a reference: true from the map or after fillUnknownFootholds; false when the planner rejected it or MpcNode found it unusable.
        bool            isValid;

        /// Time of the matched touchdown event, s; none: no XY touchdown cost, and the swing-height rule takes the first swing after t_0.
        std::optional<double> touchdownTime = std::nullopt;

        /// The planner had no map data here; position holds the nominal x, y.
        bool            isUnknown  = false;

        /// Position filled from the stance-feet plane (fillUnknownFootholds), not the map.
        bool            isFallback = false;

        /// Convex support region; none: no region constraint for this foothold.
        std::optional<FootholdRegion> region = std::nullopt;

        /// Apex height h_ap of the swing to this foothold (FootholdPlan), m; <= 0: not given.
        double          swingApexHeight = 0.0;
    };


    /** The estimated base pose at the start of the horizon, expressed in W. */
    struct BaseEstimate{

        /// Time t_0 of the estimate, s.
        double          time;

        /// Base position, m, W.
        Eigen::Vector3d position;

        /// Base orientation as ZYX Euler angles (yaw, pitch, roll), rad.
        Eigen::Vector3d orientation;
    };


    /** The commanded base velocity, from cmd_vel. */
    struct VelocityCommand{

        /// Planar velocity in the heading frame (x forward, y left), m/s.
        Eigen::Vector2d planarVelocity;

        /// Yaw rate, rad/s.
        double          yawRate;
    };


    /**
     * The commanded base twist with all six components from cmd_vel, kept exactly as received.
     * The active projection uses level heading-frame linear x and y and yaw rate.
     * A frame convention for the remaining components is pending.
     */
    struct SpatialVelocityCommand{

        /// Linear velocity ( v_x, v_y, v_z ), m/s, command frame.
        Eigen::Vector3d linearVelocity;

        /// Angular velocity ( omega_x, omega_y, omega_z ), rad/s, command frame.
        Eigen::Vector3d angularVelocity;
    };


    /** The desired planar base pose at one horizon sample: position and yaw, expressed in W. */
    struct PlanarReferencePose{

        /// Planar position ( x, y ), m, W.
        Eigen::Vector2d position;

        /// Yaw, rad.
        double          yaw;
    };


    /** The desired full base pose at one horizon sample, expressed in W (proposed spatial reference). */
    struct SpatialReferencePose{

        /// Base position, m, W.
        Eigen::Vector3d position;

        /// R_WB, rotation of the base frame B relative to W.
        Eigen::Matrix3d rotation;
    };


    /** One sample of the desired base trajectory over the horizon, expressed in W. */
    struct BaseReferenceSample{

        /// Sample time t[ k ], s.
        double          time;

        /// Base position, m, W.
        Eigen::Vector3d position;

        /// Yaw, rad.
        double          yaw;

        /// Pitch from the terrain plane, rad (0 on flat ground).
        double          pitch;

        /// Roll from the terrain plane, rad (0 on flat ground).
        double          roll;

        /// Planar velocity, m/s, W.
        Eigen::Vector2d planarVelocity;

        /// Vertical velocity dz_ref/dt along the terrain plane, m/s, W (0 on flat ground).
        double          verticalVelocity;
    };


    /** Terrain plane z = a + b*x + c*y in W, fitted to the support points of the feet (the terrain surface, not the foot frames). */
    struct TerrainPlane{

        /// Plane height a at x = y = 0 of W, m.
        double height;

        /// Slope b = dz/dx in W, 1.
        double slopeX;

        /// Slope c = dz/dy in W, 1.
        double slopeY;
    };


    /** Optional elevation-map preview of the centred nominal stance rectangle. */
    struct TerrainPreview{

        /// Elevation map of the preview, not owned; null: no fresh preview.
        const locomotion_reference::TerrainMap * map = nullptr;

        /// Longitudinal and lateral half-extents of the nominal stance rectangle, m.
        Eigen::Vector2d halfExtent = Eigen::Vector2d::Zero();

        /// Height bias, estimator minus map elevation, m.
        double heightBias = 0.0;
    };


    /** The lift-off and touch-down heights of every foot for every phase of a mode schedule, as OCS2's swing planner reads them. */
    struct SwingHeightSequences{

        /// Lift-off heights [ foot ][ phase ] of the terrain surface (foot frame minus foot radius), m, W.
        std::array<std::vector<double>, 4> liftOffHeights;

        /// Touch-down heights [ foot ][ phase ], m, W.
        std::array<std::vector<double>, 4> touchDownHeights;
    };


    /** One swing of one foot for our swing curve (eq:mpc-swing-height-reference-ours). */
    struct SwingSegment{

        /// Lift-off time t_lo, s.
        double liftOffTime;

        /// Touchdown time t_td, s.
        double touchdownTime;

        /// Lift-off height z_lo of the terrain surface (foot frame minus foot radius, as SwingHeightSequences), m, W.
        double liftOffHeight;

        /// Touchdown height z_td, m, W.
        double touchdownHeight;

        /// Apex height h above the straight line at mid-swing, m.
        double apexHeight;
    };


    /** Fixed parameters of the reference generation. */
    struct ReferenceParameters{

        /// Sample spacing dt, s.
        double                       timeStep;

        /// Number of steps N, so the horizon has N + 1 samples.
        int                          numberOfSteps;

        /// Nominal base height z_nom above the terrain plane, m.
        double                       nominalBaseClearance;

        /// Total robot mass m, kg.
        double                       robotMass;

        /// Gravity vector ( 0, 0, -9.81 ), m/s^2, W.
        Eigen::Vector3d              gravity;

        /// Standing joint angles, rad, order FL, FR, RL, RR.
        Eigen::Matrix<double, 12, 1> standingJointPositions;

        /// Pitch alignment weight alpha_theta in [ 0, 1 ]: 1 pitches with the terrain, 0 holds level.
        double                       pitchAlignmentWeight = 1.0;

        /// Roll alignment weight alpha_phi in [ 0, 1 ]: 1 rolls with the terrain, 0 holds level.
        double                       rollAlignmentWeight  = 1.0;
    };


    /**
     * The anchor and timing of the MPC stand-up (09.01 "MPC stand-up"). Before the trigger the anchor follows the
     * estimate and the activation time lies in the future of every knot, so sigma = 0 holds the current pose.
     */
    struct StandUpReference{

        /// Activation time t_a, s.
        double                       activationTime;

        /// Stand-up duration T_up > 0, s.
        double                       duration;

        /// Anchor clearance z_a = z_est( t_a ) - h_sup, m.
        double                       anchorClearance;

        /// Anchor joint angles q_a = q_meas( t_a ), rad, order FL, FR, RL, RR.
        Eigen::Matrix<double, 12, 1> anchorJointPositions;
    };


    /** Everything the OCS2 optimal control problem reads as a reference for one solve. */
    struct MpcReferences{

        /// Cost references x_ref( t ), u_ref( t ).
        ocs2::TargetTrajectories targetTrajectories;

        /// Planned contact modes and switch times.
        ocs2::ModeSchedule       modeSchedule;

        /// Constraint references, order FL, FR, RL, RR.
        std::vector<Foothold>    footholds;
    };


    // 1. Planned contacts and terrain

    /**
     * Compute the OCS2 contact mode of one contact phase.
     *
     * pseudo-code:
     *     mode = 8*c_FL + 4*c_FR + 2*c_RL + c_RR
     *
     * @param contactFlags  Planned contact flags, order FL, FR, RL, RR.
     * @return              mode = 8*c_FL + 4*c_FR + 2*c_RL + c_RR, in [ 0, 15 ].
     */
    std::size_t computeContactModeFromFlags( const ContactFlags & contactFlags );

    /**
     * Compute the planned contact flags of one OCS2 contact mode (the inverse of computeContactModeFromFlags).
     *
     * pseudo-code:
     *     c_FL = ( mode >> 3 ) & 1
     *     c_FR = ( mode >> 2 ) & 1
     *     c_RL = ( mode >> 1 ) & 1
     *     c_RR =   mode        & 1
     *
     * @param mode  OCS2 contact mode, in [ 0, 15 ].
     * @return      Contact flags, order FL, FR, RL, RR.
     */
    ContactFlags computeContactFlagsFromMode( std::size_t mode );

    /// s, eps_s: a previous switch closer than this to the latest window start is the same boundary (floating-point
    /// rounding of n T / 2 against the message stamp) and is re-planned by the latest window, so no zero-length phase is
    /// kept. REVIEW(2026-12-15): CTL-BUG-MPC-0099.
    constexpr double SWITCH_TIME_TOLERANCE = 1e-6;

    /**
     * Update the planned contact schedule with a newly received one, keeping the recent history.
     *
     * pseudo-code:
     *     t_w      = latest.windowStartTime
     *     history  = previous switch times s with t_w - T_hist < s < t_w - eps_s, with the phase that follows each
     *                (eps_s = SWITCH_TIME_TOLERANCE: a switch at t_w up to rounding is re-planned by the latest window)
     *     phase_0  = previous phase in force before the first kept switch (or latest phase 0 if none is kept)
     *
     *     merged.switchTimes       = [ history, t_w if latest phase 0 differs from the last history phase, latest.switchTimes ]
     *     merged.phaseContactFlags = [ phase_0, phases after history, ( latest phase 0 ), latest phases 1.. ]
     *     merged.windowStartTime   = max( previous.windowStartTime, t_w - T_hist )   when history is kept, or when none is
     *                                kept but the previous first phase continues into the latest one; otherwise t_w
     *
     * Each gait schedule message starts at its stamp, in the middle of a phase. OCS2's swing planner needs the
     * lift-off time of every swing in the schedule, and the swing in progress lifted off before the stamp; the
     * history keeps that lift-off from an earlier message (ocs2::legged_robot::GaitSchedule likewise keeps
     * one horizon of history).
     *
     * @param previous         The stored planned schedule.
     * @param latest           The schedule just received.
     * @param historyDuration  s, T_hist, how far back before the latest window switches are kept (the MPC horizon).
     * @return                 The merged schedule.
     */
    PlannedContactSchedule updatePlannedContactSchedule( const PlannedContactSchedule & previous,
                                                         const PlannedContactSchedule & latest,
                                                         double                         historyDuration );

    /**
     * Extend a planned contact schedule past its window by repeating its gait cycle, so every planned swing in the
     * horizon ends in a touchdown (OCS2's swing planner refuses a swing without one). The gait scheduler publishes
     * one period; the MPC horizon is longer.
     *
     * pseudo-code:
     *     phases P_0 (partial, from windowStartTime), P_1 .. P_{n-1} (complete), P_n (open);  switch times s_1 .. s_n
     *     if P_n is all-stance: return unchanged                         (stance may last forever)
     *     p = smallest p in [ 1, n ] with flags( P_{n-p} ) = flags( P_n )   (the cycle length in phases)
     *     duration( flags ) = length of the latest complete phase with these flags, else the mean complete-phase length
     *                         (the gait scheduler's one-period trot window has one complete phase; its halves are equal)
     *     if p or any cycle duration is unknown: append all-stance at endTime        (planned stop past the horizon)
     *     else: repeat flags( P_{n-p+1} ), ..., flags( P_n ) with their durations from s_n until a switch passes endTime,
     *           then all-stance once the last phase has run its duration (every swing ends before the final phase)
     *
     * @param plannedContactSchedule  The planned schedule, as the gait scheduler sent it.
     * @param endTime                 s, the schedule is extended until a switch lies at or after this time.
     * @return                        The extended schedule (the window part unchanged).
     */
    PlannedContactSchedule extendPlannedContactSchedule( const PlannedContactSchedule & plannedContactSchedule,
                                                         double                         endTime );

    /**
     * Build the OCS2 mode schedule from the planned contact schedule (contact schedule option A: GaitSchedule).
     *
     * pseudo-code:
     *     for each phase i:
     *         modes[ i ] = computeContactModeFromFlags( phaseContactFlags[ i ] )
     *
     *     before windowStartTime: one stance phase ( mode 15 ), so every swing in the schedule has a lift-off time
     *     modes       = [ 15, modes ]
     *     switchTimes = [ windowStartTime, switchTimes ]
     *
     *     modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
     *
     *     Correction (2026-12-06): the design said SwitchedModelReferenceManager tiles its reference.info template past
     *     the last switch. It does not: it replaces the whole schedule. The caller extends the planned schedule with
     *     extendPlannedContactSchedule first, so the schedule covers the horizon.
     *
     * The stance phase lies before the window, so it does not change the mode at or after the start of the
     * horizon; only the first swing after start-up gets windowStartTime as its lift-off time.
     *
     * @param plannedContactSchedule  Switch times and contact flags per phase, from the gait scheduler.
     * @return                        ocs2::ModeSchedule( switchTimes, modes ).
     */
    ocs2::ModeSchedule buildOcs2ModeSchedule( const PlannedContactSchedule & plannedContactSchedule );

    /**
     * Build the OCS2 mode schedule over the horizon by tiling a periodic gait template from t = 0
     * (contact schedule option B: OCS2 gait template).
     *
     * pseudo-code:
     *     T = template.switchingTimes.back()                          (gait period; switchingTimes[ 0 ] = 0)
     *     n = floor( t_0 / T )                                         (the cycle that contains t_0)
     *
     *     for each cycle m = n, n + 1, ... while m*T < t_f:
     *         for each template phase j:
     *             phase starts at m*T + template.switchingTimes[ j ] with mode template.modeSequence[ j ]
     *
     *     keep the mode in force at t_0 first, then every phase start in ( t_0, t_f ) as a switch time
     *     modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
     *
     * Tiling from t = 0, not from the time the template arrives (as ocs2::legged_robot::GaitSchedule's
     * insertModeSequenceTemplate does), keeps the phase identical to locomotion_reference's gait_scheduler,
     * whose phase is floor( t / ( T / 2 ) ); its foothold planner and swing controller then agree with the MPC.
     *
     * @param modeSequenceTemplate  Periodic gait template: switching times from 0 to T, s, and OCS2 mode numbers.
     * @param initTime              t_0, start of the horizon, s.
     * @param finalTime             t_f, end of the horizon, s.
     * @return                      ocs2::ModeSchedule( switchTimes, modes ) covering [ t_0, t_f ].
     */
    ocs2::ModeSchedule buildModeScheduleFromOcs2GaitTemplate( const ocs2::legged_robot::ModeSequenceTemplate & modeSequenceTemplate,
                                                      double                                         initTime,
                                                      double                                         finalTime );


    /**
     * Update the support position of each foot: the foot frame's position at its most recent planned stance.
     *
     * pseudo-code:
     *     for each foot i:
     *         p_sup,i = FK_i( q ),          c_i = 1 (planned stance now)
     *         p_sup,i = previous p_sup,i,   c_i = 0 (swing: keep where the foot last stood)
     *
     * FK_i( q ) comes from computeFootPositions (PredictionModel.hpp) on the measured configuration. The flags are the
     * planned ones (no measured contacts yet), so a late touchdown stores an airborne position for one tick.
     *
     * @param previousSupportPositions  m, p_sup,i from the previous tick, W, order FL, FR, RL, RR.
     * @param footPositions             m, FK_i( q ) now, W.
     * @param contactFlags              Planned contact flags now.
     * @return                          m, the updated support positions, W.
     */
    std::array<Eigen::Vector3d, 4> updateFootSupportPositions( const std::array<Eigen::Vector3d, 4> & previousSupportPositions,
                                                               const std::array<Eigen::Vector3d, 4> & footPositions,
                                                               const ContactFlags &                   contactFlags );

    /**
     * Build the four terrain support points from the support positions and the planned footholds (terrain source option T2).
     *
     * pseudo-code:
     *     for each foot i:
     *         s_i = foothold_i.position,   c_i = 0 and foothold_i is valid        (a swing foot: where it will land)
     *         s_i = p_sup,i,               otherwise                              (where the foot stands or last stood)
     *
     *     option T1 (measured stance feet) uses s_i = p_sup,i for every foot and does not call this function
     *
     * @param supportPositions  m, p_sup,i, W, foot-frame heights.
     * @param footholds         Planned footholds, order FL, FR, RL, RR, W, foot-frame heights; empty means none.
     * @param contactFlags      Planned contact flags now.
     * @return                  m, s_i, W, foot-frame heights.
     */
    std::array<Eigen::Vector3d, 4> buildTerrainSupportPoints( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                              const std::vector<Foothold> &          footholds,
                                                              const ContactFlags &                   contactFlags );


    /** The raw map height of one leg's planned touchdown (terrain source T2), kept to measure the estimator-map height bias. */
    struct PlannedTouchdown{

        /// Touchdown event time, s.
        double time;

        /// Foothold z from the plan: map elevation + foot height offset (foot-frame height), no bias, m, W.
        double height;
    };


    /** Each leg's next planned touchdown and the touchdown it currently stands on, raw map heights. */
    struct TouchdownHeightRecord{

        /// Next accepted touchdown of each leg, still ahead.
        std::array<std::optional<PlannedTouchdown>, 4> pending;

        /// Touchdown of each leg's current stance; none in swing.
        std::array<std::optional<PlannedTouchdown>, 4> landed;
    };

    /**
     * Advance each leg's planned-touchdown record by one tick (terrain source T2).
     *
     * pseudo-code:
     *     for each leg i:
     *         c_i = 0:                                      landed_i = none                (the leg lifted off)
     *         c_i = 1 and pending_i and pending_i.t <= t:   landed_i = pending_i, pending_i = none
     *
     *         foothold_i valid with a touchdown time t_td > t:   pending_i = ( t_td, foothold_i.position.z )
     *         foothold_i given, not usable, c_i = 0, pending_i.t > t:   pending_i = none   (no map height for this swing)
     *
     * @param record        The record of the previous tick.
     * @param footholds     Accepted footholds now, raw map heights, order FL, FR, RL, RR; empty means none (record kept).
     * @param contactFlags  Planned contact flags now.
     * @param time          s, observation time t.
     * @return              The updated record.
     */
    TouchdownHeightRecord updateTouchdownHeightRecord( const TouchdownHeightRecord & record,
                                                       const std::vector<Foothold> & footholds,
                                                       const ContactFlags &          contactFlags,
                                                       double                        time );

    /**
     * Measure the estimator-map height residual: the mean, over stance legs standing on a planned touchdown, of the
     * estimated foot height minus the planned (map) foothold height.
     *
     * pseudo-code:
     *     r_i = p_sup,i,z - landed_i.height        for every leg i with c_i = 1 and landed_i
     *     r   = mean( r_i ),  none if there is no such leg
     *
     * @param supportPositions  m, p_sup,i, W, foot-frame heights from the state estimator.
     * @param record            Planned touchdowns, raw map heights.
     * @param contactFlags      Planned contact flags now.
     * @return                  m, r (estimator minus map), or none.
     */
    std::optional<double> computeFootholdHeightResidual( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                         const TouchdownHeightRecord &          record,
                                                         const ContactFlags &                   contactFlags );

    /**
     * Low-pass the estimator-map height bias toward a new residual (first order) and clamp it.
     *
     * pseudo-code:
     *     no residual or dt <= 0:   b' = b
     *     otherwise:                b' = b + ( 1 - exp( -dt / tau ) ) * ( r - b )
     *     b' = clamp( b', -b_max, b_max )
     *
     * @param bias          m, b of the previous tick.
     * @param residual      m, r of this tick, or none.
     * @param timeStep      s, dt, observation time since the previous tick.
     * @param timeConstant  s, tau > 0.
     * @param limit         m, b_max >= 0.
     * @return              m, b'.
     */
    double updateFootholdHeightBias( double bias, const std::optional<double> & residual, double timeStep, double timeConstant, double limit );

    /**
     * Shift every valid foothold by the estimator-map height bias, so foothold heights share the estimator's height reference.
     *
     * pseudo-code:
     *     foothold'_i = foothold_i,  foothold'_i.position.z += b   if foothold_i is valid
     *
     * @param footholds  Footholds, raw map heights, W.
     * @param bias       m, b (estimator minus map).
     * @return           The shifted copy.
     */
    std::vector<Foothold> applyFootholdHeightBias( const std::vector<Foothold> & footholds, double bias );

    /**
     * Put every valid foothold on the terrain plane at its planar position (foothold_height_source stance_feet): the plan
     * gives where to step, the plane through the measured stance feet gives the height.
     *
     * pseudo-code:
     *     foothold'_i = foothold_i,  foothold'_i.position.z = h( foothold_i.position.xy ) + r_foot   if foothold_i is valid
     *     ( normal and touchdown time unchanged )
     *
     * @param footholds     Footholds, W.
     * @param terrainPlane  The terrain plane (T1: computeTerrainPlaneFromFootPositions( p_sup, r_foot )).
     * @param footRadius    m, r_foot: foot-centre heights, as the planner's ( ground + foot height offset ).
     * @return              The projected copy.
     */
    std::vector<Foothold> projectFootholdsOntoTerrainPlane( const std::vector<Foothold> & footholds, const TerrainPlane & terrainPlane, double footRadius );

    /**
     * Compute the fallback position of a foothold the map has no data for: the stance-feet terrain plane's height at the
     * nominal touchdown point, raised by the foot radius to the foot frame.
     *
     * pseudo-code:
     *     p_fh = ( x_td, y_td, h( x_td, y_td ) + r_foot )        h from computeTerrainHeightAtPosition on the T1 plane
     *
     * @param terrainPlane       The T1 terrain plane z = a + b x + c y, W, the terrain surface.
     * @param touchdownPosition  m, the nominal touchdown point x, y the planner sent, W.
     * @param footRadius         m, the foot-sphere radius.
     * @return                   m, the fallback foothold, W, foot-frame height.
     */
    Eigen::Vector3d computeFallbackFootholdPosition( const TerrainPlane &    terrainPlane,
                                                     const Eigen::Vector2d & touchdownPosition,
                                                     double                  footRadius );

    /**
     * Fill every foothold the planner had no map data for from the plane through the stance feet (T1), so the MPC keeps
     * planning over unseen ground. Footholds rejected on known terrain are not unknown and are left unchanged.
     *
     * pseudo-code:
     *     plane_T1 = computeTerrainPlaneFromFootPositions( supportPositions, footRadius )
     *     for each foothold i:
     *         position = computeFallbackFootholdPosition( plane_T1, position.xy, footRadius ),
     *         normal = +z, isValid = true, isFallback = true,                              isUnknown
     *         unchanged,                                                                   otherwise
     *
     * @param footholds         Planned footholds, order FL, FR, RL, RR, W, foot-frame heights.
     * @param supportPositions  m, p_sup,i, W, foot-frame heights.
     * @param footRadius        m, the foot-sphere radius.
     * @return                  The footholds with the unknown ones filled.
     */
    std::vector<Foothold> fillUnknownFootholds( const std::vector<Foothold> &          footholds,
                                                const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                double                                 footRadius );


    /**
     * Compute the terrain plane through the support points of the four feet (least squares).
     *
     * pseudo-code:
     *     z_i = s_i,z - r_foot                    (foot frame to terrain surface: the foot frame is the centre of the foot sphere)
     *
     *     [ 1  s_1,x  s_1,y ]   [ a ]   [ z_1 ]
     *     [ ...           ] * [ b ] = [ ... ]      solved in the least-squares sense (4 points, 3 unknowns)
     *     [ 1  s_4,x  s_4,y ]   [ c ]   [ z_4 ]
     *
     * @param supportPoints  m, s_i, W, foot-frame heights, order FL, FR, RL, RR.
     * @param footRadius     m, r_foot (0.02 on the Go2).
     * @return               The terrain plane z = a + b*x + c*y.
     */
    TerrainPlane computeTerrainPlaneFromFootPositions( const std::array<Eigen::Vector3d, 4> & supportPoints,
                                                       double                                 footRadius );

    /**
     * Compute the terrain height at a planar position.
     *
     * pseudo-code:
     *     h( x, y ) = a + b*x + c*y
     *
     * @param terrainPlane  The terrain plane.
     * @param position      m, ( x, y ), W.
     * @return              m, h( x, y ), W.
     */
    double computeTerrainHeightAtPosition( const TerrainPlane & terrainPlane, const Eigen::Vector2d & position );

    /**
     * Compute the base pitch and roll that align the base z axis with the terrain normal, at a given yaw.
     *
     * pseudo-code:
     *     s_x = b*cos( yaw ) + c*sin( yaw )            (slope along the heading)
     *     s_y = -b*sin( yaw ) + c*cos( yaw )           (slope to the left)
     *     N   = sqrt( 1 + s_x^2 + s_y^2 )
     *
     *     pitch = atan( -s_x )                         (nose up on an uphill slope)
     *     roll  = asin( s_y / N )                      (left side up when the ground rises to the left)
     *
     *     then the z column of R_z( yaw ) R_y( pitch ) R_x( roll ) is the plane normal ( -b, -c, 1 ) / N
     *
     * @param terrainPlane  The terrain plane.
     * @param yaw           rad, the desired yaw.
     * @return              rad, ( pitch, roll ).
     */
    Eigen::Vector2d computeTerrainAlignedPitchRoll( const TerrainPlane & terrainPlane, double yaw );

    /**
     * Scale a terrain-aligned pitch and roll by one weight per axis (eq:mpc-terrain-attitude-weighting).
     *
     * pseudo-code:
     *     pitch_ref = alpha_theta * pitch
     *     roll_ref  = alpha_phi * roll
     *
     * @param pitchRoll             rad, the terrain-aligned ( pitch, roll ).
     * @param pitchAlignmentWeight  alpha_theta in [ 0, 1 ].
     * @param rollAlignmentWeight   alpha_phi in [ 0, 1 ].
     * @return                      rad, the weighted ( pitch, roll ).
     */
    Eigen::Vector2d computeWeightedTerrainAttitude( const Eigen::Vector2d & pitchRoll, double pitchAlignmentWeight, double rollAlignmentWeight );

    /**
     * Compute the unit normal of the terrain plane.
     *
     * pseudo-code:
     *     n = ( -b, -c, 1 ) / sqrt( 1 + b^2 + c^2 )
     *
     * @param terrainPlane  The terrain plane.
     * @return              Unit normal n, W.
     */
    Eigen::Vector3d computeTerrainNormal( const TerrainPlane & terrainPlane );

    /**
     * Compute the first planned touchdown time of one foot after the start of the horizon (eq:mpc-first-touchdown-time).
     *
     * pseudo-code:
     *     t_td = min{ t_k : t_k > t_0,  c_i( m_k ) = 0,  c_i( m_{k+1} ) = 1 }      (mode m_k holds on [ t_{k-1}, t_k ))
     *     none when no event is a touchdown of foot i after t_0
     *
     * @param modeSchedule  The mode schedule ( event times t_k, modes m_k ).
     * @param leg           Foot index i, FL, FR, RL, RR.
     * @param initTime      s, t_0, start of the horizon.
     * @return              s, t_td,i; or none.
     */
    std::optional<double> computeFirstTouchdownTime( const ocs2::ModeSchedule & modeSchedule, size_t leg, double initTime );

    /**
     * Determine whether a planned foothold's normal can be used as a contact normal (eq:mpc-foothold-normal-usable).
     *
     * pseudo-code:
     *     a_i = valid and not unknown and not fallback and e_z^T n_fh > 0
     *
     * @param foothold  The planned foothold, W.
     * @return          a_i.
     */
    bool isFootholdNormalUsable( const Foothold & foothold );

    /**
     * Select the contact normal of one foot at a time t (eq:mpc-contact-normal).
     *
     * pseudo-code:
     *     n_i( t ) = n_fh      if a_i and t_td,i exists and t >= t_td,i
     *              = n_plane   otherwise
     *
     * @param footholdNormal  Unit planned foothold normal n_fh, W.
     * @param isUsable        a_i.
     * @param touchdownTime   s, t_td,i; or none.
     * @param planeNormal     Unit support-plane normal n_plane, W.
     * @param time            s, t.
     * @return                Unit contact normal n_i( t ), W.
     */
    Eigen::Vector3d selectContactNormal( const Eigen::Vector3d &      footholdNormal,
                                         bool                         isUsable,
                                         const std::optional<double> & touchdownTime,
                                         const Eigen::Vector3d &      planeNormal,
                                         double                       time );


    // 2. Desired base trajectory

    /**
     * Compute the time of horizon sample k.
     *
     * pseudo-code:
     *     t[ k ] = t_0 + k*dt
     *
     * @param initialTime  s, t_0, the stamp of the base estimate.
     * @param timeStep     s, dt.
     * @param k            Sample index, in [ 0, N ].
     * @return             s, t[ k ] = t_0 + k*dt.
     */
    double sampleReferenceHorizonTime( double initialTime, double timeStep, int k );

    /**
     * Compute the commanded planar velocity expressed in W.
     *
     * pseudo-code:
     *     R_z( yaw_ref ) = [ cos( yaw_ref )  -sin( yaw_ref ) ]
     *                      [ sin( yaw_ref )   cos( yaw_ref ) ]
     *
     *     v_ref = R_z( yaw_ref ) * v_cmd
     *
     * @param yaw             rad, the desired yaw at this sample.
     * @param planarVelocity  m/s, commanded planar velocity in the heading frame.
     * @return                m/s, v_ref = R_z( yaw_ref ) * v_cmd, W.
     */
    Eigen::Vector2d computeReferenceVelocityFromHeading( double yaw, const Eigen::Vector2d & planarVelocity );

    /**
     * Compute the desired planar position at the next sample (forward Euler).
     *
     * pseudo-code:
     *     p_ref_xy[ k + 1 ] = p_ref_xy[ k ] + dt * v_ref[ k ]
     *
     *     exact alternative for a constant command (the chord of the arc):
     *     p_xy( s ) = p_0,xy + s * sinc( w*s/2 ) * R( yaw_0 + w*s/2 ) * v_H
     *
     * @param position           m, p_ref_xy[ k ], W.
     * @param referenceVelocity  m/s, v_ref[ k ], W.
     * @param timeStep           s, dt.
     * @return                   m, p_ref_xy[ k + 1 ] = p_ref_xy[ k ] + dt * v_ref[ k ], W.
     */
    Eigen::Vector2d advancePlanarReferencePosition( const Eigen::Vector2d & position,
                                               const Eigen::Vector2d & referenceVelocity,
                                               double                  timeStep );

    /**
     * Compute the desired yaw at the next sample (forward Euler).
     *
     * pseudo-code:
     *     yaw_ref[ k + 1 ] = yaw_ref[ k ] + dt * yaw_rate_cmd
     *
     * @param yaw       rad, yaw_ref[ k ].
     * @param yawRate   rad/s, commanded yaw rate.
     * @param timeStep  s, dt.
     * @return          rad, yaw_ref[ k + 1 ] = yaw_ref[ k ] + dt * yaw_rate_cmd.
     */
    double advanceReferenceYaw( double yaw, double yawRate, double timeStep );

    /**
     * Advance the desired planar pose by one step (forward Euler), composing the position and yaw steps.
     *
     * pseudo-code:
     *     v_ref[ k ]        = computeReferenceVelocityFromHeading( yaw_ref[ k ], v_cmd )        (velocity at the start-of-step yaw)
     *     p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
     *     yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )
     *
     * Returns one pose ( x, y, yaw ), not a trajectory; buildBaseReferenceTrajectory keeps its own loop
     * because it also stores v_ref[ k ] in every sample.
     *
     * @param pose             Desired planar pose at sample k, W.
     * @param velocityCommand  Commanded planar velocity (heading frame) and yaw rate.
     * @param timeStep         s, dt.
     * @return                 Desired planar pose at sample k + 1, W.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; buildBaseReferenceTrajectory writes the same steps inline. See CODE_REVIEW.md" )]]
    PlanarReferencePose advancePlanarReferencePose( const PlanarReferencePose & pose,
                                                    const VelocityCommand &     velocityCommand,
                                                    double                      timeStep );

    /**
     * Get the planar velocity command from the spatial one (projection, used only where the planar
     * reference generation needs it).
     *
     * pseudo-code:
     *     v_cmd        = ( v_x, v_y )
     *     yaw_rate_cmd = omega_z
     *
     *     v_z, omega_x and omega_y are dropped here but kept in the spatial command
     *
     * @param spatialVelocityCommand  The full commanded twist.
     * @return                        The planar velocity command.
     */
    VelocityCommand getPlanarVelocityCommand( const SpatialVelocityCommand & spatialVelocityCommand );

    // Proposed, declared only: no definition until the command frame, the SE(3) integration convention
    // and the terrain-versus-command treatment of vertical motion and tilt are decided. Nothing calls it.
    /**
     * Advance the desired full base pose by one step under the spatial velocity command (proposed).
     *
     * pseudo-code (one candidate convention, not decided):
     *     twist in B:   T_WB[ k + 1 ] = T_WB[ k ] * exp( dt * [ v_B; omega_B ]^ )        (right, body-frame increment)
     *     twist in W:   T_WB[ k + 1 ] = exp( dt * [ v_W; omega_W ]^ ) * T_WB[ k ]        (left, world-frame increment)
     *     decoupled:    p[ k + 1 ] = p[ k ] + dt * R_WH( yaw ) * v_H,  R[ k + 1 ] = R[ k ] * exp( dt * omega^ )
     *
     *     open: whether z and roll/pitch follow the command or the terrain ( z_ref = h + z_nom, tilt from the
     *     planned footholds ), and which frame cmd_vel is expressed in
     *
     * @param pose                    Desired base pose at sample k, W.
     * @param spatialVelocityCommand  The full commanded twist.
     * @param timeStep                s, dt.
     * @return                        Desired base pose at sample k + 1, W.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): declared only, with no definition and no caller. See CODE_REVIEW.md" )]]
    SpatialReferencePose advanceSpatialReferencePose( const SpatialReferencePose &   pose,
                                                      const SpatialVelocityCommand & spatialVelocityCommand,
                                                      double                         timeStep );

    /**
     * Compute the terrain-relative desired base height.
     *
     * pseudo-code:
     *     z_ref = h_support + z_nom
     *
     * @param terrainHeight         m, h_support, terrain height under the desired base position (0 on flat ground).
     * @param nominalBaseClearance  m, z_nom.
     * @return                      m, z_ref = h_support + z_nom, W.
     */
    double computeBaseReferenceHeight( double terrainHeight, double nominalBaseClearance );

    /**
     * Build the desired base trajectory over the horizon from the estimate, the command and the terrain plane.
     *
     * With an admitted terrain preview and a nonzero command, knots k > 0 also blend a bounded, rate-limited correction
     * of height, pitch and roll toward the heading-frame plane of the nominal stance footprint on the elevation map, and
     * every knot's pitch and roll are scaled by alpha_theta and alpha_phi (computeWeightedTerrainAttitude). The
     * pseudocode below omits both steps; the definition's pseudocode lists them.
     *
     * pseudo-code:
     *     p_ref_xy[ 0 ] = estimated base XY
     *     yaw_ref[ 0 ]  = estimated base yaw
     *
     *     for k = 0, ..., N:
     *         t[ k ]               = sampleReferenceHorizonTime( t_0, dt, k )
     *         v_ref[ k ]           = computeReferenceVelocityFromHeading( yaw_ref[ k ], v_cmd )
     *         h[ k ]               = computeTerrainHeightAtPosition( plane, p_ref_xy[ k ] )
     *         z_ref[ k ]           = computeBaseReferenceHeight( h[ k ], z_nom )
     *         ( pitch, roll )[ k ] = computeTerrainAlignedPitchRoll( plane, yaw_ref[ k ] )
     *         vz_ref[ k ]          = b * v_ref,x[ k ] + c * v_ref,y[ k ]        (moving along the plane)
     *         sample[ k ] = ( t[ k ], ( p_ref_xy[ k ], z_ref[ k ] ), yaw_ref[ k ], pitch, roll, v_ref[ k ], vz_ref[ k ] )
     *
     *         p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
     *         yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )
     *
     *     the flat-ground baseline is the plane ( 0, 0, 0 ): z_ref = z_nom, pitch = roll = vz_ref = 0
     *
     * @param baseEstimate     Estimated base pose and stamp t_0.
     * @param velocityCommand  Commanded planar velocity and yaw rate.
     * @param terrainPlane     The terrain plane under the support feet.
     * @param parameters       Reference parameters (dt, N, z_nom, alpha_theta, alpha_phi).
     * @param terrainPreview   Optional admitted map, nominal stance half-extents and estimator-map height bias; null map: no correction.
     * @return                 N + 1 samples, k = 0, ..., N.
     */
    std::vector<BaseReferenceSample> buildBaseReferenceTrajectory( const BaseEstimate &        baseEstimate,
                                                                   const VelocityCommand &     velocityCommand,
                                                                   const TerrainPlane &        terrainPlane,
                                                                   const ReferenceParameters & parameters,
                                                                   const TerrainPreview &      terrainPreview = {} );


    // 2b. MPC stand-up (09.01 "MPC stand-up")

    /**
     * Compute the stand-up progress at a knot time.
     *
     * pseudo-code:
     *     u = clamp( ( t - t_a ) / T_up, 0, 1 )
     *
     * @param time            s, t (a knot time).
     * @param activationTime  s, t_a.
     * @param duration        s, T_up > 0.
     * @return                u in [ 0, 1 ].
     */
    double computeStandUpProgress( double time, double activationTime, double duration );

    /**
     * Compute the stand-up blend (cubic smoothstep).
     *
     * pseudo-code:
     *     sigma = 3 u^2 - 2 u^3
     *
     * @param progress  u in [ 0, 1 ].
     * @return          sigma( u ) in [ 0, 1 ].
     */
    double computeStandUpBlend( double progress );

    /**
     * Compute the derivative of the stand-up blend with respect to the progress.
     *
     * pseudo-code:
     *     dsigma = 6 u ( 1 - u )
     *
     * @param progress  u in [ 0, 1 ].
     * @return          sigma'( u ).
     */
    double computeStandUpBlendRate( double progress );

    /**
     * Compute the stand-up clearance, used in place of z_nom.
     *
     * pseudo-code:
     *     z_up = z_a + ( z_nom - z_a ) sigma
     *
     * @param anchorClearance       m, z_a.
     * @param nominalBaseClearance  m, z_nom.
     * @param blend                 sigma( u( t ) ).
     * @return                      m, z_up.
     */
    double computeStandUpClearance( double anchorClearance, double nominalBaseClearance, double blend );

    /**
     * Compute the stand-up vertical velocity, added to the momentum reference's vertical velocity.
     *
     * pseudo-code:
     *     dz_up = ( z_nom - z_a ) dsigma / T_up
     *
     * @param anchorClearance       m, z_a.
     * @param nominalBaseClearance  m, z_nom.
     * @param duration              s, T_up > 0.
     * @param blendRate             sigma'( u( t ) ).
     * @return                      m/s, dz_up.
     */
    double computeStandUpVerticalVelocity( double anchorClearance, double nominalBaseClearance, double duration, double blendRate );

    /**
     * Compute the stand-up joint reference, used in place of q_stand.
     *
     * pseudo-code:
     *     q_ref = q_a + ( q_stand - q_a ) sigma
     *
     * @param anchorJointPositions    rad, q_a.
     * @param standingJointPositions  rad, q_stand.
     * @param blend                   sigma( u( t ) ).
     * @return                        rad, q_ref, order FL, FR, RL, RR.
     */
    Eigen::Matrix<double, 12, 1> computeStandUpJointReference( const Eigen::Matrix<double, 12, 1> & anchorJointPositions,
                                                               const Eigen::Matrix<double, 12, 1> & standingJointPositions,
                                                               double                               blend );

    /**
     * Hold all four feet in stance until the stand-up ends.
     *
     * pseudo-code:
     *     t_end = t_a + T_up
     *     mode( t ) = 15 for t < t_end;  the planned mode schedule from t_end on
     *
     * @param modeSchedule  The planned mode schedule.
     * @param endTime       s, t_end = t_a + T_up.
     * @return              The mode schedule with mode 15 before t_end.
     */
    ocs2::ModeSchedule holdStanceModeUntil( const ocs2::ModeSchedule & modeSchedule, double endTime );

    /**
     * Apply the stand-up to the state references of every knot.
     *
     * pseudo-code:
     *     for each knot k with t_k < t_a + T_up:
     *         u      = computeStandUpProgress( t_k, t_a, T_up )
     *         sigma  = computeStandUpBlend( u ),  dsigma = computeStandUpBlendRate( u )
     *         h_k    = z_ref[ k ] - z_nom                                  ( the terrain height of the knot )
     *         z_ref[ k ]   = h_k + computeStandUpClearance( z_a, z_nom, sigma )
     *         vz_ref[ k ] += computeStandUpVerticalVelocity( z_a, z_nom, T_up, dsigma )
     *         q_ref[ k ]   = computeStandUpJointReference( q_a, q_stand, sigma )
     *     input references unchanged ( joint-velocity reference 0, the conservative choice )
     *
     * @param targetTrajectories  The target trajectories of buildMpcReferences.
     * @param standUp             t_a, T_up, z_a, q_a.
     * @param parameters          Reference parameters ( z_nom, q_stand ).
     * @return                    The target trajectories with the stand-up applied.
     */
    ocs2::TargetTrajectories applyStandUpToTargetTrajectories( const ocs2::TargetTrajectories & targetTrajectories,
                                                               const StandUpReference &         standUp,
                                                               const ReferenceParameters &      parameters );


    // 3. State reference (24 values per sample)

    /**
     * Get the state reference as one stacked vector.
     *
     * pseudo-code:
     *     x_ref = [ h_ref/m (6), base position (3), yaw/pitch/roll (3), joint angles (12) ]
     *
     * @param normalizedMomentum  h_ref/m, shape (6,), linear then angular.
     * @param basePosition        m, shape (3,), W.
     * @param baseOrientation     rad, shape (3,), ZYX Euler angles (yaw, pitch, roll).
     * @param jointPositions      rad, shape (12,), order FL, FR, RL, RR.
     * @return                    x_ref = [ h_ref/m, base position, yaw/pitch/roll, joint angles ], shape (24,).
     */
    Eigen::VectorXd packStateReference( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                       const Eigen::Vector3d &              basePosition,
                                       const Eigen::Vector3d &              baseOrientation,
                                       const Eigen::Matrix<double, 12, 1> & jointPositions );

    /**
     * Compute the reference normalized centroidal momentum of one sample.
     *
     * pseudo-code:
     *     h_ref/m = [ v_ref_x, v_ref_y, vz_ref, 0, 0, 0 ]        (linear: the base velocity; angular: zero)
     *
     * @param planarVelocity    m/s, v_ref, W.
     * @param verticalVelocity  m/s, vz_ref, W (0 on flat ground).
     * @return                  h_ref/m, shape (6,), linear then angular.
     */
    Eigen::Matrix<double, 6, 1> computeReferenceNormalizedMomentum( const Eigen::Vector2d & planarVelocity,
                                                                    double                  verticalVelocity );

    /**
     * Compute the reference base orientation of one sample.
     *
     * pseudo-code:
     *     orientation = [ yaw_ref, pitch_ref, roll_ref ]        (ZYX; pitch and roll from the terrain plane, 0 on flat ground)
     *
     * @param yaw    rad, yaw_ref.
     * @param pitch  rad, pitch_ref.
     * @param roll   rad, roll_ref.
     * @return       rad, ( yaw, pitch, roll ).
     */
    Eigen::Vector3d computeReferenceBaseOrientation( double yaw, double pitch, double roll );

    /**
     * Get the reference joint posture.
     *
     * pseudo-code:
     *     q_j_ref = nominal standing joint angles (12 values, reference.info defaultJointState)
     *
     * @param parameters  Reference parameters (standing joint angles).
     * @return            rad, q_j_ref, order FL, FR, RL, RR.
     */
    Eigen::Matrix<double, 12, 1> getReferenceJointPositions( const ReferenceParameters & parameters );

    /**
     * Build the state reference of one horizon sample.
     *
     * pseudo-code:
     *     h_ref/m     = computeReferenceNormalizedMomentum( v_ref, vz_ref )
     *     orientation = computeReferenceBaseOrientation( yaw_ref, pitch_ref, roll_ref )
     *     q_j_ref     = getReferenceJointPositions( parameters )
     *
     *     x_ref = packStateReference( h_ref/m, base position, orientation, q_j_ref )
     *
     * @param baseReferenceSample  Desired base position, yaw and planar velocity at this sample.
     * @param parameters           Reference parameters (standing joint angles).
     * @return                     x_ref, shape (24,).
     */
    Eigen::VectorXd buildStateReferenceForSample( const BaseReferenceSample & baseReferenceSample,
                                         const ReferenceParameters & parameters );


    // 4. Input reference (24 values per sample)

    /**
     * Compute the number of planned stance feet.
     *
     * pseudo-code:
     *     N_st = sum_i( c_i ) = c_FL + c_FR + c_RL + c_RR
     *
     * @param contactFlags  Planned contact flags, order FL, FR, RL, RR.
     * @return              N_st = sum_i( c_i ), in [ 0, 4 ].
     */
    int computeStanceFootCount( const ContactFlags & contactFlags );

    /**
     * Compute the gravity-compensating force reference of one foot (equal weight sharing).
     *
     * pseudo-code:
     *     f_ref,i = -m*g_W/N_st,   c_i = 1 and N_st > 0
     *     f_ref,i = 0,                c_i = 0 (swing) or N_st = 0
     *
     * @param isStance         Whether this foot is planned in stance (c_i).
     * @param stanceFootCount  N_st.
     * @param robotMass        kg, m.
     * @param gravity          m/s^2, W.
     * @return                 N, W: -m*g/N_st in stance with N_st > 0, otherwise zero.
     */
    Eigen::Vector3d computeFootForceReference( bool                    isStance,
                                               int                     stanceFootCount,
                                               double                  robotMass,
                                               const Eigen::Vector3d & gravity );

    /**
     * Get the input reference as one stacked vector.
     *
     * pseudo-code:
     *     u_ref = [ f_FL (3), f_FR (3), f_RL (3), f_RR (3), joint velocities (12) ]
     *
     * @param footForces       N, four 3D foot force references, order FL, FR, RL, RR, W.
     * @param jointVelocities  rad/s, shape (12,).
     * @return                 u_ref = [ four 3D foot force references, joint velocities ], shape (24,).
     */
    Eigen::VectorXd getInputReference( const std::array<Eigen::Vector3d, 4> & footForces,
                                       const Eigen::Matrix<double, 12, 1> &   jointVelocities );

    /**
     * Build the input reference of one horizon sample.
     *
     * pseudo-code:
     *     N_st = computeStanceFootCount( c )
     *
     *     for each foot i:
     *         f_ref,i = computeFootForceReference( c_i, N_st, m, g_W )
     *
     *     qdot_j_ref = 0 (12 values)
     *
     *     u_ref = getInputReference( f_ref, qdot_j_ref )
     *
     * @param contactFlags  Planned contact flags at this sample, order FL, FR, RL, RR.
     * @param parameters    Reference parameters (m, g).
     * @return              u_ref, shape (24,).
     */
    Eigen::VectorXd buildInputReference( const ContactFlags &        contactFlags,
                                         const ReferenceParameters & parameters );


    // 5. OCS2 handoff

    /**
     * Build the OCS2 target trajectories over the horizon.
     *
     * pseudo-code:
     *     for each sample k:
     *         c[ k ]          = computeContactFlagsFromMode( modeSchedule.modeAtTime( t[ k ] ) )
     *         times[ k ]      = t[ k ]
     *         state_refs[ k ] = buildStateReferenceForSample( sample[ k ], parameters )
     *         input_refs[ k ] = buildInputReference( c[ k ], parameters )
     *
     *     targetTrajectories = ocs2::TargetTrajectories( times, state_refs, input_refs )
     *
     * @param baseTrajectory  Desired base trajectory, N + 1 samples.
     * @param modeSchedule    Planned mode schedule, sampled for the contact flags at each sample.
     * @param parameters      Reference parameters.
     * @return                ocs2::TargetTrajectories( times, state_refs, input_refs ).
     */
    ocs2::TargetTrajectories buildOcs2TargetTrajectories( const std::vector<BaseReferenceSample> & baseTrajectory,
                                                      const ocs2::ModeSchedule &               modeSchedule,
                                                      const ReferenceParameters &              parameters );

    /**
     * Build every MPC reference for one solve: mode schedule, target trajectories and footholds.
     *
     * pseudo-code:
     *     MPC reference generation only: the measured contact mode belongs in the observation.
     *
     *     modeSchedule comes from buildOcs2ModeSchedule (option A) or buildModeScheduleFromOcs2GaitTemplate (option B)
     *     plane comes from computeTerrainPlaneFromFootPositions (terrain source T1 or T2), or ( 0, 0, 0 ) for flat ground
     *     planarCommand      = getPlanarVelocityCommand( velocityCommand )
     *     baseTrajectory     = buildBaseReferenceTrajectory( baseEstimate, planarCommand, plane, parameters, terrainPreview )
     *     targetTrajectories = buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters )
     *
     *     references = ( targetTrajectories, modeSchedule, footholds )
     *
     * @param baseEstimate            Estimated base pose and stamp t_0.
     * @param velocityCommand         Full twist in received component order. The active base reference uses its planar projection.
     * @param modeSchedule            Planned mode schedule over the horizon, from either contact schedule option.
     * @param footholds               Planned footholds and surface normals in W, from the foothold planner.
     * @param terrainPlane            The terrain plane under the support feet.
     * @param parameters              Reference parameters.
     * @param terrainPreview          Optional terrain preview for the base reference.
     * @return                        The cost and constraint references of the optimal control problem.
     */
    MpcReferences buildMpcReferences( const BaseEstimate &           baseEstimate,
                                      const SpatialVelocityCommand & velocityCommand,
                                      const ocs2::ModeSchedule &     modeSchedule,
                                      const std::vector<Foothold> &  footholds,
                                      const TerrainPlane &           terrainPlane,
                                      const ReferenceParameters &    parameters,
                                      const TerrainPreview &         terrainPreview = {} );

    /**
     * Set the references of the OCS2 reference manager, which buffers them until the next solve.
     *
     * pseudo-code:
     *     referenceManager.setTargetTrajectories( targetTrajectories )   (cost references)
     *     referenceManager.setModeSchedule( modeSchedule )               (planned modes, passed separately)
     *
     *     swing trajectories and planned footholds are provided separately, to the constraints
     *     the planned normals are used for the friction constraints, not for nominal weight sharing
     *
     * @param referenceManager  The OCS2 reference manager read by the optimal control problem.
     * @param mpcReferences     The references built for this solve.
     */
    void setOcs2References( ocs2::ReferenceManagerInterface & referenceManager,
                                        const MpcReferences &             mpcReferences );

    /**
     * Build the lift-off and touch-down heights of every foot for every phase of the mode schedule.
     *
     * pseudo-code:
     *     for each foot i ( FL, FR, RL, RR ):
     *         h = p_sup,i,z - r_foot                                (terrain surface under the foot's last stance position)
     *         first = true unless footholds are given and foothold_i is valid
     *
     *         for each phase k of modeSchedule:
     *             stance:  liftOff[ i ][ k ] = touchDown[ i ][ k ] = h
     *             swing:   the swing runs over phases k .. m - 1, ending at the touchdown time t_td = eventTimes[ m - 1 ]
     *                      h_td = foothold_i.position.z - r_foot    for the first swing with t_td > t_0, if first is false
     *                      h_td = h                                 otherwise (later swings hold the height: one foothold per foot)
     *                      liftOff[ i ][ k..m-1 ] = h,  touchDown[ i ][ k..m-1 ] = h_td,  then h = h_td
     *
     *     consumer: swingTrajectoryPlanner.update( modeSchedule, liftOff, touchDown ) in TerrainAwareReferenceManager,
     *     in place of OCS2's update( modeSchedule, 0 )
     *
     * Heights are terrain-surface heights: the foothold planner and FK give the foot frame (the centre of the 0.02 m
     * foot sphere), and OCS2's flat-ground call uses 0 for the ground under the foot. The swing apex is OCS2's
     * min( h, h_td ) + swingHeight, so a step up higher than swingHeight still clips (review).
     *
     * @param modeSchedule      Planned mode schedule (with its history before t_0, as OCS2's reference manager reads it).
     * @param supportPositions  m, p_sup,i, foot-frame positions at each foot's last stance, W.
     * @param footholds         Planned footholds, order FL, FR, RL, RR, W, foot-frame heights; empty for terrain source T1.
     * @param initTime          s, t_0, start of the horizon.
     * @param footRadius        m, r_foot.
     * @return                  { liftOffHeights, touchDownHeights }, each [ foot ][ phase ], m, W.
     */
    SwingHeightSequences buildSwingHeightSequences( const ocs2::ModeSchedule &             modeSchedule,
                                                    const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                    const std::vector<Foothold> &          footholds,
                                                    double                                 initTime,
                                                    double                                 footRadius );


    /**
     * Select the apex of one swing for our swing curve (contract:mpc-swing-apex-selection).
     *
     * pseudo-code:
     *     h = h_ap      if the swing's touchdown height comes from its foothold and h_ap > 0
     *     h = h_sw      otherwise
     *
     * @param isFootholdSwing      Whether this swing's touchdown height comes from the foothold (contract:mpc-swing-heights).
     * @param footholdApexHeight   m, h_ap of that foothold (Foothold::swingApexHeight).
     * @param nominalSwingHeight   m, h_sw (the task file's swingHeight).
     * @return                     m, h.
     */
    double selectSwingSegmentApexHeight( bool isFootholdSwing, double footholdApexHeight, double nominalSwingHeight );


    /**
     * Get the lift-off time of the swing of one foot that occupies phases k .. m - 1 of a mode schedule
     * (contract:mpc-swing-apex-selection).
     *
     * pseudo-code:
     *     t_lo = eventTimes[ k - 1 ]                                  if k >= 1
     *     t_lo = t_td - T_next                                        if k = 0, T_next = the duration of the foot's next
     *                                                                 complete swing in the schedule (periodic gait)
     *     t_lo = t_0                                                  if k = 0 and there is none
     *
     * @param modeSchedule   The solve's mode schedule.
     * @param leg            Foot index i.
     * @param firstPhase     k, the swing's first phase.
     * @param touchdownTime  s, t_td (start of phase m).
     * @param initTime       s, t_0.
     * @return               s, t_lo.
     */
    double computeSwingLiftOffTime( const ocs2::ModeSchedule & modeSchedule, size_t leg, size_t firstPhase, double touchdownTime, double initTime );


    /**
     * Build every swing of every foot for our swing curve from the swing heights (eq:mpc-swing-height-reference-ours,
     * contract:mpc-swing-apex-selection).
     *
     * pseudo-code:
     * for each foot i and each swing over phases k .. m - 1 of modeSchedule with t_td = eventTimes[ m - 1 ]:
     *     isFootholdSwing = the first swing with t_td > t_0 whose touchdown time matches foothold i, if foothold i is valid
     *                       (the same rule as buildSwingHeightSequences)
     *     segment = { computeSwingLiftOffTime( modeSchedule, i, k, t_td, t_0 ), t_td,
     *                 liftOff[ i ][ k ], touchDown[ i ][ k ],
     *                 selectSwingSegmentApexHeight( isFootholdSwing, foothold_i.swingApexHeight, h_sw ) }
     *
     * @param modeSchedule        The solve's mode schedule.
     * @param swingHeights        buildSwingHeightSequences( ... ) of the same schedule.
     * @param footholds           Planned footholds, W.
     * @param initTime            s, t_0.
     * @param nominalSwingHeight  m, h_sw.
     * @return                    Swings per foot, ascending in time.
     */
    std::array<std::vector<SwingSegment>, 4> buildSwingSegments( const ocs2::ModeSchedule &   modeSchedule,
                                                                 const SwingHeightSequences & swingHeights,
                                                                 const std::vector<Foothold> & footholds,
                                                                 double                       initTime,
                                                                 double                       nominalSwingHeight );


    /**
     * Compute the vertical swing reference and its rate at time t on one swing (eq:mpc-swing-height-reference-ours,
     * eq:mpc-swing-height-rate-reference-ours), with locomotion_reference's swing curve.
     *
     * pseudo-code:
     *     T = t_td - t_lo,  t_s = clamp( t - t_lo, 0, T )
     *     r = SwingTrajectory::computeFootReference( ( 0, 0, z_lo ), ( 0, 0, z_td ), t_s, T, h )
     *     return ( r.position.z, r.velocity.z )
     *
     * @param segment  The swing.
     * @param time     s, t.
     * @return         ( m, z_ref ), ( m/s, z_ref rate ).
     */
    std::pair<double, double> computeSwingSegmentHeightReference( const SwingSegment & segment, double time );


    /**
     * Extends OCS2's switched-model reference manager with terrain-aware swing heights, planned mode schedules and the
     * terrain references read by the building-block constraints during a solve.
     *
     * The node thread writes the terrain references, swing settings and SDF under terrainReferencesMutex; the solver
     * thread reads them through the const getters and refreshes the mode schedule, swing planner, swing segments and
     * touchdown times in modifyReferences before each solve. Until the first setTerrainReferences the plane is flat and
     * the swing planner uses OCS2's flat-ground heights. The vertical swing reference is OCS2's swing planner spline, or
     * our swing curve when SwingTrajectorySource::LocomotionReference is selected; locomotion_reference's swing leg
     * controller still produces the joint positions for the WBC.
     *
     * @see ../../pseudocode/ReferenceManager.md
     */
    class TerrainAwareReferenceManager : public ocs2::legged_robot::SwitchedModelReferenceManager{
        public:

            /// Inherit SwitchedModelReferenceManager's constructors.
            using ocs2::legged_robot::SwitchedModelReferenceManager::SwitchedModelReferenceManager;

            /**
             * Set the terrain references read at the next solve.
             *
             * pseudo-code:
             *     store ( p_sup, footholds, plane, r_foot ) under the lock; until the first call the swing planner stays
             *     flat and the terrain normal is z
             *
             * @param supportPositions  m, p_sup,i, W.
             * @param footholds         Planned footholds, W; empty for terrain source T1.
             * @param terrainPlane      The terrain plane under the support feet.
             * @param footRadius        m, r_foot.
             */
            void setTerrainReferences( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                       const std::vector<Foothold> &          footholds,
                                       const TerrainPlane &                   terrainPlane,
                                       double                                 footRadius );

            /**
             * Choose how the swing planner gets its heights (set once, before the first solve).
             *
             * pseudo-code:
             *     swingHeightSource = source
             *
             * @param source  Ocs2FlatGround or TerrainAware.
             */
            void setSwingHeightSource( SwingHeightSource source );

            /**
             * Choose the curve of the vertical swing reference and the nominal apex (set once, before the first solve).
             *
             * pseudo-code:
             *     swingTrajectorySource = source,  nominalSwingHeight = h_sw
             *
             * @param source              Ocs2 or LocomotionReference.
             * @param nominalSwingHeight  m, h_sw (the task file's swingHeight).
             */
            void setSwingTrajectorySource( SwingTrajectorySource source, double nominalSwingHeight );

            /**
             * Get the vertical swing reference of one foot at time t (read by the building-block normal-velocity constraint).
             *
             * pseudo-code:
             *     z = computeSwingSegmentHeightReference( segment, t ).first    if the source is LocomotionReference and a
             *                                                                   swing segment of the foot contains t
             *     z = swingPlanner.getZpositionConstraint( leg, t )             otherwise
             *
             * @param leg   Foot index i.
             * @param time  s, t.
             * @return      m, z_ref.
             */
            double getSwingHeightReference( size_t leg, double time );

            /**
             * Get the rate of the vertical swing reference of one foot at time t (as getSwingHeightReference, .second and
             * getZvelocityConstraint).
             *
             * @param leg   Foot index i.
             * @param time  s, t.
             * @return      m/s, z_ref rate.
             */
            double getSwingHeightRateReference( size_t leg, double time );

            /**
             * Get the terrain normal used by the building-block friction cone (thread-safe; read during the solve).
             *
             * pseudo-code:
             *     n = computeTerrainNormal( plane ),   ( 0, 0, 1 ) before the first setTerrainReferences
             *
             * @return  Unit normal n, W.
             */
            Eigen::Vector3d getTerrainNormal() const;

            /**
             * Get the contact normal of one foot at a time t, read by the building-block friction cone during the
             * solve (thread-safe; eq:mpc-contact-normal).
             *
             * pseudo-code:
             *     n_plane = getTerrainNormal()                                      ( 0, 0, 1 ) before the first setTerrainReferences
             *     n_plane                                                           if footholds[ leg ] does not exist
             *     a_i     = isFootholdNormalUsable( footholds[ leg ] )
             *     return selectContactNormal( footholds[ leg ].normal, a_i, touchdownTimes[ leg ], n_plane, t )
             *
             * @param leg   Foot index i, FL, FR, RL, RR.
             * @param time  s, t.
             * @return      Unit contact normal n_i( t ), W.
             */
            Eigen::Vector3d getContactNormal( size_t leg, double time ) const;

            /**
             * Get the terrain plane under the support feet (thread-safe; read during the solve by the terrain
             * clearance constraint).
             *
             * pseudo-code:
             *     return plane,   ( 0, 0, 0 ) before the first setTerrainReferences
             *
             * @return  The terrain plane, W.
             */
            TerrainPlane getTerrainPlane() const;

            /**
             * Get the XY touchdown target of one leg at an exact event time (thread-safe; read during the solve by
             * the pre-jump touchdown cost).
             *
             * pseudo-code:
             *     none unless footholds[ leg ] is valid and its touchdownTime = t
             *     k = index of t in the mode schedule's event times;  none if t is not an event time
             *     none unless leg is swing in mode k and stance in mode k + 1        (a touchdown event)
             *     return footholds[ leg ].position.xy
             *
             * @param leg   Leg index, FL, FR, RL, RR.
             * @param time  s, the event time (compared exactly).
             * @return      p_xy target, odom, m; or none (the cost is inactive).
             */
            std::optional<Eigen::Vector2d> getTouchdownTarget( size_t leg, double time ) const;

            /**
             * Get the convex support region of one leg at an exact touchdown event time (thread-safe; read during
             * the solve by the pre-jump foot-placement constraint, foothold_mode convex_region).
             *
             * pseudo-code:
             *     none unless getTouchdownTarget( leg, t ) is not none        (same event and validity checks)
             *     return footholds[ leg ].region                              (none when the planner sent no region)
             *
             * @param leg   Leg index, FL, FR, RL, RR.
             * @param time  s, the event time (compared exactly).
             * @return      The region of eq:perceptive-region-constraint-value; or none (the constraint is inactive).
             */
            std::optional<FootholdRegion> getTouchdownRegion( size_t leg, double time ) const;

            /**
             * Store the signed distance field used by the swing collision constraint (thread-safe).
             *
             * pseudo-code:
             *     signedDistanceField = field        (replaces the previous field; read by the next solve)
             *
             * @param field  The SDF, W.
             */
            void setSignedDistanceField( std::shared_ptr<const SignedDistanceField> field );

            /**
             * Get the signed distance field (thread-safe; read during the solve).
             *
             * pseudo-code:
             *     return signedDistanceField,   null before the first setSignedDistanceField
             *
             * @return  The SDF, or null (the collision constraint is inactive: unknown is not clear).
             */
            std::shared_ptr<const SignedDistanceField> getSignedDistanceField() const;

            /**
             * Buffer the planned mode schedule for the next solve, and mark that a planned schedule exists.
             *
             * pseudo-code:
             *     hasPlannedModeSchedule = true
             *     ReferenceManager::setModeSchedule( modeSchedule )        (swapped in by preSolverRun)
             *
             * @param modeSchedule  Planned contact modes and switch times (from setOcs2References).
             */
            void setModeSchedule( const ocs2::ModeSchedule & modeSchedule ) override;

            /**
             * Buffer the planned mode schedule for the next solve, as setModeSchedule( const ModeSchedule & ), moving the schedule into the buffer.
             *
             * @param modeSchedule  Planned contact modes and switch times, moved from.
             */
            void setModeSchedule( ocs2::ModeSchedule && modeSchedule ) override;

        private:

            /**
             * Read the mode schedule and update the swing planner, before each solve (called by OCS2).
             *
             * pseudo-code:
             *     if no planned schedule was ever set:
             *         modeSchedule = gaitSchedule.getModeSchedule( t_0 - T, t_f + T )    (as OCS2's SwitchedModelReferenceManager)
             *     else: keep modeSchedule, the planned schedule preSolverRun just swapped in from the buffer; if it ends
             *           in a swing, append stance at max( t_f + T, last event + T ) (OCS2's swing planner needs a touchdown)
             *
             *     Design change (2026-12-06): the design always replaced the schedule with the gait schedule. That
             *     discarded the planned schedule of setOcs2References on every solve, so the solver (and the policy
             *     the WBC follows) only ever saw reference.info's STANCE template (TestMpcSolve.PlannedTrotReachesThePolicy).
             *
             *     TerrainAware:    swingPlanner.update( modeSchedule, buildSwingHeightSequences( modeSchedule, p_sup, footholds, t_0, r_foot ) )
             *     Ocs2FlatGround:  swingPlanner.update( modeSchedule, 0 )        (also before the first setTerrainReferences)
             *
             *     touchdownTimes[ i ] = computeFirstTouchdownTime( modeSchedule, i, t_0 )   for each foot (read by getContactNormal)
             */
            void modifyReferences( ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t & initState,
                                   ocs2::TargetTrajectories & targetTrajectories, ocs2::ModeSchedule & modeSchedule ) override;

            /// Guards the terrain references and swing settings shared by the node thread and the solver.
            mutable std::mutex             terrainReferencesMutex;

            /// p_sup,i, position of each foot at its last planned stance, m, W.
            std::array<Eigen::Vector3d, 4> supportPositions;

            /// Planned footholds of the current solve, order FL, FR, RL, RR.
            std::vector<Foothold>          footholds;

            /// Terrain plane under the robot; flat ground until setTerrainReferences.
            TerrainPlane                   terrainPlane          = { 0.0, 0.0, 0.0 };

            /// Foot sphere radius r_foot, m; foot-frame heights minus this are terrain heights.
            double                         footRadius            = 0.0;

            /// setTerrainReferences has been called at least once.
            bool                           hasTerrainReferences  = false;

            /// Signed distance field of the swing collision constraint; null until setSignedDistanceField.
            std::shared_ptr<const SignedDistanceField> signedDistanceField;

            /// Source of the lift-off and touch-down heights of OCS2's swing planner.
            SwingHeightSource              swingHeightSource     = SwingHeightSource::TerrainAware;

            /// Curve that gives the vertical swing reference.
            SwingTrajectorySource          swingTrajectorySource = SwingTrajectorySource::Ocs2;

            /// Swing height h_sw, m.
            double                         nominalSwingHeight    = 0.0;

            /// Our swing curve's swings of the current solve, written and read in the solver thread; empty unless LocomotionReference.
            std::array<std::vector<SwingSegment>, 4> swingSegments;

            /// A planned mode schedule has been set; written by the node thread, read by the solver.
            std::atomic<bool>              hasPlannedModeSchedule{ false };

            /// Touchdown time t_td,i of each foot in the current solve (modifyReferences), s; none: no touchdown.
            std::array<std::optional<double>, 4> touchdownTimes;
    };


}  // namespace terrain_aware_legged_mpc
