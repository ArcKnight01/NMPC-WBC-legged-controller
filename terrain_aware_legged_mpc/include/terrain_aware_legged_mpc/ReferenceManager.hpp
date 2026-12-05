/**
 * @file ReferenceManager.hpp
 * @brief Declarations of the MPC reference generation: planned mode schedule, desired base
 *        trajectory, state and input references, and their handoff to the OCS2 reference manager.
 */

#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_legged_robot/gait/ModeSequenceTemplate.h>
#include <ocs2_oc/synchronized_module/ReferenceManagerInterface.h>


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
// TODO Get each planned foothold and its surface normal in odom.

// 2. Desired base trajectory
// TODO Start from the estimated base XY, yaw, and timestamp t_0.
// TODO Sample the horizon: t[k] = t_0 + k*dt, k = 0, ..., N.
// TODO At each sample, rotate commanded XY velocity into odom: v_ref = R_z(yaw_ref)*v_cmd.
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
// TODO Set each stance foot's force reference to -m*g_odom/N_st when N_st > 0.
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
     * Planned contact schedule from the gait scheduler, in the layout of ocs2::ModeSchedule:
     * phase i lies between switchTimes[ i - 1 ] and switchTimes[ i ], so there is one more phase
     * than there are switch times.
     */
    struct PlannedContactSchedule{
        std::vector<double>       switchTimes;          // s, increasing
        std::vector<ContactFlags> phaseContactFlags;    // one per phase, size switchTimes.size() + 1
    };


    /** One planned foothold from the foothold planner, expressed in odom. */
    struct Foothold{
        Eigen::Vector3d position;    // m, odom
        Eigen::Vector3d normal;      // unit surface normal, odom
    };


    /** The estimated base pose at the start of the horizon, expressed in odom. */
    struct BaseEstimate{
        double          time;           // s, t_0
        Eigen::Vector3d position;       // m, odom
        Eigen::Vector3d orientation;    // rad, ZYX Euler angles (yaw, pitch, roll)
    };


    /** The commanded base velocity, from cmd_vel. */
    struct VelocityCommand{
        Eigen::Vector2d planarVelocity;    // m/s, heading frame (x forward, y left)
        double          yawRate;           // rad/s
    };


    /** One sample of the desired base trajectory over the horizon, expressed in odom. */
    struct BaseReferenceSample{
        double          time;               // s, t[ k ]
        Eigen::Vector3d position;           // m, odom
        double          yaw;                // rad
        Eigen::Vector2d planarVelocity;     // m/s, odom
    };


    /** Fixed parameters of the reference generation. */
    struct ReferenceParameters{
        double                       timeStep;                  // s, dt
        int                          numberOfSteps;             // N, so the horizon has N + 1 samples
        double                       nominalBaseHeight;         // m, z_nom
        double                       robotMass;                 // kg, m
        Eigen::Vector3d              gravity;                   // m/s^2, odom, ( 0, 0, -9.81 )
        Eigen::Matrix<double, 12, 1> standingJointPositions;    // rad, order FL, FR, RL, RR
    };


    /** Everything the OCS2 optimal control problem reads as a reference for one solve. */
    struct MpcReferences{
        ocs2::TargetTrajectories targetTrajectories;    // cost references x_ref( t ), u_ref( t )
        ocs2::ModeSchedule       modeSchedule;          // planned contact modes and switch times
        std::vector<Foothold>    footholds;             // constraint references, order FL, FR, RL, RR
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
    std::size_t computeContactMode( const ContactFlags & contactFlags );

    /**
     * Compute the planned contact flags of one OCS2 contact mode (the inverse of computeContactMode).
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
    ContactFlags computeContactFlags( std::size_t mode );

    /**
     * Build the OCS2 mode schedule from the planned contact schedule (contact schedule option A: GaitSchedule).
     *
     * pseudo-code:
     *     for each phase i:
     *         modes[ i ] = computeContactMode( phaseContactFlags[ i ] )
     *
     *     the schedule covers one gait period ( 0.6 s ), less than the horizon: past its end, repeat its last
     *     period ( the trot is periodic ) until t_f, or raise the gait scheduler's window to the horizon
     *
     *     modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
     *
     * @param plannedContactSchedule  Switch times and contact flags per phase, from the gait scheduler.
     * @return                        ocs2::ModeSchedule( switchTimes, modes ).
     */
    ocs2::ModeSchedule buildModeSchedule( const PlannedContactSchedule & plannedContactSchedule );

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
    ocs2::ModeSchedule buildModeScheduleFromTemplate( const ocs2::legged_robot::ModeSequenceTemplate & modeSequenceTemplate,
                                                      double                                         initTime,
                                                      double                                         finalTime );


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
    double computeSampleTime( double initialTime, double timeStep, int k );

    /**
     * Compute the commanded planar velocity expressed in odom.
     *
     * pseudo-code:
     *     R_z( yaw_ref ) = [ cos( yaw_ref )  -sin( yaw_ref ) ]
     *                      [ sin( yaw_ref )   cos( yaw_ref ) ]
     *
     *     v_ref = R_z( yaw_ref ) * v_cmd
     *
     * @param yaw             rad, the desired yaw at this sample.
     * @param planarVelocity  m/s, commanded planar velocity in the heading frame.
     * @return                m/s, v_ref = R_z( yaw_ref ) * v_cmd, odom.
     */
    Eigen::Vector2d computeReferenceVelocity( double yaw, const Eigen::Vector2d & planarVelocity );

    /**
     * Compute the desired planar position at the next sample (forward Euler).
     *
     * pseudo-code:
     *     p_ref_xy[ k + 1 ] = p_ref_xy[ k ] + dt * v_ref[ k ]
     *
     *     exact alternative for a constant command (the chord of the arc):
     *     p_xy( s ) = p_0,xy + s * sinc( w*s/2 ) * R( yaw_0 + w*s/2 ) * v_H
     *
     * @param position           m, p_ref_xy[ k ], odom.
     * @param referenceVelocity  m/s, v_ref[ k ], odom.
     * @param timeStep           s, dt.
     * @return                   m, p_ref_xy[ k + 1 ] = p_ref_xy[ k ] + dt * v_ref[ k ], odom.
     */
    Eigen::Vector2d computeNextPlanarPosition( const Eigen::Vector2d & position,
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
    double computeNextYaw( double yaw, double yawRate, double timeStep );

    /**
     * Compute the terrain-relative desired base height.
     *
     * pseudo-code:
     *     z_ref = h_support + z_nom
     *
     * @param supportHeight      m, h_support, terrain height under the support feet (0 on flat ground).
     * @param nominalBaseHeight  m, z_nom.
     * @return                   m, z_ref = h_support + z_nom, odom.
     */
    double computeBaseHeight( double supportHeight, double nominalBaseHeight );

    /**
     * Build the desired base trajectory over the horizon from the estimate and the command.
     *
     * pseudo-code:
     *     p_ref_xy[ 0 ] = estimated base XY
     *     yaw_ref[ 0 ]  = estimated base yaw
     *     z_ref         = computeBaseHeight( h_support, z_nom )
     *
     *     for k = 0, ..., N:
     *         t[ k ]     = computeSampleTime( t_0, dt, k )
     *         v_ref[ k ] = computeReferenceVelocity( yaw_ref[ k ], v_cmd )
     *         sample[ k ] = ( t[ k ], ( p_ref_xy[ k ], z_ref ), yaw_ref[ k ], v_ref[ k ] )
     *
     *         p_ref_xy[ k + 1 ] = computeNextPlanarPosition( p_ref_xy[ k ], v_ref[ k ], dt )
     *         yaw_ref[ k + 1 ]  = computeNextYaw( yaw_ref[ k ], yaw_rate_cmd, dt )
     *
     * @param baseEstimate     Estimated base pose and stamp t_0.
     * @param velocityCommand  Commanded planar velocity and yaw rate.
     * @param supportHeight    m, h_support (0 for the flat-ground baseline).
     * @param parameters       Reference parameters (dt, N, z_nom).
     * @return                 N + 1 samples, k = 0, ..., N.
     */
    std::vector<BaseReferenceSample> buildBaseTrajectory( const BaseEstimate &        baseEstimate,
                                                          const VelocityCommand &     velocityCommand,
                                                          double                      supportHeight,
                                                          const ReferenceParameters & parameters );


    // 3. State reference (24 values per sample)

    /**
     * Get the state reference as one stacked vector.
     *
     * pseudo-code:
     *     x_ref = [ h_ref/m (6), base position (3), yaw/pitch/roll (3), joint angles (12) ]
     *
     * @param normalizedMomentum  h_ref/m, shape (6,), linear then angular.
     * @param basePosition        m, shape (3,), odom.
     * @param baseOrientation     rad, shape (3,), ZYX Euler angles (yaw, pitch, roll).
     * @param jointPositions      rad, shape (12,), order FL, FR, RL, RR.
     * @return                    x_ref = [ h_ref/m, base position, yaw/pitch/roll, joint angles ], shape (24,).
     */
    Eigen::VectorXd getStateReference( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                       const Eigen::Vector3d &              basePosition,
                                       const Eigen::Vector3d &              baseOrientation,
                                       const Eigen::Matrix<double, 12, 1> & jointPositions );

    /**
     * Build the state reference of one horizon sample.
     *
     * pseudo-code:
     *     h_ref/m     = [ v_ref_x, v_ref_y, 0, 0, 0, 0 ]
     *     orientation = [ yaw_ref, 0, 0 ]               (roll and pitch zero on flat ground)
     *     q_j_ref     = nominal standing joint angles (12 values)
     *
     *     x_ref = getStateReference( h_ref/m, base position, orientation, q_j_ref )
     *
     * @param baseReferenceSample  Desired base position, yaw and planar velocity at this sample.
     * @param parameters           Reference parameters (standing joint angles).
     * @return                     x_ref, shape (24,).
     */
    Eigen::VectorXd buildStateReference( const BaseReferenceSample & baseReferenceSample,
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
     *     f_ref,i = -m*g_odom/N_st,   c_i = 1 and N_st > 0
     *     f_ref,i = 0,                c_i = 0 (swing) or N_st = 0
     *
     * @param isStance         Whether this foot is planned in stance (c_i).
     * @param stanceFootCount  N_st.
     * @param robotMass        kg, m.
     * @param gravity          m/s^2, odom.
     * @return                 N, odom: -m*g/N_st in stance with N_st > 0, otherwise zero.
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
     * @param footForces       N, four 3D foot force references, order FL, FR, RL, RR, odom.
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
     *         f_ref,i = computeFootForceReference( c_i, N_st, m, g_odom )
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
     *         c[ k ]          = computeContactFlags( modeSchedule.modeAtTime( t[ k ] ) )
     *         times[ k ]      = t[ k ]
     *         state_refs[ k ] = buildStateReference( sample[ k ], parameters )
     *         input_refs[ k ] = buildInputReference( c[ k ], parameters )
     *
     *     targetTrajectories = ocs2::TargetTrajectories( times, state_refs, input_refs )
     *
     * @param baseTrajectory  Desired base trajectory, N + 1 samples.
     * @param modeSchedule    Planned mode schedule, sampled for the contact flags at each sample.
     * @param parameters      Reference parameters.
     * @return                ocs2::TargetTrajectories( times, state_refs, input_refs ).
     */
    ocs2::TargetTrajectories buildTargetTrajectories( const std::vector<BaseReferenceSample> & baseTrajectory,
                                                      const ocs2::ModeSchedule &               modeSchedule,
                                                      const ReferenceParameters &              parameters );

    /**
     * Build every MPC reference for one solve: mode schedule, target trajectories and footholds.
     *
     * pseudo-code:
     *     MPC reference generation only: the measured contact mode belongs in the observation.
     *
     *     modeSchedule comes from buildModeSchedule (option A) or buildModeScheduleFromTemplate (option B)
     *     h_support          = 0 (flat-ground baseline; later from the planned footholds)
     *     baseTrajectory     = buildBaseTrajectory( baseEstimate, velocityCommand, h_support, parameters )
     *     targetTrajectories = buildTargetTrajectories( baseTrajectory, modeSchedule, parameters )
     *
     *     references = ( targetTrajectories, modeSchedule, footholds )
     *
     * @param baseEstimate            Estimated base pose and stamp t_0.
     * @param velocityCommand         Commanded planar velocity and yaw rate.
     * @param modeSchedule            Planned mode schedule over the horizon, from either contact schedule option.
     * @param footholds               Planned footholds and surface normals in odom, from the foothold planner.
     * @param parameters              Reference parameters.
     * @return                        The cost and constraint references of the optimal control problem.
     */
    MpcReferences buildMpcReferences( const BaseEstimate &           baseEstimate,
                                      const VelocityCommand &        velocityCommand,
                                      const ocs2::ModeSchedule &     modeSchedule,
                                      const std::vector<Foothold> &  footholds,
                                      const ReferenceParameters &    parameters );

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
    void setReferenceManagerReferences( ocs2::ReferenceManagerInterface & referenceManager,
                                        const MpcReferences &             mpcReferences );


}  // namespace terrain_aware_legged_mpc
