/**
MPC reference generation: planned mode schedule, desired base trajectory, state and input references, and their
handoff to the OCS2 reference manager
*/

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>


namespace terrain_aware_legged_mpc
{

    // 1. Planned contacts and terrain

    std::size_t computeContactModeFromFlags( const ContactFlags & contactFlags )
    {


        // pseudo-code:
        // mode = 8*c_FL + 4*c_FR + 2*c_RL + c_RR


        return 8 * static_cast<std::size_t>( contactFlags[ 0 ] ) + 4 * static_cast<std::size_t>( contactFlags[ 1 ] )
             + 2 * static_cast<std::size_t>( contactFlags[ 2 ] ) +     static_cast<std::size_t>( contactFlags[ 3 ] );
    }


    ContactFlags computeContactFlagsFromMode( std::size_t mode )
    {


        // pseudo-code:
        // c_FL = ( mode >> 3 ) & 1
        // c_FR = ( mode >> 2 ) & 1
        // c_RL = ( mode >> 1 ) & 1
        // c_RR =   mode        & 1


        return { ( ( mode >> 3 ) & 1 ) == 1, ( ( mode >> 2 ) & 1 ) == 1, ( ( mode >> 1 ) & 1 ) == 1, ( mode & 1 ) == 1 };
    }


    PlannedContactSchedule updatePlannedContactSchedule( const PlannedContactSchedule & previous,
                                                         const PlannedContactSchedule & latest,
                                                         double                         historyDuration )
    {


        // pseudo-code:
        // t_w      = latest.windowStartTime
        // history  = previous switch times s with t_w - T_hist < s < t_w, with the phase that follows each
        // phase_0  = previous phase in force before the first kept switch (or latest phase 0 if none is kept)
        //
        // merged.switchTimes       = [ history, t_w if latest phase 0 differs from the last history phase, latest.switchTimes ]
        // merged.phaseContactFlags = [ phase_0, phases after history, ( latest phase 0 ), latest phases 1.. ]
        // merged.windowStartTime   = max( previous.windowStartTime, t_w - T_hist )   when history is kept, or when none is
        //                            kept but the previous first phase continues into the latest one; otherwise t_w


        const double windowStart   = latest.windowStartTime;
        const double historyStart  = windowStart - historyDuration;

        PlannedContactSchedule merged;
        merged.windowStartTime = windowStart;


        // history: previous switches inside ( t_w - T_hist, t_w ), each with the phase that follows it
        for ( std::size_t j = 0; j < previous.switchTimes.size(); j++ )
        {
            const double switchTime = previous.switchTimes[ j ];

            if ( switchTime > historyStart && switchTime < windowStart )
            {
                if ( merged.switchTimes.empty() )
                {
                    merged.windowStartTime = std::max( previous.windowStartTime, historyStart );
                    merged.phaseContactFlags.push_back( previous.phaseContactFlags[ j ] );
                }
                merged.switchTimes.push_back( switchTime );
                merged.phaseContactFlags.push_back( previous.phaseContactFlags[ j + 1 ] );
            }
        }


        // the latest window: its first phase continues the last history phase, or starts at t_w
        if ( merged.phaseContactFlags.empty() )
        {
            const bool hasPreviousSwitchBeforeWindow = !previous.switchTimes.empty() && previous.switchTimes.front() < windowStart;
            const bool isSamePhaseContinuing         = previous.windowStartTime < windowStart && !hasPreviousSwitchBeforeWindow
                                                     && previous.phaseContactFlags.front() == latest.phaseContactFlags.front();

            merged.windowStartTime = isSamePhaseContinuing ? std::max( previous.windowStartTime, historyStart ) : windowStart;
            merged.phaseContactFlags.push_back( latest.phaseContactFlags.front() );
        }
        else if ( merged.phaseContactFlags.back() != latest.phaseContactFlags.front() )
        {
            merged.switchTimes.push_back( windowStart );
            merged.phaseContactFlags.push_back( latest.phaseContactFlags.front() );
        }

        for ( std::size_t i = 0; i < latest.switchTimes.size(); i++ )
        {
            merged.switchTimes.push_back( latest.switchTimes[ i ] );
            merged.phaseContactFlags.push_back( latest.phaseContactFlags[ i + 1 ] );
        }


        return merged;
    }


    ocs2::ModeSchedule buildOcs2ModeSchedule( const PlannedContactSchedule & plannedContactSchedule )
    {


        // pseudo-code:
        // for each phase i:
        //     modes[ i ] = computeContactModeFromFlags( phaseContactFlags[ i ] )
        //
        // before windowStartTime: one stance phase ( mode 15 ), so every swing in the schedule has a lift-off time
        // modes       = [ 15, modes ]
        // switchTimes = [ windowStartTime, switchTimes ]
        //
        // modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
        //
        // past the last switch, ocs2::legged_robot::SwitchedModelReferenceManager tiles its default gait template
        // (reference.info) when it reads the schedule, so the schedule need not cover the whole horizon


        std::vector<std::size_t> modes = { computeContactModeFromFlags( { true, true, true, true } ) };
        for ( const ContactFlags & contactFlags : plannedContactSchedule.phaseContactFlags )
        {
            modes.push_back( computeContactModeFromFlags( contactFlags ) );
        }

        std::vector<double> switchTimes = { plannedContactSchedule.windowStartTime };
        switchTimes.insert( switchTimes.end(), plannedContactSchedule.switchTimes.begin(), plannedContactSchedule.switchTimes.end() );


        return ocs2::ModeSchedule( switchTimes, modes );
    }


    ocs2::ModeSchedule buildModeScheduleFromOcs2GaitTemplate( const ocs2::legged_robot::ModeSequenceTemplate & modeSequenceTemplate,
                                                              double                                         initTime,
                                                              double                                         finalTime )
    {


        // pseudo-code:
        // T = template.switchingTimes.back()                          (gait period; switchingTimes[ 0 ] = 0)
        // n = floor( t_0 / T )                                         (the cycle that contains t_0)
        //
        // for each cycle m = n, n + 1, ... while m*T < t_f:
        //     for each template phase j:
        //         phase starts at m*T + template.switchingTimes[ j ] with mode template.modeSequence[ j ]
        //
        // keep the mode in force at t_0 first, then every phase start in ( t_0, t_f ) as a switch time
        // modeSchedule = ocs2::ModeSchedule( switchTimes, modes )


        const double gaitPeriod = modeSequenceTemplate.switchingTimes.back();
        const double firstCycle = std::floor( initTime / gaitPeriod );

        std::size_t              initialMode = modeSequenceTemplate.modeSequence.front();
        std::vector<double>      switchTimes;
        std::vector<std::size_t> modes;


        for ( double cycle = firstCycle; cycle * gaitPeriod < finalTime; cycle += 1.0 )
        {
            for ( std::size_t j = 0; j < modeSequenceTemplate.modeSequence.size(); j++ )
            {
                const double      phaseStart = cycle * gaitPeriod + modeSequenceTemplate.switchingTimes[ j ];
                const std::size_t phaseMode  = modeSequenceTemplate.modeSequence[ j ];

                if ( phaseStart <= initTime )
                {
                    initialMode = phaseMode;
                }
                else if ( phaseStart < finalTime )
                {
                    switchTimes.push_back( phaseStart );
                    modes.push_back( phaseMode );
                }
            }
        }


        modes.insert( modes.begin(), initialMode );


        return ocs2::ModeSchedule( switchTimes, modes );
    }


    std::array<Eigen::Vector3d, 4> updateFootSupportPositions( const std::array<Eigen::Vector3d, 4> & previousSupportPositions,
                                                               const std::array<Eigen::Vector3d, 4> & footPositions,
                                                               const ContactFlags &                   contactFlags )
    {


        // pseudo-code:
        // for each foot i:
        //     p_sup,i = FK_i( q ),          c_i = 1 (planned stance now)
        //     p_sup,i = previous p_sup,i,   c_i = 0 (swing: keep where the foot last stood)


        std::array<Eigen::Vector3d, 4> supportPositions = previousSupportPositions;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            if ( contactFlags[ i ] )
            {
                supportPositions[ i ] = footPositions[ i ];
            }
        }


        return supportPositions;
    }


    std::array<Eigen::Vector3d, 4> buildTerrainSupportPoints( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                              const std::vector<Foothold> &          footholds,
                                                              const ContactFlags &                   contactFlags )
    {


        // pseudo-code:
        // for each foot i:
        //     s_i = foothold_i.position,   c_i = 0 and foothold_i is valid        (a swing foot: where it will land)
        //     s_i = p_sup,i,               otherwise                              (where the foot stands or last stood)


        std::array<Eigen::Vector3d, 4> supportPoints = supportPositions;
        for ( std::size_t i = 0; i < 4 && i < footholds.size(); i++ )
        {
            if ( !contactFlags[ i ] && footholds[ i ].isValid )
            {
                supportPoints[ i ] = footholds[ i ].position;
            }
        }


        return supportPoints;
    }


    TerrainPlane computeTerrainPlaneFromFootPositions( const std::array<Eigen::Vector3d, 4> & supportPoints,
                                                       double                                 footRadius )
    {


        // pseudo-code:
        // z_i = s_i,z - r_foot                    (foot frame to terrain surface)
        //
        // [ 1  s_i,x  s_i,y ] * [ a, b, c ]^T = z_i,   i = 1..4, least squares


        Eigen::Matrix<double, 4, 3> pointMatrix;
        Eigen::Matrix<double, 4, 1> surfaceHeights;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            pointMatrix.row( i ) << 1.0, supportPoints[ i ].x(), supportPoints[ i ].y();
            surfaceHeights( i ) = supportPoints[ i ].z() - footRadius;
        }


        const Eigen::Vector3d coefficients = pointMatrix.colPivHouseholderQr().solve( surfaceHeights );


        return { coefficients( 0 ), coefficients( 1 ), coefficients( 2 ) };
    }


    double computeTerrainHeightAtPosition( const TerrainPlane & terrainPlane, const Eigen::Vector2d & position )
    {


        // pseudo-code:
        // h( x, y ) = a + b*x + c*y


        return terrainPlane.height + terrainPlane.slopeX * position.x() + terrainPlane.slopeY * position.y();
    }


    Eigen::Vector2d computeTerrainAlignedPitchRoll( const TerrainPlane & terrainPlane, double yaw )
    {


        // pseudo-code:
        // s_x = b*cos( yaw ) + c*sin( yaw )            (slope along the heading)
        // s_y = -b*sin( yaw ) + c*cos( yaw )           (slope to the left)
        // N   = sqrt( 1 + s_x^2 + s_y^2 )
        //
        // pitch = atan( -s_x )
        // roll  = asin( s_y / N )


        const double headingSlope = terrainPlane.slopeX * std::cos( yaw ) + terrainPlane.slopeY * std::sin( yaw );
        const double lateralSlope = -terrainPlane.slopeX * std::sin( yaw ) + terrainPlane.slopeY * std::cos( yaw );
        const double normalLength = std::sqrt( 1.0 + headingSlope * headingSlope + lateralSlope * lateralSlope );


        const double pitch = std::atan( -headingSlope );
        const double roll  = std::asin( lateralSlope / normalLength );


        return Eigen::Vector2d( pitch, roll );
    }


    Eigen::Vector3d computeTerrainNormal( const TerrainPlane & terrainPlane )
    {


        // pseudo-code:
        // n = ( -b, -c, 1 ) / sqrt( 1 + b^2 + c^2 )


        return Eigen::Vector3d( -terrainPlane.slopeX, -terrainPlane.slopeY, 1.0 ).normalized();
    }


    // 2. Desired base trajectory

    double sampleReferenceHorizonTime( double initialTime, double timeStep, int k )
    {


        // pseudo-code:
        // t[ k ] = t_0 + k*dt


        return initialTime + k * timeStep;
    }


    Eigen::Vector2d computeReferenceVelocityFromHeading( double yaw, const Eigen::Vector2d & planarVelocity )
    {


        // pseudo-code:
        // R_z( yaw_ref ) = [ cos( yaw_ref )  -sin( yaw_ref ) ]
        //                  [ sin( yaw_ref )   cos( yaw_ref ) ]
        //
        // v_ref = R_z( yaw_ref ) * v_cmd


        Eigen::Matrix2d R_z;
        R_z << std::cos( yaw ), -std::sin( yaw ),
               std::sin( yaw ),  std::cos( yaw );


        return R_z * planarVelocity;
    }


    Eigen::Vector2d advancePlanarReferencePosition( const Eigen::Vector2d & position,
                                                    const Eigen::Vector2d & referenceVelocity,
                                                    double                  timeStep )
    {


        // pseudo-code:
        // p_ref_xy[ k + 1 ] = p_ref_xy[ k ] + dt * v_ref[ k ]
        //
        // exact alternative for a constant command (the chord of the arc):
        // p_xy( s ) = p_0,xy + s * sinc( w*s/2 ) * R( yaw_0 + w*s/2 ) * v_H


        return position + timeStep * referenceVelocity;
    }


    double advanceReferenceYaw( double yaw, double yawRate, double timeStep )
    {


        // pseudo-code:
        // yaw_ref[ k + 1 ] = yaw_ref[ k ] + dt * yaw_rate_cmd


        return yaw + timeStep * yawRate;
    }


    PlanarReferencePose advancePlanarReferencePose( const PlanarReferencePose & pose,
                                                    const VelocityCommand &     velocityCommand,
                                                    double                      timeStep )
    {


        // pseudo-code:
        // v_ref[ k ]        = computeReferenceVelocityFromHeading( yaw_ref[ k ], v_cmd )        (velocity at the start-of-step yaw)
        // p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
        // yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )


        const Eigen::Vector2d referenceVelocity = computeReferenceVelocityFromHeading( pose.yaw, velocityCommand.planarVelocity );
        const Eigen::Vector2d nextPosition      = advancePlanarReferencePosition( pose.position, referenceVelocity, timeStep );
        const double          nextYaw           = advanceReferenceYaw( pose.yaw, velocityCommand.yawRate, timeStep );


        return { nextPosition, nextYaw };
    }


    VelocityCommand getPlanarVelocityCommand( const SpatialVelocityCommand & spatialVelocityCommand )
    {


        // pseudo-code:
        // v_cmd        = ( v_x, v_y )
        // yaw_rate_cmd = omega_z


        return { spatialVelocityCommand.linearVelocity.head<2>(), spatialVelocityCommand.angularVelocity( 2 ) };
    }


    double computeBaseReferenceHeight( double terrainHeight, double nominalBaseClearance )
    {


        // pseudo-code:
        // z_ref = h_support + z_nom


        return terrainHeight + nominalBaseClearance;
    }


    std::vector<BaseReferenceSample> buildBaseReferenceTrajectory( const BaseEstimate &        baseEstimate,
                                                                   const VelocityCommand &     velocityCommand,
                                                                   const TerrainPlane &        terrainPlane,
                                                                   const ReferenceParameters & parameters )
    {


        // pseudo-code:
        // p_ref_xy[ 0 ] = estimated base XY
        // yaw_ref[ 0 ]  = estimated base yaw
        //
        // for k = 0, ..., N:
        //     t[ k ]               = sampleReferenceHorizonTime( t_0, dt, k )
        //     v_ref[ k ]           = computeReferenceVelocityFromHeading( yaw_ref[ k ], v_cmd )
        //     h[ k ]               = computeTerrainHeightAtPosition( plane, p_ref_xy[ k ] )
        //     z_ref[ k ]           = computeBaseReferenceHeight( h[ k ], z_nom )
        //     ( pitch, roll )[ k ] = computeTerrainAlignedPitchRoll( plane, yaw_ref[ k ] )
        //     vz_ref[ k ]          = b * v_ref,x[ k ] + c * v_ref,y[ k ]
        //     sample[ k ] = ( t[ k ], ( p_ref_xy[ k ], z_ref[ k ] ), yaw_ref[ k ], pitch, roll, v_ref[ k ], vz_ref[ k ] )
        //
        //     p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
        //     yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )


        Eigen::Vector2d referencePosition = baseEstimate.position.head<2>();
        double          referenceYaw      = baseEstimate.orientation( 0 );


        std::vector<BaseReferenceSample> baseTrajectory;
        for ( int k = 0; k <= parameters.numberOfSteps; k++ )
        {
            const double          sampleTime        = sampleReferenceHorizonTime( baseEstimate.time, parameters.timeStep, k );
            const Eigen::Vector2d referenceVelocity = computeReferenceVelocityFromHeading( referenceYaw, velocityCommand.planarVelocity );
            const double          terrainHeight     = computeTerrainHeightAtPosition( terrainPlane, referencePosition );
            const double          referenceHeight   = computeBaseReferenceHeight( terrainHeight, parameters.nominalBaseClearance );
            const Eigen::Vector2d pitchRoll         = computeTerrainAlignedPitchRoll( terrainPlane, referenceYaw );
            const double          verticalVelocity  = terrainPlane.slopeX * referenceVelocity( 0 ) + terrainPlane.slopeY * referenceVelocity( 1 );

            baseTrajectory.push_back( { sampleTime, Eigen::Vector3d( referencePosition( 0 ), referencePosition( 1 ), referenceHeight ),
                                        referenceYaw, pitchRoll( 0 ), pitchRoll( 1 ), referenceVelocity, verticalVelocity } );

            referencePosition = advancePlanarReferencePosition( referencePosition, referenceVelocity, parameters.timeStep );
            referenceYaw      = advanceReferenceYaw( referenceYaw, velocityCommand.yawRate, parameters.timeStep );
        }


        return baseTrajectory;
    }


    // 3. State reference (24 values per sample)

    Eigen::VectorXd packStateReference( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                       const Eigen::Vector3d &              basePosition,
                                       const Eigen::Vector3d &              baseOrientation,
                                       const Eigen::Matrix<double, 12, 1> & jointPositions )
    {


        // pseudo-code:
        // x_ref = [ h_ref/m (6), base position (3), yaw/pitch/roll (3), joint angles (12) ]


        Eigen::VectorXd stateReference( 24 );
        stateReference << normalizedMomentum,
                          basePosition,
                          baseOrientation,
                          jointPositions;


        return stateReference;
    }


    Eigen::Matrix<double, 6, 1> computeReferenceNormalizedMomentum( const Eigen::Vector2d & planarVelocity,
                                                                    double                  verticalVelocity )
    {


        // pseudo-code:
        // h_ref/m = [ v_ref_x, v_ref_y, vz_ref, 0, 0, 0 ]


        Eigen::Matrix<double, 6, 1> normalizedMomentum;
        normalizedMomentum << planarVelocity( 0 ), planarVelocity( 1 ), verticalVelocity, 0.0, 0.0, 0.0;


        return normalizedMomentum;
    }


    Eigen::Vector3d computeReferenceBaseOrientation( double yaw, double pitch, double roll )
    {


        // pseudo-code:
        // orientation = [ yaw_ref, pitch_ref, roll_ref ]


        return Eigen::Vector3d( yaw, pitch, roll );
    }


    Eigen::Matrix<double, 12, 1> getReferenceJointPositions( const ReferenceParameters & parameters )
    {


        // pseudo-code:
        // q_j_ref = nominal standing joint angles (12 values)


        return parameters.standingJointPositions;
    }


    Eigen::VectorXd buildStateReferenceForSample( const BaseReferenceSample & baseReferenceSample,
                                                  const ReferenceParameters & parameters )
    {


        // pseudo-code:
        // h_ref/m     = computeReferenceNormalizedMomentum( v_ref, vz_ref )
        // orientation = computeReferenceBaseOrientation( yaw_ref, pitch_ref, roll_ref )
        // q_j_ref     = getReferenceJointPositions( parameters )
        //
        // x_ref = packStateReference( h_ref/m, base position, orientation, q_j_ref )


        const Eigen::Matrix<double, 6, 1>  normalizedMomentum = computeReferenceNormalizedMomentum( baseReferenceSample.planarVelocity,
                                                                                                    baseReferenceSample.verticalVelocity );
        const Eigen::Vector3d              baseOrientation    = computeReferenceBaseOrientation( baseReferenceSample.yaw, baseReferenceSample.pitch,
                                                                                                 baseReferenceSample.roll );
        const Eigen::Matrix<double, 12, 1> jointPositions     = getReferenceJointPositions( parameters );


        return packStateReference( normalizedMomentum, baseReferenceSample.position, baseOrientation, jointPositions );
    }


    // 4. Input reference (24 values per sample)

    int computeStanceFootCount( const ContactFlags & contactFlags )
    {


        // pseudo-code:
        // N_st = sum_i( c_i ) = c_FL + c_FR + c_RL + c_RR


        int stanceFootCount = 0;
        for ( bool isStance : contactFlags )
        {
            stanceFootCount += isStance ? 1 : 0;
        }


        return stanceFootCount;
    }


    Eigen::Vector3d computeFootForceReference( bool                    isStance,
                                               int                     stanceFootCount,
                                               double                  robotMass,
                                               const Eigen::Vector3d & gravity )
    {


        // pseudo-code:
        // f_ref,i = -m*g_W/N_st,   c_i = 1 and N_st > 0
        // f_ref,i = 0,                c_i = 0 (swing) or N_st = 0


        return ( isStance && stanceFootCount > 0 ) ? Eigen::Vector3d( -robotMass * gravity / stanceFootCount ) : Eigen::Vector3d::Zero();
    }


    Eigen::VectorXd getInputReference( const std::array<Eigen::Vector3d, 4> & footForces,
                                       const Eigen::Matrix<double, 12, 1> &   jointVelocities )
    {


        // pseudo-code:
        // u_ref = [ f_FL (3), f_FR (3), f_RL (3), f_RR (3), joint velocities (12) ]


        Eigen::VectorXd inputReference( 24 );
        inputReference << footForces[ 0 ],
                          footForces[ 1 ],
                          footForces[ 2 ],
                          footForces[ 3 ],
                          jointVelocities;


        return inputReference;
    }


    Eigen::VectorXd buildInputReference( const ContactFlags &        contactFlags,
                                         const ReferenceParameters & parameters )
    {


        // pseudo-code:
        // N_st = computeStanceFootCount( c )
        //
        // for each foot i:
        //     f_ref,i = computeFootForceReference( c_i, N_st, m, g_W )
        //
        // qdot_j_ref = 0 (12 values)
        //
        // u_ref = getInputReference( f_ref, qdot_j_ref )


        const int stanceFootCount = computeStanceFootCount( contactFlags );

        std::array<Eigen::Vector3d, 4> footForces;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            footForces[ i ] = computeFootForceReference( contactFlags[ i ], stanceFootCount, parameters.robotMass, parameters.gravity );
        }

        const Eigen::Matrix<double, 12, 1> jointVelocities = Eigen::Matrix<double, 12, 1>::Zero();


        return getInputReference( footForces, jointVelocities );
    }


    // 5. OCS2 handoff

    ocs2::TargetTrajectories buildOcs2TargetTrajectories( const std::vector<BaseReferenceSample> & baseTrajectory,
                                                          const ocs2::ModeSchedule &               modeSchedule,
                                                          const ReferenceParameters &              parameters )
    {


        // pseudo-code:
        // for each sample k:
        //     c[ k ]          = computeContactFlagsFromMode( modeSchedule.modeAtTime( t[ k ] ) )
        //     times[ k ]      = t[ k ]
        //     state_refs[ k ] = buildStateReferenceForSample( sample[ k ], parameters )
        //     input_refs[ k ] = buildInputReference( c[ k ], parameters )
        //
        // targetTrajectories = ocs2::TargetTrajectories( times, state_refs, input_refs )


        ocs2::scalar_array_t times;
        ocs2::vector_array_t stateReferences;
        ocs2::vector_array_t inputReferences;
        for ( const BaseReferenceSample & sample : baseTrajectory )
        {
            const ContactFlags contactFlags = computeContactFlagsFromMode( modeSchedule.modeAtTime( sample.time ) );

            times.push_back( sample.time );
            stateReferences.push_back( buildStateReferenceForSample( sample, parameters ) );
            inputReferences.push_back( buildInputReference( contactFlags, parameters ) );
        }


        return ocs2::TargetTrajectories( times, stateReferences, inputReferences );
    }


    MpcReferences buildMpcReferences( const BaseEstimate &           baseEstimate,
                                      const VelocityCommand &        velocityCommand,
                                      const ocs2::ModeSchedule &     modeSchedule,
                                      const std::vector<Foothold> &  footholds,
                                      const TerrainPlane &           terrainPlane,
                                      const ReferenceParameters &    parameters )
    {


        // pseudo-code:
        // MPC reference generation only: the measured contact mode belongs in the observation.
        //
        // modeSchedule comes from buildOcs2ModeSchedule (option A) or buildModeScheduleFromOcs2GaitTemplate (option B)
        // plane comes from computeTerrainPlaneFromFootPositions (terrain source T1 or T2), or ( 0, 0, 0 ) for flat ground
        // baseTrajectory     = buildBaseReferenceTrajectory( baseEstimate, velocityCommand, plane, parameters )
        // targetTrajectories = buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters )
        //
        // references = ( targetTrajectories, modeSchedule, footholds )


        const std::vector<BaseReferenceSample> baseTrajectory     = buildBaseReferenceTrajectory( baseEstimate, velocityCommand, terrainPlane, parameters );
        const ocs2::TargetTrajectories         targetTrajectories = buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters );


        return { targetTrajectories, modeSchedule, footholds };
    }


    void setOcs2References( ocs2::ReferenceManagerInterface & referenceManager,
                                        const MpcReferences &             mpcReferences )
    {


        // pseudo-code:
        // referenceManager.setTargetTrajectories( targetTrajectories )   (cost references)
        // referenceManager.setModeSchedule( modeSchedule )               (planned modes, passed separately)
        //
        // swing trajectories and planned footholds are provided separately, to the constraints
        // the planned normals are used for the friction constraints, not for nominal weight sharing


        referenceManager.setTargetTrajectories( mpcReferences.targetTrajectories );
        referenceManager.setModeSchedule( mpcReferences.modeSchedule );
    }


    SwingHeightSequences buildSwingHeightSequences( const ocs2::ModeSchedule &             modeSchedule,
                                                    const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                    const std::vector<Foothold> &          footholds,
                                                    double                                 initTime,
                                                    double                                 footRadius )
    {


        // pseudo-code:
        // for each foot i ( FL, FR, RL, RR ):
        //     h = p_sup,i,z - r_foot
        //     first = true unless footholds are given and foothold_i is valid
        //
        //     for each phase k of modeSchedule:
        //         stance:  liftOff[ i ][ k ] = touchDown[ i ][ k ] = h
        //         swing:   the swing runs over phases k .. m - 1, ending at the touchdown time t_td = eventTimes[ m - 1 ]
        //                  h_td = foothold_i.position.z - r_foot    for the first swing with t_td > t_0, if first is false
        //                  h_td = h                                 otherwise
        //                  liftOff[ i ][ k..m-1 ] = h,  touchDown[ i ][ k..m-1 ] = h_td,  then h = h_td


        const std::size_t phaseCount = modeSchedule.modeSequence.size();

        SwingHeightSequences swingHeights;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            double height           = supportPositions[ i ].z() - footRadius;
            bool   isFootholdApplied = i >= footholds.size() || !footholds[ i ].isValid;

            swingHeights.liftOffHeights[ i ].assign( phaseCount, height );
            swingHeights.touchDownHeights[ i ].assign( phaseCount, height );


            std::size_t k = 0;
            while ( k < phaseCount )
            {
                if ( computeContactFlagsFromMode( modeSchedule.modeSequence[ k ] )[ i ] )
                {
                    swingHeights.liftOffHeights[ i ][ k ]   = height;
                    swingHeights.touchDownHeights[ i ][ k ] = height;
                    k++;
                    continue;
                }

                // the swing runs over phases k .. swingEnd - 1; phase m starts at eventTimes[ m - 1 ]
                std::size_t swingEnd = k;
                while ( swingEnd < phaseCount && !computeContactFlagsFromMode( modeSchedule.modeSequence[ swingEnd ] )[ i ] )
                {
                    swingEnd++;
                }
                const double touchdownTime = ( swingEnd - 1 < modeSchedule.eventTimes.size() ) ? modeSchedule.eventTimes[ swingEnd - 1 ]
                                                                                               : std::numeric_limits<double>::infinity();

                double touchdownHeight = height;
                if ( !isFootholdApplied && touchdownTime > initTime &&
                     ( !footholds[i].touchdownTime || *footholds[i].touchdownTime == touchdownTime ) )
                {
                    touchdownHeight   = footholds[ i ].position.z() - footRadius;
                    isFootholdApplied = true;
                }

                for ( std::size_t m = k; m < swingEnd; m++ )
                {
                    swingHeights.liftOffHeights[ i ][ m ]   = height;
                    swingHeights.touchDownHeights[ i ][ m ] = touchdownHeight;
                }

                height = touchdownHeight;
                k      = swingEnd;
            }
        }


        return swingHeights;
    }


    void TerrainAwareReferenceManager::setTerrainReferences( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                             const std::vector<Foothold> &          footholds,
                                                             const TerrainPlane &                   terrainPlane,
                                                             double                                 footRadius )
    {


        // pseudo-code:
        // store ( p_sup, footholds, plane, r_foot ) under the lock


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        this->supportPositions     = supportPositions;
        this->footholds            = footholds;
        this->terrainPlane         = terrainPlane;
        this->footRadius           = footRadius;
        this->hasTerrainReferences = true;
    }


    void TerrainAwareReferenceManager::setSwingHeightSource( SwingHeightSource source )
    {


        // pseudo-code:
        // swingHeightSource = source


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        swingHeightSource = source;
    }


    Eigen::Vector3d TerrainAwareReferenceManager::getTerrainNormal() const
    {


        // pseudo-code:
        // n = computeTerrainNormal( plane ),   ( 0, 0, 1 ) before the first setTerrainReferences


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );


        return computeTerrainNormal( terrainPlane );
    }


    std::optional<Eigen::Vector2d> TerrainAwareReferenceManager::getTouchdownTarget( size_t leg, double time ) const
    {
        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        if ( leg >= footholds.size() || !footholds[leg].isValid || footholds[leg].touchdownTime != time ) return std::nullopt;
        const auto & schedule = getModeSchedule();
        const auto event = std::lower_bound( schedule.eventTimes.begin(), schedule.eventTimes.end(), time );
        if ( event == schedule.eventTimes.end() || *event != time ) return std::nullopt;
        const size_t k = event - schedule.eventTimes.begin();
        if ( computeContactFlagsFromMode( schedule.modeSequence[k] )[leg] ||
             !computeContactFlagsFromMode( schedule.modeSequence[k+1] )[leg] ) return std::nullopt;
        return footholds[leg].position.head<2>();
    }

    void TerrainAwareReferenceManager::modifyReferences( ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t & /*initState*/,
                                                         ocs2::TargetTrajectories & /*targetTrajectories*/, ocs2::ModeSchedule & modeSchedule )
    {


        // pseudo-code:
        // modeSchedule = gaitSchedule.getModeSchedule( t_0 - T, t_f + T )
        //
        // TerrainAware:    swingPlanner.update( modeSchedule, buildSwingHeightSequences( modeSchedule, p_sup, footholds, t_0, r_foot ) )
        // Ocs2FlatGround:  swingPlanner.update( modeSchedule, 0 )        (also before the first setTerrainReferences)


        const ocs2::scalar_t timeHorizon = finalTime - initTime;
        modeSchedule = getGaitSchedule()->getModeSchedule( initTime - timeHorizon, finalTime + timeHorizon );


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        if ( swingHeightSource == SwingHeightSource::Ocs2FlatGround || !hasTerrainReferences )
        {
            getSwingTrajectoryPlanner()->update( modeSchedule, 0.0 );
            return;
        }

        const SwingHeightSequences swingHeights = buildSwingHeightSequences( modeSchedule, supportPositions, footholds, initTime, footRadius );
        getSwingTrajectoryPlanner()->update( modeSchedule, swingHeights.liftOffHeights, swingHeights.touchDownHeights );
    }

}  // namespace terrain_aware_legged_mpc
