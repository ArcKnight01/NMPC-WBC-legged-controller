/**
MPC reference generation: planned mode schedule, desired base trajectory, state and input references, and their
handoff to the OCS2 reference manager
*/

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "locomotion_reference/foothold_planner/TerrainMap.hpp"
#include "locomotion_reference/swing_leg_controller/SwingTrajectory.hpp"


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
        // history  = previous switch times s with t_w - T_hist < s < t_w - eps_s, with the phase that follows each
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


        // history: previous switches inside ( t_w - T_hist, t_w - eps_s ), each with the phase that follows it
        // REVIEW(2026-12-15): eps_s (CTL-BUG-MPC-0099); a switch within eps_s of t_w is re-planned by the latest window
        for ( std::size_t j = 0; j < previous.switchTimes.size(); j++ )
        {
            const double switchTime = previous.switchTimes[ j ];

            if ( switchTime > historyStart && switchTime < windowStart - SWITCH_TIME_TOLERANCE )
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


    PlannedContactSchedule extendPlannedContactSchedule( const PlannedContactSchedule & plannedContactSchedule,
                                                         double                         endTime )
    {


        // pseudo-code:
        // if the open phase P_n is all-stance: unchanged
        // p = smallest p >= 1 with flags( P_{n-p} ) = flags( P_n );  durations from the latest complete phase per flags,
        // else the mean complete-phase duration (exact for the trot's equal halves)
        // unknown p or duration: append all-stance at endTime;  else repeat the cycle from s_n until a switch >= endTime,
        // then all-stance after the last phase's own duration


        // indexing: flags[ k ] is phase P_k (k = 0 .. n); switches[ k - 1 ] is s_k, the start of P_k (k = 1 .. n)
        PlannedContactSchedule            extended  = plannedContactSchedule;
        const std::vector<double> &       switches  = plannedContactSchedule.switchTimes;
        const std::vector<ContactFlags> & flags     = plannedContactSchedule.phaseContactFlags;
        const size_t                      n         = switches.size();
        const ContactFlags                allStance = { true, true, true, true };
        if ( flags.size() != n + 1 || flags.back() == allStance )
        {
            return extended;
        }


        // cycle length p in phases, then the cycle P_{n-p+1} .. P_n and each phase's duration from the latest
        // complete phase P_k ( 1 <= k <= n - 1, spanning s_k .. s_{k+1} ) with the same flags
        size_t period = 0;
        for ( size_t p = 1; p <= n && period == 0; ++p )
        {
            if ( flags[ n - p ] == flags[ n ] )
            {
                period = p;
            }
        }
        double meanCompleteDuration = 0.0;
        for ( size_t k = 1; k < n; ++k )
        {
            meanCompleteDuration += ( switches[ k ] - switches[ k - 1 ] ) / static_cast<double>( n - 1 );
        }
        std::vector<ContactFlags> cycle;
        std::vector<double>       durations;
        for ( size_t i = 0; i < period; ++i )
        {
            cycle.push_back( flags[ n - period + 1 + i ] );
            double duration = 0.0;
            for ( size_t k = n - 1; k >= 1 && duration == 0.0; --k )
            {
                duration = ( flags[ k ] == cycle.back() ) ? switches[ k ] - switches[ k - 1 ] : 0.0;
            }
            durations.push_back( duration > 0.0 ? duration : meanCompleteDuration );        // no complete instance: the mean
        }
        const bool isCycleKnown = period > 0 && std::all_of( durations.begin(), durations.end(), []( double duration ){ return duration > 0.0; } );
        if ( !isCycleKnown )
        {
            // planned stop past the horizon; the 1 ms keeps the switch times strictly increasing
            const double lastSwitch = ( n > 0 ) ? switches.back() : plannedContactSchedule.windowStartTime;
            extended.switchTimes.push_back( std::max( endTime, lastSwitch + 1e-3 ) );
            extended.phaseContactFlags.push_back( allStance );
            return extended;
        }


        // repeat the cycle: P_n is cycle position p - 1 and lasts its own duration
        double switchTime = switches.back();
        size_t position   = period - 1;
        while ( switchTime < endTime )
        {
            switchTime += durations[ position ];
            position    = ( position + 1 ) % period;
            extended.switchTimes.push_back( switchTime );
            extended.phaseContactFlags.push_back( cycle[ position ] );
        }


        // close with stance after the last (open) phase has run its duration: OCS2 needs every swing to end before
        // the final phase
        extended.switchTimes.push_back( switchTime + durations[ position ] );
        extended.phaseContactFlags.push_back( allStance );


        return extended;
    }


    ocs2::ModeSchedule buildOcs2ModeSchedule( const PlannedContactSchedule & plannedContactSchedule )
    {


        // Reference: contract:mpc-mode-schedule
        // Companion: ../pseudocode/ReferenceManager.md#buildocs2modeschedule-pseudocode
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
        // the caller extends the planned schedule over the horizon first (extendPlannedContactSchedule)


        std::vector<std::size_t> modes = { computeContactModeFromFlags( ContactFlags{ true, true, true, true } ) };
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


        // Reference: contract:mpc-support-memory
        // Companion: ../pseudocode/ReferenceManager.md#updatefootsupportpositions-pseudocode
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


        // Reference: contract:mpc-support-selection
        // Companion: ../pseudocode/ReferenceManager.md#buildterrainsupportpoints-pseudocode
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


    TouchdownHeightRecord updateTouchdownHeightRecord( const TouchdownHeightRecord & record,
                                                       const std::vector<Foothold> & footholds,
                                                       const ContactFlags &          contactFlags,
                                                       double                        time )
    {


        // Companion: ../pseudocode/ReferenceManager.md#footholdheightbias-pseudocode
        // pseudo-code:
        // for each leg i:
        //     c_i = 0:                                      landed_i = none                (the leg lifted off)
        //     c_i = 1 and pending_i and pending_i.t <= t:   landed_i = pending_i, pending_i = none
        //
        //     foothold_i valid with a touchdown time t_td > t:   pending_i = ( t_td, foothold_i.position.z )
        //     foothold_i given, not usable, c_i = 0, pending_i.t > t:   pending_i = none   (no map height for this swing)


        TouchdownHeightRecord updated = record;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            if ( !contactFlags[ i ] )
            {
                updated.landed[ i ].reset();
            }
            else if ( updated.pending[ i ] && updated.pending[ i ]->time <= time )
            {
                updated.landed[ i ] = updated.pending[ i ];
                updated.pending[ i ].reset();
            }

            if ( i >= footholds.size() )
            {
                continue;
            }
            const Foothold & foothold = footholds[ i ];
            if ( foothold.isValid && foothold.touchdownTime && *foothold.touchdownTime > time )
            {
                updated.pending[ i ] = PlannedTouchdown{ *foothold.touchdownTime, foothold.position.z() };
            }
            else if ( !contactFlags[ i ] && updated.pending[ i ] && updated.pending[ i ]->time > time )
            {
                updated.pending[ i ].reset();
            }
        }


        return updated;
    }


    std::optional<double> computeFootholdHeightResidual( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                         const TouchdownHeightRecord &          record,
                                                         const ContactFlags &                   contactFlags )
    {


        // pseudo-code:
        // r_i = p_sup,i,z - landed_i.height        for every leg i with c_i = 1 and landed_i
        // r   = mean( r_i ),  none if there is no such leg


        double      residualSum = 0.0;
        std::size_t legCount    = 0;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            if ( contactFlags[ i ] && record.landed[ i ] )
            {
                residualSum += supportPositions[ i ].z() - record.landed[ i ]->height;
                legCount++;
            }
        }


        return legCount > 0 ? std::optional<double>( residualSum / legCount ) : std::nullopt;
    }


    double updateFootholdHeightBias( double bias, const std::optional<double> & residual, double timeStep, double timeConstant, double limit )
    {


        // pseudo-code:
        // Reference: eq:mpc-foothold-height-bias-filter, eq:mpc-foothold-height-bias-clamp
        // Companion: terrain_aware_legged_mpc/pseudocode/ReferenceManager.md#4g-correct-the-foothold-heights-for-the-estimator-map-height-bias-t2
        // no residual or dt <= 0:   b' = b
        // otherwise:                b' = b + ( 1 - exp( -dt / tau ) ) * ( r - b )
        // b' = clamp( b', -b_max, b_max )


        double updated = bias;
        if ( residual && std::isfinite( *residual ) && timeStep > 0.0 )
        {
            updated += ( 1.0 - std::exp( -timeStep / timeConstant ) ) * ( *residual - bias );
        }


        return std::clamp( updated, -limit, limit );
    }


    std::vector<Foothold> applyFootholdHeightBias( const std::vector<Foothold> & footholds, double bias )
    {


        // pseudo-code:
        // foothold'_i = foothold_i,  foothold'_i.position.z += b   if foothold_i is valid


        std::vector<Foothold> shifted = footholds;
        for ( Foothold & foothold : shifted )
        {
            if ( foothold.isValid )
            {
                foothold.position.z() += bias;
            }
        }


        return shifted;
    }


    std::vector<Foothold> projectFootholdsOntoTerrainPlane( const std::vector<Foothold> & footholds, const TerrainPlane & terrainPlane, double footRadius )
    {


        // Companion: ../pseudocode/ReferenceManager.md#footholdheightsource-pseudocode
        // pseudo-code:
        // foothold'_i = foothold_i,  foothold'_i.position.z = h( foothold_i.position.xy ) + r_foot   if foothold_i is valid
        // ( normal and touchdown time unchanged )


        std::vector<Foothold> projected = footholds;
        for ( Foothold & foothold : projected )
        {
            if ( foothold.isValid )
            {
                foothold.position.z() = computeTerrainHeightAtPosition( terrainPlane, foothold.position.head<2>() ) + footRadius;
            }
        }


        return projected;
    }


    TerrainPlane computeTerrainPlaneFromFootPositions( const std::array<Eigen::Vector3d, 4> & supportPoints,
                                                       double                                 footRadius )
    {


        // Reference: contract:mpc-support-fit
        // Companion: ../pseudocode/ReferenceManager.md#computeterrainplanefromfootpositions-pseudocode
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


        // Reference: contract:mpc-support-height
        // Companion: ../pseudocode/ReferenceManager.md#computeterrainheightatposition-pseudocode
        // pseudo-code:
        // h( x, y ) = a + b*x + c*y


        return terrainPlane.height + terrainPlane.slopeX * position.x() + terrainPlane.slopeY * position.y();
    }


    Eigen::Vector3d computeFallbackFootholdPosition( const TerrainPlane &    terrainPlane,
                                                     const Eigen::Vector2d & touchdownPosition,
                                                     double                  footRadius )
    {


        // Companion: ../pseudocode/ReferenceManager.md#computefallbackfootholdposition-pseudocode
        // pseudo-code:
        // p_fh = ( x_td, y_td, h( x_td, y_td ) + r_foot )        h from computeTerrainHeightAtPosition on the T1 plane


        const double surfaceHeight = computeTerrainHeightAtPosition( terrainPlane, touchdownPosition );


        return Eigen::Vector3d( touchdownPosition.x(), touchdownPosition.y(), surfaceHeight + footRadius );
    }


    std::vector<Foothold> fillUnknownFootholds( const std::vector<Foothold> &          footholds,
                                                const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                double                                 footRadius )
    {


        // Companion: ../pseudocode/ReferenceManager.md#fillunknownfootholds-pseudocode
        // pseudo-code:
        // plane_T1 = computeTerrainPlaneFromFootPositions( supportPositions, footRadius )         (T1)
        // for each foothold i:
        //     position = computeFallbackFootholdPosition( plane_T1, position.xy, footRadius ),
        //     normal = +z, isValid = true, isFallback = true,                                     isUnknown
        //     unchanged,                                                                          otherwise


        const TerrainPlane stanceFeetPlane = computeTerrainPlaneFromFootPositions( supportPositions, footRadius );

        std::vector<Foothold> filledFootholds = footholds;
        for ( Foothold & foothold : filledFootholds )
        {
            if ( foothold.isUnknown )
            {
                foothold.position   = computeFallbackFootholdPosition( stanceFeetPlane, foothold.position.head<2>(), footRadius );
                foothold.normal     = Eigen::Vector3d::UnitZ();
                foothold.isValid    = true;
                foothold.isFallback = true;
            }
        }


        return filledFootholds;
    }


    Eigen::Vector2d computeTerrainAlignedPitchRoll( const TerrainPlane & terrainPlane, double yaw )
    {


        // Reference: contract:mpc-support-attitude
        // Companion: ../pseudocode/ReferenceManager.md#computeterrainalignedpitchroll-pseudocode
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


    Eigen::Vector2d computeWeightedTerrainAttitude( const Eigen::Vector2d & pitchRoll, double pitchAlignmentWeight, double rollAlignmentWeight )
    {


        // Reference: eq:mpc-terrain-attitude-weighting
        // Companion: ../pseudocode/ReferenceManager.md#computeweightedterrainattitude-pseudocode
        // pseudo-code:
        // pitch_ref = alpha_theta * pitch
        // roll_ref  = alpha_phi * roll


        const double referencePitch = pitchAlignmentWeight * pitchRoll( 0 );
        const double referenceRoll  = rollAlignmentWeight * pitchRoll( 1 );


        return Eigen::Vector2d( referencePitch, referenceRoll );
    }


    Eigen::Vector3d computeTerrainNormal( const TerrainPlane & terrainPlane )
    {


        // Reference: contract:mpc-support-normal
        // Companion: ../pseudocode/ReferenceManager.md#computeterrainnormal-pseudocode
        // pseudo-code:
        // n = ( -b, -c, 1 ) / sqrt( 1 + b^2 + c^2 )


        return Eigen::Vector3d( -terrainPlane.slopeX, -terrainPlane.slopeY, 1.0 ).normalized();
    }


    std::optional<double> computeFirstTouchdownTime( const ocs2::ModeSchedule & modeSchedule, size_t leg, double initTime )
    {


        // Reference: eq:mpc-first-touchdown-time
        // Companion: ../pseudocode/ReferenceManager.md#computefirsttouchdowntime-pseudocode
        // pseudo-code:
        // t_td = min{ t_k : t_k > t_0,  c_i( m_k ) = 0,  c_i( m_{k+1} ) = 1 }      (mode m_k holds on [ t_{k-1}, t_k ))
        // none when no event is a touchdown of foot i after t_0


        for ( size_t k = 0; k < modeSchedule.eventTimes.size(); ++k )      // event times ascend: the first match is the minimum
        {
            const double t_k         = modeSchedule.eventTimes[ k ];
            const bool   isSwingBefore = !computeContactFlagsFromMode( modeSchedule.modeSequence[ k ] )[ leg ];
            const bool   isStanceAfter = computeContactFlagsFromMode( modeSchedule.modeSequence[ k + 1 ] )[ leg ];
            if ( t_k > initTime && isSwingBefore && isStanceAfter )
            {
                return t_k;
            }
        }


        return std::nullopt;
    }


    bool isFootholdNormalUsable( const Foothold & foothold )
    {


        // Reference: eq:mpc-foothold-normal-usable
        // Companion: ../pseudocode/ReferenceManager.md#isfootholdnormalusable-pseudocode
        // pseudo-code:
        // a_i = valid and not unknown and not fallback and e_z^T n_fh > 0


        return foothold.isValid && !foothold.isUnknown && !foothold.isFallback && Eigen::Vector3d::UnitZ().dot( foothold.normal ) > 0.0;
    }


    Eigen::Vector3d selectContactNormal( const Eigen::Vector3d &      footholdNormal,
                                         bool                         isUsable,
                                         const std::optional<double> & touchdownTime,
                                         const Eigen::Vector3d &      planeNormal,
                                         double                       time )
    {


        // Reference: eq:mpc-contact-normal
        // Companion: ../pseudocode/ReferenceManager.md#selectcontactnormal-pseudocode
        // pseudo-code:
        // n_i( t ) = n_fh      if a_i and t_td,i exists and t >= t_td,i
        //          = n_plane   otherwise


        if ( isUsable && touchdownTime && time >= *touchdownTime )
        {
            return footholdNormal;
        }


        return planeNormal;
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


        // Reference: eq:mpc-twist-planar-projection
        // Companion: ../pseudocode/ReferenceManager.md#getplanarvelocitycommand-pseudocode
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
                                                                   const ReferenceParameters & parameters,
                                                                   const TerrainPreview &      terrainPreview )
    {


        // Reference: contract:mpc-base-trajectory, eq:mpc-terrain-preview-footprint, eq:mpc-terrain-preview-correction
        // Companion: ../pseudocode/ReferenceManager.md#buildbasereferencetrajectory-pseudocode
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
        //     at later knots with an admitted preview, sample the nominal footprint and fit its heading-frame plane
        //     blend bounded height and tilt differences into the support reference and rate-limit the correction
        //     use zero as the desired correction where any footprint sample is unknown
        //     add the backward difference of the height correction to vz_ref
        //     ( pitch, roll )[ k ] = computeWeightedTerrainAttitude( ( pitch, roll )[ k ] + tilt correction, alpha_theta, alpha_phi )
        //     sample[ k ] = ( t[ k ], ( p_ref_xy[ k ], z_ref[ k ] ), yaw_ref[ k ], pitch, roll, v_ref[ k ], vz_ref[ k ] )
        //
        //     p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
        //     yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )


        Eigen::Vector2d referencePosition = baseEstimate.position.head<2>();
        double          referenceYaw      = baseEstimate.orientation( 0 );

        const bool isPreviewUsed = terrainPreview.map && terrainPreview.halfExtent.allFinite()
                                && ( terrainPreview.halfExtent.array() > 0.0 ).all() && parameters.timeStep > 0.0
                                && ( !velocityCommand.planarVelocity.isZero( 0.0 ) || velocityCommand.yawRate != 0.0 );
        const Eigen::Vector3d correctionLimit( 0.08, 0.20, 0.20 );  // m, rad, rad
        const Eigen::Vector3d correctionStepLimit = parameters.timeStep * Eigen::Vector3d( 0.15, 0.50, 0.50 );
        Eigen::Vector3d previewCorrection = Eigen::Vector3d::Zero();

        std::vector<BaseReferenceSample> baseTrajectory;
        for ( int k = 0; k <= parameters.numberOfSteps; k++ )
        {
            const double          sampleTime        = sampleReferenceHorizonTime( baseEstimate.time, parameters.timeStep, k );
            const Eigen::Vector2d referenceVelocity = computeReferenceVelocityFromHeading( referenceYaw, velocityCommand.planarVelocity );
            const double          terrainHeight     = computeTerrainHeightAtPosition( terrainPlane, referencePosition );
            const double          referenceHeight   = computeBaseReferenceHeight( terrainHeight, parameters.nominalBaseClearance );
            const Eigen::Vector2d pitchRoll         = computeTerrainAlignedPitchRoll( terrainPlane, referenceYaw );
            const double          verticalVelocity  = terrainPlane.slopeX * referenceVelocity( 0 ) + terrainPlane.slopeY * referenceVelocity( 1 );

            double previewVerticalVelocity = 0.0;
            if ( isPreviewUsed && k > 0 )
            {
                const double halfLength = terrainPreview.halfExtent.x();
                const double halfWidth  = terrainPreview.halfExtent.y();
                const std::array<Eigen::Vector2d, 4> footprintOffsets = {
                    Eigen::Vector2d( halfLength, halfWidth ), Eigen::Vector2d( halfLength, -halfWidth ),
                    Eigen::Vector2d( -halfLength, halfWidth ), Eigen::Vector2d( -halfLength, -halfWidth )
                };
                const Eigen::Matrix2d headingRotation = Eigen::Rotation2Dd( referenceYaw ).toRotationMatrix();
                std::array<double, 4> elevations;
                bool isFootprintKnown = true;
                for ( std::size_t corner = 0; corner < footprintOffsets.size(); ++corner )
                {
                    const Eigen::Vector2d samplePosition = referencePosition + headingRotation * footprintOffsets[ corner ];
                    const std::optional<double> elevation = terrainPreview.map->getRawElevation( samplePosition )
                        ? terrainPreview.map->computeElevation( samplePosition ) : std::nullopt;
                    if ( !elevation )
                    {
                        isFootprintKnown = false;
                        break;
                    }
                    elevations[ corner ] = *elevation;
                }

                Eigen::Vector3d desiredCorrection = Eigen::Vector3d::Zero();
                if ( isFootprintKnown )
                {
                    const double frontHeight = 0.5 * ( elevations[ 0 ] + elevations[ 1 ] );
                    const double rearHeight  = 0.5 * ( elevations[ 2 ] + elevations[ 3 ] );
                    const double leftHeight  = 0.5 * ( elevations[ 0 ] + elevations[ 2 ] );
                    const double rightHeight = 0.5 * ( elevations[ 1 ] + elevations[ 3 ] );
                    const double previewHeight = computeBaseReferenceHeight( 0.5 * ( frontHeight + rearHeight ) + terrainPreview.heightBias,
                                                                              parameters.nominalBaseClearance );
                    const TerrainPlane headingPlane{ 0.0, ( frontHeight - rearHeight ) / ( 2.0 * halfLength ),
                                                           ( leftHeight - rightHeight ) / ( 2.0 * halfWidth ) };
                    const Eigen::Vector2d previewPitchRoll = computeTerrainAlignedPitchRoll( headingPlane, 0.0 );
                    const Eigen::Vector3d referenceDifference( previewHeight - referenceHeight, previewPitchRoll.x() - pitchRoll.x(),
                                                                                                previewPitchRoll.y() - pitchRoll.y() );
                    const double horizonFraction = static_cast<double>( k ) / parameters.numberOfSteps;
                    desiredCorrection = ( 0.5 * horizonFraction * horizonFraction )
                                        * referenceDifference.cwiseMax( -correctionLimit ).cwiseMin( correctionLimit );
                }

                const Eigen::Vector3d correctionChange = ( desiredCorrection - previewCorrection )
                                                             .cwiseMax( -correctionStepLimit ).cwiseMin( correctionStepLimit );
                previewCorrection += correctionChange;
                previewVerticalVelocity = correctionChange.x() / parameters.timeStep;
            }

            const Eigen::Vector2d referencePitchRoll = computeWeightedTerrainAttitude( pitchRoll + previewCorrection.tail<2>(),
                                                                                       parameters.pitchAlignmentWeight, parameters.rollAlignmentWeight );
            baseTrajectory.push_back( { sampleTime, Eigen::Vector3d( referencePosition( 0 ), referencePosition( 1 ),
                                                                     referenceHeight + previewCorrection.x() ),
                                        referenceYaw, referencePitchRoll( 0 ), referencePitchRoll( 1 ),
                                        referenceVelocity, verticalVelocity + previewVerticalVelocity } );

            referencePosition = advancePlanarReferencePosition( referencePosition, referenceVelocity, parameters.timeStep );
            referenceYaw      = advanceReferenceYaw( referenceYaw, velocityCommand.yawRate, parameters.timeStep );
        }


        return baseTrajectory;
    }


    // 2b. MPC stand-up (09.01 "MPC stand-up")

    double computeStandUpProgress( double time, double activationTime, double duration )
    {


        // Reference: eq:mpc-stand-up-progress
        // Companion: ../pseudocode/ReferenceManager.md#computestandupprogress-pseudocode
        // pseudo-code:
        // u = clamp( ( t - t_a ) / T_up, 0, 1 )


        return std::min( 1.0, std::max( 0.0, ( time - activationTime ) / duration ) );
    }


    double computeStandUpBlend( double progress )
    {


        // Reference: eq:mpc-stand-up-blend
        // Companion: ../pseudocode/ReferenceManager.md#computestandupblend-pseudocode
        // pseudo-code:
        // sigma = 3 u^2 - 2 u^3


        return 3.0 * progress * progress - 2.0 * progress * progress * progress;
    }


    double computeStandUpBlendRate( double progress )
    {


        // Reference: eq:mpc-stand-up-blend
        // Companion: ../pseudocode/ReferenceManager.md#computestandupblendrate-pseudocode
        // pseudo-code:
        // dsigma = 6 u ( 1 - u )


        return 6.0 * progress * ( 1.0 - progress );
    }


    double computeStandUpClearance( double anchorClearance, double nominalBaseClearance, double blend )
    {


        // Reference: eq:mpc-stand-up-clearance
        // Companion: ../pseudocode/ReferenceManager.md#computestandupclearance-pseudocode
        // pseudo-code:
        // z_up = z_a + ( z_nom - z_a ) sigma


        return anchorClearance + ( nominalBaseClearance - anchorClearance ) * blend;
    }


    double computeStandUpVerticalVelocity( double anchorClearance, double nominalBaseClearance, double duration, double blendRate )
    {


        // Reference: eq:mpc-stand-up-vertical-velocity
        // Companion: ../pseudocode/ReferenceManager.md#computestandupverticalvelocity-pseudocode
        // pseudo-code:
        // dz_up = ( z_nom - z_a ) dsigma / T_up


        return ( nominalBaseClearance - anchorClearance ) * blendRate / duration;
    }


    Eigen::Matrix<double, 12, 1> computeStandUpJointReference( const Eigen::Matrix<double, 12, 1> & anchorJointPositions,
                                                               const Eigen::Matrix<double, 12, 1> & standingJointPositions,
                                                               double                               blend )
    {


        // Reference: eq:mpc-stand-up-joints
        // Companion: ../pseudocode/ReferenceManager.md#computestandupjointreference-pseudocode
        // pseudo-code:
        // q_ref = q_a + ( q_stand - q_a ) sigma


        return anchorJointPositions + ( standingJointPositions - anchorJointPositions ) * blend;
    }


    ocs2::ModeSchedule holdStanceModeUntil( const ocs2::ModeSchedule & modeSchedule, double endTime )
    {


        // Reference: 09.01 "MPC stand-up", contact during the stand-up ( eq:locomotion-contact-mode, mode 15 )
        // Companion: ../pseudocode/ReferenceManager.md#holdstancemodeuntil-pseudocode
        // pseudo-code:
        // t_end = t_a + T_up
        // mode( t ) = 15 for t < t_end;  the planned mode schedule from t_end on
        //     events = [ t_end, planned events after t_end ]
        //     modes  = [ 15, planned mode at t_end, planned modes after each later event ]


        const auto firstLater = std::upper_bound( modeSchedule.eventTimes.begin(), modeSchedule.eventTimes.end(), endTime );
        const auto firstIndex = static_cast<size_t>( firstLater - modeSchedule.eventTimes.begin() );

        std::vector<ocs2::scalar_t> eventTimes   = { endTime };
        std::vector<size_t>         modeSequence = { computeContactModeFromFlags( ContactFlags{ true, true, true, true } ) };

        eventTimes.insert( eventTimes.end(), firstLater, modeSchedule.eventTimes.end() );
        modeSequence.insert( modeSequence.end(), modeSchedule.modeSequence.begin() + firstIndex, modeSchedule.modeSequence.end() );


        return ocs2::ModeSchedule( eventTimes, modeSequence );
    }


    ocs2::TargetTrajectories applyStandUpToTargetTrajectories( const ocs2::TargetTrajectories & targetTrajectories,
                                                               const StandUpReference &         standUp,
                                                               const ReferenceParameters &      parameters )
    {


        // Reference: eq:mpc-stand-up-clearance, eq:mpc-stand-up-vertical-velocity, eq:mpc-stand-up-joints
        // Companion: ../pseudocode/ReferenceManager.md#applystanduptotargettrajectories-pseudocode
        // pseudo-code:
        // for each knot k with t_k < t_a + T_up:
        //     u      = computeStandUpProgress( t_k, t_a, T_up )
        //     sigma  = computeStandUpBlend( u ),  dsigma = computeStandUpBlendRate( u )
        //     h_k    = z_ref[ k ] - z_nom
        //     z_ref[ k ]   = h_k + computeStandUpClearance( z_a, z_nom, sigma )
        //     vz_ref[ k ] += computeStandUpVerticalVelocity( z_a, z_nom, T_up, dsigma )
        //     q_ref[ k ]   = computeStandUpJointReference( q_a, q_stand, sigma )
        // input references unchanged


        ocs2::TargetTrajectories standUpTrajectories = targetTrajectories;

        for ( size_t k = 0; k < standUpTrajectories.timeTrajectory.size(); ++k )
        {
            const double knotTime = standUpTrajectories.timeTrajectory[ k ];
            if ( knotTime >= standUp.activationTime + standUp.duration )
            {
                continue;
            }

            const double progress  = computeStandUpProgress( knotTime, standUp.activationTime, standUp.duration );
            const double blend     = computeStandUpBlend( progress );
            const double blendRate = computeStandUpBlendRate( progress );

            Eigen::VectorXd & stateReference = standUpTrajectories.stateTrajectory[ k ];
            const double      terrainHeight  = stateReference( 8 ) - parameters.nominalBaseClearance;

            stateReference( 8 )             = terrainHeight + computeStandUpClearance( standUp.anchorClearance, parameters.nominalBaseClearance, blend );
            stateReference( 2 )            += computeStandUpVerticalVelocity( standUp.anchorClearance, parameters.nominalBaseClearance, standUp.duration, blendRate );
            stateReference.segment<12>( 12 ) = computeStandUpJointReference( standUp.anchorJointPositions, parameters.standingJointPositions, blend );
        }


        return standUpTrajectories;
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


        // Reference: eq:mpc-stance-count
        // Companion: ../pseudocode/ReferenceManager.md#computestancefootcount-pseudocode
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


        // Reference: eq:mpc-stance-force-reference
        // Companion: ../pseudocode/ReferenceManager.md#computefootforcereference-pseudocode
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


        // Reference: contract:mpc-input-reference
        // Companion: ../pseudocode/ReferenceManager.md#buildinputreference-pseudocode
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


        // Reference: contract:mpc-target-trajectories
        // Companion: ../pseudocode/ReferenceManager.md#buildocs2targettrajectories-pseudocode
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
                                      const SpatialVelocityCommand & velocityCommand,
                                      const ocs2::ModeSchedule &     modeSchedule,
                                      const std::vector<Foothold> &  footholds,
                                      const TerrainPlane &           terrainPlane,
                                      const ReferenceParameters &    parameters,
                                      const TerrainPreview &         terrainPreview )
    {


        // Reference: contract:mpc-reference-assembly
        // Companion: ../pseudocode/ReferenceManager.md#buildmpcreferences-pseudocode
        // pseudo-code:
        // MPC reference generation only: the measured contact mode belongs in the observation.
        //
        // modeSchedule comes from buildOcs2ModeSchedule (option A) or buildModeScheduleFromOcs2GaitTemplate (option B)
        // plane comes from computeTerrainPlaneFromFootPositions (terrain source T1 or T2), or ( 0, 0, 0 ) for flat ground
        // planarCommand      = getPlanarVelocityCommand( velocityCommand )
        // baseTrajectory     = buildBaseReferenceTrajectory( baseEstimate, planarCommand, plane, parameters, terrainPreview )
        // targetTrajectories = buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters )
        //
        // references = ( targetTrajectories, modeSchedule, footholds )


        const VelocityCommand                 planarCommand      = getPlanarVelocityCommand( velocityCommand );
        const std::vector<BaseReferenceSample> baseTrajectory     = buildBaseReferenceTrajectory( baseEstimate, planarCommand, terrainPlane,
                                                                                                    parameters, terrainPreview );
        const ocs2::TargetTrajectories         targetTrajectories = buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters );


        return { targetTrajectories, modeSchedule, footholds };
    }


    void setOcs2References( ocs2::ReferenceManagerInterface & referenceManager,
                                        const MpcReferences &             mpcReferences )
    {


        // Reference: contract:mpc-reference-handoff
        // Companion: ../pseudocode/ReferenceManager.md#setocs2references-pseudocode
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


        // Reference: contract:mpc-swing-heights
        // Companion: ../pseudocode/ReferenceManager.md#buildswingheightsequences-pseudocode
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


    double selectSwingSegmentApexHeight( bool isFootholdSwing, double footholdApexHeight, double nominalSwingHeight )
    {


        // Reference: contract:mpc-swing-apex-selection
        // Companion: ../pseudocode/ReferenceManager.md#selectswingsegmentapexheight-pseudocode
        // pseudo-code:
        // h = h_ap      if the swing's touchdown height comes from its foothold and h_ap > 0
        // h = h_sw      otherwise


        if ( isFootholdSwing && footholdApexHeight > 0.0 )
        {
            return footholdApexHeight;
        }
        return nominalSwingHeight;
    }


    double computeSwingLiftOffTime( const ocs2::ModeSchedule & modeSchedule, size_t leg, size_t firstPhase, double touchdownTime, double initTime )
    {


        // Reference: contract:mpc-swing-apex-selection
        // Companion: ../pseudocode/ReferenceManager.md#computeswingliftofftime-pseudocode
        // pseudo-code:
        // t_lo = eventTimes[ k - 1 ]           if k >= 1
        // t_lo = t_td - T_next                 if k = 0, T_next = the duration of the foot's next complete swing (periodic gait)
        // t_lo = t_0                           if k = 0 and there is none


        if ( firstPhase >= 1 )
        {
            return modeSchedule.eventTimes[ firstPhase - 1 ];
        }

        const size_t phaseCount = modeSchedule.modeSequence.size();
        const auto   isStance   = [ & ]( size_t k ) { return computeContactFlagsFromMode( modeSchedule.modeSequence[ k ] )[ leg ]; };

        size_t k = 0;
        while ( k < phaseCount && !isStance( k ) ) k++;          // end of the running swing
        while ( k < phaseCount && isStance( k ) ) k++;           // start of the next swing
        size_t m = k;
        while ( m < phaseCount && !isStance( m ) ) m++;          // end of the next swing

        if ( k >= 1 && k < phaseCount && m < phaseCount && m - 1 < modeSchedule.eventTimes.size() )
        {
            const double nextSwingDuration = modeSchedule.eventTimes[ m - 1 ] - modeSchedule.eventTimes[ k - 1 ];
            return touchdownTime - nextSwingDuration;
        }
        return initTime;
    }


    std::array<std::vector<SwingSegment>, 4> buildSwingSegments( const ocs2::ModeSchedule &    modeSchedule,
                                                                 const SwingHeightSequences &  swingHeights,
                                                                 const std::vector<Foothold> & footholds,
                                                                 double                        initTime,
                                                                 double                        nominalSwingHeight )
    {


        // Reference: eq:mpc-swing-height-reference-ours, contract:mpc-swing-apex-selection
        // Companion: ../pseudocode/ReferenceManager.md#buildswingsegments-pseudocode
        // pseudo-code:
        // for each foot i and each swing over phases k .. m - 1 with t_td = eventTimes[ m - 1 ]:
        //     isFootholdSwing = the first swing with t_td > t_0 whose touchdown time matches foothold i, if foothold i is valid
        //                       (the same rule as buildSwingHeightSequences)
        //     segment = { computeSwingLiftOffTime( modeSchedule, i, k, t_td, t_0 ), t_td,
        //                 liftOff[ i ][ k ], touchDown[ i ][ k ],
        //                 selectSwingSegmentApexHeight( isFootholdSwing, foothold_i.swingApexHeight, h_sw ) }


        const size_t phaseCount = modeSchedule.modeSequence.size();

        std::array<std::vector<SwingSegment>, 4> segments;
        for ( size_t i = 0; i < 4; i++ )
        {
            bool isFootholdApplied = i >= footholds.size() || !footholds[ i ].isValid;

            size_t k = 0;
            while ( k < phaseCount )
            {
                if ( computeContactFlagsFromMode( modeSchedule.modeSequence[ k ] )[ i ] )
                {
                    k++;
                    continue;
                }

                size_t swingEnd = k;
                while ( swingEnd < phaseCount && !computeContactFlagsFromMode( modeSchedule.modeSequence[ swingEnd ] )[ i ] )
                {
                    swingEnd++;
                }
                if ( swingEnd - 1 >= modeSchedule.eventTimes.size() )
                {
                    break;      // a swing without a touchdown in the schedule (modifyReferences appends stance, so not expected)
                }
                const double touchdownTime = modeSchedule.eventTimes[ swingEnd - 1 ];

                bool isFootholdSwing = false;
                if ( !isFootholdApplied && touchdownTime > initTime &&
                     ( !footholds[ i ].touchdownTime || *footholds[ i ].touchdownTime == touchdownTime ) )
                {
                    isFootholdSwing   = true;
                    isFootholdApplied = true;
                }

                const double footholdApexHeight = i < footholds.size() ? footholds[ i ].swingApexHeight : 0.0;
                segments[ i ].push_back( SwingSegment{ computeSwingLiftOffTime( modeSchedule, i, k, touchdownTime, initTime ), touchdownTime,
                                                       swingHeights.liftOffHeights[ i ][ k ], swingHeights.touchDownHeights[ i ][ k ],
                                                       selectSwingSegmentApexHeight( isFootholdSwing, footholdApexHeight, nominalSwingHeight ) } );
                k = swingEnd;
            }
        }


        return segments;
    }


    std::pair<double, double> computeSwingSegmentHeightReference( const SwingSegment & segment, double time )
    {


        // Reference: eq:mpc-swing-height-reference-ours, eq:mpc-swing-height-rate-reference-ours
        // Companion: ../pseudocode/ReferenceManager.md#computeswingsegmentheightreference-pseudocode
        // pseudo-code:
        // T = t_td - t_lo,  t_s = clamp( t - t_lo, 0, T )
        // r = SwingTrajectory::computeFootReference( ( 0, 0, z_lo ), ( 0, 0, z_td ), t_s, T, h )
        // return ( r.position.z, r.velocity.z )


        const double swingDuration = segment.touchdownTime - segment.liftOffTime;
        const double swingTime     = std::clamp( time - segment.liftOffTime, 0.0, swingDuration );

        const locomotion_reference::SwingTrajectory    swingTrajectory( segment.apexHeight );
        const locomotion_reference::FootReference      reference = swingTrajectory.computeFootReference(
            Eigen::Vector3d( 0.0, 0.0, segment.liftOffHeight ), Eigen::Vector3d( 0.0, 0.0, segment.touchdownHeight ),
            swingTime, swingDuration, segment.apexHeight );


        return { reference.position.z(), reference.velocity.z() };
    }


    void TerrainAwareReferenceManager::setSwingHeightSource( SwingHeightSource source )
    {


        // pseudo-code:
        // swingHeightSource = source


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        swingHeightSource = source;
    }


    void TerrainAwareReferenceManager::setSwingTrajectorySource( SwingTrajectorySource source, double nominalSwingHeight )
    {


        // pseudo-code:
        // swingTrajectorySource = source,  nominalSwingHeight = h_sw


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        swingTrajectorySource    = source;
        this->nominalSwingHeight = nominalSwingHeight;
    }


    double TerrainAwareReferenceManager::getSwingHeightReference( size_t leg, double time )
    {


        // pseudo-code:
        // z = computeSwingSegmentHeightReference( segment, t ).first    if the source is LocomotionReference and a swing
        //                                                               segment of the foot contains t
        // z = swingPlanner.getZpositionConstraint( leg, t )             otherwise
        // (modifyReferences writes swingSegments in the solver thread, the same thread that reads them)


        if ( swingTrajectorySource == SwingTrajectorySource::LocomotionReference )
        {
            for ( const SwingSegment & segment : swingSegments[ leg ] )
            {
                if ( segment.liftOffTime <= time && time <= segment.touchdownTime )
                {
                    return computeSwingSegmentHeightReference( segment, time ).first;
                }
            }
        }
        return getSwingTrajectoryPlanner()->getZpositionConstraint( leg, time );
    }


    double TerrainAwareReferenceManager::getSwingHeightRateReference( size_t leg, double time )
    {


        // pseudo-code:
        // as getSwingHeightReference, with .second and getZvelocityConstraint


        if ( swingTrajectorySource == SwingTrajectorySource::LocomotionReference )
        {
            for ( const SwingSegment & segment : swingSegments[ leg ] )
            {
                if ( segment.liftOffTime <= time && time <= segment.touchdownTime )
                {
                    return computeSwingSegmentHeightReference( segment, time ).second;
                }
            }
        }
        return getSwingTrajectoryPlanner()->getZvelocityConstraint( leg, time );
    }


    Eigen::Vector3d TerrainAwareReferenceManager::getTerrainNormal() const
    {


        // Reference: contract:mpc-terrain-normal-read
        // Companion: ../pseudocode/ReferenceManager.md#getterrainnormal-pseudocode
        // pseudo-code:
        // n = computeTerrainNormal( plane ),   ( 0, 0, 1 ) before the first setTerrainReferences


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );


        return computeTerrainNormal( terrainPlane );
    }


    Eigen::Vector3d TerrainAwareReferenceManager::getContactNormal( size_t leg, double time ) const
    {


        // Reference: eq:mpc-contact-normal
        // Companion: ../pseudocode/ReferenceManager.md#getcontactnormal-pseudocode
        // pseudo-code:
        // n_plane = getTerrainNormal()                                      ( 0, 0, 1 ) before the first setTerrainReferences
        // n_plane                                                           if footholds[ leg ] does not exist
        // a_i     = isFootholdNormalUsable( footholds[ leg ] )
        // return selectContactNormal( footholds[ leg ].normal, a_i, touchdownTimes[ leg ], n_plane, t )


        const Eigen::Vector3d planeNormal = getTerrainNormal();

        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        if ( leg >= footholds.size() )
        {
            return planeNormal;
        }


        return selectContactNormal( footholds[ leg ].normal, isFootholdNormalUsable( footholds[ leg ] ), touchdownTimes[ leg ], planeNormal, time );
    }


    TerrainPlane TerrainAwareReferenceManager::getTerrainPlane() const
    {


        // pseudo-code:
        // return plane,   ( 0, 0, 0 ) before the first setTerrainReferences


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );


        return terrainPlane;
    }


    std::optional<Eigen::Vector2d> TerrainAwareReferenceManager::getTouchdownTarget( size_t leg, double time ) const
    {


        // pseudo-code:
        // none unless footholds[ leg ] is valid and its touchdownTime = t
        // k = index of t in the event times;  none unless leg is swing in mode k and stance in mode k + 1
        // return footholds[ leg ].position.xy


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        if ( leg >= footholds.size() || !footholds[ leg ].isValid || footholds[ leg ].touchdownTime != time )
        {
            return std::nullopt;
        }


        const ocs2::ModeSchedule & schedule = getModeSchedule();
        const auto                 event    = std::lower_bound( schedule.eventTimes.begin(), schedule.eventTimes.end(), time );
        if ( event == schedule.eventTimes.end() || *event != time )
        {
            return std::nullopt;
        }
        const size_t k = event - schedule.eventTimes.begin();
        const bool   isTouchdownEvent = !computeContactFlagsFromMode( schedule.modeSequence[ k ] )[ leg ] &&
                                        computeContactFlagsFromMode( schedule.modeSequence[ k + 1 ] )[ leg ];
        if ( !isTouchdownEvent )
        {
            return std::nullopt;
        }


        return footholds[ leg ].position.head<2>();
    }


    std::optional<FootholdRegion> TerrainAwareReferenceManager::getTouchdownRegion( size_t leg, double time ) const
    {


        // Reference: eq:perceptive-region-constraint-value
        // Companion: ../pseudocode/ReferenceManager.md#gettouchdownregion-pseudocode
        // pseudo-code:
        // none unless getTouchdownTarget( leg, t ) is not none        (same event and validity checks)
        // return footholds[ leg ].region                              (none when the planner sent no region)


        if ( !getTouchdownTarget( leg, time ) )
        {
            return std::nullopt;
        }


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        if ( leg >= footholds.size() )
        {
            return std::nullopt;    // the footholds were replaced between the two locks
        }


        return footholds[ leg ].region;
    }


    void TerrainAwareReferenceManager::setSignedDistanceField( std::shared_ptr<const SignedDistanceField> field )
    {


        // Reference: eq:perceptive-sdf-trilinear
        // Companion: ../pseudocode/ReferenceManager.md#setsigneddistancefield-pseudocode
        // pseudo-code:
        // signedDistanceField = field        (replaces the previous field; read by the next solve)


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        signedDistanceField = std::move( field );
    }


    std::shared_ptr<const SignedDistanceField> TerrainAwareReferenceManager::getSignedDistanceField() const
    {


        // Reference: eq:perceptive-sdf-trilinear
        // Companion: ../pseudocode/ReferenceManager.md#getsigneddistancefield-pseudocode
        // pseudo-code:
        // return signedDistanceField,   null before the first setSignedDistanceField


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );


        return signedDistanceField;
    }


    void TerrainAwareReferenceManager::setModeSchedule( const ocs2::ModeSchedule & modeSchedule )
    {


        // pseudo-code:
        // hasPlannedModeSchedule = true;  buffer the schedule


        hasPlannedModeSchedule = true;
        ocs2::legged_robot::SwitchedModelReferenceManager::setModeSchedule( modeSchedule );
    }


    void TerrainAwareReferenceManager::setModeSchedule( ocs2::ModeSchedule && modeSchedule )
    {


        // pseudo-code:
        // hasPlannedModeSchedule = true;  move the schedule into the buffer


        hasPlannedModeSchedule = true;
        ocs2::legged_robot::SwitchedModelReferenceManager::setModeSchedule( std::move( modeSchedule ) );
    }


    void TerrainAwareReferenceManager::modifyReferences( ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t & /*initState*/,
                                                         ocs2::TargetTrajectories & /*targetTrajectories*/, ocs2::ModeSchedule & modeSchedule )
    {


        // Reference: contract:mpc-swing-reference-selection
        // Companion: ../pseudocode/ReferenceManager.md#modifyreferences-pseudocode
        // pseudo-code:
        // if no planned schedule was ever set: modeSchedule = gaitSchedule.getModeSchedule( t_0 - T, t_f + T )
        // else: keep modeSchedule (the planned schedule swapped in from the buffer by preSolverRun); if it ends in a
        //       swing, append stance at max( t_f + T, last event + T )                      (guard for the swing planner)
        //
        // TerrainAware:    swingPlanner.update( modeSchedule, buildSwingHeightSequences( modeSchedule, p_sup, footholds, t_0, r_foot ) )
        // Ocs2FlatGround:  swingPlanner.update( modeSchedule, 0 )        (also before the first setTerrainReferences)
        //
        // touchdownTimes[ i ] = computeFirstTouchdownTime( modeSchedule, i, t_0 )   for each foot (read by getContactNormal)


        const ocs2::scalar_t timeHorizon = finalTime - initTime;
        if ( !hasPlannedModeSchedule )
        {
            modeSchedule = getGaitSchedule()->getModeSchedule( initTime - timeHorizon, finalTime + timeHorizon );
        }
        else if ( modeSchedule.modeSequence.back() != computeContactModeFromFlags( ContactFlags{ true, true, true, true } ) )
        {
            // guard: a planned schedule that ends in a swing gets stance past the read window, or OCS2's swing planner throws
            const double lastEvent = modeSchedule.eventTimes.empty() ? initTime : modeSchedule.eventTimes.back();
            modeSchedule.eventTimes.push_back( std::max( finalTime + timeHorizon, lastEvent + timeHorizon ) );
            modeSchedule.modeSequence.push_back( computeContactModeFromFlags( ContactFlags{ true, true, true, true } ) );
        }


        std::lock_guard<std::mutex> lock( terrainReferencesMutex );
        for ( size_t leg = 0; leg < touchdownTimes.size(); ++leg )
        {
            touchdownTimes[ leg ] = computeFirstTouchdownTime( modeSchedule, leg, initTime );
        }

        if ( swingHeightSource == SwingHeightSource::Ocs2FlatGround || !hasTerrainReferences )
        {
            getSwingTrajectoryPlanner()->update( modeSchedule, 0.0 );
            swingSegments = {};                     // our swing curve needs the terrain heights: OCS2's flat spline until then
            return;
        }

        const SwingHeightSequences swingHeights = buildSwingHeightSequences( modeSchedule, supportPositions, footholds, initTime, footRadius );
        getSwingTrajectoryPlanner()->update( modeSchedule, swingHeights.liftOffHeights, swingHeights.touchDownHeights );

        // our swing curve (eq:mpc-swing-height-reference-ours): the same heights, the foothold plan's apex
        swingSegments = swingTrajectorySource == SwingTrajectorySource::LocomotionReference
                            ? buildSwingSegments( modeSchedule, swingHeights, footholds, initTime, nominalSwingHeight )
                            : std::array<std::vector<SwingSegment>, 4>{};
    }

}  // namespace terrain_aware_legged_mpc
