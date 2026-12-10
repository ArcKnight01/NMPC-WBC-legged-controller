#include "terrain_aware_legged_mpc/ReferenceGenerator.hpp"

#include "terrain_aware_legged_mpc/MotionReference.hpp"


namespace terrain_aware_legged_mpc
{

    ReferenceGenerator::ReferenceGenerator( const ReferenceParameters & parameters )
    {
        this->parameters = parameters;
    }


    ReferenceTrajectory ReferenceGenerator::buildReferenceTrajectory( const BaseEstimate &            estimate,
                                                                      const CommandedTwist &          command,
                                                                      const TerrainReference &        terrain,
                                                                      const ContactScheduleFunction & contactSchedule ) const
    {


        // pseudo-code:
        // t_k = t_est + k T / N,  k = 0 ... N
        // for each knot:
        //     c_k     = contact schedule( t_k )
        //     x_ref,k = state reference( t_k - t_est )
        //     u_ref,k = input reference( c_k )
        //     mode_k  = 8 c_FL + 4 c_FR + 2 c_RL + c_RR
        // mode schedule = switches between the knot modes


        ReferenceTrajectory reference;
        reference.times = computeKnotTimes( estimate.time, parameters.horizon, parameters.timeStep );


        for ( const double time : reference.times )
        {
            const ContactFlags contactFlags = getContactFlags( contactSchedule, time );

            reference.states.push_back( buildStateReference( estimate, command, terrain, time - estimate.time ) );
            reference.inputs.push_back( buildInputReference( contactFlags ) );
            reference.modes.push_back( computeContactMode( contactFlags ) );
        }


        reference.modeSchedule = buildModeSchedule( reference.times, reference.modes, contactSchedule );


        return reference;
    }


    StateVector ReferenceGenerator::buildStateReference( const BaseEstimate &     estimate,
                                                         const CommandedTwist &   command,
                                                         const TerrainReference & terrain,
                                                         double                   elapsedTime ) const
    {


        // pseudo-code:
        // psi( s )         = psi_est + omega s
        // p_xy( s )        = p_est,xy + integral_0^s R( psi ) v_H
        // ( z, theta, phi )( s ) = blend from the estimate to ( h_support + z_nom, theta_terrain, phi_terrain ) over tau
        // l_G / m          = ( R( psi( s ) ) v_H, 0 )      (the commanded linear velocity, as OCS2's TargetManager sets it)
        // k_G / m          = 0
        // q_j              = q_stand


        const double          yaw              = computeExtrapolatedYaw( estimate.eulerZyx( 0 ), command.yawRate, elapsedTime );
        const Eigen::Vector2d displacement     = computePlanarDisplacement( estimate.eulerZyx( 0 ), command.planarVelocity,
                                                                            command.yawRate, elapsedTime );
        const Eigen::Vector2d worldVelocity    = computeWorldPlanarVelocity( yaw, command.planarVelocity );
        const Eigen::Vector3d estimatedPosture( estimate.position( 2 ), estimate.eulerZyx( 1 ), estimate.eulerZyx( 2 ) );
        const Eigen::Vector3d nominalPosture( terrain.supportHeight + parameters.nominalBaseHeight, terrain.pitch, terrain.roll );
        const Eigen::Vector3d posture          = computePostureReference( estimatedPosture, nominalPosture, elapsedTime,
                                                                          parameters.postureConvergenceTime );


        StateVector state = StateVector::Zero();
        state.segment<2>( 0 )             = worldVelocity;
        state.segment<2>( 6 )             = estimate.position.head<2>() + displacement;
        state( 8 )                        = posture( 0 );
        state( 9 )                        = yaw;
        state( 10 )                       = posture( 1 );
        state( 11 )                       = posture( 2 );
        state.segment<NUM_JOINTS>( 12 )   = parameters.standingJointPositions;


        return state;
    }


    InputVector ReferenceGenerator::buildInputReference( const ContactFlags & contactFlags ) const
    {


        // pseudo-code:
        // u_ref = ( f_i = m g / N_st on stance feet, 0 on swing feet ;  dq_j = 0 )


        InputVector input = InputVector::Zero();
        input.head<3 * NUM_LEGS>() = computeGravityCompensatingForces( contactFlags, parameters.robotMass, parameters.gravity );


        return input;
    }


    ContactFlags ReferenceGenerator::getContactFlags( const ContactScheduleFunction & contactSchedule,
                                                      double                          time ) const
    {
        return contactSchedule ? contactSchedule( time ) : ContactFlags{ true, true, true, true };
    }


    ReferenceParameters ReferenceGenerator::getParameters() const
    {
        return parameters;
    }

}
