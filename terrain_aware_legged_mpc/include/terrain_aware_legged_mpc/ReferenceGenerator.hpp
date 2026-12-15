#pragma once
#include <Eigen/Dense>

#include "terrain_aware_legged_mpc/ReferenceTypes.hpp"


namespace terrain_aware_legged_mpc
{

    /**
     * Builds the MPC references (the Target Trajectories x_ref, u_ref and the contact modes) over the horizon.
     *
     * Every call anchors the reference at the current base estimate, then extrapolates the commanded twist in the world frame
     * from the estimated heading. The state follows the OCS2 centroidal model,
     * x = ( l_G/m, k_G/m, p_b, theta_b ZYX, q_j ), and the input u = ( f_FL, f_FR, f_RL, f_RR, dq_j ).
     * No ROS and no OCS2 types, so the MPC can call it in-process and the node can call it on a timer.
     *
     * @see ../../src/design.md
     */
    class [[deprecated( "Not wired in (code audit 2026-12-14): used only by the unbuilt MpcReferenceNode and its unbuilt test; TerrainAwareReferenceManager replaces it. See CODE_REVIEW.md" )]] ReferenceGenerator
    {
        public:

            /**
             * Store the fixed settings.
             *
             * @param parameters  Horizon, time step, nominal height, posture convergence time, mass, gravity and standing joints.
             */
            explicit ReferenceGenerator( const ReferenceParameters & parameters );

            /**
             * Build the reference over the horizon for one MPC cycle.
             *
             * @param estimate         Current base estimate (time, world position, ZYX angles with unwrapped yaw).
             * @param command          Commanded planar velocity in the heading frame and yaw rate.
             * @param terrain          Support height and nominal attitude under the base; flat ground by default.
             * @param contactSchedule  Contact configuration as a function of time; empty for all feet in stance.
             * @return                 N + 1 knots from estimate.time to estimate.time + horizon, with x_ref, u_ref and modes.
             */
            ReferenceTrajectory buildReferenceTrajectory( const BaseEstimate &            estimate,
                                                          const CommandedTwist &          command,
                                                          const TerrainReference &        terrain,
                                                          const ContactScheduleFunction & contactSchedule ) const;

            /**
             * Build the reference state at one time in the horizon.
             *
             * @param estimate     Current base estimate.
             * @param command      Commanded planar velocity in the heading frame and yaw rate.
             * @param terrain      Support height and nominal attitude under the base.
             * @param elapsedTime  Time since the estimate, s.
             * @return             x_ref = ( v_W, 0, 0, 0, p_b, (yaw, pitch, roll), q_stand ), shape (24,).
             */
            StateVector buildStateReference( const BaseEstimate &     estimate,
                                             const CommandedTwist &   command,
                                             const TerrainReference & terrain,
                                             double                   elapsedTime ) const;

            /**
             * Build the reference input for one contact configuration.
             *
             * @param contactFlags  Stance flag of each leg, order FL, FR, RL, RR.
             * @return              u_ref = ( gravity-compensating forces, zero joint velocities ), shape (24,).
             */
            InputVector buildInputReference( const ContactFlags & contactFlags ) const;

            /**
             * Get the stance flags at a time from the contact schedule.
             *
             * @param contactSchedule  Contact configuration as a function of time; empty for all feet in stance.
             * @param time             Time, s.
             * @return                 Stance flag of each leg, order FL, FR, RL, RR.
             */
            ContactFlags getContactFlags( const ContactScheduleFunction & contactSchedule,
                                          double                          time ) const;

            /**
             * Get the fixed settings.
             *
             * @return  The parameters given to the constructor.
             */
            ReferenceParameters getParameters() const;

        private:

            /// Fixed settings: horizon, time step, nominal height, posture convergence time, mass, gravity and standing joints.
            ReferenceParameters parameters;
    };

}
