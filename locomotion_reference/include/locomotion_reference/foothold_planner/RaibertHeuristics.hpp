#pragma once
#include <array>
#include <Eigen/Dense>
#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/Constants.hpp"


namespace locomotion_reference
{

    /**
     * Represents the geometry of the Raibert heuristic: the nominal foot offsets and the nominal body height.
     *
     * @see design.md
     * @see ../../../pseudocode/RaibertHeuristics.md
     */
    struct RaibertParameters
    {

        /// Nominal foot position hip_i of each leg relative to the body centre, x y, m, body frame, FL FR RL RR.
        std::array<Eigen::Vector2d, NUM_LEGS> hipOffsets;

        /// Nominal body height h above the ground, m; sets the pendulum gain sqrt( h / g ) and the foothold depth -h.
        double nominalHeight = 0;
    };


    /**
     * Implements the Raibert foothold heuristic: the nominal foothold of every leg from the base state, the commanded
     * twist and the stance duration.
     *
     * Holds only its parameters, set at construction, so every call is a pure function of its arguments. ROS-free.
     *
     * @see design.md
     * @see ../../../pseudocode/RaibertHeuristics.md
     */
    class RaibertHeuristics
    {
        public:

            /**
             * Store the hip offsets and the nominal height.
             *
             * @param parameters  Nominal foot offsets relative to the body centre (m, body frame) and the nominal body height (m).
             */
            RaibertHeuristics( const RaibertParameters & parameters );

            /**
             * Compute the nominal (Raibert) foothold of every leg:
             *     xy_i = hip_i + ( T / 2 ) v_cmd + sqrt( h / g ) ( v - v_cmd ),   z_i = -h
             *
             * @param targetTwist     Commanded twist, body frame; only its linear velocity v_cmd (m/s) is used.
             * @param state           Base state, world frame; its orientation q and velocity v (m/s) are used.
             * @param stanceDuration  Stance duration T, s.
             * @return                Footholds in the frame of state.q (the body, or the heading frame the planner passes),
             *                        relative to the base position, m, FL FR RL RR.
             */
            std::array<Eigen::Vector3d, NUM_LEGS> computeNominalFootholds( const Twist &     targetTwist,
                                                                           const BaseState & state,
                                                                           double            stanceDuration ) const;

        private:

            /// Hip offsets and nominal height of the heuristic.
            RaibertParameters parameters;
    };


    /**
     * Compute one step of the first-order low-pass filter on the horizontal base velocity (the Raibert feedback term):
     *     v_f+ = v_f + min( dt / tau, 1 ) ( v_h - v_f ),   v_h = ( v_x, v_y, 0 )
     *
     * @param filteredVelocity  v_f, the filtered velocity before this step, m/s, world frame.
     * @param baseVelocity      v, the measured base velocity, m/s, world frame; its z component is dropped.
     * @param period            dt, time since the previous step, s.
     * @param timeConstant      tau, the filter time constant, s.
     * @return                  v_f+, the filtered horizontal velocity after this step, m/s, world frame.
     */
    Eigen::Vector3d computeFilteredBaseVelocity( const Eigen::Vector3d & filteredVelocity,
                                                 const Eigen::Vector3d & baseVelocity,
                                                 double                  period,
                                                 double                  timeConstant );
}
