#pragma once
#include <array>
#include <Eigen/Dense>
#include "locomotion_reference/Types.hpp"
#include "locomotion_reference/Constants.hpp"


namespace locomotion_reference
{

    /**
     * Geometry of the Raibert heuristic: the hip offsets and the nominal body height.
     */
    struct RaibertParameters
    {

        /// Where the hips are relative to the center of the robot, m, body frame, FL FR RL RR.
        std::array<Eigen::Vector2d, NUM_LEGS> hipOffsets;

        /// How high the robot wants to be off the ground, m.
        double nominalHeight = 0;
    };


    /**
     * Computes the nominal (Raibert) foothold of every leg from the base state, the commanded twist and the stance
     * duration. Pure C++, no ROS.
     */
    class RaibertHeuristics
    {
        public:

            /**
             * Store the hip offsets and the nominal height.
             *
             * @param parameters  Hip offsets relative to the body centre (m, body frame) and the nominal body height (m).
             */
            RaibertHeuristics( const RaibertParameters & parameters );

            /**
             * Compute the nominal (Raibert) foothold of every leg:
             *     xy_i = hip_i + ( T / 2 ) v_cmd + sqrt( h / g ) ( v - v_cmd ),   z_i = -h
             *
             * @param targetTwist     Commanded twist, body frame; only its linear velocity v_cmd (m/s) is used.
             * @param state           Base state, world frame; its orientation q and velocity v (m/s) are used.
             * @param stanceDuration  Stance duration T, s.
             * @return                Body-frame footholds, m, indexed by the Leg enum (FL FR RL RR).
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
