/**
 * @file WbcSampling.hpp
 * @brief Declarations of the WBC input adapters: the measured base and joint records stamped at their source,
 *        the measured state interpolated between bounding records, and the MPC policy decoded from its flattened
 *        topic and sampled at one evaluation time. These functions read message types, so they belong to the
 *        node layer; everything they return is a plain Eigen or OCS2 value.
 */

#pragma once

#include <deque>
#include <stdexcept>
#include <utility>

#include <Eigen/Dense>

#include <nav_msgs/msg/odometry.hpp>
#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_msgs/msg/mpc_flattened_controller.hpp>
#include <ocs2_oc/oc_data/PrimalSolution.h>

#include "terrain_aware_legged_mpc/CentroidalObservation.hpp"
#include "terrain_aware_legged_mpc/MessageConversions.hpp"


namespace terrain_aware_legged_wbc{


    /**
     * Represents one odometry sample at its source stamp, with the base twist rotated from the base frame into odom axes.
     *
     * Built by convertMeasuredBase and kept in stamp order in WbcNode::baseRecords, which interpolates between two
     * records rather than extrapolating past the newest.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct StampedBase{

        /// Source stamp of the odometry, s, ROS time of the estimator.
        double             stamp;

        /// Base orientation R_WB (base to odom) as a unit quaternion.
        Eigen::Quaterniond orientation;

        /// Base position, m, odom frame.
        Eigen::Vector3d    position;

        /// Base linear velocity, m/s, odom axes.
        Eigen::Vector3d    linearWorld;

        /// Base angular velocity, rad/s, odom axes.
        Eigen::Vector3d    angularWorld;
    };

    /**
     * Represents one joint-state sample at its source stamp, reordered into the controller joint order.
     *
     * Kept in stamp order in WbcNode::jointRecords; a repeated stamp replaces the newest record only under
     * joint_state_duplicate_stamps replace.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct StampedJoints{

        /// Source stamp of the joint state, s, ROS time of the joint-state broadcaster.
        double                                 stamp;

        /// Joint positions (rad) and velocities (rad/s), order FL, FR, RL, RR (hip, thigh, calf).
        terrain_aware_legged_mpc::JointVectors values;
    };

    /**
     * Represents the nominal MPC policy at one evaluation time: x* and u* interpolated between knots, and the planned
     * mode read from the mode schedule.
     *
     * Feedforward only: the policy's feedback term is evaluated separately as a diagnostic and never enters the tick.
     *
     * @see ../../pseudocode/wbc_pseudo.md
     */
    struct NominalSample{

        /// Planned state x*, shape (24,): h_G / m (6), then q* (base position, ZYX angles, 12 joint positions).
        Eigen::VectorXd state;

        /// Planned input u*, shape (24,): four contact forces (N, odom), then joint rates (rad/s).
        Eigen::VectorXd input;

        /// Planned contact mode, bits 3..0 = FL, FR, RL, RR.
        size_t          mode;
    };


    /**
     * Fold a new stamped record into a time-ordered buffer and drop records older than the retention window.
     *
     * pseudo-code:
     *     equal stamp and replace: buffer.back() = record; return
     *     reject a stamp that does not increase
     *     buffer.append( record )
     *     while the second record is older than newest - retention: drop the first
     *
     * @param buffer     Records ordered by stamp; at least one record older than the window is kept as a bracket.
     * @param record     The new record; its member stamp is in s.
     * @param retention             Retention window, s; records older than newest stamp - retention are dropped.
     * @param isEqualStampReplaced  A record with the newest record's stamp replaces it (joint_state_duplicate_stamps: replace).
     * @throws std::runtime_error  if the stamp does not increase (and is not an accepted replacement).
     */
    template<class Record>
    void updateRecordBuffer( std::deque<Record> & buffer,
                             Record               record,
                             double               retention,
                             bool                 isEqualStampReplaced = false )
    {


        // Reference: missing in the index (record-buffer contract)
        // Companion: terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md#r3-accept-a-repeated-joint-state-stamp-as-a-replacement
        // pseudo-code:
        //     equal stamp and replace: overwrite the newest record
        //     reject a non-increasing stamp, append, drop records older than the window (keep one bracket)


        if ( isEqualStampReplaced && !buffer.empty() && record.stamp == buffer.back().stamp )
        {
            buffer.back() = std::move( record );
            return;
        }
        if ( !buffer.empty() && record.stamp <= buffer.back().stamp )
        {
            throw std::runtime_error( "Non-increasing source stamp" );
        }


        buffer.push_back( std::move( record ) );
        while ( buffer.size() > 1 && buffer[ 1 ].stamp < buffer.back().stamp - retention )
        {
            buffer.pop_front();
        }
    }


    /**
     * Get the indices of the two records that bound a time, without extrapolating or crossing a mode event.
     *
     * pseudo-code:
     *     right = first record with stamp >= t
     *     reject: no such record (t after the newest)
     *     stamp( right ) = t: return ( right, right )
     *     reject: right is the first record, or stamp( right ) - stamp( right - 1 ) > maximumGap
     *     reject: an event e of the mode schedule with stamp( right - 1 ) <= e < stamp( right )
     *     return ( right - 1, right )
     *
     * @param buffer      Records ordered by stamp.
     * @param time        s, the evaluation time.
     * @param maximumGap  s, the widest bracket allowed.
     * @param schedule    Mode schedule of the policy; its event times are contact switches.
     * @return            Indices ( left, right ) into the buffer, equal when a record falls exactly on the time.
     * @throws std::runtime_error  if no valid bracket exists.
     */
    template<class Record>
    std::pair<size_t, size_t> getBoundingRecordIndices( const std::deque<Record> & buffer,
                                                        double                     time,
                                                        double                     maximumGap,
                                                        const ocs2::ModeSchedule & schedule )
    {


        // pseudo-code:
        //     right = lower_bound( stamps, t ); exact: ( right, right ); else ( right - 1, right ) when the gap is
        //     small and no event lies in [ stamp_left, stamp_right )


        const auto right = std::lower_bound( buffer.begin(), buffer.end(), time,
                                             []( const Record & record, double t ){ return record.stamp < t; } );
        if ( right == buffer.end() )
        {
            throw std::runtime_error( "Evaluation time follows the newest measurement" );
        }


        const size_t rightIndex = right - buffer.begin();
        if ( right->stamp == time )
        {
            return { rightIndex, rightIndex };
        }
        if ( rightIndex == 0 || right->stamp - buffer[ rightIndex - 1 ].stamp > maximumGap )
        {
            throw std::runtime_error( "Missing measurement bracket" );
        }


        const auto event = std::lower_bound( schedule.eventTimes.begin(), schedule.eventTimes.end(), buffer[ rightIndex - 1 ].stamp );
        if ( event != schedule.eventTimes.end() && *event < right->stamp )
        {
            throw std::runtime_error( "Measurement bracket crosses a contact switch" );
        }


        return { rightIndex - 1, rightIndex };
    }


    /**
     * Convert an odometry message to a stamped base record, rotating the base-frame twist into odom axes.
     *
     * pseudo-code:
     *     reject a nonfinite or non-unit quaternion
     *     v_W     = R_WB * v_B
     *     omega_W = R_WB * omega_B        (state_estimation publishes the twist in the base frame)
     *     reject nonfinite position or velocity
     *     return { stamp, R_WB, p_W, v_W, omega_W }
     *
     * @param message  Odometry, header frame odom, child frame base, twist in the base frame.
     * @return         The stamped base record.
     * @throws std::runtime_error  if the quaternion, position or velocity is invalid.
     */
    StampedBase convertMeasuredBase( const nav_msgs::msg::Odometry & message );

    /**
     * Convert the buffered measurements to the rigid-body state at one time, interpolating between the bounding
     * records: spherical for the orientation, linear for the rest. Never extrapolates or crosses a mode event.
     *
     * pseudo-code:
     *     ( a, b ) = getBoundingRecordIndices( base, t, maximumGap, schedule )
     *     ( c, d ) = getBoundingRecordIndices( joints, t, maximumGap, schedule )
     *     u = ( t - t_a ) / ( t_b - t_a ),   v = ( t - t_c ) / ( t_d - t_c )        (0 on an exact record)
     *     R      = slerp( R_a, R_b, u )
     *     p, v_W, omega_W = lerp over u;  q_j, qdot_j = lerp over v
     *     return [ zyx( R ), p, q_j, omega_W, v_W, qdot_j ]        (OCS2 rigid-body order)
     *
     * @param base        Base records ordered by stamp.
     * @param joints      Joint records ordered by stamp.
     * @param time        s, the evaluation time.
     * @param maximumGap  s, the widest bracket allowed.
     * @param schedule    Mode schedule of the policy.
     * @return            Rigid-body state s, shape (36,): ZYX angles (rad), base position (m, odom), joint positions (rad),
     *                    angular velocity (rad/s, odom axes), linear velocity (m/s, odom axes), joint velocities (rad/s).
     * @throws std::runtime_error  if either buffer has no valid bracket.
     */
    terrain_aware_legged_mpc::RigidBodyState convertMeasuredState( const std::deque<StampedBase> &   base,
                                                                   const std::deque<StampedJoints> & joints,
                                                                   double                            time,
                                                                   double                            maximumGap,
                                                                   const ocs2::ModeSchedule &        schedule );

    /**
     * Decode the flattened MPC policy with OCS2's own reader, and check it against the Go2 contract.
     *
     * pseudo-code:
     *     policy = MRT_ROS_Interface::readPolicyMsg( message )        (the pinned decoder; no MRT is started)
     *     reject: zero epoch or sequence, fewer than two knots, non-increasing horizon, state or input not 24,
     *             a mode outside [ 0, 15 ]
     *     reject unless the duplicated knot times are exactly the post-event indices and equal the in-horizon
     *             events of the mode schedule
     *     return policy
     *
     * @param message  ocs2_msgs/MpcFlattenedController from mpc_policy.
     * @return         The decoded policy (knots, controller, mode schedule, post-event indices).
     * @throws std::runtime_error  if the policy breaks the contract.
     */
    ocs2::PrimalSolution decodeWbcPolicy( const ocs2_msgs::msg::MpcFlattenedController & message );

    /**
     * Sample the nominal policy at one time with OCS2's linear interpolation; the mode is taken from the schedule.
     *
     * pseudo-code:
     *     reject t outside [ t_0, t_N ] or nonfinite
     *     reject t = t_0 when t_0 is an event (the first knot is post-event, the mode at t is pre-event)
     *     ( k, alpha ) = LinearInterpolation::timeSegment( t, times )
     *     x* = interpolate( k, alpha, states ),  u* = interpolate( k, alpha, inputs )
     *     mode = modeSchedule.modeAtTime( t )
     *
     * @param policy  Decoded policy.
     * @param time    s, the evaluation time.
     * @return        x*, u* and the planned mode.
     * @throws std::runtime_error  if the time is outside the policy or on an incompatible event.
     */
    NominalSample sampleWbcPolicy( const ocs2::PrimalSolution & policy,
                                   double                       time );


}  // namespace terrain_aware_legged_wbc
