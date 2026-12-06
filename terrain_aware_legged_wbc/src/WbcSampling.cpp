/**
 * @file WbcSampling.cpp
 * @brief Definitions of the WBC input adapters: measured base record, interpolated measured state, policy decoding
 *        and nominal sampling.
 */

#include "terrain_aware_legged_wbc/WbcSampling.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>


namespace terrain_aware_legged_wbc{


    namespace{

        // The custom topic uses the pinned OCS2 serializer. Its symmetric decoder is a protected static member of
        // MRT_ROS_Interface; this subclass only exposes it, without constructing or starting an MRT.
        struct PolicyMessageReader : ocs2::MRT_ROS_Interface{
            using MRT_ROS_Interface::readPolicyMsg;
        };

    }  // namespace


    StampedBase convertMeasuredBase( const nav_msgs::msg::Odometry & message )
    {


        // Reference: contract:wbc-base-measurement
        // Companion: ../pseudocode/wbc_pseudo.md#convertmeasuredbase-pseudocode
        // pseudo-code:
        //     reject a nonfinite or non-unit quaternion
        //     v_W = R_WB v_B,  omega_W = R_WB omega_B
        //     reject nonfinite position or velocity


        const geometry_msgs::msg::Point &      position    = message.pose.pose.position;
        const geometry_msgs::msg::Quaternion & orientation = message.pose.pose.orientation;
        const geometry_msgs::msg::Vector3 &    linear      = message.twist.twist.linear;
        const geometry_msgs::msg::Vector3 &    angular     = message.twist.twist.angular;


        const Eigen::Quaterniond rotation( orientation.w, orientation.x, orientation.y, orientation.z );
        if ( !std::isfinite( rotation.squaredNorm() ) || std::abs( rotation.squaredNorm() - 1.0 ) > Eigen::NumTraits<double>::dummy_precision() )
        {
            throw std::runtime_error( "Invalid odometry quaternion" );
        }


        StampedBase record;
        record.stamp        = terrain_aware_legged_mpc::convertTimeToSeconds( message.header.stamp );
        record.orientation  = rotation;
        record.position     = Eigen::Vector3d( position.x, position.y, position.z );
        record.linearWorld  = rotation * Eigen::Vector3d( linear.x, linear.y, linear.z );
        record.angularWorld = rotation * Eigen::Vector3d( angular.x, angular.y, angular.z );
        if ( !record.position.allFinite() || !record.linearWorld.allFinite() || !record.angularWorld.allFinite() )
        {
            throw std::runtime_error( "Invalid odometry position or velocity" );
        }


        return record;
    }


    terrain_aware_legged_mpc::RigidBodyState convertMeasuredState( const std::deque<StampedBase> &   base,
                                                                   const std::deque<StampedJoints> & joints,
                                                                   double                            time,
                                                                   double                            maximumGap,
                                                                   const ocs2::ModeSchedule &        schedule )
    {


        // Reference: contract:wbc-measured-state-sampling
        // Companion: ../pseudocode/wbc_pseudo.md#convertmeasuredstate-pseudocode
        // pseudo-code:
        //     ( a, b ), ( c, d ) = bounding records of t in base and joints
        //     u = ( t - t_a ) / ( t_b - t_a ),  v = ( t - t_c ) / ( t_d - t_c )
        //     s = [ zyx( slerp( R_a, R_b, u ) ), lerp( p ), lerp( q_j ), lerp( omega_W ), lerp( v_W ), lerp( qdot_j ) ]


        const auto [ baseLeft, baseRight ]     = getBoundingRecordIndices( base, time, maximumGap, schedule );
        const auto [ jointsLeft, jointsRight ] = getBoundingRecordIndices( joints, time, maximumGap, schedule );


        const double u = ( baseLeft == baseRight )     ? 0.0 : ( time - base[ baseLeft ].stamp ) / ( base[ baseRight ].stamp - base[ baseLeft ].stamp );
        const double v = ( jointsLeft == jointsRight ) ? 0.0 : ( time - joints[ jointsLeft ].stamp ) / ( joints[ jointsRight ].stamp - joints[ jointsLeft ].stamp );


        const StampedBase &   a = base[ baseLeft ];
        const StampedBase &   b = base[ baseRight ];
        const StampedJoints & c = joints[ jointsLeft ];
        const StampedJoints & d = joints[ jointsRight ];


        terrain_aware_legged_mpc::RigidBodyState rigidBodyState;
        rigidBodyState << terrain_aware_legged_mpc::convertQuaternionToZyxEulerAngles( a.orientation.slerp( u, b.orientation ) ),
                          ( 1.0 - u ) * a.position + u * b.position,
                          ( 1.0 - v ) * c.values.positions + v * d.values.positions,
                          ( 1.0 - u ) * a.angularWorld + u * b.angularWorld,
                          ( 1.0 - u ) * a.linearWorld + u * b.linearWorld,
                          ( 1.0 - v ) * c.values.velocities + v * d.values.velocities;


        return rigidBodyState;
    }


    ocs2::PrimalSolution decodeWbcPolicy( const ocs2_msgs::msg::MpcFlattenedController & message )
    {


        // Reference: contract:wbc-policy-admission
        // Companion: ../pseudocode/wbc_pseudo.md#decodewbcpolicy-pseudocode
        // pseudo-code:
        //     policy = readPolicyMsg( message )
        //     reject a broken Go2 contract (identity, knots, dimensions, modes)
        //     reject unless duplicated knot times == post-event indices == in-horizon schedule events


        ocs2::PrimalSolution   policy;
        ocs2::CommandData      command;
        ocs2::PerformanceIndex performance;
        PolicyMessageReader::readPolicyMsg( message, command, policy, performance );


        const std::vector<double> & times  = policy.timeTrajectory_;
        const std::vector<double> & events = policy.modeSchedule_.eventTimes;
        const bool isModeOutOfRange = std::any_of( policy.modeSchedule_.modeSequence.begin(), policy.modeSchedule_.modeSequence.end(),
                                                   []( size_t mode ){ return mode > 15; } );
        if ( message.reset_epoch == 0 || message.policy_sequence == 0 || times.size() < 2 || times.front() >= times.back() ||
             policy.stateTrajectory_.front().size() != 24 || policy.inputTrajectory_.front().size() != 24 ||
             command.mpcInitObservation_.state.size() != 24 || command.mpcInitObservation_.input.size() != 24 || isModeOutOfRange )
        {
            throw std::runtime_error( "Invalid Go2 policy contract" );
        }


        // every duplicated knot time must be marked as a post-event index, and every marked index must be a duplicate
        std::vector<double> markedEventTimes;
        for ( size_t i = 1; i < times.size(); ++i )
        {
            const bool isMarked = std::binary_search( policy.postEventIndices_.begin(), policy.postEventIndices_.end(), i );
            if ( isMarked != ( times[ i - 1 ] == times[ i ] ) )
            {
                throw std::runtime_error( "Policy duplicate knot and post-event index disagree" );
            }
            if ( isMarked )
            {
                markedEventTimes.push_back( times[ i ] );
            }
        }


        const std::vector<double> inHorizonEvents( std::upper_bound( events.begin(), events.end(), times.front() ),
                                                   std::lower_bound( events.begin(), events.end(), times.back() ) );
        const bool isFirstKnotMarked = !policy.postEventIndices_.empty() && policy.postEventIndices_.front() == 0;
        if ( isFirstKnotMarked || inHorizonEvents != markedEventTimes )
        {
            throw std::runtime_error( "Policy mode schedule and trajectory events disagree" );
        }


        return policy;
    }


    NominalSample sampleWbcPolicy( const ocs2::PrimalSolution & policy,
                                   double                       time )
    {


        // Reference: contract:wbc-policy-sampling
        // Companion: ../pseudocode/wbc_pseudo.md#samplewbcpolicy-pseudocode
        // pseudo-code:
        //     reject t outside [ t_0, t_N ], or t = t_0 on an event
        //     ( k, alpha ) = timeSegment( t, times );  x*, u* = interpolate;  mode = modeAtTime( t )


        const std::vector<double> & times = policy.timeTrajectory_;
        if ( !std::isfinite( time ) || time < times.front() || time > times.back() )
        {
            throw std::runtime_error( "Evaluation time outside the policy horizon" );
        }


        const ocs2::ModeSchedule & schedule = policy.modeSchedule_;
        if ( time == times.front() && std::binary_search( schedule.eventTimes.begin(), schedule.eventTimes.end(), time ) )
        {
            throw std::runtime_error( "First knot is post-event but the mode at this time is pre-event" );
        }


        const auto segment = ocs2::LinearInterpolation::timeSegment( time, times );


        NominalSample sample;
        sample.state = ocs2::LinearInterpolation::interpolate( segment, policy.stateTrajectory_ );
        sample.input = ocs2::LinearInterpolation::interpolate( segment, policy.inputTrajectory_ );
        sample.mode  = schedule.modeAtTime( time );


        return sample;
    }


}  // namespace terrain_aware_legged_wbc
