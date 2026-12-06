#include "terrain_aware_legged_wbc/WbcSampling.hpp"
#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h>

namespace terrain_aware_legged_wbc {
namespace mpc = terrain_aware_legged_mpc;
namespace {
    // The custom topic uses the pinned serializer. Reuse its symmetric decoder without starting MRT.
    struct PolicyReader : ocs2::MRT_ROS_Interface { using MRT_ROS_Interface::readPolicyMsg; };
    template<class T> std::pair<size_t,size_t> bracket(const std::deque<T> &buffer, double time, double gap,
                                                       const ocs2::ModeSchedule &schedule) {
        auto right = std::lower_bound(buffer.begin(), buffer.end(), time,
            [](const T &r, double t) { return r.stamp < t; });
        if (right == buffer.end()) throw std::runtime_error("Measurement follows last source stamp");
        const size_t i = right-buffer.begin();
        if (right->stamp == time) return {i,i};
        if (!i || right->stamp-buffer[i-1].stamp > gap) throw std::runtime_error("Missing measurement bracket");
        const auto event = std::lower_bound(schedule.eventTimes.begin(), schedule.eventTimes.end(), buffer[i-1].stamp);
        if (event != schedule.eventTimes.end() && *event < right->stamp) throw std::runtime_error("Measurement bracket crosses contact switch");
        return {i-1,i};
    }
}
StampedBase convertMeasuredBase(const nav_msgs::msg::Odometry &message) {
    const auto &p = message.pose.pose.position;
    const auto &q = message.pose.pose.orientation;
    const auto &v = message.twist.twist.linear;
    const auto &w = message.twist.twist.angular;
    Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
    if (!std::isfinite(rotation.squaredNorm()) || std::abs(rotation.squaredNorm()-1) > Eigen::NumTraits<double>::dummy_precision())
        throw std::runtime_error("Invalid odometry quaternion");
    StampedBase result{mpc::convertTimeToSeconds(message.header.stamp),rotation,{p.x,p.y,p.z},
                       rotation*Eigen::Vector3d(v.x,v.y,v.z),rotation*Eigen::Vector3d(w.x,w.y,w.z)};
    if (!result.position.allFinite() || !result.linearWorld.allFinite() || !result.angularWorld.allFinite())
        throw std::runtime_error("Invalid odometry position or velocity");
    return result;
}

mpc::RigidBodyState convertMeasuredState(const std::deque<StampedBase> &base, const std::deque<StampedJoints> &joints,
                                         double time, double maximumGap, const ocs2::ModeSchedule &schedule) {
    const auto [a,b] = bracket(base,time,maximumGap,schedule);
    const auto [c,d] = bracket(joints,time,maximumGap,schedule);
    const double u = a==b ? 0 : (time-base[a].stamp)/(base[b].stamp-base[a].stamp);
    const double v = c==d ? 0 : (time-joints[c].stamp)/(joints[d].stamp-joints[c].stamp);
    mpc::RigidBodyState result;
    result << mpc::convertQuaternionToZyxEulerAngles(base[a].orientation.slerp(u,base[b].orientation)),
              (1-u)*base[a].position + u*base[b].position,
              (1-v)*joints[c].values.positions + v*joints[d].values.positions,
              (1-u)*base[a].angularWorld + u*base[b].angularWorld,
              (1-u)*base[a].linearWorld + u*base[b].linearWorld,
              (1-v)*joints[c].values.velocities + v*joints[d].values.velocities;
    return result;
}

ocs2::PrimalSolution decodeWbcPolicy(const ocs2_msgs::msg::MpcFlattenedController &message) {
    ocs2::PrimalSolution policy;
    ocs2::CommandData command;
    ocs2::PerformanceIndex performance;
    PolicyReader::readPolicyMsg(message,command,policy,performance);
    const auto &times = policy.timeTrajectory_;
    const auto &events = policy.modeSchedule_.eventTimes;
    if (!message.reset_epoch || !message.policy_sequence || times.size()<2 || times.front()>=times.back() ||
        policy.stateTrajectory_.front().size()!=24 || policy.inputTrajectory_.front().size()!=24 ||
        command.mpcInitObservation_.state.size()!=24 || command.mpcInitObservation_.input.size()!=24 ||
        std::any_of(policy.modeSchedule_.modeSequence.begin(), policy.modeSchedule_.modeSequence.end(),
                    [](size_t mode){return mode>15;})) throw std::runtime_error("Invalid Go2 policy contract");
    std::vector<double> markedEvents;
    for (size_t i=1; i<times.size(); ++i) {
        const bool marked = std::binary_search(policy.postEventIndices_.begin(), policy.postEventIndices_.end(), i);
        if (marked != (times[i-1]==times[i])) throw std::runtime_error("Policy duplicate/event index mismatch");
        if (marked) markedEvents.push_back(times[i]);
    }
    if ((!policy.postEventIndices_.empty() && policy.postEventIndices_.front()==0) ||
        std::vector<double>(std::upper_bound(events.begin(),events.end(),times.front()),
                            std::lower_bound(events.begin(),events.end(),times.back())) != markedEvents)
        throw std::runtime_error("Policy mode schedule and trajectory events disagree");
    return policy;
}

NominalSample sampleWbcPolicy(const ocs2::PrimalSolution &policy, double time) {
    const auto &times = policy.timeTrajectory_;
    if (time<times.front() || time>times.back() || !std::isfinite(time))
        throw std::runtime_error("Outside policy horizon");
    const auto &schedule = policy.modeSchedule_;
    if (time==times.front() && std::binary_search(schedule.eventTimes.begin(),schedule.eventTimes.end(),time))
        throw std::runtime_error("Initial post-event state incompatible with exact-time pre-event mode");
    const auto segment = ocs2::LinearInterpolation::timeSegment(time,times);
    return {ocs2::LinearInterpolation::interpolate(segment,policy.stateTrajectory_),
            ocs2::LinearInterpolation::interpolate(segment,policy.inputTrajectory_),schedule.modeAtTime(time)};
}
}
