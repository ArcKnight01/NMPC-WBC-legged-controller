#pragma once

#include <deque>
#include <stdexcept>
#include <ocs2_oc/oc_data/PrimalSolution.h>
#include "terrain_aware_legged_mpc/MessageConversions.hpp"

namespace terrain_aware_legged_wbc {
    struct StampedBase {
        double stamp;
        Eigen::Quaterniond orientation;
        Eigen::Vector3d position, linearWorld, angularWorld;
    };
    struct StampedJoints { double stamp; terrain_aware_legged_mpc::JointVectors values; };
    struct NominalSample { Eigen::VectorXd state, input; size_t mode; };

    template<class T> void admitRecord(std::deque<T> &buffer, T record, double retention) {
        if (!buffer.empty() && record.stamp <= buffer.back().stamp)
            throw std::runtime_error("Non-increasing source stamp");
        buffer.push_back(std::move(record));
        while (buffer.size() > 1 && buffer[1].stamp < buffer.back().stamp - retention) buffer.pop_front();
    }

    StampedBase convertMeasuredBase(const nav_msgs::msg::Odometry &message);
    terrain_aware_legged_mpc::RigidBodyState convertMeasuredState(const std::deque<StampedBase> &base,
        const std::deque<StampedJoints> &joints, double time, double maximumGap, const ocs2::ModeSchedule &schedule);
    ocs2::PrimalSolution decodeWbcPolicy(const ocs2_msgs::msg::MpcFlattenedController &message);
    NominalSample sampleWbcPolicy(const ocs2::PrimalSolution &policy, double time);
}
